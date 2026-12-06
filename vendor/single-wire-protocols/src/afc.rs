//! Samsung AFC: fixed-voltage requests over D−, with D+ held at 0.6 V.
//!
//! Nominal intervals and request bytes are based on `afc_charger_intf.c` / `.h`:
//! <https://github.com/gta7lite/android_kernel_samsung_mt6765/blob/de3c7f5140460fd449a970613f94f7c16c7f579c/drivers/power/supply/afc_charger_intf.c>.
//! This is an implementation reference, not a normative AFC specification.
//! Its delay macro is platform-tuned; this PHY uses the nominal UI, not
//! the reference's shortened `ndelay` calls or its platform overhead.
//!
//! AFC shares the electrical transport and timing guards with SCP/FCP, not
//! their transaction framing. The reference driver checks four slave pings
//! and skips response data for 2 ms rather than decoding it. Success does
//! not establish voltage/current capabilities: the caller must verify VBUS.
//!
//! fnb58 r290: the adapter's reply is captured and decoded instead of
//! skipped. Samsung's MUIC driver (`max77854-muic-afc.c`,
//! `set_afc_charger_handshaking`) reads up to 16 `V_I` bytes back from the
//! adapter after the request: when the first one equals the byte sent the
//! adapter accepted it; otherwise the bytes are the adapter's supported
//! list and the master re-sends one of them (the entry whose voltage
//! nibble matches). A multi-byte list runs far past the reference's 2 ms
//! skip, so the old skip mistook it for a missing third slave ping
//! (Framing). The exchange now records D− edges until the closing slave
//! ping (or [`CAPTURE_MAX_US`]) and decodes them into a [`Reply`]. A reply
//! that does not decode does not fail the exchange (the reference accepts
//! any reply bracketed by the right pings); it is reported via
//! [`Reply::decoded`] and its raw edges ([`Reply::edges`]).
//!
//! Assumed reply byte framing (no capture of a real adapter's reply has
//! been checked against it yet): each byte is 2 or 3 ¼-UI sync pulses as
//! the master's own [`send`] emits them, eight MSB-first data bits, the
//! odd-parity bit, then the AFC end sync. The decoder only relies on a run
//! of at least two short (< ½ UI) pulses ending in the first data bit's
//! edge, so back-to-back end/start syncs and idle gaps between bytes both
//! decode. The bit time is refined per byte from its own bit edges
//! (clamped to ±12.5% of the nominal UI) and each bit is sampled at its
//! centre.
//!
//! fnb58 extension (not in the reference driver, which only ever sends
//! `0x08` and `0x46`): a 12 V request, [`Voltage::V12`]. Both reference
//! bytes decode under the HiSilicon AFC `V_I_Byte` layout — "16 voltages
//! (5-20V) and 16 current levels (0.75-3A) can be specified using one Fast
//! Charge V_I_Byte" (NXP FTF 2016, "Smart USB: Fast Charging Products",
//! slide 23): the high nibble is the voltage code (5 V + code), the low
//! nibble the current code (0.75 A + 0.15 A × code). `0x08` is 5 V at code
//! 8 (1.95 A, the 2 A request) and `0x46` is 9 V at code 6 (1.65 A, the
//! 1.67 A request), so 12 V is voltage code 7. No reference establishes the
//! current code of a 12 V request; [`V12_CURRENT_CODE`] is 9 (2.1 A),
//! `0x79`, the only 12 V byte a bench Samsung adapter answered (r290 scan,
//! see the constant). That adapter answers any other byte with silence
//! after the slave ping. Samsung's handshaking (above) also allows an
//! adapter to answer with its list instead of an echo; the caller then
//! re-sends the listed byte with voltage code 7
//! ([`Reply::find_voltage_code`], [`request_byte`]).
//! Only measured VBUS can confirm that an adapter honours the request.

use crate::control::{ControlError, RequestError};
use crate::{Error, Transport, UI_US, wire};

/// Master ping length in UI (`afc_send_Mping`).
const MPING_UI: u32 = 16;
/// `afc_recv_Sping` checks the input before `WAIT_SPING_COUNT < i++`.
/// With that count set to 5 and i initially 0, a high seventh sample is
/// accepted. Allow that observed 7-UI window, not an inferred 5-UI limit.
const RESPONSE_UI: u32 = 7;
/// Slave ping sample counts (`SPING_MIN_UI` / `SPING_MAX_UI`).
/// The reference increments before delaying and tests `MAX < count++`,
/// so a falling level at count 21 is still accepted.
const SPING_MIN_UI: u32 = 5;
const SPING_MAX_UI: u32 = 20;
/// Longest reply capture in µs, from the second slave ping's fall to the
/// closing slave ping. fnb58 choice: 16 bytes of about 10½ UI each plus
/// gaps is about 27 ms; the reference driver skipped 2 ms here
/// (`afc_recv_data`), too short for a multi-byte list.
pub const CAPTURE_MAX_US: u32 = 40_000;
/// Most reply bytes (`max77854-muic-afc.c` reads up to 16).
pub const REPLY_MAX: usize = 16;
/// Edge timestamps kept per capture. Worst case is about 16 edges per
/// byte (alternating bits), so 256 holds a full 16-byte list.
pub const CAPTURE_EDGES: usize = 256;
/// Capture polling step in µs.
const POLL_US: u32 = 1;
/// A segment shorter than this is a ¼-UI sync pulse, not a data bit.
const SHORT_US: u32 = UI_US / 2;
/// One byte from its first data bit: 8 data bits, parity, ¼-UI parity
/// extension and the end sync's high ¼ UI — the longest high run a byte
/// can contain (0xFF with its high parity bit), in µs.
const BYTE_HIGH_SPAN_US: u32 = 9 * UI_US + UI_US / 2;
/// A high that starts inside a byte's span must outlast any data run
/// before it counts as the closing slave ping, in UI.
const PING_IN_BYTE_MIN_UI: u32 = 10;
/// Gap in µs before the last master ping (`afc_communication`).
const FINAL_GAP_US: u32 = 200;
/// Reset high interval in UI (`afc_reset`), independent of setpoint replies.
const RESET_UI: u32 = 100;
/// The voltage code of the fnb58 12 V request under the `V_I_Byte`
/// layout: 5 V + 7.
const V12_VOLTAGE_CODE: u8 = 7;
/// The current code sent with it: 9 (0.75 A + 9 × 0.15 A = 2.1 A).
/// r290 bench, 2026-12-06: a Samsung AFC adapter that serves 9 V on 0x46
/// answered a scan of 0x70..=0x7f with an echo for 0x79 only; every other
/// byte got the post-request slave ping and then silence (no list, no
/// closing ping). The earlier 0x75 (current code 5, a guess) failed there
/// as REFUSED.
const V12_CURRENT_CODE: u8 = 9;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Voltage {
    V5,
    V9,
    /// fnb58 extension: 12 V, derived from the `V_I_Byte` layout — not an
    /// established request of the reference driver (module docs).
    V12,
}

impl Voltage {
    pub const ALL: [Self; 3] = [Self::V5, Self::V9, Self::V12];

    /// Nominal output in mV.
    pub const fn millivolts(self) -> u16 {
        match self {
            Self::V5 => 5_000,
            Self::V9 => 9_000,
            Self::V12 => 12_000,
        }
    }

    pub fn from_millivolts(mv: u16) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|voltage| voltage.millivolts() == mv)
    }

    /// Established requests from `afc_communication`, plus the fnb58 12 V
    /// request built on their layout. The low nibble is not a measured
    /// current or permission to draw that current.
    pub const fn byte(self) -> u8 {
        match self {
            Self::V5 => 0x08,
            Self::V9 => 0x46,
            Self::V12 => (V12_VOLTAGE_CODE << 4) | V12_CURRENT_CODE,
        }
    }

    /// The `V_I_Byte` voltage code (high nibble): 0, 4 or 7.
    pub const fn code(self) -> u8 {
        self.byte() >> 4
    }
}

/// The adapter's reply to one request exchange (fnb58 r290, module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    bytes: [u8; REPLY_MAX],
    len: u8,
    decoded: bool,
    edges: [u16; CAPTURE_EDGES],
    edge_count: u16,
    overflow: bool,
    ping_at: u16,
}

impl Reply {
    const EMPTY: Self = Self {
        bytes: [0; REPLY_MAX],
        len: 0,
        decoded: false,
        edges: [0; CAPTURE_EDGES],
        edge_count: 0,
        overflow: false,
        ping_at: 0,
    };

    /// The decoded bytes (possibly partial when [`Self::decoded`] is false).
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }

    /// Every byte framed with the right parity, at least one byte, and no
    /// edge overflow. False also for a reply with no data at all.
    pub fn decoded(&self) -> bool {
        self.decoded
    }

    /// The adapter echoed `sent` as its first byte: it accepted it.
    pub fn accepted(&self, sent: u8) -> bool {
        self.len > 0 && self.bytes[0] == sent
    }

    /// The advertised byte with voltage code `code` (high nibble); the
    /// highest current code when several share it.
    pub fn find_voltage_code(&self, code: u8) -> Option<u8> {
        self.bytes()
            .iter()
            .copied()
            .filter(|byte| byte >> 4 == code)
            .max_by_key(|byte| byte & 0x0f)
    }

    /// Raw D− edge times in µs from the capture start (the second slave
    /// ping's fall). The line starts low and toggles at every edge. The
    /// closing slave ping's rise is not included ([`Self::ping_at`]).
    pub fn edges(&self) -> &[u16] {
        &self.edges[..usize::from(self.edge_count)]
    }

    /// More edges arrived than [`CAPTURE_EDGES`] holds.
    pub fn overflow(&self) -> bool {
        self.overflow
    }

    /// The closing slave ping's rise in µs from the capture start.
    pub fn ping_at(&self) -> u16 {
        self.ping_at
    }

    fn push_edge(&mut self, at: u16) {
        if usize::from(self.edge_count) < CAPTURE_EDGES {
            self.edges[usize::from(self.edge_count)] = at;
            self.edge_count += 1;
        } else {
            self.overflow = true;
        }
    }

    /// Decode [`Self::edges`] up to the closing ping (module docs).
    fn decode(&mut self) {
        let edges = &self.edges[..usize::from(self.edge_count)];
        // Levels are only known up to the last stored edge after overflow.
        let end = if self.overflow {
            edges.last().copied().unwrap_or(0)
        } else {
            self.ping_at
        };
        let end = u32::from(end);
        let at = |i: usize| u32::from(edges[i]);
        let level_at = |t: u32| edges.iter().take_while(|&&e| u32::from(e) <= t).count() % 2 == 1;
        let mut ok = !self.overflow;
        let mut len = 0usize;
        let mut short_run = 0u32;
        // The idle low from the capture start is not a sync pulse.
        let mut prev: Option<u32> = None;
        let mut i = 0;
        while i < edges.len() {
            let t = at(i);
            match prev {
                Some(p) if t - p < SHORT_US => short_run += 1,
                _ => short_run = 0,
            }
            prev = Some(t);
            let next_long = i + 1 == edges.len() || at(i + 1) - t >= SHORT_US;
            if short_run < 2 || !next_long {
                i += 1;
                continue;
            }
            // The first data bit starts at `t0`.
            let t0 = t;
            // Bit edges fall on whole UIs 1..=8 after `t0`; the parity
            // extension and end sync come after 9 UI. Refine the bit time
            // edge by edge; an edge far from a bit boundary is a framing
            // error (the byte is still sampled and reported).
            let (mut sum_dt, mut sum_k) = (0u32, 0u32);
            let mut ui = UI_US;
            for &edge in &edges[i + 1..] {
                let dt = u32::from(edge) - t0;
                if dt >= 8 * ui + ui * 6 / 10 {
                    break;
                }
                let k = (dt + ui / 2) / ui;
                if k == 0 || dt.abs_diff(k * ui) > ui / 4 {
                    ok = false;
                    continue;
                }
                sum_dt += dt;
                sum_k += k;
                ui = (sum_dt / sum_k).clamp(UI_US * 7 / 8, UI_US * 9 / 8);
            }
            // The parity bit's centre must precede the closing ping.
            if t0 + 8 * ui + ui / 2 >= end {
                ok = false;
                break;
            }
            let mut byte = 0u8;
            for bit in 0..8 {
                byte = (byte << 1) | u8::from(level_at(t0 + bit * ui + ui / 2));
            }
            let parity = level_at(t0 + 8 * ui + ui / 2);
            if parity != wire::parity_bit(byte) {
                ok = false;
            }
            if len == REPLY_MAX {
                ok = false;
                break;
            }
            self.bytes[len] = byte;
            len += 1;
            // Skip the byte's bit edges; the next sync is measured from the
            // last of them.
            let byte_end = t0 + 9 * ui - ui / 4;
            i += 1;
            while i < edges.len() && at(i) <= byte_end {
                prev = Some(at(i));
                i += 1;
            }
            short_run = 0;
        }
        self.len = len as u8;
        self.decoded = ok && len > 0;
    }
}

/// Ask for `voltage`, retrying damaged or unanswered traffic. D+ must
/// already be at 0.6 V after BC1.2 entry. D− is released on every exit.
/// Only measured VBUS can confirm that the output followed. The reply
/// bytes are discarded; use [`request_byte`] to see them.
pub fn request<T: Transport>(phy: &mut T, voltage: Voltage) -> Result<(), Error<T::Error>> {
    request_byte(phy, voltage.byte()).map(|_| ())
}

/// fnb58 r290: send `byte` as the request (a [`Voltage::byte`] or a byte
/// the adapter offered in an earlier [`Reply`]) and return the adapter's
/// reply. Retries and line release as [`request`]. A reply that does not
/// decode is still `Ok` (module docs).
pub fn request_byte<T: Transport>(phy: &mut T, byte: u8) -> Result<Reply, Error<T::Error>> {
    // Preserve evidence across retries: a later timeout must not turn a
    // damaged/partial exchange into a claim that the charger was silent.
    let mut answered = false;
    let mut timing_failed = false;
    wire::retried(phy, |phy| {
        let result = exchange(phy, byte, &mut answered);
        phy.drive(None).map_err(Error::Transport)?;
        match result {
            Err(Error::Timing) => {
                // A local timing failure is not evidence of an adapter
                // response; later silence must not disguise its cause.
                timing_failed = true;
                Err(Error::Timing)
            }
            Err(Error::Timeout) if timing_failed => Err(Error::Timing),
            Err(Error::Timeout) if answered => Err(Error::Framing),
            result => result,
        }
    })
}

/// fnb58 diagnostic: one unretried exchange up to the post-request master
/// ping, then every D− edge for `window_us` with no ping logic at all —
/// what the adapter really sends after `byte`. Returns the stage reached
/// (1 first slave ping missing, 2 request + ping sent and the window
/// recorded), the edge count (edges past `edges.len()` are dropped and
/// counted) and the level at the window start. D− is released on exit.
pub fn probe<T: Transport>(
    phy: &mut T,
    byte: u8,
    window_us: u32,
    edges: &mut [u32],
) -> Result<(u8, usize, bool), Error<T::Error>> {
    let mut answered = false;
    let result = (|| {
        ping(phy)?;
        if receive_ping(phy, &mut answered).is_err() {
            return Ok((1, 0, false));
        }
        send(phy, byte)?;
        ping(phy)?;
        let start = phy.now_us();
        let first = wire::sample(phy)?;
        let mut level = first;
        let mut count = 0usize;
        while phy.now_us() - start < window_us {
            let high = wire::sample(phy)?;
            if high != level {
                level = high;
                if let Some(slot) = edges.get_mut(count) {
                    *slot = phy.now_us() - start;
                }
                count += 1;
            }
            phy.delay_us(POLL_US);
        }
        Ok((2, count, first))
    })();
    phy.drive(None).map_err(Error::Transport)?;
    result
}

/// Return to the default output using the reference driver's 100-UI reset
/// pulse. First leave a recovery interval released so an aborted response
/// can finish without contention. No reply is required. D− is released on
/// every exit; the caller still must verify VBUS and release D+.
pub fn reset<T: Transport>(phy: &mut T) -> Result<(), Error<T::Error>> {
    phy.drive(None).map_err(Error::Transport)?;
    phy.delay_us(wire::RECOVERY_UI * UI_US);
    let result = wire::hold(phy, true, RESET_UI * UI_US)
        .and_then(|()| phy.drive(Some(false)).map_err(Error::Transport));
    phy.drive(None).map_err(Error::Transport)?;
    result
}

fn exchange<T: Transport>(
    phy: &mut T,
    byte: u8,
    answered: &mut bool,
) -> Result<Reply, Error<T::Error>> {
    ping(phy)?;
    receive_ping(phy, answered)?;
    send(phy, byte)?;
    ping(phy)?;
    // r290: find this ping's fall to the µs — the reply data may start
    // right after it, inside the reference's UI sampling step.
    receive_ping_fall(phy, answered)?;
    // The reference driver skipped 2 ms here; capture the reply instead.
    // It still does not require a decodable reply byte.
    let reply = capture(phy, answered)?;
    phy.delay_us(FINAL_GAP_US);
    ping(phy)?;
    receive_ping(phy, answered)?;
    Ok(reply)
}

/// [`receive_ping`] with the same UI-spaced start window and sample-count
/// width limits, but returning at the fall itself (polled every µs). The
/// count of the reference's first low sample is `ceil(width / UI)`.
fn receive_ping_fall<T: Transport>(phy: &mut T, answered: &mut bool) -> Result<(), Error<T::Error>> {
    for _ in 0..RESPONSE_UI {
        if sample_ping(phy)? {
            *answered = true;
            let high_at = phy.now_us();
            let deadline = high_at + (SPING_MAX_UI + 1) * UI_US;
            loop {
                let high = wire::sample(phy)?;
                let now = phy.now_us();
                if !high {
                    return if (now - high_at).div_ceil(UI_US) < SPING_MIN_UI {
                        Err(Error::Framing)
                    } else {
                        Ok(())
                    };
                }
                if now >= deadline {
                    return Err(Error::Framing);
                }
                phy.delay_us(POLL_US);
            }
        }
    }
    Err(Error::Timeout)
}

/// Record D− edges from now (the line low after a slave ping) until the
/// closing slave ping, wait for that ping to end, and decode the reply.
/// A high counts as the closing ping once it has lasted longer than the
/// reference's 5-count minimum — or, when it starts inside a byte that a
/// sync announced, longer than any data run can ([`PING_IN_BYTE_MIN_UI`]).
fn capture<T: Transport>(phy: &mut T, answered: &mut bool) -> Result<Reply, Error<T::Error>> {
    let start = phy.now_us();
    let mut reply = Reply::EMPTY;
    let mut level = false;
    let mut last_edge: Option<u32> = None;
    let mut short_run = 0u32;
    let mut data_start: Option<u32> = None;
    let mut rise = start;
    loop {
        let high = wire::sample(phy)?;
        let now = phy.now_us();
        if high != level {
            match last_edge {
                Some(prev) if now - prev < SHORT_US => short_run += 1,
                _ => short_run = 0,
            }
            if short_run >= 2 {
                data_start = Some(now);
            }
            last_edge = Some(now);
            level = high;
            reply.push_edge((now - start) as u16);
            if high {
                rise = now;
            }
        }
        if level {
            let in_byte = data_start.is_some_and(|t0| rise - t0 <= BYTE_HIGH_SPAN_US);
            let min_ui = if in_byte {
                PING_IN_BYTE_MIN_UI
            } else {
                SPING_MIN_UI - 1
            };
            if now - rise > min_ui * UI_US {
                *answered = true;
                // The rise was the ping's, not reply data (after an
                // overflow its edge was never stored).
                if !reply.overflow {
                    reply.edge_count -= 1;
                }
                reply.ping_at = (rise - start) as u16;
                let deadline = rise + (SPING_MAX_UI + 1) * UI_US;
                loop {
                    let high = wire::sample(phy)?;
                    if !high {
                        break;
                    }
                    if phy.now_us() >= deadline {
                        return Err(Error::Framing);
                    }
                    phy.delay_us(POLL_US);
                }
                reply.decode();
                return Ok(reply);
            }
        }
        if now - start > CAPTURE_MAX_US {
            return Err(Error::Framing);
        }
        phy.delay_us(POLL_US);
    }
}

fn ping<T: Transport>(phy: &mut T) -> Result<(), Error<T::Error>> {
    wire::hold(phy, true, MPING_UI * UI_US)?;
    // Unlike SCP, AFC does not actively hold D− low for another UI:
    // release immediately so an early slave response cannot contend.
    phy.drive(Some(false)).map_err(Error::Transport)?;
    phy.drive(None).map_err(Error::Transport)
}

fn receive_ping<T: Transport>(phy: &mut T, answered: &mut bool) -> Result<(), Error<T::Error>> {
    // afc_recv_Sping delays before every sample, including the first.
    // Immediate edge polling can mistake a turnaround high or response-data
    // tail for a ping. Its width gate counts UI samples, not microseconds.
    for _ in 0..RESPONSE_UI {
        if sample_ping(phy)? {
            *answered = true;
            // Also follows the reference when the third ping is already
            // high after the response-data skip: count only what remains.
            for count in 1..=SPING_MAX_UI + 1 {
                if !sample_ping(phy)? {
                    return if count < SPING_MIN_UI {
                        Err(Error::Framing)
                    } else {
                        Ok(())
                    };
                }
            }
            return Err(Error::Framing);
        }
    }
    Err(Error::Timeout)
}

/// Keep UI-spaced polling, but reject preemption rather than silently
/// counting a stretched interval as one UI. The lateness budget is the
/// shared PHY's implementation guard, not an AFC specification limit.
fn sample_ping<T: Transport>(phy: &mut T) -> Result<bool, Error<T::Error>> {
    wire::wait_until(phy, phy.now_us() + UI_US)?;
    wire::sample(phy)
}

fn send<T: Transport>(phy: &mut T, byte: u8) -> Result<(), Error<T::Error>> {
    // `afc_send_data` starts one UI after the first slave ping falls.
    phy.delay_us(UI_US);
    wire::hold(phy, true, UI_US / 4)?;
    wire::hold(phy, false, UI_US / 4)?;
    if byte & 0x80 == 0 {
        wire::hold(phy, true, UI_US / 4)?;
    }
    for bit in (0..8).rev() {
        wire::hold(phy, byte & (1 << bit) != 0, UI_US)?;
    }
    let parity = wire::parity_bit(byte);
    wire::hold(phy, parity, UI_US)?;
    // AFC extends parity by ¼ UI, then sends high/low ¼-UI pulses.
    // This is not SCP's level-dependent end sync.
    wire::hold(phy, parity, UI_US / 4)?;
    wire::hold(phy, true, UI_US / 4)?;
    wire::hold(phy, false, UI_US / 4)
}

/// Evidence of a complete 5 V request exchange, not a capability rating.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adapter;

/// Non-raising detection by a complete 5 V request exchange.
#[derive(Clone, Copy, Debug, Default)]
pub struct Detection {
    adapter: Option<Adapter>,
}

impl Detection {
    pub const fn new() -> Self {
        Self { adapter: None }
    }

    /// Whether a complete exchange has identified the adapter. Partial or
    /// damaged responses return framing/timing errors, never silent timeout.
    pub fn answered(&self) -> bool {
        self.adapter.is_some()
    }

    pub fn poll<T: Transport>(&mut self, phy: &mut T) -> Result<Option<Adapter>, Error<T::Error>> {
        request(phy, Voltage::V5)?;
        self.adapter = Some(Adapter);
        Ok(self.adapter)
    }
}

/// An explicitly requested output. Changes only queue a request; the caller
/// polls it, verifies VBUS, and uses [`reset`] on shutdown or output failure.
/// Drop performs no I/O.
pub struct Session {
    output: Voltage,
    /// The request byte for `output`: its [`Voltage::byte`], or the byte
    /// the adapter offered for that voltage (r290).
    byte: u8,
    pending: bool,
}

impl Session {
    pub fn start(_adapter: Adapter, output: Voltage) -> Self {
        Self {
            output,
            byte: output.byte(),
            pending: true,
        }
    }

    /// fnb58: a session whose `output` request has already been sent
    /// and answered (the caller's identifying exchange was that request),
    /// so nothing is queued.
    pub fn sent(_adapter: Adapter, output: Voltage) -> Self {
        Self::sent_byte(_adapter, output, output.byte())
    }

    /// fnb58 r290: [`Self::sent`] where the request in force is `byte`
    /// (an adapter-offered byte for `output`).
    pub fn sent_byte(_adapter: Adapter, output: Voltage, byte: u8) -> Self {
        Self {
            output,
            byte,
            pending: false,
        }
    }

    pub fn output(&self) -> Voltage {
        self.output
    }

    /// The request byte sent for [`Self::output`] (r290).
    pub fn byte(&self) -> u8 {
        self.byte
    }

    pub fn busy(&self) -> bool {
        self.pending
    }

    /// Queue a new output once the previous request has been sent.
    pub fn set(&mut self, output: Voltage) -> Result<(), RequestError> {
        self.set_byte(output, output.byte())
    }

    /// fnb58 r290: queue `output` requested with `byte` (one the adapter
    /// offered for it) once the previous request has been sent.
    pub fn set_byte(&mut self, output: Voltage, byte: u8) -> Result<(), RequestError> {
        if self.busy() {
            return Err(RequestError::Busy);
        }
        self.output = output;
        self.byte = byte;
        self.pending = true;
        Ok(())
    }

    /// fnb58 r290: the caller sent `byte` for the current output itself
    /// (an adapter-offered byte) and it is now the request in force;
    /// nothing is queued.
    pub fn applied(&mut self, byte: u8) {
        self.byte = byte;
    }

    /// Replace queued work with a 5 V request. This does not replace the
    /// caller's reset/voltage verification on shutdown.
    pub fn stop(&mut self) {
        self.output = Voltage::V5;
        self.byte = Voltage::V5.byte();
        self.pending = true;
    }

    /// Send the queued request, if any, and return the adapter's reply to
    /// it (`None` when nothing was queued). Any error ends the session.
    pub fn poll<T: Transport>(
        &mut self,
        phy: &mut T,
    ) -> Result<Option<Reply>, ControlError<T::Error>> {
        if self.pending {
            let reply = request_byte(phy, self.byte).map_err(ControlError::Wire)?;
            self.pending = false;
            return Ok(Some(reply));
        }
        Ok(None)
    }
}
