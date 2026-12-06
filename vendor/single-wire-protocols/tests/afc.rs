//! Regression: AFC must not accidentally use SCP framing. This scheduled
//! source uses Samsung's ping-only receive path, not the SCP source simulator.
//! Golden transmit edges include the parity extension and immediate release.
use single_wire_protocols::afc::{
    Adapter, Detection, Session, Voltage, request, request_byte, reset,
};
use single_wire_protocols::{Error, Transport, control::RequestError};
use std::ops::Range;

// Independent reference timing from afc_charger_intf.c/.h, in microseconds.
const UI: u32 = 160;
const QUARTER: u32 = 40;
const MPING: u32 = 2_560;
const SKIP: u32 = 2_000;
const FINAL_GAP: u32 = 200;
const RESET: u32 = 16_000;
// Conservative implementation guard: 100 UI released before reset.
const RECOVERY: u32 = 16_000;

type Edge = (u32, Option<bool>);

#[derive(Default)]
struct Source {
    now: u32,
    level: Option<bool>,
    pulses: Vec<Range<u32>>,
    driven: Vec<Edge>,
    fail_drive: Option<usize>,
    sample_cost: u32,
    stretch_sync: bool,
    stall_tx_once: bool,
    stall_rx_once: bool,
}

impl Source {
    fn scheduled(width: u32, response_delay: u32) -> Self {
        let first = MPING + response_delay;
        // First slave ping, UI idle, 3 quarter-UI start pulses, 8 bits,
        // parity + quarter-UI extension, 2 quarter-UI end pulses, MPING.
        let second = first + width + UI + 3 * QUARTER + 9 * UI + 3 * QUARTER + MPING + UI;
        let third = second + width + SKIP + UI;
        let fourth = third + width + FINAL_GAP + MPING + UI;
        Self {
            pulses: [first, second, third, fourth]
                .map(|start| start..start + width)
                .into(),
            ..Self::default()
        }
    }

    /// r290: the adapter answers the request with `bytes` (Samsung's
    /// `V_I` reply: an echo, or its supported list) one UI after its second
    /// slave ping, at bit time `ui`, with `gap` µs low between bytes; the
    /// third slave ping follows one UI after the last end sync.
    fn replying(bytes: &[u8], ui: u32, gap: u32) -> Self {
        let width = 16 * UI;
        let first = MPING + UI;
        let second = first + width + UI + 3 * QUARTER + 9 * UI + 3 * QUARTER + MPING + UI;
        let (data, end) = reply_pulses(second + width + UI, bytes, ui, gap);
        let third = end + UI;
        let fourth = third + width + FINAL_GAP + MPING + UI;
        let mut pulses: Vec<Range<u32>> = [first, second, third, fourth]
            .map(|start| start..start + width)
            .into();
        pulses.extend(data);
        Self {
            pulses,
            ..Self::default()
        }
    }

    fn assert_released(&self) {
        assert_eq!(self.level, None);
        assert_eq!(self.driven.last().map(|(_, level)| *level), Some(None));
    }
}

impl Transport for Source {
    type Error = ();

    fn drive(&mut self, level: Option<bool>) -> Result<(), ()> {
        let index = self.driven.len();
        self.driven.push((self.now, level));
        // A failed drive may have changed the output: cleanup must release it.
        self.level = level;
        if self.fail_drive == Some(index) {
            return Err(());
        }
        assert!(level.is_none() || !self.pulses.iter().any(|pulse| pulse.contains(&self.now)));
        Ok(())
    }

    fn sample(&mut self) -> Result<bool, ()> {
        assert_eq!(self.level, None, "sample only with the master released");
        self.now += self.sample_cost;
        Ok(self.pulses.iter().any(|pulse| pulse.contains(&self.now)))
    }

    fn now_us(&self) -> u32 {
        self.now
    }

    fn delay_us(&mut self, us: u32) {
        // Inject one scheduler pause, either while transmitting the initial
        // ping or before the first receive sample. Later retries are silent.
        if (self.stall_tx_once && self.level == Some(true))
            || (self.stall_rx_once && self.level.is_none() && self.now >= MPING)
        {
            self.stall_tx_once = false;
            self.stall_rx_once = false;
            // A 1 ms pause exceeds both the transmit and sample budgets.
            self.now += 1_000;
        }
        self.now += us;
        if self.stretch_sync && us == QUARTER && self.level.is_some() {
            // Exceeds the shared physical timing guard's 4 µs sync slack.
            self.now += 5;
        }
    }
}

/// r290: the high intervals of a framed reply starting at `at`: per byte
/// ¼-UI high/low sync pulses (a third high one when bit 7 is low, as the
/// master's own send), eight MSB-first bits, odd parity extended by ¼ UI,
/// then the high/low ¼-UI end sync and `gap` µs low. Returns the pulses and
/// where the reply ends.
fn reply_pulses(mut at: u32, bytes: &[u8], ui: u32, gap: u32) -> (Vec<Range<u32>>, u32) {
    let quarter = ui / 4;
    let mut segments: Vec<(bool, u32)> = Vec::new();
    for &byte in bytes {
        segments.extend([(true, quarter), (false, quarter)]);
        if byte & 0x80 == 0 {
            segments.push((true, quarter));
        }
        for bit in (0..8).rev() {
            segments.push((byte & (1 << bit) != 0, ui));
        }
        let parity = byte.count_ones() % 2 == 0;
        segments.push((parity, ui + quarter));
        segments.extend([(true, quarter), (false, quarter)]);
        if gap > 0 {
            segments.push((false, gap));
        }
    }
    let mut pulses = Vec::new();
    for (high, len) in segments {
        if high {
            pulses.push(at..at + len);
        }
        at += len;
    }
    (pulses, at)
}

fn golden(source: &Source, bits: [bool; 8], parity: bool) -> Vec<Edge> {
    let mut edges = vec![(0, Some(true)), (MPING, Some(false)), (MPING, None)];
    let first_end = source.pulses[0].end;
    let mut at = first_end + UI;
    for high in [true, false, true] {
        edges.push((at, Some(high)));
        at += QUARTER;
    }
    for high in bits {
        edges.push((at, Some(high)));
        at += UI;
    }
    // Odd parity: every request here carries an odd number of ones (0x79
    // has five), so the parity bit is low. It is a parameter because a
    // different V12 current code can flip it. The parity bit is extended
    // by a quarter UI at the same level.
    edges.push((at, Some(parity)));
    at += UI;
    for high in [parity, true, false] {
        edges.push((at, Some(high)));
        at += QUARTER;
    }
    edges.extend([
        (at, Some(true)),
        (at + MPING, Some(false)),
        (at + MPING, None),
    ]);
    at = source.pulses[2].end + FINAL_GAP;
    edges.extend([
        (at, Some(true)),
        (at + MPING, Some(false)),
        (at + MPING, None),
    ]);
    edges.push((source.pulses[3].end, None));
    edges
}

#[test]
fn requests_match_reference_edges_without_requiring_a_reply_byte() {
    for (voltage, bits, parity) in [
        (
            Voltage::V5,
            [false, false, false, false, true, false, false, false],
            false,
        ),
        (
            Voltage::V9,
            [false, true, false, false, false, true, true, false],
            false,
        ),
        // fnb58 extension: 0x79 (voltage code 7, current code 9) — the
        // bits below are 0x79 MSB first; five ones, so parity stays low.
        (
            Voltage::V12,
            [false, true, true, true, true, false, false, true],
            false,
        ),
    ] {
        let mut source = Source::scheduled(16 * UI, UI);
        let expected = golden(&source, bits, parity);
        assert_eq!(request(&mut source, voltage), Ok(()));
        assert_eq!(source.driven, expected);
        source.assert_released();
    }
}

#[test]
fn the_12v_extension_decodes_on_the_reference_bytes_layout() {
    // The layout is pinned by the two reference requests, not assumed:
    // HiSilicon's V_I_Byte (NXP FTF 2016, slide 23 — "16 voltages (5-20V)
    // and 16 current levels (0.75-3A)") puts the voltage code (5 V + code)
    // in the high nibble and the current code (0.75 A + 0.15 A × code) in
    // the low one.
    let decode = |byte: u8| (5 + (byte >> 4) as u16, 750 + u16::from(byte & 0x0f) * 150);
    assert_eq!(decode(0x08), (5, 1_950)); // Samsung's 5 V / 2 A request
    assert_eq!(decode(0x46), (9, 1_650)); // Samsung's 9 V / 1.67 A request
    // r290: the byte the bench adapter echoes for 12 V (2.1 A).
    assert_eq!(decode(0x79), (12, 2_100));

    // The request the crate drives for V12 is that byte, read back from
    // the transport's own record: the master ping leaves three edges
    // (high, low, released), then three quarter-UI start pulses precede
    // the eight data bits.
    let mut source = Source::scheduled(16 * UI, UI);
    assert_eq!(request(&mut source, Voltage::V12), Ok(()));
    let levels: Vec<Option<bool>> = source.driven.iter().map(|(_, level)| *level).collect();
    let start = 3 + 3;
    let mut byte = 0u8;
    for high in &levels[start..start + 8] {
        byte = (byte << 1) | u8::from(*high == Some(true));
    }
    assert_eq!(byte, 0x79);
}

#[test]
fn the_12v_extension_round_trips_through_the_session() {
    assert_eq!(Voltage::ALL.len(), 3);
    assert_eq!(Voltage::V12.millivolts(), 12_000);
    assert_eq!(Voltage::from_millivolts(12_000), Some(Voltage::V12));
    assert_eq!(Voltage::from_millivolts(11_000), None);

    let mut session = Session::start(Adapter, Voltage::V9);
    let mut source = Source::scheduled(16 * UI, UI);
    session.poll(&mut source).unwrap();
    session.set(Voltage::V12).unwrap();
    assert_eq!(session.output(), Voltage::V12);
    let mut source = Source::scheduled(16 * UI, UI);
    session.poll(&mut source).unwrap();
    assert_eq!(
        source.driven,
        golden(
            &source,
            [false, true, true, true, true, false, false, true],
            false
        )
    );
    source.assert_released();
}

#[test]
fn accepts_afc_ping_limits_and_the_seventh_response_sample() {
    // These widths are valid AFC but rejected by SCP's 2304–2816 µs gate.
    // The reference checks high before its timeout counter: sample seven
    // must still be accepted, not mistaken for an absent charger.
    for width in [5 * UI, 20 * UI] {
        for response_delay in [UI, 6 * UI, 7 * UI] {
            let mut source = Source::scheduled(width, response_delay);
            assert_eq!(request(&mut source, Voltage::V5), Ok(()));
            source.assert_released();
        }
    }
}

#[test]
fn reference_ui_polling_ignores_a_short_turnaround_high() {
    let mut source = Source::scheduled(16 * UI, UI);
    // The reference waits one UI before sampling after each master ping.
    // A short high during bus turnaround is not a slave response.
    source.pulses.push(MPING + 1..MPING + QUARTER);
    assert_eq!(request(&mut source, Voltage::V5), Ok(()));
    source.assert_released();

    let mut silent = Source {
        pulses: std::iter::once(MPING + 1..MPING + QUARTER).collect(),
        ..Source::default()
    };
    assert_eq!(request(&mut silent, Voltage::V5), Err(Error::Timeout));
    silent.assert_released();
}

#[test]
fn reference_width_counter_accepts_a_fractional_five_count_ping() {
    let mut source = Source::scheduled(16 * UI, UI);
    // afc_recv_Sping counts delayed samples, not exact microseconds: a
    // pulse ending just after count four is accepted at count five.
    source.pulses[0].end = source.pulses[0].start + 4 * UI + 1;
    // Later replies follow the command sent after observing that fifth
    // sample, eleven UI earlier than the nominal sixteen-count fixture.
    for pulse in &mut source.pulses[1..] {
        pulse.start -= 11 * UI;
        pulse.end -= 11 * UI;
    }
    assert_eq!(request(&mut source, Voltage::V5), Ok(()));
    source.assert_released();
}

#[test]
fn reference_postincrement_accepts_the_twenty_first_width_count() {
    let mut source = Source::scheduled(21 * UI, UI);
    assert_eq!(request(&mut source, Voltage::V5), Ok(()));
    source.assert_released();
}

#[test]
fn each_slave_ping_must_still_pass_the_reference_count_limits() {
    for ping in 0..4 {
        for width in [4 * UI, 22 * UI] {
            let mut source = Source::scheduled(16 * UI, UI);
            source.pulses.truncate(ping + 1);
            source.pulses[ping].end = source.pulses[ping].start + width;
            assert_eq!(request(&mut source, Voltage::V5), Err(Error::Framing));
            source.assert_released();
        }
    }
}

#[test]
fn response_data_is_skipped_and_the_third_ping_may_already_be_high() {
    let mut source = Source::scheduled(16 * UI, UI);
    let second_end = source.pulses[1].end;
    // Arbitrary data pulses in the reply interval, not a framed byte.
    source.pulses.extend([
        second_end + 40..second_end + 80,
        second_end + 120..second_end + 200,
    ]);
    // r290: the reply is captured instead of skipped; a ping that starts
    // where the reference's 2 ms skip would already be inside it still
    // closes the capture, and the garbage is reported, not fatal.
    source.pulses[2].start = second_end + 1_600;
    let reply = request_byte(&mut source, Voltage::V9.byte()).unwrap();
    assert!(!reply.decoded());
    assert_eq!(reply.ping_at(), 1_600);
    source.assert_released();
}

#[test]
fn silent_sources_retry_but_partial_or_invalid_replies_never_become_silence() {
    let mut silent = Source::default();
    assert_eq!(request(&mut silent, Voltage::V5), Err(Error::Timeout));
    assert_eq!(
        silent
            .driven
            .iter()
            .filter(|(_, level)| *level == Some(true))
            .count(),
        3
    );
    silent.assert_released();

    for first_width in [4 * UI, 16 * UI, 21 * UI] {
        let mut partial = Source::scheduled(16 * UI, UI);
        partial.pulses.truncate(1);
        partial.pulses[0].end = partial.pulses[0].start + first_width;
        // The following attempts are entirely silent. Earlier activity must
        // still leave support unverified, not turn it into "NO AFC".
        assert_eq!(request(&mut partial, Voltage::V5), Err(Error::Framing));
        partial.assert_released();
    }
}

#[test]
fn local_timing_failures_survive_later_silent_retries() {
    let mut source = Source {
        stall_tx_once: true,
        ..Source::default()
    };
    assert_eq!(request(&mut source, Voltage::V5), Err(Error::Timing));
    source.assert_released();
}

#[test]
fn receive_preemption_cannot_silently_shift_ping_sample_counts() {
    let mut source = Source::scheduled(16 * UI, UI);
    source.pulses.truncate(1);
    source.stall_rx_once = true;
    assert_eq!(request(&mut source, Voltage::V5), Err(Error::Timing));
    // Only the three retrying master pings; never send command data based
    // on the first response's shortened, shifted sample count.
    assert_eq!(
        source
            .driven
            .iter()
            .filter(|(_, level)| *level == Some(true))
            .count(),
        3
    );
    source.assert_released();
}

#[test]
fn transport_and_timing_failures_release_the_line() {
    for fail_drive in [0, 3] {
        let mut source = Source::scheduled(16 * UI, UI);
        source.fail_drive = Some(fail_drive);
        assert_eq!(request(&mut source, Voltage::V9), Err(Error::Transport(())));
        source.assert_released();
    }
    let mut slow = Source {
        sample_cost: 9,
        ..Source::default()
    };
    assert_eq!(request(&mut slow, Voltage::V5), Err(Error::Timing));
    slow.assert_released();

    let mut stretched = Source::scheduled(16 * UI, UI);
    // No command or closing master ping follows the damaged first sync.
    stretched.pulses.truncate(1);
    stretched.stretch_sync = true;
    assert_eq!(request(&mut stretched, Voltage::V5), Err(Error::Timing));
    stretched.assert_released();
}

#[test]
fn reset_uses_a_100_ui_pulse_and_releases_even_after_a_drive_error() {
    let mut source = Source {
        // A previous aborted response is still driving the bus. Reset must
        // leave it alone until the recovery interval has elapsed.
        pulses: std::iter::once(0..8_000).collect(),
        ..Source::default()
    };
    assert_eq!(reset(&mut source), Ok(()));
    assert_eq!(
        source.driven,
        [
            (0, None),
            (RECOVERY, Some(true)),
            (RECOVERY + RESET, Some(false)),
            (RECOVERY + RESET, None),
        ]
    );
    source.assert_released();
    for fail_drive in [0, 1, 2] {
        let mut source = Source {
            fail_drive: Some(fail_drive),
            ..Source::default()
        };
        assert_eq!(reset(&mut source), Err(Error::Transport(())));
        source.assert_released();
    }
}

#[test]
fn detection_and_session_only_send_explicitly_queued_requests() {
    let mut detection = Detection::new();
    assert!(!detection.answered());
    let mut source = Source::scheduled(16 * UI, UI);
    assert_eq!(detection.poll(&mut source), Ok(Some(Adapter)));
    assert!(detection.answered());
    assert_eq!(
        source.driven,
        golden(
            &source,
            [false, false, false, false, true, false, false, false],
            false
        )
    );

    let mut session = Session::start(Adapter, Voltage::V9);
    assert_eq!(session.set(Voltage::V5), Err(RequestError::Busy));
    let mut source = Source::scheduled(16 * UI, UI);
    session.poll(&mut source).unwrap();
    assert!(!session.busy());
    let count = source.driven.len();
    session.poll(&mut source).unwrap();
    assert_eq!(source.driven.len(), count);
    session.stop();
    assert_eq!(session.output(), Voltage::V5);
    assert!(session.busy());
    let mut source = Source::scheduled(16 * UI, UI);
    session.poll(&mut source).unwrap();
    assert_eq!(
        source.driven,
        golden(
            &source,
            [false, false, false, false, true, false, false, false],
            false
        )
    );
}

#[test]
fn an_echoed_single_byte_is_decoded_and_accepted() {
    // The EP-TA200 shape: the 9 V request echoed. The driven edges stay the
    // reference's, and 9 V behaviour is unchanged.
    let mut source = Source::replying(&[0x46], UI, 0);
    let expected = golden(
        &source,
        [false, true, false, false, false, true, true, false],
        false,
    );
    let reply = request_byte(&mut source, Voltage::V9.byte()).unwrap();
    assert_eq!(source.driven, expected);
    source.assert_released();
    assert!(reply.decoded());
    assert_eq!(reply.bytes(), [0x46]);
    assert!(reply.accepted(0x46));
    assert!(!reply.edges().is_empty());

    // request() still wraps it.
    let mut source = Source::replying(&[0x46], UI, 0);
    assert_eq!(request(&mut source, Voltage::V9), Ok(()));
}

#[test]
fn a_capability_list_longer_than_the_old_2ms_skip_is_decoded_not_accepted() {
    // Samsung's set_afc_charger_handshaking: a reply whose first byte is not
    // the request is the adapter's list. Three bytes run ~5 ms, past the
    // reference's 2 ms skip that used to end in Framing.
    for (ui, gap) in [(UI, 0), (UI, UI), (150, 0), (170, 2 * UI)] {
        let mut source = Source::replying(&[0x08, 0x46, 0x79], ui, gap);
        let reply = request_byte(&mut source, Voltage::V12.byte()).unwrap();
        source.assert_released();
        assert!(reply.decoded(), "ui {ui} gap {gap}: {:?}", reply.bytes());
        assert_eq!(reply.bytes(), [0x08, 0x46, 0x79]);
        assert!(!reply.accepted(0x75));
        assert_eq!(reply.find_voltage_code(Voltage::V9.code()), Some(0x46));
        assert_eq!(reply.find_voltage_code(Voltage::V12.code()), Some(0x79));
        assert_eq!(reply.find_voltage_code(0x0a), None);
    }

    // A full 16-byte list, long high runs included (0x7f, 0xff with its
    // high parity bit: 9.5 UI high, not a slave ping).
    let list = [
        0x08, 0x46, 0x79, 0x7f, 0xff, 0x00, 0x55, 0xaa, 0x01, 0x80, 0x10, 0x20, 0x33, 0x44, 0x5a,
        0x7e,
    ];
    let mut source = Source::replying(&list, UI, 0);
    let reply = request_byte(&mut source, 0x75).unwrap();
    source.assert_released();
    assert!(reply.decoded());
    assert_eq!(reply.bytes(), list);
    assert!(!reply.overflow());

    // Coarser polling (a 6 µs conversion per sample) still decodes.
    let mut source = Source::replying(&[0x08, 0x46, 0x79], UI, UI);
    source.sample_cost = 6;
    let reply = request_byte(&mut source, 0x75).unwrap();
    assert!(reply.decoded());
    assert_eq!(reply.bytes(), [0x08, 0x46, 0x79]);
}

#[test]
fn the_12v_selection_resends_the_offered_7x_byte() {
    // An adapter that lists its bytes instead of echoing ours (Samsung's
    // handshaking): several 12 V entries, the highest current code wins.
    let mut source = Source::replying(&[0x08, 0x46, 0x72, 0x7a, 0x93], UI, UI);
    let mut session = Session::start(Adapter, Voltage::V12);
    assert_eq!(session.byte(), 0x79);
    let reply = session.poll(&mut source).unwrap().unwrap();
    assert!(reply.decoded() && !reply.accepted(0x79));
    let offer = reply.find_voltage_code(Voltage::V12.code()).unwrap();
    assert_eq!(offer, 0x7a);

    // Re-send it through the session; the adapter now echoes it.
    session.set_byte(Voltage::V12, offer).unwrap();
    let mut source = Source::replying(&[0x7a], UI, 0);
    let reply = session.poll(&mut source).unwrap().unwrap();
    assert!(reply.decoded() && reply.accepted(0x7a));
    assert_eq!(session.output(), Voltage::V12);
    assert_eq!(session.byte(), 0x7a);
    // 0x7a = 0111_1010: five ones, parity low.
    assert_eq!(
        source.driven,
        golden(
            &source,
            [false, true, true, true, true, false, true, false],
            false
        )
    );
    // Later repeats send the stored byte; a retarget resets it.
    assert!(session.poll(&mut source).unwrap().is_none());
    session.set(Voltage::V9).unwrap();
    assert_eq!(session.byte(), 0x46);
    session.applied(0x47);
    assert_eq!(session.byte(), 0x47);
}

#[test]
fn undecodable_or_missing_reply_data_still_completes_the_exchange() {
    // Garbage between the pings: Ok, but not decoded (and its edges kept).
    let mut source = Source::scheduled(16 * UI, UI);
    let second_end = source.pulses[1].end;
    source.pulses.extend([second_end + 300..second_end + 330]);
    let reply = request_byte(&mut source, 0x46).unwrap();
    assert!(!reply.decoded());
    assert_eq!(reply.edges().len(), 2);
    source.assert_released();

    // No reply data at all: Ok, nothing decoded.
    let mut source = Source::scheduled(16 * UI, UI);
    let reply = request_byte(&mut source, 0x46).unwrap();
    assert!(!reply.decoded());
    assert!(reply.bytes().is_empty() && reply.edges().is_empty());
    assert!(!reply.accepted(0x46));
}

#[test]
fn reply_data_without_a_closing_ping_is_framing_after_the_capture_cap() {
    let mut source = Source::scheduled(16 * UI, UI);
    let second_end = source.pulses[1].end;
    source.pulses.truncate(2);
    // A 50 ms square wave of one-UI pulses, never a slave ping.
    for k in 0..160 {
        let at = second_end + UI + k * 2 * UI;
        source.pulses.push(at..at + UI);
    }
    assert_eq!(request_byte(&mut source, 0x75), Err(Error::Framing));
    source.assert_released();
}
