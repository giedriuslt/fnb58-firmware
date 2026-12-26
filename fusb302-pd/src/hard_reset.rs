//! fnb58 r328: end a PD contract without a running session. The session's own
//! Hard Reset needs a live engine, and a new session starts only at 5 V, so
//! neither can reach a charger still holding a raised voltage.
use embedded_hal_async::{delay::DelayNs, i2c::I2c};

use crate::pd_sniff::{self, Load, VBUS_DEFAULT_MAX_MV};
use crate::register::{self, control3, interrupta, power, reset, switches0, switches1};
use crate::snapshot::ADDRESS;

/// CC samples per line (1 ms apart) before BMC activity makes it undecided.
const SAMPLES: u8 = 10;
/// Section 7.31.10.1: without I_HARDSENT by then it counts as sent.
const COMPLETE_MS: u8 = 5;

/// fnb58 r345: leaving a contract by a detach (both Rd off): the least time the
/// charger gets to see it, and the most it gets to take VBUS away.
pub const DETACH_MIN_MS: u64 = 400;
pub const DETACH_MAX_MS: u64 = 2_500;
/// vSafe0V: at or below it the charger has let go.
pub const SAFE_0V_MV: u32 = 800;

/// fnb58 r345: what the meter does with its Rd off.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detach {
    Wait,
    /// The charger took VBUS away: it starts over as at a plug-in.
    Gone,
    /// VBUS stayed (another supply, or a source that ignores the CC).
    Held,
}

/// `elapsed_ms` since both Rd went off. An unreadable VBUS counts as raised.
pub fn detached(elapsed_ms: u64, vbus_mv: Option<u32>) -> Detach {
    if elapsed_ms < DETACH_MIN_MS {
        Detach::Wait
    } else if vbus_mv.is_some_and(|mv| mv <= SAFE_0V_MV) {
        Detach::Gone
    } else if elapsed_ms < DETACH_MAX_MS {
        Detach::Wait
    } else {
        Detach::Held
    }
}

/// fnb58 r347: whether the charger may still hold our contract (`held`: it had
/// one) when a session ends. Only a Hard Reset, whoever sent it, ends it there;
/// a session that just stops leaves the voltage up.
pub fn still_held(held: bool, reset_sent: bool, reset_received: bool) -> bool {
    held && !reset_sent && !reset_received
}

/// fnb58 r330: least time a charger gets to leave its D+/D- mode once the lines
/// are released, and the most it gets to bring VBUS back to 5 V.
pub const LEGACY_LEAVE_MIN_MS: u64 = 300;
pub const LEGACY_LEAVE_MAX_MS: u64 = 2_000;

/// What a PD request does once a D+/D- trigger has let go of the lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfterLegacy {
    Wait,
    /// The session may start (it does so only at 4.5-5.5 V).
    Start,
    /// VBUS stays up (or unreadable): a direct Hard Reset first.
    Reset,
}

/// `elapsed_ms` since the lines were released.
pub fn after_legacy(elapsed_ms: u64, vbus_mv: Option<u32>) -> AfterLegacy {
    let at_5v = vbus_mv.is_some_and(|mv| (4_500..=VBUS_DEFAULT_MAX_MV).contains(&mv));
    if at_5v && elapsed_ms >= LEGACY_LEAVE_MIN_MS {
        AfterLegacy::Start
    } else if elapsed_ms < LEGACY_LEAVE_MAX_MS {
        AfterLegacy::Wait
    } else {
        AfterLegacy::Reset
    }
}

/// The boot into a legacy trigger page: whether the charger may still hold the
/// old contract. Only after a pure software reset: a power-up means VBUS was
/// gone, and a detach that powers the meter off cannot come here twice.
/// `flags`: CRM CTRLSTS bits 26..=31 (0x02 power-on, 0x04 software).
pub fn check_at_boot(flags: u8) -> bool {
    flags & 0x04 != 0 && flags & 0x02 == 0
}

/// fnb58 r329: attempts without a Hard Reset before a silent charger is given up
/// on charger-only power, ~0.5 s each. Under the 3 s the screen waits for them.
pub const RETRIES: u8 = 4;

/// What to do after a session pass that heard nothing from an attached charger.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Silent {
    /// Start a session again and keep listening.
    Again,
    /// Wake the charger with a Hard Reset.
    Wake,
    GiveUp,
}

/// `reset_pass`: the pass only sent our own Hard Reset, so the charger is just
/// starting over: a second one would make it start over again (~1 s). `woken`:
/// the wake was used. Without `pc_power` the wake is never taken: it switches
/// the meter off, and the target stored for that boot is used up by then.
pub fn after_silence(reset_pass: bool, pc_power: bool, woken: bool, retries: u8) -> Silent {
    if reset_pass {
        Silent::Again
    } else if pc_power {
        if woken { Silent::GiveUp } else { Silent::Wake }
    } else if retries < RETRIES {
        Silent::Again
    } else {
        Silent::GiveUp
    }
}

/// Send Hard Reset Signaling on the CC that carries the charger's Rp, both Rd
/// staying on. Needs the power-on register set and leaves its own: the caller
/// restores the baseline. `None`: no single Rp found, nothing sent.
/// `Some(true)`: the chip confirmed it.
pub async fn send<B: I2c, D: DelayNs>(bus: &mut B, delay: &mut D) -> Result<Option<bool>, B::Error> {
    const RD: u8 = switches0::PDWN1 | switches0::PDWN2;
    let write = async |bus: &mut B, register, value| bus.write(ADDRESS, &[register, value]).await;
    write(
        bus,
        register::POWER,
        power::BANDGAP_WAKE | power::RECEIVER | power::MEASURE | power::OSCILLATOR,
    )
    .await?;
    let mut rp = [false; 2];
    for (rp, meas) in rp.iter_mut().zip([switches0::MEAS_CC1, switches0::MEAS_CC2]) {
        write(bus, register::SWITCHES0, RD | meas).await?;
        for _ in 0..SAMPLES {
            delay.delay_ms(1).await;
            let mut status = [0];
            bus.write_read(ADDRESS, &[register::STATUS0], &mut status).await?;
            if let Some(load) = pd_sniff::load(status[0]) {
                // Above the MDAC level is an Rp too (a 3 A one may be).
                *rp = matches!(load, Load::Rd | Load::Open);
                break;
            }
        }
    }
    let (meas, tx) = match rp {
        [true, false] => (switches0::MEAS_CC1, switches1::TXCC1),
        [false, true] => (switches0::MEAS_CC2, switches1::TXCC2),
        _ => return Ok(None),
    };
    write(bus, register::SWITCHES0, RD | meas).await?;
    write(bus, register::RESET, reset::PD_RESET).await?;
    write(bus, register::SWITCHES1, switches1::SPECREV_2_0 | tx).await?;
    let mut flags = [0];
    bus.write_read(ADDRESS, &[register::INTERRUPTA], &mut flags).await?; // read-clear
    write(
        bus,
        register::CONTROL3,
        control3::n_retries(3) | control3::SEND_HARD_RESET,
    )
    .await?;
    for _ in 0..COMPLETE_MS {
        delay.delay_ms(1).await;
        bus.write_read(ADDRESS, &[register::INTERRUPTA], &mut flags).await?;
        if flags[0] & interrupta::I_HARDSENT != 0 {
            return Ok(Some(true));
        }
    }
    Ok(Some(false))
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use core::convert::Infallible;
    use embedded_hal_async::i2c::{ErrorType, Operation};
    use std::vec::Vec;

    struct Chip {
        /// STATUS0 of each CC; the first `busy` reads show BMC activity.
        cc: [u8; 2],
        busy: u8,
        confirms: bool,
        selected: usize,
        sent: bool,
        writes: Vec<(u8, u8)>,
    }
    impl Chip {
        fn new(cc: [u8; 2]) -> Self {
            Self { cc, busy: 0, confirms: true, selected: 0, sent: false, writes: Vec::new() }
        }
        fn hard_resets(&self) -> usize {
            self.writes
                .iter()
                .filter(|(r, v)| *r == register::CONTROL3 && v & control3::SEND_HARD_RESET != 0)
                .count()
        }
    }
    impl ErrorType for Chip {
        type Error = Infallible;
    }
    impl I2c for Chip {
        async fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Infallible> {
            assert_eq!(address, ADDRESS);
            match operations {
                &mut [Operation::Write(&[register, value])] => {
                    self.writes.push((register, value));
                    if register == register::SWITCHES0 {
                        // Never an open CC: that would be a detach.
                        assert_eq!(value & 0x03, 0x03);
                        self.selected = usize::from(value & switches0::MEAS_CC2 != 0);
                    }
                    if register == register::CONTROL3 {
                        self.sent = true;
                    }
                }
                &mut [Operation::Write(&[register]), Operation::Read(ref mut bytes)] => {
                    bytes[0] = match register {
                        register::STATUS0 if self.busy > 0 => {
                            self.busy -= 1;
                            0x42
                        }
                        register::STATUS0 => self.cc[self.selected],
                        register::INTERRUPTA if self.sent && self.confirms => {
                            interrupta::I_HARDSENT
                        }
                        _ => 0,
                    };
                }
                _ => panic!("unexpected transaction"),
            }
            Ok(())
        }
    }
    struct NoDelay;
    impl DelayNs for NoDelay {
        async fn delay_ns(&mut self, _: u32) {}
    }
    fn send_on(chip: &mut Chip) -> Option<bool> {
        let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
        match core::pin::pin!(send(chip, &mut NoDelay)).poll(&mut cx) {
            core::task::Poll::Ready(result) => result.unwrap(),
            core::task::Poll::Pending => panic!("pending"),
        }
    }
    use core::future::Future;

    #[test]
    fn one_hard_reset_on_the_chargers_cc() {
        for (cc, tx) in [([0x13, 0x10], switches1::TXCC1), ([0x10, 0x02], switches1::TXCC2)] {
            let mut chip = Chip::new(cc);
            assert_eq!(send_on(&mut chip), Some(true));
            assert_eq!(chip.hard_resets(), 1);
            // The PD logic is reset and the driver is on before it goes out.
            let order: Vec<u8> = chip.writes.iter().rev().take(3).map(|(r, _)| *r).collect();
            assert_eq!(order, [register::CONTROL3, register::SWITCHES1, register::RESET]);
            assert_eq!(chip.writes[chip.writes.len() - 2].1, switches1::SPECREV_2_0 | tx);
        }
    }
    #[test]
    fn no_charger_or_two_sources_sends_nothing() {
        for cc in [[0x10, 0x10], [0x13, 0x13]] {
            let mut chip = Chip::new(cc);
            assert_eq!(send_on(&mut chip), None);
            assert_eq!(chip.hard_resets(), 0);
        }
    }
    #[test]
    fn waits_out_traffic_and_survives_a_missing_confirmation() {
        let mut chip = Chip::new([0x13, 0x10]);
        chip.busy = 4;
        chip.confirms = false;
        assert_eq!(send_on(&mut chip), Some(false));
        assert_eq!(chip.hard_resets(), 1);
    }
    #[test]
    fn a_detach_ends_at_0v_after_the_least_time() {
        assert_eq!(detached(0, Some(0)), Detach::Wait);
        assert_eq!(detached(DETACH_MIN_MS - 1, Some(0)), Detach::Wait);
        assert_eq!(detached(DETACH_MIN_MS, Some(SAFE_0V_MV)), Detach::Gone);
        assert_eq!(detached(DETACH_MAX_MS, Some(1)), Detach::Gone);
    }
    #[test]
    fn a_vbus_that_stays_is_waited_for_and_given_up_on() {
        // 5 V too: only a VBUS that fell proves that the contract is over.
        for mv in [Some(SAFE_0V_MV + 1), Some(5_080), Some(15_000), None] {
            assert_eq!(detached(DETACH_MIN_MS, mv), Detach::Wait);
            assert_eq!(detached(DETACH_MAX_MS - 1, mv), Detach::Wait);
            assert_eq!(detached(DETACH_MAX_MS, mv), Detach::Held);
        }
    }
    #[test]
    fn a_contract_outlives_its_session_unless_reset() {
        assert!(still_held(true, false, false));
        for (sent, received) in [(true, false), (false, true), (true, true)] {
            assert!(!still_held(true, sent, received));
        }
        for sent in [false, true] {
            assert!(!still_held(false, sent, false)); // never had one
        }
    }
    #[test]
    fn pd_after_a_legacy_trigger_waits_for_5v_then_resets() {
        // Not at once, even at 5 V: the charger must leave its mode first.
        assert_eq!(after_legacy(0, Some(5_050)), AfterLegacy::Wait);
        assert_eq!(after_legacy(LEGACY_LEAVE_MIN_MS, Some(5_050)), AfterLegacy::Start);
        // Still up, dropped out for a moment, or unreadable: wait, bounded.
        for mv in [Some(9_000), Some(5_501), Some(0), Some(4_499), None] {
            assert_eq!(after_legacy(LEGACY_LEAVE_MAX_MS - 1, mv), AfterLegacy::Wait);
            assert_eq!(after_legacy(LEGACY_LEAVE_MAX_MS, mv), AfterLegacy::Reset);
        }
        assert_eq!(after_legacy(LEGACY_LEAVE_MAX_MS, Some(5_050)), AfterLegacy::Start);
    }
    #[test]
    fn no_second_reset_after_our_own() {
        for pc_power in [true, false] {
            assert_eq!(after_silence(true, pc_power, false, 0), Silent::Again);
        }
        // Still silent in the pass that listened: one wake, on PC power only.
        assert_eq!(after_silence(false, true, false, 0), Silent::Wake);
        assert_eq!(after_silence(false, true, true, 0), Silent::GiveUp);
    }
    #[test]
    fn charger_only_power_retries_without_a_reset_and_ends() {
        for woken in [true, false] {
            for retries in 0..RETRIES {
                assert_eq!(after_silence(false, false, woken, retries), Silent::Again);
            }
            assert_eq!(after_silence(false, false, woken, RETRIES), Silent::GiveUp);
        }
    }
    #[test]
    fn boot_check_only_after_a_software_reset() {
        assert!(check_at_boot(0x04) && check_at_boot(0x05));
        assert!(!check_at_boot(0x02) && !check_at_boot(0x03));
        assert!(!check_at_boot(0x06)); // power-up: never twice in a row
        assert!(!check_at_boot(0x08) && !check_at_boot(0));
    }
}
