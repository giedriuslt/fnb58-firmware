//! Receive-only passthrough sniffer (`docs/SAFETY.md`). Starts only from the
//! verified passive release (SWITCHES0=00, `pd_cc::Passive`).
//! fnb58 r282: or from the power-on set with Rd on (SWITCHES0=PDWN1|PDWN2),
//! the boot offer listener; the pull-downs then stay on in every write.
//!
//! fnb58 r319: that listener can drop its Rd and put it back while receiving
//! (`release_pulldowns`/`restore_pulldowns`): one SWITCHES0 write each, no flush.
//!
//! fnb58 r351: and look at the CC without the charger's Rp (`other_cc`): Rd there
//! gives way to the 80 uA Rp for ~2 ms, the charger's CC keeps its Rd throughout.
//!
//! Write allowlist: POWER 07/09, SWITCHES0 04/08 (measure CC1/CC2; no Rd, Rp or
//! VCONN; the two exceptions above), one CONTROL1 RX_FLUSH, one RESET PD_RESET (fnb58 r322; it sends
//! nothing and leaves the CC switches alone), and once CONTROL0 INT_MASK and MASK
//! (fnb58 r348, `ActiveSniffer::enable_interrupt`; TX_START stays 0). SWITCHES1
//! (AUTO_CRC, TXCC), CONTROL2 (TOGGLE), CONTROL3 (Hard Reset), MEASURE, MASKA/B
//! and the FIFO are never written, so the tester never transmits or acknowledges
//! (no GoodCRC). Errors/cancellation halt without retry or cleanup writes.
use crate::pd_sniff;
use crate::register::{
    self, STATUS0, control0, control1, interrupt, interrupta, interruptb, power, status1, switches0,
};
use crate::{config as pd_cc, service as pd_service, snapshot as pd};
use embedded_hal_async::{delay::DelayNs, i2c::I2c};
use pd_cc::ConfigRegister;

#[derive(Debug, PartialEq, Eq)]
pub enum Error<E> {
    Stopped,
    /// Both quiet STATUS0 samples, CC1 then CC2; no unambiguous active pin.
    Orientation([u8; 2]),
    /// STATUS1 after the flush: not RX/TX empty, or full/fault bits set.
    Boundary {
        status: u8,
    },
    Config(pd_cc::Error<E>),
    /// Periodic read-only check found a configuration byte changed.
    Drift {
        register: u8,
        value: u8,
    },
    Rx(pd_service::Error<E>),
}

/// fnb58 r282: the Rd pull-downs the start configuration carries in
/// SWITCHES0 (index 1). The passthrough sniffer starts from the released
/// set (00: none); the boot offer listener starts from the power-on set
/// (PDWN1|PDWN2) and keeps both Rd on throughout, so the charger keeps
/// seeing a sink and VBUS stays up. Either way nothing is ever transmitted
/// or acknowledged (SWITCHES1/AUTO_CRC is never written).
pub const fn pulldowns(baseline: [u8; 11]) -> u8 {
    baseline[1] & (switches0::PDWN1 | switches0::PDWN2)
}

/// Configuration while listening: passive values plus measure/receiver power.
pub const fn listening(baseline: [u8; 11], cc: u8) -> [u8; 11] {
    let mut values = baseline;
    // Indices follow `snapshot::REGISTERS`: 1 is SWITCHES0, 7 is POWER.
    values[1] = pulldowns(baseline)
        | if cc == 1 {
            switches0::MEAS_CC1
        } else {
            switches0::MEAS_CC2
        };
    values[7] = power::BANDGAP_WAKE | power::RECEIVER | power::MEASURE;
    values
}

/// One sniffer per boot: `start` consumes it, so it cannot be started twice.
pub struct Sniffer {
    baseline: [u8; 11],
    measure: u8,
}

/// Why `start` failed, with what it observed before failing.
#[derive(Debug, PartialEq, Eq)]
pub struct StartFailure<E> {
    pub error: Error<E>,
    /// A write was attempted and the full listening configuration is not verified.
    pub unverified: bool,
    pub cc_status: Option<[u8; 2]>,
    /// Read-clear flags acknowledged during start, OR-latched.
    pub flags: [u8; 3],
}

/// What `start` has observed so far, kept whether or not it succeeds.
#[derive(Default)]
struct Evidence {
    unverified: bool,
    cc_status: Option<[u8; 2]>,
    acknowledged: [u8; 3],
}
impl Evidence {
    async fn write<B: I2c>(
        &mut self,
        bus: &mut B,
        register: ConfigRegister,
        value: u8,
    ) -> Result<(), Error<B::Error>> {
        self.unverified = true; // before the write await, even if NACKed/cancelled
        pd_cc::write_checked(bus, register, value)
            .await
            .map_err(Error::Config)
    }
}

async fn read<B: I2c>(bus: &mut B, register: u8) -> Result<u8, Error<B::Error>> {
    let mut byte = [0];
    bus.write_read(pd::ADDRESS, &[register], &mut byte)
        .await
        .map_err(|source| Error::Config(pd_cc::Error::Bus { register, source }))?;
    Ok(byte[0])
}

/// The first snapshot register that differs from `expected`, with its value.
async fn mismatch<B: I2c>(
    bus: &mut B,
    expected: [u8; 11],
) -> Result<Option<(u8, u8)>, Error<B::Error>> {
    let snapshot = pd::snapshot(bus).await.map_err(|f| {
        Error::Config(pd_cc::Error::Bus {
            register: f.register,
            source: f.source,
        })
    })?;
    Ok(expected
        .iter()
        .zip(snapshot.values)
        .zip(pd::REGISTERS)
        .find(|((expected, value), _)| *expected != value)
        .map(|((_, value), register)| (register, value)))
}

impl Sniffer {
    pub const fn once(baseline: [u8; 11], measure: u8) -> Self {
        Self { baseline, measure }
    }
    /// Orientation, clean FIFO boundary, then listen on the active CC.
    /// `released` is the verified post-release snapshot.
    pub async fn start<B: I2c, D: DelayNs>(
        self,
        bus: &mut B,
        delay: &mut D,
        released: pd::Snapshot,
    ) -> Result<ActiveSniffer, StartFailure<B::Error>> {
        let mut evidence = Evidence::default();
        match self.listen(&mut evidence, bus, delay, released).await {
            Ok((selected, cc_status)) => Ok(ActiveSniffer {
                receiver: pd_service::Receiver::for_sniffer(),
                acknowledged: evidence.acknowledged,
                cc_status,
                selected,
                baseline: self.baseline,
                stopped: false,
            }),
            Err(error) => Err(StartFailure {
                error,
                unverified: evidence.unverified,
                cc_status: evidence.cc_status,
                flags: evidence.acknowledged,
            }),
        }
    }
    /// The verified start sequence; returns the selected CC and both CC samples.
    async fn listen<B: I2c, D: DelayNs>(
        &self,
        evidence: &mut Evidence,
        bus: &mut B,
        delay: &mut D,
        released: pd::Snapshot,
    ) -> Result<(u8, [u8; 2]), Error<B::Error>> {
        for (i, expected) in self.baseline.into_iter().enumerate() {
            if released.values[i] != expected {
                return Err(Error::Config(pd_cc::Error::Baseline {
                    register: pd::REGISTERS[i],
                    value: released.values[i],
                }));
            }
        }
        let measure = read(bus, register::MEASURE).await?;
        if measure != self.measure {
            return Err(Error::Config(pd_cc::Error::Baseline {
                register: register::MEASURE,
                value: measure,
            }));
        }
        // Measure block + references (also powers the receiver; flushed below).
        evidence
            .write(
                bus,
                ConfigRegister::Power,
                power::BANDGAP_WAKE | power::RECEIVER | power::MEASURE,
            )
            .await?;
        let mut cc = [0; 2];
        for (i, switches) in [switches0::MEAS_CC1, switches0::MEAS_CC2]
            .into_iter()
            .enumerate()
        {
            evidence
                .write(
                    bus,
                    ConfigRegister::Switches0,
                    pulldowns(self.baseline) | switches,
                )
                .await?;
            delay.delay_ms(10).await; // nominal settling; comparator levels only
            cc[i] = read(bus, STATUS0).await?;
        }
        evidence.cc_status = Some(cc);
        let selected = pd_sniff::orientation(cc).ok_or(Error::Orientation(cc))?;
        // Keep receiver/references OFF while clocking the flush.
        evidence
            .write(
                bus,
                ConfigRegister::Power,
                power::OSCILLATOR | power::BANDGAP_WAKE,
            )
            .await?;
        // fnb58 r322: once a Hard Reset was received the PHY's PD logic hears
        // nothing more until PD_RESET, whatever else is written, and an MCU
        // reset does not clear that. Self-clearing, so not read back.
        bus.write(pd::ADDRESS, &[register::RESET, register::reset::PD_RESET])
            .await
            .map_err(|source| {
                Error::Config(pd_cc::Error::Bus {
                    register: register::RESET,
                    source,
                })
            })?;
        evidence
            .write(bus, ConfigRegister::Control1Flush, control1::RX_FLUSH)
            .await?;
        let status = read(bus, register::STATUS1).await?;
        if status & status1::FIFOS_AND_FAULTS != status1::IDLE {
            return Err(Error::Boundary { status });
        }
        for (i, register) in register::INTERRUPTS.into_iter().enumerate() {
            evidence.acknowledged[i] |= read(bus, register).await?;
        }
        let acknowledged = evidence.acknowledged;
        if acknowledged[0] & interrupta::I_HARDRST != 0 {
            return Err(Error::Rx(pd_service::Error::HardReset));
        }
        if acknowledged[0] & interrupta::I_OCP_TEMP != 0 {
            return Err(Error::Rx(pd_service::Error::PhyFault));
        }
        if acknowledged[0] & interrupta::TX_OR_TOGGLE != 0
            || acknowledged[1] & interruptb::I_GCRCSENT != 0
            || acknowledged[2] & interrupt::I_COLLISION != 0
        {
            return Err(Error::Rx(pd_service::Error::UnexpectedTransmission));
        }
        evidence
            .write(
                bus,
                ConfigRegister::Switches0,
                pulldowns(self.baseline)
                    | if selected == 1 {
                        switches0::MEAS_CC1
                    } else {
                        switches0::MEAS_CC2
                    },
            )
            .await?;
        evidence
            .write(
                bus,
                ConfigRegister::Power,
                power::BANDGAP_WAKE | power::RECEIVER | power::MEASURE,
            )
            .await?;
        if let Some((register, value)) = mismatch(bus, listening(self.baseline, selected)).await? {
            return Err(Error::Config(pd_cc::Error::Verify { register, value }));
        }
        Ok((selected, cc))
    }
}

/// fnb58 r319: [`ActiveSniffer::cc_load`] takes at most this many STATUS0
/// samples, [`LOAD_SAMPLE_US`] apart, and wants two equal quiet ones in a row.
/// At 100 kHz I2C (~0.4 ms per read) that is ~5.5 ms at worst, ~2 ms usually.
pub const LOAD_SAMPLES: usize = 6;
pub const LOAD_SAMPLE_US: u32 = 500;

/// fnb58 r351: [`ActiveSniffer::other_cc`] takes at most this many STATUS0 samples
/// per level and wants two equal quiet ones in a row.
pub const OTHER_SAMPLES: usize = 4;
pub const OTHER_SAMPLE_US: u32 = 100;

/// A started sniffer, listening on `selected`. Any error or cancellation of
/// `poll`/`check` stops it for good.
pub struct ActiveSniffer {
    receiver: pd_service::Receiver,
    acknowledged: [u8; 3],
    cc_status: [u8; 2],
    selected: u8,
    baseline: [u8; 11],
    stopped: bool,
}
impl ActiveSniffer {
    pub fn selected(&self) -> u8 {
        self.selected
    }
    pub fn cc_status(&self) -> [u8; 2] {
        self.cc_status
    }
    /// Read-clear flags observed so far, OR-latched (not event counts).
    pub fn flags(&mut self) -> [u8; 3] {
        for (known, received) in self
            .acknowledged
            .iter_mut()
            .zip(self.receiver.take_acknowledged())
        {
            *known |= received;
        }
        self.acknowledged
    }
    /// One receive poll, then one read-only STATUS0 sample for the Rp indicator.
    pub async fn poll<B: I2c>(
        &mut self,
        bus: &mut B,
    ) -> Result<(pd_service::Outcome, u8), Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.stopped = true; // persistent halt if this future is cancelled
        let result = self.receiver.poll(bus).await;
        self.flags(); // account observed flags even if a later operation failed
        let outcome = result.map_err(Error::Rx)?;
        let status0 = read(bus, STATUS0).await?;
        self.stopped = false;
        Ok((outcome, status0))
    }
    /// One read-only STATUS1 sample: whether a full [`Self::poll`] is needed
    /// now, because a message is arriving or a FIFO or fault bit is set. The
    /// read-clear interrupt flags stay latched in the PHY until that poll.
    pub async fn pending<B: I2c>(&mut self, bus: &mut B) -> Result<bool, Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.stopped = true;
        let status = read(bus, register::STATUS1).await?;
        self.stopped = false;
        Ok(status & status1::FIFOS_AND_FAULTS != status1::IDLE)
    }
    /// fnb58 r348: let INT_N go low for a received message (CRC checked), a full
    /// RX FIFO and what MASKA/MASKB leave open (a Hard Reset). Level changes and
    /// BMC activity stay masked: they toggle with every message. [`Self::check`]
    /// expects the new set from here on; the next start's baseline must be
    /// written back first, as always. INT_N is released by [`Self::poll`], which
    /// reads the flags.
    pub async fn enable_interrupt<B: I2c>(&mut self, bus: &mut B) -> Result<(), Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.stopped = true;
        // Indices follow `snapshot::REGISTERS`: 3 is CONTROL0, 8 is MASK. The
        // mask first: the global one opens onto the right sources.
        let mask = !(interrupt::I_CRC_CHK | interrupt::I_ALERT);
        let control0 = self.baseline[3] & !control0::INT_MASK;
        pd_cc::write_checked(bus, ConfigRegister::Mask, mask)
            .await
            .map_err(Error::Config)?;
        pd_cc::write_checked(bus, ConfigRegister::Control0, control0)
            .await
            .map_err(Error::Config)?;
        self.baseline[3] = control0;
        self.baseline[8] = mask;
        self.stopped = false;
        Ok(())
    }
    /// fnb58 r348: the short look between two interrupts: STATUS1, then only a
    /// STATUS0 sample if nothing is there, else a full [`Self::poll`]. A message
    /// whose interrupt was missed is found here.
    pub async fn look<B: I2c>(
        &mut self,
        bus: &mut B,
    ) -> Result<(pd_service::Outcome, u8), Error<B::Error>> {
        if self.pending(bus).await? {
            return self.poll(bus).await;
        }
        self.stopped = true;
        let status0 = read(bus, STATUS0).await?;
        self.stopped = false;
        Ok((pd_service::Outcome::Idle, status0))
    }
    /// Read-only re-check of the 11 configuration bytes against the listening set.
    pub async fn check<B: I2c>(&mut self, bus: &mut B) -> Result<(), Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.stopped = true;
        if let Some((register, value)) =
            mismatch(bus, listening(self.baseline, self.selected)).await?
        {
            return Err(Error::Drift { register, value });
        }
        self.stopped = false;
        Ok(())
    }
    /// fnb58 r319: remove this port's Rd while the receiver keeps running (no
    /// new orientation, no flush). [`Self::check`] expects the new set from
    /// here on.
    pub async fn release_pulldowns<B: I2c>(&mut self, bus: &mut B) -> Result<(), Error<B::Error>> {
        self.pulldowns(bus, 0).await
    }
    /// fnb58 r319: put Rd back on both CCs, again without touching the receiver.
    pub async fn restore_pulldowns<B: I2c>(&mut self, bus: &mut B) -> Result<(), Error<B::Error>> {
        self.pulldowns(bus, switches0::PDWN1 | switches0::PDWN2)
            .await
    }
    async fn pulldowns<B: I2c>(&mut self, bus: &mut B, rd: u8) -> Result<(), Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.stopped = true;
        let mut baseline = self.baseline;
        baseline[1] = baseline[1] & !(switches0::PDWN1 | switches0::PDWN2) | rd;
        let switches = listening(baseline, self.selected)[1];
        pd_cc::write_checked(bus, ConfigRegister::Switches0, switches)
            .await
            .map_err(Error::Config)?;
        self.baseline = baseline;
        self.stopped = false;
        Ok(())
    }
    /// fnb58 r319: what loads the listened CC, meaningful with this port's Rd
    /// released, and the last STATUS0. `None`: no two equal quiet samples in a
    /// row.
    pub async fn cc_load<B: I2c, D: DelayNs>(
        &mut self,
        bus: &mut B,
        delay: &mut D,
    ) -> Result<(Option<pd_sniff::Load>, u8), Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.stopped = true;
        let mut last = None;
        let mut status0 = 0;
        for _ in 0..LOAD_SAMPLES {
            delay.delay_us(LOAD_SAMPLE_US).await;
            status0 = read(bus, STATUS0).await?;
            let load = pd_sniff::load(status0);
            if load.is_some() && load == last {
                self.stopped = false;
                return Ok((load, status0));
            }
            last = load;
        }
        self.stopped = false;
        Ok((None, status0))
    }
    /// fnb58 r351: what hangs on the CC the charger does not use, and its two
    /// STATUS0 samples (see [`pd_sniff::OtherCc::from_levels`]). Only with Rd on;
    /// the charger's CC keeps it in every write. Nothing is received meanwhile
    /// (~4 ms at 100 kHz I2C, ~6 ms at worst). `None`: a level did not settle.
    pub async fn other_cc<B: I2c, D: DelayNs>(
        &mut self,
        bus: &mut B,
        delay: &mut D,
    ) -> Result<(Option<pd_sniff::OtherCc>, [u8; 2]), Error<B::Error>> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        let both = switches0::PDWN1 | switches0::PDWN2;
        if pulldowns(self.baseline) != both {
            return Ok((None, [0; 2]));
        }
        self.stopped = true;
        let (own_rd, other_rp, measure) = if self.selected == 1 {
            (switches0::PDWN1, switches0::PU_EN2, switches0::MEAS_CC2)
        } else {
            (switches0::PDWN2, switches0::PU_EN1, switches0::MEAS_CC1)
        };
        let mut levels = [0; 2];
        let mut settled = true;
        for (level, switches) in levels
            .iter_mut()
            .zip([both | measure, own_rd | other_rp | measure])
        {
            pd_cc::write_checked(bus, ConfigRegister::Switches0, switches)
                .await
                .map_err(Error::Config)?;
            let mut last = None;
            let mut equal = false;
            for _ in 0..OTHER_SAMPLES {
                delay.delay_us(OTHER_SAMPLE_US).await;
                *level = read(bus, STATUS0).await?;
                let now = pd_sniff::quiet(*level)
                    .then_some(*level & (register::status0::COMP | register::status0::BC_LVL));
                if now.is_some() && now == last {
                    equal = true;
                    break;
                }
                last = now;
            }
            settled &= equal;
            // The device's own Rp: no need to pull its line up.
            if !equal || pd_sniff::load(*level) == Some(pd_sniff::Load::Rd) {
                break;
            }
        }
        let listen = listening(self.baseline, self.selected)[1];
        pd_cc::write_checked(bus, ConfigRegister::Switches0, listen)
            .await
            .map_err(Error::Config)?;
        self.stopped = false;
        let other = settled.then(|| pd_sniff::OtherCc::from_levels(levels[0], levels[1]));
        Ok((other, levels))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::convert::Infallible;
    use embedded_hal_async::i2c::{ErrorType, Operation};
    extern crate std;
    use std::{collections::VecDeque, vec::Vec};

    /// A register file, scripted STATUS0 samples and RX FIFO bytes; every
    /// write is recorded.
    struct Phy {
        registers: [u8; 256],
        status0: VecDeque<u8>,
        fifo: VecDeque<u8>,
        writes: Vec<(u8, u8)>,
        /// Set by a received Hard Reset, as on the bench: nothing more is
        /// received until PD_RESET.
        deaf: bool,
    }
    impl Phy {
        /// The power-on set with a source on CC1, both Rd on.
        fn new() -> Self {
            let mut registers = [0; 256];
            for (register, value) in pd::REGISTERS.into_iter().zip(BASELINE) {
                registers[register as usize] = value;
            }
            registers[register::MEASURE as usize] = 0x31;
            Self {
                registers,
                status0: VecDeque::new(),
                fifo: VecDeque::new(),
                writes: Vec::new(),
                deaf: false,
            }
        }
        fn hard_reset(&mut self) {
            if !self.deaf {
                self.deaf = true;
                self.registers[register::INTERRUPTA as usize] = interrupta::I_HARDRST;
            }
        }
        fn receive(&mut self, header: u16) {
            if self.deaf {
                return;
            }
            let header = header.to_le_bytes();
            self.fifo.push_back(0xe0);
            self.fifo.extend(header);
            self.fifo.extend(crate::pd_rx::crc32(&header).to_le_bytes());
            self.registers[register::INTERRUPT as usize] = interrupt::I_CRC_CHK;
        }
    }
    impl ErrorType for Phy {
        type Error = Infallible;
    }
    impl I2c for Phy {
        async fn transaction(
            &mut self,
            _: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Infallible> {
            match operations {
                &mut [Operation::Write(&[register, value])] => {
                    self.writes.push((register, value));
                    if register == register::RESET {
                        assert_eq!(value, register::reset::PD_RESET); // never SW_RES
                        self.deaf = false;
                        return Ok(());
                    }
                    // RX_FLUSH self-clears.
                    let flush = register == register::CONTROL1 && value == control1::RX_FLUSH;
                    if flush {
                        self.fifo.clear();
                    }
                    self.registers[register as usize] = if flush { 0 } else { value };
                }
                &mut [Operation::Write(&[register]), Operation::Read(ref mut bytes)] => match register {
                    register::FIFOS => {
                        bytes.fill_with(|| self.fifo.pop_front().unwrap());
                    }
                    register::STATUS0 => bytes[0] = self.status0.pop_front().unwrap_or(0x02),
                    register::STATUS1 => {
                        bytes[0] = if self.fifo.is_empty() {
                            status1::IDLE
                        } else {
                            status1::TX_EMPTY
                        };
                    }
                    _ => {
                        bytes[0] = self.registers[register as usize];
                        if register::INTERRUPTS.contains(&register) {
                            self.registers[register as usize] = 0;
                        }
                    }
                },
                _ => panic!("unexpected transaction"),
            }
            Ok(())
        }
    }
    struct NoDelay;
    impl DelayNs for NoDelay {
        async fn delay_ns(&mut self, _: u32) {}
    }
    /// Nothing in these tests ever waits.
    fn run<F: core::future::Future>(future: F) -> F::Output {
        let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
        match core::pin::pin!(future).poll(&mut cx) {
            core::task::Poll::Ready(output) => output,
            core::task::Poll::Pending => panic!("pending"),
        }
    }

    const BASELINE: [u8; 11] = [0x91, 0x03, 0x20, 0x24, 0, 0x02, 0x06, 0x01, 0, 0, 0];
    const LOADED: u8 = 0x02;
    const OPEN: u8 = 0x23;
    const BUSY: u8 = 0x42;

    fn listener() -> (Phy, ActiveSniffer) {
        let mut phy = Phy::new();
        phy.status0.extend([LOADED, 0]); // CC1 active, CC2 idle
        let released = run(pd::snapshot(&mut phy)).unwrap();
        // The snapshot consumed the scripted samples: put them back.
        phy.status0.clear();
        phy.status0.extend([LOADED, 0]);
        let sniffer = run(Sniffer::once(BASELINE, 0x31).start(&mut phy, &mut NoDelay, released))
            .ok()
            .unwrap();
        assert_eq!(sniffer.selected(), 1);
        phy.writes.clear();
        (phy, sniffer)
    }

    #[test]
    fn a_device_goodcrc_is_surfaced_not_filtered() {
        let (mut phy, mut sniffer) = listener();
        phy.receive(0x0041);
        let (outcome, _) = run(sniffer.poll(&mut phy)).unwrap();
        let pd_service::Outcome::Packet(packet) = outcome else {
            panic!("no packet");
        };
        let frame = packet.frame();
        assert!(pd_sniff::is_goodcrc(frame.header()));
        assert!(pd_sniff::from_sink(frame.sop(), frame.header()));
        assert!(phy.writes.is_empty());
    }

    #[test]
    fn release_and_restore_touch_only_rd_and_keep_the_fifo() {
        let (mut phy, mut sniffer) = listener();
        phy.receive(0x1042 & 0x0fff);
        run(sniffer.release_pulldowns(&mut phy)).unwrap();
        assert_eq!(phy.writes, [(register::SWITCHES0, switches0::MEAS_CC1)]);
        run(sniffer.check(&mut phy)).unwrap(); // the released set is expected now
        // The message that arrived meanwhile is still there.
        let (outcome, _) = run(sniffer.poll(&mut phy)).unwrap();
        assert!(matches!(outcome, pd_service::Outcome::Packet(_)));
        run(sniffer.restore_pulldowns(&mut phy)).unwrap();
        assert_eq!(phy.writes[1..], [(register::SWITCHES0, 0x07)]);
        run(sniffer.check(&mut phy)).unwrap();
        // An Rd that changed behind its back is still a drift.
        phy.registers[register::SWITCHES0 as usize] = switches0::MEAS_CC1;
        assert!(matches!(
            run(sniffer.check(&mut phy)),
            Err(Error::Drift { register: register::SWITCHES0, .. })
        ));
    }

    #[test]
    fn the_interrupt_opens_for_messages_only_and_is_no_drift() {
        let (mut phy, mut sniffer) = listener();
        run(sniffer.enable_interrupt(&mut phy)).unwrap();
        // INT_MASK off with the host current kept, no TX_START.
        assert_eq!(phy.writes, [(register::MASK, 0xe7), (register::CONTROL0, 0x04)]);
        run(sniffer.check(&mut phy)).unwrap();
        run(sniffer.release_pulldowns(&mut phy)).unwrap();
        run(sniffer.check(&mut phy)).unwrap();
    }

    #[test]
    fn a_look_finds_a_message_and_reads_only_the_level_otherwise() {
        let (mut phy, mut sniffer) = listener();
        phy.registers[register::INTERRUPTS[0] as usize] = 0x80;
        phy.status0.clear();
        phy.status0.push_back(LOADED);
        let (outcome, status0) = run(sniffer.look(&mut phy)).unwrap();
        assert!(matches!(outcome, pd_service::Outcome::Idle));
        assert_eq!(status0, LOADED);
        // The read-clear flags are left for the poll.
        assert_eq!(phy.registers[register::INTERRUPTS[0] as usize], 0x80);
        phy.registers[register::INTERRUPTS[0] as usize] = 0;
        phy.receive(0x0041);
        assert!(matches!(
            run(sniffer.look(&mut phy)),
            Ok((pd_service::Outcome::Packet(_), _))
        ));
        assert!(phy.writes.is_empty());
    }

    #[test]
    fn a_new_start_hears_again_after_a_hard_reset() {
        let (mut phy, mut sniffer) = listener();
        phy.hard_reset();
        assert!(matches!(
            run(sniffer.poll(&mut phy)),
            Err(Error::Rx(pd_service::Error::HardReset))
        ));
        assert!(matches!(run(sniffer.poll(&mut phy)), Err(Error::Stopped)));
        // The restart from the power-on set.
        phy.registers[register::SWITCHES0 as usize] = BASELINE[1];
        phy.registers[register::POWER as usize] = BASELINE[7];
        let released = run(pd::snapshot(&mut phy)).unwrap();
        phy.status0.clear();
        phy.status0.extend([LOADED, 0]);
        phy.writes.clear();
        let mut sniffer =
            run(Sniffer::once(BASELINE, 0x31).start(&mut phy, &mut NoDelay, released))
                .ok()
                .unwrap();
        assert!(phy.writes.iter().all(|(register, value)| {
            *register != register::SWITCHES0 || value & 0x03 == 0x03 // Rd stays on
        }));
        phy.receive(0x0041);
        assert!(matches!(
            run(sniffer.poll(&mut phy)),
            Ok((pd_service::Outcome::Packet(_), _))
        ));
    }

    #[test]
    fn the_other_cc_is_read_with_the_chargers_rd_on_and_then_left_as_before() {
        use pd_sniff::OtherCc;
        for (samples, expected, pulled_up) in [
            (&[0, 0, 0x01, 0x01][..], Some(OtherCc::Rd), true),
            (&[0, 0, 0, 0], Some(OtherCc::Ra), true),
            (&[0, 0, 0x01, OPEN, OPEN], Some(OtherCc::Open), true),
            (&[0x02, 0x02], Some(OtherCc::Source), false),
            (&[BUSY; 4], None, false),
            (&[0, 0, 0, 1, 0, 1], None, true),
        ] {
            for cc in [1, 2] {
                let (mut phy, mut sniffer) = listener();
                sniffer.selected = cc;
                phy.registers[register::SWITCHES0 as usize] =
                    listening(BASELINE, cc)[1];
                phy.status0.extend(samples);
                let (other, _) = run(sniffer.other_cc(&mut phy, &mut NoDelay)).unwrap();
                assert_eq!(other, expected);
                assert!(phy.status0.is_empty());
                let own = if cc == 1 { switches0::PDWN1 } else { switches0::PDWN2 };
                assert!(phy.writes.iter().all(|(register, value)| {
                    *register == register::SWITCHES0 && value & own != 0
                }));
                let pull_up = if cc == 1 { 0x89 } else { 0x46 };
                assert_eq!(
                    phy.writes.iter().any(|(_, value)| *value == pull_up),
                    pulled_up
                );
                run(sniffer.check(&mut phy)).unwrap(); // back to listening
            }
        }
        // With Rd off (passthrough) it writes nothing.
        let (mut phy, mut sniffer) = listener();
        run(sniffer.release_pulldowns(&mut phy)).unwrap();
        phy.writes.clear();
        assert_eq!(run(sniffer.other_cc(&mut phy, &mut NoDelay)).unwrap().0, None);
        assert!(phy.writes.is_empty());
    }

    #[test]
    fn load_needs_two_equal_quiet_samples_and_is_bounded() {
        use pd_sniff::Load;
        for (samples, expected) in [
            (&[LOADED, LOADED][..], Some(Load::Rd)),
            (&[OPEN, OPEN], Some(Load::Open)),
            (&[0, 0], Some(Load::NoSource)),
            (&[LOADED, BUSY, LOADED, OPEN, OPEN], Some(Load::Open)),
            (&[BUSY, OPEN, LOADED, LOADED], Some(Load::Rd)),
            (&[BUSY; 6], None),
            (&[LOADED, OPEN, LOADED, OPEN, LOADED, OPEN], None),
        ] {
            let (mut phy, mut sniffer) = listener();
            phy.status0.extend(samples);
            assert_eq!(
                run(sniffer.cc_load(&mut phy, &mut NoDelay)),
                Ok((expected, *samples.last().unwrap()))
            );
            assert!(phy.status0.is_empty());
            assert!(phy.writes.is_empty());
        }
    }
}
