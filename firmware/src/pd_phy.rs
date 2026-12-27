//! FNB58 board-side implementation of the [`fusb302_pd`] interfaces: the
//! [`Platform`] policy (power-on baseline, MDAC, VBUS through the TPA626),
//! the sink [`Limits`] policy, and the [`GatedBus`] over the shared I2C1
//! bus. All wire authorization stays in the vendored crate; this file only
//! supplies board facts.
//!
//! The power-on baseline is the FUSB302B's reset configuration (DS Table 16,
//! same silicon and revision as kws-x1's, DEVICE_ID 0x91 verified in r20):
//! our firmware leaves the chip untouched until a scan starts.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};

use crate::pd_task::BUS;
pub use fusb302_pd::phy::{Config, Error, GatedBus, Waiter};

/// ID Header VDO (USB PD Table 6.33): Passive Cable (bits 29:27 = 011b),
/// USB Type-C plug (bits 22:21 = 11b), unassigned VID FFFFh (section 6.1.5).
const EMARKER_ID_HEADER: u32 = 0x1860_ffff;
/// Cert Stat VDO (Table 6.38): no XID.
const EMARKER_CERT_STAT: u32 = 0;
/// Product VDO (Table 6.39): PID 0, bcdDevice 0.
const EMARKER_PRODUCT: u32 = 0;
/// Passive Cable VDO (Table 6.41): USB Type-C to Type-C (bits 19:18 = 10b),
/// under 10 ns latency (bits 16:13 = 0001b), 20 V maximum (bits 10:9 = 00b),
/// 5 A (bits 6:5 = 10b), USB 2.0 only (bits 2:0 = 000b); not EPR capable.
const EMARKER_CABLE: u32 = 0x0008_2040;

/// MDAC 0x31 = a 2.100 V CC comparator with MEAS_VBUS clear (kws-x1's value;
/// the sink start does not depend on it, the inspection gates do).
pub const MEASURE: u8 = 0x31;

/// r357: the PD messages for the PC link, as K2 reports: heard ones and the
/// meter's own. Filled only while a PC program reads them ([`WIRE_ON`]).
pub static WIRE: embassy_sync::channel::Channel<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    [u8; trigger_core::witrn::REPORT],
    24,
> = embassy_sync::channel::Channel::new();
pub static WIRE_ON: AtomicBool = AtomicBool::new(false);
/// Messages the full queue refused.
pub static WIRE_LOST: AtomicU32 = AtomicU32::new(0);

/// r357: CC1 and CC2 in 0.1 V for the K2's reports. Not measured: the typical
/// voltage of the level the FUSB302 last saw the charger's Rp at; 0 = no Rp.
pub static CC_DV: [AtomicU8; 2] = [AtomicU8::new(0), AtomicU8::new(0)];

/// The charger's Rp level on CC `cc` (1 or 2), or `None`: no charger.
pub fn publish_cc(cc: u8, rp: Option<fusb302_pd::pd_sniff::Rp>) {
    use fusb302_pd::pd_sniff::Rp;
    let dv = match rp {
        Some(Rp::Default) => 4,
        Some(Rp::Current1A5) => 9,
        Some(Rp::Current3A0) => 17,
        None => 0,
    };
    for (slot, n) in CC_DV.iter().zip(1..) {
        slot.store(if n == cc { dv } else { 0 }, Ordering::Relaxed);
    }
}

/// Queue one PD message (header and data) for the PC link.
pub fn wire(sop: fusb302_pd::pd_rx::Sop, message: &[u8]) {
    if WIRE_ON.load(Ordering::Relaxed)
        && let Some(report) = trigger_core::witrn::pd_message(sop, message)
        && WIRE.try_send(report).is_err()
    {
        WIRE_LOST.fetch_add(1, Ordering::Relaxed);
    }
}

pub struct FnbPlatform;
static RX_IDLE: AtomicBool = AtomicBool::new(false);
impl fusb302_pd::phy::Platform for FnbPlatform {
    const CABLE_RESPONSE_TIMEOUT_MS: u64 = 51;
    const CABLE_SVID_NO_PROGRESS_TIMEOUT_MS: u64 = 1_000;
    type Limits = FnbLimits;
    /// FUSB302B power-on configuration (DS Table 16 reset values; DEVICE_ID
    /// verified 0x91 on this board in r20).
    const BASELINE: [u8; 11] = [
        0x91, // DEVICE_ID: Version B, default product, revision B (DS Table 17)
        0x03, // SWITCHES0: PDWN1 | PDWN2, Rd on both CCs
        0x20, // SWITCHES1: SPECREV 2.0, transmit drivers off
        0x24, // CONTROL0: INT_MASK, HOST_CUR 80 uA
        0x00, // CONTROL1: SOP'/SOP'' reception off
        0x02, // CONTROL2: MODE DRP, toggle off
        0x06, // CONTROL3: N_RETRIES 3, AUTO_RETRY off
        0x01, // POWER: bandgap and wake only
        0x00, // MASK
        0x00, // MASKA
        0x00, // MASKB
    ];
    const MEASURE: u8 = MEASURE;
    const INSPECTION_CC: u8 = 1;
    // VCONN on CC2 while the measure block watches CC1 (DS Table 18).
    // r271: Rd stays on CC1 (PDWN1). kws-x1's value (VCONN_CC2 | MEAS_CC1)
    // dropped BOTH pull-downs, so for the whole inspection the charger saw
    // an open CC — a detach: STATUS0 read 33h (COMP set, open Rp) instead
    // of the attached 13h, the SinkTxOK gate never passed (CHARGER BUSY,
    // cause G), and a charger that acts on the detach within that window
    // cuts VBUS, which powers the meter off (the CABLE-ask reboot). Only
    // CC2's Rd yields to VCONN.
    const INSPECTION_SWITCHES0: u8 = fusb302_pd::register::switches0::PDWN1
        | fusb302_pd::register::switches0::VCONN_CC2
        | fusb302_pd::register::switches0::MEAS_CC1;
    const ALLOW_STALE_SINK_TX_NG: bool = true;
    // The tester's plug sits in the Source's receptacle, so it answers SOP'
    // Discover Identity as a 5 A passive cable so the charger offers its 5 A
    // objects (kws-x1's owner-approved convention).
    const EMARKER: Option<[u32; 4]> = Some([
        EMARKER_ID_HEADER,
        EMARKER_CERT_STAT,
        EMARKER_PRODUCT,
        EMARKER_CABLE,
    ]);
    // VBUS through the TPA626 (INA226 protocol) at 0x40, bus voltage
    // register 0x02, 1.25 mV/LSB.
    const VBUS_ADDRESS: u8 = 0x40;
    const VBUS_REGISTER: u8 = 2;
    fn voltage_mv(raw: u16) -> u32 {
        u32::from(raw) * 5 / 4
    }
    fn set_rx_idle(idle: bool) {
        RX_IDLE.store(idle, Ordering::Relaxed);
    }
    fn dbg_mark(mark: u16) {
        crate::dbg_stage(mark);
    }
    fn wire(sop: fusb302_pd::pd_rx::Sop, message: &[u8]) {
        wire(sop, message);
    }
    async fn vbus_raw<B: I2c>(bus: &mut B) -> Result<u16, Error<B::Error>> {
        let mut raw = [0; 2];
        bus.write_read(Self::VBUS_ADDRESS, &[Self::VBUS_REGISTER], &mut raw)
            .await
            .map_err(|source| Error::Bus {
                address: Self::VBUS_ADDRESS,
                register: Self::VBUS_REGISTER,
                source,
            })?;
        Ok(u16::from_be_bytes(raw))
    }
}

/// The FNB58's sink policy (r261: moved to trigger-core so the host
/// tests check the real limits; SPR AVS on there).
pub use trigger_core::limits::FnbLimits;

pub type Session<'a, B, D, C> = fusb302_pd::phy::Session<'a, B, D, C, FnbPlatform>;

/// The shared I2C1 bus: one Mutex lease per transaction (the meter gets
/// turns between PD transfers), each transfer spun to completion inside
/// its lease.
pub struct SharedBus;

impl ErrorType for SharedBus {
    type Error = embassy_at32::i2c::Error;
}

/// Run `future` to completion here, never returning to the executor. The
/// HAL waits re-read the I2C status on every poll and the time driver
/// advances from the SysTick exception, so only interrupt handlers run
/// until the transfer completes — the SenderResponseTimer survives a
/// 31-byte FIFO read (kws-x1's measured 14 ms executor-turn cost).
pub(crate) fn spin<F: core::future::Future>(future: F) -> F::Output {
    let mut future = core::pin::pin!(future);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    loop {
        if let core::task::Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return output;
        }
    }
}

impl I2c for SharedBus {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        let mut guard = BUS.lock().await;
        let bus = guard.0.as_mut().expect("I2C1 not initialized");
        spin(bus.transaction(address, operations))
    }
}

/// SinkTxOK gate (USB PD section 7.2): one Mutex lease and no executor turn
/// from the STATUS0 sample to the TXON byte.
impl GatedBus for SharedBus {
    async fn gated_write(
        &mut self,
        address: u8,
        registers: [u8; 2],
        allow: impl FnOnce(u8, u8) -> bool,
        bytes: &[u8],
    ) -> Result<([u8; 2], bool), Self::Error> {
        let mut guard = BUS.lock().await;
        let bus = guard.0.as_mut().expect("I2C1 not initialized");
        spin(async {
            let mut samples = [0; 2];
            for (sample, register) in samples.iter_mut().zip(registers) {
                bus.transaction(
                    address,
                    &mut [
                        Operation::Write(&[register]),
                        Operation::Read(core::slice::from_mut(sample)),
                    ],
                )
                .await?;
            }
            if !allow(samples[0], samples[1]) {
                return Ok((samples, false));
            }
            bus.transaction(address, &mut [Operation::Write(bytes)])
                .await?;
            Ok((samples, true))
        })
    }
}

pub async fn wait_for_rx_idle(delay: &mut impl Waiter) {
    while !RX_IDLE.load(Ordering::Relaxed) {
        delay.wait_event().await;
    }
}
