//! KXTJ3-1057 3-axis accelerometer (I2C 0x0E, WHO_AM_I 0x35 — verified on
//! this board in r20): the screen-flip sensor and, since r333, the motion
//! sensor that wakes the dimmed screen (the chip has no tap engine).
//!
//! The KWS-X1 used an LIS3DH with hardware 6D position interrupts; the
//! KXTJ3 has no such engine, so orientation is decided in software from
//! the sign of the sensor's X axis (the screen's vertical axis) — see
//! [`Gravity::upside_down`]. Before r256 the boot pose was taken as
//! "normal" and a flip meant gravity reversing against it, which never
//! fired for a tester booted flat and rotated in its own plane, fired for
//! one laid face down, and locked in an upside-down boot.

use embassy_at32::i2c::I2c;
use embedded_hal_async::i2c::{I2c as _, Operation};

/// 7-bit address with SA0 = 0 (verified in the r20 scan).
pub const ADDRESS: u8 = 0x0E;
/// WHO_AM_I (0x0F) = 0x35 for the KXTJ3-1057.
const WHO_AM_I: u8 = 0x0F;
const WHO_AM_I_VALUE: u8 = 0x35;

/// CTRL_REG1 (0x1B): PC1 = powered, RES = high resolution, ±2 g, WUFE =
/// wake-up engine on. The output rate is DATA_CTRL_REG's reset value, 50 Hz.
const CTRL_REG1: u8 = 0x1B;
const CTRL_REG1_STANDBY: u8 = 0;
const CTRL_REG1_RUN: u8 = 0b1 << 7 | 0b1 << 6 | 0b1 << 1;
/// INT_SOURCE1 (0x16): WUFS = the wake-up engine saw motion, latched until
/// INT_REL (0x1A) is read.
const INT_SOURCE1: u8 = 0x16;
const WUFS: u8 = 1 << 1;
const INT_REL: u8 = 0x1A;
/// r333: the wake-up engine, writable only in standby. It compares samples
/// taken 100 times a second, on all axes and in both directions.
const WAKE_CONFIG: [(u8, u8); 7] = [
    (0x1D, 0b111),        // CTRL_REG2: OWUF = 100 Hz
    (0x1E, 0b1 << 4),     // INT_CTRL_REG1: INT pin off (wiring unknown), latched
    (0x1F, 0b0011_1111),  // INT_CTRL_REG2: every axis and direction, latched
    (0x29, 1),            // WAKEUP_COUNTER: one 10 ms period above the threshold
    (0x2A, 1),            // NA_COUNTER: one quiet period re-arms it
    (0x6A, (WAKE_THRESHOLD >> 4) as u8),
    (0x6B, (WAKE_THRESHOLD << 4) as u8),
];
/// The wake-up threshold, 256 counts per g: 0.5 g, the chip's default (r334; r333's 0.12 g
/// woke the screen on hits some distance away on the same sofa).
const WAKE_THRESHOLD: u16 = 128;
/// DCST_RESP (0x06): the first of the six output bytes (XOUT_L).
const XOUT_L: u8 = 0x06;

/// One gravity vector in ~counts (±2 g range: ~1024 counts per g after
/// the 12-bit left-justified values are shifted down).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gravity {
    pub x: i16,
    pub y: i16,
    pub z: i16,
}

/// Minimum |x| for a confident orientation reading: ~0.45 g, i.e. the
/// tester tilted at least ~27 degrees up from lying flat.
const ORIENT_MIN: i16 = 450;

/// r333: a pose change of ~0.15 g on one axis (about 9 degrees of tilt
/// from flat) counts as picked up.
const MOVED_MIN: u16 = 150;

impl Gravity {
    /// r333: whether the tester was tilted or lifted since `pose`. It catches
    /// the slow pick-up whose sample-to-sample change is too small for the
    /// wake-up engine.
    pub fn moved_from(&self, pose: &Gravity) -> bool {
        [(self.x, pose.x), (self.y, pose.y), (self.z, pose.z)]
            .iter()
            .any(|(now, was)| now.abs_diff(*was) >= MOVED_MIN)
    }

    /// Absolute screen orientation from the fixed mounting axes, calibrated
    /// on the bench (r256): upright and readable reads x ≈ -1 g, upside
    /// down (rotated 180 degrees in the screen plane) reads x ≈ +1 g, flat
    /// on its back reads z ≈ -1 g. Y is the other in-plane axis (standing
    /// on a short end), Z points through the glass.
    ///
    /// `Some(true)` = upside down, `Some(false)` = upright, `None` = no
    /// confident answer (flat, standing on a short end, mid-tilt) — the
    /// caller keeps whatever orientation it already shows. The dead band
    /// between the two signs is the hysteresis.
    pub fn upside_down(&self) -> Option<bool> {
        let ax = self.x.unsigned_abs();
        if ax < ORIENT_MIN as u16 || ax <= self.y.unsigned_abs() {
            return None;
        }
        Some(self.x > 0)
    }
}

/// Configure the KXTJ3: high resolution, 50 Hz output, wake-up engine on
/// (r333). Returns false when the WHO_AM_I or a configuration write fails.
pub async fn init(bus: &mut I2c) -> bool {
    let mut id = [0u8; 1];
    if bus
        .transaction(
            ADDRESS,
            &mut [Operation::Write(&[WHO_AM_I]), Operation::Read(&mut id)],
        )
        .await
        .is_err()
        || id[0] != WHO_AM_I_VALUE
    {
        return false;
    }
    // An MCU-only reset leaves the chip running: standby first.
    if write(bus, CTRL_REG1, CTRL_REG1_STANDBY).await.is_err() {
        return false;
    }
    for (reg, val) in WAKE_CONFIG {
        if write(bus, reg, val).await.is_err() {
            return false;
        }
    }
    write(bus, CTRL_REG1, CTRL_REG1_RUN).await.is_ok()
}

async fn read_reg(bus: &mut I2c, reg: u8) -> Result<u8, ()> {
    let mut val = [0u8; 1];
    bus.transaction(ADDRESS, &mut [Operation::Write(&[reg]), Operation::Read(&mut val)])
        .await
        .map_err(|_| ())?;
    Ok(val[0])
}

/// r333: whether the wake-up engine saw motion since the last call; clears
/// its latch.
pub async fn take_motion(bus: &mut I2c) -> Result<bool, ()> {
    if read_reg(bus, INT_SOURCE1).await? & WUFS == 0 {
        return Ok(false);
    }
    read_reg(bus, INT_REL).await?;
    Ok(true)
}

async fn write(bus: &mut I2c, reg: u8, val: u8) -> Result<(), ()> {
    bus.transaction(ADDRESS, &mut [Operation::Write(&[reg, val])])
        .await
        .map_err(|_| ())
}

/// Read one gravity sample. The outputs are 12-bit values left-justified
/// in XOUT_L..ZOUT_H (KX DS register map): each axis is (msb << 8 | lsb)
/// shifted down by 4 as a signed 12-bit value.
pub async fn read(bus: &mut I2c) -> Result<Gravity, ()> {
    let mut buf = [0u8; 6];
    bus.transaction(ADDRESS, &mut [Operation::Write(&[XOUT_L]), Operation::Read(&mut buf)])
        .await
        .map_err(|_| ())?;
    // 12-bit two's complement, left-justified: the logical shift right
    // must be followed by an explicit sign extension (r124: the missing
    // extension turned every negative reading into a large positive).
    let axis = |l: u8, h: u8| -> i16 {
        let v = (((h as u16) << 8 | l as u16) >> 4) & 0x0FFF;
        if v & 0x0800 != 0 {
            (v | 0xF000) as i16
        } else {
            v as i16
        }
    };
    Ok(Gravity {
        x: axis(buf[0], buf[1]),
        y: axis(buf[2], buf[3]),
        z: axis(buf[4], buf[5]),
    })
}
