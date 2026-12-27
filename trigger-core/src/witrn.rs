//! r357: the WITRN K2's PC reports, 64 bytes each, sent without being asked:
//! `FF 55` a measurement (100 a second) and `FE` a captured USB PD message.
//! Fields as read by JohnScotttt's witrnhid and arm64x's witrn-usb-tester;
//! neither knows a host command for PD, so there is none here.

use pd_protocol::pd_rx::Sop;

pub const REPORT: usize = 64;

/// The measurement report's type and payload length (bytes 8 and 9).
const MEASUREMENT: [u8; 2] = [0x1A, 52];

#[derive(Clone, Copy, Debug, Default)]
pub struct Measurement {
    /// Any running counter: the K2 puts its clock here.
    pub tick: u32,
    pub amp_hours: f32,
    pub watt_hours: f32,
    /// Since the charge and energy were last reset.
    pub record_s: u32,
    pub uptime_s: u32,
    pub dp_v: f32,
    pub dm_v: f32,
    pub temp_c: f32,
    pub vbus_v: f32,
    pub amps: f32,
    /// CC1 and CC2 in 0.1 V.
    pub cc_dv: [u8; 2],
}

/// A measurement report. The K2's two temperatures, inside and external
/// sensor, both carry the one there is: programs show one or the other.
pub fn measurement(m: &Measurement) -> [u8; REPORT] {
    let mut r = [0; REPORT];
    r[..2].copy_from_slice(&[0xFF, 0x55]);
    r[8..10].copy_from_slice(&MEASUREMENT);
    // 12..14: the K2's recording threshold in mA; there is none.
    for (at, word) in [
        (2, m.tick),
        (14, m.amp_hours.to_bits()),
        (18, m.watt_hours.to_bits()),
        (22, m.record_s),
        (26, m.uptime_s),
        (30, m.dp_v.to_bits()),
        (34, m.dm_v.to_bits()),
        (38, m.temp_c.to_bits()),
        (42, m.temp_c.to_bits()),
        (46, m.vbus_v.to_bits()),
        (50, m.amps.to_bits()),
    ] {
        r[at..at + 4].copy_from_slice(&word.to_le_bytes());
    }
    // 54: the recording group, 0 = the first.
    r[55..57].copy_from_slice(&m.cc_dv);
    let sum = |bytes: &[u8]| bytes.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte));
    r[62] = sum(&r[8..62]);
    r[63] = sum(&r[..62]);
    r
}

/// A captured PD message: header and data as on the wire, without the CRC.
/// `None` if it does not fit (no message the PHY takes is that long).
pub fn pd_message(sop: Sop, message: &[u8]) -> Option<[u8; REPORT]> {
    let mut r = [0; REPORT];
    r[0] = 0xFE;
    r[1] = u8::try_from(message.len() + 1).ok()?;
    r[2] = match sop {
        Sop::Partner => 0xE0,
        Sop::Cable => 0xC0,
        Sop::CableDoublePrime => 0xA0,
        Sop::Debug => 0x80,
        Sop::DebugDoublePrime => 0x60,
    };
    r.get_mut(3..3 + message.len())?.copy_from_slice(message);
    Some(r)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measurement_fields_are_where_the_pc_programs_read_them() {
        let r = measurement(&Measurement {
            tick: 0x0102_0304,
            amp_hours: 1.25,
            watt_hours: 6.5,
            record_s: 61,
            uptime_s: 3_600,
            dp_v: 0.6,
            dm_v: 0.3,
            temp_c: 27.5,
            vbus_v: 20.05,
            amps: 3.25,
            cc_dv: [17, 0],
        });
        let f = |at: usize| f32::from_le_bytes(r[at..at + 4].try_into().unwrap());
        assert_eq!(r[..2], [0xFF, 0x55]);
        assert_eq!(r[8..10], [0x1A, 0x34]);
        assert_eq!((f(14), f(18)), (1.25, 6.5));
        assert_eq!((r[22], u32::from_le_bytes(r[26..30].try_into().unwrap())), (61, 3_600));
        assert_eq!((f(30), f(34), f(38), f(42)), (0.6, 0.3, 27.5, 27.5));
        assert_eq!((f(46), f(50)), (20.05, 3.25));
        assert_eq!(r[54..57], [0, 17, 0]);
        let sum = |range: core::ops::Range<usize>| r[range].iter().map(|b| *b as u32).sum::<u32>();
        assert_eq!((r[62], r[63]), (sum(8..62) as u8, sum(0..62) as u8));
    }

    #[test]
    fn pd_message_length_counts_the_sop_byte() {
        let accept = [0xA3, 0x03];
        let r = pd_message(Sop::Partner, &accept).unwrap();
        assert_eq!(r[..6], [0xFE, 3, 0xE0, 0xA3, 0x03, 0]);
        assert_eq!(pd_message(Sop::Cable, &accept).unwrap()[2], 0xC0);
        // The longest message the FUSB302 receives.
        let r = pd_message(Sop::Partner, &[0x5A; 30]).unwrap();
        assert_eq!((r[1], r[32], r[33]), (31, 0x5A, 0));
        assert!(pd_message(Sop::Partner, &[0; 62]).is_none());
    }
}
