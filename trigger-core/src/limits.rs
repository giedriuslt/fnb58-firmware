//! The FNB58's sink policy for the PD engine (moved from
//! `firmware/src/pd_phy.rs` in r261 so the host tests check the real
//! limits, not a copy).

use pd_protocol::pd_spr::{Limits, SessionPolicy, SinkIdentity};

/// The FNB58's sink policy: a meter/tester powered from VBUS only, USB data
/// not wired to the charger, no battery. The engine requests the target
/// object's Maximum Current up to MAX_CURRENT_MA.
pub struct FnbLimits;
impl Limits for FnbLimits {
    // No VID, no metadata (USB PD section 6.1.5, 7.19.4.1).
    const SINK_IDENTITY: SinkIdentity = SinkIdentity::UNASSIGNED;
    const SESSION_POLICY: SessionPolicy = SessionPolicy {
        pps_status_settle_ms: 300,
        query_settle_ms: 500,
        status_min_interval_ms: 200,
        retry_delay_ms: 100,
        pps_expiry_grace_ms: 5_000,
        pps_status_max_deferrals: 3,
        query_max_deferrals: 3,
    };
    const MAX_REQUEST_MV: u32 = 20_000;
    // 3.3 V is the lowest SPR PPS voltage the library accepts.
    const MIN_PPS_MV: u32 = 3_300;
    const MAX_PPS_MV: u32 = 21_000;
    // r171 (user directive): the boot contract is 5 V. The r170 I2C fix
    // makes the Request land inside the charger's window, so the boot
    // session completes a contract instead of spiraling into Hard Resets
    // (the old reason for the 20 s source-window deferral is gone). The
    // PPS screen's voltage selection arms the higher targets per request.
    const TARGET_MV: u32 = 5_000;
    // Smallest Fixed PDO Maximum Current this sink accepts (100 mA class).
    const REQUEST_MA: u32 = 100;
    // Fixed Requests ask for the object's Maximum Current up to this value.
    const MAX_CURRENT_MA: u32 = 12_000;
    // The charger-facing port has no USB data path to the charger.
    const USB_COMMUNICATIONS_CAPABLE: bool = false;
    const NO_USB_SUSPEND: bool = true;
    // The tester works at vSafe5V; no higher-capability claim yet.
    const HIGHER_CAPABILITY: bool = false;
    const UNCONSTRAINED_POWER: bool = false;
    // Powered from VBUS only: no battery, no own supply (Table 6.61 bit 1).
    const SINK_POWER_MODES: u8 = 0b0000_0010;
    const FIXED_TARGETS: &'static [u16] = &[5_000, 9_000, 12_000, 15_000, 20_000];
    const PPS_REFRESH_MS: u64 = 4_000;
    // r261: SPR AVS (USB PD 3.2 section 6.4.1.3.10, kws-x1's setting): the
    // engine lists the Source's SPR AVS ranges, requests them (Table 6.22)
    // and advertises an AVS APDO in Sink_Capabilities and SKEDB bit 5. The
    // range ends at MAX_REQUEST_MV's 20 V, the SPR ceiling the fixed
    // profiles already reach. EPR stays off: the emulated e-marker is a
    // 20 V cable, so a Source would refuse EPR entry anyway.
    const SPR_AVS: bool = true;
}

/// The engine's SPR AVS ceiling for these limits (its private
/// `avs_ceiling_mv`): 20 V, 15 V, or 0 when AVS is off (Table 4.3).
pub fn avs_ceiling_mv() -> u16 {
    if !FnbLimits::SPR_AVS {
        0
    } else if FnbLimits::MAX_REQUEST_MV >= 20_000 {
        20_000
    } else if FnbLimits::MAX_REQUEST_MV >= 15_000 {
        15_000
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pd_protocol::pd_spr;
    use usbpd::protocol_layer::message::data::{request, source_capabilities};

    /// The same limits before r261 (SPR AVS off), to prove AVS changes
    /// nothing the fixed and PPS paths depend on.
    struct NoAvs;
    impl Limits for NoAvs {
        const SINK_IDENTITY: SinkIdentity = FnbLimits::SINK_IDENTITY;
        const SESSION_POLICY: SessionPolicy = FnbLimits::SESSION_POLICY;
        const MAX_REQUEST_MV: u32 = FnbLimits::MAX_REQUEST_MV;
        const MIN_PPS_MV: u32 = FnbLimits::MIN_PPS_MV;
        const MAX_PPS_MV: u32 = FnbLimits::MAX_PPS_MV;
        const TARGET_MV: u32 = FnbLimits::TARGET_MV;
        const REQUEST_MA: u32 = FnbLimits::REQUEST_MA;
        const MAX_CURRENT_MA: u32 = FnbLimits::MAX_CURRENT_MA;
        const USB_COMMUNICATIONS_CAPABLE: bool = FnbLimits::USB_COMMUNICATIONS_CAPABLE;
        const NO_USB_SUSPEND: bool = FnbLimits::NO_USB_SUSPEND;
        const HIGHER_CAPABILITY: bool = FnbLimits::HIGHER_CAPABILITY;
        const UNCONSTRAINED_POWER: bool = FnbLimits::UNCONSTRAINED_POWER;
        const SINK_POWER_MODES: u8 = FnbLimits::SINK_POWER_MODES;
        const FIXED_TARGETS: &'static [u16] = FnbLimits::FIXED_TARGETS;
        const PPS_REFRESH_MS: u64 = FnbLimits::PPS_REFRESH_MS;
    }

    fn fixed(mv: u32, ma: u32) -> u32 {
        ((mv / 50) << 10) | (ma / 10)
    }
    const AVS_20V: u32 = 0xe000_0000 | (300 << 10) | 225;
    const PPS: u32 = 0xc000_0000 | (210 << 17) | (33 << 8) | 60;

    fn caps(raws: &[u32]) -> source_capabilities::SourceCapabilities {
        source_capabilities::SourceCapabilities::new_with_pdos(
            raws.iter()
                .map(|&raw| source_capabilities::parse_raw_pdo(raw))
                .collect(),
        )
    }

    fn charger() -> source_capabilities::SourceCapabilities {
        caps(&[
            fixed(5_000, 3_000),
            fixed(9_000, 3_000),
            fixed(15_000, 3_000),
            fixed(20_000, 2_250),
            AVS_20V,
            PPS,
        ])
    }

    fn raw(request: Result<request::PowerSource, pd_spr::Error>) -> Option<u32> {
        match request.ok()? {
            request::PowerSource::FixedVariableSupply(rdo) => Some(rdo.0),
            request::PowerSource::Pps(rdo) => Some(rdo.0),
            request::PowerSource::Avs(rdo) => Some(rdo.0),
            _ => None,
        }
    }

    #[test]
    fn ceiling_is_20v() {
        assert_eq!(avs_ceiling_mv(), 20_000);
    }

    #[test]
    fn avs_requests_follow_table_6_22() {
        let caps = charger();
        let request::PowerSource::Avs(rdo) =
            pd_spr::request_avs::<FnbLimits>(&caps, 5, 16_000).unwrap()
        else {
            panic!("not an AVS RDO")
        };
        // Position 5, No USB Suspend (bit 24), 16 V in 25 mV units
        // (bits 20..9), 2.25 A in 50 mA units (bits 6..0). No EPR bit, no
        // USB Communications Capable.
        assert_eq!(rdo.0, 5 << 28 | 1 << 24 | (16_000 / 25) << 9 | 45);
        // 9 V asks for the 9-15 V current.
        let request::PowerSource::Avs(low) =
            pd_spr::request_avs::<FnbLimits>(&caps, 5, 9_000).unwrap()
        else {
            panic!()
        };
        assert_eq!(low.0 & 0x7f, 60);
        // Refused: off the 100 mV step, below 9 V, above 20 V, a fixed
        // object, a PPS object, position 0.
        for (object, mv) in [(5, 9_050), (5, 8_900), (5, 20_100), (2, 9_000), (6, 9_000), (0, 9_000)] {
            assert!(
                pd_spr::request_avs::<FnbLimits>(&caps, object, mv).is_err(),
                "object {object} at {mv} mV"
            );
        }
    }

    #[test]
    fn sink_capabilities_keep_every_fixed_target_and_add_avs() {
        let (objects, count) = pd_spr::sink_capabilities::<FnbLimits>(true).unwrap();
        // 5, 9, 12, 15, 20 V fixed, then SPR AVS, then PPS (section 6.4.1.4).
        assert_eq!(count, 7);
        let fixed_mv: Vec<u32> = objects[..5].iter().map(|o| (o >> 10 & 0x3ff) * 50).collect();
        assert_eq!(fixed_mv, [5_000, 9_000, 12_000, 15_000, 20_000]);
        assert_eq!(objects[5] >> 28, 0b1110, "SPR AVS APDO");
        assert_eq!(objects[5], 0xe000_0000 | 500 << 10 | 500);
        assert_eq!(objects[6] >> 28, 0b1100, "PPS APDO");
        let (old, old_count) = pd_spr::sink_capabilities::<NoAvs>(true).unwrap();
        assert_eq!(old_count, 6);
        assert_eq!(objects[..5], old[..5]);
        assert_eq!(objects[6], old[5], "the PPS APDO is unchanged");
        // PD2 partners never see APDOs.
        assert_eq!(
            pd_spr::sink_capabilities::<FnbLimits>(false).unwrap(),
            pd_spr::sink_capabilities::<NoAvs>(false).unwrap()
        );
        // SKEDB Sink Modes: VBUS + PPS + AVS (Table 6.61).
        assert_eq!(
            pd_spr::sink_capabilities_extended::<FnbLimits>().unwrap()[17],
            0b10_0011
        );
    }

    /// r315 bench charger (the one AVS was verified on): 5/9/12/15/20 V
    /// fixed, SPR AVS at object 6 (9-15 V 3 A, 15-20 V 5 A), then PPS
    /// 5-21 V 5 A at object 7 - AVS listed before PPS (section 6.4.1).
    const BENCH_R315: [u32; 7] = [
        0x0801_912c,
        0x0002_d12c,
        0x0003_c12c,
        0x0004_b12c,
        0x0006_41f4,
        0xe004_b1f4,
        0xc9a4_3264,
    ];

    #[test]
    fn rdo_positions_follow_the_source_order_of_avs_and_pps() {
        let caps = caps(&BENCH_R315);
        let avs = raw(pd_spr::request_avs::<FnbLimits>(&caps, 6, 15_100)).unwrap();
        // Position 6, 15.1 V, the 15-20 V current (5 A, 100 W PDP).
        assert_eq!(avs, 6 << 28 | 1 << 24 | (15_100 / 25) << 9 | 100);
        let pps = raw(pd_spr::request_pps::<FnbLimits>(&caps, 7, 9_020, 5_000)).unwrap();
        assert_eq!(pps >> 28, 7);
        // The objects are not interchangeable.
        assert!(pd_spr::request_avs::<FnbLimits>(&caps, 7, 15_100).is_err());
        assert!(pd_spr::request_pps::<FnbLimits>(&caps, 6, 9_020, 5_000).is_err());
        // The same offer with PPS listed first: positions swap, nothing
        // assumes an order.
        let mut swapped = BENCH_R315;
        swapped.swap(5, 6);
        let caps = caps_of(&swapped);
        assert_eq!(raw(pd_spr::request_avs::<FnbLimits>(&caps, 7, 15_100)).unwrap() >> 28, 7);
        assert_eq!(raw(pd_spr::request_pps::<FnbLimits>(&caps, 6, 9_020, 5_000)).unwrap() >> 28, 6);
        // The AVS page's ranges carry the position too.
        let mut out = [crate::avs::AvsRange::default(); crate::avs::MAX_RANGES];
        assert_eq!(crate::avs::collect(&BENCH_R315, &mut out), 1);
        assert_eq!((out[0].object, out[0].ma_15v, out[0].ma_20v), (6, 3_000, 5_000));
        assert_eq!(crate::avs::collect(&swapped, &mut out), 1);
        assert_eq!(out[0].object, 7);
    }

    fn caps_of(raws: &[u32]) -> source_capabilities::SourceCapabilities {
        caps(raws)
    }

    #[test]
    fn pps_and_fixed_requests_are_unchanged() {
        assert_eq!(pd_spr::spr_pdps::<FnbLimits>(), pd_spr::spr_pdps::<NoAvs>());
        for mv in (3_300..=21_000).step_by(20) {
            assert_eq!(
                pd_spr::pps_ceiling_ma::<FnbLimits>(mv),
                pd_spr::pps_ceiling_ma::<NoAvs>(mv),
                "{mv}"
            );
        }
        let caps = charger();
        for mv in [5_000, 9_000, 15_000, 20_000] {
            let a = raw(pd_spr::request_fixed::<FnbLimits>(&caps, mv));
            let b = raw(pd_spr::request_fixed::<NoAvs>(&caps, mv));
            assert!(a.is_some(), "{mv}");
            assert_eq!(a, b, "{mv}");
        }
        let a = raw(pd_spr::request_pps::<FnbLimits>(&caps, 6, 11_000, 2_000));
        let b = raw(pd_spr::request_pps::<NoAvs>(&caps, 6, 11_000, 2_000));
        assert!(a.is_some());
        assert_eq!(a, b);
    }
}
