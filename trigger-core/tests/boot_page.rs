//! r346: the page a PD-ACTIVE reboot comes back to (settings-core's stored
//! TRIGGER-page boot) for every legacy row of the picker.
use settings_core::{boot_from_record, boot_trigger_bits, boot_trigger_from_record};
use trigger_core::menu::Protocol;

/// The lowest and highest target each page can select, in mV; `None`: a PD page,
/// which never offers that reboot. No wildcard: a new row must be placed here.
fn targets(protocol: Protocol) -> Option<[u16; 2]> {
    match protocol {
        Protocol::PdFixed | Protocol::Pps | Protocol::Avs => None,
        Protocol::Qc2 => Some([5_000, 20_000]),
        Protocol::Qc3 => Some([3_600, 20_000]),
        Protocol::Afc | Protocol::Fcp => Some([5_000, 12_000]),
        Protocol::Scp => Some([
            trigger_core::single_wire::SCP_MIN_MV,
            trigger_core::single_wire::SCP_MAX_MV,
        ]),
        Protocol::Ufcs => Some([3_400, 21_000]),
    }
}

#[test]
fn every_legacy_row_comes_back_with_its_target() {
    for protocol in Protocol::ALL {
        let row = protocol.index() as u8;
        let Some(targets) = targets(protocol) else {
            assert_eq!(boot_trigger_bits(row, 9_000), 0, "{protocol:?}");
            continue;
        };
        for mv in targets {
            let word = boot_trigger_bits(row, mv);
            assert_eq!(boot_trigger_from_record(word), Some((row, mv)), "{protocol:?}");
            assert_eq!(boot_from_record(word), None);
        }
    }
}

/// A stored row the picker does not have opens no page.
#[test]
fn an_unknown_row_opens_no_page() {
    let word = boot_trigger_bits(10, 9_000);
    let (row, _) = boot_trigger_from_record(word).unwrap();
    assert!(Protocol::ALL.get(usize::from(row)).is_none());
}
