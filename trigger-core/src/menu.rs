//! The TRIGGER picker (r261): one starting screen lists every protocol the
//! tester can trigger; OK opens the chosen protocol's page, BACK on an
//! unfocused protocol page returns here with that row selected.

/// The protocols, in the picker's row order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// USB PD fixed profiles (the PD PROFILES page; the font has no
    /// usable X glyph, so not "PD FIXED").
    PdFixed,
    /// USB PD SPR PPS (the old PPS screen).
    Pps,
    /// USB PD SPR AVS (new in r261).
    Avs,
    /// Qualcomm Quick Charge 2.0.
    Qc2,
    /// Qualcomm Quick Charge 3.0 (continuous mode).
    Qc3,
    /// Samsung Adaptive Fast Charging.
    Afc,
    /// r269: Huawei Fast Charge Protocol (listed fixed voltages).
    Fcp,
    /// r269: Huawei SuperCharge Protocol (programmable voltage; falls
    /// back to FCP on an FCP-only adapter).
    Scp,
    /// r314: UFCS (T/TAF 083, programmable voltage over a D+/D- UART).
    Ufcs,
}

impl Protocol {
    pub const ALL: [Self; 9] = [
        Self::PdFixed,
        Self::Pps,
        Self::Avs,
        Self::Qc2,
        Self::Qc3,
        Self::Afc,
        Self::Fcp,
        Self::Scp,
        Self::Ufcs,
    ];

    /// The row label. The tester's font has digits, space, `.`, `-`, `:`,
    /// `/` and a subset of capitals only.
    pub fn label(self) -> &'static [u8] {
        match self {
            Self::PdFixed => b"PD PROFILES",
            Self::Pps => b"PD PPS",
            Self::Avs => b"PD AVS",
            Self::Qc2 => b"QC 2.0",
            Self::Qc3 => b"QC 3.0",
            Self::Afc => b"AFC",
            Self::Fcp => b"HUAWEI FCP",
            Self::Scp => b"HUAWEI SCP",
            Self::Ufcs => b"UFCS",
        }
    }

    /// USB PD protocols ride the PD session; the rest drive D+/D-.
    pub fn is_pd(self) -> bool {
        matches!(self, Self::PdFixed | Self::Pps | Self::Avs)
    }

    pub fn index(self) -> usize {
        Self::ALL.iter().position(|&p| p == self).unwrap_or(0)
    }

    /// The row `dir` places from this one, wrapping.
    pub fn step(self, dir: i16) -> Self {
        let n = Self::ALL.len() as i16;
        Self::ALL[(self.index() as i16 + dir).rem_euclid(n) as usize]
    }
}

/// What the picker shows next to a protocol, from the live facts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// The output is held by this protocol now.
    Active,
    /// A PD protocol the charger advertises (fixed profiles, a PPS or an
    /// AVS range).
    Offered,
    /// A PD protocol the charger's capabilities lack.
    NotOffered,
    /// No PD capabilities seen (no PD charger), or a D+/D- protocol, which
    /// can only be found out by trying.
    Unknown,
}

impl Status {
    pub fn label(self) -> &'static [u8] {
        match self {
            Self::Active => b"ACTIVE",
            Self::Offered => b"OFFERED",
            Self::NotOffered => b"NONE",
            Self::Unknown => b"",
        }
    }
}

/// The facts the picker's status column reads.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Facts {
    /// Source_Capabilities seen in this session.
    pub caps_seen: bool,
    pub fixed_n: usize,
    pub pps_n: usize,
    pub avs_n: usize,
    /// The protocol holding the output now, if any.
    pub active: Option<Protocol>,
}

pub fn status(protocol: Protocol, facts: &Facts) -> Status {
    if facts.active == Some(protocol) {
        return Status::Active;
    }
    if !protocol.is_pd() || !facts.caps_seen {
        return Status::Unknown;
    }
    let offered = match protocol {
        Protocol::PdFixed => facts.fixed_n,
        Protocol::Pps => facts.pps_n,
        _ => facts.avs_n,
    };
    if offered > 0 {
        Status::Offered
    } else {
        Status::NotOffered
    }
}

/// Which protocol holds the output: a live D+/D- session supersedes the
/// PD contract (the overview badge's rule). `dpdm_mode` is the QC task's
/// MODE when its session is live (0 QC2, 1 QC3, 2 AFC, 3 FCP, 4 SCP -
/// r269; an SCP request that fell back to FCP reports 3; 5 UFCS - r314);
/// `pd_kind` the established PD contract's supply (0 fixed, 1 PPS, 2 AVS).
pub fn active(dpdm_mode: Option<u8>, pd_kind: Option<u8>) -> Option<Protocol> {
    match dpdm_mode {
        Some(1) => return Some(Protocol::Qc3),
        Some(2) => return Some(Protocol::Afc),
        Some(3) => return Some(Protocol::Fcp),
        Some(4) => return Some(Protocol::Scp),
        Some(5) => return Some(Protocol::Ufcs),
        Some(_) => return Some(Protocol::Qc2),
        None => {}
    }
    match pd_kind? {
        1 => Some(Protocol::Pps),
        2 => Some(Protocol::Avs),
        _ => Some(Protocol::PdFixed),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_wrap_both_ways() {
        assert_eq!(Protocol::PdFixed.step(-1), Protocol::Ufcs);
        assert_eq!(Protocol::Ufcs.step(1), Protocol::PdFixed);
        assert_eq!(Protocol::Scp.step(1), Protocol::Ufcs);
        assert_eq!(Protocol::Afc.step(1), Protocol::Fcp);
        assert_eq!(Protocol::Pps.step(1), Protocol::Avs);
        for p in Protocol::ALL {
            assert_eq!(p.step(1).step(-1), p);
            assert_eq!(Protocol::ALL[p.index()], p);
        }
    }

    #[test]
    fn labels_use_only_the_tester_font() {
        // X is in the font table but draws as a multiplication cross.
        const FONT: &[u8] = b"0123456789. VAWmu-PSCDBEFGHIKLMNORTUY:/Qksdivp~<>+hb?,_";
        for p in Protocol::ALL {
            assert!(p.label().iter().all(|c| FONT.contains(c)), "{p:?}");
        }
        for s in [Status::Active, Status::Offered, Status::NotOffered] {
            assert!(s.label().iter().all(|c| FONT.contains(c)), "{s:?}");
        }
    }

    #[test]
    fn status_column() {
        let facts = Facts {
            caps_seen: true,
            fixed_n: 4,
            pps_n: 1,
            avs_n: 0,
            active: Some(Protocol::PdFixed),
        };
        assert_eq!(status(Protocol::PdFixed, &facts), Status::Active);
        assert_eq!(status(Protocol::Pps, &facts), Status::Offered);
        assert_eq!(status(Protocol::Avs, &facts), Status::NotOffered);
        assert_eq!(status(Protocol::Qc2, &facts), Status::Unknown);
        assert_eq!(status(Protocol::Fcp, &facts), Status::Unknown);
        assert_eq!(status(Protocol::Scp, &facts), Status::Unknown);
        assert_eq!(status(Protocol::Ufcs, &facts), Status::Unknown);
        let none = Facts::default();
        assert_eq!(status(Protocol::Avs, &none), Status::Unknown);
    }

    #[test]
    fn a_dpdm_session_supersedes_the_pd_contract() {
        assert_eq!(active(None, None), None);
        assert_eq!(active(None, Some(0)), Some(Protocol::PdFixed));
        assert_eq!(active(None, Some(1)), Some(Protocol::Pps));
        assert_eq!(active(None, Some(2)), Some(Protocol::Avs));
        assert_eq!(active(Some(0), Some(2)), Some(Protocol::Qc2));
        assert_eq!(active(Some(1), None), Some(Protocol::Qc3));
        assert_eq!(active(Some(2), Some(0)), Some(Protocol::Afc));
        assert_eq!(active(Some(3), Some(0)), Some(Protocol::Fcp));
        assert_eq!(active(Some(4), None), Some(Protocol::Scp));
        assert_eq!(active(Some(5), Some(0)), Some(Protocol::Ufcs));
    }
}
