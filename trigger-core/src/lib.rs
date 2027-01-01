//! r261: the trigger logic that needs no hardware, split out of the
//! firmware crate so it runs as host tests:
//!
//! - [`limits`]: the FNB58's sink policy for the PD engine (`FnbLimits`,
//!   moved here from `firmware/src/pd_phy.rs`), now with SPR AVS on;
//! - [`apdo`]: one Source_Capabilities object word decoded for display
//!   (fixed, SPR PPS, SPR AVS, EPR AVS);
//! - [`avs`]: the AVS page's ranges and its voltage editor;
//! - [`menu`]: the TRIGGER picker's protocol list;
//! - [`single_wire`]: the Huawei FCP/SCP trigger driver (r269);
//! - [`ufcs`]: the UFCS (T/TAF 083) sink - frames, handshake, session (r314);
//! - [`sniff_history`]: the PD SNIFFER screen's scrollable messages (r349);
//! - [`detect`]: the DETECTION screen's run through the D+/D- protocols (r367);
//! - [`debounce`]: the buttons' debounce (r363);
//! - [`witrn`]: the WITRN K2's PC reports (r357).
//!
//! AVS is implemented against the USB PD 3.2 tables (6.15, 6.16, 6.22)
//! and the engine's own reviewed request path. r315: bench-verified on
//! an AVS charger (VBUS follows 9-20 V in 100 mV steps).

#![cfg_attr(not(test), no_std)]

pub mod apdo;
pub mod avs;
pub mod debounce;
pub mod detect;
pub mod detect_log;
pub mod limits;
pub mod menu;
pub mod single_wire;
pub mod sniff_history;
pub mod ufcs;
pub mod witrn;
