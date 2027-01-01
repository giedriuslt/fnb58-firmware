//! Two-screen UI in the kws-x1 style: a POWER monitor (live V/A/W) and a
//! PD screen (the engine view from the vendored fusb302-pd session,
//! r113). LEFT/RIGHT (and BACK) switch screens; OK on the PD screen
//! signals the PD task. Rendering goes through the Rust LCD driver —
//! every string here must only contain glyphs from lcd.rs FONT_CHARS.

use crate::console::{push_byte, push_bytes};
use crate::buttons;
use crate::lcd::Lcd;
use crate::pd_task::View;
use settings_core::calibration::{Calibration, Quantity, Step, Wizard};
use settings_core::flow::Arrow;
use trigger_core::avs::AvsRange;
use trigger_core::menu::{Protocol, Status};

const BLACK: u16 = 0x0000;
const WHITE: u16 = 0xFFFF;
const GRAY: u16 = 0x7BEF;
const GREEN: u16 = 0x07E0;
const YELLOW: u16 = 0xFFE0;
const CYAN: u16 = 0x07FF;
const MAGENTA: u16 = 0xF81F;
/// r221: the calibration refusal color (kws-x1's ORANGE).
const ORANGE: u16 = 0xF9E0;
/// r269: the Huawei FCP/SCP accent (a soft red, apart from ORANGE's QC).
const RED_BADGE: u16 = 0xFA49;
/// r224: kws-x1's RULE — the dim structural color (header rule, page
/// dots, the idle protocol badge).
const RULE: u16 = 0x3186;
/// r314: the UFCS accent (a violet, apart from the other triggers').
const UFCS_ACCENT: u16 = 0xA2FF;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Power,
    /// r227: the graph screen (kws-x1's Graph tab — the per-second
    /// power/voltage/current history plot).
    Graph,
    /// r226: the energy screen (kws-x1's Energy tab — the charge /
    /// energy / time totals, checkpointed to the journal).
    Energy,
    /// r239: the REC screen — the offline recorder (calibrated V/I
    /// samples into the external flash's free area; the interval is a
    /// settings row). OK opens an action menu (START / STOP / RESUME /
    /// CLEAR by state); CLEAR erases one sector per main-loop tick.
    Rec,
    Pd,
    /// r233: the PD SNIFF screen (kws-x1's PD Sniff — the messages the
    /// passthrough sniffer hears between the charger and the device).
    Sniff,
    /// r229: the PD PROFILES screen (kws-x1's draw_fixed — the
    /// advertised fixed PDOs as a selector; OK requests the previewed
    /// profile through the r173 PD-native re-request).
    Profiles,
    /// r238: the CABLE screen (kws-x1's Detail::Cable page): the
    /// e-marker's identity summary, raw VDOs, SVID modes, maker info and
    /// statuses, in sections browsed OK-gated; the browse mode's OK asks
    /// (kws-x1's long-OK → SOP' discovery at fixed 5 V).
    Cable,
    /// r189: the QC2.0 trigger screen (targets 5/9/12/20 V, OK = REQ).
    Qc,
    /// r196: the QC3.0 continuous screen (target in mV, 200 mV steps).
    Qc3,
    /// r198: the AFC screen (5 V / 9 V single-wire requests).
    Afc,
    /// r269: the Huawei FCP screen (the adapter's listed fixed voltages:
    /// 5 / 9 / 12 V rows, as AFC).
    Fcp,
    /// r269: the Huawei SCP screen (an adjustable setpoint, as QC3; falls
    /// back to FCP on an FCP-only adapter).
    Scp,
    /// r314: the UFCS screen (a programmable voltage within the source's
    /// output modes, as SCP).
    Ufcs,
    /// r261: the TRIGGER picker - the one starting screen for every
    /// trigger protocol (PD fixed, PPS, AVS, QC2, QC3, AFC). OK enters the
    /// row cursor, OK opens the chosen protocol's page; BACK on an
    /// unfocused protocol page comes back here. The protocol pages left
    /// the screen cycle.
    Trigger,
    /// r367: the DETECTION screen: what the charger speaks. The PD rows are
    /// its offer; OK, OK asks for every D+/D- protocol in turn.
    Detect,
    /// r261: the PD AVS page (SPR AVS, 9 V to 15/20 V in 100 mV steps;
    /// the current follows the APDO). Bench-verified r315 (9-20 V).
    Avs,
    /// r199: the ripple scope screen (kws-x1's Ripple tab).
    Ripple,
    /// r218: the settings screen (the stored settings; LR cycles the
    /// shown value, OK saves it to the external-flash store).
    Settings,
    /// r221: the calibration wizard (kws-x1's Calibration page as a
    /// screen of its own). r273: two subpages, VOLTAGE (zero with the
    /// input shorted, then the gain entry) and CURRENT (zero with no
    /// load, then the gain entry); OK picks one, leaving abandons it.
    Cal,
}

/// The screen cycle order (LEFT/RIGHT walk it in both directions).
/// r248: the user's order — the PD screens (the profiles and the PPS
/// editor) right after the overview, then the trigger screens, the
/// energy/rec pair, and everything else after. r261: the six trigger
/// pages (PD fixed, PPS, AVS, QC2, QC3, AFC) are reached through the one
/// TRIGGER picker in their place.
/// r278: LINES left the cycle (its D+/D- readout lives on the overview).
const SCREEN_CYCLE: [Screen; 11] = [
    Screen::Power,
    Screen::Trigger,
    Screen::Detect,
    Screen::Energy,
    Screen::Rec,
    Screen::Graph,
    Screen::Sniff,
    Screen::Cable,
    Screen::Ripple,
    Screen::Settings,
    Screen::Cal,
];

/// r225: pub(crate) — the console 'x' command advances the screen
/// remotely (the screenshot workflow's navigation).
pub(crate) fn next_screen(screen: Screen, dir: i16) -> Screen {
    // r261: a protocol page navigates as the TRIGGER picker it opened from.
    let screen = if protocol_of(screen).is_some() {
        Screen::Trigger
    } else {
        screen
    };
    let i = SCREEN_CYCLE.iter().position(|&s| s == screen).unwrap_or(0);
    let next = (i as i16 + dir).rem_euclid(SCREEN_CYCLE.len() as i16) as usize;
    SCREEN_CYCLE[next]
}

/// r261: the page each picker row opens.
pub(crate) fn protocol_screen(protocol: Protocol) -> Screen {
    match protocol {
        Protocol::PdFixed => Screen::Profiles,
        Protocol::Pps => Screen::Pd,
        Protocol::Avs => Screen::Avs,
        Protocol::Qc2 => Screen::Qc,
        Protocol::Qc3 => Screen::Qc3,
        Protocol::Afc => Screen::Afc,
        Protocol::Fcp => Screen::Fcp,
        Protocol::Scp => Screen::Scp,
        Protocol::Ufcs => Screen::Ufcs,
    }
}

/// r261: the picker row a protocol page belongs to (None: not a protocol
/// page).
pub(crate) fn protocol_of(screen: Screen) -> Option<Protocol> {
    Protocol::ALL
        .into_iter()
        .find(|&protocol| protocol_screen(protocol) == screen)
}

/// r261: the picker's live facts - the advertised PD kinds (from the
/// caps evidence store) and the protocol holding the output.
pub(crate) fn trigger_facts() -> trigger_core::menu::Facts {
    use core::sync::atomic::Ordering;
    let (raws, count) = crate::pd_task::caps_raw();
    let mut ranges = [AvsRange::default(); trigger_core::avs::MAX_RANGES];
    let avs_n = trigger_core::avs::collect(&raws[..count], &mut ranges);
    let state = crate::qc_task::STATE.load(Ordering::Relaxed);
    // The overview badge's rule: QC/AFC session states 3/5/7, r269 the
    // FCP/SCP session state 9 (an SCP request that fell back to FCP
    // counts as FCP).
    // r314: the UFCS session state 11.
    let dpdm = (state == 3 || state == 5 || state == 7 || state == 9 || state == 11).then(|| {
        let mode = crate::qc_task::MODE.load(Ordering::Relaxed);
        if mode == crate::qc_task::MODE_SCP
            && crate::qc_task::SW_FELL_BACK.load(Ordering::Relaxed)
        {
            crate::qc_task::MODE_FCP
        } else {
            mode
        }
    });
    let view = &crate::pd_task::VIEW;
    let contracted =
        view.phase.load(Ordering::Relaxed) == 11 || view.contract.load(Ordering::Relaxed);
    let kind = crate::pd_task::CONTRACT_KIND.load(Ordering::Relaxed);
    let pd_kind = contracted.then_some(if kind == 0xFF { 0 } else { kind });
    trigger_core::menu::Facts {
        caps_seen: count > 0,
        fixed_n: crate::pd_task::CAPS_N.load(Ordering::Relaxed),
        pps_n: crate::pd_task::PPS_N.load(Ordering::Relaxed),
        avs_n,
        active: trigger_core::menu::active(dpdm, pd_kind),
    }
}

/// r261: the AVS ranges of the current caps.
pub(crate) fn avs_ranges() -> ([AvsRange; trigger_core::avs::MAX_RANGES], usize) {
    let (raws, count) = crate::pd_task::caps_raw();
    let mut ranges = [AvsRange::default(); trigger_core::avs::MAX_RANGES];
    let n = trigger_core::avs::collect(&raws[..count], &mut ranges);
    (ranges, n)
}

/// What a button press means to the UI (buttons.rs order:
/// LEFT, OK, BACK, RIGHT).
pub enum Press {
    None,
    Switch(Screen),
    /// r173: the OK-commit in voltage selection — a PD-native voltage
    /// change (new Request from Ready), not a session restart.
    Commit,
    /// r171: cycle the request target one step (1 = RIGHT = next, -1 =
    /// LEFT = previous) while the PPS screen is in voltage selection.
    Voltage(i16),
    /// r172: the selection mode toggled — redraw the hint line.
    Hint,
    /// r199: cycle the ripple timebase (kws-x1 buttons.rs:1657 — a held
    /// capture cannot be re-timed, so this also drops the hold).
    RippleTime(i16),
    /// r199: cycle the ripple vertical scale (kws-x1 buttons.rs:1666).
    RippleScale(i16),
    /// r199: toggle the ripple run/hold (kws-x1 buttons.rs:1674).
    RippleHold,
    /// r221: the calibration screen's entry adjust — Left/Right walk
    /// the entered value toward the reference meter's reading (the
    /// held-button repeat comes from the main loop).
    CalAdjust(i16),
    /// r221: the calibration screen's OK — take the zero / confirm the
    /// entry / apply the finished calibration.
    CalOk,
    /// r273: RIGHT on a calibration zero step — skip it (keep the
    /// applied zero) and go to the gain entry.
    CalSkip,
    /// r226: the settings page's row cursor (Idle -> Row mode).
    SetRow(i16),
    /// r227: the graph's focused value (trace, or the time window).
    GraphTrace(i16),
    GraphWindow(i16),
    /// r229: the profiles selector's previewed row (editing mode).
    Profile(i16),
    /// r235: the PPS page's focused value (volts, or amps).
    PpsVolts(i16),
    PpsAmps(i16),
    /// r238: the cable page's section flip (browsing mode).
    CablePage(i16),
    /// r238: the cable page's ask — the browse mode's OK (kws-x1's
    /// long-OK → the SOP' e-marker discovery).
    CableAsk,
    /// r239: the REC menu's cursor move (browsing the action list).
    RecSel(i16),
    /// r239: the REC menu's execute — the highlighted action (START /
    /// STOP / RESUME / CLEAR by state).
    RecRun(usize),
    /// r261: the AVS page's voltage editor (one press = 100 mV).
    AvsVolts(i16),
    /// r367: the detection's start and stop.
    DetectStart,
    DetectStop,
    /// r349: the sniffer's messages, one row older (-1) or newer (1).
    SniffScroll(i16),
}

/// r199: what LEFT/RIGHT adjust on the open ripple screen, in OK's order
/// (kws-x1 buttons.rs RippleFocus; long-OK's reset-to-defaults has no
/// fnb58 equivalent — no long-press support — so BACK only closes).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum RippleFocus {
    Time,
    Scale,
    Capture,
}

impl RippleFocus {
    fn next(self) -> Self {
        match self {
            Self::Time => Self::Scale,
            Self::Scale => Self::Capture,
            Self::Capture => Self::Time,
        }
    }
}

/// r227: what LEFT/RIGHT change on the open graph (kws-x1's
/// GraphFocus; None = closed, LEFT/RIGHT navigate).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphFocus {
    Trace,
    Window,
}

/// r229: the overview's palette per voltage level (kws-x1's
/// level_color) — the PD PROFILES and QC2 rows use it for the volts.
fn level_color(mv: u16) -> u16 {
    match mv {
        0..=5_500 => WHITE,
        5_501..=9_500 => CYAN,
        9_501..=12_500 => GREEN,
        12_501..=15_500 => YELLOW,
        _ => ORANGE,
    }
}

/// r227: the graph's full scale is the peak plus 10% headroom, rounded
/// up to one of these steps (times a power of ten), so the top line is
/// a round number the trace stays below: 22 W becomes 25 W (kws-x1's
/// graph_scale).
const GRAPH_HEADROOM_PERCENT: u64 = 10;
const GRAPH_SCALE_STEPS: [u64; 10] = [10, 12, 15, 20, 25, 30, 40, 50, 60, 80];

fn graph_scale(peak: u32) -> u32 {
    let wanted = (u64::from(peak) * (100 + GRAPH_HEADROOM_PERCENT)).div_ceil(100);
    let mut decade = 1u64;
    loop {
        if let Some(step) = GRAPH_SCALE_STEPS
            .iter()
            .map(|step| step * decade)
            .find(|step| *step >= wanted)
        {
            return u32::try_from(step).unwrap_or(u32::MAX);
        }
        decade *= 10;
    }
}

/// r227: a full scale in milli-units as its shortest exact decimal,
/// e.g. 25000 is "25", 1500 is "1.5" and 250 is "0.25" (kws-x1's
/// scale_label). NUL-terminated; returns the length.
fn scale_label(buf: &mut [u8; 24], milli: u32) -> usize {
    let (v, dec) = if milli.is_multiple_of(1000) {
        (milli / 1000, 0)
    } else if milli.is_multiple_of(100) {
        (milli / 100, 1)
    } else {
        (milli / 10, 2)
    };
    let mut l = Line12::new();
    l.num_u32(v, dec);
    let n = l.len.min(buf.len() - 1);
    buf[..n].copy_from_slice(&l.buf[..n]);
    buf[n] = 0;
    n
}

/// r227: `content` wrapped in "< " / " >" when focused (kws-x1's
/// framed labels). NUL-terminated; returns the length.
fn framed(buf: &mut [u8; 24], content: &[u8], focused: bool) -> usize {
    let mut n = 0;
    if focused {
        n = push_bytes(&mut buf[..], n, b"< ");
    }
    for &b in content {
        if n < 23 {
            n = push_byte(&mut buf[..], n, b);
        }
    }
    if focused && n < 22 {
        n = push_byte(&mut buf[..], n, b' ');
        n = push_byte(&mut buf[..], n, b'>');
    }
    buf[n] = 0;
    n
}

/// r310: the colour of a trigger page's adjust box (the CAL/SET rule):
/// YELLOW while the value is being adjusted (the page's edit mode), the
/// page's own accent while it is merely selected.
const fn edit_color(editing: bool, accent: u16) -> u16 {
    if editing { YELLOW } else { accent }
}

/// r260: the graph's label boxes (rows `y0..=y1`, one x span per label,
/// left to right), which the per-column plot clear keeps out of.
struct PlotLabels {
    y0: u16,
    y1: u16,
    spans: [(u16, u16); 3],
}

impl PlotLabels {
    /// Fill x0..=x1, ya..=yb BLACK, except inside the label boxes.
    async fn clear(&self, lcd: &mut Lcd, x0: u16, x1: u16, ya: u16, yb: u16) {
        if yb < self.y0 || ya > self.y1 {
            lcd.fill_window(x0, ya, x1, yb, BLACK).await;
            return;
        }
        if ya < self.y0 {
            lcd.fill_window(x0, ya, x1, self.y0 - 1, BLACK).await;
        }
        if yb > self.y1 {
            lcd.fill_window(x0, self.y1 + 1, x1, yb, BLACK).await;
        }
        // The label band itself, between the boxes.
        let (by0, by1) = (ya.max(self.y0), yb.min(self.y1));
        let mut start = x0;
        for &(s0, s1) in &self.spans {
            if s1 < start || s0 > x1 {
                continue;
            }
            if s0 > start {
                lcd.fill_window(start, by0, s0 - 1, by1, BLACK).await;
            }
            start = s1 + 1;
        }
        if start <= x1 {
            lcd.fill_window(start, by0, x1, by1, BLACK).await;
        }
    }
}

/// r235: what LEFT/RIGHT adjust on the PPS page (kws-x1's PpsFocus;
/// None = closed, LEFT/RIGHT navigate, OK opens).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PpsFocus {
    Volts,
    Amps,
}

/// r226: the settings page's three states (kws-x1's Row focus and
/// value editors): Idle (LEFT/RIGHT navigate; OK enters), Row (the
/// cursor picks the row; OK opens the editor), Edit (LEFT/RIGHT change
/// the row's value; OK saves; BACK steps back).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetMode {
    Idle,
    Row,
    Edit,
}

/// r340: the SET rows in the cursor's order: down the left column, then
/// down the right one. Pub: the main loop edits the cursor row's value.
pub const SET_DIM: usize = 0;
pub const SET_IDLE: usize = 1;
pub const SET_WAKE: usize = 2;
pub const SET_TONE: usize = 3;
pub const SET_ENERGY: usize = 4;
pub const SET_REC: usize = 5;
pub const SET_PASS: usize = 6;
pub const SET_LINK: usize = 7;
/// r253: how many rows there are; the main loop's cursor wraps on it.
pub const SET_ROWS: usize = 8;
/// r340: the SET cards' geometry, two columns of up to SET_COLUMN cards.
/// The last one ends at 205, above the hint. A card's label starts 3 rows
/// above its top edge (card()), so the gap between cards must be 3 or more.
const SET_COLUMN: usize = 4;
const SET_X: [u16; 2] = [4, 162];
const SET_CARD_W: u16 = 154;
const SET_TOP: u16 = 34;
const SET_CARD_ROWS: u16 = 40;
const SET_PITCH: u16 = 44;
/// The value inside its card: 21 px tall at scale 3, SET_VALUE_CELLS wide
/// (the longest is "10 MIN").
const SET_VALUE_ROW: u16 = 11;
const SET_VALUE_CELLS: usize = 6;
/// r335: the SET page's layout word ([`Ui::page_changes`]).
const SET_PAGE: u32 = 0x5345_0001;

pub struct Ui {
    pub screen: Screen,
    /// r172: the PPS screen's voltage-selection mode (OK enters, OK
    /// commits, BACK exits; LEFT/RIGHT cycle the target inside it).
    pub selecting: bool,
    /// r289: the PD-ACTIVE child window is up over a legacy page (a
    /// D+/D- trigger's OK while a PD session holds the port): it owns
    /// the buttons, and the page's body draws pause under it.
    pub pd_modal: bool,
    /// r289: the child window is on the panel (its draw waits out BUSY).
    pub pd_modal_drawn: bool,
    /// PD-view identity at the last redraw (values that change rarely).
    pd_phase: u8,
    pd_mv: u16,
    pd_ma: u16,
    pd_err: u16,
    /// r171: the armed target voltage (PPS screen's TGT line).
    pd_tgt: u16,
    /// r235: the PPS page's state — the focus (None = closed), the set
    /// voltage/current.
    pub pps_focus: Option<PpsFocus>,
    pub pps_mv: u16,
    pub pps_ma: u16,
    /// r261: the TRIGGER picker - the row cursor's mode (OK-gated, the
    /// r222 directive) and the highlighted protocol.
    pub trig_pick: bool,
    pub trig_sel: Protocol,
    /// r367: DETECTION asks before it starts: the output goes to 9 V.
    pub detect_ask: bool,
    /// r261: the AVS page - the voltage editor's focus and the set voltage.
    pub avs_focus: bool,
    pub avs_mv: u16,
    /// r195: the dynamic rows' last in-place update (ms, wrapping u32).
    qc_dyn_at: u32,
    /// r331: what the open trigger page (the picker, or a protocol's page)
    /// has on the panel, one word per field ([`Ui::page_changes`]).
    /// `None` = nothing yet.
    page_drawn: Option<PageKeys>,
    /// r331: the body is black already (a screen switch just filled the
    /// panel), so the page's first draw need not clear it a second time.
    body_blank: bool,
    /// r229: the profiles selector's state (kws-x1's editing flag and
    /// the previewed row).
    pub profiles_edit: bool,
    /// r286: a stored-target boot's voltage, waiting for the offer to put
    /// the PROFILES preview on its row (0 = none).
    pub profiles_boot_mv: u16,
    pub profiles_sel: usize,
    /// r233: the sniff body's identity (the message count; r349: u32, and the
    /// view's top row).
    sniff_drawn: (u32, Option<u32>),
    /// r349: scrolling through the sniffer's messages: the top row's message
    /// (None = the newest ones), and the log it was opened on.
    sniff_top: Option<u32>,
    sniff_log: u32,
    /// r350: when the list was last drawn (boot-relative ms).
    sniff_at: u32,
    /// r343: the MCU's temperature in whole degrees C (SETTINGS' footer;
    /// None = not read yet).
    pub temp_c: Option<i32>,
    /// r325: the flipped-plug tag is in the title bar.
    flip_drawn: bool,
    /// r326: a device holds its own PD contract: the trigger pages show
    /// that instead ([`Ui::draw_lock`]). Since when its PD talk is heard,
    /// and the contract line on the panel.
    locked: bool,
    lock_since: Option<u32>,
    lock_drawn: Option<[u8; 24]>,
    /// r238: the cable page — the browse mode (OK-gated sections, the
    /// r222 directive), the section on view, and the two draw gates (the
    /// static passthrough notice; the live state tuple).
    pub cable_browse: bool,
    pub cable_page: u16,
    cable_notice: bool,
    pub cable_ident: Option<(crate::pd_task::CableData, bool, u32, Option<u16>)>,
    /// r239: the REC screen — the action menu (OK-gated, the r222
    /// directive) and its cursor, plus the two draw gates (the static
    /// state line; the live counters redraw on change).
    pub rec_menu: bool,
    /// r239e: the CLEAR confirm dialog (destructive action — the OK on
    /// the CLEAR item opens NO/YES instead of executing).
    pub rec_confirm: bool,
    pub rec_sel: usize,
    /// r239c: the two draw gates' caches (structural / live).
    pub rec_struct: (u8, bool, bool, bool, usize, u32, u32),
    pub rec_live: (u32, u16),
    rec_notice: bool,
    /// r227: the graph screen's state (kws-x1 Input's graph fields —
    /// the trace/window are view prefs that persist; the focus closes
    /// on leaving, like the ripple's).
    pub graph_focus: Option<GraphFocus>,
    pub graph_trace: settings_core::power_history::GraphTrace,
    pub graph_window: settings_core::power_history::GraphWindow,
    /// r227: the graph body's identity (the latest second-average, the
    /// trace/window/focus) — a change redraws, so the ~600-fill plot
    /// runs at the 1 Hz sample rate, not every loop tick.
    graph_drawn: (
        Option<(u16, u16, u32)>,
        settings_core::power_history::GraphTrace,
        settings_core::power_history::GraphWindow,
        Option<GraphFocus>,
    ),
    /// r199: the ripple screen's state (kws-x1 Input's ripple_* fields,
    /// buttons.rs:964-968 — transient, never persisted).
    pub ripple_focus: Option<RippleFocus>,
    pub ripple_hold: bool,
    pub ripple_timebase: ripple_core::ripple::Timebase,
    pub ripple_scale: ripple_core::ripple::Scale,
    /// r218: the settings screen's selection — an index into
    /// `settings::DIM_CHOICES`, re-read from the applied value on
    /// screen entry (enter()). Pub: the main loop's commit arm reads it.
    pub set_sel: usize,
    /// r226: the settings page's mode and row cursor, plus the edited
    /// energy-interval index (settings-core's ALL order) and the r233
    /// PD passthrough toggle.
    pub set_mode: SetMode,
    pub set_row: usize,
    pub set_energy: usize,
    pub set_passthrough: bool,
    /// r239: the REC-interval row's edited value (the REC_INTERVALS
    /// index), re-read from the applied value on entry.
    pub set_rec: usize,
    /// r253: the BUTTON TONE row's edited value (true = the click is
    /// off), re-read from the applied value on entry.
    pub set_tone_muted: bool,
    /// r333: the MOTION WAKE row's edited value (true = off), re-read from
    /// the applied value on entry.
    pub set_wake_off: bool,
    /// r340: the IDLE SCREEN row's edited value (true = fully off), re-read
    /// from the applied value on entry.
    pub set_idle_off: bool,
    /// r357: the PC PROTOCOL row's edited value (true = WITRN K2), re-read
    /// from the applied value on entry.
    pub set_link_k2: bool,
    /// r221: the calibration wizard (created fresh on the OK that
    /// enters it, from the applied calibration; nothing applies until
    /// the last OK). r226: `cal_active` gates the wizard — without it
    /// the screen is the landing (LEFT/RIGHT navigate, OK enters).
    pub cal_wizard: Wizard,
    pub cal_active: bool,
    /// r273: the landing's subpage picker — `cal_picking` while LR
    /// chooses between the VOLTAGE and CURRENT cards, `cal_pick` the
    /// highlighted one (kept while its wizard runs: BACK returns to it).
    cal_picking: bool,
    cal_pick: Quantity,
    /// r221: the calibration body's identity (step + entry + refusal —
    /// a change redraws the body) and the last-drawn live register pair
    /// (a change updates the zero box / NOW row in place).
    cal_ident: u32,
    cal_live: (u16, u16, bool),
    /// r371: the entry value on the screen; it changes without a body redraw.
    cal_entered: Option<u32>,
    /// r199: the ripple plot's last redraw (100 ms cadence like the
    /// capture) and the chrome identity at it (focus/hold/scale/timebase
    /// packed — a change redraws immediately, not on the next capture).
    ripple_at: u32,
    ripple_tag: u16,
    /// r242: the overview's structural gate — the badge color the card
    /// chrome was last drawn with (the PROTOCOL card wears it; the other
    /// cards are static). force_repaint's u16::MAX forces the cards back
    /// after a screen entry or a shot.
    power_struct: u16,
    /// r275: the PROTOCOL badge as last drawn (text + color); it redraws
    /// only on change (see draw_power).
    power_badge: Option<([u8; 24], u16)>,
    /// r279: the x the POWER value and its MAX line were last drawn at
    /// (they follow the voltage's first digit, see draw_power); 0 = not
    /// drawn since the chrome.
    power_x: u16,
    /// r366: the overview's readings as last drawn (see [`live`]).
    power_cells: PowerCells,
    /// r341: the panel is turned 180 degrees (main.rs sets it with
    /// `Lcd::set_inverted`): the current's arrow turns with it.
    pub rotated: bool,
    /// r341: the current's arrow and its glint's step as last drawn; the
    /// outer None = not drawn since the screen was cleared.
    flow_drawn: Option<Flow>,
    /// r342: the glint's step, 0..FLOW_STEPS.
    flow_step: u8,
    /// r242: the energy screen's structural gate (the cards + labels are
    /// static; the totals redraw live in place).
    energy_struct: u16,
    /// r242: the energy note's last-drawn identity (the memory index +
    /// the journal's save outcome) — the note redraws only on change
    /// (its band erase made the every-tick erase+draw cycle flicker).
    energy_note: (u16, bool),
}

/// r278: the hint bar's top row: 240 - 1 (the one empty row) - 14 (a
/// scale 2 glyph's height).
const HINT_Y: u16 = 225;
/// r289: the PD-ACTIVE child window's box (x0, y0, x1, y1).
const PD_MODAL_BOX: (u16, u16, u16, u16) = (36, 62, 284, 172);

/// r278: the overview's card tops (see draw_power): VOLTAGE 34..78,
/// CURRENT 86..130, POWER + D+/D- 138..186, PROTOCOL 194..216, then the
/// hint bar at HINT_Y (225..238).
const OV_V_Y: u16 = 34;
const OV_I_Y: u16 = 86;
const OV_P_Y: u16 = 138;
const OV_S_Y: u16 = 194;
/// r278: the peaks' column in the VOLTAGE/CURRENT cards.
const OV_PEAK_X: u16 = 226;
/// r342: the current's arrow at the right of the PROTOCOL strip, between the
/// badge text (..150) and the heartbeat square (300..): x 246..289, y 197..213.
const OV_FLOW_X: u16 = 246;
const OV_FLOW_W: u16 = 44;
const OV_FLOW_H: u16 = 17;
/// r342: the glint runs through in 8 steps of 7 px, a step every 250 ms;
/// the last one is past the tip.
const FLOW_STEPS: u32 = 8;
const FLOW_STEP_MS: u32 = 250;
const FLOW_GLINT: u16 = 7;

/// r342: the arrow and its glint's step, None = no arrow.
type Flow = Option<(Arrow, u8)>;

/// r341: column `i` of the arrow's box; r342: with a white glint that moves
/// from the tail to the tip by step.
fn flow_column(flow: Flow, i: u16) -> [u16; OV_FLOW_H as usize] {
    const MID: u16 = OV_FLOW_H / 2;
    let mut column = [BLACK; OV_FLOW_H as usize];
    let Some((arrow, step)) = flow else {
        return column;
    };
    let from_tip = match arrow {
        Arrow::Left => i,
        Arrow::Right => OV_FLOW_W - 1 - i,
    };
    // The head widens by one per column behind the tip, then the 5 px shaft.
    let half = if from_tip <= MID { from_tip } else { 2 };
    let glint = u16::from(step) * FLOW_GLINT;
    for off in 0..=half {
        // Slanted like the head, so it leaves along the head's edge.
        let along = OV_FLOW_W - 1 - from_tip + off;
        let lit = (glint..glint + FLOW_GLINT).contains(&along);
        let color = if lit { WHITE } else { CYAN };
        column[usize::from(MID - off)] = color;
        column[usize::from(MID + off)] = color;
    }
    column
}

/// r278: a meter reading in the r222 format, `v` thousandths with 3
/// decimals and the unit glued on ("20.000V").
fn reading(v: u32, unit: &[u8]) -> Line12 {
    let mut l = Line12::new();
    l.num_u32(v, 3);
    l.push(unit);
    l
}

/// Draw a NUL-terminated copy of `s` (truncated to fit the buffer).
async fn text(lcd: &mut Lcd, x: u16, y: u16, s: &[u8], scale: u8, color: u16) {
    // The panel holds 53 scale-1 cells (r343: 23 cut the CALIBRATION notes).
    let mut buf = [0u8; 54];
    let n = s.len().min(53);
    buf[..n].copy_from_slice(&s[..n]);
    lcd.draw_text(x, y, &buf, scale, color, BLACK).await;
}

/// r276: a text FIELD — `s` (up to a NUL) drawn as exactly `cells`
/// opaque cells starting at `x`, left-aligned or right-aligned inside
/// the field, so ONE draw both shows the new text and erases whatever
/// a longer (or differently placed) previous string left there: the
/// ripple screen's "< HOLD >" -> "< RUN >" left the old " >" behind
/// (the double arrows). No fill_window first, so nothing blinks; the
/// field must cover every position its text can take (`cells` >= the
/// longest string; a longer `s` is drawn whole and widens the field).
/// The field keeps a fixed 6*scale px grid from `x`, so stale glyphs
/// always sit in cells the blanks repaint (draw_char leaves the gap
/// column between cells untouched).
async fn field(
    lcd: &mut Lcd,
    x: u16,
    y: u16,
    s: &[u8],
    cells: usize,
    right: bool,
    scale: u8,
    color: u16,
) {
    let mut buf = [b' '; 33];
    let n = s.iter().position(|&c| c == 0).unwrap_or(s.len()).min(32);
    let cells = cells.clamp(n, 32);
    let at = if right { cells - n } else { 0 };
    buf[at..at + n].copy_from_slice(&s[..n]);
    buf[cells] = 0;
    lcd.draw_text(x, y, &buf, scale, color, BLACK).await;
}

/// r366: the characters on the panel in each of the overview's readings,
/// 0 = not drawn yet. The array lengths are the fields' widths in cells.
#[derive(Default)]
struct PowerCells {
    volts: [u8; 7],
    amps: [u8; 7],
    peak_volts: [u8; 7],
    peak_amps: [u8; 7],
    watts: [u8; 8],
    peak_watts: [u8; 9],
    dp: [u8; 6],
    dm: [u8; 6],
}

/// r366: [`field`] for a reading that is refreshed all the time: draws only
/// the characters that differ from `shown` (one per cell) and records them
/// there. The caller zeroes `shown` whenever it clears the panel under it.
async fn live(lcd: &mut Lcd, x: u16, y: u16, s: &[u8], shown: &mut [u8], right: bool, scale: u8, color: u16) {
    let cells = shown.len();
    let n = s.len().min(cells);
    let at = if right { cells - n } else { 0 };
    let mut x = x;
    for (i, old) in shown.iter_mut().enumerate() {
        let ch = if (at..at + n).contains(&i) { s[i - at] } else { b' ' };
        if *old != ch {
            lcd.draw_char(x, y, ch, scale, color, BLACK).await;
            *old = ch;
        }
        x += 6 * u16::from(scale);
    }
}

/// r224: kws-x1's labelled_outline — a 1 px rounded outline in `color`
/// with `label` sitting ON the top edge, the edge cut away under it.
async fn card(lcd: &mut Lcd, x0: u16, y0: u16, x1: u16, y1: u16, label: &[u8], color: u16) {
    lcd.rounded_outline(x0, y0, x1, y1, 5, color).await;
    let lw = label.len() as u16 * 6;
    let lx = x0 + 8;
    lcd.fill_window(lx - 3, y0, lx + lw + 2, y0, BLACK).await;
    text(lcd, lx, y0 - 3, label, 1, color).await;
}

/// r349: the sniff body's identities: the message count with this bit when the
/// sniffer stopped, the notices from `NOTICE` on.
const STOPPED: u32 = 1 << 30;
const NOTICE: u32 = 1 << 31;
/// r350: the least time between two draws of the live list.
const SNIFF_REDRAW_MS: u32 = 200;
/// r352: under PD SNIFFER's waiting-for-a-device notices. An e-marked cable to
/// the charger hides a flipped device from the FLIP PLUG detection.
const FLIP_TIP: &[u8] = b"DEVICE PLUGGED IN? TRY FLIPPING THE PLUG";

/// r349: the running sniffer heard more messages than one screen shows.
fn sniff_scrollable() -> bool {
    crate::pd_task::SNIFFING.load(core::sync::atomic::Ordering::Relaxed)
        && crate::pd_task::SNIFF_HISTORY.lock(|history| history.borrow().scrollable())
}

/// r331: one word per field of a trigger page; word 0 is the page and its
/// layout (see [`Ui::page_changes`]).
type PageKeys = [u32; 12];

/// r331: fold `values` into one word (FNV-1a over words): a page's layout
/// key, when the layout depends on a whole list (the charger's offer).
fn fold(tag: u32, values: impl Iterator<Item = u16>) -> u32 {
    values.fold(tag, |h, v| (h ^ u32::from(v)).wrapping_mul(0x0100_0193))
}

/// r331: what a target row shows around its text (QC2, AFC, FCP, PD
/// PROFILES): the choice frame, its adjusting colour, the badge.
const ROW_FRAMED: u32 = 1;
const ROW_EDITED: u32 = 2;
const ROW_ACTIVE: u32 = 4;
const ROW_NONE: u32 = 8;

/// r331 (from r314's FCP page): bring a target row's frame and badge from
/// `old` to `new` in place; `old` 0 = the cleared page. Only the part that
/// changed is touched: a frame that moves away is redrawn in black, never
/// cleared with its row.
async fn target_row(lcd: &mut Lcd, y: u16, old: u32, new: u32, accent: u16) {
    const FRAME: u32 = ROW_FRAMED | ROW_EDITED;
    const BADGE: u32 = ROW_ACTIVE | ROW_NONE;
    if new & FRAME != old & FRAME {
        let color = if new & ROW_FRAMED != 0 {
            // r310: yellow while adjusting.
            edit_color(new & ROW_EDITED != 0, accent)
        } else {
            BLACK
        };
        lcd.rounded_outline(4, y - 6, 315, y + 22, 5, color).await;
    }
    if new & BADGE != old & BADGE {
        if old & BADGE != 0 {
            lcd.fill_window(258, y - 2, 312, y + 16, BLACK).await;
        }
        if new & ROW_ACTIVE != 0 {
            lcd.rounded_outline(258, y - 2, 312, y + 16, 5, GREEN).await;
            text(lcd, 265, y + 2, b"ACTIVE", 1, GREEN).await;
        } else if new & ROW_NONE != 0 {
            text(lcd, 270, y + 2, b"NONE", 1, GRAY).await;
        }
    }
}

/// r331: the PPS and AVS pages' OUTPUT line, "OUTPUT 20.000V 3.000A" (21
/// characters, more than Line12 holds): the contract in force, green when
/// it is the set level.
async fn draw_output(lcd: &mut Lcd, y: u16, mv: u16, ma: u16, applied: bool) {
    let mut line = [0u8; 24];
    let mut n = push_bytes(&mut line, 0, b"OUTPUT ");
    n = fixed(&mut line, n, u32::from(mv), 3);
    n = push_bytes(&mut line, n, b"V ");
    n = fixed(&mut line, n, u32::from(ma), 3);
    n = push_byte(&mut line, n, b'A');
    let color = if applied { GREEN } else { GRAY };
    field(lcd, 8, y, &line[..n], 22, false, 1, color).await;
}

/// r331: the bits of row `i` in a packed row word (4 bits per row).
fn row_bits(rows: u32, i: usize) -> u32 {
    (rows >> (i * 4)) & 0xF
}

/// r273: the CAL landing's card tops: VOLTAGE above, CURRENT below.
fn cal_card_y(quantity: Quantity) -> u16 {
    match quantity {
        Quantity::Voltage => 38,
        Quantity::Current => 126,
    }
}

/// r224: a card's value — the number with 3 decimals and the unit glued
/// on (kws-x1's value_with_unit; the r222 V/A/W format). r227: padded
/// to `cells` characters, NOT Line12's 12 — the padded trailing spaces
/// are opaque black cells, and 12 chars overshoots a card's right
/// border (the flickering/partially-missing borders the user caught:
/// the value erased the border every redraw, the card restored it next
/// pass). `cells` must keep the drawn band inside the card.
async fn value_text(
    lcd: &mut Lcd,
    x: u16,
    y: u16,
    v: u32,
    scale: u8,
    unit: &[u8],
    color: u16,
    cells: u16,
) {
    let mut l = Line12::new();
    l.num_u32(v, 3);
    l.push(unit);
    while l.len < cells.min(12) as usize {
        l.push(b" ");
    }
    lcd.draw_text(x, y, l.bytes(), scale, color, BLACK).await;
}

/// r224: `v` with `dec` decimals appended at `n` (X.XXX style).
fn fixed(buf: &mut [u8], mut n: usize, v: u32, dec: usize) -> usize {
    let scale = [1u32, 10, 100, 1000][dec];
    n = crate::console::push_dec(buf, n, v / scale);
    n = push_byte(buf, n, b'.');
    let mut div = scale / 10;
    let frac = v % scale;
    while div > 0 {
        n = push_byte(buf, n, b'0' + ((frac / div) % 10) as u8);
        div /= 10;
    }
    n
}

/// r319: how to get the sink back, under "PASSTHROUGH: SINK OFF".
fn passthrough_note() -> &'static [u8] {
    if crate::pd_task::auto_passthrough() {
        b"UNPLUG THE DEVICE FIRST"
    } else {
        b"SETTINGS: PD PASSTHROUGH OFF"
    }
}

/// r224: the protocol strip's badge and accent (kws-x1's
/// protocol_badge): the QC/AFC trigger supersedes the PD baseline while
/// its session is live (STATE Active/Stepping); a PD contract shows the
/// spec revision and the established voltage/current, session-less
/// phases degrade to the plain-USB badge.
fn protocol_badge() -> ([u8; 24], u16) {
    use core::sync::atomic::Ordering;
    let state = crate::qc_task::STATE.load(Ordering::Relaxed);
    // r252: 7 is the AFC session's state. The gate used to take only the
    // QC session states (3/5), so the AFC arm below was unreachable and a
    // live AFC session never badged the overview.
    if state == 3 || state == 5 || state == 7 || state == 9 || state == 11 {
        let mode = crate::qc_task::MODE.load(Ordering::Relaxed);
        let (name, mv): (&[u8], u16) = match mode {
            // r314: the voltage a live UFCS session holds.
            5 if state == 11 => (b"UFCS ", crate::qc_task::UFCS_SET_MV.load(Ordering::Relaxed)),
            // r269: the voltage a live FCP/SCP session holds.
            3 | 4 if state == 9 => (
                if mode == 4 && !crate::qc_task::SW_FELL_BACK.load(Ordering::Relaxed) {
                    b"SCP "
                } else {
                    b"FCP "
                },
                crate::qc_task::SW_SET_MV.load(Ordering::Relaxed),
            ),
            1 => (b"QC3 ", crate::qc_task::QC3_REQ_MV.load(Ordering::Relaxed)),
            2 => (b"AFC ", crate::qc_task::AFC_SET_MV.load(Ordering::Relaxed)),
            _ => (
                b"QC2 ",
                crate::qc_task::QC2_SET_MV.load(Ordering::Relaxed),
            ),
        };
        // r339: no verdict yet: the output starts at 5 V.
        let mv = if mv == 0 { 5000 } else { mv };
        let mut b = [0u8; 24];
        let mut n = 0;
        n = push_bytes(&mut b, n, name);
        n = fixed(&mut b, n, u32::from(mv), 3);
        b[n] = b'V';
        b[n + 1] = 0;
        let color = match mode {
            2 => MAGENTA,
            3 | 4 => RED_BADGE,
            5 => UFCS_ACCENT,
            _ => YELLOW,
        };
        return (b, color);
    }
    let view = &crate::pd_task::VIEW;
    let phase = view.phase.load(Ordering::Relaxed);
    let mut b = [0u8; 24];
    // r326: a device's own contract, heard in passthrough, reads like one of
    // the meter's. Its Request not heard: no numbers.
    if let Some(device) = crate::pd_task::device_pd() {
        return match device.supply {
            Some((mv, ma)) => (pd_text(device.revision, mv, ma), GREEN),
            None => {
                set(&mut b, b"PD DEVICE");
                (b, RULE)
            }
        };
    }
    match phase {
        11 => {
            // Contracted.
            let b = pd_text(
                view.peer_rev.load(Ordering::Relaxed),
                view.selected_mv.load(Ordering::Relaxed),
                view.selected_ma.load(Ordering::Relaxed),
            );
            (b, GREEN)
        }
        2 => {
            set(&mut b, b"PD FAIL");
            (b, ORANGE)
        }
        10 => {
            set(&mut b, b"PD NEG");
            (b, CYAN)
        }
        // Waiting/Passive/Skipped/NoCapabilities (and anything without a
        // live session): a plain-USB source.
        0 | 1 | 3 | 9 => {
            set(&mut b, b"USB");
            (b, RULE)
        }
        _ => {
            set(&mut b, b"PD");
            (b, RULE)
        }
    }
}

/// "PD <rev>.0 <mv>V <ma>A".
fn pd_text(rev: u8, mv: u16, ma: u16) -> [u8; 24] {
    let mut b = [0u8; 24];
    let mut n = push_bytes(&mut b, 0, b"PD ");
    if (1..=3).contains(&rev) {
        n = push_byte(&mut b, n, b'0' + rev);
        n = push_bytes(&mut b, n, b".0 ");
    } else {
        n = push_bytes(&mut b, n, b"   ");
    }
    n = fixed(&mut b, n, u32::from(mv), 3);
    n = push_bytes(&mut b, n, b"V ");
    n = fixed(&mut b, n, u32::from(ma), 3);
    n = push_bytes(&mut b, n, b"A");
    b[n] = 0;
    b
}

/// Copy `s` NUL-terminated into `b` (the caller returns the array by
/// value; draw_text stops at the NUL).
fn set(b: &mut [u8; 24], s: &[u8]) {
    let n = s.len().min(23);
    b[..n].copy_from_slice(&s[..n]);
    b[n] = 0;
}

impl Ui {
    pub fn new() -> Self {
        Self {
            screen: Screen::Power,
            selecting: false,
            pd_modal: false,
            pd_modal_drawn: false,
            pd_phase: 0xFF,
            pd_mv: 0xFFFF,
            pd_ma: 0xFFFF,
            pd_err: 0xFFFF,
            pd_tgt: 0xFFFF,
            pps_focus: None,
            pps_mv: 5000,
            pps_ma: 1000,
            trig_pick: false,
            trig_sel: Protocol::PdFixed,
            detect_ask: false,
            avs_focus: false,
            avs_mv: 9000,
            qc_dyn_at: 0,
            page_drawn: None,
            body_blank: false,
            profiles_edit: false,
            profiles_boot_mv: 0,
            profiles_sel: 0,
            sniff_drawn: (u32::MAX, None),
            sniff_top: None,
            sniff_log: 0,
            sniff_at: 0,
            temp_c: None,
            flip_drawn: false,
            locked: false,
            lock_since: None,
            lock_drawn: None,
            cable_browse: false,
            cable_page: 0,
            cable_notice: false,
            cable_ident: None,
            rec_menu: false,
            rec_confirm: false,
            rec_sel: 0,
            rec_struct: (0xFF, false, false, false, 0, 0, 0),
            rec_live: (u32::MAX, u16::MAX),
            rec_notice: false,
            graph_focus: None,
            graph_trace: settings_core::power_history::GraphTrace::default(),
            graph_window: settings_core::power_history::GraphWindow::default(),
            graph_drawn: (
                Some((0, 0, 1)),
                settings_core::power_history::GraphTrace::default(),
                settings_core::power_history::GraphWindow::default(),
                None,
            ),
            ripple_focus: None,
            ripple_hold: false,
            ripple_timebase: ripple_core::ripple::Timebase::default(),
            ripple_scale: ripple_core::ripple::Scale::default(),
            ripple_at: 0,
            ripple_tag: 0xFFFF,
            set_sel: 0,
            set_rec: 0,
            set_tone_muted: false,
            set_wake_off: false,
            set_idle_off: false,
            set_link_k2: false,
            set_mode: SetMode::Idle,
            set_row: 0,
            set_energy: 0,
            set_passthrough: false,
            cal_wizard: Wizard::new(Calibration::default(), Quantity::Voltage),
            cal_active: false,
            cal_picking: false,
            cal_pick: Quantity::Voltage,
            cal_ident: u32::MAX,
            cal_live: (0, 0, false),
            cal_entered: None,
            power_struct: u16::MAX,
            power_badge: None,
            power_x: 0,
            power_cells: PowerCells::default(),
            rotated: false,
            flow_drawn: None,
            flow_step: 0,
            energy_struct: u16::MAX,
            energy_note: (u16::MAX, false),
        }
    }

    /// r172 navigation (user spec): LEFT/RIGHT move between screens; OK on
    /// the PPS screen ENTERS voltage selection; inside it LEFT/RIGHT choose
    /// the voltage, OK selects it (re-request), BACK returns to screen
    /// navigation. Only glyphs from lcd.rs FONT_CHARS (no '<'/'>'!).
    pub fn on_press(&mut self, i: usize) -> Press {
        // r326: nothing to trigger, only navigation.
        if self.closed() {
            self.trig_pick = false;
            if i == buttons::OK {
                return Press::None;
            }
            if protocol_of(self.screen).is_some() {
                return Press::Switch(Screen::Trigger);
            }
        }
        // r367: DETECTION: OK asks, OK starts, BACK stops. Nothing else while
        // it runs.
        if self.screen == Screen::Detect && !self.closed() {
            let running = crate::qc_task::detect::report().running;
            match i {
                buttons::BACK if running => return Press::DetectStop,
                _ if running => return Press::None,
                buttons::OK if self.detect_ask => {
                    self.detect_ask = false;
                    return Press::DetectStart;
                }
                buttons::OK | buttons::BACK if self.detect_ask || i == buttons::OK => {
                    self.detect_ask = !self.detect_ask;
                    return Press::Hint;
                }
                _ => {}
            }
        }
        // r261: the TRIGGER picker (the settings page's OK-gated row
        // cursor): OK enters the cursor, LEFT/RIGHT move it, OK opens the
        // highlighted protocol's page, BACK leaves the cursor. Unfocused
        // LEFT/RIGHT/BACK navigate screens.
        if self.screen == Screen::Trigger {
            match i {
                buttons::OK if self.trig_pick => {
                    return Press::Switch(protocol_screen(self.trig_sel));
                }
                buttons::OK => {
                    self.trig_pick = true;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.trig_pick => {
                    self.trig_sel = self.trig_sel.step(if i == buttons::RIGHT { 1 } else { -1 });
                    return Press::Hint;
                }
                buttons::BACK if self.trig_pick => {
                    self.trig_pick = false;
                    return Press::Hint;
                }
                _ => {}
            }
        }
        // r261: the AVS page (the PPS page's shape with one editor - the
        // current follows the APDO): OK focuses the voltage, OK requests,
        // BACK unfocuses; unfocused BACK returns to the picker.
        if self.screen == Screen::Avs {
            match i {
                buttons::OK if self.avs_focus => return Press::Commit,
                buttons::OK => {
                    self.avs_focus = true;
                    return Press::Hint;
                }
                buttons::BACK if self.avs_focus => {
                    self.avs_focus = false;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.avs_focus => {
                    return Press::AvsVolts(if i == buttons::RIGHT { 1 } else { -1 });
                }
                _ => {}
            }
        }
        // r261: BACK on an unfocused protocol page returns to the picker,
        // its row highlighted and the cursor open (one OK re-opens it, LR
        // walks to another protocol). Each page's own focused BACK is
        // handled above/below first, so this only sees unfocused pages.
        // r275: LEFT/RIGHT on an unfocused protocol page close it the same
        // way (they used to fall through to next_screen and jump to the
        // full screen beside TRIGGER). A focused page keeps its LR for its
        // editor (page_focused gates this arm).
        if matches!(i, buttons::BACK | buttons::LEFT | buttons::RIGHT)
            && let Some(protocol) = protocol_of(self.screen)
            && !self.page_focused()
        {
            self.trig_sel = protocol;
            self.trig_pick = true;
            return Press::Switch(Screen::Trigger);
        }
        // r235: the PPS page's focus machine (kws-x1's PpsFocus): OK
        // walks None -> volts -> amps -> request, LEFT/RIGHT adjust the
        // focused value (clamped to the advertised range), BACK closes.
        if self.screen == Screen::Pd {
            match i {
                buttons::OK => {
                    return match self.pps_focus {
                        None => {
                            self.pps_focus = Some(PpsFocus::Volts);
                            Press::Hint
                        }
                        Some(PpsFocus::Volts) => {
                            self.pps_focus = Some(PpsFocus::Amps);
                            Press::Hint
                        }
                        Some(PpsFocus::Amps) => Press::Commit,
                    };
                }
                buttons::BACK if self.pps_focus.is_some() => {
                    self.pps_focus = None;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.pps_focus.is_some() => {
                    let dir = if i == buttons::RIGHT { 1 } else { -1 };
                    return match self.pps_focus {
                        Some(PpsFocus::Volts) => Press::PpsVolts(dir),
                        Some(PpsFocus::Amps) => Press::PpsAmps(dir),
                        None => Press::None,
                    };
                }
                _ => {}
            }
        }
        // r226: the settings page is kws-x1's two-level machine: Idle
        // (LEFT/RIGHT navigate) -> OK -> Row (the cursor picks the row)
        // -> OK -> Edit (LEFT/RIGHT change the row's value, OK saves,
        // BACK steps back a level). The r222 OK-gate directive, grown
        // by the energy row.
        if self.screen == Screen::Settings {
            match self.set_mode {
                SetMode::Idle => {
                    if i == buttons::OK {
                        self.set_mode = SetMode::Row;
                        self.set_row = 0;
                        return Press::Hint;
                    }
                }
                SetMode::Row => match i {
                    buttons::LEFT => return Press::SetRow(-1),
                    buttons::RIGHT => return Press::SetRow(1),
                    buttons::OK => {
                        self.set_mode = SetMode::Edit;
                        return Press::Hint;
                    }
                    buttons::BACK => {
                        self.set_mode = SetMode::Idle;
                        return Press::Hint;
                    }
                    _ => {}
                },
                SetMode::Edit => match i {
                    buttons::LEFT => return Press::Voltage(-1),
                    buttons::RIGHT => return Press::Voltage(1),
                    buttons::OK => return Press::Commit,
                    buttons::BACK => {
                        self.set_mode = SetMode::Row;
                        return Press::Hint;
                    }
                    _ => {}
                },
            }
        }
        // r221: the calibration screen. r226 (user directive, the r222
        // pattern): LEFT/RIGHT always navigate unless the wizard is
        // RUNNING — OK enters the wizard (kws-x1's settings-row OK),
        // then LR adjusts, OK takes the zero/confirms/finishes, and
        // BACK cancels back to the landing.
        // r273: OK on the landing opens the subpage picker (LR moves
        // between the VOLTAGE and CURRENT cards, OK starts that page,
        // BACK leaves); in a page RIGHT on the zero step skips it, BACK
        // returns to the picker.
        if self.screen == Screen::Cal {
            match i {
                buttons::RIGHT if self.cal_active && self.cal_wizard.step == Step::Zero => {
                    return Press::CalSkip;
                }
                buttons::LEFT | buttons::RIGHT if self.cal_active => {
                    return Press::CalAdjust(if i == buttons::RIGHT { 1 } else { -1 });
                }
                buttons::LEFT | buttons::RIGHT if self.cal_picking => {
                    self.cal_pick = match self.cal_pick {
                        Quantity::Voltage => Quantity::Current,
                        Quantity::Current => Quantity::Voltage,
                    };
                    return Press::Hint;
                }
                buttons::OK => {
                    if self.cal_active {
                        return Press::CalOk;
                    }
                    if self.cal_picking {
                        self.cal_active = true;
                        self.cal_wizard =
                            Wizard::new(crate::settings::applied(), self.cal_pick);
                        self.cal_ident = u32::MAX;
                    } else {
                        self.cal_picking = true;
                        self.cal_pick = Quantity::Voltage;
                    }
                    return Press::Hint;
                }
                buttons::BACK if self.cal_active => {
                    self.cal_active = false;
                    self.cal_ident = u32::MAX;
                    return Press::Hint;
                }
                buttons::BACK if self.cal_picking => {
                    self.cal_picking = false;
                    return Press::Hint;
                }
                _ => {}
            }
        }
        // r229: the profiles selector (kws-x1's draw_fixed flow): OK
        // enters, LEFT/RIGHT move the preview, OK requests the
        // previewed profile through the r173 PD-native re-request, BACK
        // cancels. Unfocused LEFT/RIGHT navigate.
        if self.screen == Screen::Profiles {
            match i {
                buttons::OK => {
                    if self.profiles_edit {
                        return Press::Commit;
                    }
                    self.profiles_edit = true;
                    // Seed the preview at the ACTIVE row (kws-x1 seeds
                    // the preview from the contract in force).
                    let n = crate::pd_task::CAPS_N.load(core::sync::atomic::Ordering::Relaxed);
                    let active = crate::pd_task::VIEW.selected_mv
                        .load(core::sync::atomic::Ordering::Relaxed);
                    self.profiles_sel = (0..n)
                        .find(|&i| {
                            crate::pd_task::CAPS_MV[i]
                                .load(core::sync::atomic::Ordering::Relaxed)
                                == active
                        })
                        .unwrap_or(0);
                    return Press::Hint;
                }
                buttons::BACK if self.profiles_edit => {
                    self.profiles_edit = false;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.profiles_edit => {
                    return Press::Profile(if i == buttons::RIGHT { 1 } else { -1 });
                }
                _ => {}
            }
        }
        // r238: the cable page (kws-x1's Detail::Cable): OK enters the
        // section browser (the r222 OK-gate — LEFT/RIGHT navigate
        // screens unfocused), inside it LEFT/RIGHT flip sections, OK asks
        // for the SOP' read (kws-x1's long-OK; the browse-OK here), BACK
        // steps out.
        if self.screen == Screen::Cable {
            match i {
                buttons::OK => {
                    if self.cable_browse {
                        return Press::CableAsk;
                    }
                    self.cable_browse = true;
                    self.cable_page = 0;
                    // Section 0 (+1) is on view (the closure's
                    // scroll-driven MODES read keys on this marker).
                    crate::pd_task::CABLE_SECTION.store(1, core::sync::atomic::Ordering::Relaxed);
                    return Press::Hint;
                }
                buttons::BACK if self.cable_browse => {
                    self.cable_browse = false;
                    crate::pd_task::CABLE_SECTION.store(0, core::sync::atomic::Ordering::Relaxed);
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.cable_browse => {
                    return Press::CablePage(if i == buttons::RIGHT { 1 } else { -1 });
                }
                _ => {}
            }
        }
        // r349: the sniffer's messages: OK opens the scrolling at the newest
        // ones (only when there are more than one screen of them), LEFT goes to
        // older and RIGHT to newer ones, OK or BACK returns to the live list.
        if self.screen == Screen::Sniff {
            match i {
                buttons::OK | buttons::BACK if self.sniff_top.is_some() => {
                    self.sniff_top = None;
                    return Press::Hint;
                }
                buttons::OK if sniff_scrollable() => {
                    (self.sniff_top, self.sniff_log) =
                        crate::pd_task::SNIFF_HISTORY.lock(|history| {
                            let history = history.borrow();
                            (Some(history.newest()), history.log())
                        });
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.sniff_top.is_some() => {
                    return Press::SniffScroll(if i == buttons::RIGHT { 1 } else { -1 });
                }
                _ => {}
            }
        }
        // r239: the REC screen (kws-x1's OK-gated rows): OK opens the
        // action menu (START / STOP / RESUME / CLEAR by state), inside
        // it LEFT/RIGHT move the cursor, OK executes, BACK steps out.
        if self.screen == Screen::Rec {
            match i {
                buttons::OK => {
                    if self.rec_menu {
                        if self.rec_confirm {
                            // The dialog's OK: YES runs the CLEAR, NO
                            // returns to the menu.
                            if self.rec_sel == 1 {
                                self.rec_confirm = false;
                                self.rec_menu = false;
                                return Press::RecRun(1);
                            }
                            self.rec_confirm = false;
                            return Press::Hint;
                        }
                        // r239e: CLEAR is destructive - the OK on it
                        // opens the NO/YES dialog instead of executing.
                        let items = crate::rec::menu(crate::rec::state());
                        if self.rec_sel == 1
                            && items.get(1).copied() == Some(b"CLEAR".as_slice())
                        {
                            self.rec_confirm = true;
                            self.rec_sel = 0; // NO preselected
                            return Press::Hint;
                        }
                        return Press::RecRun(self.rec_sel);
                    }
                    self.rec_menu = true;
                    self.rec_sel = 0;
                    return Press::Hint;
                }
                buttons::BACK if self.rec_menu => {
                    if self.rec_confirm {
                        self.rec_confirm = false;
                        return Press::Hint;
                    }
                    self.rec_menu = false;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.rec_menu => {
                    return Press::RecSel(if i == buttons::RIGHT { 1 } else { -1 });
                }
                _ => {}
            }
        }
        // r224: the overview's OK resets the session peaks (kws-x1's
        // long-OK reset — no long-press here, so a plain OK; the MAX
        // card sweeps back to the current sample).
        if self.screen == Screen::Power && i == buttons::OK {
            return Press::Commit;
        }
        // r227: the graph's focus model (kws-x1 buttons.rs:1677): OK
        // walks None -> Trace -> Window -> None; LR changes the focused
        // one; BACK closes the focus. Unfocused LR falls through to
        // screen navigation.
        if self.screen == Screen::Graph {
            match i {
                buttons::OK => {
                    self.graph_focus = match self.graph_focus {
                        None => Some(GraphFocus::Trace),
                        Some(GraphFocus::Trace) => Some(GraphFocus::Window),
                        Some(GraphFocus::Window) => None,
                    };
                    return Press::Hint;
                }
                buttons::BACK if self.graph_focus.is_some() => {
                    self.graph_focus = None;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.graph_focus.is_some() => {
                    let dir = if i == buttons::RIGHT { 1 } else { -1 };
                    return match self.graph_focus {
                        Some(GraphFocus::Trace) => Press::GraphTrace(dir),
                        Some(GraphFocus::Window) => Press::GraphWindow(dir),
                        None => Press::None,
                    };
                }
                _ => {}
            }
        }
        // r199: the ripple screen's focus model (kws-x1 buttons.rs:1714
        // OK opens/cycles; 1657-1676 LEFT/RIGHT adjust the focused
        // setting). Unhandled presses fall through to the screen-level
        // navigation below.
        if self.screen == Screen::Ripple {
            match i {
                buttons::OK => {
                    self.ripple_focus = Some(match self.ripple_focus {
                        None => RippleFocus::Time,
                        Some(focus) => focus.next(),
                    });
                    return Press::Hint;
                }
                buttons::BACK if self.ripple_focus.is_some() => {
                    self.ripple_focus = None;
                    return Press::Hint;
                }
                buttons::LEFT | buttons::RIGHT if self.ripple_focus.is_some() => {
                    let dir: i16 = if i == buttons::RIGHT { 1 } else { -1 };
                    return match self.ripple_focus {
                        Some(RippleFocus::Time) => Press::RippleTime(dir),
                        Some(RippleFocus::Scale) => Press::RippleScale(dir),
                        Some(RippleFocus::Capture) => Press::RippleHold,
                        None => Press::None,
                    };
                }
                _ => {}
            }
        }
        match i {
            buttons::LEFT => {
                if self.selecting {
                    Press::Voltage(-1)
                } else {
                    Press::Switch(next_screen(self.screen, -1))
                }
            }
            buttons::RIGHT => {
                if self.selecting {
                    Press::Voltage(1)
                } else {
                    Press::Switch(next_screen(self.screen, 1))
                }
            }
            buttons::BACK => {
                if self.selecting {
                    self.selecting = false;
                    Press::Hint
                } else {
                    Press::Switch(next_screen(self.screen, -1))
                }
            }
            // r196 fix: the OK arm missed Screen::Qc3 — on that screen OK
            // fell through to Press::None (a dead button; four presses,
            // zero commits in the first hardware log). r198: Afc joined
            // the list up front.
            buttons::OK
                if matches!(
                    self.screen,
                    Screen::Qc
                        | Screen::Qc3
                        | Screen::Afc
                        | Screen::Fcp
                        | Screen::Scp
                        | Screen::Ufcs
                ) =>
            {
                if self.selecting {
                    self.selecting = false;
                    Press::Commit
                } else {
                    self.selecting = true;
                    Press::Hint
                }
            }
            _ => Press::None,
        }
    }

    /// r261: a protocol page has a focus open (its BACK closes the focus
    /// instead of returning to the picker).
    fn page_focused(&self) -> bool {
        match self.screen {
            Screen::Profiles => self.profiles_edit,
            Screen::Pd => self.pps_focus.is_some(),
            Screen::Avs => self.avs_focus,
            Screen::Qc | Screen::Qc3 | Screen::Afc | Screen::Fcp | Screen::Scp | Screen::Ufcs => {
                self.selecting
            }
            _ => false,
        }
    }

    /// r261: step the AVS voltage editor by `delta_mv`, clamped to the
    /// advertised AVS ranges on the 100 mV grid (trigger_core::avs::step).
    pub fn avs_step(&mut self, delta_mv: i32) {
        let (ranges, n) = avs_ranges();
        self.avs_mv = trigger_core::avs::step(self.avs_mv, delta_mv, &ranges[..n]);
    }

    /// r246: step the focused PPS editor (kws-x1's ±20 mV / ±50 mA per
    /// press, ±100 / ±250 held), clamped to the UNION of every advertised
    /// range (the lowest min / the highest max / the highest current) and
    /// the engine's own request rules (20 mV / 50 mA quanta, the 1 A PPS
    /// operating minimum — preview() validates the value against ALL the
    /// ranges and picks the matching APDO for the request). The old clamp
    /// to the FIRST range only let the first APDO's span be edited even
    /// when the charger advertised several (the user's multi-range
    /// request); the engine handles the multi-APDO requests natively.
    /// A voltage between ranges (a gap in the charger's APDO spans) is
    /// clamped here but preview() refuses it — the OUTPUT row shows NOT
    /// APPLIED and the user walks to a valid point.
    pub fn pps_step(&mut self, volts: bool, dir: i16, amount: i32) {
        use core::sync::atomic::Ordering;
        let n = crate::pd_task::PPS_N
            .load(Ordering::Relaxed)
            .min(crate::pd_task::PPS_OBJ.len());
        if n == 0 {
            return;
        }
        let mut min_mv = i32::MAX;
        let mut max_mv = i32::MIN;
        let mut max_ma = 1000i32; // the 1 A PPS operating minimum
        for k in 0..n {
            min_mv = min_mv.min(crate::pd_task::PPS_MIN_MV[k].load(Ordering::Relaxed) as i32);
            max_mv = max_mv.max(crate::pd_task::PPS_MAX_MV[k].load(Ordering::Relaxed) as i32);
            max_ma = max_ma.max(crate::pd_task::PPS_MAX_MA[k].load(Ordering::Relaxed) as i32);
        }
        // r301: the current cap is the largest max current of the ranges
        // that hold the chosen voltage, not of all ranges: with 3.3-11 V
        // 3 A and 3.3-16 V 2 A (bench) a 12 V request at 3 A was built
        // here and refused by the engine ("arm refused").
        let cap_at = |mv: i32| -> i32 {
            let mut cap = 0i32;
            for k in 0..n {
                let lo = crate::pd_task::PPS_MIN_MV[k].load(Ordering::Relaxed) as i32;
                let hi = crate::pd_task::PPS_MAX_MV[k].load(Ordering::Relaxed) as i32;
                if (lo..=hi).contains(&mv) {
                    cap = cap.max(crate::pd_task::PPS_MAX_MA[k].load(Ordering::Relaxed) as i32);
                }
            }
            // A voltage in a gap between ranges keeps the union's cap.
            if cap == 0 { max_ma } else { cap.max(1000) }
        };
        if volts {
            let next = (self.pps_mv as i32 + i32::from(dir) * amount).clamp(min_mv, max_mv);
            self.pps_mv = next as u16;
            // Crossing into a range with a lower max re-caps the current.
            self.pps_ma = (self.pps_ma as i32).min(cap_at(next)) as u16;
        } else {
            let next = (self.pps_ma as i32 + i32::from(dir) * amount)
                .clamp(1000, cap_at(self.pps_mv as i32));
            self.pps_ma = next as u16;
        }
    }

    /// r223: reset every draw cache so the next draw_* call repaints
    /// its whole body — the screenshot's forced repaint. None of
    /// enter()'s navigation/selection/wizard side effects: a 'shot'
    /// must never exit a selection mode or abandon the wizard.
    pub fn force_repaint(&mut self) {
        self.lock_drawn = None;
        self.pd_phase = 0xFF;
        self.pd_mv = 0xFFFF;
        self.pd_ma = 0xFFFF;
        self.pd_err = 0xFFFF;
        self.pd_tgt = 0xFFFF;
        self.qc_dyn_at = 0;
        // r331: the trigger pages (picker, PROFILES, PPS, AVS, D+/D-).
        self.page_drawn = None;
        self.body_blank = false;
        self.ripple_at = 0;
        self.ripple_tag = 0xFFFF;
        self.cal_ident = u32::MAX;
        self.cal_live = (0, 0, false);
        // r227: the graph redraws its whole plot after a forced repaint.
        self.graph_drawn = (None, self.graph_trace, self.graph_window, self.graph_focus);
        // r233: the sniff body too (the message list re-arms on a forced
        // repaint).
        self.sniff_drawn = (u32::MAX, None);
        // r238: the cable page's two gates too.
        self.cable_notice = false;
        self.cable_ident = None;
        // r239: the REC screen's gates too.
        self.rec_notice = false;
        self.rec_struct = (0xFF, false, false, false, 0, 0, 0);
        self.rec_live = (u32::MAX, u16::MAX);
        // r242: the overview's and the energy screen's card chrome too.
        self.power_struct = u16::MAX;
        self.power_badge = None;
        self.power_x = 0;
        self.power_cells = PowerCells::default();
        self.flow_drawn = None;
        self.energy_struct = u16::MAX;
        self.energy_note = (u16::MAX, false);
    }

    /// r230c: the per-screen header, uniform across all screens —
    /// kws-x1's style: the title in the tab's accent with its underline
    /// bar over the rule, the four group-tab pills and the page dots
    /// (decorative — fnb58's screens aren't grouped), then the screen's
    /// hint. The ripple title is plain magenta on black (user request —
    /// the r228 filled box read badly).
    pub(crate) async fn draw_chrome(&mut self, lcd: &mut Lcd, screen: Screen) {
        let (title, accent): (&[u8], u16) = match screen {
            Screen::Power => (b"OVERVIEW", CYAN),
            Screen::Graph => (b"GRAPH", ORANGE),
            Screen::Energy => (b"ENERGY", GREEN),
            Screen::Rec => (b"RECORDER", GREEN),
            Screen::Pd => (b"PPS", CYAN),
            Screen::Sniff => (b"PD SNIFFER", GREEN),
            Screen::Profiles => (b"PD PROFILES", GREEN),
            Screen::Cable => (b"CABLE", GREEN),
            Screen::Qc => (b"QC 2.0", ORANGE),
            Screen::Qc3 => (b"QC 3.0", ORANGE),
            Screen::Afc => (b"AFC", CYAN),
            Screen::Fcp => (b"HUAWEI FCP", RED_BADGE),
            Screen::Scp => (b"HUAWEI SCP", RED_BADGE),
            Screen::Ufcs => (b"UFCS", UFCS_ACCENT),
            Screen::Trigger => (b"TRIGGER", YELLOW),
            Screen::Detect => (b"DETECTION", YELLOW),
            Screen::Avs => (b"AVS", CYAN),
            Screen::Ripple => (b"RIPPLE", MAGENTA),
            Screen::Settings => (b"SETTINGS", CYAN),
            Screen::Cal => (b"CALIBRATION", MAGENTA),
        };
        text(lcd, 8, 2, title, 3, accent).await;
        self.flip_drawn = false;
        // r242: the four group pills are GONE (the user's request — the
        // screens aren't grouped, they were pure decoration).
        // r288: the three decorative page dots are gone too (user
        // request). SETTINGS uses that top-right slot for the firmware
        // build tag (main.rs BUILD), right-aligned to the rule's end;
        // every other screen leaves it empty.
        // The tag is shown upper-cased like every other label ("FW R288",
        // or "FW V1.0.0" on a release build).
        if screen == Screen::Settings {
            Self::draw_build(lcd).await;
        }
        lcd.fill_window(4, 27, 315, 27, RULE).await;
        lcd.fill_window(8, 25, 8 + title.len() as u16 * 18 + 4, 27, accent).await;
        self.draw_hint(lcd).await;
    }

    async fn draw_build(lcd: &mut Lcd) {
        let mut b = [0u8; 16];
        let mut n = 0;
        for &c in b"FW ".iter().chain(crate::BUILD.iter()).take(15) {
            n = push_byte(&mut b, n, c.to_ascii_uppercase());
        }
        text(lcd, 316 - n as u16 * 12, 6, &b[..n], 2, GRAY).await;
    }

    /// r325: "FLIP PLUG" in the title bar's free right end (x 208..316, one
    /// cell past the longest title), on whichever screen is open. SETTINGS
    /// gets its build tag back afterwards.
    pub async fn draw_flip(&mut self, lcd: &mut Lcd, flip: bool) {
        if flip == self.flip_drawn {
            return;
        }
        self.flip_drawn = flip;
        lcd.fill_window(208, 6, 316, 20, BLACK).await;
        if flip {
            text(lcd, 208, 6, b"FLIP PLUG", 2, YELLOW).await;
        } else if self.screen == Screen::Settings {
            Self::draw_build(lcd).await;
        }
    }

    /// r326: the open page is a trigger page and closed ([`Ui::draw_lock`]).
    fn closed(&self) -> bool {
        self.locked
            && (matches!(self.screen, Screen::Trigger | Screen::Detect)
                || protocol_of(self.screen).is_some())
    }

    /// r326: while a device holds its own PD contract, TRIGGER and the pages
    /// it opens say so. Their draws and OK are off until the device leaves,
    /// then the open page comes back unfocused. The body is only repainted
    /// once the contract is made (or after 1 s of PD without one), not in the
    /// middle of the negotiation; a new contract redraws its one line.
    pub async fn draw_lock(&mut self, lcd: &mut Lcd, now_ms: u32) {
        let device = crate::pd_task::device_pd();
        // A stopped boot sniffer would never see the device leave.
        let stopped = crate::pd_task::SNIFF_STOPPED.load(core::sync::atomic::Ordering::Relaxed);
        let locked = if crate::pd_task::external_pd() && !stopped {
            let since = *self.lock_since.get_or_insert(now_ms);
            self.locked || device.is_some() || now_ms.wrapping_sub(since) >= 1_000
        } else {
            self.lock_since = None;
            false
        };
        if locked != self.locked {
            let closed = self.closed();
            self.locked = locked;
            self.lock_drawn = None;
            if closed || self.closed() {
                self.trig_pick = false;
                self.detect_ask = false;
                self.profiles_edit = false;
                self.pps_focus = None;
                self.avs_focus = false;
                self.selecting = false;
                self.force_repaint();
                lcd.fill_window(0, 30, 319, HINT_Y - 1, BLACK).await;
                self.body_blank = true;
                self.draw_hint(lcd).await;
            }
        }
        if !self.closed() {
            return;
        }
        let line = match device.and_then(|device| Some((device.revision, device.supply?))) {
            Some((revision, (mv, ma))) => pd_text(revision, mv, ma),
            None => [0; 24],
        };
        if self.lock_drawn == Some(line) {
            return;
        }
        if self.lock_drawn.is_none() {
            text(lcd, 88, 62, b"DISABLED", 3, ORANGE).await;
            text(lcd, 64, 100, b"DEVICE CONNECTED", 2, WHITE).await;
            text(lcd, 91, 170, b"UNPLUG THE DEVICE FIRST", 1, GRAY).await;
        }
        field(lcd, 34, 134, &line, 21, false, 2, GREEN).await;
        self.lock_drawn = Some(line);
    }

    /// r332: the charger is gone, and with it what the PD pages were editing.
    pub fn close_pd_editors(&mut self) {
        self.profiles_edit = false;
        self.profiles_boot_mv = 0;
        self.pps_focus = None;
        self.avs_focus = false;
    }

    /// Switch screens: full clear, title and static chrome. Any switch
    /// also leaves voltage-selection mode. r199: a ripple hold lasts only
    /// while Ripple is shown (kws-x1 buttons.rs:1421-1424 — coming back
    /// starts live), so leaving clears it and stops captures.
    pub async fn enter(&mut self, lcd: &mut Lcd, screen: Screen) {
        if screen != Screen::Ripple {
            self.ripple_focus = None;
            self.ripple_hold = false;
        }
        // r227: the graph's focus closes on leaving; the trace/window
        // view prefs persist (kws-x1's Input keeps them).
        if screen != Screen::Graph {
            self.graph_focus = None;
        }
        // r229: the profiles selector resets on leaving (kws-x1's
        // editing flag is page state).
        if screen != Screen::Profiles {
            self.profiles_edit = false;
        }
        // r238: the cable browse mode closes on leaving (the profiles
        // precedent), and the section-on-view marker goes with it (the
        // control closure's scroll-driven MODES read keys on it).
        if screen != Screen::Cable {
            self.cable_browse = false;
            crate::pd_task::CABLE_SECTION.store(0, core::sync::atomic::Ordering::Relaxed);
        }
        self.detect_ask = false;
        // r349: the sniffer opens on its newest messages.
        if screen != Screen::Sniff {
            self.sniff_top = None;
        }
        // r239: the REC action menu closes on leaving too.
        if screen != Screen::Rec {
            self.rec_menu = false;
            self.rec_confirm = false;
        }
        // r246: the PPS page opens unfocused, seeded from the UNION of
        // the advertised ranges (the lowest min voltage / the highest
        // max current, floored at the 1 A PPS operating minimum) — the
        // same span pps_step clamps to.
        if screen == Screen::Pd {
            self.pps_focus = None;
            let n = crate::pd_task::PPS_N
                .load(core::sync::atomic::Ordering::Relaxed)
                .min(crate::pd_task::PPS_OBJ.len());
            if n > 0 {
                let mut min_mv = u16::MAX;
                let mut max_ma = 0u16;
                for k in 0..n {
                    min_mv = min_mv.min(crate::pd_task::PPS_MIN_MV[k]
                        .load(core::sync::atomic::Ordering::Relaxed));
                    max_ma = max_ma.max(crate::pd_task::PPS_MAX_MA[k]
                        .load(core::sync::atomic::Ordering::Relaxed));
                }
                self.pps_mv = min_mv;
                self.pps_ma = max_ma.max(1000);
            }
        }
        // r261: the picker's cursor stays open only on the way back from a
        // protocol page (on_press opened it); anywhere else it closes.
        if screen != Screen::Trigger && protocol_of(screen).is_none() {
            self.trig_pick = false;
        }
        // r261: the AVS page opens unfocused at the established AVS
        // voltage, else 9 V (the bottom of every SPR AVS range).
        if screen == Screen::Avs {
            self.avs_focus = false;
            let (ranges, n) = avs_ranges();
            let established = (crate::pd_task::CONTRACT_KIND
                .load(core::sync::atomic::Ordering::Relaxed)
                == 2)
                .then(|| {
                    crate::pd_task::VIEW
                        .selected_mv
                        .load(core::sync::atomic::Ordering::Relaxed)
                });
            if let Some(mv) = trigger_core::avs::seed(&ranges[..n], established) {
                self.avs_mv = mv;
            }
        }
        // r218: the settings screen starts at the APPLIED value.
        if screen == Screen::Settings {
            self.set_sel = crate::settings::sel_of(
                crate::settings::DIM_MINUTES.load(core::sync::atomic::Ordering::Relaxed),
            );
            self.set_energy =
                crate::settings::ENERGY_IDX.load(core::sync::atomic::Ordering::Relaxed);
            self.set_passthrough =
                crate::settings::PASSTHROUGH.load(core::sync::atomic::Ordering::Relaxed);
            self.set_rec =
                crate::settings::REC_IDX.load(core::sync::atomic::Ordering::Relaxed);
            self.set_tone_muted = crate::settings::tone_muted();
            self.set_wake_off = !crate::settings::motion_wake();
            self.set_idle_off = crate::settings::idle_screen_off();
            self.set_link_k2 = crate::settings::pc_link_k2();
            self.set_mode = SetMode::Idle;
        }
        // r226: the calibration screen lands on the applied summary; the
        // wizard is created by the OK that enters it (kws-x1's
        // settings-row OK).
        self.screen = screen;
        self.selecting = false;
        self.pd_modal = false;
        self.cal_active = false;
        self.cal_picking = false;
        // Force the next screen-specific redraw.
        self.force_repaint();
        crate::ripple::LIVE.store(
            screen == Screen::Ripple && !self.ripple_hold,
            core::sync::atomic::Ordering::Relaxed,
        );
        lcd.fill(BLACK).await;
        self.body_blank = true;
        self.draw_chrome(lcd, screen).await;
    }

    /// r172: the PPS screen's mode-dependent hint line. A single small
    /// text draw — safe to run while a PD session is busy. r199: the
    /// ripple screen's focus-mode hints (kws-x1 ui.rs:1732-1737, the
    /// long-OK reset dropped — no long-press support). r203: the whole
    /// row is erased first — only the drawn glyphs repaint their cells,
    /// so a SHORTER hint left the previous one's tail (the 'rund' ghost
    /// class).
    /// r276: one padded 26-cell field instead of the blank row followed by
    /// the hint (the erase + redraw blinked the hint on every call).
    pub async fn draw_hint(&self, lcd: &mut Lcd) {
        let hint: &[u8] = match self.screen {
            // r289: the PD-ACTIVE child window's choice.
            _ if self.pd_modal => b"OK:REBOOT BK:NO",
            Screen::Trigger | Screen::Detect if self.closed() => b"< > SCRN",
            _ if self.closed() => b"BK:MENU",
            // r224: the overview's gestures (LR navigates, OK resets the
            // session peaks — kws-x1's hold-OK reset without long-press).
            Screen::Power => b"< > SCRN OK:RST",
            // r226: the energy page's reset (the save note is drawn in
            // the body — it is dynamic).
            Screen::Energy => b"OK:RST",
            // r239: the REC screen's action menu. r239e: the CLEAR
            // confirm's own line (BACK returns to the menu).
            Screen::Rec if self.rec_confirm => b"LR:NO/YES OK:RUN BK:NO",
            Screen::Rec if self.rec_menu => b"LR:SEL OK:RUN BK:X",
            Screen::Rec => b"OK:MENU",
            // r229: the profiles selector's two states (kws-x1's
            // "< > choose OK request BACK cancel").
            Screen::Profiles if self.profiles_edit => b"LR:SEL OK:REQ BK:X",
            Screen::Profiles => b"OK:SEL BK:MENU",
            // r261: the picker and the AVS page.
            Screen::Trigger if self.trig_pick => b"LR:SEL OK:OPEN BK:X",
            Screen::Trigger => b"OK:PICK",
            Screen::Detect if self.detect_ask => b"OK:START BK:X",
            Screen::Detect if crate::qc_task::detect::report().running => b"BK:STOP",
            Screen::Detect => b"OK:TEST",
            Screen::Avs if self.avs_focus => b"LR:VOLT OK:REQ BK:X",
            Screen::Avs => b"OK:AVS BK:MENU",
            Screen::Qc | Screen::Qc3 | Screen::Afc | Screen::Fcp | Screen::Scp | Screen::Ufcs
                if self.selecting =>
            {
                b"LR:TGT OK:REQ BK:X"
            }
            Screen::Qc | Screen::Qc3 | Screen::Afc | Screen::Fcp | Screen::Scp | Screen::Ufcs => {
                b"OK:TGT BK:MENU"
            }
            // r238: the cable page's browse mode (kws-x1's long-OK ask
            // is the browse OK — fnb58 has no long-press, the r226
            // energy-reset precedent).
            Screen::Cable if self.cable_browse => b"LR:PAGE OK:ASK BK:X",
            Screen::Cable => b"OK:SECTIONS",
            // r233: the sniff screen's scroll hint. r349: it scrolls now, and
            // the hint shows only when there is something to scroll.
            Screen::Sniff if self.sniff_top.is_some() => b"LR:SCROLL OK:LIVE BK:X",
            Screen::Sniff if sniff_scrollable() => b"OK:SCROLL",
            Screen::Sniff => b"< > SCRN",
            // r227: the graph's focus model (kws-x1's hints; no hold-OK
            // reset — the history is RAM-only and clears on reboot).
            Screen::Graph => match self.graph_focus {
                None => b"< > SCRN OK:SEL",
                Some(GraphFocus::Trace) => b"< > TRACE OK:TIME",
                Some(GraphFocus::Window) => b"< > TIME OK:DONE",
            },
            // r226: the settings page's 3 modes.
            Screen::Settings => match self.set_mode {
                SetMode::Idle => b"OK:SET",
                SetMode::Row => b"LR:ROW OK:EDIT BK:X",
                SetMode::Edit => b"LR:ADJ OK:SAVE BK:X",
            },
            // r221: the calibration steps' gesture lines (kws-x1's
            // hints; the FNB58 font has no '<'/'>' so LR:ADJ stands in
            // for the angle brackets). r226: the landing's OK enters.
            Screen::Cal if self.cal_picking && !self.cal_active => b"LR:PICK OK:GO BK:X",
            Screen::Cal if !self.cal_active => b"OK:CAL",
            Screen::Cal => match self.cal_wizard.step {
                Step::Zero => b"OK:SET R:SKIP BK:X",
                Step::Entry { .. } => b"LR:ADJ OK:SAVE BK:X",
            },
            Screen::Ripple => match self.ripple_focus {
                None => b"OK:SET",
                Some(RippleFocus::Time) => b"LR:TIME OK:SCALE BK:X",
                Some(RippleFocus::Scale) => b"LR:SCALE OK:RUN BK:X",
                Some(RippleFocus::Capture) => b"LR:RUNHOLD OK:TIME BK:X",
            },
            Screen::Pd => match self.pps_focus {
                None => b"OK:PPS BK:MENU",
                Some(PpsFocus::Volts) => b"LR:VOLT OK:AMPS BK:X",
                Some(PpsFocus::Amps) => b"LR:AMPS OK:REQ BK:X",
            },
        };
        // r278: the bar sits flush with the panel's foot — scale 2 glyphs
        // are 14 rows tall, so y 225..238 leaves only row 239 empty
        // (r224..r277: y 216, 10 empty rows below). Every body ends by
        // y 216 (the ENERGY TIME card, the lowest), so nothing meets it.
        // r343: idle SETTINGS shows the temperature at the row's right end,
        // in the same field so that leaving Idle erases it.
        if self.screen == Screen::Settings
            && self.set_mode == SetMode::Idle
            && let Some(degrees) = self.temp_c
        {
            let mut line = [b' '; 25];
            line[..hint.len()].copy_from_slice(hint);
            let mut t = Line12::new();
            t.sign(degrees < 0);
            t.num_u32(degrees.unsigned_abs(), 0);
            t.push(b"\xB0C");
            line[25 - t.len..].copy_from_slice(t.bytes());
            field(lcd, 8, HINT_Y, &line, 26, false, 2, GRAY).await;
            return;
        }
        field(lcd, 8, HINT_Y, hint, 26, false, 2, GRAY).await;
    }

    /// r343: a new temperature (tenths of a degree C) for idle SETTINGS'
    /// footer, redrawn when it changed. r344: rounded to whole degrees; the
    /// shown one stays until the reading is 0.7 C away from it, so a reading
    /// near a half does not flip back and forth.
    pub async fn set_temperature(&mut self, lcd: &mut Lcd, deci: i32) {
        if self.temp_c.is_some_and(|shown| (deci - shown * 10).abs() < 7) {
            return;
        }
        self.temp_c = Some((deci + 5).div_euclid(10));
        self.draw_hint(lcd).await;
    }

    /// r289: the PD-ACTIVE child window — a bordered box centred over the
    /// page body (y 62..172, clear of the header and the hint bar at
    /// HINT_Y): a legacy D+/D- trigger cannot run while a PD contract
    /// holds the port, so instead of the FAIL / NO VBUS refusal it offers
    /// the reboot into the listener. Every string uses glyphs the 5x7
    /// font has (P D A C T I V E R B O ? K : Y S N, space). One fill +
    /// outline + three opaque text rows; drawn once per opening.
    pub async fn draw_pd_modal(&self, lcd: &mut Lcd) {
        let (x0, y0, x1, y1) = PD_MODAL_BOX;
        lcd.fill_window(x0, y0, x1, y1, BLACK).await;
        lcd.rounded_outline(x0, y0, x1, y1, 5, ORANGE).await;
        lcd.rounded_outline(x0 + 2, y0 + 2, x1 - 2, y1 - 2, 4, ORANGE).await;
        // Centred: scale-3 cells are 18 px (15 + 3 gap), scale 2 12 px.
        let centre = |s: &[u8], scale: u16| 160 - (s.len() as u16 * 6 * scale - scale) / 2;
        let l1: &[u8] = b"PD ACTIVE";
        let l2: &[u8] = b"REBOOT?";
        let l3: &[u8] = b"OK:YES  BK:NO";
        lcd.draw_text(centre(l1, 3), y0 + 16, l1, 3, ORANGE, BLACK).await;
        lcd.draw_text(centre(l2, 3), y0 + 46, l2, 3, WHITE, BLACK).await;
        lcd.draw_text(centre(l3, 2), y0 + 84, l3, 2, GRAY, BLACK).await;
    }

    /// r289: the accepted modal's last frame — the reboot follows.
    pub async fn draw_pd_modal_rebooting(&self, lcd: &mut Lcd) {
        let (x0, y0, x1, _) = PD_MODAL_BOX;
        let l2: &[u8] = b"REBOOTING";
        // Row 2 (scale 3) and row 3 (scale 2) repainted opaque, inside
        // the inner outline.
        lcd.fill_window(x0 + 4, y0 + 46, x1 - 4, y0 + 46 + 20, BLACK).await;
        lcd.fill_window(x0 + 4, y0 + 84, x1 - 4, y0 + 84 + 13, BLACK).await;
        let x = 160 - (l2.len() as u16 * 18 - 3) / 2;
        lcd.draw_text(x, y0 + 46, l2, 3, WHITE, BLACK).await;
    }

    /// r289: erase the child window and repaint the page under it (the
    /// page's own draw caches reset; its next pass redraws the body).
    pub async fn close_pd_modal(&mut self, lcd: &mut Lcd) {
        let (x0, y0, x1, y1) = PD_MODAL_BOX;
        self.pd_modal = false;
        self.pd_modal_drawn = false;
        lcd.fill_window(x0, y0, x1, y1, BLACK).await;
        self.force_repaint();
        self.draw_hint(lcd).await;
    }

    /// r331: how every trigger page redraws. `keys` holds one word per
    /// field, word 0 the page and its layout. `None` = the panel is up to
    /// date. `Some(None)` = the layout is new and the body is cleared now:
    /// draw everything. `Some(Some(old))` = the same layout: redraw only the
    /// fields whose word differs, in place, opaque and padded.
    ///
    /// The pages used to clear the whole body and repaint it on any change,
    /// so each LEFT/RIGHT flashed the screen black (user: "flickers a lot").
    async fn page_changes(&mut self, lcd: &mut Lcd, keys: PageKeys) -> Option<Option<PageKeys>> {
        let prev = self.page_drawn.replace(keys);
        if prev == Some(keys) {
            return None;
        }
        let old = prev.filter(|old| old[0] == keys[0]);
        if old.is_none() && !core::mem::take(&mut self.body_blank) {
            // From y 30: a top card's label starts at y 31.
            lcd.fill_window(0, 30, 319, 210, BLACK).await;
        }
        Some(old)
    }

    /// r189: the QC screen — state, target, the measured line taps and
    /// the published output. r195 flicker fix: the static rows (fill +
    /// TGT + state + detail) redraw only when the state changes; the
    /// fast tap/output numbers update IN PLACE (fixed-width, no fill)
    /// at a 200 ms cadence — the r194 full fill re-fired on every 50 ms
    /// tap swing (released lines float by hundreds of mV) and the screen
    /// never stopped flashing.
    /// r230: the QC2 screen — kws-x1's draw_qc2 laid out as the fixed PD
    /// profiles: one row per target, the pending request framed in the
    /// accent, ACTIVE badging the target the charger is holding, and the
    /// failure/follow verdict on a status row. The DP/DM/VBUS numbers
    /// moved to the lines and ripple screens (r225/r228).
    pub async fn draw_qc(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        let state = crate::qc_task::STATE.load(Ordering::Relaxed);
        let outcome = crate::qc_task::OUTCOME.load(Ordering::Relaxed);
        let failure = crate::qc_task::FAILURE.load(Ordering::Relaxed);
        let tgt_idx = crate::qc_task::TARGET.load(Ordering::Relaxed) as usize;
        // r336: the badge follows the level the charger holds, not the selection.
        let held = crate::qc_task::QC2_SET_MV.load(Ordering::Relaxed);
        let mut rows = 0u32;
        for (i, &mv) in crate::qc_task::TARGETS_MV.iter().enumerate() {
            let mut bits = 0;
            if tgt_idx == i {
                // The pending request framed in the accent (kws-x1's
                // choice frame).
                bits |= ROW_FRAMED;
                bits |= if self.selecting { ROW_EDITED } else { 0 };
            }
            bits |= if state == 3 && held == mv { ROW_ACTIVE } else { 0 };
            rows |= bits << (i * 4);
        }
        let status = u32::from(state) | u32::from(outcome) << 8 | u32::from(failure) << 16;
        let keys = [0x5143_0002, rows, status, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let old_rows = old.map_or(0, |old| old[1]);
        for (i, &mv) in crate::qc_task::TARGETS_MV.iter().enumerate() {
            let y = 40 + i as u16 * 34;
            if old.is_none() {
                let mut l = Line12::new();
                // kws-x1's row label: whole volts ("5V", "20V").
                l.num_u32(u32::from(mv) / 1000, 0);
                l.push(b"V");
                l.pad();
                lcd.draw_text(12, y, l.bytes(), 2, level_color(mv), BLACK).await;
            }
            target_row(lcd, y, row_bits(old_rows, i), row_bits(rows, i), ORANGE).await;
        }
        if old.is_some_and(|old| old[2] == keys[2]) {
            return;
        }
        // The status row: the failure reason, or the follow verdict
        // (kws-x1's per-row status, kept as one row here).
        const STATES: [&[u8]; 6] = [
            b"OFF", b"RELEASE", b"ENTRY", b"ACTIVE", b"FAIL", b"STEP",
        ];
        let name = STATES.get(state as usize).copied().unwrap_or(b"?");
        // r252: the reason alone — it follows the state's own "FAIL", and
        // the old "FAIL NODCP" read "QC FAIL FAIL NODCP" on this row.
        let detail: &[u8] = match (state, failure, outcome) {
            (4, 1, _) => b"NODCP",
            (4, 2, _) => b"NOENTRY",
            (4, 5, _) => b"NO VBUS",
            (4, 6, _) => b"PD BUSY",
            (3, _, 1) => b"OUTPUT WAIT",
            (3, _, 2) => b"OUTPUT FOLLOWED",
            (3, _, 3) => b"OUTPUT IGNORED",
            _ => b"",
        };
        // r247: 32 bytes — the worst case ("QC ACTIVE OUTPUT FOLLOWED")
        // is 25 bytes and PANICKED the 24-byte buffer the first time the
        // QC follow actually succeeded (the user's QC entry: the state 3
        // + the outcome 2 = "QC ACTIVE OUTPUT FOLLOWED" = 25 > 24 — the
        // device froze mid-draw). 25 chars x 12 px (scale 2) = 300 px
        // from x=8: fits the 320-px screen.
        // r252: NOT drawn with text() — the helper copies into
        // a 24-byte buffer, so the line above still lost its tail and
        // read "QC ACTIVE OUTPUT FOLLO".
        let mut line = [0u8; 32];
        let mut n = 0;
        n = push_bytes(&mut line, n, b"QC ");
        line[n..n + name.len()].copy_from_slice(name);
        n += name.len();
        if !detail.is_empty() {
            n = push_byte(&mut line, n, b' ');
            line[n..n + detail.len()].copy_from_slice(detail);
            n += detail.len();
        }
        // r331: padded to the full row, so a shorter status erases a longer.
        let color = if state == 4 { ORANGE } else { CYAN };
        field(lcd, 8, 184, &line[..n], 26, false, 2, color).await;
    }

    /// r196: the QC3 screen. r230: kws-x1's card layout — the STEPS card
    /// (the continuous range), the SET VOLTAGE and VBUS cards side by
    /// side, the LINES card with the D± taps and the state pill.
    /// r252: the r247 two-gate split RESTORED (the r248 cleanup wiped it
    /// and it was never re-applied — it was in no commit): the card chrome
    /// redraws only when the identity changes (state, failure, pill); the
    /// values overdraw in place. A walk no longer repaints four card
    /// outlines per pulse (the strobe), and a LEFT/RIGHT change reaches
    /// the screen (the old gate keyed on the ramp position, never on the
    /// target, so the selection looked frozen).
    /// The SET VOLTAGE card shows the SELECTED target (M3_TARGET — what
    /// the next OK walks to) in CYAN, set apart from VBUS: both had been
    /// yellow, so nothing marked the selection. The pill follows kws-x1's
    /// row state: STEPPING until the ramp reaches the target, ACTIVE then;
    /// r337: TARGET while the selection is not the session's target (OK
    /// requests it). A ramp still under way stays STEPPING.
    /// Value bands are padded to 7 cells (r227's value_text rule): the old
    /// 12-cell pad at scale 3 is 216 px and ran through the card borders
    /// (the SET value reached x=227, past its border at 156 and across the
    /// VBUS card). The pill is the QC2 rows' one: the old badge was
    /// right-aligned with a scale-1 formula but drawn at scale 2, so
    /// ACTIVE ran to x=348 on a 320-px screen.
    pub async fn draw_qc3(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        let state = crate::qc_task::STATE.load(Ordering::Relaxed);
        let failure = crate::qc_task::FAILURE.load(Ordering::Relaxed);
        let set = crate::qc_task::SET_MV.load(Ordering::Relaxed);
        let target = crate::qc_task::M3_TARGET.load(Ordering::Relaxed);
        let requested = crate::qc_task::QC3_REQ_MV.load(Ordering::Relaxed);
        let pill: u8 = match (state, failure) {
            (4, 1) => 1,
            (4, 2) => 2,
            (5, _) if set != requested => 4,
            (5, _) if target != requested => 5,
            (5, _) => 3,
            (3, _) => 3,
            _ => 0,
        };
        let dp = crate::qc_task::DP_MV.load(Ordering::Relaxed);
        let dm = crate::qc_task::DM_MV.load(Ordering::Relaxed);
        // None until the meter has a reading ("--.---V").
        let bus = crate::qc_task::METER_FRESH
            .load(Ordering::Relaxed)
            .then(|| {
                crate::settings::applied()
                    .millivolts(crate::qc_task::METER_BUS_RAW.load(Ordering::Relaxed))
            });
        // r331: one word per card value and one for the pill; the edit mode
        // (the SET card's colour) rides with the target.
        let keys = [
            0x5143_0003,
            u32::from(target) | u32::from(self.selecting) << 16,
            bus.unwrap_or(u32::MAX),
            u32::from(dp) | u32::from(dm) << 16,
            u32::from(pill),
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);
        if old.is_none() {
            // The STEPS card: the continuous range (qc3's own constants).
            card(lcd, 4, 34, 315, 66, b"STEPS", ORANGE).await;
            let mut steps = [0u8; 24];
            let mut n = 0;
            // "3.6-12V BY 0.2V" from the crate's milli-volt constants.
            n = fixed(&mut steps, n, u32::from(crate::qc_task::M3_MIN_MV), 3);
            n = push_byte(&mut steps, n, b'-');
            n = fixed(&mut steps, n, u32::from(crate::qc_task::M3_MAX_MV), 3);
            n = push_bytes(&mut steps, n, b"V BY ");
            n = fixed(&mut steps, n, u32::from(qc_protocol::qc3::STEP_MV), 3);
            n = push_bytes(&mut steps, n, b"V");
            steps[n] = 0;
            text(lcd, 12, 42, &steps, 2, WHITE).await;

            card(lcd, 164, 72, 315, 146, b"VBUS", WHITE).await;
            // The LINES card: the D± taps left, the state pill right.
            card(lcd, 4, 152, 315, 190, b"LINES", GREEN).await;
        }
        // Values in place, fixed-width pads as the erasers. 7 cells = 126 px
        // at scale 3: each band ends inside its own card.
        if changed(1) {
            // r310: the SET card goes yellow while adjusting (the CAL
            // rule), so VBUS moved from yellow to white — two yellow
            // cards would not show which one is being edited.
            let color = edit_color(self.selecting, CYAN);
            if old.is_none_or(|old| old[1] >> 16 != keys[1] >> 16) {
                card(lcd, 4, 72, 156, 146, b"SET VOLTAGE", color).await;
            }
            value_text(lcd, 12, 86, u32::from(target), 3, b"V", color, 7).await;
        }
        if changed(2) {
            match bus {
                Some(mv) => value_text(lcd, 172, 86, mv, 3, b"V", WHITE, 7).await,
                None => field(lcd, 172, 86, b"--.---V", 7, false, 3, WHITE).await,
            }
        }
        if changed(3) {
            // 10 cells each: D+ ends at x=131, D- starts at x=132 and
            // ends before the pill at 258.
            for (x, name, mv) in [(12, b"D+ ", dp), (132, b"D- ", dm)] {
                let mut l = Line12::new();
                l.push(name);
                l.num_u32(u32::from(mv), 3);
                l.push(b"V");
                field(lcd, x, 162, l.bytes(), 10, false, 2, WHITE).await;
            }
        }
        if changed(4) {
            // The QC2 rows' pill: outlined, the label at scale 1 inside.
            // Index by `pill`: none, NO DCP, NO QC, ACTIVE, STEPPING,
            // TARGET.
            const PILLS: [(&[u8], u16); 6] = [
                (b"", GRAY),
                (b"NO DCP", ORANGE),
                (b"NO QC", ORANGE),
                (b"ACTIVE", GREEN),
                (b"STEPPING", ORANGE),
                (b"TARGET", CYAN),
            ];
            let (label, color) = PILLS[pill as usize];
            if old.is_some() {
                lcd.fill_window(258, 160, 312, 178, BLACK).await;
            }
            if !label.is_empty() {
                lcd.rounded_outline(258, 160, 312, 178, 5, color).await;
                // Centred in the pill (55 px wide, 6 px per glyph).
                let x = 258 + (55 - label.len() as u16 * 6) / 2;
                text(lcd, x, 164, label, 1, color).await;
            }
        }
    }

    /// r198: the AFC screen. r252: laid out as the QC2 screen (draw_qc) —
    /// one row per request (5 V = the stop/restore, 9 V, and the 12 V
    /// extension), the pending request framed in the screen's accent,
    /// ACTIVE badging the row the charger is HOLDING, and the failure or
    /// follow verdict on the status row. The D±/VBUS numbers left for the
    /// LINES screen, as QC2's did (r230). The badge keys on the session's
    /// own target (qc_task::AFC_SET_MV), not on the frame: LEFT/RIGHT may
    /// move the pending request while a session holds another.
    pub async fn draw_afc(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        let state = crate::qc_task::STATE.load(Ordering::Relaxed);
        let outcome = crate::qc_task::OUTCOME.load(Ordering::Relaxed);
        let failure = crate::qc_task::FAILURE.load(Ordering::Relaxed);
        let tgt = crate::qc_task::AFC_TARGET.load(Ordering::Relaxed);
        let held = crate::qc_task::AFC_SET_MV.load(Ordering::Relaxed);
        let peak = crate::qc_task::AFC_RX_PEAK_MV.load(Ordering::Relaxed);
        let mut rows = 0u32;
        for (i, &mv) in crate::qc_task::AFC_TARGETS_MV.iter().enumerate() {
            let mut bits = 0;
            if mv == tgt {
                // The pending request framed in the screen's accent.
                bits |= ROW_FRAMED;
                bits |= if self.selecting { ROW_EDITED } else { 0 };
            }
            // 7 = qc_task's STATE_AFC: an AFC session is live and holds
            // this request.
            if state == 7 && mv == held {
                bits |= ROW_ACTIVE;
            }
            rows |= bits << (i * 4);
        }
        let status = u32::from(state) | u32::from(outcome) << 8 | u32::from(failure) << 16;
        let keys = [0x4146_0001, rows, status, u32::from(peak), 0, 0, 0, 0, 0, 0, 0, 0];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let old_rows = old.map_or(0, |old| old[1]);
        for (i, &mv) in crate::qc_task::AFC_TARGETS_MV.iter().enumerate() {
            let y = 40 + i as u16 * 34;
            if old.is_none() {
                let mut l = Line12::new();
                // kws-x1's row label: whole volts ("5V", "12V").
                l.num_u32(u32::from(mv) / 1000, 0);
                l.push(b"V");
                l.pad();
                lcd.draw_text(12, y, l.bytes(), 2, level_color(mv), BLACK).await;
            }
            target_row(lcd, y, row_bits(old_rows, i), row_bits(rows, i), CYAN).await;
        }
        if old.is_some_and(|old| old[2..4] == keys[2..4]) {
            return;
        }
        // The status row (the QC2 one's shape): the state and the failure
        // reason or the follow verdict. Another trigger's session (the
        // shared STATE machine) is named as its own, not as an AFC one.
        const NAMES: [&[u8]; 10] = [
            b"OFF", b"RELEASE", b"ENTRY", b"ACTIVE", b"FAIL", b"STEP", b"DETECT", b"ACTIVE",
            b"DETECT", b"ACTIVE",
        ];
        let name = NAMES.get(state as usize).copied().unwrap_or(b"?");
        // The parts are joined with single spaces below, so no prefix
        // carries one.
        let (prefix, name, detail): (&[u8], &[u8], &[u8]) = match state {
            7 => (
                b"AFC",
                name,
                match outcome {
                    1 => b"OUTPUT WAIT",
                    2 => b"OUTPUT FOLLOWED",
                    3 => b"OUTPUT IGNORED",
                    _ => b"",
                },
            ),
            4 => (
                b"AFC",
                name,
                match failure {
                    1 => b"NODCP",
                    2 => b"NOENTRY",
                    3 => b"SILENT",
                    4 => b"WIRE",
                    5 => b"NO VBUS",
                    6 => b"PD BUSY",
                    7 => b"REFUSED",
                    // r290: the adapter's reply list has no byte for the
                    // target ("AFC FAIL NOT OFFERED", 20 characters).
                    10 => b"NOT OFFERED",
                    _ => b"",
                },
            ),
            3 => (b"QC2", name, b""),
            5 => (b"QC3", name, b""),
            _ => (b"AFC", name, b""),
        };
        // 32 bytes: the worst case ("AFC ACTIVE OUTPUT FOLLOWED") is 26
        // bytes (the r247 class — QC2's 24-byte buffer panicked on its 25).
        // 26 chars x 12 px (scale 2) = 312 px from x=8: the 320-px screen
        // exactly. NOT drawn with text(): the helper copies
        // into a 24-byte buffer and cut this line at 23 characters.
        let mut line = [0u8; 32];
        let mut n = 0;
        for part in [prefix, name, detail] {
            if n > 0 && !part.is_empty() {
                n = push_byte(&mut line, n, b' ');
            }
            line[n..n + part.len()].copy_from_slice(part);
            n += part.len();
        }
        // r257: a wire failure (SILENT/WIRE) names the highest D− level
        // the adapter's replies reached, e.g. "AFC FAIL SILENT 1104mV"
        // (22 bytes, inside the 26-character row) — readable away from
        // the console.
        if state == 4 && matches!(failure, 3 | 4 | 7) {
            n = push_byte(&mut line, n, b' ');
            n = crate::push_dec(&mut line, n, u32::from(peak));
            n = push_bytes(&mut line, n, b"mV");
        }
        // r331: padded to the full row, so a shorter status erases a longer.
        let color = if state == 4 { ORANGE } else { CYAN };
        field(lcd, 8, 184, &line[..n], 26, false, 2, color).await;
    }

    /// r269: the FCP/SCP status row (draw_afc's shape): the protocol in
    /// use, the shared state name and the failure, the follow verdict or
    /// the keepalive phase; a wire failure names the D- receive peak.
    async fn draw_sw_status(&mut self, lcd: &mut Lcd, scp_screen: bool) {
        use core::sync::atomic::Ordering;
        let state = crate::qc_task::STATE.load(Ordering::Relaxed);
        let outcome = crate::qc_task::OUTCOME.load(Ordering::Relaxed);
        let failure = crate::qc_task::FAILURE.load(Ordering::Relaxed);
        let peak = crate::qc_task::AFC_RX_PEAK_MV.load(Ordering::Relaxed);
        let fell = crate::qc_task::SW_FELL_BACK.load(Ordering::Relaxed);
        let written = crate::qc_task::SW_WRITTEN.load(Ordering::Relaxed);
        let prefix: &[u8] = match (scp_screen, fell) {
            (true, true) => b"SCP>FCP",
            (true, false) => b"SCP",
            _ => b"FCP",
        };
        let (name, detail): (&[u8], &[u8]) = match state {
            8 => (b"DETECT", b""),
            9 if !written => (b"SETTING", b""),
            9 => (
                b"ACTIVE",
                match outcome {
                    1 => b"WAIT",
                    2 => b"FOLLOWED",
                    3 => b"IGNORED",
                    _ => b"",
                },
            ),
            4 => (b"FAIL", crate::qc_task::sw_failure_name(failure)),
            0 => (b"OFF", b""),
            1 => (b"RELEASE", b""),
            2 => (b"ENTRY", b""),
            // Another trigger's session holds the lines.
            _ => (b"BUSY", b""),
        };
        let mut line = [0u8; 32];
        let mut n = 0;
        for part in [prefix, name, detail] {
            if part.is_empty() {
                continue;
            }
            if n > 0 && n < 26 {
                n = push_byte(&mut line, n, b' ');
            }
            let m = part.len().min(26 - n);
            line[n..n + m].copy_from_slice(&part[..m]);
            n += m;
        }
        if state == 4 && matches!(failure, 3 | 4) && n + 8 <= 26 {
            n = push_byte(&mut line, n, b' ');
            n = crate::push_dec(&mut line, n, u32::from(peak));
            n = push_bytes(&mut line, n, b"mV");
        }
        // Pad to the full row so a shorter status erases a longer one.
        while n < 26 {
            n = push_byte(&mut line, n, b' ');
        }
        line[n] = 0;
        lcd.draw_text(
            8,
            188,
            &line,
            2,
            if state == 4 { ORANGE } else { RED_BADGE },
            BLACK,
        )
        .await;
    }

    /// r314: the FCP/SCP status row's key (everything draw_sw_status
    /// shows).
    fn sw_status_key() -> [u32; 2] {
        use core::sync::atomic::Ordering;
        use crate::qc_task as q;
        [
            u32::from(q::STATE.load(Ordering::Relaxed))
                | u32::from(q::OUTCOME.load(Ordering::Relaxed)) << 8
                | u32::from(q::FAILURE.load(Ordering::Relaxed)) << 16
                | u32::from(q::SW_FELL_BACK.load(Ordering::Relaxed)) << 24
                | u32::from(q::SW_WRITTEN.load(Ordering::Relaxed)) << 25,
            u32::from(q::AFC_RX_PEAK_MV.load(Ordering::Relaxed)),
        ]
    }

    /// r269: the Huawei FCP screen, laid out as the AFC screen: one row
    /// per request (5 V = the stop/restore, 9 V, 12 V), the pending one
    /// framed, ACTIVE on the row the adapter is holding, NONE on a row
    /// the last detection did not list; then the listed levels and the
    /// rated power, and the status row.
    /// r314: one key per field (row, listed line, status); the page is
    /// cleared only when it opens, a change redraws its own field in
    /// place - adjusting used to clear and repaint the whole page.
    pub async fn draw_fcp(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        use crate::qc_task as q;
        let state = q::STATE.load(Ordering::Relaxed);
        let mode = q::MODE.load(Ordering::Relaxed);
        let tgt = q::FCP_TARGET.load(Ordering::Relaxed);
        let held = q::SW_SET_MV.load(Ordering::Relaxed);
        let mw = q::FCP_POWER_MW.load(Ordering::Relaxed);
        let mut levels = [0u16; 3];
        for (slot, level) in levels.iter_mut().zip(&q::FCP_LEVELS) {
            *slot = level.load(Ordering::Relaxed);
        }
        let count = levels.iter().take_while(|&&mv| mv != 0).count();
        let listed = &levels[..count];
        let mut rows = 0u32;
        for (i, &mv) in q::FCP_TARGETS_MV.iter().enumerate() {
            let level = trigger_core::single_wire::fcp_level(listed, mv);
            let framed = mv == tgt;
            let active = state == 9 && mode == q::MODE_FCP && level.is_some_and(|l| l == held);
            let none = !active && !listed.is_empty() && level.is_none();
            let mut bits = 0;
            bits |= if framed { ROW_FRAMED } else { 0 };
            bits |= if framed && self.selecting { ROW_EDITED } else { 0 };
            bits |= if active { ROW_ACTIVE } else { 0 };
            bits |= if none { ROW_NONE } else { 0 };
            rows |= bits << (i * 4);
        }
        let status = Self::sw_status_key();
        let keys = [
            0x4643_0001,
            rows,
            u32::from(levels[0]) | u32::from(levels[1]) << 16,
            u32::from(levels[2]),
            mw,
            status[0],
            status[1],
            0,
            0,
            0,
            0,
            0,
        ];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);
        let old_rows = old.map_or(0, |old| old[1]);
        for (i, &mv) in q::FCP_TARGETS_MV.iter().enumerate() {
            let y = 40 + i as u16 * 34;
            if old.is_none() {
                let mut l = Line12::new();
                l.num_u32(u32::from(mv) / 1000, 0);
                l.push(b"V");
                l.pad();
                lcd.draw_text(12, y, l.bytes(), 2, level_color(mv), BLACK).await;
            }
            target_row(lcd, y, row_bits(old_rows, i), row_bits(rows, i), RED_BADGE).await;
        }

        if changed(2) || changed(3) || changed(4) {
            // The listed levels, e.g. "LISTED 5.2 9.0 12.0V 18W".
            let mut line = [0u8; 40];
            let mut n = 0;
            if listed.is_empty() {
                n = push_bytes(&mut line, n, b"LISTED: REQUEST TO READ");
            } else {
                n = push_bytes(&mut line, n, b"LISTED");
                for &mv in listed {
                    line[n] = b' ';
                    n = fixed(&mut line, n + 1, u32::from(mv / 100), 1);
                }
                n = push_byte(&mut line, n, b'V');
                if mw > 0 {
                    line[n] = b' ';
                    n = crate::push_dec(&mut line, n + 1, mw / 1000);
                    n = push_byte(&mut line, n, b'W');
                }
            }
            let n = n.min(26);
            field(lcd, 8, 146, &line[..n], 26, false, 2, WHITE).await;
        }
        if changed(5) || changed(6) {
            self.draw_sw_status(lcd, false).await;
        }
    }

    /// r269: the Huawei SCP screen, laid out as the QC3 screen: the
    /// adapter's range (once detected), the SET VOLTAGE target (100 mV
    /// steps on LEFT/RIGHT; the adapter's own step snaps the request) and
    /// the setpoint the session holds with its current limit; a fallback
    /// to FCP is named on the status row and the HELD card.
    /// r314: per-field redraw, as draw_fcp.
    pub async fn draw_scp(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        use crate::qc_task as q;
        let state = q::STATE.load(Ordering::Relaxed);
        let mode = q::MODE.load(Ordering::Relaxed);
        let lo = q::SCP_MIN_MV.load(Ordering::Relaxed);
        let hi = q::SCP_MAX_MV.load(Ordering::Relaxed);
        let max_ma = q::SCP_MAX_MA.load(Ordering::Relaxed);
        let tgt = q::SCP_TARGET.load(Ordering::Relaxed);
        let held_mv = q::SW_SET_MV.load(Ordering::Relaxed);
        let ma = q::SW_SET_MA.load(Ordering::Relaxed);
        let fell = q::SW_FELL_BACK.load(Ordering::Relaxed);
        let held = state == 9 && mode == q::MODE_SCP && held_mv != 0;
        let status = Self::sw_status_key();
        let keys = [
            0x5343_0001,
            u32::from(lo) | u32::from(hi) << 16,
            u32::from(max_ma),
            u32::from(tgt) | u32::from(self.selecting) << 16,
            if held { u32::from(held_mv) | u32::from(ma) << 16 } else { 0 },
            u32::from(held && fell),
            status[0],
            status[1],
            0,
            0,
            0,
            0,
        ];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);

        if old.is_none() {
            card(lcd, 4, 38, 315, 70, b"RANGE", RED_BADGE).await;
            card(lcd, 164, 80, 315, 150, b"HELD", GREEN).await;
            text(lcd, 8, 162, b"5.000V STOPS SCP", 1, GRAY).await;
        }

        if changed(1) || changed(2) {
            let mut range = [0u8; 32];
            let mut n = 0;
            if lo != 0 {
                // "3.00-20.00V 3.20A"
                n = fixed(&mut range, n, u32::from(lo / 10), 2);
                range[n] = b'-';
                n = fixed(&mut range, n + 1, u32::from(hi / 10), 2);
                n = push_byte(&mut range, n, b'V');
                if max_ma > 0 {
                    range[n] = b' ';
                    n = fixed(&mut range, n + 1, u32::from(max_ma / 10), 2);
                    n = push_byte(&mut range, n, b'A');
                }
            } else {
                n = push_bytes(&mut range, n, b"REQUEST TO READ");
            }
            field(lcd, 12, 47, &range[..n.min(23)], 23, false, 2, WHITE).await;
        }

        if changed(3) {
            // r310: the SET card and its value yellow while adjusting.
            let set_color = edit_color(self.selecting, CYAN);
            // The outline only with the edit mode, not on every step.
            if old.is_none_or(|old| old[3] >> 16 != keys[3] >> 16) {
                card(lcd, 4, 80, 156, 150, b"SET VOLTAGE", set_color).await;
            }
            value_text(lcd, 12, 100, u32::from(tgt), 3, b"V", set_color, 7).await;
        }

        if changed(4) || changed(5) {
            if old.is_some_and(|old| (old[4] != 0) != held) {
                // "--" and the value sit on different rows.
                lcd.fill_window(170, 90, 309, 144, BLACK).await;
            }
            if held {
                value_text(lcd, 172, 94, u32::from(held_mv), 3, b"V", GREEN, 7).await;
                let mut l = Line12::new();
                if fell {
                    l.push(b"VIA FCP");
                } else if ma == 0 {
                    // r318: an adapter without a current setpoint.
                    l.push(b"NO I LIMIT");
                } else {
                    l.push(b"LIMIT ");
                    l.num_u32(u32::from(ma), 3);
                    l.push(b"A");
                }
                l.pad();
                lcd.draw_text(172, 128, l.bytes(), 1, GREEN, BLACK).await;
            } else {
                text(lcd, 172, 100, b"--", 3, GRAY).await;
            }
        }
        if changed(6) || changed(7) {
            self.draw_sw_status(lcd, true).await;
        }
    }

    /// r314: the UFCS screen, laid out as the SCP screen: the source's
    /// output modes (once read: range, highest current, mode count), the
    /// SET VOLTAGE target (100 mV steps; below the range = STOP, which
    /// sends Exit_UFCS_Mode) and the voltage / current the source
    /// confirmed with Power_Ready; the status row names the phase, a
    /// failure, a refusal and the VBUS verdict.
    pub async fn draw_ufcs(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        use crate::qc_task as q;
        let state = q::STATE.load(Ordering::Relaxed);
        let mode = q::MODE.load(Ordering::Relaxed);
        let lo = q::UFCS_MIN_MV.load(Ordering::Relaxed);
        let hi = q::UFCS_MAX_MV.load(Ordering::Relaxed);
        let max_ma = q::UFCS_MAX_MA.load(Ordering::Relaxed);
        let modes = q::UFCS_MODES.load(Ordering::Relaxed);
        let tgt = q::UFCS_TARGET.load(Ordering::Relaxed);
        let held_mv = q::UFCS_SET_MV.load(Ordering::Relaxed);
        let set_ma = q::UFCS_SET_MA.load(Ordering::Relaxed);
        let held = state == q::STATE_UFCS && mode == q::MODE_UFCS && held_mv != 0;
        let outcome = q::OUTCOME.load(Ordering::Relaxed);
        let failure = q::FAILURE.load(Ordering::Relaxed);
        let note = q::UFCS_NOTE.load(Ordering::Relaxed);
        // r314: one key per field; the page chrome is drawn once (key 0)
        // and a change redraws only its own field, with opaque padded
        // text and no clear - adjusting the voltage used to repaint the
        // whole page (user: "flickers whole screen").
        let keys = [
            0x5546_0001,
            u32::from(lo) | u32::from(hi) << 16,
            u32::from(max_ma) | u32::from(modes) << 16,
            u32::from(tgt) | u32::from(self.selecting) << 16,
            if held { u32::from(held_mv) | u32::from(set_ma) << 16 } else { 0 },
            u32::from(state)
                | u32::from(outcome) << 8
                | u32::from(failure) << 16
                | u32::from(note) << 24,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);

        if old.is_none() {
            card(lcd, 4, 38, 315, 70, b"MODES", UFCS_ACCENT).await;
            card(lcd, 164, 80, 315, 150, b"HELD", GREEN).await;
            // The LCD font has no '=' or '(' and draws 'X' as a cross.
            text(lcd, 8, 162, b"BELOW RANGE STOPS UFCS", 1, GRAY).await;
        }

        if changed(1) || changed(2) {
            let mut range = [0u8; 32];
            let mut n = 0;
            if lo != 0 {
                // "3.40-21.00V 5.00A /3"
                n = fixed(&mut range, n, u32::from(lo / 10), 2);
                range[n] = b'-';
                n = fixed(&mut range, n + 1, u32::from(hi / 10), 2);
                n = push_byte(&mut range, n, b'V');
                if max_ma > 0 {
                    range[n] = b' ';
                    n = fixed(&mut range, n + 1, u32::from(max_ma / 10), 2);
                    n = push_byte(&mut range, n, b'A');
                }
                n = push_bytes(&mut range, n, b" /");
                n = crate::push_dec(&mut range, n, u32::from(modes));
            } else {
                n = push_bytes(&mut range, n, b"REQUEST TO READ");
            }
            field(lcd, 12, 47, &range[..n.min(23)], 23, false, 2, WHITE).await;
        }

        if changed(3) {
            let set_color = edit_color(self.selecting, CYAN);
            // The outline only with the edit mode, not on every step.
            if old.is_none_or(|old| old[3] >> 16 != keys[3] >> 16) {
                card(lcd, 4, 80, 156, 150, b"SET VOLTAGE", set_color).await;
            }
            if tgt == 0 {
                field(lcd, 12, 100, b"STOP", 7, false, 3, set_color).await;
            } else {
                value_text(lcd, 12, 100, u32::from(tgt), 3, b"V", set_color, 7).await;
            }
        }

        if changed(4) {
            if old.is_some_and(|old| (old[4] != 0) != held) {
                // "--" and the value sit on different rows: clear the
                // card's inside once when one replaces the other.
                lcd.fill_window(170, 90, 309, 144, BLACK).await;
            }
            if held {
                value_text(lcd, 172, 94, u32::from(held_mv), 3, b"V", GREEN, 7).await;
                let mut l = Line12::new();
                l.push(b"LIMIT ");
                l.num_u32(u32::from(set_ma), 3);
                l.push(b"A");
                l.pad();
                lcd.draw_text(172, 128, l.bytes(), 1, GREEN, BLACK).await;
            } else {
                text(lcd, 172, 100, b"--", 3, GRAY).await;
            }
        }

        if changed(5) {
            let (name, detail): (&[u8], &[u8]) = match state {
                10 => (b"DETECT", b""),
                11 if note == 1 => (b"REFUSED", b""),
                11 if note == 2 => (b"NOT OFFERED", b""),
                11 => (
                    b"ACTIVE",
                    match outcome {
                        1 => b"WAIT",
                        2 => b"VBUS OK",
                        3 => b"VBUS MISMATCH",
                        _ => b"",
                    },
                ),
                4 => (b"FAIL", crate::qc_task::sw_failure_name(failure)),
                0 => (b"OFF", b""),
                1 => (b"RELEASE", b""),
                _ => (b"BUSY", b""),
            };
            let mut line = [0u8; 32];
            let mut n = push_bytes(&mut line, 0, b"UFCS ");
            n = push_bytes(&mut line, n, name);
            if !detail.is_empty() {
                n = push_byte(&mut line, n, b' ');
                n = push_bytes(&mut line, n, detail);
            }
            let n = n.min(26);
            field(
                lcd,
                8,
                188,
                &line[..n],
                26,
                false,
                2,
                if state == 4 { ORANGE } else { UFCS_ACCENT },
            )
            .await;
        }
    }

    /// r199: the ripple screen — the kws-x1 draw_ripple port
    /// (kws-x1 ui.rs:1465) on this 320x240 panel: p-p/RMS above a
    /// 224x96 plot with 8x4 divisions, the spectrum's 224 bars behind
    /// the 112-column envelope trace, peak frequencies at the plot's
    /// top-right, then bus + scale, run/hold + status, timebase.
    /// DEVIATION from kws-x1's drawing (analysis identical): the trace
    /// is 2-px envelope bars without the centre-to-centre connector
    /// segments (no arbitrary-line primitive on this LCD driver), and
    /// the per-bar digit markers at the bar feet are dropped in favour
    /// of the numbered peak list alone.
    /// r228: the ripple screen — kws-x1's draw_ripple layout: the big
    /// p-p value with the RMS at right, the gridded plot with the
    /// spectrum bars behind the yellow envelope trace (peak frequencies
    /// listed top right, digits at the bar feet), the live bus + scale
    /// row, then run/hold + status + the nominal timebase. Redraws on a
    /// fresh capture or a chrome change (`fresh` = the watch's
    /// try_changed — the ~500-fill plot must not run per loop tick).
    pub async fn draw_ripple(
        &mut self,
        lcd: &mut Lcd,
        reading: Option<&ripple_core::ripple::Reading>,
        reference: Option<u16>,
        fresh: bool,
    ) {
        use ripple_core::ripple::{
            FULL_SCALE, HORIZONTAL_DIVISIONS, Scale, TRACE_COLUMNS, Timebase, VERTICAL_DIVISIONS,
        };
        use ripple_core::spectrum::{self, FULL_HEIGHT};

        const SPECTRUM: u16 = 0x200A;
        const SPECTRUM_LABEL: u16 = 0x60D4;
        // Pixels: metrics above the full-width plot, live bus + scale
        // below it, then run/hold + status and the timebase (kws-x1's
        // rows, widened for 320 px).
        const PLOT_TOP: u16 = 60;
        const PLOT_BOTTOM: u16 = 184;
        const PLOT_LEFT: u16 = 4;
        const PLOT_RIGHT: u16 = 315;
        const BUS_Y: u16 = 188;
        const STATUS_Y: u16 = 204;

        // Redraw on a fresh capture or a chrome change.
        let scale_index = Scale::ALL
            .iter()
            .position(|&s| s == self.ripple_scale)
            .unwrap_or(0);
        let tb_index = Timebase::ALL
            .iter()
            .position(|&t| t == self.ripple_timebase)
            .unwrap_or(0);
        let tag = (match self.ripple_focus {
            None => 0u16,
            Some(RippleFocus::Time) => 1,
            Some(RippleFocus::Scale) => 2,
            Some(RippleFocus::Capture) => 3,
        } | (u16::from(self.ripple_hold) << 2)
            | ((scale_index as u16) << 3)
            | ((tb_index as u16) << 7));
        if !fresh && tag == self.ripple_tag {
            return;
        }
        self.ripple_tag = tag;

        let reference_mv = crate::ripple::REFERENCE_MV;
        let reference = reference.filter(|&count| count > 0 && count < FULL_SCALE);
        let normalized = reading.zip(reference);
        let mv = normalized.and_then(|(r, reference)| r.peak_to_peak_mv(reference, reference_mv));
        let rms = normalized.and_then(|(r, reference)| r.rms_tenths_mv(reference, reference_mv));

        // The p-p value, big in the trace's colour (kws-x1's BOLD row).
        let mut line = [0u8; 24];
        let mut n = match mv {
            Some(mv) => crate::push_dec(&mut line, 0, u32::from(mv)),
            None => {
                line[..2].copy_from_slice(b"--");
                2
            }
        };
        n = push_bytes(&mut line, n, b" mV p-p");
        line[n] = 0;
        // r276: a fixed 12-cell field (8..224 at scale 3: "65535 mV p-p"
        // is the longest) so a shorter value ("--", fewer digits) erases
        // the old tail.
        field(lcd, 8, 34, &line[..n], 12, false, 3, YELLOW).await;

        // RMS right-aligned on the same row (kws-x1's tenths format).
        let mut line = [0u8; 24];
        let mut n = 0;
        n = push_bytes(&mut line, n, b"RMS ");
        match rms {
            Some(tenths) => {
                n = crate::push_dec(&mut line, n, u32::from(tenths / 10));
                n = push_byte(&mut line, n, b'.');
                n = push_byte(&mut line, n, b'0' + (tenths % 10) as u8);
            }
            None => {
                n = push_byte(&mut line, n, b'-');
                n = push_byte(&mut line, n, b'-');
            }
        }
        n = push_bytes(&mut line, n, b"mV");
        line[n] = 0;
        // r276: right-aligned in a fixed 12-cell field ending at x=313
        // ("RMS 6553.5mV" is the longest): the left padding erases a
        // longer previous value's head (it used to move left and stay).
        field(lcd, PLOT_RIGHT - 2 - 12 * 6, 40, &line[..n], 12, true, 1, WHITE).await;

        // r262: the plot is composed one pixel column at a time (grid,
        // spectrum bar, peak labels, envelope trace) and each column is
        // written once with its final colours (Lcd::write_column). The
        // old full-plot black clear followed by ~500 fills blanked the
        // grid on every capture (the flicker), and every mark is now
        // clipped to the plot rows, so a held or rescaled redraw always
        // replaces the previous trace completely and nothing lands
        // outside the grid.
        let width = (PLOT_RIGHT - PLOT_LEFT + 1) as u32;
        let plot = reading
            .map(|r| (r, r.plot_scale(self.ripple_scale, reference, reference_mv)));
        if let Some((reading, plot)) = plot {
            const ROWS: usize = (PLOT_BOTTOM - PLOT_TOP + 1) as usize;
            const COLS: usize = (PLOT_RIGHT - PLOT_LEFT + 1) as usize;
            /// Text composed into the plot: 5x7 glyphs at a 6 px pitch,
            /// on a black box (letter gaps included) in plot-relative
            /// pixels.
            struct Label {
                x: i32,
                y: i32,
                text: [u8; 24],
                len: usize,
                color: u16,
            }
            impl Label {
                fn pixel(&self, x: i32, row: i32) -> Option<u16> {
                    let (dx, dy) = (x - self.x, row - self.y);
                    if dx < 0 || !(0..7).contains(&dy) || dx >= self.len as i32 * 6 {
                        return None;
                    }
                    let glyph = Lcd::glyph(self.text[(dx / 6) as usize]);
                    let c = (dx % 6) as usize;
                    Some(if c < 5 && glyph[c] & (1 << dy) != 0 { self.color } else { BLACK })
                }
            }
            /// Widen column `x`'s trace rows to cover a..b (clamped).
            fn mark(trace: &mut [(u8, u8); COLS], x: i32, a: i32, b: i32) {
                let Some(cell) = usize::try_from(x).ok().and_then(|x| trace.get_mut(x)) else {
                    return;
                };
                let last = ROWS as i32 - 1;
                let (a, b) = (a.min(b).clamp(0, last), a.max(b).clamp(0, last));
                cell.0 = cell.0.min(a as u8);
                cell.1 = cell.1.max(b as u8);
            }

            let span = i32::from(PLOT_BOTTOM - PLOT_TOP);
            let range = (plot.max - plot.min).max(1);
            // A count's row offset from PLOT_TOP, clamped to the plot.
            let y = |count: u16| {
                let count = i32::from(count).clamp(plot.min, plot.max);
                span - (count - plot.min) * span / range
            };

            // The spectrum behind the trace: heights relative to the
            // strongest bin, one bar per column scaled to the plot.
            let mut bar = [0u8; COLS];
            let bars = reading.spectrum.bars.len() as u32;
            for (column, &height) in reading.spectrum.bars.iter().enumerate() {
                let h = (i32::from(height) * span / i32::from(FULL_HEIGHT)).min(span) as u8;
                let x = (column as u32 * width / bars) as usize;
                if let Some(cell) = bar.get_mut(x) {
                    *cell = (*cell).max(h);
                }
            }

            // The envelope trace: one vertical span per bin, joined
            // centre-to-centre (r227's Lcd::line per-column spans).
            let mut trace = [(u8::MAX, 0u8); COLS];
            let mut previous: Option<(i32, i32)> = None;
            for (column, bin) in reading.trace.iter().enumerate() {
                let x = (column as u32 * width / TRACE_COLUMNS as u32) as i32;
                let (low, high) = (y(bin.min), y(bin.max));
                mark(&mut trace, x, low, high);
                let centre = (x, (low + high) / 2);
                if let Some((px, py)) = previous {
                    let (dx, dy) = (centre.0 - px, centre.1 - py);
                    if dx == 0 {
                        mark(&mut trace, px, py, centre.1);
                    } else {
                        for xx in px..centre.0 {
                            let ya = (xx - px) * dy / dx;
                            let yb = (xx + 1 - px) * dy / dx;
                            mark(&mut trace, xx, py + ya, py + yb);
                        }
                    }
                }
                previous = Some(centre);
            }

            // Peak frequencies at the plot's top right (tenths of a kHz
            // below 100 kHz, whole kHz above), under the trace; the peak
            // digits at the bar feet, beside the bar, over the trace so
            // they stay legible (kws-x1).
            let mut under: Option<Label> = None;
            if let Some(rate) = reading
                .timebase
                .sampling(crate::ripple::ADC_CLOCK_HZ)
                .map(|sampling| sampling.rate_hz(crate::ripple::ADC_CLOCK_HZ))
            {
                let mut line = [0u8; 24];
                let mut n = 0;
                for (index, position) in reading.spectrum.peaks.iter().enumerate() {
                    let Some(position) = position else { break };
                    if index > 0 {
                        n = push_byte(&mut line, n, b' ');
                    }
                    n = push_byte(&mut line, n, b'1' + index as u8);
                    n = push_byte(&mut line, n, b':');
                    let hz = spectrum::frequency_hz(*position, rate);
                    if hz < 100_000 {
                        let tenths = (hz + 50) / 100;
                        n = crate::push_dec(&mut line, n, tenths / 10);
                        n = push_byte(&mut line, n, b'.');
                        n = push_byte(&mut line, n, b'0' + (tenths % 10) as u8);
                    } else {
                        n = crate::push_dec(&mut line, n, (hz + 500) / 1000);
                    }
                    n = push_byte(&mut line, n, b'k');
                }
                if n > 0 {
                    under = Some(Label {
                        x: COLS as i32 - 3 - n as i32 * 6,
                        y: 2,
                        text: line,
                        len: n,
                        color: SPECTRUM_LABEL,
                    });
                }
            }
            let mut over: [Option<Label>; spectrum::PEAKS] = [const { None }; spectrum::PEAKS];
            for (index, position) in reading.spectrum.peaks.iter().enumerate() {
                let Some(position) = position else { break };
                let x = (spectrum::column(*position) as u32 * width / bars) as i32;
                let dx = if x + 8 < COLS as i32 - 1 { x + 2 } else { x - 7 };
                let mut text = [0u8; 24];
                text[0] = b'1' + index as u8;
                over[index] = Some(Label {
                    x: dx,
                    y: span - 9,
                    text,
                    len: 1,
                    color: SPECTRUM_LABEL,
                });
            }

            // Grid rows and columns, then compose and write each column.
            let mut grid_row = [false; ROWS];
            for division in 0..=VERTICAL_DIVISIONS as i32 {
                grid_row[(division * span / VERTICAL_DIVISIONS as i32) as usize] = true;
            }
            let mut pixels = [BLACK; ROWS];
            for x in 0..COLS {
                let grid_col = (0..=HORIZONTAL_DIVISIONS as usize)
                    .any(|d| d * (COLS - 1) / HORIZONTAL_DIVISIONS as usize == x);
                let (lo, hi) = trace[x];
                let bar_top = span - i32::from(bar[x]);
                // r364: layer by layer, each over its own rows only (testing
                // every layer for every pixel took 69 ms a plot).
                for (pixel, &rule) in pixels.iter_mut().zip(&grid_row) {
                    *pixel = if grid_col || rule { RULE } else { BLACK };
                }
                if bar[x] > 0 {
                    pixels[bar_top as usize..].fill(SPECTRUM);
                }
                let label = |label: &Label, pixels: &mut [u16; ROWS]| {
                    let dx = x as i32 - label.x;
                    if dx < 0 || dx >= label.len as i32 * 6 {
                        return;
                    }
                    for r in label.y.max(0)..(label.y + 7).min(ROWS as i32) {
                        if let Some(c) = label.pixel(x as i32, r) {
                            pixels[r as usize] = c;
                        }
                    }
                };
                if let Some(under) = &under {
                    label(under, &mut pixels);
                }
                if lo <= hi {
                    pixels[usize::from(lo)..=usize::from(hi)].fill(YELLOW);
                }
                for over in over.iter().flatten() {
                    label(over, &mut pixels);
                }
                // r280: the frame (outer grid rows/columns) is drawn on top
                // of everything; the bars and the trace used to paint over
                // its bottom row and side columns, so they looked to spill
                // out of the box.
                if x == 0 || x == COLS - 1 {
                    pixels.fill(RULE);
                }
                pixels[0] = RULE;
                pixels[ROWS - 1] = RULE;
                lcd.write_column(PLOT_LEFT + x as u16, PLOT_TOP, &pixels).await;
                // r363: a button first; the next pass draws all of it.
                if buttons::pending() {
                    self.ripple_tag = 0xFFFF;
                    return;
                }
            }
        } else {
            lcd.fill_window(PLOT_LEFT, PLOT_TOP, PLOT_RIGHT, PLOT_BOTTOM, BLACK).await;
            let label = b"NO CAPTURE";
            text(
                lcd,
                PLOT_LEFT + width as u16 / 2 - 6 * label.len() as u16 / 2,
                PLOT_TOP + (PLOT_BOTTOM - PLOT_TOP) / 2 - 7,
                label,
                2,
                GRAY,
            )
            .await;
        }

        // The bus row: the live calibrated output left, the scale right
        // (framed when focused — kws-x1's setting()).
        let cal = crate::settings::applied();
        let bus_raw = crate::qc_task::METER_BUS_RAW.load(core::sync::atomic::Ordering::Relaxed);
        let cur_raw = crate::qc_task::METER_CUR_RAW.load(core::sync::atomic::Ordering::Relaxed);
        let bus_fresh = crate::qc_task::METER_FRESH.load(core::sync::atomic::Ordering::Relaxed);
        // Two fixed cells — "0.064V 0.000A" is 13 chars and Line12 caps
        // at 12 (the A unit clipped, caught by the first screenshot).
        let mut lv = Line12::new();
        if bus_fresh {
            lv.num_u32(cal.millivolts(bus_raw), 3);
            lv.push(b"V");
        } else {
            lv.push(b"--.---V");
        }
        // r276: 8 cells (x 8..104), not Line12's 12: the 12-cell pad ran
        // to x=152 and blanked the A value (drawn from x=104) on every
        // redraw, which the A draw then restored (a blink).
        field(lcd, 8, BUS_Y, lv.bytes(), 8, false, 2, WHITE).await;
        let mut la = Line12::new();
        if bus_fresh {
            let ua = cal.milliamps(cur_raw);
            la.sign(ua < 0);
            la.num_u32(ua.unsigned_abs(), 3);
            la.push(b"A");
        } else {
            la.push(b"--.---A");
        }
        // r276: 8 cells (x 104..200, "-10.000A" is the longest), clear
        // of the scale field at x>=205 (the 12-cell pad reached x=248 and
        // blanked the scale label's head every redraw).
        field(lcd, 104, BUS_Y, la.bytes(), 8, false, 2, WHITE).await;
        let mut scratch = [0u8; 20];
        let mut n = 0;
        let auto = self.ripple_scale == Scale::Auto;
        match (
            plot.as_ref().and_then(|(_, p)| p.mv_per_div),
            reading.is_none(),
        ) {
            (Some(mv), _) => {
                for &b in if auto { b"AUTO " } else { b"LOCK " } {
                    n = push_byte(&mut scratch, n, b);
                }
                n = crate::push_dec(&mut scratch, n, u32::from(mv));
                n = push_bytes(&mut scratch, n, b"mV/div");
            }
            (None, true) if auto => {
                n = push_bytes(&mut scratch, n, b"AUTO");
            }
            (None, true) => {
                n = push_bytes(&mut scratch, n, b"LOCK ");
                n = crate::push_dec(
                    &mut scratch,
                    n,
                    u32::from(self.ripple_scale.millivolts().unwrap_or(0)),
                );
                n = push_bytes(&mut scratch, n, b"mV/div");
            }
            (None, false) => {
                n = push_bytes(&mut scratch, n, b"RAW AUTO");
            }
        }
        let focused = self.ripple_focus == Some(RippleFocus::Scale);
        let mut span = [0u8; 24];
        let sl = framed(&mut span, &scratch[..n], focused);
        // r276: right-aligned in a fixed 18-cell field (x 205..313;
        // "< LOCK 500mV/div >" is the longest): a shorter label (focus
        // off, AUTO -> RAW AUTO) used to leave the old "< " head behind.
        field(
            lcd,
            PLOT_RIGHT - 2 - 18 * 6,
            BUS_Y + 6,
            &span[..sl],
            18,
            true,
            1,
            if focused { YELLOW } else { GRAY },
        )
        .await;

        // Run/hold (framed when focused), the capture status beside it,
        // the nominal timebase right — the r203 fixed-cell rule for the
        // status (its length varies).
        let hold_label: &[u8] = if self.ripple_hold { b"HOLD" } else { b"RUN" };
        let focused = self.ripple_focus == Some(RippleFocus::Capture);
        let mut span = [0u8; 24];
        let hl = framed(&mut span, hold_label, focused);
        // r276: the run/hold label, its 2-cell gap and the status share
        // one fixed 21-cell band (x 8..134: "< HOLD >" 8 + 2 + the
        // status's 11). The label draws with its gap as trailing blanks
        // and the status fills the rest, so "< HOLD >" -> "< RUN >" no
        // longer leaves the old " >" in the gap (the double arrows the
        // user saw) and a status that moves left erases its old place.
        field(
            lcd,
            8,
            STATUS_Y,
            &span[..hl],
            hl + 2,
            false,
            1,
            if focused {
                YELLOW
            } else if self.ripple_hold {
                WHITE
            } else {
                GRAY
            },
        )
        .await;
        let clipped = reading.is_some_and(|r| r.clipped());
        let limited = plot.as_ref().is_some_and(|(_, p)| p.limited);
        let status: &[u8] = match reading {
            None => b"NO CAPTURE",
            Some(_) if clipped => b"CLIPPED",
            Some(_) if mv.is_none() => b"NO REF",
            Some(_) if limited => b"OFF SCALE",
            Some(r) if r.triggered => b"T",
            Some(_) => b" ",
        };
        field(
            lcd,
            8 + hl as u16 * 6 + 12,
            STATUS_Y,
            status,
            21 - (hl + 2).min(10),
            false,
            1,
            if clipped || limited { ORANGE } else { GRAY },
        )
        .await;
        let timebase = reading.map_or(self.ripple_timebase, |r| r.timebase);
        let timebase_ok = timebase.sampling(crate::ripple::ADC_CLOCK_HZ).is_some();
        let mut scratch = [0u8; 12];
        let mut n = 0;
        if timebase_ok {
            n = push_byte(&mut scratch, n, b'~');
            n = crate::push_dec(&mut scratch, n, timebase.us_per_div());
        } else {
            n = push_byte(&mut scratch, n, b'-');
            n = push_byte(&mut scratch, n, b'-');
        }
        n = push_bytes(&mut scratch, n, b"us/div");
        let focused = self.ripple_focus == Some(RippleFocus::Time);
        let tl = framed(&mut span, &scratch[..n], focused);
        // r276: right-aligned in a fixed 14-cell field (x 229..313;
        // "< ~500us/div >" is the longest): unfocusing used to leave the
        // old "< " head.
        field(
            lcd,
            PLOT_RIGHT - 2 - 14 * 6,
            STATUS_Y,
            &span[..tl],
            14,
            true,
            1,
            if focused { YELLOW } else { GRAY },
        )
        .await;
    }


    /// r218: the settings screen's body — the dim timeout value, cycled
    /// with LEFT/RIGHT (redrawn on change only; the save happens on OK
    /// and the screen re-reads the applied value on entry).
    /// r226: the settings page — two rows (the dim timeout and the
    /// energy checkpoint interval) with kws-x1's cursor model: Idle
    /// shows both flat, Row/Edit highlight the cursor row in yellow.
    /// r253: a fifth row, BUTTON TONE (ON/OFF) — the click on every
    /// press; the cards tighten to fit (SET_ROWS and its consts). r333: a
    /// sixth, MOTION WAKE (ON/OFF). r340: a seventh, IDLE SCREEN (20%/OFF),
    /// and two columns. r357: an eighth, PC PROTOCOL (FNB58/K2).
    pub async fn draw_settings(&mut self, lcd: &mut Lcd) {
        // r335: one word per row (Ui::page_changes): its value, and whether
        // the cursor is on it. Every key press used to clear the whole body.
        let mut values = [0; SET_ROWS];
        values[SET_DIM] = self.set_sel;
        values[SET_IDLE] = usize::from(self.set_idle_off);
        values[SET_WAKE] = usize::from(self.set_wake_off);
        values[SET_TONE] = usize::from(self.set_tone_muted);
        values[SET_ENERGY] = self.set_energy;
        values[SET_REC] = self.set_rec;
        values[SET_PASS] = usize::from(self.set_passthrough);
        values[SET_LINK] = usize::from(self.set_link_k2);
        let cursor = |i: usize| self.set_mode != SetMode::Idle && self.set_row == i;
        let mut keys: PageKeys = [0; 12];
        keys[0] = SET_PAGE;
        for (i, &value) in values.iter().enumerate() {
            keys[1 + i] = (value as u32) << 1 | u32::from(cursor(i));
        }
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let dim_value: &[u8] = match crate::settings::DIM_CHOICES
            .get(self.set_sel)
            .copied()
            .unwrap_or(1)
        {
            0 => b"NEVER",
            1 => b"1 MIN",
            2 => b"2 MIN",
            5 => b"5 MIN",
            _ => b"10 MIN",
        };
        let energy_value: &[u8] = settings_core::EnergyMemory::ALL
            .get(self.set_energy)
            .map(|&m| m.label().as_bytes())
            .unwrap_or(b"OFF");
        let pass_value: &[u8] = if self.set_passthrough { b"ON" } else { b"OFF" };
        // r253: the BUTTON TONE row — ON unless the click is muted.
        let tone_value: &[u8] = if self.set_tone_muted { b"OFF" } else { b"ON" };
        let wake_value: &[u8] = if self.set_wake_off { b"OFF" } else { b"ON" };
        let idle_value: &[u8] = if self.set_idle_off { b"OFF" } else { b"20%" };
        let link_value: &[u8] = if self.set_link_k2 { b"K2" } else { b"FNB58" };
        // r239: the REC interval row — the interval a FRESH recording
        // starts with (a resumed log keeps its own).
        let rec_value: &[u8] = match crate::settings::REC_INTERVALS
            .get(self.set_rec)
            .copied()
            .unwrap_or(1)
        {
            1 => b"1 S",
            2 => b"2 S",
            3 => b"3 S",
            5 => b"5 S",
            10 => b"10 S",
            20 => b"20 S",
            30 => b"30 S",
            _ => b"60 S",
        };
        // r232: the settings as outlined cards (the box style the
        // graphical screens use) — the cursor row's card in yellow, the
        // others in gray, the value big inside.
        let mut rows: [(&[u8], &[u8]); SET_ROWS] = [(b"", b""); SET_ROWS];
        rows[SET_DIM] = (b"DIM IDLE", dim_value);
        rows[SET_IDLE] = (b"IDLE SCREEN", idle_value);
        rows[SET_WAKE] = (b"MOTION WAKE", wake_value);
        rows[SET_TONE] = (b"BUTTON TONE", tone_value);
        rows[SET_ENERGY] = (b"ENERGY SAVE", energy_value);
        rows[SET_REC] = (b"RECORD INTERVAL", rec_value);
        rows[SET_PASS] = (b"PD PASSTHROUGH", pass_value);
        rows[SET_LINK] = (b"PC PROTOCOL", link_value);
        for (i, (label, value)) in rows.iter().enumerate() {
            let was = old.map(|old| old[1 + i]);
            if was == Some(keys[1 + i]) {
                continue;
            }
            let x0 = SET_X[i / SET_COLUMN];
            let y0 = SET_TOP + (i % SET_COLUMN) as u16 * SET_PITCH;
            let on = keys[1 + i] & 1;
            let color = if on != 0 { YELLOW } else { GRAY };
            // The frame and label change only with the cursor.
            if was.is_none_or(|was| was & 1 != on) {
                let (x1, y1) = (x0 + SET_CARD_W - 1, y0 + SET_CARD_ROWS - 1);
                card(lcd, x0, y0, x1, y1, label, color).await;
            }
            let (x, y) = (x0 + 16, y0 + SET_VALUE_ROW);
            field(lcd, x, y, value, SET_VALUE_CELLS, false, 3, color).await;
        }
    }

    /// r221: the calibration screen (kws-x1's draw_calibration): the
    /// step's title and what to do, the entry box (zero step: this
    /// meter's live current; entry steps: the entered value), the live
    /// reading under it and a refusal in orange. The body redraws on
    /// step/entry/refusal change; the zero box and the NOW row update
    /// in place on a fresh meter read (fixed-width Line12 overdraws —
    /// no fills at the 200 ms meter cadence, the r194 flicker class).
    /// r226: without the wizard running the screen is the LANDING —
    /// the applied calibration's three fields in a card, OK enters.
    pub async fn draw_cal(&mut self, lcd: &mut Lcd) {
        use core::sync::atomic::Ordering;
        let bus = crate::qc_task::METER_BUS_RAW.load(Ordering::Relaxed);
        let cur = crate::qc_task::METER_CUR_RAW.load(Ordering::Relaxed);
        let fresh = crate::qc_task::METER_FRESH.load(Ordering::Relaxed);
        if !self.cal_active {
            // r273: the landing — a VOLTAGE and a CURRENT card, each with
            // its applied zero and gain and the live calibrated reading;
            // the picked card is yellow while the picker runs.
            let ident = 0x8000_0000
                | u32::from(self.cal_picking) << 1
                | u32::from(self.cal_pick == Quantity::Current);
            if ident != self.cal_ident {
                self.cal_ident = ident;
                lcd.fill_window(0, 32, 319, 210, BLACK).await;
                let cal = crate::settings::applied();
                for quantity in [Quantity::Voltage, Quantity::Current] {
                    let y0 = cal_card_y(quantity);
                    let color = if self.cal_picking && self.cal_pick == quantity {
                        YELLOW
                    } else {
                        CYAN
                    };
                    let (label, zero_label, zero, gain): (&[u8], &[u8], i32, i32) =
                        match quantity {
                            Quantity::Voltage => {
                                (b"VOLTAGE", b"OFFSET MV", cal.zero_uv, cal.voltage_ppm)
                            }
                            Quantity::Current => {
                                (b"CURRENT", b"OFFSET MA", cal.zero_ua, cal.current_ppm)
                            }
                        };
                    card(lcd, 4, y0, 315, y0 + 82, label, color).await;
                    let rows: [(&[u8], i32, usize); 2] =
                        [(zero_label, zero, 3), (b"GAIN PPM", gain, 0)];
                    for (k, (label, v, dec)) in rows.iter().enumerate() {
                        let y = y0 + 10 + k as u16 * 22;
                        text(lcd, 12, y, label, 2, GRAY).await;
                        let mut l = Line12::new();
                        l.sign(*v < 0);
                        l.num_u32(v.unsigned_abs(), *dec);
                        // The cell bound keeps the erase band inside the card.
                        while l.len < 9 {
                            l.push(b" ");
                        }
                        lcd.draw_text(200, y, l.bytes(), 2, WHITE, BLACK).await;
                    }
                    text(lcd, 12, y0 + 54, b"NOW", 2, GRAY).await;
                }
                self.draw_cal_landing_now(lcd, bus, cur, fresh).await;
                self.draw_hint(lcd).await;
            } else if (bus, cur, fresh) != self.cal_live {
                self.draw_cal_landing_now(lcd, bus, cur, fresh).await;
            }
            return;
        }
        let wizard = self.cal_wizard;
        let entered = wizard.step.entered();
        // Identity fields: the page and step in 0..8, the refusal above
        // bit 26. r371: the entry value is not one of them: its box is
        // overdrawn in place, a body redraw per step would blink and hold
        // back the ten steps a second of a held button.
        let zero = wizard.step == Step::Zero;
        let voltage = wizard.quantity == Quantity::Voltage;
        let ident = u32::from(!zero) | u32::from(!voltage) << 1
            | (wizard.refusal.map(|r| r as u32 + 1).unwrap_or(0)) << 26;
        let live_changed = (bus, cur, fresh) != self.cal_live;
        if ident != self.cal_ident {
            self.cal_ident = ident;
            self.cal_live = (bus, cur, fresh);
            self.cal_entered = entered;
            lcd.fill_window(0, 32, 319, 210, BLACK).await;
            // Title, what to do, and (scale 1) the condition the step
            // needs — the voltage gain wants little load: a current
            // through the shunt/traces drops the sensed bus voltage.
            let (title, detail, note): (&[u8], &[u8], &[u8]) = match (voltage, zero) {
                (true, true) => (
                    b"VOLTAGE 1/2 OFFSET",
                    b"SHORT INPUT  EXT PWR",
                    b"POWER THE METER FROM ITS OWN USB-C PORT",
                ),
                (true, false) => (
                    b"VOLTAGE 2/2 GAIN",
                    b"ENTER METER VOLTS",
                    b"4V OR MORE  LOAD UNDER 0.1A",
                ),
                (false, true) => (
                    b"CURRENT 1/2 OFFSET",
                    b"UNPLUG LOAD KEEP PWR",
                    b"INPUT AT ITS USUAL VOLTAGE  NO LOAD",
                ),
                (false, false) => (
                    b"CURRENT 2/2 GAIN",
                    b"STEADY LOAD: METER A",
                    b"0.5A OR MORE",
                ),
            };
            text(lcd, 8, 48, title, 2, YELLOW).await;
            text(lcd, 8, 78, detail, 2, WHITE).await;
            text(lcd, 8, 98, note, 1, GRAY).await;
            text(lcd, 8, 112, if zero { b"THIS METER" } else { b"YOUR METER" }, 1, GRAY).await;
            if let Some(refusal) = wizard.refusal {
                text(lcd, 8, 192, refusal.message().as_bytes(), 2, ORANGE).await;
            }
            self.draw_hint(lcd).await;
            // The value box and (entry steps) the NOW row, at the
            // redraw's own live values.
            self.draw_cal_value(lcd, wizard, entered, bus, cur, fresh).await;
            if !zero {
                self.draw_cal_now(lcd, wizard, bus, cur, fresh).await;
            }
        } else {
            self.cal_live = (bus, cur, fresh);
            // Zero step: the box IS the live reading; entry steps: the
            // NOW row moves instead (the box only follows the entry).
            if zero && live_changed || entered != self.cal_entered {
                self.cal_entered = entered;
                self.draw_cal_value(lcd, wizard, entered, bus, cur, fresh).await;
            }
            if !zero && live_changed {
                self.draw_cal_now(lcd, wizard, bus, cur, fresh).await;
            }
        }
    }

    /// r273: the landing cards' NOW rows — the live reading through the
    /// applied calibration at 0.1 mV / 0.1 mA (the zero's effect shows:
    /// a shorted input reads 0.0000 V once zeroed). Fixed-width overdraw.
    async fn draw_cal_landing_now(&mut self, lcd: &mut Lcd, bus: u16, cur: u16, fresh: bool) {
        self.cal_live = (bus, cur, fresh);
        let cal = crate::settings::applied();
        for quantity in [Quantity::Voltage, Quantity::Current] {
            let mut l = Line12::new();
            if fresh {
                let (value, unit): (i64, &[u8]) = match quantity {
                    Quantity::Voltage => (cal.microvolts(bus), b" V"),
                    Quantity::Current => (cal.microamps(cur), b" A"),
                };
                l.sign(value < 0);
                l.num_u32((value.unsigned_abs() / 100) as u32, 4);
                l.push(unit);
            } else {
                l.push(if quantity == Quantity::Voltage { b"-.---- V" } else { b"-.---- A" });
            }
            while l.len < 9 {
                l.push(b" ");
            }
            lcd.draw_text(200, cal_card_y(quantity) + 54, l.bytes(), 2, WHITE, BLACK)
                .await;
        }
    }

    /// The calibration value box (y=126, scale 3): the zero step's live
    /// current or the entry's entered value, "X.XXX A/V"; "-.---" when
    /// nothing to show. Fixed-width overdraw (Line12::pad).
    async fn draw_cal_value(
        &self,
        lcd: &mut Lcd,
        wizard: Wizard,
        entered: Option<u32>,
        _bus: u16,
        cur: u16,
        fresh: bool,
    ) {
        let voltage = wizard.quantity == Quantity::Voltage;
        let unit: &[u8] = if voltage { b" V" } else { b" A" };
        let mut line = Line12::new();
        if let Some(value) = entered {
            line.num_u32(value, 3);
            line.push(unit);
        } else if wizard.step == Step::Zero {
            // This meter's live reading through the pending calibration:
            // r273 — the voltage zero in mV with µV digits (the offset
            // is a few 1.25 mV register steps).
            if !fresh {
                line.push(if voltage { &b"-.--- MV"[..] } else { &b"-.--- A"[..] });
            } else if voltage {
                line.num_u32(wizard.pending.microvolts(_bus) as u32, 3);
                line.push(b" MV");
            } else {
                line.num_u32(wizard.pending.milliamps(cur).unsigned_abs(), 3);
                line.push(b" A");
            }
        } else {
            line.push(b"-.---");
            line.push(unit);
        }
        line.pad();
        lcd.draw_text(20, 126, line.bytes(), 3, YELLOW, BLACK).await;
    }

    /// The calibration screen's live row (y=180, scale 2): "NOW X.XXX
    /// A/V" — this meter's reading through the pending calibration, so
    /// the user can see the entry and the meter at once (kws-x1's
    /// "This meter now" line). Fixed-width overdraw.
    async fn draw_cal_now(&self, lcd: &mut Lcd, wizard: Wizard, bus: u16, cur: u16, fresh: bool) {
        let voltage = wizard.quantity == Quantity::Voltage;
        let mut line = Line12::new();
        line.push(b"NOW ");
        if fresh {
            if voltage {
                line.num_u32(wizard.pending.millivolts(bus), 3);
                line.push(b" V");
            } else {
                line.num_u32(wizard.pending.milliamps(cur).unsigned_abs(), 3);
                line.push(b" A");
            }
        } else {
            line.push(b"-.---");
            line.push(if voltage { b" V" } else { b" A" });
        }
        line.pad();
        lcd.draw_text(20, 180, line.bytes(), 2, GRAY, BLACK).await;
    }

    /// r227: the graph screen — kws-x1's draw_graph: the NOW/MAX card
    /// (the latest second and the window's highest, in the overview's
    /// colours), then the plot: full/half/zero rules, an auto-scaled
    /// full-scale label, the framed trace and window labels top right,
    /// and one column per second (or the highest second per pixel
    /// column when the window outgrows the plot) in the trace's colour
    /// over its tint.
    pub async fn draw_graph(
        &mut self,
        lcd: &mut Lcd,
        history: &settings_core::power_history::History,
    ) {
        use settings_core::power_history::GraphTrace;
        // Redraw only on a new second-average (or a view change) — the
        // ~600-fill plot at the 1 Hz sample rate, not every loop tick.
        let identity = (
            history.latest().map(|s| (s.mv, s.ma, s.mw)),
            self.graph_trace,
            self.graph_window,
            self.graph_focus,
        );
        if identity == self.graph_drawn {
            return;
        }
        self.graph_drawn = identity;
        let max = history.max(self.graph_window);
        // The NOW/MAX row (kws-x1's graph_row): "5.062/5.130V" pairs in
        // the overview's colours under a NOW/MAX label — NOW white,
        // /MAX magenta (the r222 3-decimal format).
        lcd.rounded_outline(4, 34, 315, 78, 5, WHITE).await;
        lcd.fill_window(12, 34, 12 + 7 * 6 + 2, 34, BLACK).await;
        text(lcd, 14, 31, b"NOW", 1, WHITE).await;
        text(lcd, 14 + 3 * 6, 31, b"/MAX", 1, MAGENTA).await;
        let pairs: [(Option<u32>, Option<u32>, &[u8], u16); 3] = [
            (
                history.latest().map(|s| u32::from(s.mv)),
                max.map(|s| u32::from(s.mv)),
                b"V",
                YELLOW,
            ),
            (
                history.latest().map(|s| u32::from(s.ma)),
                max.map(|s| u32::from(s.ma)),
                b"A",
                CYAN,
            ),
            (
                history.latest().map(|s| s.mw),
                max.map(|s| s.mw),
                b"W",
                GREEN,
            ),
        ];
        // r276: three FIXED slots (x 10, 112, 214). The old spread
        // placed each pair after the previous one's text width, so a
        // value growing or shrinking by a digit moved the next pairs and
        // left their old glyphs in the 6 px past the 12-cell pad.
        // r277: NOW and MAX are joined by "/" (they ran together:
        // "0.0590.060V"); a 24-byte line instead of Line12, whose 12
        // cells cut the pair, and 16-cell slots ("240.000/240.000W" is
        // the longest): 10..106, 112..208, 214..310, inside the card.
        for (i, (now, mx, unit, color)) in pairs.into_iter().enumerate() {
            let mut l = [0u8; 24];
            let mut n = 0;
            for (k, half) in [now, mx].into_iter().enumerate() {
                if k > 0 {
                    n = push_byte(&mut l, n, b'/');
                }
                match half {
                    Some(v) => n = fixed(&mut l, n, v, 3),
                    None => {
                        n = push_bytes(&mut l, n, b"--.---");
                    }
                }
            }
            n = push_byte(&mut l, n, unit[0]);
            field(lcd, 10 + i as u16 * 102, 52, &l[..n], 16, false, 1, color).await;
        }

        // The plot: y 84..204, x 4..315.
        let (top, bottom, left, right) = (84u16, 204u16, 4u16, 315u16);
        // r260: the mid rule is restored per column (plot_column clears
        // the plot above each point, rule included).
        for y in [top, bottom] {
            lcd.fill_window(left, y, right, y, RULE).await;
        }
        let (color, tint) = match self.graph_trace {
            GraphTrace::Power => (GREEN, 0x0941),    // kws-x1's WATTS_TINT
            GraphTrace::Voltage => (YELLOW, 0x2940), // VOLTS_TINT
            GraphTrace::Current => (CYAN, 0x0926),   // AMPS_TINT
        };
        let peak = max.map_or(0, |m| self.graph_trace.value(m));
        let scale = graph_scale(peak);
        // The scale label at the plot's top left, then the framed trace
        // and window labels top right — drawn before the trace so it
        // stays on top where they meet. r260: each label's box (letter
        // gaps included) is blanked first, and the columns below leave
        // these boxes alone, so the labels don't blink once a second.
        let label_y = top + 4;
        let mut label = [0u8; 24];
        let mut n = scale_label(&mut label, scale);
        n = push_bytes(&mut label, n, self.graph_trace.unit().as_bytes());
        label[n] = 0;
        // r276: the labels are drawn as padded opaque fields (no
        // fill_window + text: the fill only covered the NEW label's box,
        // so a shorter label left the old one's tail, and the fill blinked
        // the label once a second). The scale label pads to 6 cells; the
        // trace and window labels together always cover x 175..313: the
        // window label exactly, the trace label right-aligned in the rest
        // with the 2-cell gap as trailing blanks ("< VOLTAGE >" + gap +
        // "2 MIN" is the widest pair). The PlotLabels spans stay the
        // text's own boxes, so the columns repaint the blank padding.
        let sx = left + 2;
        field(lcd, sx, label_y, &label[..n], 6, false, 1, GRAY).await;
        let mut span = [0u8; 24];
        let focused_window = self.graph_focus == Some(GraphFocus::Window);
        let focused_trace = self.graph_focus == Some(GraphFocus::Trace);
        let wl = framed(&mut span, self.graph_window.label().as_bytes(), focused_window);
        let wx = right - 2 - wl as u16 * 6;
        field(lcd, wx, label_y, &span[..wl], wl, false, 1, if focused_window { CYAN } else { GRAY })
            .await;
        let tl = framed(&mut span, self.graph_trace.label().as_bytes(), focused_trace);
        let tx = wx - 12 - tl as u16 * 6;
        span[tl] = b' ';
        span[tl + 1] = b' ';
        let band = (23usize.saturating_sub(wl)).max(tl + 2);
        let bx = wx - band as u16 * 6;
        field(lcd, bx, label_y, &span[..tl + 2], band, true, 1, if focused_trace { color } else { GRAY })
            .await;
        let labels = PlotLabels {
            y0: label_y,
            y1: label_y + 6,
            spans: [
                (sx, sx + n as u16 * 6 - 1),
                (tx, tx + tl as u16 * 6 - 1),
                (wx, wx + wl as u16 * 6 - 1),
            ],
        };

        // One column per second, or the highest second per pixel column
        // when the window outgrows the plot (kws-x1's column fold).
        let seconds = self.graph_window.seconds();
        let columns = seconds.min((right - left + 1) as usize);
        let mut previous: Option<(u16, u16)> = None;
        let mut column: (usize, Option<u32>) = (0, None);
        for (second, sample) in history.recent(self.graph_window).enumerate() {
            let index = second * columns / seconds;
            if index != column.0 {
                self.plot_column(
                    lcd, column, columns, scale, top, bottom, left, right, color, tint,
                    &labels, &mut previous,
                )
                .await;
                column = (index, None);
                // r363: a button first; the next pass draws all of it.
                if buttons::pending() {
                    self.graph_drawn = (None, self.graph_trace, self.graph_window, self.graph_focus);
                    return;
                }
            }
            column.1 = column.1.max(sample.map(|s| self.graph_trace.value(s)));
        }
        self.plot_column(
            lcd, column, columns, scale, top, bottom, left, right, color, tint, &labels,
            &mut previous,
        )
        .await;
    }

    /// Plot column `index` of `columns` at `value` (none: a gap) against
    /// `scale`, as a line in `color` over a `tint` fill, joined to the
    /// `previous` column's point (kws-x1's plot_column). r260: the
    /// column is cleared above its point first (all of it for a gap),
    /// keeping out of the `labels` boxes, and the mid rule is put back
    /// there — the plot was never erased, so a trace/window change (or
    /// a falling value) left the old trace drawn under the new one.
    async fn plot_column(
        &mut self,
        lcd: &mut Lcd,
        (index, value): (usize, Option<u32>),
        columns: usize,
        scale: u32,
        top: u16,
        bottom: u16,
        left: u16,
        right: u16,
        color: u16,
        tint: u16,
        labels: &PlotLabels,
        previous: &mut Option<(u16, u16)>,
    ) {
        let width = (right - left + 1) as usize;
        let lx = left + (width * index / columns) as u16;
        let rx = left + (width * (index + 1) / columns) as u16;
        let x1 = rx.max(lx + 1) - 1;
        let mid = (top + bottom) / 2;
        // Clear down to the point (a gap: down to the bottom rule).
        let py = value.map(|value| {
            let rise = (u64::from(value) * u64::from(bottom - top) / u64::from(scale)) as u16;
            bottom - 1 - rise.min(bottom - top - 1)
        });
        let clear_to = py.unwrap_or(bottom);
        if clear_to > top + 1 {
            labels.clear(lcd, lx, x1, top + 1, clear_to - 1).await;
            if mid < clear_to {
                lcd.fill_window(lx, mid, x1, mid, RULE).await;
            }
        }
        let Some(py) = py else {
            *previous = None;
            return;
        };
        // r280: the tint stops above the bottom rule (it used to paint
        // over it, so under a trace the plot lost its bottom edge).
        lcd.fill_window(lx, py, x1, bottom - 1, tint).await;
        let point = ((lx + x1) / 2, py);
        let (px, py2) = previous.unwrap_or(point);
        lcd.line(px, py2, point.0, point.1, color).await;
        *previous = Some(point);
    }

    /// r226: the energy screen — kws-x1's draw_energy: the CHARGE /
    /// ENERGY / TIME totals in stacked cards. `save_ok` carries the
    /// journal's last checkpoint outcome (the note row below the cards;
    /// the interval comes from the applied setting). r242: two draw
    /// gates (see draw_power) — the card chrome is structural (the old
    /// every-tick full redraw strobed all three labels), the totals
    /// redraw live in place.
    pub async fn draw_energy(
        &mut self,
        lcd: &mut Lcd,
        totals: settings_core::energy::Totals,
        save_ok: bool,
    ) {
        use core::sync::atomic::Ordering;
        if self.energy_struct != 1 {
            card(lcd, 4, 34, 315, 90, b"CHARGE", CYAN).await;
            card(lcd, 4, 96, 315, 152, b"ENERGY", GREEN).await;
            card(lcd, 4, 158, 315, 214, b"TIME", WHITE).await;
            self.energy_struct = 1;
        }
        // Live, in place: the mAh (mWh) count IS the thousandths of an
        // Ah (Wh) — three decimals of it read directly in Ah (Wh),
        // kws-x1's fixed_u64(mAh, 3) trick.
        let cards: [(u64, &[u8], u16); 2] = [
            (totals.milliamp_hours(), b"Ah", CYAN),
            (totals.milliwatt_hours(), b"Wh", GREEN),
        ];
        for (i, (value, unit, color)) in cards.iter().enumerate() {
            let y0 = 34 + i as u16 * 62;
            let mut l = Line12::new();
            l.num_u32(*value as u32, 3);
            l.push(unit);
            l.pad();
            lcd.draw_text(12, y0 + 10, l.bytes(), 3, *color, BLACK).await;
        }
        // TIME: hours grow past 99 (kws-x1's duration format).
        let seconds = (totals.elapsed_ms / 1000) as u32;
        let mut l = Line12::new();
        l.num_u32(seconds / 3600, 0);
        l.push(b":");
        let two = |v: u32| [b'0' + (v / 10) as u8, b'0' + (v % 10) as u8];
        let mm = two(seconds / 60 % 60);
        let ss = two(seconds % 60);
        l.push(&mm);
        l.push(b":");
        l.push(&ss);
        l.pad();
        lcd.draw_text(12, 168, l.bytes(), 3, WHITE, BLACK).await;
        // The note: how the totals are kept (kws-x1's hint note).
        // r242: redraws ONLY on change — the r242b band erase turned the
        // every-tick redraw into an erase+draw cycle that flickered the
        // note (the user's follow-up); the identity is the memory index
        // plus the journal's save outcome.
        let idx = crate::settings::ENERGY_IDX.load(Ordering::Relaxed) as u16;
        if (idx, save_ok) != self.energy_note {
            self.energy_note = (idx, save_ok);
            let memory = settings_core::EnergyMemory::ALL
                .get(idx as usize)
                .copied()
                .unwrap_or(settings_core::EnergyMemory::Off);
            let mut note = [0u8; 24];
            match (memory, save_ok) {
                (settings_core::EnergyMemory::Off, _) => set(&mut note, b"RAM ONLY"),
                (_, false) => set(&mut note, b"SAVE FAIL"),
                (_, true) => {
                    let mut line = [0u8; 24];
                    set(&mut line, b"CHECKPOINT ");
                    let mut n = 11;
                    for &b in memory.label().as_bytes() {
                        if n < 23 {
                            n = push_byte(&mut line, n, b);
                        }
                    }
                    line[n] = 0;
                    note = line;
                }
            }
            // The note's width varies (RAM ONLY / CHECKPOINT …). r276: a
            // fixed 26-cell field (x 12..168, inside the old 8..170 erase
            // band) instead of the band erase + draw.
            field(lcd, 12, 220 - 16, &note, 26, false, 1, GRAY).await;
        }
    }

    /// r229: the PD PROFILES screen — kws-x1's draw_fixed: one row per
    /// advertised fixed PDO ("5.00V  3.000A  15W", the voltage in the
    /// overview's level colour), the contract in force badged ACTIVE,
    /// the previewed row framed while editing. Before any caps the page
    /// only shows the notice. Redraws on the state identity.
    pub async fn draw_profiles(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        let n = crate::pd_task::CAPS_N.load(Ordering::Relaxed);
        // r286: the stored-target boot opened this page in edit mode; the
        // preview moves to that voltage's row once the offer is known.
        if self.profiles_boot_mv != 0 && n > 0 {
            let mv = self.profiles_boot_mv;
            self.profiles_boot_mv = 0;
            if let Some(i) = (0..n).find(|&i| crate::pd_task::CAPS_MV[i].load(Ordering::Relaxed) == mv) {
                self.profiles_sel = i;
            }
        }
        let contract_mv = crate::pd_task::VIEW.selected_mv.load(Ordering::Relaxed);
        let contracted = crate::pd_task::VIEW.contract.load(Ordering::Relaxed);
        // r265: the running sniffer is part of the identity, so a page
        // drawn before the sniffer started switches to its notice.
        // r267: or waiting with Rd off (pd_task::sink_off).
        let sniffing = crate::pd_task::sink_off();
        let caps = (0..n).flat_map(|i| {
            [
                crate::pd_task::CAPS_MV[i].load(Ordering::Relaxed),
                crate::pd_task::CAPS_MA[i].load(Ordering::Relaxed),
            ]
        });
        let layout = if sniffing { 0x5044_0001 } else { fold(0x5044_0002, caps) };
        let mut rows = 0u32;
        for i in 0..n {
            let mv = crate::pd_task::CAPS_MV[i].load(Ordering::Relaxed);
            let mut bits = 0;
            if self.profiles_edit && self.profiles_sel == i {
                // The previewed row framed (kws-x1's editing frame); r310:
                // yellow (it only shows in edit mode), apart from the
                // green ACTIVE badge.
                bits |= ROW_FRAMED | ROW_EDITED;
            }
            if contracted && mv == contract_mv {
                bits |= ROW_ACTIVE;
            }
            rows |= bits << (i * 4);
        }
        // The edit flag has its own word: the hint row follows it.
        let keys = [layout, rows, u32::from(self.profiles_edit), 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        if sniffing {
            // r264: gated on the RUNNING sniffer, not the stored flag (a
            // saved PD PASS only applies at the next boot, and a sniffer
            // that could not start falls back to the sink).
            // kws-x1 HIDES the sink pages in passthrough (the meter never
            // negotiates); fnb58's flat screen list shows the notice.
            text(lcd, 35, 100, b"PASSTHROUGH: SINK OFF", 2, GRAY).await;
            let note = passthrough_note();
            text(lcd, 160 - note.len() as u16 * 3, 130, note, 1, GRAY).await;
            self.draw_hint(lcd).await;
            return;
        }
        if n == 0 {
            // kws-x1's notice(target, "NO PD CHARGER", ...).
            text(lcd, 92, 100, b"NO PD CHARGER", 2, GREEN).await;
            text(lcd, 100, 130, b"PLUG IN A PD SOURCE", 1, GRAY).await;
            self.draw_hint(lcd).await;
            return;
        }
        for i in 0..n {
            let mv = crate::pd_task::CAPS_MV[i].load(Ordering::Relaxed);
            let ma = crate::pd_task::CAPS_MA[i].load(Ordering::Relaxed);
            let y = 40 + i as u16 * 30;
            let old_row = old.map_or(0, |old| row_bits(old[1], i));
            target_row(lcd, y, old_row, row_bits(rows, i), YELLOW).await;
            if old.is_some() {
                // The offer is part of the layout: the numbers stand.
                continue;
            }
            // The voltage in the overview's level colour (kws-x1's
            // level_color), the amps and watts in gray.
            let mut l = Line12::new();
            // r303: volts with the decimal point ("9.00V"; it printed the
            // raw mV as "9000V"). Two decimals keep a 50 mV-step PDO such
            // as 14.5 V exact and "20.00V" clear of the amps column.
            l.num_u32(u32::from(mv) / 10, 2);
            l.push(b"V");
            l.pad();
            lcd.draw_text(12, y, l.bytes(), 2, level_color(mv), BLACK).await;
            let mut a = Line12::new();
            a.num_u32(u32::from(ma), 3);
            a.push(b"A");
            a.pad();
            lcd.draw_text(110, y, a.bytes(), 2, GRAY, BLACK).await;
            // 4 cells ("100W" at most, x 210..257): a 12-cell pad ran
            // past the panel's right edge and under the ACTIVE badge.
            let mut w = Line12::new();
            // r317: rounded, not truncated (9 V 2.22 A read 19W).
            w.num_u32((u32::from(mv) * u32::from(ma) + 500_000) / 1_000_000, 0);
            w.push(b"W");
            field(lcd, 210, y, w.bytes(), 4, false, 2, GRAY).await;
        }
        self.draw_hint(lcd).await;
    }


    /// r239: the REC screen — the offline recorder's state, counters
    /// and action menu. The state line is big and colored (green
    /// RUNNING, gray IDLE, yellow STOPPED, orange CLEARING/FULL); the
    /// samples / time / interval / used rows follow; the OK-gated menu
    /// (the r222 directive) draws its actions as outlined boxes with
    /// the cursor in yellow. Redraws on the state/count/menu identity.
    pub async fn draw_rec(&mut self, lcd: &mut Lcd) {
        use core::sync::atomic::Ordering;
        // r239c: TWO draw gates (the r230b/r194 flicker class — the old
        // single gate included the sample count, so every 1 s sample
        // forced a full-body fill and the screen strobed). STRUCTURAL
        // changes (state, menu, cursor, interval, flash use) redraw
        // everything; a live change (the sample count, the clear's
        // done counter) overdraws ONLY the value bands in place,
        // fixed-width Line12 pads as the eraser.
        let state = crate::rec::state();
        let count = crate::rec::count();
        let interval = crate::rec::interval();
        let items = crate::rec::menu(state);
        let sel = self.rec_sel.min(items.len().saturating_sub(1));
        let done = crate::rec::CLEAR_DONE.load(Ordering::Relaxed);
        let struct_ident = (
            state,
            count >= crate::rec::capacity(),
            self.rec_menu,
            self.rec_confirm,
            sel,
            interval,
            crate::rec::used_sectors() * 4,
        );
        let live_ident = (count, done);
        let struct_changed = struct_ident != self.rec_struct;
        let live_changed = live_ident != self.rec_live;
        if !struct_changed && !live_changed {
            return;
        }
        if struct_changed {
            self.rec_struct = struct_ident;
            self.rec_live = (u32::MAX, u16::MAX); // force the value redraw
            lcd.fill_window(0, 32, 319, 210, BLACK).await;
            // The state line; FULL overrides STOPPED (the log ran to the
            // area's end - the distinction matters for what to do next).
            let full = state == crate::rec::STOPPED
                && count >= crate::rec::capacity();
            // r239e: the confirm dialog replaces the state line.
            let (label, color): (&[u8], u16) = if self.rec_confirm {
                (b"CLEAR LOG?", ORANGE)
            } else {
            match (state, full) {
                (crate::rec::RUNNING, _) => (b"REC RUNNING", GREEN),
                (crate::rec::STOPPED, true) => (b"REC FULL", ORANGE),
                (crate::rec::STOPPED, _) => (b"REC STOPPED", YELLOW),
                (crate::rec::CLEARING, _) => (b"REC CLEARING", ORANGE),
                (crate::rec::MOVING, _) => (b"REC MOVING", ORANGE),
                (crate::rec::MOVE_FAILED, _) => (b"REC MOVE FAILED", ORANGE),
                _ => (b"REC IDLE", GRAY),
            }
            };
            let x = (320 - label.len() as u16 * 15) / 2;
            text(lcd, x, 44, label, 3, color).await;
            // The row labels (the values live-redraw beside them).
            lcd.draw_text(12, 92, b"SAMPLES", 2, GRAY, BLACK).await;
            lcd.draw_text(12, 122, b"TIME", 2, GRAY, BLACK).await;
            // INTERVAL (the LOG's while one exists; the setting's value
            // is what a fresh START would take) and the flash use.
            let shown = if state == crate::rec::NO_LOG {
                let idx = crate::settings::REC_IDX.load(Ordering::Relaxed);
                crate::settings::REC_INTERVALS.get(idx).copied().unwrap_or(1)
            } else {
                interval
            };
            // 24 cells: the longest line, "INT 60s  USED 16300K", is 20
            // (a 12-character Line12 cut the USED number off).
            let mut b = [0u8; 24];
            let mut n = 0;
            n = push_bytes(&mut b, n, b"INT ");
            n = crate::push_dec(&mut b, n, shown);
            n = push_bytes(&mut b, n, b"s  USED ");
            n = crate::push_dec(&mut b, n, crate::rec::used_sectors() * 4);
            n = push_bytes(&mut b, n, b"K");
            field(lcd, 12, 152, &b[..n], 24, false, 1, GRAY).await;
            // The action menu: outlined boxes, the cursor's in yellow.
            // r239e: the confirm dialog shows NO/YES instead.
            if self.rec_menu && state != crate::rec::CLEARING {
                let items: &[&[u8]] = if self.rec_confirm {
                    &[b"NO".as_slice(), b"YES".as_slice()]
                } else {
                    crate::rec::menu(state)
                };
                for (i, item) in items.iter().enumerate() {
                    let x0 = if items.len() == 1 {
                        85
                    } else {
                        8 + i as u16 * 158
                    };
                    let color = if i == sel { YELLOW } else { GRAY };
                    lcd.rounded_outline(x0, 170, x0 + 148, 206, 5, color)
                        .await;
                    let x = x0 + (148 - item.len() as u16 * 12) / 2;
                    lcd.draw_text(x, 180, item, 2, color, BLACK).await;
                }
            }
            self.draw_hint(lcd).await;
        }
        if live_changed {
            self.rec_live = live_ident;
            if matches!(state, crate::rec::CLEARING | crate::rec::MOVING) {
                // The clear's (r370: or the move's) progress, fixed x so growing digits leave
                // no residue (the pads erase).
                let mut l = Line12::new();
                l.num_u32(u32::from(done), 0);
                l.push(b"/");
                l.num_u32(
                    u32::from(crate::rec::CLEAR_TOTAL.load(Ordering::Relaxed)),
                    0,
                );
                l.push(b" SECT");
                l.pad();
                lcd.draw_text(110, 90, l.bytes(), 2, ORANGE, BLACK).await;
            } else {
                // The SAMPLES value (the label is structural).
                let mut l = Line12::new();
                l.num_u32(count, 0);
                l.pad();
                lcd.draw_text(108, 92, l.bytes(), 2, WHITE, BLACK).await;
                // TIME h:mm:ss (n x interval - pauses stretch nothing,
                // no samples are written while stopped). Hours grow to
                // 6 digits at full capacity; 12 cells cover it.
                let seconds = count.saturating_mul(interval);
                let mut l = Line12::new();
                l.num_u32(seconds / 3600, 0);
                l.push(b":");
                let m = (seconds / 60) % 60;
                if m < 10 {
                    l.push(b"0");
                }
                l.num_u32(m, 0);
                l.push(b":");
                let sec = seconds % 60;
                if sec < 10 {
                    l.push(b"0");
                }
                l.num_u32(sec, 0);
                l.pad();
                lcd.draw_text(108, 122, l.bytes(), 2, CYAN, BLACK).await;
            }
        }
    }

    /// r238: the CABLE screen — kws-x1's Detail::Cable page: the
    /// e-marker's readable summary, raw identity VDOs, the SVID set and
    /// the selected SVID's modes, maker info and both cable statuses,
    /// one section per view (their 8-row pages at scale 1 here, 30
    /// columns = 180 px). The browse mode flips sections; its OK asks
    /// for the SOP' read. Redraws when the published state tuple moves
    /// (the inspection's breadcrumb publishes each change the data).
    pub async fn draw_cable(&mut self, lcd: &mut Lcd) {
        if crate::pd_task::sink_off() {
            // r267: running OR waiting with Rd off.
            // r264: gated on the RUNNING sniffer, not the stored flag (a
            // saved PD PASS only applies at the next boot, and a sniffer
            // that could not start falls back to the sink).
            // kws-x1 HIDES the sink pages in passthrough (the meter never
            // negotiates; the r233 profiles notice).
            if !self.cable_notice {
                self.cable_notice = true;
                self.cable_ident = None;
                lcd.fill_window(0, 32, 319, 210, BLACK).await;
                text(lcd, 35, 100, b"PASSTHROUGH: SINK OFF", 2, GRAY).await;
                let note = passthrough_note();
                text(lcd, 160 - note.len() as u16 * 3, 130, note, 1, GRAY).await;
                self.draw_hint(lcd).await;
            }
            return;
        }
        // r267: a wait that ended in the sink fallback drops the notice.
        if self.cable_notice {
            self.cable_notice = false;
            self.cable_ident = None;
        }
        let data = crate::pd_task::CABLE.lock(|cell| *cell.borrow());
        let sections = crate::cable_page::sections(&data).max(1);
        let page = if self.cable_browse {
            u32::from(self.cable_page).min(sections - 1)
        } else {
            0
        };
        let svid = crate::pd_task::cable_cursor_svid();
        let ident = (data, self.cable_browse, page, svid);
        if self.cable_ident == Some(ident) {
            return;
        }
        self.cable_ident = Some(ident);
        lcd.fill_window(0, 32, 319, 210, BLACK).await;
        if self.cable_browse {
            // The editing frame (the profiles selector's yellow outline).
            lcd.rounded_outline(2, 34, 317, 168, 5, YELLOW).await;
        }
        let rows = crate::cable_page::lines(
            &data,
            page,
            svid,
            &crate::pd_task::CABLE_SVID_STORE,
        );
        for (i, row) in rows.iter().enumerate() {
            let color = if i == 0 { GREEN } else { WHITE };
            // The heading in the screen's accent; 17 px rows like the
            // sniff list.
            lcd.draw_text(10, 40 + i as u16 * 17, row, 1, color, BLACK)
                .await;
        }
        // The section position, kws-x1's page dots as a count.
        let mut l = Line12::new();
        // r271: counted over the sections with something on them (blank
        // reserved continuations are skipped by the page flip).
        let (shown, count) =
            crate::cable_page::position(&data, page, &crate::pd_task::CABLE_SVID_STORE);
        l.num_u32(shown, 0);
        l.push(b"/");
        l.num_u32(count, 0);
        let x = 300 - l.len as u16 * 6;
        lcd.draw_text(x, 190, l.bytes(), 1, GRAY, BLACK).await;
        self.draw_hint(lcd).await;
    }

    /// r349: scroll the sniffer's messages by one row (1 = newer).
    pub fn sniff_step(&mut self, dir: i16) {
        self.sniff_top = self.sniff_top.map(|top| {
            crate::pd_task::SNIFF_HISTORY
                .lock(|history| history.borrow().step(top, i32::from(dir)))
        });
    }

    /// r233: the PD SNIFF screen — kws-x1's PD Sniff: the head line
    /// (the CC pin, the charger's Rp advertisement and the message
    /// count) and the heard messages, oldest first, via the vendored
    /// describe(). Without the passthrough setting: the notice.
    /// Redraws on the published message count. r349: while scrolling, the rows
    /// stay on the chosen messages and are drawn over in place. r350: the live
    /// list too, at most every [`SNIFF_REDRAW_MS`] (PD messages come in bursts).
    pub async fn draw_sniff(&mut self, lcd: &mut Lcd, now_ms: u32) {
        use core::sync::atomic::Ordering;
        // One consistent copy; the lock is not held across the draw (r268).
        let view = crate::pd_task::SNIFF_HISTORY
            .lock(|history| history.borrow().view(self.sniff_top));
        // The device left, or another one's log began.
        if !crate::pd_task::SNIFFING.load(Ordering::Relaxed) || view.log != self.sniff_log {
            self.sniff_top = None;
        }
        if !crate::pd_task::SNIFFING.load(Ordering::Relaxed) {
            // The notice is static: draw it once (the r230b flicker
            // class — an ungated redraw per tick strobes the screen).
            // r264: gated on the running sniffer; the notice tags sit
            // above the message tags so a sniffer that starts
            // while this screen is up still redraws. Stored ON but not
            // running: a pending reboot or the sink fallback (no
            // downstream device at boot, or BACK held).
            let stored = crate::settings::passthrough();
            // r267: waiting for a source/device with Rd off (NOTICE + 2/3).
            let waiting = crate::pd_task::SNIFF_WAITING.load(Ordering::Relaxed);
            // r319: the boot listener switches over by itself (NOTICE + 1).
            let auto = waiting == 0
                && crate::pd_task::LISTENING.load(Ordering::Relaxed);
            // r323: the device's plug is the other way round (NOTICE).
            let flip = auto && crate::pd_task::FLIP_PLUG.load(Ordering::Relaxed);
            let tag = match waiting {
                0 if flip => NOTICE,
                0 if auto => NOTICE + 1,
                0 if stored => NOTICE + 4,
                0 => NOTICE + 5,
                crate::pd_task::WAIT_NO_SOURCE => NOTICE + 3,
                _ => NOTICE + 2,
            };
            if self.sniff_drawn != (tag, None) {
                self.sniff_drawn = (tag, None);
                lcd.fill_window(0, 32, 319, 210, BLACK).await;
                if waiting == crate::pd_task::WAIT_NO_SOURCE {
                    text(lcd, 60, 92, b"SNIFF WAIT SOURCE", 2, YELLOW).await;
                    text(lcd, 76, 122, b"RD OFF - PLUG CHARGER", 1, GRAY).await;
                } else if waiting != 0 {
                    text(lcd, 60, 92, b"SNIFF WAIT DEVICE", 2, YELLOW).await;
                    text(lcd, 76, 122, b"RD OFF - PLUG DEVICE", 1, GRAY).await;
                    text(lcd, 40, 142, FLIP_TIP, 1, GRAY).await;
                } else if flip {
                    text(lcd, 100, 92, b"FLIP PLUG", 2, YELLOW).await;
                    text(lcd, 76, 122, b"NO PD THIS WAY ROUND", 1, GRAY).await;
                } else if auto {
                    text(lcd, 52, 92, b"WAITING FOR DEVICE", 2, GRAY).await;
                    text(lcd, 76, 122, b"AUTO: CHARGER + DEVICE", 1, GRAY).await;
                    text(lcd, 40, 142, FLIP_TIP, 1, GRAY).await;
                } else if stored {
                    text(lcd, 84, 92, b"SNIFFER IDLE", 2, GRAY).await;
                    text(lcd, 76, 122, b"REBOOT: CHARGER+DEVICE", 1, GRAY).await;
                } else {
                    text(lcd, 84, 92, b"PASSTHROUGH OFF", 2, GRAY).await;
                    text(lcd, 79, 122, b"SETTINGS: PD PASSTHROUGH ON", 1, GRAY).await;
                }
                self.draw_hint(lcd).await;
            }
            return;
        }
        // The log ended under a scrolled view: show the newest instead.
        let view = if self.sniff_top.is_none() {
            crate::pd_task::SNIFF_HISTORY.lock(|history| history.borrow().view(None))
        } else {
            view
        };
        let m = view.messages;
        // r265: a sniffer that stopped on an error keeps its log but says
        // so (its bit in the tag: still below the notice tags). r349: up to
        // r348 the count stopped at 999, and the list with it.
        let stopped = crate::pd_task::SNIFF_STOPPED.load(Ordering::Relaxed);
        let tag = m.min(STOPPED - 1) | if stopped { STOPPED } else { 0 };
        // Its oldest messages may have fallen out: the view has moved.
        self.sniff_top = self.sniff_top.map(|_| view.top);
        let drawn = (tag, self.sniff_top);
        if drawn == self.sniff_drawn {
            return;
        }
        // Every line is padded, so a list is drawn over the one already there
        // (r350: live too; the clear at every message made it flicker).
        let list_there = self.sniff_drawn.0 < NOTICE && self.sniff_drawn.0 & !STOPPED != 0;
        // The next pass shows what a held-back one did not. Buttons do not wait.
        if list_there
            && m != 0
            && self.sniff_drawn.1.is_none()
            && self.sniff_top.is_none()
            && now_ms.wrapping_sub(self.sniff_at) < SNIFF_REDRAW_MS
        {
            return;
        }
        self.sniff_at = now_ms;
        self.sniff_drawn = drawn;
        if m == 0 || !list_there {
            lcd.fill_window(0, 32, 319, 210, BLACK).await;
        }
        // The head: "SNIFF CC1 RP3.0A M:9" (kws-x1's SNIFF line).
        // r268: the published head/rows are 24 bytes and a full one has
        // no NUL — the old 24-byte copy then wrote h[24] / buf[24] (a
        // bounds PANIC: the freeze whenever a 24-char row such as "SNK
        // RQ1 FIX 15.00V 3.00A" arrived, i.e. a >= 10 V request). field()
        // takes up to 32 (text() would cut the 24th character).
        let head = *crate::pd_task::SNIFF_HEAD.lock().await;
        field(lcd, 8, 38, &head, 24, false, 2, CYAN).await;
        // "PASSTHROUGH RX ONLY NO TX NO GOODCRC" (kws-x1's notices), and
        // the waiting state while no message has arrived (kws-x1's
        // "WAITING FOR PD TRAFFIC" — a source only transmits to a sink's
        // Rd, so without a device sharing the CC line there is nothing
        // to hear).
        if self.sniff_top.is_some() {
            // r349: which messages are on view, e.g. "12-18/27".
            let mut l = [0u8; 32];
            let n = crate::push_dec(&mut l, 0, view.top + 1);
            let n = crate::console::push_byte(&mut l, n, b'-');
            let n = crate::push_dec(&mut l, n, view.top + view.rows.len() as u32);
            let n = crate::console::push_byte(&mut l, n, b'/');
            let n = crate::push_dec(&mut l, n, m);
            field(lcd, 8, 62, &l[..n], 32, false, 1, YELLOW).await;
        } else if stopped {
            field(lcd, 8, 62, b"SNIFFER STOPPED - REBOOT", 32, false, 1, ORANGE).await;
        } else {
            field(lcd, 8, 62, b"RX ONLY - NO TX NO CRC", 32, false, 1, GRAY).await;
        }
        if m == 0 && !stopped {
            text(lcd, 84, 92, b"WAITING FOR PD", 2, GRAY).await;
            text(lcd, 68, 122, b"TRAFFIC", 2, GRAY).await;
        }
        // The messages, oldest first.
        for (i, row) in view.rows.iter().enumerate() {
            field(lcd, 8, 86 + i as u16 * 17, row, 24, false, 1, WHITE).await;
        }
        self.draw_hint(lcd).await;
    }

    /// r224: the overview screen — kws-x1's draw_meter ported onto the
    /// 320x240 panel: the VOLTAGE/CURRENT cards on top, the POWER and
    /// MAX (session peaks) cards below, the PROTOCOL strip at the
    /// bottom, all as rounded outlined cards with notched labels. The
    /// metrics keep the r222 three-decimal V/A/W format. r242: two draw
    /// gates (the r230b class) — the card chrome is STRUCTURAL (once
    /// per entry, or when the strip's badge color changes; the old full
    /// redraw at the meter cadence repainted every card's top edge
    /// colored over the label's glyph row, then the notch black-bit it,
    /// then the text restored it — the labels strobed and the line
    /// showed through), the values stay live in place. r278: VOLTAGE
    /// and CURRENT full width at scale 5 with their peaks beside them,
    /// POWER compact (scale 3) next to the D+/D- taps (the LINES screen
    /// is gone), no MAX card.
    pub async fn draw_power(&mut self, lcd: &mut Lcd, mv: u32, ua: i32, mw: i32) {
        use core::sync::atomic::Ordering;
        let (badge, color) = protocol_badge();
        if self.power_struct != color {
            // r278: VOLTAGE and CURRENT get a full-width card each (the
            // value at scale 5, its session peak at the right), POWER
            // shrinks to a scale 3 card beside the D+/D- card (the LINES
            // screen's readout, moved here), the PROTOCOL strip below.
            card(lcd, 4, OV_V_Y, 315, OV_V_Y + 44, b"VOLTAGE", YELLOW).await;
            card(lcd, 4, OV_I_Y, 315, OV_I_Y + 44, b"CURRENT", CYAN).await;
            card(lcd, 4, OV_P_Y, 174, OV_P_Y + 48, b"POWER", GREEN).await;
            // r279: the D+/D- card without a label (its rows name it).
            lcd.rounded_outline(182, OV_P_Y, 315, OV_P_Y + 48, 5, WHITE).await;
            card(lcd, 4, OV_S_Y, 315, OV_S_Y + 22, b"PROTOCOL", color).await;
            // The static captions: MAX beside each peak, the D+/D- row
            // names (r279: centred in the unlabelled card, 8 px margins).
            // The POWER card's MAX moves with its value (below).
            text(lcd, OV_PEAK_X, OV_V_Y + 9, b"MAX", 1, MAGENTA).await;
            text(lcd, OV_PEAK_X, OV_I_Y + 9, b"MAX", 1, MAGENTA).await;
            text(lcd, 192, OV_P_Y + 8, b"D+", 2, YELLOW).await;
            text(lcd, 192, OV_P_Y + 26, b"D-", 2, CYAN).await;
            self.power_struct = color;
            self.power_badge = None;
            self.power_x = 0;
            self.power_cells = PowerCells::default();
        }
        let peak_mv = crate::qc_task::PEAK_MV.load(Ordering::Relaxed);
        let peak_ua = crate::qc_task::PEAK_UA.load(Ordering::Relaxed);
        let peak_mw = crate::qc_task::PEAK_MW.load(Ordering::Relaxed);
        let dp = u32::from(crate::qc_task::DP_MV.load(Ordering::Relaxed));
        let dm = u32::from(crate::qc_task::DM_MV.load(Ordering::Relaxed));
        let shown = &mut self.power_cells;
        // Live, in place: every value is right-aligned in cells for
        // its widest reading, so the decimal point never moves, and only the
        // characters that changed are drawn (r366, live()). Widths: "48.000V"
        // / "12.000A" 7 cells, "336.000W" 8, "3.300V" 6.
        // The voltage: scale 5, x 12..222 (7 x 30 px).
        live(lcd, 12, OV_V_Y + 7, reading(mv, b"V").bytes(), &mut shown.volts, true, 5, YELLOW).await;
        // The meter works in either direction, so the current is shown
        // as a magnitude (kws-x1's note); the arrow in the PROTOCOL strip
        // gives the direction (below).
        live(lcd, 12, OV_I_Y + 7, reading(ua.unsigned_abs(), b"A").bytes(), &mut shown.amps, true, 5, CYAN).await;
        // The peaks: scale 2, x 226..310 (7 x 12 px), under their MAX.
        live(lcd, OV_PEAK_X, OV_V_Y + 21, reading(peak_mv, b"V").bytes(), &mut shown.peak_volts, true, 2, YELLOW).await;
        live(lcd, OV_PEAK_X, OV_I_Y + 21, reading(peak_ua, b"A").bytes(), &mut shown.peak_amps, true, 2, CYAN).await;
        // r279: the power LEFT-aligned at the voltage's first digit — the
        // voltage is right-aligned in 7 x 30 px cells from x 12, so its
        // first digit sits at x 42 below 10 V ("5.000V") and at x 12 from
        // 10 V ("20.000V"). Scale 3 (18 px cells): 7 cells from x 42
        // (..168) or 8 from x 12 (..156), both inside the card (..174);
        // an 8-character power ("100.000W") always starts at x 12. The
        // MAX caption + the peak (scale 1) start at the same x on the row
        // below. A change of x (the two grids don't overlap cell for
        // cell) blanks the value band once first; otherwise the cells
        // are redrawn in place.
        let pw = reading(mw.unsigned_abs(), b"W");
        let px = if mv >= 10_000 || pw.bytes().len() > 7 {
            12
        } else {
            42
        };
        if self.power_x != px {
            lcd.fill_window(8, OV_P_Y + 10, 170, OV_P_Y + 44, BLACK).await;
            text(lcd, px, OV_P_Y + 35, b"MAX", 1, MAGENTA).await;
            shown.watts = Default::default();
            shown.peak_watts = Default::default();
            self.power_x = px;
        }
        let cells = if px == 12 { 8 } else { 7 };
        live(lcd, px, OV_P_Y + 10, pw.bytes(), &mut shown.watts[..cells], false, 3, GREEN).await;
        live(lcd, px + 24, OV_P_Y + 35, reading(peak_mw, b"W").bytes(), &mut shown.peak_watts, false, 1, GREEN).await;
        // The D+/D- taps (the QC task's 20 Hz reads): scale 2, x 226..298.
        live(lcd, 226, OV_P_Y + 8, reading(dp, b"V").bytes(), &mut shown.dp, true, 2, YELLOW).await;
        live(lcd, 226, OV_P_Y + 26, reading(dm, b"V").bytes(), &mut shown.dm, true, 2, CYAN).await;
        // The badge text + the heartbeat square (kws-x1's STRIP_DOT).
        // r275: redrawn only when the badge (text or color) changes, as a
        // 23-cell field (x 12..150, inside the strip): the r242 erase +
        // text on every meter sample flickered.
        if self.power_badge != Some((badge, color)) {
            field(lcd, 12, OV_S_Y + 8, &badge, 23, false, 1, color).await;
            lcd.rounded_fill(300, OV_S_Y + 7, 308, OV_S_Y + 15, 2, color).await;
            self.power_badge = Some((badge, color));
        }
        // r341: which way the current flows, from the number printed above
        // (no arrow at "0.000A"). r342: in the strip.
        let arrow = settings_core::flow::arrow(ua, self.rotated);
        self.draw_flow(lcd, arrow.map(|a| (a, self.flow_step))).await;
    }

    /// r342: the arrow's columns that differ from the last drawn ones, each
    /// written once with its final colours (it cannot blink).
    async fn draw_flow(&mut self, lcd: &mut Lcd, flow: Flow) {
        for i in 0..OV_FLOW_W {
            let column = flow_column(flow, i);
            if self.flow_drawn.is_none_or(|old| flow_column(old, i) != column) {
                lcd.write_column(OV_FLOW_X + i, OV_S_Y + 11 - OV_FLOW_H / 2, &column).await;
            }
        }
        self.flow_drawn = Some(flow);
    }

    /// r342: the glint by the clock: main.rs calls it every pass while the
    /// overview is up. Draws only when the step changes, and only an arrow
    /// that draw_power put there.
    pub async fn animate_flow(&mut self, lcd: &mut Lcd, now_ms: u32) {
        self.flow_step = (now_ms / FLOW_STEP_MS % FLOW_STEPS) as u8;
        if let Some(Some((arrow, step))) = self.flow_drawn
            && step != self.flow_step
        {
            self.draw_flow(lcd, Some((arrow, self.flow_step))).await;
        }
    }

    /// PD screen: the engine view (vendored fusb302-pd session). Redrawn
    /// only when a tracked value changes.
    /// r235: the PPS screen — kws-x1's draw_pps: the PPS RANGE card
    /// (each advertised APDO "3.300-11.000V 3.000A"), the SET VOLTAGE
    /// and CURRENT LIMIT boxes (framed while LEFT/RIGHT adjust them:
    /// ±20 mV / ±50 mA per press, ±100 / ±250 held — clamped to the
    /// range and the 1 A PPS minimum), and the OUTPUT row (the
    /// established contract vs the set level). OK walks
    /// None → volts → amps → request. Before any caps with a PPS APDO:
    /// the NO PPS notice (fixed profiles live on PD PROFILES).
    /// r261: the TRIGGER picker - one row per protocol, its name and what
    /// the charger is known to offer (OFFERED / NONE for the PD kinds once
    /// caps are seen; D+/D- protocols can only be found by trying) and
    /// ACTIVE on the protocol holding the output. The highlighted row is
    /// framed in yellow while the cursor is open, the remembered row
    /// marked in gray otherwise.
    pub async fn draw_trigger(&mut self, lcd: &mut Lcd) {
        if self.locked {
            return;
        }
        let facts = trigger_facts();
        // One word per row: its status, the cursor on it, the picker open.
        let mut keys: PageKeys = [0; 12];
        keys[0] = 0x5452_0001;
        for (row, protocol) in Protocol::ALL.into_iter().enumerate() {
            let selected = protocol == self.trig_sel;
            keys[1 + row] = trigger_core::menu::status(protocol, &facts) as u32
                | u32::from(selected) << 8
                | u32::from(selected && self.trig_pick) << 9;
        }
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        for (row, protocol) in Protocol::ALL.into_iter().enumerate() {
            if old.is_some_and(|old| old[1 + row] == keys[1 + row]) {
                continue;
            }
            // r269: eight rows (FCP, SCP joined) in the 34..210 band.
            // r314: nine with UFCS - 19 px pitch, 18 px outlines around
            // the 16 px scale-2 text.
            let y0 = 34 + row as u16 * 19;
            let selected = protocol == self.trig_sel;
            let status = trigger_core::menu::status(protocol, &facts);
            let accent = if selected && self.trig_pick {
                YELLOW
            } else if status == Status::Active {
                GREEN
            } else {
                RULE
            };
            lcd.rounded_outline(4, y0, 315, y0 + 18, 5, accent).await;
            let name_color = if selected && self.trig_pick {
                YELLOW
            } else if selected {
                WHITE
            } else {
                GRAY
            };
            let mut name = [0u8; 24];
            let mut n = 0;
            for &c in if selected { &b"> "[..] } else { &b"  "[..] } {
                n = push_byte(&mut name, n, c);
            }
            n = push_bytes(&mut name, n, protocol.label());
            text(lcd, 10, y0 + 2, &name[..n], 2, name_color).await;
            let color = match status {
                Status::Active => GREEN,
                Status::Offered => CYAN,
                _ => GRAY,
            };
            // 7 cells: the longest status, "OFFERED".
            field(lcd, 307 - 7 * 12, y0 + 2, status.label(), 7, true, 2, color).await;
        }
        self.draw_hint(lcd).await;
    }

    /// r367: the DETECTION screen: one row per protocol, the three PD ones
    /// from the charger's offer, the others from the last run, and a status
    /// line. Every field is drawn in place when it changes.
    pub async fn draw_detect(&mut self, lcd: &mut Lcd) {
        use core::sync::atomic::Ordering::Relaxed;
        use trigger_core::detect::{self, PROBES, Probe, Text, Tone};
        if self.locked {
            return;
        }
        let report = crate::qc_task::detect::report();
        const PD: usize = 3;
        const ROWS: usize = PD + PROBES + 2;
        let mut rows = [(&b""[..], Text::new(), Tone::No); ROWS];
        let facts = trigger_facts();
        rows[0].0 = b"PD";
        rows[1].0 = b"PD PPS";
        rows[2].0 = b"PD AVS";
        for row in &mut rows[..PD] {
            row.1.push(if facts.caps_seen { b"NO" } else { b"NO OFFER" });
        }
        if facts.fixed_n > 0 {
            let n = facts.fixed_n.min(crate::pd_task::CAPS_MV.len());
            let profile = |i: usize| {
                (crate::pd_task::CAPS_MV[i].load(Relaxed), crate::pd_task::CAPS_MA[i].load(Relaxed))
            };
            rows[0].1 = detect::fixed_text((0..n).map(profile));
            rows[0].2 = Tone::Yes;
        }
        let n = facts.pps_n.min(crate::pd_task::PPS_OBJ.len());
        if n > 0 {
            let over = |slots: &[core::sync::atomic::AtomicU16; 4], low: bool| {
                let values = slots[..n].iter().map(|slot| u32::from(slot.load(Relaxed)) / 100);
                if low { values.min() } else { values.max() }.unwrap_or(0)
            };
            rows[1].1 = Text::new();
            rows[1].1.range(
                over(&crate::pd_task::PPS_MIN_MV, true),
                over(&crate::pd_task::PPS_MAX_MV, false),
                over(&crate::pd_task::PPS_MAX_MA, false),
            );
            rows[1].2 = Tone::Yes;
        }
        let (ranges, n) = avs_ranges();
        if n > 0 {
            let ranges = &ranges[..n];
            let low = ranges.iter().map(|r| r.min_mv).min().unwrap_or(0);
            let high = ranges.iter().map(|r| r.max_mv).max().unwrap_or(0);
            let ma = ranges.iter().map(|r| r.ma_15v.max(r.ma_20v)).max().unwrap_or(0);
            rows[2].1 = Text::new();
            rows[2].1.range(
                u32::from(low) / 100,
                u32::from(high) / 100,
                u32::from(ma) / 100,
            );
            rows[2].2 = Tone::Yes;
        }
        for (probe, row) in Probe::ALL.into_iter().zip(&mut rows[PD..]) {
            let (text, tone) = detect::text(probe, report.verdicts[probe.index()]);
            *row = (probe.label(), text, tone);
        }
        let (value, tone) = detect::apple_text(report.apple, report.idle_mv.is_some());
        rows[ROWS - 1] = (b"APPLE", value, tone);
        let (value, tone) = detect::dcp_text(report.dcp);
        rows[ROWS - 2] = (b"DCP", value, tone);
        // The status line.
        let mut status = Text::new();
        let tone = if self.detect_ask {
            status.push(b"20V ON THE OUTPUT, OK?");
            Tone::Busy
        } else if report.resumes_in != 0 {
            status.push(b"RESTARTED, GOES ON IN ");
            status.dec(report.resumes_in.into());
            status.push(b"S");
            Tone::Warn
        } else if report.running {
            status.push(b"TEST ");
            status.dec(report.step as u32 + 1);
            status.push(b"/");
            status.dec(PROBES as u32);
            status.push(b" ");
            status.push(Probe::ALL[report.step].label());
            Tone::Busy
        } else {
            let (text, tone) = detect::end_text(report.end);
            status.push(text);
            tone
        };
        let color = |tone| match tone {
            Tone::Yes => GREEN,
            Tone::No => GRAY,
            Tone::Busy => YELLOW,
            Tone::Warn => ORANGE,
        };
        let key = |text: &Text, tone: Tone| {
            fold(1 + tone as u32, text.bytes().iter().map(|&b| u16::from(b)))
        };
        let mut keys: PageKeys = [0; 12];
        keys[0] = 0x4445_0003;
        // DCP and APPLE, the last two rows, share a word.
        let word = |row: usize| 1 + row.min(ROWS - 2);
        for (i, row) in rows.iter().enumerate() {
            keys[word(i)] = keys[word(i)].rotate_left(5) ^ key(&row.1, row.2);
        }
        const STATUS: usize = ROWS;
        // The hint follows these two, in the status word's top bits.
        const HINT: u32 = 3 << 30;
        keys[STATUS] = key(&status, tone) & !HINT
            | u32::from(self.detect_ask) << 30
            | u32::from(report.running) << 31;
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);
        for (i, (label, value, tone)) in rows.iter().enumerate() {
            let y = 32 + i as u16 * 16;
            if old.is_none() {
                text(lcd, 8, y, label, 2, WHITE).await;
            }
            if changed(word(i)) {
                // 18 cells beside the 6 of the longest label.
                field(lcd, 312 - 18 * 12, y, value.bytes(), 18, true, 2, color(*tone)).await;
            }
        }
        let differs = |mask: u32| old.is_none_or(|old| (old[STATUS] ^ keys[STATUS]) & mask != 0);
        if differs(!HINT) {
            field(lcd, 8, 208, status.bytes(), 25, false, 2, color(tone)).await;
        }
        if differs(HINT) {
            self.draw_hint(lcd).await;
        }
    }

    /// r261: the AVS page (kws-x1's draw_avs in this firmware's PPS page
    /// layout): the advertised SPR AVS ranges with their two currents, the
    /// SET VOLTAGE editor with the current the request will ask for, and
    /// the OUTPUT row (ACTIVE when an AVS contract holds the set voltage).
    /// r315: bench-verified on an AVS charger (VBUS follows 9-20 V in
    /// 100 mV steps), so the page no longer carries the UNTESTED note.
    pub async fn draw_avs(&mut self, lcd: &mut Lcd, view: &View) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        let (ranges, n) = avs_ranges();
        let ranges = &ranges[..n];
        let sel_mv = view.selected_mv.load(Ordering::Relaxed);
        let sel_ma = view.selected_ma.load(Ordering::Relaxed);
        let contracted =
            view.phase.load(Ordering::Relaxed) == 11 || view.contract.load(Ordering::Relaxed);
        let kind = crate::pd_task::CONTRACT_KIND.load(Ordering::Relaxed);
        let declined = crate::pd_task::REQUEST_DECLINED.load(Ordering::Relaxed);
        // r313: the bench AVS charger Accepts AVS 9-15 V and keeps VBUS at
        // 15 V: an AVS contract whose measured VBUS is off by more than
        // 0.5 V names the measured voltage instead of ACTIVE (0 = none;
        // 100 mV resolution, so the page redraws only on a real change).
        let vbus = crate::qc_task::VBUS_MV.load(Ordering::Relaxed);
        let off_by = if contracted && kind == 2 && sel_mv != 0 {
            vbus.abs_diff(sel_mv) > 500
        } else {
            false
        };
        let shown_vbus = if off_by { (vbus.saturating_add(50) / 100).max(1) } else { 0 };
        // The OUTPUT row: the established contract, ACTIVE when it is an
        // AVS contract at the set voltage.
        let applied = contracted && kind == 2 && sel_mv == self.avs_mv;
        let layout = fold(
            0x5044_0003,
            ranges.iter().flat_map(|r| [r.min_mv, r.max_mv, r.ma_15v, r.ma_20v]),
        );
        let keys = [
            layout,
            u32::from(self.avs_mv) | u32::from(self.avs_focus) << 16,
            u32::from(sel_mv) | u32::from(sel_ma) << 16,
            u32::from(applied)
                | u32::from(contracted) << 1
                | u32::from(declined) << 2
                | u32::from(shown_vbus) << 8,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);
        if n == 0 {
            text(lcd, 124, 100, b"NO AVS", 2, CYAN).await;
            text(lcd, 56, 130, b"CHARGER OFFERS NO AVS", 1, GRAY).await;
            self.draw_hint(lcd).await;
            return;
        }
        if old.is_none() {
            // The ranges card, one row per SPR AVS APDO:
            // "9.0-20.0V 3.00A/2.25A" (the 9-15 V and 15-20 V currents).
            card(lcd, 4, 34, 315, 34 + 20 + n as u16 * 14, b"AVS RANGE", CYAN).await;
            for (k, range) in ranges.iter().enumerate() {
                let mut b = [0u8; 24];
                let mut m = fixed(&mut b, 0, u32::from(range.min_mv) / 100, 1);
                m = push_byte(&mut b, m, b'-');
                m = fixed(&mut b, m, u32::from(range.max_mv) / 100, 1);
                m = push_bytes(&mut b, m, b"V ");
                m = fixed(&mut b, m, u32::from(range.ma_15v) / 10, 2);
                m = push_byte(&mut b, m, b'A');
                if range.ma_20v != 0 {
                    m = push_byte(&mut b, m, b'/');
                    m = fixed(&mut b, m, u32::from(range.ma_20v) / 10, 2);
                    m = push_byte(&mut b, m, b'A');
                }
                text(lcd, 305 - m as u16 * 6, 44 + k as u16 * 14, &b[..m], 1, CYAN).await;
            }
        }
        let top = 74 + n as u16 * 14;
        if changed(1) {
            // The SET VOLTAGE editor (yellow while focused) with the
            // current an AVS Request at that voltage asks for.
            let color = edit_color(self.avs_focus, CYAN);
            if old.is_none_or(|old| old[1] >> 16 != keys[1] >> 16) {
                card(lcd, 4, top, 315, top + 66, b"SET VOLTAGE", color).await;
            }
            value_text(lcd, 12, top + 14, u32::from(self.avs_mv), 2, b"V", color, 7).await;
            let mut b = [0u8; 24];
            let mut m = 0;
            if let Some(range) = trigger_core::avs::range_for(self.avs_mv, ranges) {
                m = push_bytes(&mut b, m, b"REQ ");
                m = fixed(&mut b, m, u32::from(range.request_ma(self.avs_mv)), 3);
                m = push_byte(&mut b, m, b'A');
            }
            field(lcd, 12, top + 44, &b[..m], 11, false, 1, GRAY).await;
        }
        if changed(2) || changed(3) {
            draw_output(lcd, top + 78, sel_mv, sel_ma, applied).await;
            let mut sb = [0u8; 16];
            let state: &[u8] = if declined && !applied {
                // r313: the Source refused the last request (Reject/Wait);
                // the contract in force is unchanged (the OUTPUT row).
                b"REFUSED"
            } else if applied && shown_vbus != 0 {
                // r313: Accepted, but VBUS is not the requested AVS voltage.
                let mut m = push_bytes(&mut sb, 0, b"VBUS ");
                m = fixed(&mut sb, m, u32::from(shown_vbus), 1);
                m = push_byte(&mut sb, m, b'V');
                &sb[..m]
            } else if applied {
                b"ACTIVE"
            } else if contracted {
                b"NOT APPLIED"
            } else {
                b"NO CONTRACT"
            };
            let good = applied && shown_vbus == 0 && !declined;
            let color = if good { GREEN } else { ORANGE };
            field(lcd, 313 - 11 * 6, top + 78, state, 11, true, 1, color).await;
        }
        self.draw_hint(lcd).await;
    }

    pub async fn draw_pd(&mut self, lcd: &mut Lcd, view: &View) {
        if self.locked {
            return;
        }
        use core::sync::atomic::Ordering;
        let n = crate::pd_task::PPS_N.load(Ordering::Relaxed);
        let sel_mv = view.selected_mv.load(Ordering::Relaxed);
        let sel_ma = view.selected_ma.load(Ordering::Relaxed);
        // r236: the phase is the truthful contract signal — r178 sets
        // Contracted at PS_RDY while the observation's contract flag
        // lags (the OUTPUT row read NO CONTRACT at ph=11).
        let contracted =
            view.phase.load(Ordering::Relaxed) == 11 || view.contract.load(Ordering::Relaxed);
        let volts_focused = self.pps_focus == Some(PpsFocus::Volts);
        let amps_focused = self.pps_focus == Some(PpsFocus::Amps);
        // The OUTPUT row (kws-x1's supply_status): the established
        // contract, ACTIVE when it is the set level.
        let applied = contracted && sel_mv == self.pps_mv && sel_ma == self.pps_ma;
        let ranges = (0..n).flat_map(|k| {
            [
                crate::pd_task::PPS_MIN_MV[k].load(Ordering::Relaxed),
                crate::pd_task::PPS_MAX_MV[k].load(Ordering::Relaxed),
                crate::pd_task::PPS_MAX_MA[k].load(Ordering::Relaxed),
            ]
        });
        let keys = [
            fold(0x5044_0004, ranges),
            u32::from(self.pps_mv) | u32::from(volts_focused) << 16,
            u32::from(self.pps_ma) | u32::from(amps_focused) << 16,
            u32::from(sel_mv) | u32::from(sel_ma) << 16,
            u32::from(applied) | u32::from(contracted) << 1,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ];
        let Some(old) = self.page_changes(lcd, keys).await else {
            return;
        };
        let changed = |i: usize| old.is_none_or(|old| old[i] != keys[i]);
        if n == 0 {
            text(lcd, 116, 100, b"NO PPS", 2, CYAN).await;
            text(lcd, 56, 130, b"CHARGER OFFERS NO PPS", 1, GRAY).await;
            self.draw_hint(lcd).await;
            return;
        }
        if old.is_none() {
            // The ranges card, one row per APDO.
            card(lcd, 4, 34, 315, 34 + 20 + n as u16 * 14, b"PPS RANGE", CYAN).await;
            for k in 0..n {
                let min_mv = crate::pd_task::PPS_MIN_MV[k].load(Ordering::Relaxed);
                let max_mv = crate::pd_task::PPS_MAX_MV[k].load(Ordering::Relaxed);
                let max_ma = crate::pd_task::PPS_MAX_MA[k].load(Ordering::Relaxed);
                // r277: a 24-byte line (the AVS rows' way): Line12's 12
                // cells cut "3.300-21.000V 5.000A" (20) to "3.300-21.000".
                let mut l = [0u8; 24];
                let mut m = fixed(&mut l, 0, u32::from(min_mv), 3);
                l[m] = b'-';
                m = fixed(&mut l, m + 1, u32::from(max_mv), 3);
                l[m..m + 2].copy_from_slice(b"V ");
                m = fixed(&mut l, m + 2, u32::from(max_ma), 3);
                m = push_byte(&mut l, m, b'A');
                text(lcd, 305 - m as u16 * 6, 44 + k as u16 * 14, &l[..m], 1, CYAN).await;
            }
        }
        // The SET VOLTAGE and CURRENT LIMIT boxes side by side, framed
        // (yellow) while adjusted.
        let top = 74 + n as u16 * 14;
        let boxes: [(usize, u16, &[u8], u16, &[u8], bool); 2] = [
            (1, 4, b"SET VOLTAGE", self.pps_mv, b"V", volts_focused),
            (2, 164, b"CURRENT LIMIT", self.pps_ma, b"A", amps_focused),
        ];
        for (key, x, label, value, unit, focused) in boxes {
            if !changed(key) {
                continue;
            }
            let color = edit_color(focused, CYAN);
            // The outline only with the focus, not on every step.
            if old.is_none_or(|old| old[key] >> 16 != keys[key] >> 16) {
                // 152 px wide, the right one a pixel less (x 315).
                card(lcd, x, top, (x + 152).min(315), top + 76, label, color).await;
            }
            value_text(lcd, x + 8, top + 14, u32::from(value), 2, unit, color, 9).await;
        }
        if changed(3) || changed(4) {
            draw_output(lcd, top + 90, sel_mv, sel_ma, applied).await;
            let state: &[u8] = if applied {
                b"ACTIVE"
            } else if contracted {
                b"NOT APPLIED"
            } else {
                b"NO CONTRACT"
            };
            let color = if applied { GREEN } else { ORANGE };
            field(lcd, 313 - 11 * 6, top + 90, state, 11, true, 1, color).await;
        }
        self.draw_hint(lcd).await;
    }
}

/// 12-char NUL-terminated line buffer for the meter rows.
pub struct Line12 {
    buf: [u8; 13],
    len: usize,
}

impl Line12 {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; 13],
            len: 0,
        }
    }

    pub fn push(&mut self, s: &[u8]) {
        for &b in s {
            if self.len < 12 {
                self.buf[self.len] = b;
                self.len += 1;
            }
        }
    }

    pub fn sign(&mut self, neg: bool) {
        if neg {
            self.push(b"-");
        }
    }

    /// Append `v` with `dec` digits after the decimal point.
    pub fn num_u32(&mut self, v: u32, dec: usize) {
        let mut digits = [0u8; 10];
        let mut n = 0;
        let mut x = v;
        if x == 0 {
            digits[0] = b'0';
            n = 1;
        } else {
            while x > 0 && n < 10 {
                digits[n] = b'0' + (x % 10) as u8;
                x /= 10;
                n += 1;
            }
        }
        // digits[0] is the least-significant digit.
        if n <= dec {
            self.push(b"0");
            if dec > 0 {
                self.push(b".");
                for _ in 0..(dec - n) {
                    self.push(b"0");
                }
                for k in (0..n).rev() {
                    self.push(&[digits[k]]);
                }
            }
        } else {
            let mut k = n;
            while k > dec {
                k -= 1;
                self.push(&[digits[k]]);
            }
            if dec > 0 {
                self.push(b".");
                while k > 0 {
                    k -= 1;
                    self.push(&[digits[k]]);
                }
            }
        }
    }

    /// Space-pad to the full 12 chars so a redraw erases the previous
    /// (possibly longer) value.
    pub fn pad(&mut self) {
        while self.len < 12 {
            self.buf[self.len] = b' ';
            self.len += 1;
        }
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}
