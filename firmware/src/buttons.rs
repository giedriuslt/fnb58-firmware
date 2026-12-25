//! The four FNB58 buttons (back / left / ok / right).
//!
//! r308: the r59 bring-up tracer that discovered the pins (the
//! floating/pull-up candidate sweep, `Tracer`) was dead code since the
//! r62 production consumer below and has been removed; see git history
//! (r307 and earlier) for it.

const GPIOA_BASE: usize = 0x4001_0800;
const GPIOB_BASE: usize = 0x4001_0C00;

// --- Production button consumer (r62): the four verified buttons ---

/// (name, GPIO base, pin number).
const BTN_PINS: [(&[u8], usize, u8); 4] = [
    (b"LEFT", GPIOA_BASE, 15),
    (b"OK", GPIOB_BASE, 4),
    (b"BACK", GPIOB_BASE, 9),
    (b"RIGHT", GPIOB_BASE, 8),
];

/// Debounce length in poll calls (the meter loop polls at 250 ms).
const BTN_DEB: u8 = 2;

/// Button indices (BTN_PINS order).
pub const LEFT: usize = 0;
pub const OK: usize = 1;
pub const BACK: usize = 2;
pub const RIGHT: usize = 3;

/// The four verified FNB58 buttons (see README pin map): to-GND switches,
/// no external pulls — internal pull-ups latched here once at init.
pub struct Buttons {
    stable: [bool; 4],
    deb: [u8; 4],
    /// r265: buttons already down when this consumer started (BACK held
    /// through boot to skip passthrough): no press and no release is
    /// reported for them until they have been released once. r340: also a
    /// press that only woke the dark screen ([`Buttons::swallow`]).
    muted: [bool; 4],
}

impl Buttons {
    /// Enable GPIO clocks and latch internal pull-ups on all four pins.
    pub fn new() -> Self {
        // SAFETY: production consumer; idempotent clock enables alongside
        // the LCD/I2C C glue.
        let crm = unsafe { embassy_at32::pac::at32f403a::CRM::steal() };
        crm.apb2en().modify(|_, w| {
            w.gpioa().bit(true);
            w.gpiob().bit(true);
            w
        });
        for &(_, base, num) in &BTN_PINS {
            pull_up(base, num);
        }
        let mut muted = [false; 4];
        for (i, slot) in muted.iter_mut().enumerate() {
            let (_, base, num) = BTN_PINS[i];
            *slot = read_levels(base) & (1u32 << num) == 0;
        }
        Self {
            stable: muted,
            deb: [0; 4],
            muted,
        }
    }

    /// Poll once; returns (button index, down) on a debounced change.
    pub fn poll(&mut self) -> Option<(usize, bool)> {
        for (i, &(_, base, num)) in BTN_PINS.iter().enumerate() {
            let down = read_levels(base) & (1u32 << num) == 0;
            if down != self.stable[i] {
                self.deb[i] = self.deb[i].saturating_add(1);
                if self.deb[i] >= BTN_DEB {
                    self.deb[i] = 0;
                    self.stable[i] = down;
                    if self.muted[i] {
                        // r265: the held-at-start button's own release
                        // ends the mute; neither edge is an event.
                        if !down {
                            self.muted[i] = false;
                        }
                        continue;
                    }
                    return Some((i, down));
                }
            } else {
                self.deb[i] = 0;
            }
        }
        None
    }

    /// r340: the press of button `i` just polled does nothing more: its
    /// release is not reported either.
    pub fn swallow(&mut self, i: usize) {
        self.muted[i] = true;
    }

    /// r264: the raw (undebounced) level of button `i` right now — the
    /// boot-time BACK check that skips passthrough.
    pub fn held(&self, i: usize) -> bool {
        let (_, base, num) = BTN_PINS[i];
        read_levels(base) & (1u32 << num) == 0
    }

    /// Button name bytes ("LEFT", "OK", ...).
    pub fn name(i: usize) -> &'static [u8] {
        BTN_PINS[i].0
    }
}

/// Write one pin's CFGLR/CFGHR nibble (mode 00; cfg: 01 floating,
/// 10 pull up/down with the SCR-latched direction).
fn set_cfg(base: usize, num: u8, nibble: u32) {
    let (reg, shift) = if num < 8 {
        (base as *mut u32, num * 4)
    } else {
        ((base + 4) as *mut u32, (num - 8) * 4)
    };
    // SAFETY: valid GPIO register block, clocks enabled by new().
    unsafe {
        let v = reg.read_volatile();
        reg.write_volatile((v & !(0xFu32 << shift)) | (nibble << shift));
    }
}

/// Latch the ODT pull direction HIGH, then switch the pin to pull mode.
pub(crate) fn pull_up(base: usize, num: u8) {
    let scr = (base + 0x10) as *mut u32;
    // SAFETY: SCR set-bits are write-1-to-set per pin; other bits unaffected.
    unsafe { scr.write_volatile(1u32 << num) };
    set_cfg(base, num, 0b0010);
}

pub(crate) fn read_levels(base: usize) -> u32 {
    // SAFETY: valid GPIO register block, clocks enabled by new().
    unsafe { ((base + 8) as *const u32).read_volatile() }
}
