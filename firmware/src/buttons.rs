//! The four FNB58 buttons (back / left / ok / right).
//!
//! r308: the r59 bring-up tracer that discovered the pins (the
//! floating/pull-up candidate sweep, `Tracer`) was dead code since the
//! r62 production consumer below and has been removed; see git history
//! (r307 and earlier) for it.

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use trigger_core::debounce::Debounce;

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

/// Button indices (BTN_PINS order).
pub const LEFT: usize = 0;
pub const OK: usize = 1;
pub const BACK: usize = 2;
pub const RIGHT: usize = 3;

/// Debounced changes for the main loop: (button index, down).
static EVENTS: Channel<CriticalSectionRawMutex, (usize, bool), 16> = Channel::new();

/// The next change, oldest first.
pub fn next_event() -> Option<(usize, bool)> {
    EVENTS.try_receive().ok()
}

/// A change waits for the main loop: a long plot stops for it.
pub fn pending() -> bool {
    !EVENTS.is_empty()
}

/// r363: samples the buttons, also while the main loop draws (every drawing
/// call gives this task a turn). Before, the main loop did: a press shorter
/// than two of its passes was lost, and a RIPPLE pass took 200 ms.
#[embassy_executor::task]
pub async fn run(mut buttons: Buttons) {
    loop {
        for (i, &(_, base, num)) in BTN_PINS.iter().enumerate() {
            let down = read_levels(base) & (1u32 << num) == 0;
            if let Some(down) = buttons.debounce[i].sample(down) {
                // A full queue waits here, so no release is ever dropped.
                EVENTS.send((i, down)).await;
                crate::console::DOORBELL.signal(());
            }
        }
        Timer::after_millis(5).await;
    }
}

/// The four verified FNB58 buttons (see README pin map): to-GND switches,
/// no external pulls — internal pull-ups latched here once at init.
pub struct Buttons {
    /// r265: a button already down now (BACK held through boot to skip
    /// passthrough) reports nothing until it has been released once.
    debounce: [Debounce; 4],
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
        Self {
            debounce: core::array::from_fn(|i| {
                let (_, base, num) = BTN_PINS[i];
                Debounce::new(read_levels(base) & (1u32 << num) == 0)
            }),
        }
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
