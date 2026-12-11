//! FNB58 board constants: clock profile and the display connector's pin
//! map.
//!
//! **EVERY PIN HERE IS UNVERIFIED.** The FNB58's display is a 320x240
//! ST7789-class panel on a 12-pin connector (user report); the AT32F403A
//! pin assignment below is the common F1-style default group for SPI1 and
//! adjacent control lines, chosen so that correcting it after hardware RE
//! is a one-block edit. `CS` is driven low rather than tied, `DC` and `RST`
//! are plain push-pull outputs, and the backlight starts as a digital line
//! (a PWM timer can replace it once the real pin is known).
//!
//! Clock strategy for USB: `clocks::configure_usb(HEXT_HZ)` runs the PLL
//! from the board's crystal so the USB bit rate is crystal-accurate (USB
//! full-speed needs about ±0.25%; the ±1% HICK drifts several bit times
//! per packet, which the host reads as corruption — a device that
//! attaches but fails every descriptor request). When no crystal
//! oscillates, it falls back to the 48 MHz HICK profile, whose USB
//! timing stays out of spec until ACC calibration lands. `CLOCK` below
//! records the pure-HICK PLL variant for logic-only work.

use embassy_at32::clocks::{AhbDiv, ApbDiv, Config, PllSource};
use embassy_at32::gpio::Port;

/// The board crystal frequency. **UNVERIFIED**: 8 MHz is the standard
/// AT32 board value, but the FNB58's crystal (if present) has not been
/// identified. `configure_usb` waits a bounded time for HEXT to
/// stabilize — if no crystal exists, it falls back to HICK — but if a
/// crystal oscillates at a *different* frequency than this constant, the
/// PLL math produces a wrong system clock and USB fails again. If
/// enumeration still fails, verify this value against the board (the
/// crystal sits near the AT32, usually marked e.g. "8.000").
#[allow(dead_code)]
pub const HEXT_HZ: u32 = 8_000_000;

/// Application base under the bootloader (bootloader/, r180): this image
/// is linked at 0x08004000 (bl9's 16 KiB bootloader; 0x08010000 under
/// bl8 and older) and main() must point VTOR here before any interrupt
/// can fire. The bootloader's own 16 KiB (0x08000000..) and
/// the trailer sector (0x080FF800..) are never part of this image.
pub const APP_BASE: u32 = 0x0800_4000;

/// 180-degree flipped landscape, once orientation is confirmable on glass.
#[allow(dead_code)]
pub const MADCTL_FLIPPED: u8 = 0xA0;

// --- VERIFIED PINS (hardware-confirmed; full map in the README) ---

/// Buttons (verified r59-r61 tracer): to-GND switches with NO external
/// pull-ups. Enable an internal pull-up on each and treat active-low as
/// pressed. PA15 and PB4 are the freed-JTAG pins (SWJTAG remap); PB8/PB9
/// are the unused I2C1-remap alternates (I2C1 runs on PB6/PB7).
#[allow(dead_code)]
pub const PIN_BTN_LEFT: (Port, u8) = (Port::A, 15);
#[allow(dead_code)]
pub const PIN_BTN_OK: (Port, u8) = (Port::B, 4);
#[allow(dead_code)]
pub const PIN_BTN_BACK: (Port, u8) = (Port::B, 9);
#[allow(dead_code)]
pub const PIN_BTN_RIGHT: (Port, u8) = (Port::B, 8);

// QC2.0 data-line front end (user board trace, 2026-11-08): PA5
// (pin 15, DAC2_OUT) drives D+ through 100 Ω, PA4 (pin 14, DAC1_OUT)
// drives D− through 100 Ω; PA3 (pin 13, ADC12_IN3) reads D+ and PA2
// (pin 12, ADC12_IN2) reads D− through 1 kΩ each. The RS2228 mux
// (PB2) is not in this path. Drivers: dac.rs (drive) and adc.rs
// (read_line_mv); the protocol task is qc_task.rs.

/// Power-path hardware (user board trace, 2026-10-30): four ~20-ohm
/// power resistors and one MOSFET sit directly behind the AT32. The
/// working theory: a switchable current-pulse load bank for MediaTek
/// Pump Express detection/triggering (PE works by the device drawing
/// current pulses; 20 ohm across 5 V = 250 mA per leg, 1.25 W - hot!),
/// with MOSFET gates driven by GPIOs. USER TRACE 2026-11-08: the
/// load-bank FET is SMD-marked 3400 and its gate is PB5 (LQFP48 pin
/// 41), active-high — PB5 driven high OR pulled up turns the whole
/// bank ON (~1 A at 5 V across the four legs, ~5 W). DANGER: enabling
/// a pull-up on a gate pin turns a leg on continuously. The round-24/25
/// button monitor did exactly that (chip heated, vbus drooped to 4.6 V).
/// Rule: never pull or drive any untraced pin on this board; PB5 is now
/// traced and IS the load switch — treat it as armed at all times.
///
/// USB data routing (user board trace + correction, 2026-11-08): an
/// RS2228 USB mux sits on the DUT-side USB data lines; its SELECT is PB2
/// (LQFP48 pin 20). The CDC console is PERMANENTLY wired to its own
/// connector (micro-B straight to PA11/PA12) and never goes through the
/// mux. The mux switches the DUT-side lines between passthrough (the
/// stock FNB58 behavior) and a measurement path into the MCU —
/// measuring/trigger functions, NOT a USB-device connection. Which MCU
/// pins land on the mux's measure side, and the SELECT polarity, are
/// UNKNOWN yet: do not drive PB2 blindly.
///
/// The 192 MHz PLL profile (kept for later stages; the smoke test runs
/// on `configure_hick48` instead).
#[allow(dead_code)]
pub const CLOCK: Config = Config {
    hext_hz: 8_000_000,
    pll_source: PllSource::Hick,
    pll_multiplier: 48,
    ahb: AhbDiv::Div1,
    apb1: ApbDiv::Div2,
    apb2: ApbDiv::Div2,
};

/// Timer-clock input for APB1 timers (PWM candidates) under [`CLOCK`]:
/// divided buses double, so 96 MHz x 2.
#[allow(dead_code)]
pub const TIMER1_HZ: u32 = 192_000_000;
