//! Direct GPIO register access for the bootloader's handful of pins —
//! the HAL's `Pin` wrappers (critical sections + per-pin match tables)
//! cost more flash than everything they configure here. Same register
//! values as `embassy_at32::gpio`: a 4-bit CFGR nibble per pin
//! (`iomc` mode bits 1:0, `iofc` config bits 3:2) and the SCR set/clear
//! register for levels.

/// GPIO port register blocks (at32f4xx-pac `GPIOA` / `GPIOB`).
pub const A: u32 = 0x4001_0800;
pub const B: u32 = 0x4001_0C00;

const CFGLR: u32 = 0x00;
const IDT: u32 = 0x08;
const SCR: u32 = 0x10;

/// Output push-pull, moderate drive (`Drive::Moderate` = iomc 0b10).
const OUT_PP: u32 = 0b0010;
/// Mux (alternate function) push-pull, moderate drive.
const MUX_PP: u32 = 0b1010;
/// Input with pull-up/down (direction latched through SCR).
const IN_PULL: u32 = 0b1000;

fn reg(port: u32, off: u32) -> *mut u32 {
    (port + off) as *mut u32
}

/// Clock GPIOA, GPIOB and IOMUX (all the bootloader's pins), and release
/// PA15/PB3/PB4 from JTAG: IOMUX_REMAP7.SWJTAG_GMUX = 100 (full SWJ
/// disabled, as the app's driver does) — without it PB3 (backlight)
/// stays JTDO and PB4 (OK) stays NJTRST.
pub fn enable_clocks() {
    use embassy_at32::pac::at32f403a::{CRM, IOMUX};
    let (crm, iomux) = unsafe { (CRM::steal(), IOMUX::steal()) };
    crm.apb2en()
        .modify(|_, w| w.gpioa().bit(true).gpiob().bit(true).iomux().bit(true));
    let _ = crm.apb2en().read();
    iomux.remap7().modify(|_, w| unsafe { w.swjtag_gmux().bits(0x04) });
}

fn configure(port: u32, pin: u32, nibble: u32) {
    let r = reg(port, CFGLR + (pin / 8) * 4);
    let shift = (pin % 8) * 4;
    unsafe { r.write_volatile((r.read_volatile() & !(0xF << shift)) | (nibble << shift)) };
}

/// Drive a pin's output latch (also the pull direction for pulled inputs).
pub fn set(port: u32, pin: u32, high: bool) {
    let bit = if high { 1 << pin } else { 1 << (pin + 16) };
    unsafe { reg(port, SCR).write_volatile(bit) };
}

pub fn read(port: u32, pin: u32) -> bool {
    unsafe { reg(port, IDT).read_volatile() & (1 << pin) != 0 }
}

/// Push-pull output at `level` (latched before the mode switch, so the
/// pin never glitches to the other level).
pub fn output(port: u32, pin: u32, level: bool) {
    set(port, pin, level);
    configure(port, pin, OUT_PP);
}

pub fn alternate(port: u32, pin: u32) {
    configure(port, pin, MUX_PP);
}

pub fn input_pull_up(port: u32, pin: u32) {
    set(port, pin, true);
    configure(port, pin, IN_PULL);
}
