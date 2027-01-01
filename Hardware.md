# FNB58 hardware and firmware internals

This is the engineering reference for the open FNB58 firmware: the board as it
was probed, the peripherals and buses, how each feature drives them, the
storage layout, the console, and the flash layout and recovery paths. For a
short introduction and flashing steps, see [README.md](README.md).

The firmware is built on [`embassy-at32`](https://github.com/giedriuslt/at32f403a-embassy-rs)
and ported from [kws-x1-standalone-rs](https://github.com/kralonur/kws-x1-standalone-rs);
wherever a feature is a port, its kws-x1 behaviour is kept unless this document
says otherwise.

Facts are marked **(unverified)** where they are a user observation or an
inference that has not been confirmed on the bench.

## Board summary

| Part | Function |
|---|---|
| Artery **AT32F403A** (LQFP48, 1 MiB flash, 224 KiB SRAM) | MCU, 192 MHz from the 8 MHz HEXT crystal; 32.768 kHz LEXT crystal present |
| TPA626 (INA226-compatible) @ I²C 0x40 | Bus voltage and current, 10 mΩ shunt |
| FUSB302B @ I²C 0x22, INT_N on PC13 | USB PD PHY on the CC lines |
| KXTJ3-1057 @ I²C 0x0E | Accelerometer (automatic 180° screen flip, wake on motion) |
| W25Q128 (16 MiB SPI NOR, JEDEC EF 40 18) | Settings, energy journal, offline recorder |
| ST7789V 320×240 panel on SPI2 | Display (write-only: no MISO from the panel) |
| RS2228 analog switch, SELECT on PB2 | Can join the main connectors' D+/D- to the tester's own USB (PC over the main plug); **not implemented**, see pin note 3 |
| D+/D− front end: DAC drive (100 Ω) + ADC taps (1 kΩ) | QC / AFC / FCP / SCP triggering and line readout |
| Diode clamp + 100 kΩ pull-up node on PA6/PA7 | Ripple pickup |
| 4 × 20 Ω load bank behind a 3400 MOSFET on PB5 | Built-in ~1 A @ 5 V load (not used by the firmware) |
| Buzzer on PA8, backlight on PB3 | Click feedback, PWM dimming |
| Four buttons: LEFT PA15, OK PB4, RIGHT PB8, BACK PB9 | To GND, internal pull-ups |
| Micro-B connector on PA11/PA12 | The tester's own USB (console / PC link / bootloader); wired directly. The RS2228 can put the main connectors' D+/D- on the same lines |

The FNB58 is **VBUS-powered**: it runs from the charger or the PC it is
plugged into. On the main input alone it starts at 4.5 V; at 4.0 V the screen
only flashes (bench, test build SWT7). This shapes several PD decisions below (releasing the CC
pull-downs on charger-only power can cut the meter's own supply).

There is a physical **PD switch** on the FNB58 that disconnects the CC lines
from the FUSB302. With it off the PHY sees no Rp on either CC and nothing PD
related works; check it first when PD shows nothing.

## Hardware pin map (LQFP48, probed on the real board)

`Side` = where the pin sits on the board (probing reference). Functions marked
✓ are verified on hardware; "unclaimed" pins have no known connection. Notes
¹–⁸ follow the table.

| Pin | Name | Side | Function |
|-----|------|------|----------|
| 1 | VBAT | Left | ✓ VBAT (DS) — user probe: tied to the supply; must be the 3.3 V rail, not VBUS (VBAT max 3.6 V), see ¹ |
| 2 | PC13 | Left | ✓ FUSB302 INT_N (open-drain, EXINT13 falling) |
| 3 | PC14 / LEXT_IN | Left | ✓ 32 kHz crystal (confirmed present) |
| 4 | PC15 / LEXT_OUT | Left | ✓ 32 kHz crystal |
| 5 | PD0 / HEXT_IN | Left | ✓ 8 MHz main crystal |
| 6 | PD1 / HEXT_OUT | Left | ✓ 8 MHz main crystal |
| 7 | NRST | Left | reset input |
| 8 | VSSA / VREF− | Left | analog ground |
| 9 | VDDA / VREF+ | Left | analog supply |
| 10 | PA0 / WKUP | Left | ✓ board thermistor (NTC), ADC123_IN0: falls as the board warms; **not used** by the firmware, see ⁷ |
| 11 | PA1 | Left | steady ≈2.48 V, does not follow VBUS or the 3.3 V rail; purpose **unknown**, see ⁸ |
| 12 | PA2 | Left | ✓ D− read tap — **ADC3**_IN2 (ADC123_IN2), 1 kΩ from D− |
| 13 | PA3 | Bottom | ✓ D+ read tap — **ADC3**_IN3 (ADC123_IN3), 1 kΩ from D+ |
| 14 | PA4 | Bottom | ✓ D− drive — DAC1_OUT via 100 Ω (QC levels, AFC/FCP/SCP single wire) |
| 15 | PA5 | Bottom | ✓ D+ drive — DAC2_OUT via 100 Ω (QC levels, 0.6 V during AFC/FCP/SCP) |
| 16 | PA6 | Bottom | ✓ ripple pickup — ADC1_IN6, diode/~1.8 V clamp + 100 k pull-up node (idles ≈1.79 V) |
| 17 | PA7 | Bottom | ✓ shorted to PA6 (same clamp node; ADC12_IN7 reads the same level); purpose **unverified** — likely a second ADC input for interleaved sampling, see ² |
| 18 | PB0 | Bottom | user probe: via 100 Ω to pin 7 of the USB-A output, for reading a Dash (OnePlus) cable; **not used** by the firmware, see ⁸ |
| 19 | PB1 | Bottom | user probe: via 100 Ω to the micro-USB (PC) connector, probably its ID contact (inferred); **not used** by the firmware, see ⁸ |
| 20 | PB2 / BOOT1 | Bottom | ✓ RS2228 USB-mux SELECT: undriven/low = normal; high = the main connectors' D+/D- joined to PA11/PA12 (PC over the main plug), **not implemented**; also the BOOT1 strap (DS), see ³ |
| 21 | PB10 | Bottom | ✓ LCD reset (active low), see ⁶ |
| 22 | PB11 | Bottom | ✓ LCD DC |
| 23 | VSS_1 | Bottom | ground |
| 24 | VDD_1 | Bottom | digital supply |
| 25 | PB12 | Right | ✓ LCD CS (active low) |
| 26 | PB13 | Right | ✓ SPI2 SCK (LCD + W25Q128 shared) |
| 27 | PB14 | Right | ✓ SPI2 MISO (W25Q128 flash) |
| 28 | PB15 | Right | ✓ SPI2 MOSI (LCD + W25Q128 shared) |
| 29 | PA8 | Right | ✓ buzzer (2 kHz square wave) |
| 30 | PA9 | Right | USART1_TX (DS; also the ROM bootloader's UART) — likely the Bluetooth module link on BT units, **unverified** (this unit has no BT module), see ⁴ |
| 31 | PA10 | Right | USART1_RX (default AF) — as pin 30 |
| 32 | PA11 | Right | ✓ USB D− |
| 33 | PA12 | Right | ✓ USB D+ |
| 34 | PA13 | Right | ✓ W25Q128 flash CS (also SWDIO — SWJ is disabled at boot) |
| 35 | VSS_2 | Right | ground |
| 36 | VDD_2 | Right | digital supply |
| 37 | PA14 | Top | SWCLK at reset; no board connection known — free GPIO once SWJ is disabled, see ⁵ |
| 38 | PA15 | Top | ✓ LEFT button (to GND, internal pull-up) |
| 39 | PB3 | Top | ✓ LCD backlight — **TMR2 CH2 PWM** (IOMUX TMR2 remap 01) |
| 40 | PB4 | Top | ✓ OK button (to GND, internal pull-up) |
| 41 | PB5 | Top | ✓ load-bank MOSFET gate (FET SMD-marked 3400): HIGH = bank ON |
| 42 | PB6 | Top | ✓ I2C1 SCL (TPA626, FUSB302, KXTJ3) |
| 43 | PB7 | Top | ✓ I2C1 SDA |
| 44 | BOOT0 | Top | boot selector: high at reset = mask-ROM USB DFU |
| 45 | PB8 | Top | ✓ RIGHT button (to GND, internal pull-up) |
| 46 | PB9 | Top | ✓ BACK button (to GND, internal pull-up) |
| 47 | VSS_3 | Top | ground |
| 48 | VDD_3 | Top | digital supply |

Still unclaimed: PA1 (pin 11) and PA14 once SWJ is off.
**PB5 (pin 41) is the load-bank FET gate, active-high**: driving PB5 high
(or enabling a pull-up) turns the whole 4×20 Ω bank on (~1 A at 5 V, ~5 W) and
heats the board. The firmware never touches it. **Never drive unclaimed pins
blindly.**

### I²C and SPI buses

I2C1 (PB6/PB7): TPA626 power monitor @ 0x40 (manufacturer ID 0x5549, die ID
0x2260), FUSB302B PD PHY @ 0x22 (INT_N = PC13), KXTJ3-1057 accelerometer @
0x0E (WHO_AM_I 0x35). Address 0x0C also answers: it is the TPA626's SMBus Alert
Response Address.

SPI2 (PB13/PB14/PB15): the LCD (CS = PB12) and the W25Q128 (CS = PA13) share
the bus. The panel's data line is write-only, so the framebuffer can never be
read back; screenshots are made by streaming draw primitives instead (see
*Screenshot tool*).

### Pin notes

Sources: the firmware and bootloader code, the vendor AT32F403A_407 firmware
library, the tester itself, and the **AT32F403A datasheet V2.04** (2023-10-17,
<https://www.arterychip.com/download/DS/DS_AT32F403A_V2.04_EN.pdf>; "DS"
below). Short-shift (interleave) timing rules live in the reference manual and
stay **unverified**.

1. **VBAT (pin 1)** — DS pinout: LQFP48 pin 1 is VBAT. User probe: tied to the
   supply, reported as VBUS. DS §2 power supply: VBAT = 1.8–3.6 V, fed "from
   VDD when the external battery or super capacitor is not present"; the
   main-supply absolute maximum is 4.0 V (DS Table 8). So it cannot be tied to
   a 5–20 V VBUS directly; it is almost certainly the 3.3 V VDD rail (itself
   regulated from VBUS), the datasheet's no-battery wiring. This matches the
   code-side evidence: the battery-domain `run-bootloader` cookie survives soft
   resets but not power removal. **To confirm:** meter pin 1 to GND with the
   tester powered; expect ≈3.3 V.
2. **PA7 (pin 17) = PA6, interleaved sampling** — the short is confirmed on the
   bench: console `a` read `c6=2238 c7=2242` counts (VREFINT 1473 → VDDA ≈
   3.34 V, both ≈ 1.82 V, the clamp node's idle). DS pin table: PA6 =
   ADC12_IN6, PA7 = ADC12_IN7 (both FTa), so ADC1 and ADC2 can each own a pin of
   the same node.
   - **Per-ADC limits (DS Table 50)**: fADC 0.6–28 MHz, sampling rate up to
     **2 MHz**, total conversion = sample time + 12.5 cycles (14–252 cycles;
     0.5 µs at 28 MHz), CADC 10 pF. DS §2.16 lists "interleaved sample and
     hold" among the ADC's combined modes.
   - **Two ADCs interleaved = 4 MSPS, consistent with the stock "4 MHz"
     claim.** The vendor library has the mode
     (`adc_combine_mode_select(ADC_ORDINARY_SHORTSHIFT_ONLY_MODE)`, ADC1
     CTRL1.MSSEL); ADC1's data register carries ADC2's result in bits 31:16,
     and the vendor example moves it with ADC1's DMA1 channel 1 as 32-bit
     words, so ADC2 having no DMA request of its own is not an obstacle.
   - **What this firmware's clocks allow**: ADCCLK = APB2 / {2, 4, 6, 8, 12,
     16}, APB2 ≤ 120 MHz, and USB = PLL / {1 … 4} must be 48 MHz. No
     USB-compatible PLL frequency gives an APB2 of 56 or 112 MHz, so 28 MHz is
     out of reach while USB runs; the best in-spec ADC clock is 24 MHz
     (192 MHz / APB2 96 MHz / 4) → 1.71 MSPS per ADC, **≈3.4 MSPS
     interleaved**. The ripple scope currently runs a 12 MHz ADC clock.
   - **Analog limit (DS Tables 51/52)**: for an error under ¼ LSB at 28 MHz, a
     1.5-cycle sample allows RAIN ≤ 0.1 kΩ and 7.5 cycles ≤ 0.6 kΩ. The pickup
     node is a diode clamp with a 100 k pull-up, so only the AC path feeding it
     can charge the sample capacitor at these speeds; measure waveform fidelity
     before trusting such captures.
   - **Verdict**: feasible (≈3.4 MSPS at the current clocks), not implemented.
3. **PB2 (pin 20), RS2228 USB-mux SELECT** — **purpose: a PC on the tester's
   main plug.** Low (undriven) is the normal position. High joins the main
   connectors' D+/D- to the tester's own USB lines (PA11/PA12, in parallel with
   the micro-B connector), so one cable can carry power and the console.
   **Not implemented:** the firmware and the bootloader never drive PB2
   (floating input), so the PC link and updates need the micro-USB.
   - **Bench-verified** (test builds SWT5/SWT6, 2026-12-23): with PB2 high, D+
     shows the USB device's pull-up (up to 3.06 V), and pulling D+ down through
     PA5 drops the PC on the micro-USB, 10 of 10 rounds; with PB2 low neither.
     With only the main plug on a PC, it enumerated 0.8 s after the flip and
     the console ran for 80 s (45 KB) without a gap. No other MCU pin that was
     watched reacts in either position.
   - **Driving it:** the board holds PB2 low more strongly than the internal
     pull-up can lift, but it is not tied to ground: push-pull at the moderate
     drive strength works. PB2 is also **BOOT1**, sampled at reset with BOOT0
     (DS), so leave it floating before a reset.
   - **RS2228** (datasheet C.1.1): S low = HSD1, high = HSD2, OE high = both
     off. Where OE goes on this board is unknown.
   - **For an implementation:** never flip with a PC on the micro-USB (both
     cables would share the lines); go back before any D+/D- trigger, which uses
     the same lines; a device on the output may share them too (not tested);
     updates over the main plug would need a bootloader change.
4. **PA9/PA10 (pins 30/31)** — DS: USART1_TX/RX by default, and the **mask-ROM
   bootloader's USART1 interface** (the ROM can be flashed over these pins as
   well as over USB). That they go to the Bluetooth module on BT-equipped units
   is an inference; this unit has no BT module.
5. **PA14 (pin 37), SWCLK** — DS: JTCK-SWCLK after reset, plain PA14 once
   remapped. Both the bootloader and the app set IOMUX `SWJTAG_GMUX = 100`
   (SWJ fully disabled) early at boot; PA13 (SWDIO) already serves as the
   W25Q128 CS on that basis. Recovery never needs SWD (mask-ROM DFU and the USB
   bootloader cover it). Caveats: from reset until the remap the pin is SWCLK
   with its internal pull-down, and no board connection is known; do a
   continuity check before driving it.
6. **PB10 (pin 21), LCD reset** — user-traced with the other display pins when
   the LCD driver was written. The app and the bootloader hold it high and pulse
   it low at boot (1 ms and 20 ms).
7. **PA0 (pin 10), board thermistor** — bench-verified (test build SWT7,
   2026-12-23): heating the tester with a hair dryer took PA0 from 1617 to
   1106 mV with the 3.3 V rail unchanged, and it recovered slowly as the tester
   cooled. In normal use it falls with warm-up, together with the MCU's die
   temperature.
   - **Assumed circuit:** a 10 kΩ NTC (B ≈ 3950) to ground with a 10 kΩ pull-up
     to 3.3 V. That gives 26 °C before and 41 °C after the heating, and stays
     within about 3 °C of the die sensor in normal use. The part's values and
     its place on the board are not confirmed, so the scale is approximate.
   - **Not used yet:** the TEMP reading is the MCU's internal sensor.
8. **PA1, PB0, PB1 (pins 11, 18, 19)** — inputs only so far, never driven:
   - **PA1** reads 2.45–2.51 V whether the micro-USB, the main plug or both
     supply the tester, with 4.5 to 12 V on VBUS, and when heated. Half of a
     supply fed straight from VBUS would be 2.25 V or less at 4.5 V. It does not
     follow the 3.3 V rail either (3.31 V or 3.34 V depending on the power
     source, PA1 the same). What it is connected to is **unknown**; no reference
     chip is known on the board.
   - **PB0** — user probe: through 100 Ω to pin 7 of the USB-A output
     connector, where a Dash (OnePlus) cable is read. It reads 0 V and stays low
     against the internal pull-up in every test so far, so something on that
     line holds it low (a pull-down or ground, not told apart). No Dash cable
     has been tried.
   - **PB1** — user probe: through 100 Ω to the micro-USB (PC) connector,
     contact not confirmed. It floats with the PC cable in and out, so it is
     neither the 5 V nor the ground contact. ID (pin 4) fits: open in ordinary
     cables, grounded in OTG adapters. **Inferred, not tested**; an ordinary PC
     cable would not show on it.
   - None of the three follows the CC lines, the PD switch, PC power or the USB
     mux.

## Firmware architecture

- **Async Rust on embassy-at32**: clocks (192 MHz PLL from HEXT, USB at PLL/4),
  GPIO, EXINT, DMA, ADC, DAC, timers, the UI, the buttons, the console queue,
  the accelerometer driver (`kxtj3.rs`), the buzzer (`buzzer.rs`).
- **USB**: the vendor AT32 C USB device stack (`usbd_core` with the CDC and
  custom-HID classes), compiled in by `build.rs` with thin glue in
  `firmware/c/fnb58_usb.c` and `fnb58_hid.c`. The class (CDC console or HID PC
  link) is chosen at boot.
- **I²C1**: the HAL's `i2c::I2c` driver on PB6/PB7 runs every transaction. The
  meter, the PD PHY and the accelerometer share it; the PD stack takes one mutex
  lease per transaction (`GatedBus`), transfers spin to completion inside the
  lease.
- **USB PD**: the vendored [`fusb302-pd`](https://github.com/kralonur/kws-x1-standalone-rs/tree/master/fusb302-pd)
  crate with `pd-protocol` (the Selection/Trial/Limits sink engine, cable
  discovery and the passive sniffer) and `usbpd-traits`, pinned to kws-x1's
  revisions; `usbpd-traits` is vendored with the SenderResponseTimer widened to
  100 ms (a bench charger accepts re-requests slower than the spec's 24–30 ms).
  The board supplies `pd_phy.rs` (power-on baseline, VBUS via the TPA626) and
  the sink policy (`trigger-core`'s `FnbLimits`). The PD session runs as its
  own embassy task; the UI renders its published view.
- **Legacy triggers**: `qc_task.rs` on the D+/D− front end, with the vendored
  pure-logic crates `qc-protocol` (QC2/QC3) and `single-wire-protocols`
  (AFC/FCP/SCP wire layer), plus `trigger-core::single_wire` for the FCP/SCP
  driver.
- **LCD**: `lcd.rs`, SPI2 at 12 MHz, ST7789V init, a 5×7 font (upper case,
  digits and a few lower-case letters; there is no `Z` and no full lower
  case), rounded outlines, lines and column writes. Every primitive goes
  through `fill_window`/`draw_char`, which is what the screenshot capture
  hooks.
- **Interrupts**: buttons and FUSB302 INT_N run on EXINT; the ISR latches a line
  bit and wakes the main loop through a signal; the main loop also has a 10 ms
  fallback tick. INT_N (r348) wakes only the boot PD listener: the chip's
  interrupt is opened for received messages while it runs, with a STATUS1/STATUS0
  look every 10 ms next to it. The sink session and the passthrough sniffer poll.
- **Host-tested crates** (`cargo test -p …` on the host): `settings-core`
  (record format, calibration, energy store, power history), `ripple-core`
  (capture analysis and FFT), `trigger-core` (sink limits, APDO decoding, AVS
  editor, trigger picker, FCP/SCP driver), `qc-protocol`,
  `single-wire-protocols`.

## Boot, buttons and USB modes

| At power-on | Result |
|---|---|
| nothing held | Normal boot: USB **console and PC link** (2E3C:5558) |
| **BACK** held | Normal boot without the PD passthrough sniffer |
| **OK** held | Stays in the **USB bootloader** (update mode) |
| **BOOT0** high | AT32 **mask-ROM DFU** (2E3C:DF11) |

The bootloader shows a banner and beeps once; the app beeps once at boot
(500 Hz).

Navigation: LEFT/RIGHT walk the screen cycle (OVERVIEW, TRIGGER, DETECTION, ENERGY,
RECORDER, GRAPH, PD SNIFFER, CABLE, RIPPLE, SETTINGS, CALIBRATION); OK opens a
screen's focus or menu; BACK steps back out. The bottom hint row always shows
what the buttons do on the current screen. On SETTINGS, while no row is
selected, its right end shows the MCU's internal die temperature (mean of 8
readings, once a second, in whole degrees). Every press clicks unless
BUTTON TONE is off.

**Screen orientation**: the KXTJ3 decides between the normal and the
180°-rotated panel from the **sign of its X axis**, absolutely (upright x ≈
−1 g, upside down x ≈ +1 g). Flat, short-end and mid-tilt poses keep the
current orientation; the boot orientation is applied before the first frame.

**Backlight**: PB3 runs as TMR2 CH2 PWM at 20 kHz. After the DIM IDLE time
without a button press (default 1 min) the backlight dims to 20 %, or turns fully
off with SETTINGS: IDLE SCREEN = OFF (default 20%). A press on a dimmed screen
restores it and acts as usual; on a dark screen the first press only wakes it.
Only the backlight stops: the meter, the recorder, PD and the triggers keep
running, so **the output can still carry up to 20 V while the screen is dark**.
Log: `[bl] dim 20%`, `[bl] off`, `[bl] wake`,
`[bl] wake (button)` (from dark).

**Wake on motion** (SETTINGS: MOTION WAKE, default ON): moving or knocking the tester
also restores a dimmed or dark screen and restarts the DIM IDLE time. The 200 ms
accelerometer poll checks two things while the screen is dimmed: the KXTJ3's
wake-up engine (100 Hz, a change of ~0.5 g between samples, latched in
INT_SOURCE1) and a pose change of ~0.15 g since the screen dimmed, for a slow
pick-up. The chip has no tap engine, so a light tap can be missed and a bumped
desk can wake the screen. Its INT pin stays off: where it goes on the board is
unknown, and the poll does not need it. Log: `[bl] wake (motion)` or
`[bl] wake (tilt)`. Bench-checked: handling the tester wakes the
screen, and it stays dimmed when left alone.

## USB PD

### Boot: listen, don't contract

At boot the PD task **listens** to the charger's offer without contracting: the
power-on Rd stays on both CCs, RX is on, auto-GoodCRC is off and nothing is
ever transmitted. The charger's Source_Capabilities are recorded (PD PROFILES,
PPS, AVS and the TRIGGER picker all read them) but not acknowledged, so the
charger gives up on PD and the legacy D+/D− protocols (QC, AFC, FCP, SCP) stay
triggerable over the same cable. The listener keeps running after boot: a
charger plugged in later is caught by its Rp, and an unplug (Rp gone for
300 ms) re-arms it. A silent charger already attached at start gets one 400 ms
Rd release after 3 s (only when the tester is powered from a PC).

### When the charger is unplugged

Without Rp, and with VBUS not above 5.5 V, for 1 s the charger counts as gone
(seen only on PC power; without it the tester is off). Its offer, contract and
fast-charge ranges leave the trigger pages and the overview, a running D+/D-
trigger is stopped, and open PD editors close. A PD contract's target is kept for
10 s: a charger that comes back within that time and sends its offer is asked for
the same voltage again. After that the session ends, the target goes back to 5 V
and the tester listens as after boot. A PPS contract ends sooner, at its next
refresh (5 s at most). Log: `[pd] charger gone:`, `[pd] charger back`.

### Requesting a voltage

OK on PD PROFILES, PPS or AVS (or the console `P`/`W`/`V` commands) starts the
sink session: the request is latched before the contract, the session issues a
Hard Reset and the contract lands at the chosen target. Later changes are
PD-native re-requests from Ready (no reset).

On **charger-only power** the Hard Reset cuts VBUS and with it the tester. So
before the reset the target is stored in the settings word (boot bits); the
next boot clears it first, then runs the sink session for it and opens the page
that armed it, in edit mode on the stored voltage. A target the charger cannot
serve falls back to 5 V. Because the target is cleared before use, a failure
costs at most one extra reboot, never a boot loop. That boot never sends a Hard
Reset of its own (it would switch the tester off, the target already used): if
no offer is heard it listens again, five passes of about 0.5 s in all. On PC
power one Hard Reset wakes a charger that stays silent.

A PD request while a legacy trigger is active first stops that trigger its own
way and waits for VBUS to come back to 5 V (0.3 to 2 s): a session starts only
at 4.5-5.5 V. If VBUS stays up, one Hard Reset goes out directly. Then it goes
on as above, so on charger-only power the tester restarts into the chosen PD
page. Log: `[pd] request: vbus <before> -> <after>mV`.

A legacy trigger (QC2/QC3/AFC/FCP/SCP/UFCS) while a PD session owns the lines shows
a **PD ACTIVE / REBOOT?** window instead of failing: OK stores the trigger page
and row the same way, resets, and the next boot opens that page in listen mode
(nothing fires on its own); BACK closes the window.
The window also shows when the session has ended but the charger may still hold
its contract (r347): until a Hard Reset either way, or until the charger is gone.
Up to r346 holding **LEFT** for 1 s in a contract silently ended the session, and
the trigger was refused at the kept voltage. No button does that any more.

Before that reset the tester detaches (r345, bench-tested from 15 V with one
charger): it stops
answering PD and takes both Rd off until VBUS is below 0.8 V (at least 400 ms, at
most 2.5 s), which the charger sees as an unplug. That ends a contract at any
voltage. On charger-only power the tester goes off with VBUS; the page is stored
by then and the power-up opens it. r328-r344 sent a Hard Reset instead: a charger
may then offer PD again, get no answer and send its own Hard Resets, about 5 s
apart, each one a restart. r289-r327 sent nothing, and the charger kept the PD
voltage: the FUSB302 keeps Rd on through an MCU reset.
After an MCU-only reset the next boot looks once more and detaches once if VBUS is
above 5.5 V; a power-up never does. Log: `[pd] detach: Rd off, vbus=`,
`[pd] detach: charger let go, vbus=`, `[pd] detach: VBUS stayed, vbus=`.

### PD pages

- **PD PROFILES**: the fixed PDOs as rows (volts in the overview's level colour,
  amps, watts), the held one marked ACTIVE. OK opens the selector, LEFT/RIGHT
  preview, OK requests.
- **PPS**: the advertised SPR PPS ranges, then SET VOLTAGE and CURRENT LIMIT
  (±20 mV / ±50 mA per press, faster while held; clamped to the range and the
  1 A PPS minimum) and the OUTPUT row. PPS works as the first contract; where
  ranges overlap the higher-current APDO wins, and the current cap follows the
  APDO covering the chosen voltage.
- **AVS** (SPR Adjustable Voltage Supply, PD 3.2 Tables 6.15/6.22): the AVS
  ranges with their two currents, SET VOLTAGE in 100 mV steps (500 mV held),
  the current follows the APDO. EPR is not requested (the emulated e-marker
  reports a 20 V cable). Bench-verified (r315) on a charger offering SPR AVS
  9–15 V 3 A / 15–20 V 5 A: VBUS follows every request from 9.0 to 20.0 V in
  100 mV steps, and AVS ↔ PPS ↔ fixed switches work in place. (An earlier
  charger Accepts AVS but holds 15 V; the page then shows the measured VBUS.)
  The tester keeps the charger's object order and requests by object position,
  so AVS works whether the Source lists it before or after PPS.
- **TRIGGER** (the picker): one row per protocol (PD PROFILES, PD PPS, PD AVS,
  QC 2.0, QC 3.0, AFC, HUAWEI FCP, HUAWEI SCP) with OFFERED / NONE for the PD
  kinds the caps carry and ACTIVE on the protocol holding the output. OK opens
  the cursor, OK again opens that protocol's page; BACK on an unfocused page
  returns to the picker.

**PD 2.0 chargers**: bench-verified without a load on one offering 5 V 3 A /
9 V 2 A / 12 V 1.5 A. Every fixed voltage works; PPS, AVS and the CABLE read are
refused without disturbing the contract.

### CABLE e-marker read

On the CABLE screen, OK asks for an e-marker read (console `K`). It needs a
PD 3.0 charger. Above 5 V the meter drops to fixed 5 V first and asks after
300 ms. VCONN goes only to CC2, so the read runs only while CC1 is the talking
line; Rd stays on CC1 during the read (`PDWN1 | VCONN_CC2 | MEAS_CC1`), so the
charger never sees a detach. The result is shown in sections (identity
summary, raw VDOs, SVIDs and modes, manufacturer info, statuses); LEFT/RIGHT
skip sections the cable left empty, and console `Kp` prints the section map.
Log: `[cable] step=<n> c=<cause> vc=<vconn> st0=<STATUS0>` per step, then
`[cable] report s=<0 id,1 nak,2 busy,3 timeout,4 deferred> n= rev= sync=`.
Bench-verified with a real e-marked cable.

### PD passthrough sniffer

**Automatic (bench-verified with an iron and a phone; charger attach without a
probe with many chargers).** The
normal boot listens with Rd on and never transmits. Two things make the meter take
its Rd off and look for a device's Rd on the CC:

- **Level drop**, only while a PC is connected (USB configured): the quiet CC level
  falls for 50 ms, as a second Rd in parallel makes it. At most one probe per drop, 2 s apart, five per attach.
- **A device's message** (SOP, power-role bit 0: the GoodCRC answering the
  charger's offer, or the Request).

**On charger-only power Rd is never released without positive evidence of another
Rd** (r327): only a device's message counts, a level drop may be the charger
changing its own Rp. v0.9.2 (r320-r326) also probed once at every attach, Rd off
for 3-7 ms, on charger-only power too. One charger there makes the meter restart
over and over; with **BACK** held, which skipped the probe, it starts (v0.9.2
bench). A device already plugged in is now found by its PD messages.

The probe never runs during a sink session, a stored-target boot, a cable read
or a D+/D- trigger. If another Rd loads the line, the meter's own stays off
(latched) until the device or the charger leaves, even if the device never talks
PD:

- SWITCHES0 loses only PDWN1/PDWN2; the receiver keeps running and its FIFO is
  not flushed, so the rest of the negotiation is still read.
- **A plug the other way round** (r323): the meter has one CC through, the
  charger's. A flipped device plug puts its Ra/VCONN pin there and the device's
  CC on the other one, so no PD is possible. Four bench plug-ins read level 1
  under a 3 A Rp, before and after the release; the real ones read 2, then 3.
  r320/r322 took that for a device, stayed off, and VBUS (5.09 V just before
  the release) was gone within a second. With r323 Rd stayed on
  and VBUS went all the same, four of four, 210-390 ms after the detection: the
  charger cuts it, no firmware can keep it. Two Rd cannot
  read that low, so now Rd stays on without a probe, PD SNIFFER shows **FLIP
  PLUG**, and the log says `low load, Rd stays st0=`, then `VBUS lost|stays
  <mv> t=<ms>`.
- **Started with a flipped plug, no PC** (r324): the charger is off, so only a
  device that feeds VBUS itself keeps the meter on (one bench start: 5.28 V and
  D+/D- at 0 V, the charger gives 5.1 V and 2.7 V; most likely a phone). Both
  CCs then carry an Rp (level 1 and 1), and the listener waits: 250 ms of that
  show **FLIP PLUG** (bench-verified with a phone; an iron cannot feed VBUS, the
  meter just goes dark). On PC power a low load at the attach
  shows it once VBUS has been missing for 2 s (r327, seen with Rd on).
- **A flipped plug without an e-marker** (r351, tried on the bench, seen in the log): a 3 A cable has no
  Ra, so the charger's CC reads as if nothing were plugged in. The device is on the
  other CC, and the FUSB302 sees that one too (r324's bench start read the phone's
  Rp there). Every 500 ms, with the line quiet, the listener measures it: first
  with Rd on (a level = the device's own Rp), then with the FUSB302's 80 uA Rp
  instead of Rd (Rd ~0.41 V, Ra ~0.08 V, nothing > 2.1 V). An Rd or Rp there twice
  in a row shows **FLIP PLUG**. The charger's CC keeps the meter's Rd in every write,
  so this also runs on charger-only power; the receiver is deaf for ~4 ms
  (calculated). Log: `[pd] auto: other CC rd|rp|ra|open st0=<with Rd>,<with Rp>`
  on a change. Not while a D+/D- trigger or a sink session runs. Known limit: an e-marked
  cable between charger and meter puts its own Ra on that CC, which hides the
  device's Rd (`ra`). For that case PD SNIFFER, while it waits for a device, says
  **DEVICE PLUGGED IN? TRY FLIPPING THE PLUG** (r352).
- **FLIP PLUG** (r325) is in the title bar of every screen and stays until the
  CC has read otherwise for 250 ms or the meter lets a device's PD through. The phone's own messages on the other CC do not end it.
- **The device's contract** (r326): its Request, the source's Accept and PS_RDY.
  OVERVIEW's PROTOCOL strip shows it like the meter's own (`PD 3.0 9.000V
  3.000A`), a PPS device's every step included; `PD DEVICE` when the Request was
  not heard. A Hard Reset, the device or the charger leaving clears it; a Reject
  or Wait keeps the old one. Meanwhile TRIGGER and every page it opens show
  **DISABLED / DEVICE CONNECTED** and the contract, OK does nothing there. A
  device that never talks PD leaves the pages as they were.
- After a probe the load must look like one Rd: the level the meter's Rd alone
  gave, or level 2/3 and higher than before. Otherwise Rd goes back on
  (`cc=low`). A device's message still releases Rd.
- No VBUS for 2 s and no message heard: back to listening (r323).
- Without giving up the CPU it checks the released CC: two equal quiet STATUS0
  samples, so Rd is off for ~3 ms (calculated for 100 kHz I2C; ~7 ms at worst,
  with traffic on the line; the r320 bench log shows 4.7-5.5 ms). No device
  Rd: Rd goes back on and the listener continues. Only after a device's message, an open CC with VBUS above 5.5 V
  keeps Rd off for 400 ms, so the charger ends the old contract.
- **PD SNIFFER** shows the messages, the offer heard before the switch included.
  The newest seven are on screen, the newest 64 are kept (r349): with more than
  seven, OK starts scrolling, LEFT goes to older and RIGHT to newer messages (held:
  ten a second), OK or BACK returns to the live list. New messages do not move a
  scrolled view; its place is shown as `12-18/27`. The device or the charger
  leaving ends the scrolling. The live list is drawn in place, at most five times
  a second (r350).
  PROFILES and CABLE show **PASSTHROUGH: SINK OFF**. PD requests (pages and
  console) are refused, never queued. Once the device talks PD (or VBUS was
  already raised) the D+/D- triggers answer **PD BUSY**, and one already running
  lets go of the lines.
- **A received Hard Reset leaves the FUSB302 deaf until RESET.PD_RESET** (r322,
  every receiver start writes it; bench-verified). Seen with r320 and a PD iron: its first Hard
  Reset was noticed, after it no message at all, while the CC levels and the
  configuration read fine; power switching, RX_FLUSH, an MCU reset and an app
  update did not help. A sink session (which writes PD_RESET) did.
- A Hard Reset, an overrun or another receive error restarts the receiver with
  Rd off; after five in a row the meter goes back to listening.
- CC open for 30 ms (device gone): Rd stays off for 400 ms, so the charger
  sees the detach and drops a raised voltage, then the listener starts again.
  On charger-only power VBUS goes off with it: the meter reboots into the
  listener. No Rp for 300 ms (charger gone): straight back to listening.
- An MCU-only reset (console `reboot`, app update) leaves the FUSB302 powered
  with its registers, and nothing before the PD task writes them. The listener
  reads SWITCHES0 first: Rd found off means a latched passthrough, which goes on
  without Rd coming back (**BACK** held: Rd comes back). A stored-target sink
  boot and any power-up start with Rd on.
- Known limits: a plain Rd load (no PD) is noticed only when it is plugged in
  while a PC is connected. It then latches the passthrough, so the meter cannot
  request PD voltages. Otherwise the meter's Rd stays on next to it, and a PD
  voltage the meter requests reaches that load too. A default-current Rp under two Rd reads ~0.2 V, at the edge of what
  the FUSB302 sees as a source, so a device attached before the meter starts
  may go unnoticed there.
- Log: `[pd] auto: probe drop|heard, Rd released|Rd restored|detach
  cc=<rd|low|open|none|?> st0=<before>><after> vbus= wait=<us> off=<us>` (`off` runs
  until Rd was back, or until the decision to keep it off), then `device gone` /
  `source gone` and `end, Rd back on, heard=<messages>`. While it runs:
  `[pd] auto: rx <n> <message> hdr=` (no GoodCRC, up to n = 60) and what stopped
  the receiver, e.g. `Hard Reset on the line`.

**Forced at boot.** Some chargers may not attach with the meter's Rd in
parallel with the device's; for those the SETTINGS screen's **PD PASSTHROUGH** row selects
kws-x1's receive-only passthrough sniffer for the next boot: the meter releases
its CC pull-downs (Rd), listens
on the CC line it shares with the downstream device without ever transmitting
or acknowledging, and the **PD SNIFFER** screen shows the messages (the last
seven, OK scrolls back)
(head `SNIFF CC<n> RP<level> M:<count>`). Bench-verified with a charger and a
downstream PD sink (9/15/20 V contracts heard).

- Rd is released first and verified, then the sniffer starts on the CC that
  carries an Rd-loaded Rp.
- With no Rp (nothing plugged in, meter on PC power) or a source without a
  device and without VBUS, it waits with Rd off and retries every 100 ms:
  **SNIFF WAIT SOURCE** / **SNIFF WAIT DEVICE**.
- **Sink fallback**: a source with VBUS on and no device Rd is the charger-only
  case, where releasing Rd would cut the meter's own power; Rd is restored at
  once and the normal PD flow runs for this boot (automatic passthrough
  included). The main loop waits up to 300 ms for the sniffer's first decision,
  so Rd is off only for ~25 ms in that case.
- Holding **BACK** at plug-in skips passthrough for that boot.
- A runtime error parks the sniffer with Rd still off: **SNIFFER STOPPED -
  REBOOT**. The meter and accelerometer keep running.
- Console `pp` toggles PD PASSTHROUGH.
- **Known limit:** on external power with the charger attached at boot and no
  device, the FUSB302's power-on Rd has already made the charger turn VBUS on,
  which looks exactly like charger-only power, so the boot falls back to the
  sink. Attach the device first, or the charger after boot.

## Protocol detection (DETECTION screen)

The PD, PPS and AVS rows are the offer the boot listener heard; they need no run.
OK, then OK again, asks for the D+/D− protocols one after the other, with the
trigger pages' own entries, exchanges and exits (`trigger-core/src/detect.rs`,
`firmware/src/qc_task/detect.rs`):

| Step | Request | Counts as found |
|---|---|---|
| QC 2.0 | 9, 12, 20 V | the output at 9 V for 0.8 s; the row shows every level it went to |
| QC 3.0 | 6, 12, 14, 20 V in 0.2 V steps | the output at 6 V for 0.8 s; asked twice when QC 2.0 works. The row shows the highest voltage reached; the climb ends where the output stays put for 2.5 s |
| AFC | 9, 12 V | the output at 9 V for 0.8 s; the row shows every level it went to |
| FCP | 9 V | the output at 9 V for 0.8 s; the row shows the levels the charger lists, which are not all requested |
| SCP | 5.5 V | the charger's list of its range |
| UFCS | 5 V | the charger's list of its range |

Between two steps the lines are released and VBUS has to be at 5 V for 1 s. A charger
that cuts its output gets 15 s to come back, and the step a second try. The run ends
on over 100 mA at the output for 0.5 s, an output more than 1.5 V above the
voltage asked for (10.5 V for requests up to 9 V, 21.5 V for 20 V), a PD session, BACK, or any other
trigger request.

UFCS comes last (r370): a bench charger cut its output for about 0.7 s on a UFCS
handshake after an AFC one (8 of 8; 0 of 15 without AFC), until it restarted. Such a cut
restarts a tester on charger power; the second try follows once the output is back.

**Restarts (r370).** The run is kept in flash sectors 20 and 21 (Storage below), so a
restart does not lose it. A step, and every further voltage within one, is written and read
back *before* the lines are driven; without that record nothing is asked (`STOPPED:
FLASH ERROR`). At boot an unfinished run uses up one try in flash first, then DETECTION
opens, counts down 3 s (BACK stops) and goes on, unless a PD device or a load over 20 mA is
there. A step is begun twice at most, restarts included, then reads `OUTPUT CUT`; so
the run always ends. Levels reached before a restart are kept. A finished run is not shown
again after a restart.

Rows: `NO` = no answer; `NO 9V` = answered, the output did not follow; `ERROR` = the
exchange broke off twice; `OUTPUT CUT` = VBUS went away twice. APPLE is the
current the charger's divider on the idle lines stands for, read before the first step
(D+/D−): 2.7/2.7 V = 2.4 A, 2.7/2.0 V = 2.1 A, 2.0/2.7 V = 1 A, 2.0/2.0 V = 0.5 A. A
port with D+ and D− shorted or open has none (`NO`).

DCP (r370): `1.2V` = the charger holds both idle lines at 1.2 V; `BC1.2 SHORT` = D−
followed D+ in the QC 2.0 handshake, a dedicated charging port; `NO` = it did not.

Limits: VOOC/SuperVOOC and QC 3+ are not tried. In a PD contract the
screen offers the PD ACTIVE reboot, as the trigger pages do.

## Legacy fast-charge triggers (D+/D−)

All of these run through the data-line front end: **PA5 (DAC2) drives D+ and
PA4 (DAC1) drives D− via 100 Ω; PA3/PA2 read D+/D− via 1 kΩ on ADC3** (kept
off ADC1 so the timing-critical reads never collide with ripple bursts).
Levels are VDDA-ratiometric DAC codes (0.6 V ≈ 745, 3.3 V = 4095).
**Release = DAC channel power-down**, not pad-mode switching: the DAC output
buffer drives its pad in every GPIO mode on this part. The QC/AFC task is the
only ADC3 reader; it publishes D+/D− at ~20 Hz for the overview and the PC
link.

Every result is checked closed-loop against the TPA626 bus voltage: FOLLOWED /
IGNORED per request. Failures are named on the page: `NODCP` (the DCP short
was never seen), `NOENTRY` (seen, never released), `NO VBUS`, `PD BUSY`,
`SILENT`, `WIRE`, `REFUSED`, `NOT OFFERED`, `NOT FCP`, `NO SCP/FCP`, `PROTECT`,
`READBACK`, `NO SETPOINT`.

### QC 2.0 / QC 3.0

- **Entry**: D+ held at 0.6 V, D− released; the charger shorts D− to D+ during
  its glitch window and then pulls it low to accept requests.
- **QC2**: 5 / 9 / 12 / 20 V rows.
- **QC3 continuous mode**: 3.6–20 V in the protocol's native 200 mV steps; each
  1 ms pulse (Up = both High, Down = both Mid) moves the output one step.
  After entering QC3 the firmware waits 200 ms (slow chargers take up to ~60 ms
  to switch mode), then **verifies VBUS** after it settles and corrects up to
  5 lost pulses when it is ≥150 mV off, learning the charger's own offset (some
  sit ~50 mV under target). If a correction runs out, the counted position is
  resynced to the measured VBUS. The QC3 page shows the counted setpoint.
  LEFT/RIGHT repeat while held (500 ms delay, then every 100 ms).
- **Leaving continuous mode** holds the 5 V pair long enough to outlast the
  pulse filter before the next request.

### Samsung AFC

After the DCP handshake, D+ stays at 0.6 V and a single-wire exchange runs on
D− (160 µs UI, DWT cycle-counter timing, a 1.8 V ping level, cached DAC codes).
Rows 5 / 9 / 12 V; 5 V is the stop. The request is repeated until VBUS follows
(up to 10 exchanges, one per 50 ms tick), as Samsung's own driver does.

- **9 V** = byte `0x46`, **12 V** = byte `0x79` (12 V / 2.1 A in the AFC
  V_I_Byte layout: high nibble = voltage code, low nibble = current code). A
  bench Samsung charger echoes only `0x79` for 12 V and stays silent after
  every other `0x7X`.
- If an adapter answers with a capability list, the firmware re-sends the
  list's byte for the target voltage, or reports `NOT OFFERED`. (This path
  follows Samsung's MUIC driver logic; no list-sending adapter has been on the
  bench yet.)
- A FAIL row shows the highest D− level the receive windows saw (`AFC FAIL
  SILENT 120mV` = nothing answered).
- Console `ar` then `A12` scans all 16 bytes for a voltage with a raw D− edge
  log; useful when a charger refuses (e.g. it offers 12 V only at a lower
  current).
- The 12 V byte is an fnb58 extension of the vendored `single-wire-protocols`
  crate (`vendor/single-wire-protocols`, `V12_CURRENT_CODE` in `src/afc.rs`);
  upstream defines only 5 V and 9 V.

### Huawei FCP / SCP

Both run on the AFC PHY (the same D− transport) with the vendored
`single-wire-protocols` wire layer (160 µs UI, odd-parity MSB-first bytes,
CRC-8 poly 0x39, ACK 0x08 / NACK 0x03, three attempts per read; a damaged or
missing write reply is retried, a NACK is not). The trigger logic is
`trigger-core/src/single_wire.rs`, host-tested at the wire level.

- **Entry** is Huawei's `sc8545` sequence: lines released, D+ 0.6 V (BC1.2
  VDP_SRC), wait for the charger to short and then release D−, 80 ms settle,
  first ping. Console `Fd` switches the exchange's D+ to 2.8 V (VDP_SRC_SCP,
  as kws-x1) for an adapter that stays silent; it is opt-in.
- **FCP**: reads the listed levels (0x21, 0x30…, 100 mV units) and power
  (0x22); a request (5/9/12 V rows; a listed level within 600 mV serves a row)
  clears status, writes the voltage, reads it back and enables the output. A
  row the adapter does not list ends `NOT OFFERED` before any write.
- **SCP**: reads Type0 (0x7e) or legacy type B (0x80/0x81), then the ratings;
  enables protocol mode with a 2 s watchdog, writes the bounds and the
  setpoint (target clamped to the ratings, snapped to the adapter's step, 2 A
  limit capped by the current and power ratings). A **keepalive** reads the
  control, watchdog and fault registers every 500 ms (one per 50 ms tick); a
  mismatch is `PROTECT`. An adapter that is not programmable SCP falls back to
  FCP on the same link (`SCP>FCP`, `VIA FCP`).
- **Not done**: SCP authentication (some adapters allow more than 10 V only
  after it) and current-limit editing.
- Some USB-A chargers lock their fast charge until replug after being probed
  for FCP/SCP.

## Meter and calibration

The TPA626 runs with CAL = 2048 on the 10 mΩ shunt: 250 µA per current count,
a **±8.19 A** span (0–7 A with margin), 1.25 mV bus LSB, AVG = 64
(AVG = 4 while the PC link streams, for a 10 ms poll). Power is computed in firmware from the calibrated V × I; the meter works in both directions and shows current
as a magnitude. The arrow at the right of OVERVIEW's PROTOCOL strip (r342; a
glint runs along it) gives the direction through the tester: right = from the plug (V_IN) to the receptacle (V_OUT) with
the screen upright, turned with the screen when it rotates, none at `0.000A`.
Positive readings run V_IN to V_OUT (`POSITIVE_IS_RIGHT` in
`settings-core/src/flow.rs`; bench-verified). The meter is polled on a 200 ms clock (not per loop pass) so
heavy screens cannot starve it.

**Calibration (CALIBRATION screen)**: the landing card shows the applied offsets and
gains with the live reading. OK picks a page:

- **VOLTAGE**: short the input, OK takes the offset (RIGHT skips it and keeps
  the applied one); then apply ≥ 4 V and walk the entered value to a reference
  meter, OK applies and saves. LEFT/RIGHT step 1 mV; held, 10 mV at a time, and
  after ten of those 100 mV ten times a second (1 V/s). Release to go slow again.
- **CURRENT**: no load, OK takes the offset (refused above 20 mA); then a
  steady load ≥ 0.5 A, walk to the reference the same way (1 mA, 10 mA, then 1 A/s), OK
  applies and saves.

Gain corrections are ppm, refused beyond ±5 %. Calibration applies to the
display, the recorder, the energy totals and the PC-link stream; the protocol
paths stay raw. Console `c` prints the applied fields and the raw registers.
Do the voltage gain at low current (board-level shunt drop).

## Ripple scope

A port of kws-x1's ripple tab. Analysis is the host-tested `ripple-core` crate
(statistics, rising-edge trigger with hysteresis, 112-column min/max envelope,
DC-removed RMS, smoothed peak-to-peak, Hann-windowed FFT with 224 bars behind
the trace and 3 labelled peaks, 9 AUTO/LOCK mV/div scales, 5 timebases
20–500 µs/div).

- **Acquisition**: PA6 on **ADC1 + DMA1 channel 1**, shared with the internal
  channels. The AT32F403A gives ADC2 no DMA request (RM Table 9-5) and ADC3
  cannot see PA6, and the chip runs the fixed DMA request mapping. The
  ratiometric reference is ADC1's own VREFINT read before each burst.
- **Front end**: a diode clamp with a 100 k pull-up that idles at ≈1.8 V; the
  analysis is mean-centred, so the bias drops out. Voltages are pin-referred
  and deliberately not bus-calibrated (as kws-x1).
- **Deviations** (hardware-forced): no PGA (gain 1); the AT32's 8 discrete
  sample windows replace the HC32's free cycle count; 2-px envelope bars; a
  numbered peak list; no long-press reset.
- **Buttons**: OK cycles the focus (time → scale → run/hold), LEFT/RIGHT adjust,
  BACK closes. A hold lasts only while the screen shows.
- Console: a `[ripple] tb= pp= rms= mn= mx= tr=` line on the 2 s heartbeat
  while the screen is shown; failures log with a register dump.

## Storage (W25Q128)

| Sectors (4 KiB) | Contents |
|---|---|
| 0–17 | Settings store (rotating records) |
| 18–19 | Energy journal (two-sector pair) |
| 20–21 | Detection run (r370) |
| 22–49 | Free |
| 50 | Offline recorder meta (r370; 20 before) |
| 51–4095 | Offline recorder samples (r370; 21–4095 before) |

The stock firmware's littlefs lived on this chip; the regions are claimed (and
erased) on first use.

**Settings store**: a port of kws-x1's rotating-record scheme (record format in
`settings-core`): a sector is claimed with `KWST` at its base, 8-byte
`[word, !word]` records append after the claim, the scan walks claims
oldest-first with the later record winning, and only the newest sector ever
has room. Since r365 the 18 sectors are a ring: one stays unclaimed and marks
the end, and the save that finds the newest sector full (about one in 507)
erases the oldest one and goes on there, writing the claim word last so a power
cut keeps the old settings. Before r365 saving stopped after about 9,200 records.
The
settings word: idle-dim minutes in bits 5..0 (0/1/2/5/10), the PC link's
**K2** flag in bit 6 (zero = FNB58; r357), the idle screen
**off** flag in bit 7 (zero = 20 %; firmware that does not know bit 6 or 7 skips the dim
time of a record with it set and keeps an earlier one), energy-save index in bits 10..8,
PD PASSTHROUGH in bit 11, REC interval index in bits 14..12, the
button-click **mute** flag in bit 15 (zero = click on, so old records keep the
click), the one-shot boot target in bits 16..29, and the motion-wake **off**
flag in bit 30 (zero = on). Calibration fields ride
beside it as separate tagged records.

**Energy journal**: kws-x1's `energy_store` durability core ("EN02" pair,
sequence + word complements + COMMIT records, power-cut recovery past torn
records). The ENERGY SAVE setting picks the checkpoint interval: OFF (RAM only)
or 5/10/30/60 s. The ENERGY screen shows CHARGE (Ah), ENERGY (Wh) and TIME; OK
resets them.

**Detection run** (`trigger-core/src/detect_log.rs`): 64-byte records with a CRC-32, each
the whole state (results so far, step, try). One sector per run, the two taking turns; the
newest valid record counts. A new run erases the other sector, so the last run's stays
until then.

**Offline recorder (RECORDER screen)**: calibrated V/I samples, 4 bytes each (u16
mV, u16 mA, little-endian), 1024 per sector: 4,142,080 samples (~48 days at
1 s). The interval (SETTINGS: RECORD INTERVAL, 1-2-3-5-10-20-30-60 s) is captured at START;
RESUME keeps the log's own interval, so a log is single-interval. A log
interrupted by power loss (no `FEND` mark in the meta) resumes automatically at
boot. CLEAR erases the meta, then one used sector per main-loop tick (UI stays
live).

Meta sector, format version 3 (r370, `settings-core/src/rec_log.rs`):

| Offset | Content |
|---|---|
| 0..3 | `FNRL` |
| 4 | version the log was started with (1 to 3) |
| 5 | interval, seconds |
| 6..7 | 0 |
| 8..11 | `FEND` after an explicit stop, else blank |
| 12 | 2 or 3 = the marks are valid; blank in a version 1 log |
| 13 | in an old log: not blank = its first sectors are copied |
| 14..15 | blank |
| 16..4060 | marks: one bit per 128 samples, lowest bit first, cleared once they are written |

At boot the marks give the count to 128 samples and a scan of the next 128 gives
the rest. The next sample sector is erased before the mark that completes a
sector, so that scan never meets old data.

Samples start at sector 4066, go up to 4095 and continue in 51..4065. So the move of a
version 1 or 2 log (meta in 20, samples from 21) leaves samples from sector 51 on where they
are and copies only the first 30 sectors, 21–50, to 4066–4095:
copy, note that in the old meta, write the new meta, retire the old one. One sector per
main-loop tick after the first boot (`REC MOVING`), and a power cut at any point is taken up
at the next boot. A log too long for the smaller area loses its newest samples, which the
console says. A failed move (`REC MOVE FAILED`) leaves the old log alone and is tried again
at the next boot; until it is done, no detection run can start.

Firmware before r370 does not see a version 3 log. A log it starts in the old place
wins at the next boot of r370, and replaces the version 3 one.

Export: console `ri` / `rd <first> <count>`, or
`python tools/fnb58-rec-export.py out.csv` (columns t_s, v_v, a_a, w_w).

**GRAPH** history is RAM only: one-second averages for 10 minutes (1/2/5/10 min
windows; power, voltage or current trace; auto-scaled full scale). An empty
second is a blank column.

## I²C driver: waiting for the bus before START

Firmware images used to fail their first bus transfers deterministically per
build. The cause was in the HAL driver: a transfer returns as soon as it has
*requested* its STOP; a START requested at the exact instant the controller
completes that STOP is dropped, and after the second such loss the controller
issues no START at all until reset. Which transfer pairs hit that instant is a
sub-microsecond property of the code layout, hence "deterministic per image".
The fix, `I2c::wait_bus_free`, waits for the controller's BUSY flag to clear
(its own STOP seen) before every first START. `cargo build --features
i2c-trace` adds a transfer trace (console `z`/`z2`) and a start-delay knob
(`y<n>`) used to prove it; release builds leave them out.

## Console (USB CDC, 115200 8N1)

The boot log is replayed when a host connects. Each command is a line
(`<cmd>` + Enter) and is echoed as `[flash] cmd: …` first. The console queue is
non-blocking: a slow host delays lines instead of losing them. Log lines are
built with truncating `push_*` helpers, so an over-long line is cut, never a
panic.

| Command | Action |
|---|---|
| `x` | advance one screen (remote navigation) |
| `T`, `T0`…`T7` | open the TRIGGER picker, or a protocol page by its picker row |
| `T9`, `D`, `D0` | open DETECTION; start / stop its run (results as `[det]` lines) |
| `shot` | stream a screenshot of the current screen (see below) |
| `P<mV>` | PD fixed request (an advertised voltage) |
| `W<mV>[,<mA>]` | PD PPS request |
| `V<mV>` | PD SPR AVS request |
| `q` | dump the charger's raw Source_Capabilities words |
| `K`, `Kp` | CABLE e-marker read; print the section map |
| `Q5` `Q9` `Q12` `Q20` | QC2 request |
| `C<mV>` | QC3 continuous-mode target (e.g. `C9000`) |
| `A5` `A9` `A12` | AFC request (`A5` stops) |
| `ar` | AFC byte scan for the next `A…` request |
| `F5` `F9` `F12` | Huawei FCP request (`F5` stops) |
| `S<mV>` | Huawei SCP setpoint (`S5000` stops) |
| `Fd` | toggle the FCP/SCP D+ level (0.6 V / 2.8 V) |
| `af` `ad` `ap` | AFC diagnostics: handshake commit, direct entry, ping-width sweep |
| `c` | applied calibration and raw meter registers |
| `pp` | toggle PD PASSTHROUGH (saved) |
| `pl` | toggle PC PROTOCOL, FNB58 or K2 (saved; the COM port changes) |
| `bt` | toggle the button click (saved) |
| `b` | toggle the idle screen now (20 % or off, as IDLE SCREEN is set) |
| `a`, `rs`, `r2`, `m` | ADC pin scan, ripple DMA burst checks, DMA engine test |
| `ri`, `rd <first> <count>` | recorder info / hex dump |
| `i`, `f<sector>` | W25Q128 JEDEC ID, 4 KiB sector dump |
| `reboot` | soft reset into the app |
| `run-bootloader` | soft reset into the USB bootloader |
| `z` `z2` `y<n>` | I²C trace and start delay (`i2c-trace` builds only) |

## PC link (OpenFNB58 or WITRN K2 protocol)

The running tester is one USB device, `2E3C:5558` (the stock FNB58's id), with
two functions that work at the same time (r353, `firmware/c/fnb58_composite.c`):

| Interface | Function | Endpoints |
|---|---|---|
| 0, 1 | CDC console (a COM port) | `0x82`, `0x81`/`0x01` |
| 2 | HID, the stock FNB58's PC link | `0x83`/`0x03`, 64-byte reports |

So the console, screenshots and flashing work while OpenFNB58 shows live data.
The bootloader is a separate device (`2E3C:5740`), so it has its own COM port.
Up to v0.9.8 the console also had that id, and the PC link needed BACK held at
plug-in and had no console.

The wire protocol is the one [OpenFNB58](https://github.com/yeckel/OpenFNB58)
implements (its `fnb58.py` and Qt app work unmodified): host commands are
64-byte reports `AA <cmd> … CRC8` (CRC-8 poly 0x39 init 0x42 over bytes 1–62,
in byte 63): `81` INIT1, `82` INIT2, `83` POLL. The stream starts at the first
of these and stops 5 s after the last one (OpenFNB58 polls about once a second;
log `[pclink] stream on` / `off`): 25 reports/s of `AA 04` + 4 × 15-byte
samples: voltage u32/100 000 V, current u32/100 000 A, D+ u16/1000 V, D−
u16/1000 V, an unknown byte (0), temperature u16/10 °C. While it streams the
meter is polled every 10 ms with AVG = 4 (so the on-screen readings are a
little noisier). Voltage and current are calibrated; current has no sign (r354),
so both directions read as on the screen; temperature is the MCU's internal die
sensor (VREFINT corrected); D+/D− come from the ADC3 taps. Trigger commands
(`85`/`86`) are accepted and ignored.

Windows pitfall: if WinUSB/libusb was ever bound to `2E3C:5558`, hidapi sees
nothing; uninstall the device and driver, then replug.

### As a WITRN K2 (r357)

SETTINGS > **PC PROTOCOL** = K2 (saved, applied at once: the tester leaves USB
for 0.5 s) makes the same composite device `0716:5060`, "WITRN.K2", for the K2's
PC programs, such as
[witrn_pd_sniffer](https://github.com/JohnScotttt/witrn_pd_sniffer). The console
keeps working but gets another COM port, since Windows ties it to the USB id.
OpenFNB58 finds the tester only with the setting at FNB58. The code is
`firmware/src/pc_link.rs`; the reports are in `trigger-core/src/witrn.rs`.

The open-source K2 programs only read. WITRN's own PC program (V1.0.4) finds a
meter by manufacturer and product name, so the HID interface is named `WITRN.K2`
too, and then asks for the serial number and version with memory-read commands;
these are not answered. 64-byte reports, little endian:

| Bytes | Measurement, 100/s |
|---|---|
| 0–1, 8–9 | `FF 55`, `1A 34` |
| 2–5 | a clock (here ms since boot) |
| 14, 18 | f32 Ah, Wh (the ENERGY screen's totals) |
| 22, 26 | u32 s: since the energy reset, since boot |
| 30, 34 | f32 D+, D− in V |
| 38, 42 | f32 °C, inside and external sensor (both the MCU's die) |
| 46, 50 | f32 V, A (the size only, as on the screen) |
| 55, 56 | CC1, CC2 in 0.1 V: **not measured**, the typical voltage of the charger's Rp level the FUSB302 last saw |
| 62, 63 | sums of bytes 8–61 and 0–61 |

| Bytes | PD message, as it is heard |
|---|---|
| 0 | `FE` |
| 1 | message length + 1 |
| 2 | `E0` SOP, `C0` SOP', `A0` SOP'' (`80`, `60` their debug forms) |
| 3… | header and data, without the CRC |

PD messages come from the passthrough sniffer, from the boot listener (the
charger repeats its offer until something answers) and from the tester's own
contract, its messages included. Missing: the GoodCRCs the FUSB302 sends by
itself, and Hard Resets. The host has no known command to make a K2 send PD, so
there is none here.

The stream runs while the PC takes the reports (Windows may do that with no
program open) and stops 1 s after the last one; the meter averages less
meanwhile, as in the FNB58's stream.

## Screenshot tool

The panel cannot be read back, so the console `shot` command forces a full
repaint of the current screen with the LCD's capture sink on and streams one
line per draw primitive (`F x0 y0 x1 y1 cccc` fills, `C x y s fg bg hh`
glyphs), ending with `[shot] done`. `tools/fnb58-shot.py` replays the stream
into a 320×240 PNG:

```sh
python tools/fnb58-shot.py out.png    # pip install pyserial
```

Navigate first (buttons, or console `x` / `T<n>`). A PD exchange in flight
refuses the shot (`[shot] refused: pd busy`). The tool carries its own copy of
the 5×7 font (printable ASCII and the degree sign); keep it in sync with
`lcd.rs` when glyphs are added.

The README's screenshots are rendered without hardware by `tools/docs-shots`,
which compiles the firmware's real `ui.rs` against a recording fake of the LCD
and sets the firmware's state to a realistic bench scene
(`cargo run --manifest-path tools/docs-shots/Cargo.toml -- docs/screens`).

## Build

```sh
./make-bin.sh rNNN          # cargo build --release + rust-objcopy (Git Bash)
                            # -> fnb58-bl-rNNN.bin   (bootloader, <= 16 KiB guard, padded)
                            # -> fnb58-app-rNNN.bin  (firmware, linked at 0x08004000)
                            # -> fnb58-full-rNNN.bin (1 MiB install image, trailer embedded) + md5s
python tools/make-bin-dev.py  # Windows-native twin for test builds: fnb58-{bl,app,full}-dev.bin
```

`build.rs` needs the Arm GNU toolchain and the ArteryTek AT32F403A/407
firmware library for the vendor C USB stack (`ARM_GCC_BIN`, `AT32_FW_LIB`;
fallbacks `../armgcc` and a sibling `AT32F403A_407_Firmware_Library`). The HAL
is a git dependency pinned to a revision. The build tag shown on the SETTINGS screen
is `BUILD` in `firmware/src/main.rs`. GitHub Actions builds every push and
uploads the bins and ELFs as an artifact.

## Flash layout and bootloader

| Region | Range | Contents |
|---|---|---|
| Bootloader | 0x08000000..0x08004000 | `bootloader/`: USB CDC update port (16 KiB slot, ~12 KiB used) |
| App | 0x08004000..0x080FF800 | this firmware (`firmware/memory.x`) |
| Trailer | 0x080FF800..0x08100000 | image-valid metadata: magic `FNB5`, size, CRC-32, ~CRC |

The bootloader jumps to the app only when the trailer's CRC matches the app
bytes in flash **and** the vector table fits this layout (SP in SRAM, Thumb
reset vector within 4 KiB past 0x08004000); otherwise it stays in update mode,
so a foreign or half-written image can never hang it. The app sets `VTOR` to
its base first thing. The bootloader's own sectors are hard-refused by its
flash driver, and the trailer is written only after the device's CRC of the
written region matches the host's, so an interrupted upload always leaves
update mode reachable.

The bootloader runs the vendor CDC stack (2E3C:5740; the app is 2E3C:5558)
and serves a text protocol: `INFO` / `BEGIN <size>` / back-to-back
2056-byte CRC-checked blocks, one per 2 KiB sector / `COMMIT <size> <crc8>` /
`RESET`; every failure is a `[bl] ERR` / `[bl] NAK` line. The app enters it on
`run-bootloader` by setting a battery-domain cookie (BPR DT2 = 0xB007) and
soft-resetting; holding OK at power-on enters it by hand.

### App update (USB bootloader)

```sh
python tools/fnb58-flash.py fnb58-app-rNNN.bin   # pip install pyserial
```

The flasher sends `run-bootloader` itself if the app is running, waits for the
bootloader's own COM port, and writes nothing
until the device answers `INFO` with a `[bl]` line. It reads the app base from
that line and refuses an image whose reset vector is not within 4 KiB past it:
an app linked for another layout would pass every CRC and never boot.
`--adopt fnb58-app-rNNN.bin` writes a trailer for an app installed by other
means; `--info-only` just queries.

### Mask-ROM DFU (bootloader changes, recovery)

**BOOT0 (pin 44) high at power-on**: the AT32 mask ROM enumerates as a DfuSe
device (2E3C:DF11, needs the WinUSB driver). It cannot be erased, so this path
always works. BOOT0 is brought out to the pad marked `B` just left of the MCU,
next to a 3.3 V pad marked `V`: shorting the two while plugging the micro-USB
PC port into the PC is enough to enter the ROM bootloader, nothing has to be
soldered. The DFU device appears only on the PC port, not on the power
input/output ports.

![FNB58 PCB: the B (BOOT0) and V pads left of the AT32 MCU, outlined in red](docs/images/boot0-pad.jpg)

```sh
python tools/fnb58-dfu.py fnb58-full-rNNN.bin   # pip install libusb1
```

Before any erase the tool dumps the whole 1 MiB flash to
`fnb58-full-predump-<timestamp>.bin` (checked: valid vector table, bootloader
slot reads back identically twice) and stops without erasing if the chip is
read-protected (FAP). Then it erases the sectors the image covers, programs the
non-blank ones on DFU alt 0 and verifies the whole range. Release BOOT0 and
power-cycle afterwards. The first erase after power-on can report
`errFIRMWARE` once; the tool retries. Flags: `--backup-only`, `--no-backup`,
`--backup-dir`. To roll back, flash a predump image with the same tool.

### First install on a stock FNB58 (read-protected flash)

A stock FNB58 almost certainly has flash access protection (FAP) enabled. The
ROM DFU then refuses to read, erase or program the main flash, and lifting FAP
takes an option-byte erase that **mass-erases the whole chip**. Use Artery's
**Artery ISP Programmer** over the same BOOT0 USB DFU connection (`B` and `V`
pads shorted at power-on): disable the
access protection (this wipes the FNIRSI firmware), then download
`fnb58-full-rNNN.bin` to 0x08000000. From then on use `fnb58-flash.py` for
updates. `tools/fnb58-dfu.py` detects FAP and refuses rather than corrupting
anything.

**There is no way back to stock**: the erase destroys the FNIRSI firmware and
its proprietary USB bootloader, and the vendor `.ufn` update files are useless
without it. Re-flashing this firmware is always possible via BOOT0 DFU, which
is also why SWD is not needed and both images disable SWJ.

## Open items

1. QC3: a load that drags VBUS during verification (untested); the page shows
   the counted setpoint, not the corrected output.
2. SCP authentication and current-limit editing.
3. Ripple at the stock rate: ADC1+ADC2 short-shift interleave on PA6/PA7
   (≈3.4 MSPS at the current clocks — pin note 2).
4. RTC on the 32 kHz crystal.
5. Pin follow-ups: meter VBAT (pin 1); what PA1 (pin 11) is connected to; read
   a Dash cable on PB0; an OTG adapter on PB1; where the RS2228's OE goes; a
   continuity check on PA14. The USART1 (PA9/PA10) Bluetooth link needs a
   BT-equipped unit.
6. USB over the main plug: a MICRO / MAIN / AUTO setting for the RS2228 (pin
   note 3).
