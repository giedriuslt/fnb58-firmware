# fnb58-firmware

Open firmware for the **FNIRSI FNB58** USB tester (Artery AT32F403A),
built on [`embassy-at32`](../at32f403a-embassy-rs) and ported from
[kws-x1-standalone-rs](https://github.com/kralonur/kws-x1-standalone-rs).
Status: **r268 app on the bl10 bootloader** (2026-12-03; the tracked
binaries are still r259, see *Build and flash*) — working USB
CDC console, 320x240 UI with an absolute accelerometer-driven 180°
screen flip (r256) and click feedback (buzzer), live V/A/W meter, an
PD sink flow on the vendored `fusb302-pd` stack (since r282 the boot
does NOT contract: it listens with Rd on and records the charger's
Source_Capabilities without acknowledging them, so QC/AFC/FCP/SCP stay
triggerable over the same USB-C cable; OK on a PD page starts the sink
session for the chosen target), QC2/QC3 and AFC
triggers (AFC verified on a Samsung EP-TA200 since r258, all three
drivable from the console since r259), the ripple scope, the settings
store with calibration, the energy journal and the offline recorder.
The PD passthrough sniffer works since r268 (bench-verified 2026-12-03,
see its section below).

> **Flash layout changed (bl9/bl10).** The bootloader is 16 KiB and the
> app is linked at **0x08004000**. Every app image built before bl9
> (r255 and older, i.e. every untracked `fnb58-app-r1xx/r2xx.bin` up to
> r255) is linked at 0x08010000 and will **not** boot on a bl10 device —
> the flasher refuses it. The tracked binaries are r259 on bl10. See
> *Build and flash*.

## Architecture

- **USB CDC**: the vendor AT32 C stack (usbd_core/cdc_class) compiled
  into the firmware by `build.rs` (`c/fnb58_usb.c` glue). Proven path —
  the hand-rolled Rust USB stack was retired after rounds 1-14.
- **I²C1**: **Rust on the embassy HAL** (r112) — every I²C transaction
  (TPA626 meter, FUSB302 PD) runs through the HAL's `i2c::I2c` driver
  on PB6/PB7; the vendor C i2c code (glue + `i2c_application`
  middleware) is removed from the build.
- **PD**: the **vendored [`fusb302-pd`] crate, unchanged** (r113), with
  `pd-protocol` (Selection/Trial/Limits sink engine) and `usbpd-traits`
  pinned to the revisions kws-x1 ships against. The board supplies
  `pd_phy.rs` (FnbPlatform: power-on baseline, MDAC, VBUS via the
  TPA626; FnbLimits sink policy) and the `GatedBus` over the shared
  I2C1 (one Mutex lease per transaction, transfers spun to completion
  inside their lease). The sink session runs as its own embassy task;
  the UI renders its published view.

[`fusb302-pd`]: https://github.com/kralonur/kws-x1-standalone-rs/tree/master/fusb302-pd
- **LCD**: **Rust on the embassy HAL** (r111, `src/lcd.rs`) — SPI2 +
  GPIO pins driven by the HAL's `Spi`/`OutputPin`, a 1:1 port of the
  proven C driver (same init sequence, 5x7 font, 12 MHz rate); bulk
  pixel data uses the HAL's busy-polled bulk write. The C glue
  (`c/fnb58_lcd.c`) stays compiled but is no longer called.
- **Everything else is Rust** on `embassy-at32`: clocks (192 MHz PLL
  from the 8 MHz HEXT crystal + USB DIV_4), GPIO, EXINT, the UI,
  buttons, console queue, the KXTJ3 accelerometer driver (`kxtj3.rs`,
  screen orientation — see below), and the buzzer (`buzzer.rs`, PA8).
- **Interrupts**: buttons and the FUSB302 INT_N run on EXINT (ISR
  latches a line bit and wakes the main loop via a signal); the main
  loop waits on the doorbell with a 10 ms fallback tick. PD RX reacts
  to INT edges instead of polling blind.

## Hardware pin map (LQFP48, probed on the real board)

Physical pin table — `Side` = where the pin sits on the board (probing
reference). Functions marked ✓ are verified on hardware; **(unverified)**
marks a user observation or inference not yet confirmed; "unclaimed"
pins have no known connection. Notes on the rows marked ¹–⁶ follow the
table.

| Pin | Name | Side | Function |
|-----|------|------|----------|
| 1 | VBAT | Left | ✓ VBAT (DS) — user probe: tied to the supply; must be the 3.3 V rail, not VBUS (VBAT max 3.6 V), see ¹ |
| 2 | PC13 | Left | ✓ FUSB302 INT_N (open-drain, EXINT13 falling) |
| 3 | PC14 / LEXT_IN | Left | ✓ 32 kHz crystal (confirmed present, `lext=1`) |
| 4 | PC15 / LEXT_OUT | Left | ✓ 32 kHz crystal |
| 5 | PD0 / HEXT_IN | Left | ✓ 8 MHz main crystal |
| 6 | PD1 / HEXT_OUT | Left | ✓ 8 MHz main crystal |
| 7 | NRST | Left | reset input |
| 8 | VSSA / VREF− | Left | analog ground |
| 9 | VDDA / VREF+ | Left | analog supply |
| 10 | PA0 / WKUP | Left | unclaimed |
| 11 | PA1 | Left | unclaimed |
| 12 | PA2 | Left | ✓ D− read tap — **ADC3**_IN2 (ADC123_IN2), 1 kΩ from D− (qc/afc line reads + AFC wire sampler) |
| 13 | PA3 | Bottom | ✓ D+ read tap — **ADC3**_IN3 (ADC123_IN3), 1 kΩ from D+ |
| 14 | PA4 | Bottom | ✓ D− drive — DAC1_OUT via 100 Ω (QC levels + AFC single-wire) |
| 15 | PA5 | Bottom | ✓ D+ drive — DAC2_OUT via 100 Ω (QC levels, AFC holds 0.6 V) |
| 16 | PA6 | Bottom | ✓ ripple pickup — ADC1_IN6, diode/~1.8 V clamp + 100 k pull-up node (idles ≈1.79 V) |
| 17 | PA7 | Bottom | ✓ shorted to PA6 (same clamp node; ADC12_IN7 reads the same level, 2026-12-02); purpose **unverified** — likely a second ADC input for interleaved sampling, see ² |
| 18 | PB0 | Bottom | unclaimed |
| 19 | PB1 | Bottom | unclaimed |
| 20 | PB2 / BOOT1 | Bottom | ✓ RS2228 USB-mux SELECT — DUT data lines: undriven = passthrough; also the BOOT1 strap (DS); the other position's purpose is **unknown** (possibly cable/e-marker simulation — a guess), see ³ |
| 21 | PB10 | Bottom | user probe: tied to VCC; purpose **unknown** (strap or pull-up?) — never drive low, see ⁶ |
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
| 34 | PA13 | Right | ✓ W25Q128 flash CS (also SWDIO — see flashing note) |
| 35 | VSS_2 | Right | ground |
| 36 | VDD_2 | Right | digital supply |
| 37 | PA14 | Top | SWCLK at reset; no board connection known — free GPIO once SWJ is disabled (it already is), see ⁵ |
| 38 | PA15 | Top | ✓ LEFT button (to GND, internal pull-up) |
| 39 | PB3 | Top | ✓ LCD backlight — **TMR2 CH2 PWM** (IOMUX TMR2 remap 01; idle-dimmed to 20% after 60 s, r216) |
| 40 | PB4 | Top | ✓ OK button (to GND, internal pull-up) |
| 41 | PB5 | Top | ✓ load-bank MOSFET gate (FET SMD-marked 3400): HIGH = bank ON |
| 42 | PB6 | Top | ✓ I2C1 SCL (TPA626, FUSB302, KXTJ3) |
| 43 | PB7 | Top | ✓ I2C1 SDA |
| 44 | BOOT0 | Top | boot selector: high at reset = USB DFU (flash via BOOT0-high) |
| 45 | PB8 | Top | ✓ RIGHT button (to GND, internal pull-up) |
| 46 | PB9 | Top | ✓ BACK button (to GND, internal pull-up) |
| 47 | VSS_3 | Top | ground |
| 48 | VDD_3 | Top | digital supply |

Still unclaimed: PA0, PA1, PB0, PB1 (pins 10, 11, 18, 19) and PA14
once SWJ is off. **PB5 (pin 41), load-bank FET gate (SMD-marked 3400),
active-high** — driving PB5 high (or enabling a pull-up) turns the
whole 4×20Ω bank ON (~1 A at 5 V, ~5 W). The CDC console is
permanently wired to its own connector (micro-B → PA11/PA12) and never
goes through the RS2228 mux. **Never drive unclaimed pins blindly, and
never pull PB5 up outside deliberate load-bank tests** (r24/25 heated
the board doing exactly that).

### Pin notes (2026-12-02 review)

Sources: the firmware and bootloader code, the vendor AT32F403A_407
firmware library (`../AT32F403A_407_Firmware_Library`), the tester, and
the **AT32F403A datasheet V2.04** (2023-10-17,
<https://www.arterychip.com/download/DS/DS_AT32F403A_V2.04_EN.pdf>;
"DS" below). Short-shift (interleave) timing rules live in the
reference manual, which was not read — those stay **unverified**.

1. **VBAT (pin 1)** — DS pinout: LQFP48 pin 1 is VBAT. User probe: tied
   to the supply, reported as VBUS. DS §2 power supply: VBAT = 1.8–3.6 V,
   fed "from VDD when the external battery or super capacitor is not
   present"; the main-supply absolute maximum is 4.0 V (DS Table 8).
   So it cannot be tied to a 5–20 V VBUS directly — it is almost
   certainly the 3.3 V VDD rail (itself regulated from VBUS), the
   datasheet's no-battery wiring. This matches the code-side evidence:
   the battery-domain `run-bootloader` cookie survives soft resets but
   not power removal. **To confirm:** meter pin 1 to GND with the tester
   powered; expect ≈3.3 V.
2. **PA7 (pin 17) = PA6, interleaved sampling** — the short is
   confirmed on the bench: console `a` read `c6=2238 c7=2242` counts
   (VREFINT 1473 → VDDA ≈ 3.34 V, both ≈ 1.82 V, the clamp node's idle).
   DS pin table: PA6 = ADC12_IN6, PA7 = ADC12_IN7 (both FTa), so ADC1
   and ADC2 can each own a pin of the same node.
   - **Per-ADC limits (DS Table 50)**: fADC 0.6–28 MHz, sampling rate
     fS up to **2 MHz**, total conversion = sample time + 12.5 cycles
     (14–252 cycles; 0.5 µs at 28 MHz), CADC 10 pF. DS §2.16 lists
     "interleaved sample and hold" among the ADC's combined modes.
   - **Two ADCs interleaved = 4 MSPS — consistent with the stock "4 MHz"
     claim.** The vendor library has the mode
     (`adc_combine_mode_select(ADC_ORDINARY_SHORTSHIFT_ONLY_MODE)`,
     ADC1 CTRL1.MSSEL); ADC1's data register carries ADC2's result in
     bits 31:16 (`odt_bit.adc2odt`), and the vendor example moves it
     with ADC1's DMA1 channel 1 as 32-bit words, so ADC2 having no DMA
     request of its own (see *Ripple scope*) is not an obstacle. The
     shift interval and the sample-time limit of short-shift mode are
     RM material — **unverified** (on the STM32F1 analogue: a 7-clock
     shift, sample time under 7 clocks).
   - **What this firmware's clocks allow**: ADCCLK = APB2 /
     {2, 4, 6, 8, 12, 16}, APB2 ≤ 120 MHz (DS block diagram), USB =
     PLL / {1, 1.5, 2, 2.5, 3, 3.5, 4} must be 48 MHz (vendor
     `CRM_ADC_DIV_*` / `CRM_USB_DIV_*`). No USB-compatible PLL frequency
     gives an APB2 of 56 or 112 MHz, so 28 MHz is out of reach while USB
     runs; the best in-spec ADC clock is 24 MHz (today's 192 MHz /
     APB2 96 MHz with ADCDIV 4) → 1.71 MSPS per ADC, **≈3.4 MSPS
     interleaved**. The ripple scope runs ADCDIV 8 (12 MHz) now.
   - **Analog limit (DS Tables 51/52)**: for an error under ¼ LSB at
     fADC = 28 MHz, a 1.5-cycle sample allows RAIN ≤ 0.1 kΩ and 7.5
     cycles ≤ 0.6 kΩ; even 239.5 cycles at 14 MHz allows only 40 kΩ.
     The pickup node is a diode clamp with a 100 k pull-up, so only the
     AC path feeding it can charge the 10 pF sample capacitor at these
     speeds — measure the waveform fidelity before trusting such
     captures.
   - **Verdict**: feasible (≈3.4 MSPS at the current clocks, 4 MSPS only
     with USB off or the ADC above spec), not implemented.
3. **PB2 (pin 20), RS2228 USB-mux SELECT** — DS pin table: PB2 is also
   **BOOT1**, sampled at reset with BOOT0 to pick the boot source, and
   DS footnote 9 suggests pulling it down when booting from flash. BOOT0
   DFU (the boot-code area) works on this unit, which is consistent
   with it reading low at reset. The firmware never drives PB2 (it
   stays a floating input), and the observed default is passthrough
   (the stock FNB58 behavior), so **low/undriven = passthrough** is the
   likely polarity (inferred, not measured). The other position routes
   the DUT data lines to a measurement path into the MCU — NOT a USB
   device connection; its landing pins and purpose are **unknown**
   (cable/e-marker "dash" simulation is the user's guess). Never drive
   PB2 blindly.
4. **PA9/PA10 (pins 30/31)** — DS pin table and Table 3: USART1_TX /
   USART1_RX by default, and the **mask-ROM bootloader's USART1
   interface** (the ROM can be flashed over these two pins as well as
   over USB). That they go to the Bluetooth module on BT-equipped units
   is an inference: this unit has no BT module, the pads are otherwise
   unused, and the protocol is unknown, so this cannot be developed
   here.
5. **PA14 (pin 37), SWCLK** — DS pin table: main function JTCK-SWCLK
   after reset, no default alternate function, plain PA14 once remapped.
   Both the bootloader (`bootloader/src/pins.rs`) and the app
   (`firmware/src/lcd.rs`) set IOMUX `SWJTAG_GMUX = 100` (full SWJ
   disabled) early at boot; PA13 (SWDIO) already serves as the W25Q128
   CS on that basis. So PA14 is a plain GPIO after that, and using it
   costs nothing: recovery is the mask-ROM BOOT0 DFU and the CDC
   bootloader, never SWD. Caveats: from reset until the bootloader's
   remap (milliseconds) the pin is SWCLK with its internal pull-down
   (DS: 60–100 kΩ weak pulls, 70 kΩ typical), so anything attached sees it pulled
   low during boot; and no board connection is known — do a continuity
   check before driving it as an output.
6. **PB10 (pin 21)** — DS pin table: an ordinary 5 V-tolerant GPIO
   (FT), not a supply pin; default functions USART3_TX / I2C2_SCL,
   remaps I2S3_MCK / SPIM_IO0 / TMR2_CH3. User probe (2026-12-02): tied
   to VCC. Nothing in this firmware or the bootloader uses it. Likely
   explanations, none confirmed: an unused pin tied high by the board
   designer; a hardware-variant strap the stock firmware reads (e.g. to
   tell board revisions or BT/non-BT builds apart); or, if the "short"
   is really a low-value resistor, the pull-up of an I2C2/USART3 line
   that is not populated on this unit. **To tell these apart:** with the
   tester unpowered, measure the resistance from pin 21 to pin 24
   (VDD_1) — ~0 Ω is a hard tie, hundreds of ohms to tens of kΩ is a
   pull-up. **Never configure PB10 as a push-pull output driving low**:
   on a hard tie that shorts the 3.3 V rail through the pin.

I2C1 bus device map (0x0E-verified r20): TPA626 power monitor @ 0x40
(mfr 0x5549, die 0x2260), FUSB302B PD PHY @ 0x22 (INT_N = PC13),
KXTJ3-1057 accelerometer @ 0x0E (whoami 0x35), 0x0C = the TPA626's
SMBus Alert Response Address. The W25Q128 flash (JEDEC EF 40 18) shares
SPI2 with the LCD via CS=PA13.

## PD sink flow (r104)

1. Boot does **not** touch the FUSB302 (boot-time init browned the
   board out on charger-only power — r87).
2. **OK on the PD screen** = a scan: full FUSB302 re-init (orientation
   measured per line with the measure block powered, single-CC BMC TX
   driver, auto-GoodCRC rev 2.0 + retries), Soft_Reset, then
   Get_Source_Cap (type **7** — type 5 is Ping, which cost rounds
   r88-r98), capture, and a Request for the first fixed PDO.
3. While PD is on, the 10 ms / INT-driven poll answers every
   Source_Capabilities with a Request (tSenderResponse is 24-30 ms).
4. The scan line carries the diagnostics:
   `[pd] scan cc=2 m=03 r=2 g=1 x=0 f=…` — cc = routed line, m = BC_LVL
   of both lines (high nibble CC1, low CC2; 0 = no Rp there), r = last
   TX outcome (0 acked / 1 retryfail / 2 never started), g = hardware
   ever auto-acked an incoming frame, x = transmit collision, f = raw
   hex of whatever still sits in the RX FIFO.

Since r138 this flow runs as the automatic boot session and completes
contracts on its own, every contract clearing BUSY (r179). The
FUSB302's CC2 line is the charger's active line on this unit.

## Console

115200 8N1 CDC. Boot banner, `[i2c]`/`[meter]` bring-up lines,
`[boot] rst=…` (fresh CRM reset-cause flags, sticky ones cleared each
boot) with the LEXT probe result, `[exti] isr line=N ok` once per
interrupt line (buttons = the canary), `[diag rNNN] t= q= f= i= pd=…`
heartbeats, and the PD lines above. The console queue is non-blocking;
a slow host delays lines instead of losing them.

Line commands (`<cmd>` + Enter; each is echoed as `[flash] cmd: …`
first — echo seen = the bytes arrived): `i` = W25Q128 JEDEC ID,
`f<sector>` = 4 KiB sector hex dump, `run-bootloader` = soft-reset
into the update mode. Diagnostics (r204–r215): `a` = one-shot scan of
the ADC1 pin block PA0..PA7 + VREF with forced long sample windows;
`rs` = one DMA burst of CH17 (VREFINT, ≈1485 counts proves the whole
ADC1+DMA1+analysis chain) followed by one on the PA6 pickup; `r2` =
the 32-bit-wide variant; `m` = a DMA memory-to-memory copy (engine
test); `af`/`ad`/`ap` = the AFC handshake-path commit, direct-entry
commit, and ping-width sweep (see the AFC section). `b` = toggle the idle dim (r216).
`bt` = flip the button click and save it — the SET screen's BUTTON TONE
row from the host (r253; the main loop runs the save and logs
`[set] button tone=ON|OFF`). In trace builds only (`--features
i2c-trace`): `z` / `z2` = the I²C driver's transfer table since boot,
`y` / `y<n>` = read / set its start-delay knob (cycles; applies at the
next boot) — see *I²C: the dropped START*.
Trigger commits from the host (r257/r259): `A5`/`A9`/`A12` = set the
AFC target and commit (`A5` stops), `Q5`/`Q9`/`Q12`/`Q20` = the same
for QC2, `C<mV>` = a QC3 continuous-mode target (e.g. `C9000`).
r269: `F5`/`F9`/`F12` = Huawei FCP target + commit (`F5` stops),
`S<mV>` = Huawei SCP setpoint + commit (e.g. `S9000`; `S5000` stops),
`Fd` = toggle the FCP/SCP D+ level experiment (0.6 V default / 2.8 V).
r261: `V<mV>` = an SPR AVS request (e.g. `V16400`; needs a PD session
and an AVS-capable PD 3.x charger; untested on hardware). `T` = open
the TRIGGER picker, `T0`..`T7` = open a protocol page by its picker row
(PD PROFILES, PD PPS, PD AVS, QC 2.0, QC 3.0, AFC, HUAWEI FCP, HUAWEI
SCP) — the screenshot
workflow's way in, since `x` only walks the main cycle.
`reboot` = soft reset into the app (the boot log, including
`[accel] kxtj3 ok g0=…`, is replayed when a host connects).
`c` = the applied calibration fields + the meter's raw registers
(r221: `[cal] z=… c=… v=… raw=<bus>/<cur> f=<fresh>`). `x` = advance
one screen forward (r225 — the remote navigation the screenshot
workflow drives). `shot` =
arm the screenshot capture — the next loop tick forces a full repaint
of the CURRENT screen with the LCD's capture sink on, streaming one
line per draw primitive (`F x0 y0 x1 y1 cccc` / `C x y s fg bg hh`);
`tools/fnb58-shot.py COM6 out.png` collects the stream and replays it
into a PNG (the panel's data line is write-only — no MISO — so the
primitive stream is the framebuffer; a PD exchange in flight refuses
with `[shot] refused: pd busy`, and the forced repaint never disturbs
selection modes or the calibration wizard).

## PC link (r134/r135) — OpenFNB58 protocol, hardware-verified

**Hold BACK while plugging in** (OK until r180 — the bootloader owns
OK-at-boot now) and the device enumerates as the stock
FNB58 measurement interface instead of the CDC console: VID `2E3C`,
PID `5558`, one HID interface, interrupt endpoints `0x83`/`0x03`,
64-byte un-numbered input/output reports. The console stays the
default — no button, no change. In PC-link mode the buzzer beeps at
700 Hz (console boots at 500 Hz), the LCD shows the live power screen
plus an `r135 i1=… i2=… p=…` status line (host command tallies), no
PD task runs (a PC link is a data stream, not a trigger), and the TPA626 is reconfigured for fresh samples at 100 Hz
(AVG=1, 588 µs conversions) instead of the console's AVG=64.

Wire protocol as implemented by [OpenFNB58](https://github.com/yeckel/OpenFNB58)
(`fnb58.py` and the Qt app work unmodified): host commands are
64-byte reports `AA <cmd> … CRC8` (CRC-8 poly 0x39 init 0x42 over
bytes 1–62, stored in byte 63) — `81` INIT1 / `82` INIT2 / `83` POLL.
The device streams from enumeration (25 reports/s, `AA 04` + 4 ×
15-byte samples): voltage u32/100 000 V, current u32/100 000 A,
D+ u16/1000 V, D− u16/1000 V, unknown u8, temp u16/10 °C. **Voltage
and current are measured (TPA626); temperature (r136) is the internal
die sensor — ADC1 CH16, VREFINT (CH17)-corrected, refreshed every
report and shown on the status line and in the console heartbeat;
D+ and D− (r293) come from the ADC3 line taps** (PA3 = D+, PA2 = D−,
`adc::read_line_mv`, read every sample; a failed read keeps the
previous value). The unknown byte stays 0. Trigger commands (`85`/`86`)
are accepted and ignored — the trigger circuit is not wired.

Verified on hardware (r135): full-rate stream through a stock hidapi
client, live voltage on the open input, reports flowing before the
INITs so the app's drain→init→read sequence behaves as it expects.

Two bring-up findings worth keeping. Windows may bind WinUSB/libusb
to `2E3C:5558` (leftover driver experiments) — then hidapi sees
nothing while libusb tools still write; the tell in a USBPcap is no
report-descriptor GET after SET CONFIG (fix: uninstall the device +
driver, replug). And the vendor stack's `usbd_eptn_handler` passes
class in/out handlers the endpoint **number** (3), not the address —
compare like `usbd_core.c` does (`ept_num & 0x7F == ept_addr & 0x7F`);
r134 compared against `0x83` and sent exactly one report, ever.

Implementation: `c/fnb58_hid.c` (descriptors, endpoints, command
mailbox — the vendor `custom_hid` class as a template), `fnb58_usb.c`
picks the class at boot (`fnb58_usb_init_hid`), and the Rust
main loop samples the meter and builds the reports.

## TRIGGER picker and PD AVS (r261)

The trigger pages left the LEFT/RIGHT cycle: the second screen is now
TRIGGER, one row per protocol (PD PROFILES, PD PPS, PD AVS, QC 2.0,
QC 3.0, AFC, and since r269 HUAWEI FCP, HUAWEI SCP) with OFFERED / NONE for the PD kinds the charger's caps
carry and ACTIVE on the protocol holding the output. OK opens the row
cursor, LEFT/RIGHT move it, OK opens that protocol's page; on an
unfocused protocol page BACK returns to the picker (cursor on that
row), LEFT/RIGHT leave to the neighbouring main screens. The pages
themselves behave as before (AFC keeps its retry-until-VBUS-follows).

PD AVS (SPR Adjustable Voltage Supply, USB PD 3.2 Tables 6.15/6.22):
`FnbLimits` (moved to the host-tested `trigger-core` crate) sets
`SPR_AVS`, so the vendored engine lists the charger's SPR AVS APDO,
requests it, and advertises an AVS APDO + SKEDB bit 5. The AVS page
shows the ranges (9 V to 15 or 20 V, the 9–15 V / 15–20 V currents);
OK focuses the voltage, LEFT/RIGHT step 100 mV (500 mV held), OK
requests it; the current follows the APDO for that voltage. EPR AVS is
not requested: EPR stays off (the emulated e-marker reports a 20 V
cable, so a Source would refuse EPR entry). `cargo test -p
trigger-core` checks the RDO bits, the refusals, and that the fixed /
PPS requests and the Sink PDP are unchanged. **No AVS charger has been
on the bench: the on-device AVS request is untested.**

## Huawei FCP / SCP trigger (r269, bench-fixed r270)

Two more TRIGGER rows, HUAWEI FCP and HUAWEI SCP, run on the AFC PHY
(`afc_phy::DmWire`: the same D− DAC/ADC transport and DWT µs clock) and
the vendored `single-wire-protocols` crate's SCP/FCP wire layer (160 µs
UI, 16-UI pings, ¼-UI syncs, MSB-first bytes with odd parity, CRC-8
poly 0x39, ACK 0x08 / NACK 0x03, three attempts per read; r270: a
write whose reply is damaged or missing is retried too, a NACK is not). The trigger on top — protocol choice, SCP → FCP fallback,
setpoint choice, the keepalive and the stop — is
`trigger-core/src/single_wire.rs`, host-tested at the wire level in
`trigger-core/tests/single_wire.rs` (`cargo test -p trigger-core`).

- **Entry** is the QC/AFC one: lines released, D+ 0.6 V (BC1.2
  VDP_SRC), wait for the charger to short and then release D− (low),
  80 ms settle, then the first ping — Huawei's `sc8545_protocol.c`
  sequence ("transmit vdp_src_BC1.2", ~1 s HVDCP wait, D− < 0.325 V,
  ping). `Fd` switches the exchange's D+ to 2.8 V (the draft standard's
  VDP_SRC_SCP, which kws-x1 uses) for an adapter that stays SILENT.
- **FCP** reads 0x21 (highest level index, ≤ 2), 0x30.. (levels, 100 mV
  units), 0x22 (power, 0.5 W units); a request (5/9/12 V rows; a listed
  level within 600 mV serves a row, e.g. 5.2 V for 5 V) clears 0x28
  (status), writes 0x2c (voltage), reads it back, writes 0x2b = 1
  (output enable). A row the adapter does not list ends `NOT OFFERED`
  before any write. The stop writes the lowest listed level.
- **SCP** reads 0x7e (Type0) or 0x80/0x81 (legacy type B), then the
  ratings 0x92–0x97 and 0x90 (0x9c from 6 A). A request enables
  protocol mode in 0xa0 (D+ and temperature protection kept), a 2 s
  watchdog in 0xa1, starts at the lowest current, writes the bounds
  0xb2/0xb0 and the setpoint 0xb8/0xba (one-byte 0xca/0xcb at ≤ 5.5 V
  or on LVC adapters), each read back. The setpoint is the target
  clamped to the ratings and snapped to the adapter's step, with a 2 A
  limit capped by the current and power ratings (`scp_output`).
  **Keepalive**: every 500 ms the session reads 0xa0, 0xa1, 0xa3
  (control, watchdog, faults), one per 50 ms tick, so traffic never
  pauses near the 2 s watchdog; a mismatch is `PROTECT`. The stop
  clears protocol mode.
- **Fallback**: an SCP request on an adapter that is not programmable
  SCP (or lacks ratings) runs FCP detection on the same link and takes
  the highest listed level not above the target (`SCP>FCP` on the
  status row, `VIA FCP` on the HELD card).
- **Status**: DETECT, SETTING, ACTIVE (WAIT/FOLLOWED/IGNORED on VBUS),
  FAIL with `SILENT` (no answer; plus the D− receive peak), `WIRE`,
  `NOT FCP`, `NO SCP/FCP`, `NOT OFFERED`, `PROTECT`, `READBACK`,
  `NO SETPOINT`, and the shared `NODCP`/`NOENTRY`/`NO VBUS`/`PD BUSY`.
- **Bench (r270, Huawei 22.5 W SuperCharge adapter)**: idle D+/D−
  2.71 V, VBUS 5.13 V. FCP lists 5.2/9/12 V, 24 W: 9 V → 9.10 V (30 s
  hold), 12 V → 12.08 V. SCP Type0 0xb8, 3.3–10 V, 5 A, 23 W, no steps
  reported: 9 V → 8.91 V, 7 V, 4.5 V and 5.5 V (5.47 V) follow, 10 V →
  9.91 V (90 s holds), a 12 V request clamps to 10 V. Stop returns to
  5.13 V. The default D+ 0.6 V works; `Fd` (2.8 V) fell back to FCP
  and then failed, so it stays an opt-in.
- **r270 fixes from the bench**: FCP undervoltage (status bit 3) is
  not fatal (the adapter holds it set at a followed 9 V) and the first
  status read after an output change only clears the flags; each
  transaction runs with interrupts masked (bit timing); an SCP adapter
  that reports no voltage/current step gets 100 mV / 50 mA; the
  FOLLOWED verdict waits up to 2 s and accepts max(5 %, 300 mV)
  (`output_reached`); write retries (above). The FAIL line logs the wire
  error, transaction count, FCP status, ping width, D− receive levels
  and the longest tick gap; the stop line logs that gap too (bench: max
  73 ms against the 2 s SCP watchdog). One early 60 s SCP 10 V hold
  ended `WIRE FRAMING` after 214 transactions; two later 90 s holds
  ran clean.
- **Not done**: SCP authentication (some adapters only allow more than
  10 V after it) and current-limit editing (a fixed 2 A request).

## QC2.0/QC3.0/AFC trigger (r189–r215, screens r230/r252)

The QC screen (now opened from the TRIGGER picker, r261) triggers QC2
voltages 5/9/12/20 V; the QC3 screen triggers continuous-mode targets in
native 200 mV steps (3.6–20 V) — the charger steps one pulse at a time
toward the target (its SET VOLTAGE card shows the selected target; the
LINES pill reads STEPPING until the ramp reaches it, ACTIVE then — r252).
Both work through the
traced data-line front end: **PA5 (DAC2_OUT) drives D+ via 100 Ω, PA4
(DAC1_OUT) drives D− via 100 Ω; PA3/PA2 read D+/D− via 1 kΩ each on
ADC3** (r201: the taps moved from ADC1 to ADC3 — PA2/PA3 are
ADC123_IN2/IN3, which isolates the timing-critical reads from ADC1's
ripple bursts; PA2/PA3 also sit in true analog mode since). The
protocol state machines are the vendored `qc-protocol` crate (pure
logic, host-tested); the board layer is `dac.rs`
(drive/release) + `adc.rs` (`read_line_mv`) + `qc_task.rs` (the task).

- **Levels are DAC codes** (0.6 V ≈ 745, 3.3 V = 4095, VDDA-ratiometric
  via VREFINT) — no resistor ladder needed.
- **Release = channel power-down** (`d1en`/`d2en` clear), NOT pad-mode
  switching: the r193 hardware round proved the DAC output buffer
  drives its pad in every GPIO mode on this part (the code-0 outputs
  held both lines at ~0 V and forced `NODCP`); with the channels
  disabled the lines belong to the charger again. Drive = code write,
  then channel enable.
- **Entry handshake**: D+ held at 0.6 V, D− released (the charger
  drives it — shorts it to D+ during the glitch window, then pulls it
  low to accept requests). Every transition logs `[qc] …` with `t=`
  stamps; failures name the reason (`NODCP` = the short was never
  seen, `NOENTRY` = seen but never dropped).
- **QC3 continuous mode** (r196): after entry, the `(Mid, High)` hold
  requests continuous; each pulse (Up = both High, Down = both Mid,
  1 ms) moves the output 200 mV. Leaving continuous = the 5 V pair
  HELD (a sustained pair outlasts the pulse filter, so the charger
  reads it as a fixed request and exits) before the next request.
- **AFC** (r198–r215, the 5th screen): Samsung Adaptive Fast Charging
  over the same front end — after the DCP handshake, D+ stays at 0.6 V
  and a single-wire exchange runs on D− (the
  `single-wire-protocols` crate — a git dependency until r252, now the
  copy under `vendor/` that adds the 12 V request; 160 µs UI,
  DWT-cycle-counter timing —
  start-relative since r210 — cached DAC codes, a 1.8 V ping level
  since r214 matching the reference phone's GPIO, and a fast
  single-conversion tap read for the wire budget). **Screen flow**
  (r252: laid out as the QC2 screen — one row per request, the pending
  one framed in the screen's accent, ACTIVE on the row the charger is
  holding, the state and verdict on a status row): LEFT/RIGHT in
  selection steps the pending request through the rows (`5V/9V/12V`,
  `[afc] tgt=` on the console); OK commits — the task releases the
  lines, runs the DCP entry, then the exchange. **Task states** (the
  shared `STATE` atomic + the AFC screen's names): OFF → RELEASING →
  ENTRY (DCP handshake, `[qc] entering`) → DETECT (the wire exchange)
  → AFC (session active, requests followed on VBUS) with FAIL + a
  reason (`SILENT` = the adapter never answered the wire, `REFUSED` =
  it answered the first ping but did not complete the exchange for this
  request (r257), `WIRE` = a damaged exchange, `NODCP`/`NOENTRY` =
  entry failed, `NO VBUS`/`PD BUSY` = entry refused, r257). A
  SILENT/REFUSED/WIRE row ends with the highest D- level the receive
  windows saw, in mV (`AFC FAIL SILENT 120mV` = nothing answered). A commit while
  active retargets (9 V ↔ 12 V) or stops (5 V + the crate's 100-UI reset
  pulse); a second OK on the request already held does nothing (r252 —
  it used to stop the live session); a commit from another screen stops
  AFC first. A retarget that lands before the session's first request
  has been sent is refused with a log line (`[afc] retarget refused`,
  OK again) instead of being dropped. **The request is repeated until
  VBUS follows (r257)**: the first exchange carries the selected
  request itself (as Samsung's driver does, no separate 5 V
  identification exchange), then one more exchange per 50 ms task tick
  while VBUS is more than 1 V from the target, up to 10 in all. On the
  EP-TA200 one or two exchanges are answered and echoed but not applied;
  three or more raise VBUS to 8.96 V (Samsung's `afc_set_ta_vchr` loops
  exchange / 38 ms / VBUS check the same way).
  **Why AFC never answered before r258:** `afc_phy`'s microsecond wait
  (`DmWire::delay_us` / `spin_us`) tested "already past the target"
  and returned at once, so the 2.56 ms ping and every data bit lasted
  a few µs. The r211–r215 conclusions drawn from those failures (the
  "partner-side verdict", the automatic direct-entry retry) are void
  and the retry is removed. The receive threshold is about 0.75 V
  (raw 930, r257).
  **Bench results**: EP-TA200 (Samsung, USB-A, AFC 9 V only) — entry
  drops D− at 1.29 s, the slave ping is about 2.4 ms at about 1.8 V,
  the adapter echoes the request byte, 9 V reached and held, 5 V stop
  restores 5 V, 12 V ends in `FAIL REFUSED`. A multi-protocol 12 V-class
  charger (r259): QC2 9 V and 12 V followed, 20 V ignored; QC3 7.0,
  10.55, 11.94 and 3.58 V reached; AFC 9 V followed, 12 V refused.
  **Console**: `af` = full AFC commit (handshake path), `ad` = direct
  entry (no handshake), `ap` = ping sweep after entry (the D− edge
  timeline after each ping, `edges: +t -t` in µs), plus the
  `A…`/`Q…`/`C<mV>` commits listed under *Console*. Exchanges log the
  wire envelope `[afc] wire ping= rx_lo= rx_hi= n=` (raw counts).
- **The 12 V request (r252) is an fnb58 extension, not a reference
  value.** The reference driver, kws-x1 and the `single-wire-protocols`
  revision kws-x1 pins (`cdd1101`) carry only 5 V (`0x08`) and 9 V
  (`0x46`). Both decode under HiSilicon's AFC `V_I_Byte` layout — "16
  voltages (5-20V) and 16 current levels (0.75-3A) can be specified
  using one Fast Charge V_I_Byte" (NXP FTF 2016, *Smart USB: Fast
  Charging Products*, slide 23): the high nibble is the voltage code
  (5 V + code), the low nibble the current code (0.75 A + 0.15 A ×
  code). `0x08` is 5 V at code 8 (1.95 A, the 2 A request) and `0x46`
  is 9 V at code 6 (1.65 A, the 1.67 A request), so 12 V is voltage
  code 7. No reference gives the current code of a 12 V request: it is
  a choice, `5` = 1.5 A, so the byte is `0x75`
  (`V12_CURRENT_CODE` in `vendor/single-wire-protocols/src/afc.rs`).
  **No adapter has been verified to honour it**: the EP-TA200 (9 V
  only) answers the first ping of a `0x75` exchange but does not
  complete it, so its 12 V row ends in `FAIL REFUSED` (r257). The crate is vendored for
  it (`vendor/single-wire-protocols` + a `[patch]` entry in the
  workspace manifest): the same bytes as `cdd1101` except `src/afc.rs`,
  one doc line in `src/lib.rs`, `tests/afc.rs` (whose golden-edge tests
  pin `0x75` on the wire; `cargo test -p single-wire-protocols`, host)
  and the manifest's two `workspace = true` dependencies, pinned here to
  the versions that workspace declares.
- **The three trigger screens (r252)** draw their chrome once per
  identity change and overdraw live values in place. QC2 and AFC: the
  pending request framed in the screen's accent, ACTIVE on the row
  being held (the session's own target, `qc_task::AFC_SET_MV` — the
  frame may have moved on), the state and verdict on a status row. QC3:
  the STEPS card; SET VOLTAGE (the selected target, cyan) beside VBUS
  (yellow); the LINES card with the state pill. Fixed here: the status
  rows went through the `text()` helper, which truncates at 23
  characters ("…OUTPUT FOLLO"), and QC2's failure line said "QC FAIL
  FAIL NODCP"; the QC3 value pads (12 cells at scale 3) ran through
  the card borders and its badge off the panel; the overview's badge
  gate never admitted the AFC session's state; and the r247 QC3
  two-gate split, lost in the r248 cleanup and in no commit, is
  restored (the old gate keyed on the ramp position, so LEFT/RIGHT
  never reached the screen and every ramp pulse repainted the body).
  `fnb58-research/ui-hostcheck` compiles the real `ui.rs` on the host
  against a recording fake of `Lcd` and checks these screens pixel by
  pixel (`cargo run -- <out-dir>`).
- **Verification is closed-loop**: the request levels are read back on
  the taps (screen + diag `dp=`/`dm=`) and the output is followed on
  the published TPA626 bus voltage (`vb=`) — `FOLLOWED`/`IGNORED`
  verdicts per fixed request.

## Ripple scope (r199–r209)

The 6th screen is a port of kws-x1's ripple tab. Analysis is a 1:1
port into the `ripple-core` workspace crate (host-tested, 11 tests) of
kws-x1's `firmware-core` ripple/spectrum modules; the acquisition task
(`ripple.rs`) follows their dedicated-ADC arrangement as far as the
chip allows:

- **Hardware** (user trace): **PA6 / ADC12_IN6 / LQFP48 pin 16**
  (shorted to PA7 / pin 17) — a diode clamp with a 100 k pull-up; the
  node idles at ≈1.8 V (≈2240 raw counts on the 2026-12-02 bench; the
  early "~0.6 V / ~745 counts" estimate in `ripple.rs`'s module doc is
  wrong). The analysis is mean-centered (exact DC removal), so the bias
  drops out.
- **Why ADC1 + DMA1 ch1, shared with the internal channels — not a
  dedicated ADC (r200/r201, RM receipts)**: the first hardware round
  (r199, ADC2 + DMA1 ch3) failed every capture, and the RM explains
  why: **Table 9-5 (p.133) lists the DMA request sources as 0x00=No
  select, 0x01=ADC1, 0x02=RESERVED, 0x03=ADC3 — the AT32F403A gives
  ADC2 no DMA request line** (p.323), and ADC3's external channels are
  only IN0..IN3 and IN10..IN13 (p.318), so it cannot see IN6/PA6.
  The r199 build also exposed that the embassy-at32 HAL's
  `dma::Request` ADC+I2C codes were off by a row (Adc1=0x00 is "No
  select"); the HAL enum now carries the RM's values. The r200 log
  then proved the chip runs the FIXED request mapping regardless (the
  SRC_SEL registers read back 0 after write) — RM Table 9-3 (p.132)
  puts ADC1 on **DMA1 channel 1**, so the burst rides ch1: the
  vendor's repeat_conversion_loop_transfer pairing. The D+/D− taps
  moved to **ADC3** (r201, user-directed; PA2/PA3 are ADC123_IN2/IN3
  per the datasheet), which removes every timing-critical reader from
  ADC1: bursts are bracketed by adc.rs's `BURST` fail-fast flag, the
  only co-tenant is the 2 s temperature/VREFINT read (ADC1-only
  peripherals) with a cached-VDDA fallback for the tap scaling, and no
  long-held lock ever exists (SysTick-safe). The ratiometric reference
  is ADC1's own VREFINT (CH17) read before each burst. The r200 log
  also exposed a lost-wakeup race in the HAL's DMA `wait()` (the ISR
  cleared the completion flags before the woken poll could read them)
  — the ISR now wakes only and the poll consumes the flags.
- **kws-x1 semantics kept**: 5 timebases (20/50/100/200/500 µs/div, a
  nominal `~` label), rising-edge trigger with hysteresis (never
  wrapping the capture), 112-column min/max envelope trace over 8×4
  divisions, DC-removed RMS + PeakHistory-smoothed p-p (65/35
  mean/max blend over 30 captures), Hann-windowed FFT with 224 bars
  behind the trace and 3 labelled peaks, 9 AUTO/LOCK mV/div scales,
  RUN/HOLD, CLIPPED/OFF SCALE/NO REF flags. Buttons: OK opens/cycles
  the focused setting (time → scale → run/hold), LEFT/RIGHT adjust it,
  BACK closes; changing the timebase drops the hold (a held capture
  cannot be re-timed), and a hold lasts only while the screen shows.
- **Documented deviations** (hardware-forced): no AT32 PGA →
  gain 1 (voltages are pin-referred and deliberately NOT
  bus-calibrated, as in kws-x1); the AT32's 8 discrete sample windows
  replace the HC32's free cycle count (rate math in half-cycles,
  12.5-cycle conversion); the shared (not dedicated) ADC above.
  Drawing deviations: 2-px envelope bars without connector segments,
  and the numbered peak list replaces the per-bar digit markers. There
  is no long-press, so kws-x1's long-OK reset-to-defaults is absent.
- Console evidence: `[ripple] adc1+dma1c1 up` at boot, a
  `[ripple] tb= pp= rms= mn= mx= tr=` line on the 2 s heartbeat while
  the screen is shown (`mn`/`mx` are raw counts — the ≈2240 idle
  proves the front end), and every failure path logs with a register
  dump: `[ripple] fail <cause> c2= sts= ch= cnt=` + `sel= s0= s1023=`
  (first failure and every 20th after), `ok fails=N` on recovery, and
  `unwake salvage` if the DMA interrupt ever fails to wake a finished
  transfer (the capture is salvaged by checking the flag).

## Backlight idle dim (r216)

PB3 (the backlight gate, high = on) moved from a plain GPIO output to
**TMR2 CH2 PWM** — the only timer function PB3 has (IOMUX TMR2 partial
remap 01; PA15, CH1's remapped pin, is the LEFT button and unaffected).
20 kHz (above audible/flicker), PWM mode A active-high with buffered
compare, 192 MHz timer clock → 9600 ticks/period. After **60 s without
a button press** the backlight dims to **20%**; any press restores 100%
(`[bl] dim 20%` / `[bl] wake` on the console). Console `b` toggles the
dim immediately (hardware check without waiting the minute). PC-link
mode keeps full brightness.

## Screen orientation (r256)

The KXTJ3 (I²C 0x0E) decides between the normal and the 180°-rotated
panel orientation from the **sign of its X axis**, absolutely — not
relative to the boot pose as before r256 (a tester booted flat never
flipped in its own plane, flipped when laid face down, and an
upside-down boot stayed upside down). Bench calibration (2026-12-02):
upright and readable x ≈ −1 g, upside down x ≈ +1 g, flat screen-up
z ≈ −1 g; Y is the other in-plane axis. Flat, short-end and mid-tilt
readings keep the current orientation, and the boot orientation is
applied before the first frame. The boot log prints `[accel] kxtj3 ok
g0=` with the raw x/y/z in hex.

## I²C: the dropped START (r254)

Why some firmware images fail their first bus transfers on boot and
others do not: the cause of r253's boot failure and of r252's
occasional one, and very likely of the earlier image-dependent
start-up failures as well (same signature — deterministic per image,
the first bus transfers — but those images were never traced).

**The cause, in the driver** (`at32f403a-embassy-rs`, `i2c.rs`). A
transfer returns as soon as it has *requested* its STOP; the controller
completes the STOP on the bus a few microseconds later, and the next
transfer usually begins inside that window. A START requested before
the STOP completes is held and generated right after it. A START
requested *at the instant the STOP completes* is dropped: nothing
happens, the STARTF wait runs to its 50 ms deadline, and the STOP the
error path then adds leaves the controller with both requests pending.
One such loss is survivable; from the second on the controller issues
no START at all, both lines idle, until a reset. Nothing is wrong with
the bus or the chips at any point. Which pairs of transfers land on
that instant is a sub-microsecond property of the code's layout — hence
deterministic per image, and different for every image.

**How it was shown (2026-11-26).** The driver's `trace` feature records
every transfer since boot — the time, the address, the operations, the
error, the SCL/SDA lines at entry and return, the status registers —
read with console `z` and `z2` and decoded by
`fnb58-research/i2ctrace.py`. Console `y<n>` stores a start delay in the
battery domain, so one image can be re-booted with different timings
(`fnb58-research/i2csweep.py`; `fnb58-research/bootcheck.py` classifies a
boot). On one image a delay of 256 CPU cycles (1.3 µs) lost the bus on
4 boots of 6, and no other delay did: the same meter read succeeded
with its START requested roughly 4 µs after the previous return, and
timed out at roughly 5 µs with the data line still low on entry — the
tail of the previous STOP.

**The fix.** `I2c::wait_bus_free`: before a transfer's first START the
driver waits for the controller's BUSY flag to clear, which happens
exactly when it sees its own STOP, so every START is requested after
the completion instead of onto it. A bus that never frees fails there
without a request pending. With it: 31 boots across the delays on the
traced image (17 of them at the failing delay), and 15 boots of 15 of
the r253 source, every transfer clean.

Reported, not changed: the driver's status poll takes about 35 µs per
iteration, not the ~10 µs its comment says — `cortex_m::asm::delay`
counts loop iterations of roughly three CPU cycles each, not cycles.

**Builds.** `cargo build --features i2c-trace` adds the trace and the
knob (about 7 KiB, a few instructions per transfer); the default build,
and every image tagged without `-t`, leaves them out.

**Still to verify on hardware:** the PD contract on a charger with the
fix in — none was attached. That is also the test of whether the
"USB-attached contract limitation" and the r242-era first-diagnostic
failings shared this cause.

## Settings store (r218)

The first 20 sectors of the external W25Q128 (0x000000..0x014000) are
the settings area — a port of kws-x1's rotating-record scheme
(settings_store.rs, the record format lives in the host-tested
`settings-core` crate): a sector is claimed with "KWST" (0x4b57_5354)
at its base, 8-byte `[word, !word]` records append after the claim,
claims advance from sector 0 upward (r220 — kws-x1's direction; the
r218 build had it inverted), the scan walks claims oldest-first with
the later record winning, a nearly-full sector is padded with (0, 0)
pairs, and only the newest claimed sector ever has room. **Deviation**
(hardware-forced): kws-x1 never erases (blank internal flash); the
W25Q128 carries the stock firmware's littlefs, so claiming ERASES the
sector first — once per ~10,240 records, never during saves. The
region boundary protects everything beyond sector 20.

**The settings word** (the record's data word): the idle-dim minutes in
bits 7..0 (0/1/2/5/10), the energy-memory index in bits 10..8, the PD
passthrough flag in bit 11, the REC-interval index in bits 14..12 and
the button-click mute flag in bit 15 (r253); bits 31..16 are free, and
the calibration fields ride beside it as separate tagged records. The
mute flag means *muted* on purpose: every record an earlier build wrote
has that bit clear, so a device updated from r252 or before keeps its
click instead of going silent on the first boot. The codecs live in
`settings-core` (`cargo test -p settings-core`, host), and
`fnb58-research/ui-hostcheck` runs the real `open()`/`save()` against a
RAM model of the chip (mute, reboot, an older record, a sector
rollover).

## Offline recorder (r239)

The REC screen records calibrated voltage/current samples into the
external flash's FREE area — sector 20 is the log's meta (magic `FNRL`,
the interval seconds, an `FEND` word programmed only by an explicit
stop), sectors 21..4095 hold the samples, 4 bytes each (u16 mV LE,
u16 mA LE, magnitudes — the overview's own units), 1024 per sector:
capacity ~4.17M samples (~48 days at 1 s). The interval is a settings
row (SET: REC INT, 1-2-3-5-10-20-30-60 s) captured at START; RESUME
keeps the log's own interval, so a log is single-interval and the time
axis is sample-index x interval. An interrupted log (no FEND — a VBUS
dip) auto-resumes at boot; the cursor is recovered by a binary search
over sector blankness plus one word-scan. CLEAR erases one used sector
per main-loop tick (UI stays live, off PD-exchange windows). Export:
console `ri` (info) and `rd <first> <count>` (hex lines, 6 records per
64-byte line), and `tools/fnb58-rec-export.py COMx out.csv` writes CSV
columns t_s,v_v,a_a,w_w.

**Screen 10/11 (SET, r226)**: kws-x1's two-level page — LEFT/RIGHT
always navigate (the r218 always-adjusting screen blocked reaching the
later screens; r222 gated the adjust, r226 grew the rows); **OK enters
Row mode** (hint `OK:SET` → `LR:ROW OK:EDIT BK:X`), LEFT/RIGHT move the
cursor over the rows (DIM IDLE, ENERGY SAVE, PD PASS, REC INT and, as
of r253, BUTTON TONE — five outlined cards), **OK opens the row's
editor** (`LR:ADJ OK:SAVE BK:X`), LEFT/RIGHT change that row's value
(the two flags toggle), OK saves it (`[set] dim=N min EN=<interval>
saved s=<sect>` on the console) and returns to Row mode, BACK steps
back a level. The dim timeout applies immediately; the energy interval
arms the journal's checkpoint cadence (previewing never checkpoints per
arrow tap). **BUTTON TONE** (r253) turns the click on every press off
or on; it applies from the next press after the save, and the two boot
beeps are not part of it. Fitting the fifth row tightened the cards
from a 44 to a 35 px pitch with a 3-row gap: at the old 2-row gap each
card's label sat on the bottom border of the card above and cut
notches into it. Boot evidence: `[set] stored dim=N min`, `[set] energy
<interval>`, `[set] pd pass=…`, `[set] rec int=…s` and `[set] button
tone=ON|OFF`, or `[set] no stored settings (default dim=1)`; a JEDEC
mismatch logs `[set] flash JEDEC FAIL` and leaves defaults. Console
`bt` flips the click and saves it from the host (the same save as the
row's OK).

## Calibration (r221/r221b/r226)

Screen 11/11 (CAL, r226 landing) — the screen first shows the APPLIED
card (the stored zero/gain fields) and **OK enters the wizard**:
kws-x1's calibration steps — a zero offset subtracted first, then gain
corrections in ppm, found from **user-supplied reference values** (each
entry starts at this meter's own averaged reading; walk it to what your
reference meter shows — no fixed calibration points). Inside the
wizard LEFT/RIGHT adjust (±1 per press, hold for ±10), OK walks, BACK
cancels to the landing. Three steps, nothing applied until the last OK:

1. **0 CURRENT** — unplug the load, OK takes the zero (refused above
   20 mA: the message stays and the step repeats).
2. **CURRENT** — a steady load ≥ 0.5 A: walk the entered amps to your
   reference, OK confirms; > ±5% off refuses.
3. **VOLTAGE** — ≥ 4 V on the bus: same walk, OK applies and saves
   (`[set] cal z=… c=… v=…` on the console).

Records ride the settings store (one per field, kws-x1's `0xCA` codec,
later records win); the applied values feed the power screen, the
PC-link report (at native 10 µV/100 µA resolution) and console `c` —
the protocol paths stay raw. Refusal messages: `NO STEADY READ YET`,
`CURRENT FLOWS: UNPLUG`, `NEEDS 0.5A OR MORE`, `NEEDS 4V OR MORE`,
`OVER 5 OUT OF RANGE`.

**Current range (r221b)**: the TPA626's CAL register sets the current
register's span — one count = (2048/CAL) × 2.5 µV of shunt. r46's
CAL=10240 (50 µA/count) capped the register at ±1.638 A through the
10 mΩ shunt; r222 programs **CAL=2048** (kws-x1's own value for their
5 mΩ/500 µA setup) = 250 µA/count, the register maps the shunt
register 1:1, and the span is **±8.19 A** — the 0–7 A range with
margin. Sub-0.25 mA resolution is traded away.

## Graphical screens (r224–r227)

kws-x1's screen designs ported onto the 320×240 panel, all built from
rounded outlined cards with notched labels (r224's `card()` helper) so
the screenshot capture sees every primitive:

- **Screen 1/11 (OVERVIEW, r224)**: the header (title in the tab's
  colour, four group-tab pills, page dots, rule), the VOLTAGE /
  CURRENT / POWER cards, the MAX card (session peaks — OK resets them)
  and the PROTOCOL strip (the live badge: PD contract, QC2/QC3/AFC
  trigger, USB idle). The power register read is dropped — power
  derives from the calibrated V×I.
- **Screen 2/11 (GRAPH, r227)**: the NOW/MAX card (the latest second
  and the window's highest V/A/W) over a plot of the per-second
  history — one column per second (highest per pixel column when the
  window outgrows the plot) in the trace's colour over its tint, the
  auto-scaled full-scale label (peak +10% headroom on the
  10/12/15/20/25/30/40/50/60/80 steps), OK walks the focus
  None → trace → window → None, LEFT/RIGHT change the focused value.
  RAM only — a restart clears it.
- **Screen 3/11 (LINES, r225)**: kws-x1's Lines page with only the
  D+/D− cards (this tester's CC lines are not wired to the MCU); live
  20 Hz tap readings, "approximate" by design.
- **Screen 4/11 (ENERGY, r226)**: the CHARGE / ENERGY / TIME totals in
  stacked cards; OK resets them (and checkpoints the zeros).
- The 5×7 font grew `<`, `>`, `+` and `h` (append-only; the shot
  tool's table is kept in sync).
- **Border lesson (r227b)**: padded text overdraws must be bounded by
  the card interior, not the formatter's 12-char cap — the value rows'
  padded trailing spaces were opaque black cells that erased the
  cards' right borders every redraw (the flicker).

## PD passthrough sniffer (r226–r268)

The settings store carries a **PD PASS** row (SET screen) that selects
kws-x1's receive-only passthrough sniffer at boot: the meter releases
its CC pull-downs (Rd), listens on the CC line it shares with the
downstream device without ever transmitting or acknowledging (auto-CRC
off, no TX, no resets), and the SNIFF screen renders the heard PD
traffic (kws-x1's `pd_sniff` describe()). The flag applies at the next
boot.

How a pass=ON boot runs (`pd_task.rs` sniff_task/sniff/sniff_attempt):

- **Dispatch after `settings::open`** (r264). Before, the PD task was
  spawned while the flag still read its OFF default, so every boot ran
  the sink session.
- **Rd released first** (r267, kws-x1's order): the power-on
  configuration with SWITCHES0 = 00 is written and verified, then the
  vendored sniffer starts from it (both CCs sampled, the one carrying an
  Rd-loaded Rp is selected, FIFO flushed, RX on, the 11 config bytes
  verified; a 1 s read-only drift check while listening).
- **Waiting with Rd off** (r267): no Rp on either CC (nothing plugged
  in, the meter on PC/external power) or a source without a device and
  without VBUS keeps Rd off and retries every 100 ms, the I2C bus
  released in between. SNIFF shows **SNIFF WAIT SOURCE** / **SNIFF WAIT
  DEVICE**; the console logs `[pd] sniff wait: ...` once and `[pd]
  sniff wait end`.
- **Sink fallback** (r264): any other start refusal — above all a
  source with VBUS on and no device Rd, the charger-only VBUS-powered
  case where a released Rd makes the charger cut the meter's own power
  — restores Rd at once and runs the normal sink session for this boot.
  SNIFF then shows **SNIFFER IDLE**. The full refusal is logged
  (r266): `[pd] sniff start FAIL e=<O|B|V|I|F|D|R|S> cc=<STATUS0 CC1>,<CC2>
  r=<reg> v=<val> u=<0|1>`.
- **Escape hatch** (r264): holding **BACK** while plugging in skips
  passthrough for that boot (`[pd] BACK held: passthrough skipped`); the
  held button is muted until released (r265).
- **Runtime stop**: any error while listening parks the sniffer for
  good with Rd still off (kws-x1's semantics); SNIFF keeps the log and
  shows **SNIFFER STOPPED - REBOOT** (r265). The I2C lease is released
  first (r264), so the meter and accelerometer keep running.
- **SNIFF screen**: head `SNIFF CC<n> RP<level> M:<count>`, then the last
  seven messages. PROFILES and CABLE show `PASSTHROUGH: SINK OFF` while
  the sniffer runs or waits.
- **r268 crash fix**: a 24-character message row (any fixed request of
  10 V or more, e.g. `SNK RQ1 FIX 15.00V 3.00A`) has no NUL, and the old
  copy wrote index 24 — a bounds panic that froze the meter exactly as
  the downstream sink requested its voltage. Rows are now drawn straight
  from their 24 bytes, and the row lock is not held across the draw.

**Known limit:** on external power with the charger already attached at
boot and no device, the FUSB302's power-on Rd has already made the
charger turn VBUS on; that is indistinguishable from the VBUS-powered
charger-only case, so the boot falls back to the sink. Attach the
device first, or the charger after boot.

**Bench verification (2026-12-03, r268)**: PC-powered boot with PD PASS
ON logged `[pd] passthrough: listen only`, `[pd] sniff start FAIL e=O
cc=00,00 u=1` and `[pd] sniff wait: no source, Rd off`; with the charger
and a downstream USB tester (acting as PD sink/trigger) attached, the
SNIFF screen showed `SNIFF CC1 RP3.0A M:27` and the exchanges oldest
first — `SNK RQ3 FIX 15.00V 2.00A`, `SRC ACCEPT`, `SRC PS_RDY`, then
`SNK RQ2 FIX 9.00V 3.00A`, `SRC ACCEPT`, `SRC PS_RDY`; a later 20 V
contract showed on the meter's own VBUS reading (`vb=19977`). No
freeze, no stall-watch dump and no I2C errors in the console. Screenshot: `shot-r268-sniff.png` (untracked).

Facts kept from the earlier attempts (r226–r241): the FNB58 is
**VBUS-powered** (kws-x1 is battery powered), so kws-x1's unconditional
release-first boot does not transfer as is; the vendored orientation
picks a CC only when exactly one CC carries an Rd-loaded Rp (the
downstream device's Rd through the shared CC path); and the FUSB302's
I2C toward 0x22 degraded on the bench in this mode once (timeouts
writing SWITCHES0, the r239f wedge profile) — not seen with r268.

## CABLE e-marker read (r238, fixed r271)

On the CABLE screen, OK asks for the e-marker read (console: `K`). It needs a
PD 3.0 charger. Above 5 V the meter drops to fixed 5 V first and asks after
300 ms. VCONN goes only to CC2, so the read runs only while CC1 is the talking
line.

- **r271 fix**: the inspection routing (kws-x1's `VCONN_CC2 | MEAS_CC1`)
  cleared **both** pull-downs. For the whole read the charger saw an open CC,
  which looks like a detach. The bench log showed STATUS0 `33h` (COMP set,
  open line) instead of the attached `13h`. Because of this the SinkTxOK gate
  never passed (`CABLE: CHARGER BUSY`, cause `G`), and a charger that acts on
  the detach cuts VBUS, which powers the meter off (the reboot on OK). Rd now
  stays on CC1 (`PDWN1 | VCONN_CC2 | MEAS_CC1`); only CC2's Rd gives way to
  VCONN.
- **Log**: `[cable] step=<n> c=<cause> vc=<vconn> st0=<STATUS0>` for each
  breadcrumb. The steps are 10 VCONN on, odd 11–25 a SOP'/SOP'' request,
  even its reply, 27 returned, 28 VCONN off, 30/31 Ready again. The causes
  are G gate timeout, M/C Port Partner traffic and Q stale-SinkTxNG send.
  Then comes `[cable] report s=<0 id,1 nak,2 busy,3 timeout,4 deferred> n= rev=
  sync=<0 not sent,1 no GoodCRC,2 no Accept,3 accepted>`.
- **Blank sections skipped (r272)**: some sections are reserved room that a
  cable may leave empty: the summary's second section, the SVID reply's
  second, and each mode's second. LEFT/RIGHT now skip a section that would
  draw nothing, and the `n/m` counter counts only the sections shown. The log
  line is `[cable] page <n>/<m> s=<raw section>`. Console `Kp` prints the
  section map (`#` shown, `.` skipped). On the bench e-marker it prints
  `#.######.###`, so 10 of the 12 sections are shown.
- **Bench (r271)**: on a 5/9/15/20 V + PPS charger through the bench cable (no
  e-marker answered), the read now ends at `s=3 sync=1` (`CABLE NO GOODCRC`), with Rd
  kept (`st0=13`) and the contract held. A read of a real e-marker is not
  bench-verified yet.

## Energy journal (r226)

The energy totals checkpoint to a two-sector journal (kws-x1's
`energy_store` durability core: "EN02" pair on W25Q sectors 18/19 —
the top of the settings region — sequence + word-complements + COMMIT
records, power-cut recovery scanning past torn records,
erase-partner-then-claim rollover; the flash backend is passed per
call because the W25Q is shared, and no legacy-log migration exists
here). The interval is the ENERGY SAVE setting: OFF never writes
(RAM only), 5/10/30/60 s trade flash endurance for less power-loss
lag. Boot evidence: `[en] pair ready`, `[en] loaded mah=… mwh=…`;
failures log `[en] save FAIL`.

## Screenshot tool (r223)

`shot` arms a full repaint with the LCD's capture sink on (see the
console list); **`x` advances one screen** — the two together let a
host navigate and capture every screen without touching the buttons:
`python tools/fnb58-shot.py COM6 out.png`.

## Build and flash

```sh
./make-bin.sh rNNN          # cargo build --release + rust-objcopy (Git Bash)
                            # -> fnb58-bl-rNNN.bin   (bootloader, <= 16 KiB guard, padded)
                            # -> fnb58-app-rNNN.bin  (firmware, linked at 0x08004000)
                            # -> fnb58-full-rNNN.bin (1 MiB install image, trailer embedded) + md5s
                            # and copies them to the tracked fnb58-{bl,app,full}.bin
python tools/make-bin-dev.py  # Windows-native twin for test builds: writes
                              # fnb58-{bl,app,full}-dev.bin, never the tracked names
```

The tracked `fnb58-app.bin` / `fnb58-bl.bin` / `fnb58-full.bin` are
**r259 on bl10** (app at 0x08004000; byte-identical to the dev build
running on the bench tester, 2026-12-02). Round-tagged images from r255
and older are the 64 KiB layout and do not run on a bl10 device.

### Everyday update (app only, over USB CDC)

```sh
python tools/fnb58-flash.py COM6 fnb58-app-dev.bin   # pip install pyserial
```

Works from any state: if the tester is running the app, the flasher
sends `run-bootloader` itself (the app sets a battery-domain cookie,
BPR DT2 = 0xB007, and soft-resets; the bootloader consumes it), waits
for the re-enumeration (rescanning if Windows renumbers the COM port)
and flashes. Holding OK at reset enters the bootloader by hand. The
flasher writes nothing until the device answers `INFO` with a `[bl]`
line, reads the bootloader's base from it (`base=08004000`; absent = a
bl8-or-older device at 0x08010000), and refuses an image whose reset
vector is not within 4 KiB past that base — an app linked for the
other layout would pass every CRC and never boot. `--adopt
fnb58-app-rNNN.bin` writes a trailer for an app installed by other
means (the device CRCs its own flash against the local image first).

### Flash layout (bl10)

| Region | Range | Contents |
|---|---|---|
| Bootloader | 0x08000000..0x08004000 | `bootloader/` — CDC update port, about 12 KB used (64 KiB slot through bl8) |
| App | 0x08004000..0x080FF800 | this firmware (main + pdmin bins share `firmware/memory.x`) |
| Trailer | 0x080FF800..0x08100000 | image-valid metadata: magic `FNB5`, size, CRC-32, ~CRC |

The bootloader jumps to the app only when the trailer's CRC matches the
app bytes in flash **and** the vector table looks like this layout's
(SP in SRAM, Thumb reset vector within 4 KiB past 0x08004000, where
cortex-m-rt puts `Reset`); otherwise it stays in update mode — a
foreign image can no longer hang it (bl10; bl9 jumped into an r255 app
and stalled). The app sets `VTOR = board::APP_BASE` as its first act.
The bootloader's own sectors are hard-refused by its flash driver, and
the trailer is written only when the device's CRC of the written region
matches the host's, so an interrupted upload always leaves update mode
reachable.

The bootloader runs the vendor C CDC stack (2E3C:5740, same VID/PID as
the app console), shows an LCD banner + one beep, and serves a text
protocol: `INFO` / `BEGIN <size>` / a back-to-back stream of 2056-byte
CRC-checked blocks, one per 2 KiB sector / `COMMIT <size> <crc8>` /
`RESET`; every failure is a loud `[bl] ERR` / `[bl] NAK` line.

### Full install and recovery (mask-ROM DFU)

Only needed for a bootloader change or a bricked app. **BOOT0 (pin 44)
high at power-on** → the AT32 mask ROM enumerates as a DfuSe device
(2E3C:DF11, needs the WinUSB driver); it never touches PA13/PA14 and
cannot be erased, so this path always works.

```sh
python tools/fnb58-dfu.py fnb58-full-rNNN.bin   # pip install libusb1
```

It erases every 2 KiB sector the image covers, programs the non-blank
ones on DFU alt 0 (internal flash), reads the whole range back and
compares; release BOOT0 and power-cycle afterwards. The first erase
after power-on can report `errFIRMWARE` once — the tool retries. The
full image embeds the trailer (`tools/mkfull.py`), so the first boot
runs the app directly. `../fnb58-research/at32dfu.py` does **not**
work: it targets alt 1, the option bytes.

**Rollback to the old layout:** `fnb58-full-predump-bl8.bin`
(untracked, in this folder) is the exact flash dump taken before the
bl9 migration (bl8 + its app); installing it with `fnb58-dfu.py`
restores the 64 KiB layout, after which only 0x08010000-linked apps
boot.

**⚠ No way back to stock:** the first full erase destroyed the FNIRSI
firmware and its proprietary USB bootloader; `Fnb58V0.68.ufn` in
`../fnb58-research/` is useless without it. Re-flashing *this*
firmware is always possible via the BOOT0 DFU — which is also why the
SWD pins (PA13/PA14) are not needed and both images disable SWJ
(`SWJTAG_GMUX = 100`).

## Roadmap

1. ~~PD passthrough sniffer~~ — working since r268 (see its section);
   open: tell external power from VBUS power so a charger attached at
   boot without a device can wait instead of falling back to the sink.
2. ~~PD: the charger acknowledges Get_Source_Cap but never the
   Request~~ — resolved (the boot session completes contracts,
   r138–r179). ~~PD profiles screen / PPS~~ — shipped (r228–r237).
3. RTC driver on the confirmed 32 kHz crystal (PC14/15).
4. KXTJ3 tap/wake features. ~~W25Q128 logging~~ (the offline
   recorder, r239). ~~ADC (ripple/VBUS taps)~~ (the ripple scope,
   r199–r209).
5. ~~PC-link sentinels~~ — the OpenFNB58 stream carries live D+/D−
   from the ADC3 taps (PA3/PA2) since r293 (temperature since r136).
   Open: bench-check the values against a meter on a live data line.
6. Ripple at the stock rate: ADC1+ADC2 short-shift interleave on
   PA6/PA7 (≈3.4 MSPS at the current clocks — see pin note 2).
7. Pin follow-ups: meter VBAT (pin 1); resistance from PB10 (pin 21)
   to VDD (hard tie or pull-up?); find the RS2228 measure-path
   landing pins and PB2's non-default use; a continuity check on PA14
   before reusing it. The USART1 (PA9/PA10) Bluetooth link needs a
   BT-equipped unit.
