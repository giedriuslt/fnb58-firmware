# fnb58-firmware

Open-source replacement firmware for the **FNIRSI FNB58** USB tester, written
in async Rust for its Artery AT32F403A. It turns the FNB58 into a USB power
meter, fast-charge trigger, PD analyser and ripple scope, with a clean UI and a
scriptable USB console.

> ⚠ Installing this firmware **permanently erases the FNIRSI firmware**. There
> is no way back to stock. Re-flashing *this* firmware is always possible.

<p align="center">
  <img src="docs/screens/01-overview.png" width="480" alt="Overview screen: 19.873 V, 2.817 A, 55.98 W on a 20 V PD 3.0 contract">
</p>

## Highlights

**Measurement**

- Live voltage, current and power with session peaks, plus the D+/D− line
  voltages, on one overview screen.
- Calibratable meter (voltage and current offset and gain against your own
  reference meter), ±8 A current range.
- Energy totals (Ah, Wh, time) checkpointed to flash so they survive a power
  cut, and a 10-minute power / voltage / current graph.
- Offline recorder: logs V/I to the tester's 16 MB flash at 1–60 s intervals
  (about 48 days at 1 s), resumes after a power loss, exports to CSV.
- Ripple scope with FFT (20–500 µs/div, auto or locked mV/div, run/hold).

**Fast-charge triggers**

- **USB PD 3.0**: fixed profiles, **PPS** (20 mV / 50 mA steps) and SPR
  **AVS** (9–20 V in 100 mV steps, bench-verified). At boot the tester only *listens*
  to the charger's offer, so the legacy protocols stay available on the same
  cable.
- **Qualcomm QC 2.0 / QC 3.0** (3.6–20 V in 200 mV steps, VBUS-verified so a
  lost step is corrected).
- **Samsung AFC** 9 V and 12 V, **Huawei FCP** and **SCP**.
- **DETECTION** tries every protocol in turn and lists what the charger speaks
  (needs an empty output, which goes up to 20 V).
- One TRIGGER picker shows what the charger offers and which protocol holds the
  output.

**PD analysis**

- **PD passthrough sniffer**: sits between a charger and a device without
  transmitting and shows their negotiation live. Switches on by itself when a
  device talks PD to the charger (SETTINGS > PD PASSTHROUGH forces it at boot).
  OVERVIEW then shows the device's contract, and TRIGGER is disabled until it is
  unplugged.
- **Cable e-marker read** (identity, speed, current rating, alt modes).
  The read needs the cable plugged in so it talks on the tester's CC1. If
  it doesn't, the CABLE screen shows TURN CABLE OVER: flip the plug at the
  tester end.

**Connectivity and safety**

- USB serial console: every trigger, screenshots and the recorder export are
  scriptable.
- **PC link**, at the same time as the console: speaks the stock FNB58 HID
  protocol, so [OpenFNB58](https://github.com/yeckel/OpenFNB58) works unchanged.
  With SETTINGS > PC PROTOCOL = K2 it speaks the WITRN K2's instead, which also
  carries the PD messages, for
  [witrn_pd_sniffer](https://github.com/JohnScotttt/witrn_pd_sniffer).
- Updates over USB through a CRC-checked bootloader: an interrupted update
  cannot brick the tester.

**Hardware**

- Artery **AT32F403A** (Cortex-M4F, 192 MHz, 1 MiB flash), TPA626 power
  monitor on a 10 mΩ shunt, FUSB302B PD PHY, KXTJ3 accelerometer (the screen
  flips automatically when the tester is turned over), 16 MB W25Q128 flash,
  320×240 ST7789V display.
- D+/D− are driven by the MCU's DACs and read by its ADC, so every legacy
  protocol is implemented in firmware and checked against the measured VBUS.
- Full pin map, bus map and reverse-engineering notes:
  **[Hardware.md](Hardware.md)**.

## Screens

Rendered from the firmware's real UI code with realistic bench data (see
[Screenshots](#screenshots)).

<table>
  <tr>
    <td><img src="docs/screens/01-overview.png" width="320" alt="Overview"></td>
    <td><img src="docs/screens/02-trigger.png" width="320" alt="Trigger picker"></td>
    <td><img src="docs/screens/03-pd-profiles.png" width="320" alt="PD profiles"></td>
  </tr>
  <tr>
    <td align="center">Overview: a laptop on a 20 V PD contract</td>
    <td align="center">Trigger picker: what the charger offers</td>
    <td align="center">PD fixed profiles, 20 V held</td>
  </tr>
  <tr>
    <td><img src="docs/screens/04-pps.png" width="320" alt="PPS"></td>
    <td><img src="docs/screens/05-qc3.png" width="320" alt="QC 3.0"></td>
    <td><img src="docs/screens/06-graph.png" width="320" alt="Graph"></td>
  </tr>
  <tr>
    <td align="center">PPS: an 8.40 V / 3.00 A contract</td>
    <td align="center">QC 3.0 stepped to 7.2 V</td>
    <td align="center">Graph: 10 minutes of a phone charging</td>
  </tr>
  <tr>
    <td><img src="docs/screens/07-energy.png" width="320" alt="Energy"></td>
    <td><img src="docs/screens/08-rec.png" width="320" alt="Recorder"></td>
    <td><img src="docs/screens/09-sniff.png" width="320" alt="PD sniffer"></td>
  </tr>
  <tr>
    <td align="center">Energy totals</td>
    <td align="center">Offline recorder running</td>
    <td align="center">PD sniffer: 9 V, then 20 V</td>
  </tr>
  <tr>
    <td><img src="docs/screens/10-ripple.png" width="320" alt="Ripple"></td>
    <td><img src="docs/screens/11-settings.png" width="320" alt="Settings"></td>
    <td><img src="docs/screens/12-cal.png" width="320" alt="Calibration"></td>
  </tr>
  <tr>
    <td align="center">Ripple scope: 42 mV p-p</td>
    <td align="center">Settings</td>
    <td align="center">Calibration</td>
  </tr>
  <tr>
    <td><img src="docs/screens/24-detect-done.png" width="320" alt="Detection"></td>
  </tr>
  <tr>
    <td align="center">Detection: what a charger speaks</td>
  </tr>
</table>

## Using it

| Button | Does |
|---|---|
| LEFT / RIGHT | previous / next screen; inside an editor, change the value |
| OK | open the page's menu or editor; confirm |
| BACK | step back out |

The bottom row of every screen shows what the buttons do there. Main screens:
OVERVIEW → TRIGGER → DETECTION → ENERGY → RECORDER → GRAPH → PD SNIFFER → CABLE →
RIPPLE → SETTINGS → CALIBRATION. Each trigger protocol's page opens from TRIGGER.

| Hold while plugging in | Starts |
|---|---|
| nothing | normal mode: USB serial console and PC link |
| **BACK** | normal mode, PD passthrough skipped for this start |
| **OK** | the USB update bootloader |

The FNB58's PD switch disconnects the CC lines: if PD shows nothing, check it
first.

## Flashing

Download `fnb58-full-<version>.bin` and `fnb58-app-<version>.bin` from the
release. The Python tools need Python 3 with `pyserial` (updates) or `libusb1`
(DFU).

### 1. First install: Artery ISP Programmer

A stock FNB58's flash is almost certainly **access-protected**, so the first
install must be done with Artery's **Artery ISP Programmer**, which can lift
the protection:

1. Open the case and **short the two pads marked `B` and `V`** just left of the
   MCU (tweezers or a bit of wire) while connecting the tester's **micro-USB
   PC port** to the PC (not one of the power input/output ports). `B`
   is the MCU's BOOT0 and `V` is 3.3 V, so the short pulls BOOT0 high: no
   soldering needed. The AT32's built-in ROM enumerates as a USB DFU device
   (`2E3C:DF11`).

   <p align="center">
     <img src="docs/images/boot0-pad.jpg" width="480" alt="FNB58 PCB: the B (BOOT0) and V pads left of the AT32 MCU, outlined in red">
   </p>
2. In Artery ISP Programmer, connect over **USB DFU**.
3. **Disable the access protection.** This mass-erases the whole flash,
   including the FNIRSI firmware and its bootloader.
4. Download **`fnb58-full-<version>.bin`** to address **`0x08000000`**.
5. Remove the short and power-cycle. The tester boots straight into the firmware.

The full image holds the bootloader, the app and the app's validity record,
so nothing else is needed.

### 2. Updates: over USB, case closed

Plug the tester into the PC normally and run:

```sh
python tools/fnb58-flash.py fnb58-app-<version>.bin
```

The script finds the tester's COM port by its USB id (`2E3C:5558`, as a K2
`0716:5060`, in update mode `2E3C:5740`). With more than one tester connected, give the port first:
`fnb58-flash.py COM6 <file>`. The other scripts in `tools` that talk to the
running tester do the same. The running firmware jumps into the bootloader by
itself; if it ever doesn't, hold **OK** while plugging in. The flasher checks
that the image fits the device's layout before writing, and the bootloader only
starts an app whose CRC matches, so an interrupted update just leaves the
tester in update mode: run the command again.

### 3. Bootloader updates and recovery: BOOT0 DFU

Only needed for a new bootloader or a full recovery. With the `B` and `V` pads
shorted while plugging in the micro-USB PC port (as in step 1 above):

```sh
python tools/fnb58-dfu.py fnb58-full-<version>.bin
```

It first dumps the whole flash to `fnb58-full-predump-<timestamp>.bin` (flash
that file back the same way to roll back), and it refuses to erase anything on
a protected chip; use Artery ISP Programmer in that case. On Windows the DFU
device needs the WinUSB driver.

Flash layout and bootloader details:
[Hardware.md](Hardware.md#flash-layout-and-bootloader).

## Building

```sh
./make-bin.sh <tag>      # -> fnb58-bl-<tag>.bin, fnb58-app-<tag>.bin, fnb58-full-<tag>.bin
```

Requires Rust with the `thumbv7em-none-eabihf` target, the Arm GNU toolchain
and the ArteryTek AT32F403A/407 firmware library (for the vendor USB stack);
see [Hardware.md](Hardware.md#build). The pure-logic crates have host tests:
`cargo test -p settings-core -p ripple-core -p trigger-core`.

## Screenshots

`python tools/fnb58-shot.py out.png` captures the tester's current screen
over the console. The images in this README come from `tools/docs-shots`,
which compiles the firmware's real `ui.rs` on the PC against a recording fake
of the display and a simulated bench state:

```sh
cargo run --manifest-path tools/docs-shots/Cargo.toml -- docs/screens
```

## Credits

- [kws-x1-standalone-rs](https://github.com/kralonur/kws-x1-standalone-rs):
  the UI design, the PD stack (`fusb302-pd`, `pd-protocol`), the charging
  protocol crates and many features are ported from it.
- [OpenFNB58](https://github.com/yeckel/OpenFNB58): the PC-link protocol.
- [witrn_pd_sniffer](https://github.com/JohnScotttt/witrn_pd_sniffer) and its
  `witrnhid`, [witrn-usb-tester](https://github.com/arm64x/witrn-usb-tester): the
  WITRN K2's PC protocol.
- [`embassy-at32`](https://github.com/giedriuslt/at32f403a-embassy-rs): the
  AT32F403A HAL.

The firmware crates are licensed MIT OR Apache-2.0.
