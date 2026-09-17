# XPA125B amplifier firmware for the HL2 N2ADR I/O board

Firmware that lets a **BG2FX XPA125B** 125 W HF amplifier follow the Hermes-Lite 2
automatically: hardware-timed PTT keying plus automatic band selection, with the
host SDR (R4) kept completely out of the keying path.

> **Background.** On 2026-06-30 the TBD62381 low-side output driver on the I/O
> board was destroyed while a host-controlled "PTT output" GPIO was being toggled
> by hand. This firmware exists so that failure mode cannot recur: PTT is derived
> from the HL2's hardware transmit/receive line in firmware, and there is no
> host-writable PTT pin at all.

---

## 1. Theory of operation

The amp needs exactly two signals, and this firmware provides exactly those two:

| Signal | I/O board pin | Nature | How it is driven |
|--------|---------------|--------|------------------|
| **PTT** (key) | **Out2** = J6 pin 2 | low-side switch (MOSFET to ground) | held to ground while the HL2 transmits |
| **Band** | **Out8** = J4 pin 8 | analog 0–5 V (RC-filtered PWM) | XPA125B's own band voltage from the TX frequency |
| **Ground** | any I/O board GND pad | — | common return for the amp |

PTT must be connected to **J6**, not the same-numbered J4 pin. J4 is a 5 V
push-pull logic output and is low during RX; connecting a ground-to-key input
there can look exactly like an amplifier that is permanently keyed. J6 is the
open-drain/low-side connector intended to pull the PTT input to ground.

**PTT** is sampled every 1 ms from `GPIO13_EXTTR`, the HL2's own T/R line:

```
EXTTR == 1  ->  RECEIVE   ->  Out2 low   ->  PTT released
EXTTR == 0  ->  TRANSMIT  ->  Out2 high  ->  MOSFET on -> J6-2 grounded -> amp keyed
```

Firmware v1.2 added three independent safety measures: EXTTR has a pull-up so an
undriven/reset FPGA defaults to RX, TX must be stable for 3 ms before PTT is
asserted (release is still immediate), and a 100 ms RP2040 watchdog resets a
stalled main loop. A continuously-low EXTTR is limited to three minutes; after
that PTT fails open and will not re-arm until EXTTR has returned to RX.

Firmware v1.3 made the release path strictly asymmetric: the first RX sample
releases PTT, while only TX is debounced. It also reserves the Out8 PWM pin from
direct I2C writes and makes the firmware build compile its board-library sources
instead of trusting a separately built static archive.

Firmware v1.4 adds a boot interlock and a strict band interlock. PTT starts
disarmed after every power-on or watchdog reset and cannot arm until EXTTR has
actually been observed in RX. An unknown/unsupported TX frequency prevents PTT,
and a cross-band frequency change during TX releases and latches PTT open until
RX. Read-only registers 33–40 identify the application profile and expose the
safety state to R4.

**Band voltage** is recomputed only when the host sends a new TX frequency over
I2C (R4 already does this). The 5-byte frequency is decoded by the board library
into a 1-byte frequency code; `fcode2band()` maps that to a band; `xiegu_band_volts()`
sets the PWM duty so the filtered DC on J4 pin 8 matches the XPA125B's own published
band-voltage table (its manual, sec 3.1.4 — NOT the FT-817 profile).

The host's *only* responsibility is sending the TX frequency. It does **not** key
the amp and must **not** write the output pins (see §6).

---

## 2. Why firmware, not host software

The N2ADR I/O board is explicitly designed this way. From `../README.md`:

> "Do NOT ask authors to modify SDR software! Write new firmware instead!"

Doing PTT in firmware buys three things the host path cannot:

1. **Failsafe** — PTT follows hardware T/R, so a host/network failure can never
   strand the amp keyed.
2. **No hot-switching** — keying is inside the HL2's T/R sequence, not racing it
   over Ethernet with guessed `key_on/off` delays.
3. **No foot-gun** — there is no host-writable PTT GPIO to toggle by accident.
   (The raw-GPIO toggles are exactly what killed the previous board.)

---

## 3. Safety notes (read before powering the amp)

- **v1.4: boot/band interlocks and telemetry.** PTT requires a witnessed RX
  state and a valid XPA125B band. Mid-TX band changes fail open. Profile `0xA5`
  and safety schema 1 let R4 reject generic or obsolete firmware in strict mode.
- **v1.3: immediate release and reproducible safety build.** RX releases PTT on
  its first sample; only assertion is debounced. Both Out2 PTT and Out8 band
  voltage are refused at the firmware's I2C write gate, and the build compiles
  that gate from source rather than linking a potentially stale archive.
- **v1.2: fail-safe EXTTR and watchdogs.** An undriven EXTTR defaults to RX,
  brief low glitches cannot key the amp, a stalled Pico automatically resets,
  and a failed-low EXTTR cannot hold PTT longer than three minutes. The maximum
  key timer deliberately requires a real RX transition before re-arming.
- **v1.1: Out2 is firmware-refused for I2C writes, not just re-corrected.**
  Earlier builds relied solely on the 1 ms main-loop reassertion to fix a stray
  I2C write to Out2 after the fact (sub-1ms exposure). v1.1 adds
  `io_output_write_allowed()` in `main.c`, which overrides a weak hook in
  `../n2adr_lib/i2c_slave_handler.c` and vetoes *any* I2C write — via
  `REG_OUT_PINS` or a direct `GPIO_DIRECT_BASE` write — before it ever touches
  Out2's GPIO. This holds even against a write from some I2C master other than
  R4. The host side (`src/command_loop/band_io.rs` in the R4 repo) independently
  masks the same writes, so this is defense in depth, not the only layer.

- **TBD62381AFWG limits: 50 V / 500 mA per channel, and NO inductive-load
  protection.** If anything on the keyed line is inductive (a relay coil), fit a
  flyback diode across it (cathode to the positive/supply side). The XPA125B PTT
  input is solid-state, so in the standard wiring below no diode is needed — but
  verify your amp before keying.
- **Out8 is band voltage only.** It is configured as PWM here. Never drive it as
  a digital output while it is wired to the amp's band input.
- **Set the HL2 TX lead-in / T/R delay** so EXTTR asserts a few ms before RF.
  This gives the amp's relays time to switch before power arrives. Verify on a
  scope during bring-up (EXTTR low → RF, with margin).
- At power-on and after any reset, `configure_pins()` drives every output low, so
  the amp is guaranteed un-keyed before the control loop starts.

---

## 4. Wiring / cable

XPA125B control connector (6-pin mini-DIN) ↔ HL2 I/O board:

| XPA125B ACC pin | Signal | I/O board |
|-----------------|--------|-----------|
| 2 | PTT (ground to key) | **J6 pin 2** (Out2 low-side) |
| 3 | Band voltage in | **J4 pin 8** (Out8 analog) |
| 6 | Ground | I/O board **GND** |

Set the XPA125B's band-data menu to **auto band-voltage** mode so it reads the
analog voltage on pin 3. See **`docs/XPA125B_CABLE.md`** in the R4 repo for the
full step-by-step cable build, pinouts, and continuity checks.

To move PTT to a different output: change `OUT_PTT` in `main.c`, rebuild, and
update both the cable and R4's wiring panel to match. Do **not** use Out1 (UART)
or Out8 (band voltage).

---

## 5. Band-voltage table (XPA125B native profile)

Produced by `xiegu_band_volts()` in `../n2adr_lib/ft817_band_volts.c`. These are
the values published in the XPA125B manual itself (sec 3.1.4, "XPA125B band
control voltage information"):

| Band | Voltage | Band | Voltage |
|------|---------|------|---------|
| 160 m | 0.23 V | 15 m | 1.84 V |
| 80 m | 0.46 V | 12 m | 2.07 V |
| 60 m | 0.69 V | 10 m | 2.30 V |
| 40 m | 0.92 V | 6 m (50 MHz) | 2.53 V |
| 30 m | 1.15 V | (other) | 0 V |
| 20 m | 1.38 V | | |
| 17 m | 1.61 V | | |

> Do **not** use `ft817_band_volts()` (0.33–3.33 V) for the XPA125B — that table
> is for an actual FT-817's own auto-band-data output and does not match what
> this amp expects, despite the term "FT-817 mode" showing up in some XPA125B
> discussion online. Confirmed against the XPA125B instruction manual, sec 3.1.4
> ("Connection method between XPA125B and other QRP radio").

---

## 6. Build & flash

Toolchain on this machine: Pico SDK at `/home/jesse/pico-sdk`, `arm-none-eabi-gcc`,
`cmake`. The build compiles the required `../n2adr_lib/*.c` sources directly so
the generated image cannot silently pick up a stale prebuilt board library.

```bash
export PICO_SDK_PATH=/home/jesse/pico-sdk
cd reference/HL2IOBoard/xpa125b
mkdir -p build && cd build && cmake .. && make
# -> build/main.uf2
```

Flash (RP2040 is USB-reflashable and survives independently of the output driver):

1. Power off the HL2.
2. Hold the **BOOTSEL** button on the Pico and plug its USB into the PC.
3. The Pico mounts as a USB drive. Copy `build/main.uf2` onto it.
4. The Pico reboots; its LED blinks slowly = firmware running.

The checked-in `main.uf2` in this directory is the byte-for-byte output of the
above and is the trusted image. (The `build/` directory is git-ignored.)

---

## 7. Bring-up checklist (once the replacement board/chip arrives)

1. Flash this firmware; confirm the LED blinks slowly.
2. **Before wiring the amp:** on the bench, scope J6 pin 2 vs ground while keying
   the HL2 (or grounding EXTTR) — confirm it goes to ground on TX, open on RX,
   and is open at idle/power-on.
3. Scope J4 pin 8 while changing bands in R4 — confirm the DC voltage matches the
   table in §5 for each band.
4. Only then connect the amp with the cable in §4, amp band menu = auto band-voltage.
5. First key into a dummy load at low drive; confirm the amp keys, follows bands,
   and un-keys cleanly with no hot-switching.

### PTT-to-RF timing measurement

Firmware cannot manufacture lead time from a signal that changes at the same
instant as RF. With a scope, observe EXTTR, J6 pin 2, and the RF envelope. J6
must pull low early enough for the amplifier relay to settle before RF appears,
including the 3 ms assertion qualification in this firmware. If it does not,
increase the HL2 hardware T/R lead-in; do not remove the RX-before-arm or
band-valid interlocks to compensate.

### Recommended independent hardware inhibit

For unattended operation, place a normally-open relay or optocoupler in series
with amplifier PTT, controlled by a physical AMP ENABLE switch and with a clear
keyed indicator. Any inductive coil needs a correctly oriented flyback diode.
For the strongest protection, use a hardware one-shot that opens the key line
after the station's maximum permitted transmission time; this remains effective
even if the Pico, FPGA, and host all fail together.

## 8. Safety telemetry registers (v1.4+)

| Register | Meaning |
|---:|---|
| 33 | Firmware profile (`0xA5` = XPA125B safety firmware) |
| 34 | Safety schema (`1`) |
| 35 | Status: bit 0 RX, 1 armed, 2 PTT asserted, 3 timeout latch, 4 valid band, 5 TX qualified, 6 band-change latch, 7 watchdog reset |
| 36 | Reset cause (`1` = watchdog) |
| 37–38 | Maximum PTT-on seconds since boot, big-endian |
| 39 | Active band code |
| 40 | Active frequency code |

These registers are firmware-owned and reject I2C writes.

---

## 9. Files

| File | Purpose |
|------|---------|
| `main.c` | The firmware (heavily commented — start here) |
| `CMakeLists.txt` | Build definition |
| `pico_sdk_import.cmake` | Pico SDK bootstrap (copied from `n2adr_basic`) |
| `main.uf2` | Trusted, source-built firmware image to flash |
| `.gitignore` | Ignores `build/` |
