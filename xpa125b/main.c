// SPDX-License-Identifier: MIT
//
// XPA125B amplifier firmware for the Hermes-Lite 2 N2ADR I/O board.
//
// Based on N2ADR's n2adr_basic example.
//   Copyright (c) 2022-2023 James C. Ahlstrom <jahlstr@gmail.com>  (original example + n2adr_lib)
//   Copyright (c) 2026 R4 project.
//   Licensed under the MIT license. See ../MIT.txt.
//
// =============================================================================
// WHY THIS FIRMWARE EXISTS  (read this before touching anything)
// =============================================================================
//
// The BG2FX XPA125B is a 125 W HF amplifier. To drive it safely from the HL2 we
// need to do exactly two things, and NOTHING else:
//
//   1. PTT (amp keying):  hold the amp's PTT line to ground while, and only
//      while, the radio is actually transmitting.
//   2. Band selection:    present an analog "band voltage" (the XPA125B's own
//      published scheme, ~0.23 V .. 2.53 V, per its manual sec 3.1.4 -- NOT the
//      FT-817 scheme) so the amp selects the correct low-pass filter.
//
// The whole point of doing this in Pico FIRMWARE instead of in the host SDR
// (R4) is SAFETY and CORRECTNESS:
//
//   * PTT is derived from GPIO13_EXTTR -- the HL2's HARDWARE transmit/receive
//     line -- polled every 1 ms in the loop below. It is therefore impossible
//     for the host software, a network glitch, or a crash to leave the amp
//     keyed: if the HL2 is not transmitting, EXTTR says "receive" and we drop
//     PTT within ~1 ms, unconditionally, every single loop iteration.
//
//   * There is NO host-writable "PTT pin". The previous design let the host
//     toggle the amp's key line as a raw GPIO over the network. A stray toggle
//     of that low-side output (with an inductive load and no flyback diode) is
//     what destroyed the TBD62381 output driver on 2026-06-30. This firmware
//     removes that failure mode by construction: PTT follows hardware T/R, full
//     stop. The host's ONLY job is to send the TX frequency over I2C (which it
//     already does); the band voltage is then computed here, on the board.
//
// This mirrors N2ADR's explicit design intent (see HL2IOBoard/README.md):
//   "Do NOT ask authors to modify SDR software! Write new firmware instead!"
//
// =============================================================================
// HARDWARE FACTS THAT MAKE THIS SAFE OR UNSAFE
// =============================================================================
//
// Low-side switches (connector J6): each OutN pin drives BOTH a 5 V push-pull
// output (J4 pin N) AND the drain of a low-side MOSFET (J6 pin N) inside a
// TBD62381AFWG. Writing the GPIO HIGH turns the MOSFET ON, shorting J6 pin N to
// ground. The XPA125B PTT input is "ground to key", so a low-side switch is the
// electrically correct driver for it.
//
//   TBD62381AFWG absolute maximum: 50 V, 500 mA per channel.
//   >>> It has NO built-in protection against inductive kickback. <<<
//   If anything on the keyed line is inductive (a relay coil), you MUST fit a
//   flyback diode across it or the back-EMF spike will punch through the driver.
//   The XPA125B PTT input is solid-state (opto/transistor), so in the standard
//   wiring no external diode is required -- but verify your amp before keying.
//
// Band voltage (Out8 / J4 pin 8): this pin has an RC filter and is driven by
// the Pico's PWM (see configure_pins(use_pwm4a=true)). xiegu_band_volts() sets
// the PWM duty so the filtered DC equals the XPA125B's published band voltage
// (manual sec 3.1.4 -- 0.23-2.53 V, NOT the FT-817 0.33-3.33 V table). Out8
// must therefore be used ONLY as band voltage here -- never as a digital output.
//
// EXTTR polarity (from HL2IOBoard/README.md and n2adr_lib):
//   GPIO13_EXTTR == 1  ->  RECEIVE
//   GPIO13_EXTTR == 0  ->  TRANSMIT
// So PTT-asserted (MOSFET ON, GPIO HIGH) must happen when EXTTR == 0. That is
// exactly `gpio_put(OUT_PTT, !is_rx)` below. Getting this backwards would key
// the amp during receive -- double-check it if you ever change the pin.
//
// =============================================================================
// PIN ASSIGNMENT  (change here, and match your cable + the R4 wiring panel)
// =============================================================================
//
//   PTT  -> Out2  (GPIO19_Out2)  == J6 pin 2 low-side  -> XPA125B PTT (ground-to-key)
//   Band -> Out8  (GPIO08_Out8)  == J4 pin 8 analog    -> XPA125B band-voltage input
//   GND  -> any I/O board ground                        -> XPA125B ACC ground
//
// Out1 is avoided because it doubles as the UART TX pin; Out8 is reserved for
// band voltage. Out2 is a clean, unshared low-side output.

#include "../hl2ioboard.h"
#include "../i2c_registers.h"
#include <hardware/watchdog.h>

// ---- Firmware version, reported back to the host over I2C (REG_FIRMWARE_*). ----
// Bump the minor number on every functional change so R4 can confirm which
// firmware is actually running on the Pico.
uint8_t firmware_version_major = 1;
uint8_t firmware_version_minor = 4;

#define XPA125B_PROFILE_ID 0xA5
#define XPA125B_SAFETY_SCHEMA 1

#define SAFETY_EXTTR_RX       0x01
#define SAFETY_PTT_ARMED      0x02
#define SAFETY_PTT_ASSERTED   0x04
#define SAFETY_TIMEOUT_LATCH  0x08
#define SAFETY_BAND_VALID     0x10
#define SAFETY_TX_QUALIFIED   0x20
#define SAFETY_BAND_CHANGE    0x40
#define SAFETY_WATCHDOG_RESET 0x80

// ---- The single low-side output used to key the amplifier's PTT line. ----
// To move PTT to a different output, change ONLY this line (and your cable and
// the R4 wiring panel). Do not use GPIO16_Out1 (UART) or GPIO08_Out8 (band V).
#define OUT_PTT GPIO19_Out2
_Static_assert(OUT_PTT != GPIO08_Out8, "PTT cannot share the band-voltage output");

// EXTTR must be low for this many consecutive 1 ms samples before the amp is
// keyed. Release remains immediate on the first high sample.
#define PTT_ASSERT_DEBOUNCE_MS 3

// A continuously-low/faulted EXTTR must not key the amplifier forever.  Three
// minutes accommodates normal voice/digital transmissions while bounding a
// failed-low input. After expiry, EXTTR must return high before PTT can re-arm.
#define PTT_MAX_ON_MS (3 * 60 * 1000)

// Reset the Pico if the main loop stops servicing the watchdog. configure_pins()
// drives all outputs low immediately after reboot, so a firmware stall cannot
// leave the low-side PTT switch asserted indefinitely.
#define MAIN_LOOP_WATCHDOG_MS 100

// ---------------------------------------------------------------------------
// I2C write veto (defense in depth): refuse ANY I2C-driven write to OUT_PTT
// or the PWM band-voltage output, whether via REG_OUT_PINS or a direct
// GPIO_DIRECT_BASE write. Overrides the
// weak default in i2c_slave_handler.c, so this holds even against a write
// from some other I2C master on this bus -- not just R4, which the host-side
// mask in src/command_loop/band_io.rs already blocks. Without this, a raw
// I2C write to Out2 would still briefly touch the pin before the 1 ms loop
// below corrects it; with this, it never touches the pin at all.
// ---------------------------------------------------------------------------
bool io_output_write_allowed(uint gpio)
{
	return gpio != OUT_PTT && gpio != GPIO08_Out8;
}

bool io_register_write_allowed(uint8_t reg)
{
	return reg < REG_FW_PROFILE || reg > REG_ACTIVE_TX_FCODE;
}

static bool xpa_band_is_valid(uint8_t band)
{
	switch (band) {
	case BAND_160:
	case BAND_80:
	case BAND_60:
	case BAND_40:
	case BAND_30:
	case BAND_20:
	case BAND_17:
	case BAND_15:
	case BAND_12:
	case BAND_10:
	case BAND_6:
		return true;
	default:
		return false;
	}
}

int main(void)
{
	// Remembered state so we only recompute the band voltage when something
	// actually changes -- keeps the loop cheap and the PWM steady.
	static uint8_t current_tx_fcode = 0;   // last TX frequency code we acted on
	static uint8_t tx_band = 0;            // band code derived from current_tx_fcode
	uint32_t tx_low_samples = 0;
	uint32_t ptt_on_ms = 0;
	uint32_t max_ptt_on_ms = 0;
	bool ptt_timeout_latched = false;
	bool band_change_latched = false;
	bool ptt_armed = false;
	bool band_valid = false;
	bool watchdog_reset = watchdog_caused_reboot();
	bool is_rx;

	// configure_pins(use_uart1, use_pwm4a):
	//   use_uart1 = false -> we do not use the UART; Out1/In1 stay plain GPIO.
	//   use_pwm4a = true  -> REQUIRED so Out8 (J4 pin 8) is PWM for band voltage.
	// This call also sets every OutN LOW (PTT released) before the loop starts,
	// so the amp is guaranteed un-keyed at power-on / after a Pico reset.
	configure_pins(false, true);

	// Make the safety-critical output benign before bringing up optional USB
	// stdio.  USB initialization is not part of the PTT path and must never be
	// able to postpone releasing the amplifier during boot or watchdog reset.
	gpio_put(OUT_PTT, 0);
	stdio_init_all();

	// The shared library deliberately leaves EXTTR without pulls. For amplifier
	// keying, an undriven input must fail to RX, never TX, so add a pull-up here.
	gpio_pull_up(GPIO13_EXTTR);

	// Slowly blinks the on-board LED so you can see the firmware is alive.
	configure_led_flasher();

	// Pause-on-debug avoids surprise resets while developing with a probe.
	watchdog_enable(MAIN_LOOP_WATCHDOG_MS, true);

	while (1) {
		// 1 ms poll interval. This is the PTT reaction time and it is far
		// fast relative to station-control timing. The HL2 lead-in must still be
		// measured and configured to exceed this qualification plus amplifier
		// relay settling time. (Do not remove: it also paces the loop.)
		sleep_ms(1);
		watchdog_update();

		is_rx = gpio_get(GPIO13_EXTTR);

		// Process frequency before PTT. No valid/supported TX frequency means
		// fail open. A band change while EXTTR is low also fails open until RX;
		// changing an amplifier filter while RF may be present is never safe.
		if (current_tx_fcode != new_tx_fcode) {
			uint8_t new_band = fcode2band(new_tx_fcode);
			bool new_band_valid = xpa_band_is_valid(new_band);
			if (!is_rx && current_tx_fcode != 0 &&
			    (!new_band_valid || new_band != tx_band))
				band_change_latched = true;
			current_tx_fcode = new_tx_fcode;
			tx_band = new_band;
			band_valid = new_band_valid;
			xiegu_band_volts(tx_band);
		}

		// ---------------------------------------------------------------------
		// PTT: the safety-critical part. Read the HL2 hardware T/R line and set
		// the low-side PTT output through the debounce and timeout interlocks.
		//
		//   EXTTR == 1 (RX)  -> is_rx = true  -> gpio_put(OUT_PTT, 0) -> released
		//   EXTTR == 0 (TX)  -> is_rx = false -> gpio_put(OUT_PTT, 1) -> keyed
		//
		// RX releases immediately. TX must remain stable for 3 ms, and a
		// continuously-low input is bounded by PTT_MAX_ON_MS.
		// ---------------------------------------------------------------------
		if (is_rx) {
			// Release immediately and require a fresh stable-low interval before
			// the next assertion. RX also clears a previous maximum-on timeout.
			gpio_put(OUT_PTT, 0);
			tx_low_samples = 0;
			ptt_on_ms = 0;
			ptt_timeout_latched = false;
			band_change_latched = false;
			ptt_armed = true;
		}
		else if (ptt_armed && band_valid && !ptt_timeout_latched && !band_change_latched) {
			if (tx_low_samples < PTT_ASSERT_DEBOUNCE_MS)
				tx_low_samples++;

			if (tx_low_samples >= PTT_ASSERT_DEBOUNCE_MS) {
				if (ptt_on_ms < PTT_MAX_ON_MS) {
					gpio_put(OUT_PTT, 1);
					ptt_on_ms++;
					if (ptt_on_ms > max_ptt_on_ms)
						max_ptt_on_ms = ptt_on_ms;
				}
				else {
					// Fail open until EXTTR has genuinely returned to RX.
					gpio_put(OUT_PTT, 0);
					ptt_timeout_latched = true;
				}
			}
		}
		else {
			gpio_put(OUT_PTT, 0);
			tx_low_samples = 0;
		}
		// Read-only safety telemetry. Individual byte reads are intentionally
		// simple so the I2C ISR remains bounded and never calls application code.
		uint8_t safety = 0;
		if (is_rx) safety |= SAFETY_EXTTR_RX;
		if (ptt_armed) safety |= SAFETY_PTT_ARMED;
		if (gpio_get(OUT_PTT)) safety |= SAFETY_PTT_ASSERTED;
		if (ptt_timeout_latched) safety |= SAFETY_TIMEOUT_LATCH;
		if (band_valid) safety |= SAFETY_BAND_VALID;
		if (tx_low_samples >= PTT_ASSERT_DEBOUNCE_MS) safety |= SAFETY_TX_QUALIFIED;
		if (band_change_latched) safety |= SAFETY_BAND_CHANGE;
		if (watchdog_reset) safety |= SAFETY_WATCHDOG_RESET;
		uint32_t max_seconds = max_ptt_on_ms / 1000;
		if (max_seconds > 0xffff) max_seconds = 0xffff;
		Registers[REG_FW_PROFILE] = XPA125B_PROFILE_ID;
		Registers[REG_SAFETY_SCHEMA] = XPA125B_SAFETY_SCHEMA;
		Registers[REG_SAFETY_STATUS] = safety;
		Registers[REG_RESET_CAUSE] = watchdog_reset ? 1 : 0;
		Registers[REG_MAX_PTT_SECONDS_MSB] = (uint8_t)(max_seconds >> 8);
		Registers[REG_MAX_PTT_SECONDS_LSB] = (uint8_t)max_seconds;
		Registers[REG_ACTIVE_TX_BAND] = tx_band;
		Registers[REG_ACTIVE_TX_FCODE] = current_tx_fcode;
	}
}
