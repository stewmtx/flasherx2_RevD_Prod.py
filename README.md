code to Run on Raspberry Pi 5 with 2025-10-01-raspios-trixie-arm64-full.img Operating System
drives a production Trojan Horse Flasher Board LEDs
also drives the associated Test Fixture Board with the OPT4060 optical sensors and takes measurements

things to test for
  1. is the LED present
  2. is the current limiting resistor correct valur to allow correct brightness
  3. are there any solder shorts on the board that would cause the wrong color, or an incorrect ON state
  4. are there any unsoldered pins that would cause an error
  5. LEDs are driven at OFF state to measure environmnt the OPT4060 is in, and subtract from any measurements
  6. LEDs are driven at 50%, 75%, and 100% at assure LEDs are not heat damaged during soldering (this can probably be pared back once more data is collected)
  7. LEDs are driven to OFF state to assure they are all off
  8. this code gives a clear pass/fail (red or green colored window with error/or pass)

# Purpose: Production-fast AL5887 + OPT4060 tester using baked ABS windows and optional baked channel-map.
# - Simultaneous per-tuple drive (both LED pairs together) (this says both instead if 12 because i only had 2 operational LED/OPT4060 sensors available to test with, the code need to be modified to drive 12
# - Colors: RED, GREEN, BLUE, WHITE
# - Brightness: 0x40, 0x80, 0xFF
# - Latency measured (not gated)
# -         Latency measures the time between:
# -         (1) The instant we issue the LED ON write commands, and
# -         (2) The instant the OPT4060 sees enough ?lin rise on the sensor�s dominant color channel to exceed a brightness threshold appropriate for the brightness (0x40, 0x80, 0xFF).
# -         It is purely a perceived light-on detection delay, not an electrical timing.
# -         Latency does NOT measure:
# -         I2C bus turnaround,
# -         GPIO timing,
# -         OPT4060 conversion time directly.
# - Gates: ?lin_min, color-dominance ratio (RED as before; GREEN/BLUE=1.20), ABS windows (from your bootstrap)
# - If BAKED_MAP is provided: no pre-test light. If empty: learns map once, then runs.
# - First sweep diagnostic prints per-channel ?lin arrays for quick mapping sanity check.
# - CR3: Operator popup (Tkinter) and plain-English failure messages.
# - CR4: ABS window fix (raise BLUE/GREEN 0xFF caps to 60M, remove RED ABS); banner shows RevD.
# - CR5: Residual-after-OFF now GATES overall result (hard FAIL when residual > OFF_RESIDUAL_LIN).
