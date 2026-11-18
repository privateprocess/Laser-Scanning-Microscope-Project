# Hardware bring-up examples

Small standalone programs for testing one piece of hardware at a time. They
use the same drivers and wiring (`src/microscope_config.h`) as the main
firmware, but are not built by default:

```sh
cmake -S . -B build -DMICROSCOPE_BUILD_EXAMPLES=ON
cmake --build build
# flash build/examples/dac_sine.uf2 or build/examples/stepper_serial.uf2
```

Reflash `firmware.uf2` afterwards to get the microscope back.

- **`dac_sine`**: drives MCP4922 channel A with a sine and channel B with a
  phase-shifted copy (default 1 Hz, 90°). With channel A on a scope's X input
  and channel B on Y you get a Lissajous figure: a circle at 90°. Edit the
  constants at the top to change frequency, phase, amplitude or centre. Note
  that this moves the tracking and focus coils over their full range.
- **`stepper_serial`**: a minimal USB serial console for the TMC2209. Commands
  (counts are raw driver pulses, + = CCW): `PING`, `GO REL <steps> <pps>`,
  `STOP`, `EN <0|1>`, `MS <8|16|32|64>`, `STATUS`.
