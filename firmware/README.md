# Laser scanning microscope firmware

Firmware for a Raspberry Pi Pico 2 that rasters an optical pickup (OPU) over a
sample, plus a Python client and a local web UI that drive it over USB. A
focus servo can lock the lens onto the surface during a scan, so the focus
coil current gives the height at every pixel.

| Axis | Key | Hardware |
| --- | --- | --- |
| Stage X | `SX` | TMC2209 stepper, STEP/DIR (absolute, ±6 mm from the power-on position) |
| Tracking | `T` | MCP4922 channel A → OPU tracking coil |
| Focus | `F` | MCP4922 channel B → OPU focus coil |
| Focus error signal (FES) | | MCP3208 channel 0, sampled at 5 kHz |

Axes are named by actuator (stage X/Y/Z for the stepper stage, tracking/focus
for the coils) so more stage axes can be added without renaming anything.
Core 0 handles USB, and core 1 runs the hardware jobs and, from a timer
interrupt, the FES sampler and focus servo. At power-up the stage stays put,
both coils are set to zero current, and the Pico's LED blinks twice.

## Layout

```
src/main.cpp               USB command server (entry point)
src/microscope_config.h    all firmware settings: wiring, calibration, timing
src/drivers/               MCP4922, MCP3208, TMC2209 drivers
src/motion/                unit conversions, stepper position tracking
src/scan/                  Scanner: raster scans, focus sweeps, moves (README: servo, timing)
src/servo/                 FES sampler and focus PID servo (timer interrupt)
src/io/                    serial command protocol (README: protocol + Python usage)
python/microscope.py       Python client / interactive prompt
python/microscope_config.py  Python client defaults (machine-specific ones: python/local/)
python/webui/              local web UI (server.py + static page)
python/simulator.py        simulated microscope for the UI and tests
python/COMMANDS.md         how to use the web UI and prompt
tests/                     host (PC) tests of the firmware against fake SDK headers
examples/                  standalone DAC and stepper bring-up programs
```

## Build and flash

Use the Raspberry Pi Pico VS Code extension (Compile / Run), or from a shell:

```sh
cmake -S . -B build -G Ninja      # once
cmake --build build
# hold BOOTSEL, plug in, then copy build/firmware.uf2 to the RP2350 drive
```

## Tests

```sh
cmake -S tests -B build/host-tests && cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
cd python && python3 -m unittest
```

The host tests run the real scanner, servo, motion, command and driver code
against simulated GPIO, SPI, time and timer interrupts, with a simulated FES
S-curve for the servo. The Python tests cover the client, and the web UI server
against `python/simulator.py`. None of them can check electrical timing,
mechanics, servo stability on the real actuator, or calibration.

## Use

```sh
python3 python/webui/server.py    # web UI on http://127.0.0.1:8000 (--simulate without hardware)
python3 python/microscope.py      # interactive prompt
```

See [python/COMMANDS.md](python/COMMANDS.md).

## Configuration

There are two settings files:

| File | Contains | Takes effect |
| --- | --- | --- |
| [src/microscope_config.h](src/microscope_config.h) | wiring, SPI clocks, DAC/stepper/ADC calibration, sweep pattern, settling times, IO margin, travel and memory limits, sampler rate, servo limits and starting gains | rebuild and flash |
| [python/microscope_config.py](python/microscope_config.py) | timeout, output paths, plot DPI, scan and sweep defaults | restart Python |
| `python/local/settings.json` (gitignored) | serial port, servo gains and S-curve calibration saved from the web UI | restart Python |

The Python client cannot read the firmware's calibration. If you change the Z
range in firmware, change the Z-sweep endpoints in the Python config to match.

### Calibration

- **Tracking / focus**: `calibration.tracking` and `calibration.focus` give the
  position at DAC code 0 and at code 4095. Either direction works, but tracking
  must increase with code. Equal endpoints mark an axis uncalibrated. An
  uncalibrated focus makes focus moves fail with status 2; tracking is required.
- **Stage X**: `stage_x_um_per_revolution` × `stage_x_steps_per_revolution` ×
  microstepping. With 500 µm/rev, 200 steps and x8, one pulse is 0.3125 µm.
  `stage_x_dir = false` flips +X for the inverted mounting. The driver's
  `dir_level_positive` is a separate setting, so flipping both cancels out.
  `stage_x_min_um` / `stage_x_max_um` limit every stage move and scan. The range
  must contain 0, which is the position at power-up.
- **Signal**: `signal = signal_offset + raw_count × signal_per_count`. The
  current `1.0 / 0.0` is a **placeholder** that reports raw ADC counts. A slope
  of 0 marks the signal uncalibrated: scans are disabled, but `ADC` still works.

### Timing

All values are in seconds:

| Setting | Used for |
| --- | --- |
| `tracking_step_settle_s` | tracking step between neighbouring scan points (part of each point's dwell) |
| `tracking_flyback_settle_s` | full-span tracking moves: scan start, each Flyback row return, `MOVE_*` |
| `focus_settle_s` | focus, in `MOVE_*` |
| `stage_x_settle_s` | stage X after every move |
| `io_margin_s` | lateness allowed at each scan deadline; must exceed one sampler tick (see [scan/README](src/scan/README.md#timing)) |

For moves, a settling time of 0 means no wait, so you can calibrate before the
times are measured. Scans require the tracking and stage values to be greater
than 0.

### Focus servo

| Setting | Meaning |
| --- | --- |
| `sampler_hz` | FES sampling (and servo) rate, 100–20000 Hz; 5 kHz uses about a quarter of core 1 |
| `focus_servo_min_um` / `focus_servo_max_um` | servo output limits; narrow them to keep the lens off the sample |
| `focus_lost_ticks` | ticks off the S-curve or at a limit before the lock counts as lost |
| `focus_gains` | starting `KP`/`KI`/`KD`, setpoint, `LOST` threshold and sign (change live with `SERVO`) |

See [src/scan/README.md](src/scan/README.md#sampler-and-focus-servo) for how
the servo works and [src/io/README.md](src/io/README.md#lock) for locking.

`sweep_pattern` selects `Flyback`, where every row scans toward +tracking, or
`Zigzag`, where alternate rows reverse. The configuration uses Flyback because
Zigzag showed direction-dependent offsets (hysteresis) between rows.

## Hardware notes

- **Power-up:** leave the Pico's USB cable plugged in and switch only the
  driver board's supply. The Pico stays powered by USB, and core 1 re-sends the
  coil currents every 100 ms between jobs, so a board that comes on later gets
  zero (or the last commanded) coil current within 0.1 s. Don't power the
  driver board while the Pico is unpowered: R3/R4 pull GP5/GP6 up to the
  board's 5 V and back-power the Pico, which has caused bad boots.
- The MCP4922 runs at VDD = 5 V, so its datasheet minimum logic-high is
  0.7 × VDD = 3.5 V. The Pico drives 3.3 V. It has worked so far, but it is
  outside the specification. If DAC writes ever look flaky, add a level
  shifter (e.g. 74AHCT125) on SCK, SDI, CS and LDAC.
- The MCP3208's 2 MHz maximum clock applies at 5 V. At 2.7 V it is about 1 MHz.
  The configured 1 MHz is safe at either supply.
