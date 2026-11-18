# Laser scanning microscope firmware

Firmware for a Raspberry Pi Pico 2 that rasters an optical pickup (OPU) over a
sample and records its signal, plus a Python client that drives it over USB.

| Axis | Hardware | Notes |
| --- | --- | --- |
| X (slow) | TMC2209 stepper, STEP/DIR | Relative moves; no homing or limit switches |
| Y (fast) | MCP4922 channel A → tracking coil | Absolute position, DAC calibrated |
| Z (focus) | MCP4922 channel B → focus coil | Absolute position, DAC calibrated |
| Signal | MCP3208 channel 0 | Reported as "measured Z", see [calibration](#calibration) |

Core 0 handles USB, and core 1 runs the hardware jobs. Nothing moves at power-up.

## Layout

```
src/main.cpp               USB command server (entry point)
src/microscope_config.h    all firmware settings: wiring, calibration, timing
src/drivers/               MCP4922, MCP3208, TMC2209 drivers
src/motion/                unit conversions, stepper position tracking
src/scan/                  Scanner: raster scans and manual moves (README: timing)
src/io/                    serial command protocol (README: protocol + Python usage)
python/microscope.py       Python client / interactive prompt
python/microscope_config.py  Python client defaults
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

The host tests run the real scanner, motion, command and driver code against
simulated GPIO, SPI and time. They cannot check electrical timing, mechanics or
calibration.

## Configuration

There are two settings files:

| File | Contains | Takes effect |
| --- | --- | --- |
| [src/microscope_config.h](src/microscope_config.h) | wiring, SPI clocks, DAC/stepper/ADC calibration, sweep pattern, settling times, IO margin, travel and memory limits | rebuild and flash |
| [python/microscope_config.py](python/microscope_config.py) | serial port, timeout, output paths, plot DPI, scan defaults, Z-sweep defaults | restart Python |

The Python client cannot read the firmware's calibration. If you change the Z
range in firmware, change the Z-sweep endpoints in the Python config to match.

### Calibration

- **DAC (Y, Z)**: `dac_y` and `dac_z` give the position at code 0 and at code
  4095. Either direction works, but Y must increase with code. Equal endpoints
  mark an axis as uncalibrated. An uncalibrated Z makes `Z` and `MOVE` fail with
  status 2. Y is required.
- **Stepper (X)**: `slow_um_per_revolution` × `motor_full_steps_per_revolution`
  × microstepping. With 500 µm/rev, 200 steps and x8, one pulse is 0.3125 µm.
  `slow_dir = false` flips +X for the inverted mounting. The driver's
  `dir_level_positive` is a separate setting, so flipping both cancels out.
- **Signal**: `measured_z_um = z_offset_um + raw_count × z_um_per_count`. The
  current `1.0 / 0.0` is a **placeholder** that reports raw ADC counts. Setting
  the slope to 0 marks the sensor uncalibrated. That disables scanning, but raw
  `ADC` reads still work.

### Timing

All values are in seconds:

| Setting | Used for |
| --- | --- |
| `fast_settle_s` | Y step between neighbouring scan points (part of each point's dwell) |
| `fast_flyback_settle_s` | Y full-span moves: scan start, each Flyback row return, `MOVE` |
| `fine_settle_s` | Z, in `MOVE` |
| `slow_settle_s` | X after every move |
| `io_margin_s` | software allowance per SPI transfer in a scan (see [scan/README](src/scan/README.md#timing)) |

A setting that is zero disables the operations that need it: scans need all of
the Y and X settings, and `MOVE` needs Y, Z and X. The single-axis `Y`, `Z` and
`ADC` commands always work, so you can calibrate before the other values are known.

`sweep_pattern` selects `Flyback`, where every row scans toward +Y, or `Zigzag`,
where alternate rows reverse. The configuration uses Flyback because Zigzag
showed direction-dependent offsets (hysteresis) between rows.

## Hardware notes

- The MCP4922 runs at VDD = 5 V, so its datasheet minimum logic-high is
  0.7 × VDD = 3.5 V. The Pico drives 3.3 V. It has worked so far, but it is
  outside the specification. If DAC writes ever look flaky, add a level
  shifter (e.g. 74AHCT125) on SCK, SDI, CS and LDAC.
- The MCP3208's 2 MHz maximum clock applies at 5 V. At 2.7 V it is about 1 MHz.
  The configured 1 MHz is safe at either supply.
