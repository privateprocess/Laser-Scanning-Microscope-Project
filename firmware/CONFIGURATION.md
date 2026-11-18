# Where to change settings

There are two user-editable configuration files:

| File | Settings | How changes take effect |
| --- | --- | --- |
| [src/microscope_config.h](src/microscope_config.h) | GPIO wiring, SPI clocks, ADC channel, DAC calibration, X direction/microstepping, ADC distance scale, settling times, IO allowance, travel and memory limits | Rebuild and flash the Pico |
| [python/microscope_config.py](python/microscope_config.py) | Interactive serial port, timeout, output directory/files, plot DPI, fetch limit, default scan origin/averaging, Z sweep endpoints/count/settling | Restart Python/IDLE |

The firmware function `microscope::scanner_config()` explicitly supplies every
scanner configuration field. `main.cpp` uses it to construct the one scanner.
Current values were preserved during consolidation, including inverted X,
ADC channel 0, the 50 µs IO allowance and the 256 KiB image budget. Calibration
marked as a placeholder is still a placeholder.

`scan.h` and `conversions.h` define configuration types. Their zero initializers
represent missing settings, not a second microscope configuration. Constructing
a scanner with only those defaults returns `InvalidConfiguration` before hardware
initialization. Do not tune hardware in those headers. Bare-driver constants
such as 4095 (12-bit full scale) describe the hardware/protocol, not calibration.

Examples in `src/microscope_config.h`:

```cpp
config.adc_channel = drivers::MCP3208::Channel::CH0;
config.calibration.slow_um_per_revolution = 500.0; // positive magnitude
config.calibration.slow_dir = false;             // inverted X
config.io_margin_s = 0.000050;                    // seconds
```

Select the scan pattern in `src/microscope_config.h`:

```cpp
config.sweep_pattern = scan::Scanner::SweepPattern::Zigzag; // microscope default
// Use scan::Scanner::SweepPattern::Flyback for same-direction sweeps.
```

Zigzag scans the first row toward increasing Y, reverses on the next row, and
holds Y at the shared endpoint while X moves and settles. It has no inter-row
flyback write or flyback delay. Returned image columns always increase in Y;
Python commands, CSV files, and plots use the same format in either mode.
The setting applies to all scans after rebuilding and flashing.

Y has two independent settling settings, both in seconds:

- `fast_settle_s`: small steps between scan points, reserved within each dwell.
- `fast_flyback_settle_s`: initial scan positioning, every row flyback, and Y
  positioning in `MOVE`. This wait overlaps X motion/settling. It adds scan
  overhead without reducing the per-point sampling window or active sweep Hz.

Set the flyback value to your measured full-span settling time; for example, **if measured as 5 ms**, use
`config.fast_flyback_settle_s = 0.005;`. Both must be positive for scans. An unset
(zero) flyback time rejects scans and MOVE before output changes, while individual
DAC calibration commands remain available. Zigzag still requires this setting
for the initial Y positioning, but does not apply it between rows.
Rebuild and flash after changing it;
the Python scan command does not need to change.

Examples in `python/microscope_config.py`:

```python
SERIAL_PORT = "/dev/ttyACM0"  # None prompts each time
TIMEOUT_S = 120.0
SCAN_SAMPLES_PER_POINT = 1   # -1 selects maximum fitting the sampling window
```

An explicit Python command option/API argument overrides its client default.
Scan extents, spacing and frequency remain per-command parameters. The firmware
protocol still defaults to one reading if its optional count is omitted.
The client cannot query firmware calibration: after changing Z travel, update
the Python Z sweep endpoints as well. Python sweep settling controls only that
sequence of individual Z/ADC commands, not firmware raster or MOVE timing.

`tests/scan_test.cpp` and Python tests contain simulation inputs and expected
results. They do not configure the Pico and should not be edited to tune it.
The named `timing_config()` fixture intentionally exercises a tighter allowance
than the microscope to check deadline failure behavior.
