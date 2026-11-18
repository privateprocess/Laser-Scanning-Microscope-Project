# Microscope scanning

Axis convention: **X = slow TMC2209 stepper**, **Y = MCP4922 channel A fast axis**,
**Z = MCP4922 channel B fine axis**. ADC-derived Z is the measured signal converted
to microns; it is independent of the commanded fine-Z position.

`Scanner` owns one DAC, one ADC, and one `motion::MotionController`. The motion
controller owns one stepper driver, generates all slow-axis movements through
that driver, and tracks commanded position in pulses. There is no encoder or
physical homing. The unused kinematic-model placeholder has been removed.

The main application accepts USB commands; see [the command reference](../io/README.md)
for every command, response, and Python example. Core 1 executes blocking scan or
manual operations while core 0 services IO. Ownership and busy checks prevent
manual commands from changing the DAC or stepper during acquisition.

## Calibration

Edit [microscope_config.h](../microscope_config.h) for all firmware settings;
`main.cpp` constructs the scanner from that configuration. See the
[configuration guide](../../CONFIGURATION.md) for firmware versus Python settings.

`motion/conversions.h` and `.cpp` contain shared DAC, pulse, speed, and ADC
conversions. `Scanner::Calibration` aliases that module's calibration type.
The microscope configuration sets tracking Y to -500..+500 um. Focus Z independently maps code 0 to
an arbitrary 0 um reference and code 4095 to -1000 um (the assumed total 1 mm
stroke downwards, with positive Z pointing up). Configure its code endpoints via
`dac_z.zero_scale_um` / `dac_z.full_scale_um`; these are independent of measured
ADC Z slope/offset. Slow X is 500 um/revolution and 200 motor full steps/revolution. At x8 microstepping the slow increment is 0.3125 um; DAC
increment is about 0.2442 um. Ranges depend on actual reference/gain/current-driver
and actuator calibration. ADC scale is `offset + raw_count * slope`.

Slow-axis inversion is configured independently of the travel magnitude:

```cpp
config.calibration.slow_um_per_revolution = 500.0; // always positive
config.calibration.slow_dir = false; // inverted mounting; true uses normal pulse sign
```

`slow_dir=true` maps positive X to positive driver pulses; `false` reverses that
mapping. The generic calibration direction is true; `microscope_config.h` explicitly selects
false for the inverted microscope. The micron-per-pulse conversion is signed,
while speed and resolution checks use its magnitude. Returned X coordinates and
manual move distances keep the user's sign convention, and successful scans
still return to their entry position. `motor.dir_level_positive` independently
defines the GPIO level for positive **driver** pulses; reversing both settings
cancels the reversal. Configure direction before startup and rebuild/reflash;
changing it during operation would invalidate the saved pulse coordinates.

Zero ADC slope means uncalibrated: raw ADC and manual DAC commands still work,
while scan is rejected. Zero settling times or zero relative travel limit also
permit DAC/ADC setup but disable operations that need those values. Supply
measured Y small-step (`fast_settle_s`, for scans) and full-span
(`fast_flyback_settle_s`, for scan positioning/flyback and MOVE) settling times,
Z (`fine_settle_s`, for MOVE only), and X (`slow_settle_s`) settling times, plus
the allowed displacement from each operation's start.
A relative limit cannot enforce absolute mechanical travel across repeated jogs.
The microscope configuration currently contains a placeholder ADC slope of 1.0; it is not a
measured micron scale. Do not interpret it as calibrated data.

## Scan request

```cpp
auto image = scanner.scan({
    .x_extent_um = 25, .x_resolution_um = 2.5,
    .y_extent_um = 100, .y_resolution_um = 5,
    .sweep_hz = 5, .slow_speed_um_s = 100,
    .origin = Scanner::Origin::Center,
    .return_to_origin = true,
    .samples_per_point = 8, // 1 by default; -1 fills the available sampling window
});
```

The slow-axis X extent is signed; sign selects row direction. Fast-axis Y extent
is nonnegative. Spacing is positive. Origins are Center, BottomLeft, BottomRight,
TopLeft, and TopRight, in Cartesian X/Y coordinates. The selected point of the
requested rectangle is physically anchored at the current commanded X position
and `Config::fast_origin_um` on Y (default DAC calibrated zero).

Each axis has `floor(abs(extent) / spacing) + 1` samples. A nondivisible endpoint
is omitted, and all positions are rounded to hardware increments. The requested
rectangle, not the truncated grid, determines its center. Spacing finer than a
hardware increment is rejected. Quantized X/Y coordinates are returned, rather
than falsely claiming the ideal requested positions.

Before acquisition, both axes move to the first point and settle. Select
`config.sweep_pattern` in `microscope_config.h`:

- `Scanner::SweepPattern::Zigzag` (microscope default): the first row sweeps
  toward increasing Y, the next toward decreasing Y, alternating thereafter.
  Between rows, Y stays at the last sampled grid point while X moves and settles.
  There is no flyback DAC write or flyback settling delay between rows.
- `Scanner::SweepPattern::Flyback`: every row sweeps toward increasing Y.
  Between rows the DAC returns to the row start while X moves, then both settle.

At each point the ADC is sampled before the NEXT DAC command. Reverse rows are
stored in increasing-Y column order, so image/CSV/FETCH formats remain unchanged.
The same endpoint is sampled on adjacent rows at their different X positions.
Z holds its previous DAC setting during the entire scan.

Nominal dwell is `1 / (columns * sweep_hz)`. Flyback, X movement, initial/row
settling, and return add time beyond `1 / sweep_hz` per active row. Each dwell
includes DAC update, small-step settling (`fast_settle_s`) and ADC acquisition.
Initial Y positioning and every row flyback instead wait for
`fast_flyback_settle_s`, measured from completion of the DAC write. This wait
overlaps X motion/settling: acquisition starts after both axes are ready.
Increasing flyback settling extends total scan time but does not reduce the
per-point sampling window or change active sweep Hz. Both Y settings must be
positive for scanning. Choose the small-step value for the largest adjacent
step you intend to scan and the flyback value for full-span positioning.
Zigzag still uses full-span settling for initial positioning. After that it uses
only the small-step delay within rows and X settling between rows. The small-step
time must accommodate movement in either Y direction. There is no feedback-controlled
ramp or correction for direction-dependent actuator hysteresis. Deadline overruns fail
rather than emitting compressed catch-up DAC commands. Slow motion has no
acceleration ramp; choose a speed the motor/stage can start at reliably.

## Per-point averaging

`Parameters::samples_per_point` accepts a positive exact count or `-1` for the
largest schedulable count. The default is 1. The DAC remains at one position
throughout that point's acquisition. A 64-bit running sum collects raw ADC
readings, then the fractional mean is converted to microns once. Averaging adds
constant working storage, not another image-sized buffer. It can reduce random
noise, but does not correct sensor drift or calibration errors.

The scheduler uses the actual SPI baud rates selected by the SDK. In whole
microseconds, it reserves:

- DAC budget: `ceil(16e6 / dac_hz) + LDAC_delay + margin` (LDAC delay is 1 µs if wired).
- Settling: `ceil(fast_settle_s * 1e6)` after the DAC update.
- ADC budget per reading: `ceil(24e6 / adc_hz) + 1 + margin` (1 µs is the driver's CS-high delay).
- One more margin at the end for averaging, calibration and loop bookkeeping.

`microscope_config.h` sets `io_margin_s` to 50 µs. This is an explicit software timing
allowance, not a measured worst-case guarantee. Increase it if execution needs
more headroom; do not reduce measured mechanical settling to make a scan fit.
The earlier 10 µs allowance produced a 35 µs ADC budget, while hardware reported
46 µs from scheduled start to completion. The 50 µs allowance provides a 75 µs
read budget at 1 MHz SPI and additional scheduling headroom. It is based on that
observation, not a claim that every future read will finish within it.
The safe sampling window is the shortest rounded dwell minus the DAC, settling
and final bookkeeping budgets. `-1` selects `floor(window / ADC_budget)` once for
the scan, so every completed pixel uses the same count. A zero-capacity window or
an explicit count exceeding capacity rejects the scan before any output.

For multiple readings, ADC start targets are equally spaced from the beginning
of that window to one read budget before its end. One reading is centered within
the allowed start interval. Time quantization changes spacing by at most 1 µs;
execution lateness must fit within the configured margin. The first, already
settled point uses the same conservative budget as every other point. Acquisition
never deliberately lengthens the dwell or compresses missed samples to catch up.
Any DAC/settling, ADC, scheduling or point deadline overrun returns
`TimingOverrun`. No further position commands are issued after detection.

Cancellation/DIAG is checked before every reading and throughout waiting. If a
point is interrupted before its full count is acquired, its Z remains NaN.
Completed averages remain available through FETCH; `samples_acquired` still
counts pixels. No automatic return starts after an acquisition failure. A single
blocking SPI transaction cannot be interrupted by the scanner's cancellation.

Row boundary and sample spacing divisions are calculated before the timed loop;
integer remainder accumulators distribute microsecond rounding across each row
and sampling window. `Result::timing` records the failing stage, budget, elapsed
time and ADC count without printing inside acquisition. Python retrieves these
details with `TIMING` after DONE. A failure with one reading at a slow sweep can
still mean that the IO allowance is too small: lowering sweep frequency does not
increase the per-read allowance. Use the reported stage/times to assess
`io_margin_s`; hardware measurements are needed to choose reliable headroom.

The first point establishes the row clock after setup because there is no prior
transition deadline to meet. Later points prepare their schedules and DAC codes
before the previous dwell ends, then wait for the next transition. Startup work
therefore cannot trigger `point_start` on the first point; genuinely late later
transitions still fail before changing the DAC. ADC and settling checks apply
to every point, including the first.

To diagnose first-point failures without further X movement, try
`scan 0 10 0 10 1 50 --samples-per-point 1` in Python. This still positions Y at
the configured origin. Failed centered scans leave X at its reported offset;
repeating one centers a new scan around that shifted position, not the previous
scan's starting position.

For example, at 1 MHz ADC SPI, 20 MHz requested DAC SPI, 5 ms settling and the
default margin, a 51-column, 3 Hz sweep has roughly 1.43 ms available for ADC
sampling. The budget fits 19 readings per point. Actual CPU timing is checked
during acquisition; this is a scheduling calculation, not a hardware benchmark.
At 10 Hz that same grid still cannot accommodate 5 ms settling, even with one
reading. Choose a slower sweep to allow more averaging time.

## Return, origin tracking, and cancellation

When `return_to_origin` is true, successful acquisition returns X to the saved
pulse position at scan entry and waits for settling. For example, after a manual
+10 um X jog, a centered scan goes around that new center and returns to +10 um,
not power-on zero. It reverses the actual emitted displacement rather than a
rounded requested span. `busy()` stays true through return and settling.

Cancelled/faulted acquisitions do not initiate a return. Return motion itself
can be cancelled/faulted; the full acquired image is retained with failure status
and remaining displacement. The controller updates its position for every emitted
step even after abort, so later relative moves start from that commanded position.
Missed steps/backlash can still prevent an exact physical return. No physical
homing, limit switches, encoder, laser blanking, or emergency-stop circuit is
implemented. In particular, the laser is not blanked during flyback/return.

## Returned data and memory

`Scanner::Result` owns three arrays (no full-image copy on return):

```cpp
image.x_um[row]                         // one coordinate per slow-axis row
image.y_um[column]                      // one per fast-axis column
image.z_um[row * image.columns + column] // measured Z, all values in microns
```

X/Y are relative to the selected scan origin. `final_x_um` is displacement from
scan entry (including partial moves/return); it is zero after successful return.
`completed()` is true only if acquisition and any requested return succeed.
`samples_acquired` counts stored averaged pixels; unread Z cells are NaN. On an
interrupted reverse row, completed pixels are at the high-Y end; valid cells are
not necessarily a contiguous prefix of the array. Failed
validation/allocation can leave null arrays; inspect status before dereferencing.

Storage is `4 * (rows * columns + rows + columns)` bytes:

| Grid | Array bytes |
| --- | ---: |
| 128 x 128 | 65 KiB |
| 256 x 256 | 258 KiB |
| 512 x 512 | 1,028 KiB |

The configured budget is 256 KiB; allocation failure is reported. The Pico 2 linker
has 512 KiB main RAM plus two 4 KiB scratch banks, so 512x512 cannot fit. Firmware,
stack, heap bookkeeping, and other allocations need additional RAM. Serial FETCH
transfers the retained image after acquisition, not live chunks during scanning.
A new SCAN frees the old result before allocating its replacement.

## Verification

```sh
cmake --build build
cmake -S tests -B build/host-tests
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
python3 -m unittest discover -s python -p 'test_*.py'
```

Host tests run actual scanner/motion/command code and bare drivers against
simulated GPIO/SPI/time. They cover conversion, physical origin/return, interrupted
moves, command validation, busy/stop, image framing, and Python reconstruction.
They do not validate electrical waveforms, mechanics, calibration, or USB on real
hardware. The archived standalone DAC/stepper demos are not built alongside main.
