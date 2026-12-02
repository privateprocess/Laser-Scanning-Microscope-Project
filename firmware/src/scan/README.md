# Scanner and focus servo

`scan::Scanner` owns the DAC (tracking and focus coils), the ADC (focus error
signal, FES), the `servo::FocusServo` that samples it, and the
`motion::MotionController` for stage X (which owns the TMC2209). It performs
raster scans, focus sweeps, moves and ADC reads. Every operation is blocking
and exclusive. The serial layer (`io/`) runs them on core 1. All settings come
from [microscope_config.h](../microscope_config.h) (see the
[firmware README](../../README.md#configuration)).

```cpp
scanner.start_sampler();   // on core 1: the sampler's interrupt runs there
auto image = scanner.scan({
    .stage_x_extent_um = 25, .stage_x_step_um = 2.5,
    .tracking_extent_um = 100, .tracking_step_um = 5,
    .sweep_hz = 3, .stage_x_speed_um_s = 100,   // keep sweep_hz <= 3
    .origin = Scanner::Origin::Center,
    .return_to_origin = true,
});
```

## Sampler and focus servo

`servo::FocusServo` runs from a repeating-timer interrupt on core 1 at
`sampler_hz` (5 kHz). Each tick:

1. reads the FES (about 46 µs at 1 MHz SPI);
2. if locked, runs one PID step and writes the focus coil (DAC channel B);
3. adds the reading to the open window (a scan pixel or a sweep step) and to
   the telemetry statistics.

A tick takes about 52 µs, so the sampler uses about a quarter of core 1. Core 1
code that uses the ADC or DAC outside the interrupt holds a `servo::Critical`
(interrupts masked on that core for a few µs). It takes no spin lock, so it
can't starve core 0's USB stack.

The PID works in raw units: error = `SIGN × (FES − SET)` in counts, output in
focus DAC codes. The integral is clamped to the servo limits
(`focus_servo_min_um/max_um`), and the derivative acts on the measurement, so
changing `SET` doesn't kick. Locking starts the integral at the current focus
code, so focus doesn't jump. Gains can change while locked (`SERVO`).

Lock loss: |FES − SET| > `LOST`, or the output at a limit, for
`focus_lost_ticks` ticks in a row. The servo unlocks, writes back the focus
code from when the trouble started, and latches `lost()` until the next lock.

## Grid

- Rows are stage X positions and columns tracking positions. Each axis has
  `floor(|extent| / step) + 1` points. An endpoint that the step doesn't divide
  evenly is left out, never overshot. The requested
  rectangle, not the truncated grid, sets the centre.
- Positions are rounded to the hardware step: about 0.244 µm per tracking DAC
  code and 0.3125 µm per stage pulse. A step smaller than that is rejected
  (`ResolutionTooFine`). The returned coordinates are the rounded ones.
- Before anything moves, every row and column is checked against the tracking
  calibration and the stage X range.
- Memory use is `4 × (2 × rows × columns + rows + columns)` bytes (signal and
  focus per pixel) and must fit `max_result_bytes` (400 KiB, about 225 × 225
  points). The previous image is
  freed before the new one is allocated.

## Sequence

1. Write the row-start tracking code and move stage X to the row. Wait until
   both `tracking_flyback_settle_s` and `stage_x_settle_s` (counted after the
   move) have passed. The two waits overlap.
2. Sweep the row. Each point gets an equal share of `1 / sweep_hz`. Within it:
   tracking DAC write → `tracking_step_settle_s` → sampling window until the
   point ends. The pixel is the mean of every sampler reading in the window:
   the FES (`signal`, calibrated) and the focus code (`focus_um`).
3. Next row:
   - **Flyback**: back to step 1. Every row runs toward +tracking.
   - **Zigzag**: tracking stays at the last point while the stage steps and
     settles (no flyback wait). The next row then runs the other way.
4. Optionally return stage X to its starting position and settle.

Image columns always run toward increasing tracking, whatever the sweep
direction. Unlocked, focus holds its value for the whole scan. Locked, the
servo keeps running through every step (including stage moves and flyback),
and `focus_um` is the surface height. The laser is not blanked at any point.

Pixels are published as they finish (`progress`, in acquisition order;
`Scanner::pixel_index` maps that to an image index), so core 0 streams them
while the scan runs.

## Timing

Budgets are computed in whole microseconds before the first move, using the
SPI clock rate the SDK actually set:

| Budget | Value |
| --- | --- |
| DAC write | `ceil(16 / f_dac)` + 1 µs LDAC pulse + `io_margin` |
| Sampling window | from DAC budget + `tracking_step_settle` to the end of the point |

A point must hold at least two sampler periods in its window, or the scan is
rejected (`InvalidParameters`). Expected samples per pixel =
window / sampler period (`TIMING` reports it).

During the scan, each step is checked against its deadline: point start, DAC
write, window start (`adc_start`) and point end, each with `io_margin` of
lateness allowed. A sampler tick can preempt the scan at any moment, so
`io_margin` must exceed one tick (120 µs is configured). A window with no
samples fails with `adc_read`. A missed deadline stops the scan with
`TimingOverrun`; `Result::timing` (or `TIMING`) records the stage, its budget
and the elapsed time.

## Focus sweep

`focus_sweep(start, end, speed)` ramps focus from where it is to `start` one
code at a time (no jump), then steps one DAC code at a time to `end`, recording
the mean FES over each step's settled window. That gives the S-curve the lock
needs: the setpoint (zero crossing), slope (counts per µm) and polarity. Each
step lasts `0.244 µm / speed` and must hold the DAC budget plus two sampler
periods. Needs the lock off.

## Cancellation, faults and partial results

Cancellation and the TMC2209 DIAG pin are checked while waiting or stepping. On cancel, fault or overrun, the scan stops at once
and returns the pixels acquired so far. Unfinished pixels are NaN, and
`samples_acquired` counts the finished ones. Stage X does not return after a
failure. `final_stage_x_um` tells you where the stage ended up. The controller
counts every step it actually emitted, so absolute positions stay consistent,
but missed steps or backlash are invisible to it (there is no encoder).
