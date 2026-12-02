# Scanner

`scan::Scanner` owns the DAC (tracking and focus coils), the ADC (signal) and
the `motion::MotionController` for stage X (which owns the TMC2209). It performs
raster scans, moves and ADC reads. Every operation is blocking and exclusive. The serial layer
(`io/`) runs them on core 1. All settings come from
[microscope_config.h](../microscope_config.h) (see the
[firmware README](../../README.md#configuration)).

```cpp
auto image = scanner.scan({
    .stage_x_extent_um = 25, .stage_x_step_um = 2.5,
    .tracking_extent_um = 100, .tracking_step_um = 5,
    .sweep_hz = 3, .stage_x_speed_um_s = 100,   // keep sweep_hz <= 3
    .origin = Scanner::Origin::Center,
    .return_to_origin = true,
    .samples_per_point = 8,   // -1 = as many as fit
});
```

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
- Memory use is `4 × (rows × columns + rows + columns)` bytes and must fit
  `max_result_bytes` (256 KiB, about 255 × 255 points). The previous image is
  freed before the new one is allocated.

## Sequence

1. Write the row-start tracking code and move stage X to the row. Wait until
   both `tracking_flyback_settle_s` and `stage_x_settle_s` (counted after the
   move) have passed. The two waits overlap.
2. Sweep the row. Each point gets an equal share of `1 / sweep_hz`, and within
   that share runs: DAC write → `tracking_step_settle_s` → ADC readings (averaged).
3. Next row:
   - **Flyback**: back to step 1. Every row runs toward +tracking.
   - **Zigzag**: tracking stays at the last point while the stage steps and
     settles (no flyback wait). The next row then runs the other way.
4. Optionally return stage X to its starting position and settle.

Image columns always run toward increasing tracking, whatever the sweep
direction. Focus holds its value for the whole scan. The laser is not blanked
at any point.

## Timing

Every per-point budget is computed in whole microseconds before the first move,
using the SPI clock rates the SDK actually set:

| Budget | Value |
| --- | --- |
| DAC write | `ceil(16 / f_dac)` + 1 µs LDAC pulse + `io_margin` |
| ADC read | `ceil(24 / f_adc)` + 1 µs CS-high + `io_margin` |
| Sampling starts | DAC budget + `tracking_step_settle` after the point starts |
| End reserve | `io_margin` |

The ADC readings are spread evenly between the sampling start and one ADC budget
before the reserve. A single reading is centred. `-1` picks
`floor(window / ADC budget)` readings per point. An explicit count that doesn't
fit is rejected (`InvalidParameters`), and so is a sweep too fast for even one
reading.

Example with the current config (ADC 1 MHz, DAC ≈18.75 MHz, 100 µs settle,
70 µs margin): the ADC budget is 95 µs and the sampling window starts 172 µs
into each point. A 51-column scan at 2 Hz has 9803 µs points, which fits about
100 readings per point.

During the scan, each step is checked against its deadline: point start, DAC
write, ADC start, ADC read and point end. A missed deadline stops the scan with
`TimingOverrun`. It never compresses or skips samples. `Result::timing` (or
`TIMING` over serial) records the stage, its budget and the elapsed time. If
`adc_read` or `adc_start` overruns, increase `io_margin_s`. Slowing the sweep
does not help, because it doesn't enlarge the per-read allowance.

## Cancellation, faults and partial results

Cancellation and the TMC2209 DIAG pin are checked between SPI transfers and
while waiting or stepping. On cancel, fault or overrun, the scan stops at once
and returns the pixels acquired so far. Unfinished pixels are NaN, and
`samples_acquired` counts the finished ones. Stage X does not return after a
failure. `final_stage_x_um` tells you where the stage ended up. The controller
counts every step it actually emitted, so absolute positions stay consistent,
but missed steps or backlash are invisible to it (there is no encoder).
