# Serial protocol (version 3) and Python client

USB CDC serial, ASCII, one command per line. Fields are separated by spaces or
tabs, and lines are terminated by LF, CR or CRLF. Lines can be at most 255
bytes. Overlong lines, or lines with control characters, are discarded in full
and answered with `ERR LINE`. `READY 3` is sent when the host opens the port.
At startup the stage stays put and both coils are set to zero current (DAC
code 2048), so `T` and `F` start at the calibrated position for that code.

## Axes and signal

| Key | Axis | Hardware | Position |
| --- | --- | --- | --- |
| `SX` | Stage X | TMC2209 stepper | Absolute: power-on = 0; limited to the configured range (±6000 µm) |
| `T` | Tracking | MCP4922 channel A → tracking coil | Absolute DAC position; starts at zero current (code 2048) |
| `F` | Focus | MCP4922 channel B → focus coil | Same as tracking; owned by the servo while locked |

The ADC (MCP3208 CH0) reads the **focus error signal (FES)**. A sampler reads
it at a fixed rate (`sampler_hz`, 5 kHz) from a timer interrupt on core 1.
While the focus lock is on, every sample also runs one step of a PID loop that
drives the focus coil to hold the FES at its setpoint (the S-curve's zero
crossing). The focus position then tracks the sample surface, and the coil
current (the commanded focus code) is the height.

Arguments are `KEY=value` pairs in any order. Numbers accept decimal or
scientific notation. NaN, Inf, unknown keys and repeated keys are rejected.
Reported positions are **quantized commanded positions**, not measurements.

## How commands run

**Immediate commands** (`PING`, `STATUS`, `STOP`, `POS`, `LOCK`, `SERVO`,
`STREAM`, `TIMING`, `FETCH`) reply at once.

**Hardware commands** (`MOVE_ABS`, `MOVE_REL`, `ADC`, `SCAN`, `FSWEEP`) reply
`OK <cmd>` when accepted. They run on core 1 and always finish with
`DONE <cmd> <status> ...`, even when they fail or are cancelled. Only one job
runs at a time. Another hardware command, or one sent during a FETCH, gets
`ERR BUSY`; nothing is queued. Closing the port cancels the job, like `STOP`.

**Asynchronous lines** can arrive at any time between replies: `TLM`
(telemetry, after `STREAM`), `P` (scan pixels) and `W` (sweep points). A
client should route them by their first word.

Rejected commands get `ERR SYNTAX`, `ERR LINE`, `ERR BUSY`, `ERR CONFIG` or
`ERR NO_IMAGE`, and no `DONE`.

## Commands

| Command | Replies |
| --- | --- |
| `PING` | `PONG 3` (protocol version) |
| `STATUS` | `STATUS <IDLE\|BUSY\|TRANSFER> <config_status>`, where 0 means the firmware configuration is valid |
| `STOP` | `OK STOP`, preceded by `ABORT FETCH` if a transfer was in progress |
| `POS` | `POS SX=<um> T=<um> F=<um>` (also while a job runs) |
| `MOVE_ABS [SX=] [T=] [F=] [SPEED=]` | `OK MOVE_ABS`, then `DONE MOVE_ABS <status> SX= T= F=` |
| `MOVE_REL [SX=] [T=] [F=] [SPEED=]` | `OK MOVE_REL`, then `DONE MOVE_REL <status> SX= T= F=` |
| `ADC` | `OK ADC`, then `DONE ADC <status> <raw_count> <signal>` |
| `LOCK 1` / `LOCK 0` | `OK LOCK`; see [LOCK](#lock) |
| `SERVO [KP=] [KI=] [KD=] [SET=] [LOST=] [SIGN=]` | `SERVO KP= KI= KD= SET= LOST= SIGN= STATE= RATE=` |
| `STREAM HZ=<0..50>` | `OK STREAM`, then `TLM ...` lines; see [STREAM](#stream) |
| `FSWEEP F0=<um> F1=<um> SPEED=<um/s>` | see [FSWEEP](#fsweep) |
| `SCAN ...` | see [SCAN](#scan) |
| `TIMING` | `TIMING <stage> <budget_us> <elapsed_us> <samples_per_pixel> <samples_completed>` |
| `FETCH` | see [FETCH](#fetch) |

### MOVE_ABS / MOVE_REL

```text
MOVE_ABS SX=1500 SPEED=200        stage X to 1500 µm at 200 µm/s
MOVE_ABS T=0 F=-250               tracking to 0, focus to -250 (latched together)
MOVE_REL SX=-10 T=2.5 SPEED=100   offsets from the current position
```

- Only the named axes move. At least one axis is required. `SPEED` (stage X,
  µm/s) is required with `SX` and not allowed without it.
- Every target is checked before anything moves. An out-of-range target
  (beyond the stage range or the coil calibration) fails the whole command
  with status 3. Moving `F` while locked fails with status 13.
- The coils move first, and tracking and focus latch together on LDAC. Then
  the stage moves at a constant speed with no ramp (1–30000 pulses/s). The
  command returns after every moved axis has settled (`tracking_flyback_settle_s`,
  `focus_settle_s`, `stage_x_settle_s`). A settling time of 0 means no wait.
- `DONE` reports the position afterwards, including after a failure or `STOP`.
  If a move was interrupted, that is how far the stage actually went.

The stage position is pulse counting from power-up, assumed to be at 0. There
is no homing, so after a reset (or missed steps) the firmware's idea of 0 is
wherever the stage happens to be.

### ADC

The latest FES sample. `raw_count` is 0–4095. `signal` = `signal_offset + raw ×
signal_per_count`, or `nan` if not calibrated (see
[calibration](../../README.md#calibration)). Currently the signal equals the
raw count.

### LOCK

`LOCK 1` starts the focus servo from the current focus position (bumpless), so
first put focus on the S-curve's linear part, near its zero crossing (sweep
with `FSWEEP`, then `MOVE_ABS F=`). It answers `ERR BUSY` while a job runs and
`ERR CONFIG` if focus is uncalibrated. `LOCK 0` turns the servo off at any
time; focus stays where the servo left it.

The lock is **lost** when |FES − setpoint| stays above `LOST`, or the output
sits at a servo limit (`focus_servo_min_um/max_um`), for `focus_lost_ticks`
samples. The servo then unlocks and puts focus back where it was when the
trouble started. `SERVO` and `TLM` report it until the next `LOCK 1`.

With only the FES there is a blind spot: far from focus the FES is also near
its setpoint, so the servo can't tell "lost far away" from "in focus". Loss is
caught on the way out, where the FES passes through an S-curve peak.

### SERVO

Sets the given values (any subset, also while locked) and reports all of them:

| Key | Meaning |
| --- | --- |
| `KP` | proportional gain, DAC codes per FES count |
| `KI` | integral gain, codes per (count · s) |
| `KD` | derivative gain (on the measurement), codes · s per count |
| `SET` | FES setpoint, raw counts (the zero crossing) |
| `LOST` | |FES − SET| that counts as off the S-curve; 0 = only the limits |
| `SIGN` | `1` if a higher FES needs a higher focus code, else `-1` |

`STATE` is `LOCKED`, `UNLOCKED` or `LOST`; `RATE` is the sampler rate in Hz.
Defaults come from `focus_gains` in `microscope_config.h`. The Python client
derives starting values from a sweep (`analyze_s_curve`).

### STREAM

`STREAM HZ=20` sends a telemetry line about every 50 ms; `HZ=0` stops it, and
so does closing the port.

```text
TLM MS=<ms> SX=<um> T=<um> F=<um> FES=<mean> FES_MIN=<raw> FES_MAX=<raw> N=<samples> LOCK=<0|1> LOST=<0|1> OVR=<overruns> STATE=<IDLE|BUSY|TRANSFER> PROG=<records>
```

`FES*` and `N` cover the samples since the previous line. `F` follows the
servo, and `SX` the stage during a move. `OVR` counts sampler ticks that ran
late (should stay 0). `PROG` is the number of pixels or sweep points the
current (or last) job has finished.

### FSWEEP

```text
FSWEEP F0=-300 F1=-700 SPEED=100
→ OK FSWEEP
→ W <i> <code> <focus_um> <fes>    one per focus DAC code, as they are measured
→ DONE FSWEEP <status> <points> <completed>
```

Ramps focus from where it is to `F0` (no jump), then steps one DAC code at a
time to `F1` at `SPEED`, recording the mean raw FES over each step. Every step
must hold the DAC budget plus two sampler periods (about 520 µs with the
current settings, so at most about 460 µm/s at 0.244 µm per code). At most 4096 points. Focus stays at `F1`. Needs the lock off
(status 13).

### SCAN

```text
SCAN SX=<extent> SX_STEP=<um> T=<extent> T_STEP=<um> HZ=<rows/s> SPEED=<um/s> [ORIGIN=CENTER] [RETURN=1]
→ OK SCAN
→ P <k> <signal> <focus_um>   one per pixel, as they are finished
→ DONE SCAN <status> <rows> <columns> <samples_acquired> <final_sx_um> <motor_late>
```

- Rows are stage X, and the sign of `SX` sets the row direction. Columns are
  tracking, and `T` must be ≥ 0. An extent of 0 gives one row or column.
- `ORIGIN` sets which point of the rectangle sits at the reference: stage X
  where the scan starts, and tracking at `tracking_origin_um`. W = |SX|, H = T.

  | `ORIGIN` | Stage X range | Tracking range |
  | --- | --- | --- |
  | `CENTER` (default) | −W/2 … +W/2 | −H/2 … +H/2 |
  | `BOTTOM_LEFT` | 0 … W | 0 … H |
  | `BOTTOM_RIGHT` | −W … 0 | 0 … H |
  | `TOP_LEFT` | 0 … W | −H … 0 |
  | `TOP_RIGHT` | −W … 0 | −H … 0 |

- `RETURN=1` (the default) moves stage X back to its starting position after a
  successful scan. It never does after an error or `STOP`.
- Each pixel averages every FES sample in its settled window: about
  `sampler_hz / (HZ × columns)` samples.
- `P` records carry `k = row*columns + column`, the mean FES (`signal`) and
  the mean commanded focus (`focus_um`). With the lock on, `focus_um` is the
  surface height; with it off, it is constant.
- A scan started while locked stops with status 12 if the lock is lost,
  keeping the finished pixels.
- `HZ` is rows per second while sampling. Moves, flyback and settling add time.
  **Keep `HZ` at 3 or below.** The firmware doesn't enforce this limit.
- The whole rectangle must fit the tracking calibration and the stage range.
- `final_sx_um` is stage X's offset from the scan start (0 after a return).
  `motor_late` is 1 if the step timing slipped.

The image stays on the Pico until the next `SCAN` starts, which frees it first.
See [scan/README.md](../scan/README.md) for geometry and timing.

### FETCH

Sends the retained image again, complete or partial:

```text
BEGIN <status> <rows> <columns> <samples_acquired> <final_sx_um> <motor_late>
SX <i> <um>                   one per row
T <j> <um>                    one per column, increasing
P <k> <signal> <focus_um>     rows*columns records in index order; nan = not acquired
END
```

Coordinates are relative to the scan origin. Add `tracking_origin_um` to T for
the absolute position. Columns always run toward increasing tracking, so an
interrupted reversed (Zigzag) row can have valid pixels after `nan` ones.
`STOP` aborts a transfer, and the image can be fetched again afterwards.

### TIMING

Why the last scan ended with status 7. `stage` is `none`, `point_start`,
`dac_update`, `adc_start` (the sampling window opened late), `adc_read` (a
window got no samples) or `point_end`. See
[scan/README.md](../scan/README.md#timing).

### STOP

Cancels the running job, including a scan's return move. The job then reports
`DONE` with status 8 (or 0 if it had already finished). Cancellation is checked
while waiting or stepping. It does not de-energize the motor, unlock focus,
park the coils or turn off the laser. **It is not an emergency stop.**

## Status values

| # | Name | Meaning |
| ---: | --- | --- |
| 0 | `COMPLETED` | Success |
| 1 | `BUSY` | Another operation was running |
| 2 | `INVALID_CONFIGURATION` | A firmware setting this operation needs is missing |
| 3 | `INVALID_PARAMETERS` | Out of range, too fast, or doesn't fit the timing budget |
| 4 | `RESOLUTION_TOO_FINE` | Step smaller than one DAC step or one motor pulse |
| 5 | `MEMORY_LIMIT` | Image exceeds `max_result_bytes` |
| 6 | `ALLOCATION_FAILED` | Not enough free RAM |
| 7 | `TIMING_OVERRUN` | A scan deadline was missed (see `TIMING`) |
| 8 | `CANCELLED` | `STOP` or disconnect |
| 9 | `MOTOR_DIAGNOSTIC` | TMC2209 DIAG pin went high |
| 10 | `MOTOR_REJECTED` | The stepper driver refused the move |
| 11 | `POSITION_UNKNOWN` | Relative coil move from an unknown position (not expected: coils are set at startup) |
| 12 | `FOCUS_LOST` | The focus lock was lost during a locked scan |
| 13 | `FOCUS_LOCKED` | Focus can't be moved or swept while locked |

## Python client

```sh
python3 -m pip install -r python/requirements.txt
```

Everyday use goes through the web UI (`python3 python/webui/server.py`) or the
interactive prompt; see [python/COMMANDS.md](../../python/COMMANDS.md) for both.

### Interactive prompt

Run `python/microscope.py` with no arguments; this also works with F5 in IDLE.
Alternatively, pass just the port: `python3 python/microscope.py /dev/ttyACM0`.
Commands are `ping`, `status`, `pos`, `timing`, `stop`, `adc`, `move-abs`,
`move-rel`, `lock`, `unlock`, `servo`, `focus-sweep` and `scan`; `help <command>`
lists the options.

Each command finishes before the next prompt. Ctrl-C, a timeout or an
unexpected reply sends `STOP` and closes the session. Nothing is retried
automatically.

The client opens the port exclusively, so a second session fails at once with
"in use by another program". Replies that should be immediate (`PONG`, `POS`,
`OK ...`) time out after `REPLY_TIMEOUT_S` (3 s); a `DONE` can take up to
`TIMEOUT_S`. A lost connection (USB dropout, unplugged) ends the session with
a `DisconnectedError`; start a new session once the Pico is back.

Default outputs go to `python/data/`, which git ignores. Copy results worth
keeping to `pictures/finals/`.

### API

```python
from microscope import Microscope, Status, analyze_s_curve, saved_calibration

with Microscope('/dev/ttyACM0') as scope:
    scope.on_telemetry = print           # TLM lines, while waiting or in scope.pump(seconds)
    scope.stream(10)
    status, pos = scope.move_abs(sx=0, t=0, f=-470, speed=200)

    sweep = scope.focus_sweep(start_um=-460, end_um=-500, speed_um_s=50)
    calibration = analyze_s_curve(sweep)  # setpoint, slope, zero crossing, capture range
    scope.servo(**calibration.suggested_gains())
    scope.move_abs(f=calibration.zero_um)
    scope.lock()

    scope.on_pixel = lambda k, signal, focus: None   # live pixels
    scope.start_scan(sx_extent_um=200, sx_step_um=2, t_extent_um=200, t_step_um=2,
                     sweep_hz=2, speed_um_s=200)
    info = scope.wait_scan()
    if info.samples_acquired:
        image = scope.fetch()   # .stage_x_um[row], .tracking_um[col], .signal/.focus_um[row][col]
        heights = image.height_um(calibration)
        image.save_all('data/scans/test', calibration=calibration)
    scope.unlock()
```

Check the returned status before trusting the other values. `scope.stop()`
only writes, so you can call it from another thread while a different thread
waits for `DONE`. `simulator.SimulatedSerial()` passed as
`Microscope(transport=...)` gives a simulated microscope for trying things
without hardware.
