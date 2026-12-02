# Serial protocol (version 2) and Python client

USB CDC serial, ASCII, one command per line. Fields are separated by spaces or
tabs, and lines are terminated by LF, CR or CRLF. Lines can be at most 255
bytes. Overlong lines, or lines with control characters, are discarded in full
and answered with `ERR LINE`. `READY 2` is sent when the host opens the port.
At startup the stage stays put and both coils are set to zero current (DAC
code 2048), so `T` and `F` start at the calibrated position for that code.

## Axes

| Key | Axis | Hardware | Position |
| --- | --- | --- | --- |
| `SX` | Stage X | TMC2209 stepper | Absolute: power-on = 0; limited to the configured range (±6000 µm) |
| `T` | Tracking | MCP4922 channel A → tracking coil | Absolute DAC position; starts at zero current (code 2048) |
| `F` | Focus | MCP4922 channel B → focus coil | Same as tracking |

Arguments are `KEY=value` pairs in any order. Numbers accept decimal or
scientific notation. NaN, Inf, unknown keys and repeated keys are rejected.
Reported positions are **quantized commanded positions**, not measurements.

## How commands run

**Immediate commands** (`PING`, `STATUS`, `STOP`, `POS`, `TIMING`, `FETCH`)
reply at once.

**Hardware commands** (`MOVE_ABS`, `MOVE_REL`, `ADC`, `SCAN`) reply `OK <cmd>`
when accepted. They run on core 1 and always finish with
`DONE <cmd> <status> ...`, even when they fail or are cancelled. Only one job
runs at a time. Another hardware command, or one sent during a FETCH, gets
`ERR BUSY`; nothing is queued. Closing the port cancels the job, like `STOP`.

Rejected commands get `ERR SYNTAX`, `ERR LINE`, `ERR BUSY` or `ERR NO_IMAGE`,
and no `DONE`.

## Commands

| Command | Replies |
| --- | --- |
| `PING` | `PONG 2` (protocol version) |
| `STATUS` | `STATUS <IDLE\|BUSY\|TRANSFER> <config_status>`, where 0 means the firmware configuration is valid |
| `STOP` | `OK STOP`, preceded by `ABORT FETCH` if a transfer was in progress |
| `POS` | `POS SX=<um> T=<um> F=<um>` (`ERR BUSY` while a job runs) |
| `MOVE_ABS [SX=] [T=] [F=] [SPEED=]` | `OK MOVE_ABS`, then `DONE MOVE_ABS <status> SX= T= F=` |
| `MOVE_REL [SX=] [T=] [F=] [SPEED=]` | `OK MOVE_REL`, then `DONE MOVE_REL <status> SX= T= F=` |
| `ADC` | `OK ADC`, then `DONE ADC <status> <raw_count> <signal>` |
| `SCAN ...` | see [SCAN](#scan) |
| `TIMING` | `TIMING <stage> <budget_us> <elapsed_us> <readings_per_point> <readings_completed>` |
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
  with status 3.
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

`raw_count` is 0–4095. `signal` = `signal_offset + raw × signal_per_count`, or
`nan` if not calibrated (see [calibration](../../README.md#calibration)).
Currently the signal equals the raw count.

### SCAN

```text
SCAN SX=<extent> SX_STEP=<um> T=<extent> T_STEP=<um> HZ=<rows/s> SPEED=<um/s> [ORIGIN=CENTER] [RETURN=1] [SAMPLES=1]
→ OK SCAN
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
- `SAMPLES` is the number of ADC readings averaged per pixel, or −1 for as many
  as fit. It doesn't change the sweep rate.
- `HZ` is rows per second while sampling. Moves, flyback and settling add time.
  **Keep `HZ` at 3 or below.** The firmware doesn't enforce this limit.
- The whole rectangle must fit the tracking calibration and the stage range.
- `final_sx_um` is stage X's offset from the scan start (0 after a return).
  `motor_late` is 1 if the step timing slipped.

The image stays on the Pico until the next `SCAN` starts, which frees it first.
See [scan/README.md](../scan/README.md) for geometry and timing.

### FETCH

Sends the retained image, complete or partial:

```text
BEGIN <status> <rows> <columns> <samples_acquired> <final_sx_um> <motor_late>
SX <i> <um>       one per row
T <j> <um>        one per column, increasing
S <k> <signal>    rows*columns records, k = row*columns + column; nan = not acquired
END
```

Coordinates are relative to the scan origin. Add `tracking_origin_um` to T for
the absolute position. Columns always run toward increasing tracking, so an
interrupted reversed (Zigzag) row can have valid pixels after `nan` ones.
`STOP` aborts a transfer, and the image can be fetched again afterwards.

### TIMING

Why the last scan ended with status 7. `stage` is `none`, `point_start`,
`dac_update`, `adc_start`, `adc_read` or `point_end`. See
[scan/README.md](../scan/README.md#timing).

### STOP

Cancels the running job, including a scan's return move. The job then reports
`DONE` with status 8 (or 0 if it had already finished). Cancellation is checked
between SPI transfers and while waiting or stepping. It does not de-energize
the motor, park the coils or turn off the laser. **It is not an emergency stop.**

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

## Python client

```sh
python3 -m pip install -r python/requirements.txt
```

### Interactive prompt

Run `python/microscope.py` with no arguments; this also works with F5 in IDLE.
Alternatively, pass just the port: `python3 python/microscope.py /dev/ttyACM0`.

```text
microscope> ping
microscope> pos
microscope> move-abs --f -25
microscope> move-rel --sx 100 --speed 200
microscope> adc
microscope> scan 1000 20 1000 20 2 200 --samples-per-point -1 --image data/test.png
microscope> focus-sweep --show
microscope> help move-abs
microscope> quit
```

Commands are `ping`, `status`, `pos`, `timing`, `stop`, `adc`, `move-abs`,
`move-rel`, `scan` and `focus-sweep`.

- `scan` takes its six numbers positionally: SX extent, SX step, T extent,
  T step, rows/s (3 at most), and stage speed. Its options are `--origin`, `--no-return`,
  `--samples-per-point`, `--output file.csv`, `--no-csv` and `--image file.png`.
- `focus-sweep` steps focus from `--start` to `--end` and back, reading the raw
  ADC at each point, and saves a plot of both legs, which shows hysteresis.
  Afterwards focus returns to where it was before the sweep (or stays at
  `--start` if it had never been set).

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
from microscope import Microscope, Status

with Microscope('/dev/ttyACM0') as scope:
    status, pos = scope.move_abs(sx=0, t=0, f=-250, speed=200)
    status, raw, signal = scope.read_adc()
    status, pos = scope.move_rel(t=5)

    scope.start_scan(sx_extent_um=1000, sx_step_um=20, t_extent_um=1000, t_step_um=20,
                     sweep_hz=2, speed_um_s=200, samples_per_point=-1)
    info = scope.wait_scan()
    if info.samples_acquired:
        image = scope.fetch()      # image.stage_x_um[row], .tracking_um[col], .signal[row][col]
        image.save_csv('scan.csv')
        image.save_image('scan.png')
```

Check the returned status before trusting the other values. `scope.stop()`
only writes, so you can call it from another thread while a different thread
waits for `DONE`.
