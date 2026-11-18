# Serial protocol (version 1) and Python client

USB CDC serial, ASCII, one command per line. Fields are separated by spaces or
tabs. Commands are terminated by LF, CR or CRLF.

- Command and origin names are uppercase. Numbers accept decimal or scientific
  notation. NaN, Inf and extra arguments are rejected.
- Lines can be at most 255 bytes. Overlong lines, or lines containing control
  characters, are discarded in full and answered with `ERR LINE`.
- `READY 1` is sent when the host opens the port. Nothing moves at startup.

## How commands run

**Immediate commands** (`PING`, `STATUS`, `STOP`, `TIMING`, `FETCH`) reply at once.

**Hardware commands** (`X`, `Y`, `Z`, `MOVE`, `ADC`, `SCAN`) reply `OK <cmd>`
when accepted. They run on core 1 and always finish with
`DONE <cmd> <status> ...`, even when they fail or are cancelled. Only one job
runs at a time. A second hardware command, or one sent during a FETCH, gets
`ERR BUSY`; nothing is queued. `PING`, `STATUS` and `STOP` still work during a job.

Closing the port cancels the running job, the same as `STOP`.

## Commands

| Command | Replies |
| --- | --- |
| `PING` | `PONG 1` (protocol version) |
| `STATUS` | `STATUS <IDLE\|BUSY\|TRANSFER> <config_status>`, where `config_status` 0 means the base configuration is valid |
| `STOP` | `OK STOP`, preceded by `ABORT FETCH` if a transfer was in progress |
| `X <dx_um> <speed_um_s>` | `OK X`, then `DONE X <status> <actual_dx_um>` |
| `Y <y_um>` | `OK Y`, then `DONE Y <status> <actual_y_um>` |
| `Z <z_um>` | `OK Z`, then `DONE Z <status> <actual_z_um>` |
| `MOVE <dx_um> <y_um> <z_um> <x_speed_um_s>` | `OK MOVE`, then `DONE MOVE <status> <dx> <y> <z>` |
| `ADC` | `OK ADC`, then `DONE ADC <status> <raw_count> <measured_z_um>` |
| `SCAN ...` | see [SCAN](#scan) |
| `TIMING` | `TIMING <stage> <budget_us> <elapsed_us> <readings_per_point> <readings_completed>` |
| `FETCH` | see [FETCH](#fetch) |

Rejected commands get one of these replies and no `DONE`: `ERR SYNTAX`,
`ERR LINE`, `ERR BUSY` or `ERR NO_IMAGE`.

Reported positions are **quantized commanded positions**, not measurements.
Values from a failed command (status ≠ 0) are not meaningful, except that
X-motion values still report how far X actually moved.

### X: relative stepper move

Moves X by `dx_um` at a constant `speed_um_s`, with no acceleration ramp, then
waits `slow_settle_s`. The speed must convert to 1–30000 pulses/s. A move that
rounds to zero pulses succeeds without moving. `|dx|` is limited to
`max_slow_travel_um`. That limit applies to each command separately, so repeated
jogs can add up past it. The motor stays energized afterwards.

### Y / Z: absolute DAC position

Sets one DAC channel and leaves the other unchanged. Out-of-range targets fail
with status 3 rather than being clamped. **These commands do not wait for the
coil to settle.** Wait yourself before you read the ADC.

### MOVE: all three axes

Every target is validated before any output changes. Y and Z latch together on
LDAC, then X moves (this is not a coordinated path). The command waits until all
three axes have settled, using `fast_flyback_settle_s`, `fine_settle_s` and
`slow_settle_s`. If the move is cancelled, the DAC outputs stay where they were
set, and X reports the distance it actually moved.

### ADC: one reading

`raw_count` is 0–4095. `measured_z_um` is `nan` if the signal is not calibrated
(see [calibration](../../README.md#calibration)).

### SCAN

```text
SCAN <x_extent_um> <x_spacing_um> <y_extent_um> <y_spacing_um> <sweep_hz> <x_speed_um_s> <origin> <return> [samples_per_point]
→ OK SCAN
→ DONE SCAN <status> <rows> <columns> <samples_acquired> <final_x_um> <motor_late>
```

- X is the slow axis (the rows). The sign of `x_extent_um` sets the row direction.
  Y is the fast axis (the columns), and `y_extent_um` must be ≥ 0. A zero extent
  gives a single row or column.
- `origin` sets which point of the rectangle sits at the reference position.
  The X reference is wherever X is when the scan starts. The Y reference is
  `fast_origin_um` from the firmware config.

  | Origin | X range | Y range |
  | --- | --- | --- |
  | `CENTER` | −W/2 … +W/2 | −H/2 … +H/2 |
  | `BOTTOM_LEFT` | 0 … W | 0 … H |
  | `BOTTOM_RIGHT` | −W … 0 | 0 … H |
  | `TOP_LEFT` | 0 … W | −H … 0 |
  | `TOP_RIGHT` | −W … 0 | −H … 0 |

- `return` is `1` to move X back to its starting position after a successful
  scan, or `0` to stay at the end. X never returns after an error or `STOP`.
- `samples_per_point` is the number of ADC readings averaged per pixel. The
  default is 1, and `-1` means as many as fit. It does not change the sweep rate.
- `sweep_hz` counts active rows per second. X moves, flyback and settling add
  extra time on top of that.
- `final_x_um` is X's offset from the scan start when the scan ended, which is 0
  after a successful return. `motor_late` is 1 if the step timing slipped.

The image stays on the Pico until the next `SCAN` starts. Each new `SCAN` frees
the previous image first, even if the new one then fails. Scan geometry and
timing are covered in [scan/README.md](../scan/README.md).

### FETCH

Sends the retained image, whether it is complete or partial:

```text
BEGIN <status> <rows> <columns> <samples_acquired> <final_x_um> <motor_late>
X <i> <um>        one per row
Y <j> <um>        one per column, increasing
Z <k> <um>        rows*columns records, k = row*columns + column; nan = not acquired
END
```

X and Y are relative to the scan origin. Add `fast_origin_um` to Y to get the
absolute DAC position. Columns always run toward increasing Y, including on
reversed Zigzag rows. A reversed row that was interrupted can therefore have
valid pixels after `nan` ones. `STOP` aborts a transfer, and the image can be
fetched again afterwards. If no image was allocated, the reply is `ERR NO_IMAGE`.

### TIMING

Reports why the last scan failed with status 7 (timing overrun). `stage` is
`none`, `point_start`, `dac_update`, `adc_start`, `adc_read` or `point_end`.
See [scan/README.md](../scan/README.md#timing). Returns `ERR BUSY` while a job
or transfer is running.

### STOP

Requests cancellation of the running job, including a scan's return move. The
job then reports `DONE` with status 8 (or 0 if it had already finished). The
request is checked between SPI transfers and while waiting or stepping. It
does not de-energize the motor, park the DAC or turn off the laser. **This is
not an emergency stop.**

## Status values

| # | Name | Meaning |
| ---: | --- | --- |
| 0 | `COMPLETED` | Success |
| 1 | `BUSY` | Another operation was running |
| 2 | `INVALID_CONFIGURATION` | Missing or invalid firmware setting for this operation |
| 3 | `INVALID_PARAMETERS` | Out of range, too fast, or doesn't fit the timing budget |
| 4 | `RESOLUTION_TOO_FINE` | Spacing smaller than one DAC step or one motor pulse |
| 5 | `MEMORY_LIMIT` | Image exceeds `max_result_bytes` |
| 6 | `ALLOCATION_FAILED` | Not enough free RAM |
| 7 | `TIMING_OVERRUN` | A scan deadline was missed (use `TIMING`) |
| 8 | `CANCELLED` | `STOP` or disconnect |
| 9 | `MOTOR_DIAGNOSTIC` | TMC2209 DIAG pin went high |
| 10 | `MOTOR_REJECTED` | The stepper driver refused the move |

## Python client

```sh
python3 -m pip install -r python/requirements.txt
```

### Interactive prompt

Run `python/microscope.py` with no arguments; this also works with F5 in IDLE.
Alternatively, pass just the port: `python3 python/microscope.py /dev/ttyACM0`.

```text
microscope> ping
microscope> z -25
microscope> adc
microscope> scan 25 2.5 100 5 5 100 --image scan.png
microscope> scan 500 10 500 10 3 50 --samples-per-point -1 --no-csv --image max.png
microscope> z-sweep --show
microscope> help scan
microscope> quit
```

Commands are `ping`, `status`, `timing`, `stop`, `adc`, `x`, `y`, `z`, `move`,
`scan` and `z-sweep`. Each one finishes before the next prompt appears. Ctrl-C,
a timeout or an unexpected reply sends `STOP` and closes the session. Commands
are never retried automatically.

`scan` options:

- `--origin`
- `--no-return`
- `--samples-per-point N`
- `--output file.csv`: defaults to `python/data/scan.csv`
- `--no-csv`
- `--image file.png`: also saves a grayscale plot (any Matplotlib format)

The client fetches the image automatically. After a timing overrun it prints
the `TIMING` diagnostic.

`z-sweep` steps Z from `--start` to `--end` and back. At each point it waits
`--settle` seconds, then reads the raw ADC. It saves a plot of the outward and
return traces, which shows any hysteresis. The defaults are in
`microscope_config.py`. If a step fails, the sweep stops where it is and does
not return to the start.

Default output paths are relative to `microscope.py`. Paths you type are
relative to the current directory, and missing folders are created.

### One-shot command line

```sh
python3 python/microscope.py /dev/ttyACM0 x -10 100
python3 python/microscope.py /dev/ttyACM0 scan 25 2.5 100 5 5 100 --image scan.png
```

### API

```python
from microscope import Microscope, Status
import time

with Microscope('/dev/ttyACM0') as scope:
    status, z = scope.set_z(-25)
    time.sleep(0.1)                      # let the focus coil settle
    status, raw, measured = scope.read_adc()

    scope.start_scan(x_extent_um=25, x_resolution_um=2.5, y_extent_um=100,
                     y_resolution_um=5, sweep_hz=5, slow_speed_um_s=100,
                     origin='CENTER', return_to_origin=True, samples_per_point=4)
    info = scope.wait_scan()
    if info.samples_acquired:
        image = scope.fetch()            # image.x_um[row], .y_um[col], .z_um[row][col]
        image.save_csv('scan.csv')
        image.save_image('scan.png')

    sweep = scope.sweep_z(points=101, settle_s=0.1)   # .outward / .returning
    sweep.save_plot('z_sweep.png')
```

Every method returns the firmware status first, so check it. Only one thread
should read replies at a time. `scope.stop()` only writes, so you can call it
from another thread while a different thread waits for `DONE`.
