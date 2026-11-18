# Serial command protocol (version 1)

The firmware uses USB CDC serial, ASCII text, one command per line. The Python
client is `python/microscope.py`. Command names and origin names are uppercase.
Spaces/tabs separate fields. LF, CR, and CRLF terminate commands. Empty lines
are ignored. Maximum command length is 255 bytes, excluding the terminator.
Malformed/overlong lines are discarded through their terminator, so a suffix
cannot accidentally execute as another command. NaN/Inf and trailing arguments
are rejected. Decimal and scientific notation are accepted.

## Axes and units

| Axis | Hardware | Manual coordinates |
| --- | --- | --- |
| X | TMC2209 slow stepper | **Relative displacement**, microns |
| Y | MCP4922 channel A, fast axis | **Absolute position**, microns |
| Z | MCP4922 channel B, fine axis | **Absolute position**, microns |

Y tracking and Z focus use independent DAC calibrations:

| DAC code | Y tracking | Z focus (positive up) |
| ---: | ---: | ---: |
| 0 | -500 um | 0 um (arbitrary reference) |
| 4095 | +500 um | -1000 um (approximately 1 mm down) |

The Z endpoint assumption is total travel, not +/-1 mm. Increasing the DAC code
moves the head down; `Z -500` targets roughly halfway down. These endpoint values
can be adjusted independently in `src/microscope_config.h` using `calibration.dac_y` and
`calibration.dac_z`. Both use the same generic `DacCalibration` type:
`zero_scale_um` is position at code 0, and `full_scale_um` is position at code
4095. These describe DAC endpoints, not actuator type or minimum/maximum
position, so reversed polarity is represented directly. Equal or nonfinite Z endpoints
mark it uncalibrated: Z and MOVE fail with status 2, while Y/ADC/scanning remain
available. The ADC distance calibration is independent of both actuator scales.

X is 500 um/revolution, 200 full steps/revolution; at x8 microstepping,
one pulse is 0.3125 um. Speeds are microns/second, scan frequency is Hz.
Positions reported after movement are quantized commands, not encoder readings.
ADC-derived distance is a separate Z calibration; it is not the DAC Z setting.

## Ownership and execution

`main.cpp` creates one `Scanner` and one `Commands` referencing it. Scanner owns
one DAC, one ADC, and one `MotionController`; MotionController owns one TMC2209.
Core 0 processes USB and emits replies. Core 1 executes one pending hardware job.
The two cores share a mutex-protected job slot and a persistent atomic stop flag.

`OK <command>` means accepted, **not completed**. Every accepted hardware command
later emits `DONE <command> ...`, including failed/cancelled operations. Send only
one hardware command at a time and read its DONE before sending another. Busy
commands are rejected, not queued for later. PING, STATUS, and STOP remain usable
while a job runs. Scanner additionally rejects concurrent direct API calls.

Startup/USB attachment emits `READY 1`. It causes no movement. On detected USB
disconnection, pending/running work is cancelled cooperatively without returning
or parking; the last scan result remains available until another scan starts.
Do not depend on serial STOP as a hardware emergency stop.

## Commands

### `PING`

Reply: `PONG 1`. The integer identifies this protocol version. No hardware action.

### `STATUS`

Reply: `STATUS <state> <configuration_status>`.

State is `IDLE`, `BUSY` (queued, running, or completion awaiting publication), or
`TRANSFER`. Configuration status is a numeric status from the table below;
zero means base hardware configuration succeeded. It does **not** guarantee that
scan-specific settling times, travel bounds, and ADC calibration have been set.
STATUS neither reads hardware nor interrupts an operation.

### `X <delta_um> <speed_um_s>`

Relative slow-axis move. Example: `X -10 100` commands -10 um at 100 um/s.
Replies: `OK X`, then `DONE X <status> <actual_delta_um>`.

The driver is enabled automatically for a nonzero move. The command waits for
movement and configured slow-axis settling before success. X remains energized.
Cancellation/fault reports the displacement already commanded. A distance that
rounds to zero pulses is a successful no-op. Speed must convert to 1..30000 pps.
The configured relative travel bound is enforced before movement, including
rounding. It is not an absolute stage-travel limit; repeated jogs can accumulate.

### `Y <position_um>` / `Z <position_um>`

Set one absolute DAC position, preserving the other channel's setting.
Examples: `Y -100`, `Z -25`.
Replies: `OK Y` / `OK Z`, then `DONE Y <status> <actual_um>` or
`DONE Z <status> <actual_um>`.

Success acknowledges the DAC update. It does **not** wait for mechanical settling.
Allow a measured settling interval before reading ADC for calibration. These
commands are available without an ADC-to-distance calibration or X travel limit.
An out-of-range input fails without wrapping/clamping the DAC code. For a failed
command, the returned numeric value is not a position readback.

### `MOVE <delta_x_um> <y_um> <z_um> <x_speed_um_s>`

One exclusive command for all three axes, for example `MOVE 10 -100 -25 100`.
Replies: `OK MOVE`, then
`DONE MOVE <status> <actual_delta_x_um> <actual_y_um> <actual_z_um>`.

All targets are validated before any output changes. Y/Z use `write_dual()` and
latch together if LDAC is wired; X then moves at its requested independent speed.
This is not a synchronized three-axis trajectory. Completion waits for fast-axis
and slow-axis settling. Configure `fast_flyback_settle_s` for arbitrary Y travel,
`fine_settle_s` independently for Z focus, and `slow_settle_s` for X. MOVE requires
all three to be positive and waits for the latest settling deadline. Scans do
not move Z and therefore do not require its settling time. `fast_settle_s` is
only for small Y steps within a scan; it does not control MOVE completion.
If cancelled after DAC updates, those values remain applied; there is no rollback.
X reports the partial relative displacement. Values not commanded are `nan`.
The same range/rate/relative-travel checks as individual moves apply.

### `TIMING`

Read the most recent scan's timing diagnostic when idle:

```text
TIMING <stage> <budget_us> <elapsed_us> <readings_per_point> <readings_completed>
```

Stages are `none`, `point_start`, `dac_update`, `adc_start`, `adc_read`, and
`point_end`. `none` means no timing failure was recorded. The budget and elapsed
time identify the failed check; readings completed refers to the current point,
including an ADC conversion that finished too late to store. For `adc_read`,
elapsed time runs from the scheduled sample start through ADC completion, so it
includes start lateness. This command does not move or sample hardware. It returns
`ERR BUSY` while a job/transfer is active. No scan yet returns all zeros and `none`.

Python prints this diagnostic automatically after a scan timing error. At the
interactive prompt, `timing` retrieves it again; the API is `scope.scan_timing()`.
If an older firmware reports `ERR SYNTAX`, Python explains that a firmware update
is required for timing details. These diagnostics do not change DONE/FETCH data.

### `ADC`

Read the configured MCP3208 input once, without moving anything.
Replies: `OK ADC`, then `DONE ADC <status> <raw_count> <measured_z_um>`.

Raw count is 0..4095. Measured Z is `offset + raw_count * slope`, or `nan` when
`slope == 0` (not calibrated). Trust values only on status 0. A typical manual
calibration sequence is `Z <position>`, wait for measured mechanical settling,
then `ADC`; record the known displacement and raw ADC count. This firmware does
not fit or apply a calibration automatically. Set measured calibration in
`src/microscope_config.h` and rebuild when ready. Its current slope of 1.0 is a placeholder,
not evidence of a measured micron scale; use 0.0 to mark an uncalibrated sensor.

### `SCAN <x_extent_um> <x_spacing_um> <y_extent_um> <y_spacing_um> <sweep_hz> <x_speed_um_s> <origin> <return> [samples_per_point]`

Example: `SCAN 25 2.5 100 5 5 100 CENTER 1`.

The optional final integer is the ADC reading count averaged at each point.
Omitting it means `1`; positive values request exactly that many readings; `-1`
selects the largest count fitting the settled sampling window and configured IO
budgets. Zero, other negatives, fractions and values exceeding 2147483647 are
rejected as syntax errors. A valid count that cannot fit the requested sweep
timing returns `INVALID_PARAMETERS` before motion. Readings are evenly scheduled
after settling and before the next DAC change, not taken in a burst. The sweep
frequency is unchanged. See [sampling timing](../scan/README.md#per-point-averaging)
for the budget, rounding and runtime deadline checks.

X is the slow row axis; its extent sign selects direction. Y is the fast column
axis; extent must be nonnegative. Zero extent selects a single point on that
axis. Spacing is positive. `<origin>` is one of:

| Origin | X extent relative to starting X | Y extent relative to configured fast origin |
| --- | --- | --- |
| CENTER | -W/2..+W/2 | -H/2..+H/2 |
| BOTTOM_LEFT | 0..W | 0..H |
| BOTTOM_RIGHT | -W..0 | 0..H |
| TOP_LEFT | 0..W | -H..0 |
| TOP_RIGHT | -W..0 | -H..0 |

W is `abs(x_extent_um)` and H is `y_extent_um`. Positive X scans left to right;
negative X scans right to left. `sweep_pattern` in `microscope_config.h` selects
`Zigzag` (default: increasing Y on the first row, decreasing Y on the next) or
`Flyback` (every row increases Y, with an unsampled return between rows).
Zigzag holds Y at the endpoint while X moves/settles, with no inter-row flyback
delay. It still uses full-span settling for the initial Y positioning.
This is a firmware setting; the SCAN command syntax is unchanged.
The origin anchors the requested rectangle, not an image
relabeling. Y's reference is `Config::fast_origin_um` in absolute DAC coordinates,
not the last manually commanded Y position. X's reference is the actual commanded
position at scan entry, including all prior manual moves.

`<return>` must be `0` or `1`. With 1, successful acquisition returns X to its
scan-entry position and settles before DONE. It does not return to power-on zero.
Failures/cancellation do not start a return. A return can itself be interrupted.
Y holds its final code. Z holds its pre-scan code throughout the scan and return.

Replies:

```text
OK SCAN
DONE SCAN <status> <rows> <columns> <samples_acquired> <final_x_um> <motor_late>
```

Rows are X positions; columns are Y positions. `final_x_um` is displacement from
scan entry, including an interrupted return; it is zero after successful return.
`motor_late` is 0/1. `sweep_hz` defines active row dwell time, excluding initial
positioning, X movement, flyback, inter-row settling and return. Within each
active row, DAC updates, settling and averaged acquisition fit inside each dwell.
See [scan documentation](../scan/README.md) for quantization and timing details.

The image is retained, not sent during acquisition. A new accepted SCAN frees
and replaces the old image before allocating another, even if the new request
fails validation. X/Y/Z/MOVE/ADC leave the retained image intact.

`samples_acquired` counts completed averaged image points, not individual ADC
readings. Partial averages are discarded on cancellation or timing failure;
those pixels stay `nan`. DONE/FETCH formats and image memory usage are unchanged.

In Python/IDLE, for a 500 × 500 µm grid with 10 µm spacing at 3 Hz:

```text
microscope> scan 500 10 500 10 3 50 --samples-per-point 8 --image data/averaged.png
microscope> scan 500 10 500 10 3 50 --samples-per-point -1 --image data/maximum.png
```

The API equivalent is `scope.start_scan(..., samples_per_point=8)`. Rebuild and
flash the updated firmware before using this option with a value other than 1.
Explicit image paths are relative to the working directory; CSV still defaults
to the `data` folder beside `microscope.py`.

### `FETCH`

Transfer the retained complete or partial image after SCAN has finished:

```text
BEGIN <status> <rows> <columns> <samples_acquired> <final_x_um> <motor_late>
X 0 <microns>
... one X record per row, ascending index ...
Y 0 <microns>
... one Y record per column, ascending index ...
Z 0 <measured_microns>
... rows*columns Z records, ascending flat index ...
END
```

Flat Z index is `row * columns + column`; `nan` denotes an unacquired sample.
Columns always follow increasing Y, including reverse zigzag rows. An interrupted
reverse row may have valid high-index cells following lower-index `nan` cells;
`samples_acquired` is a count, not the last valid index.
X/Y coordinates are quantized scan-origin-relative coordinates. Add
`Config::fast_origin_um` to Y to recover its absolute DAC coordinate. They are not
physical readbacks. Transfer includes the entire allocated grid, even if partial.
Geometry/configuration/allocation failures have no fetchable image (`ERR NO_IMAGE`).

FETCH emits one record per IO iteration and prevents new hardware jobs during
transfer. STOP cancels transfer, emitting `ABORT FETCH` then `OK STOP`; the image
remains retained and can be fetched again. There is no acquisition-time streaming
or chunked scan allocation yet.

### `STOP`

Reply: `OK STOP` (request acknowledged, not a physical stop confirmation).

Cancels queued/running work, including a scan's return. The job later emits DONE
with its final status. If the job already completed, status may still be 0. STOP
is checked between blocking SPI transfers and while waiting/moving; it never
initiates a return, releases motor coils, or parks the DAC. STOP while idle has
no persistent effect on the next accepted command. For FETCH, see above.

## Errors and status values

Immediate errors are `ERR SYNTAX`, `ERR LINE`, `ERR BUSY`, and `ERR NO_IMAGE`.
They mean the command was not accepted; no DONE follows for that command.
Accepted commands report validation/runtime failures in DONE:

| Value | Meaning |
| ---: | --- |
| 0 | Completed |
| 1 | Busy |
| 2 | Invalid/missing configuration |
| 3 | Invalid parameters/range/rate |
| 4 | Grid spacing below hardware increment |
| 5 | Result exceeds memory budget |
| 6 | Allocation failed |
| 7 | Acquisition timing overrun |
| 8 | Cancelled |
| 9 | Motor DIAG observed high |
| 10 | Motor rejected a move |

The old `GO REL`, `EN`, and `MS` demo commands are not part of this protocol.
Their unlabelled pulse units and mutable microstepping would conflict with the
fixed calibration used here. Configure microstepping in `src/microscope_config.h` instead.

## Python use

Client defaults live in [python/microscope_config.py](../../python/microscope_config.py):
interactive port, timeout, output paths and Z sweep defaults. Restart Python
after editing; explicit command options override these defaults. Hardware
settings live separately in `src/microscope_config.h` and require rebuild/flash.
See [the configuration guide](../../CONFIGURATION.md).

### Interactive use in IDLE

Open `python/microscope.py` in IDLE and select **Run → Run Module (F5)**.
With no command-line arguments, it asks for your serial port and then accepts
commands on one persistent connection:

```text
Serial port (e.g. COM3 or /dev/ttyACM0): COM3
microscope> ping
microscope> adc
microscope> z -25
microscope> adc
microscope> scan 25 2.5 100 5 5 100 --output scan.csv --image scan.png
microscope> help
microscope> help scan
microscope> quit
```

Enter only the text after each prompt. Commands use the same arguments as the
CLI without repeating the port. Each operation finishes before the next prompt;
Ctrl-C requests STOP and closes the session while a move or scan is running.
A timeout or unexpected protocol response also requests STOP and closes the
session. Commands are never automatically retried. `quit`/`exit` closes the port.
Quote output filenames containing spaces; forward slashes work in Windows paths.

You can also start the prompt from a terminal with
`python3 python/microscope.py /dev/ttyACM0`, or from the Python shell:

```python
from microscope import interactive
interactive("COM3", timeout=120)
```

### Command-line and API use

Install the client dependencies into your Python environment:

```sh
python3 -m pip install -r python/requirements.txt
python3 python/microscope.py /dev/ttyACM0 ping
python3 python/microscope.py /dev/ttyACM0 x -10 100
python3 python/microscope.py /dev/ttyACM0 y -100
python3 python/microscope.py /dev/ttyACM0 z -25
python3 python/microscope.py /dev/ttyACM0 move 10 -100 25 100
python3 python/microscope.py /dev/ttyACM0 adc
python3 python/microscope.py /dev/ttyACM0 scan 25 2.5 100 5 5 100 --origin CENTER --output scan.csv --image scan.png
```

Replace the port with your device (e.g. COM3 on Windows). The native USB CDC client opens at
115200 as a compatibility setting; USB transfers are not limited to UART's
115200-baud rate. UART stdio is disabled. This does not set SPI clocks. Open the port only from one process.
For repeated operations, keep one `Microscope` context open. Status 0 is success;
always inspect the returned status before interpreting other values.

```python
from microscope import Microscope, Status  # python/ on sys.path
import time

with Microscope('/dev/ttyACM0', timeout=120) as scope:
    status, commanded_z = scope.set_z(-25)
    if status != Status.COMPLETED:
        raise RuntimeError(status)
    time.sleep(0.1)  # example ONLY: replace with your measured Z settling interval
    status, raw, measured_z = scope.read_adc()
    print(status, raw, measured_z)
    scope.start_scan(x_extent_um=25, x_resolution_um=2.5,
                     y_extent_um=100, y_resolution_um=5,
                     sweep_hz=5, slow_speed_um_s=100,
                     origin='CENTER', return_to_origin=True)
    info = scope.wait_scan()
    print(info)
    if info.samples_acquired:
        image = scope.fetch()
        image.save_csv('scan.csv')
        image.save_image('scan.png')
        # image.x_um[row], image.y_um[column], image.z_um[row][column]
```

`--image` optionally saves a Matplotlib grayscale figure alongside the CSV.
Default command outputs go into `python/data/`, resolved relative to
`microscope.py` regardless of the working directory: scans use `scan.csv` and
Z sweeps use `z_sweep.png`. Repeating a command overwrites its default file.
Explicit `--output`/`--image` paths and API save paths are used as supplied;
relative paths refer to the current working directory. Missing parent folders
are created automatically.
The Python equivalent is `image.save_image(path, dpi=200)`. PNG, PDF, and other
Matplotlib formats are selected by the filename extension; no GUI is required.
X is horizontal and Y is vertical, with equal physical scale and coordinates in
microns. Black represents the lowest measured Z and white the highest, with a
labelled Z colorbar. Contrast is scaled separately for each image; the CSV retains
the numeric measurements. Missing samples in partial scans are hatched and the
title includes the completion status and sample count. Pixel boundaries are
midpoints between the quantized sample coordinates. An axis with only one sample
uses a 1 µm display width, which does not imply a measured footprint.

Client methods permit one reader/operation at a time. `stop()` only writes, so a
second thread can request cancellation while another waits for DONE. Low-level
`send()` is available for custom tools; do not mix raw asynchronous replies with
high-level methods unless you consume those replies yourself. Timeouts never
retry a motion command automatically; inspect STOP/STATUS before continuing.
CLI timeout/Ctrl-C sends STOP before closing the port. Scan CSV includes X/Y/Z
micron columns, including NaNs from partial images; metadata is printed separately.

The client uses [pySerial](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)
with finite read/write timeouts and retains partial serial lines across reads.
Blank or whitespace-only response lines are ignored without resetting the
operation's timeout. Unexpected nonempty replies still raise a protocol error;
no command is resent automatically.

### Z response sweep (Python command)

At the interactive prompt, run:

```text
microscope> z-sweep --show
```

This uses the existing firmware `Z` and `ADC` commands to move from 0 µm to
-1000 µm and back to 0, taking 101 samples per leg. It waits 0.1 seconds after
each DAC command before sampling, including at the initial position. This delay
is a trial value; adjust it to the actuator's measured settling time. Both legs
include their endpoints, so the turnaround position is sampled twice.

The result is saved as `python/data/z_sweep.png`; `--show` also opens a Matplotlib window
(close it to resume the command prompt). The plot separates outward and return
traces, showing raw ADC counts against the DAC-quantized commanded Z position
in microns. It does not require ADC distance calibration or assume an ADC
reference voltage. The distance remains based on the approximate DAC calibration,
not independently measured displacement.

```text
microscope> z-sweep --start 0 --end -1000 --points 201 --settle 0.2 --output response.png --show
```

The default endpoints match the assumed full Z range in `src/microscope_config.h`; if that
calibration changes, specify matching endpoints here because the current protocol
cannot query them. The first move goes directly to `--start`. On successful
completion it returns to `--start`, not the position before the command. A failed
move/read stops the sequence. Ctrl-C/timeout uses the session's STOP handling;
there is no automatic return after interruption.

Terminal usage: `python3 python/microscope.py COM3 z-sweep --show`.
API usage returns both traces for further analysis:

```python
result = scope.sweep_z(points=101, settle_s=0.1)
result.save_plot('z_sweep.png', show=True)
# result.outward / result.returning: lists of (commanded_z_um, raw_adc_count)
```
