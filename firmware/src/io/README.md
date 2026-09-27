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

Y and Z share the same DAC calibration, initially -500..+500 um over codes
0..4095. X is 500 um/revolution, 200 full steps/revolution; at x8 microstepping,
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
Examples: `Y -100`, `Z 25`.
Replies: `OK Y` / `OK Z`, then `DONE Y <status> <actual_um>` or
`DONE Z <status> <actual_um>`.

Success acknowledges the DAC update. It does **not** wait for mechanical settling.
Allow a measured settling interval before reading ADC for calibration. These
commands are available without an ADC-to-distance calibration or X travel limit.
An out-of-range input fails without wrapping/clamping the DAC code. For a failed
command, the returned numeric value is not a position readback.

### `MOVE <delta_x_um> <y_um> <z_um> <x_speed_um_s>`

One exclusive command for all three axes, for example `MOVE 10 -100 25 100`.
Replies: `OK MOVE`, then
`DONE MOVE <status> <actual_delta_x_um> <actual_y_um> <actual_z_um>`.

All targets are validated before any output changes. Y/Z use `write_dual()` and
latch together if LDAC is wired; X then moves at its requested independent speed.
This is not a synchronized three-axis trajectory. Completion waits for fast-axis
and slow-axis settling (configure fast settling to cover both DAC actuators).
If cancelled after DAC updates, those values remain applied; there is no rollback.
X reports the partial relative displacement. Values not commanded are `nan`.
The same range/rate/relative-travel checks as individual moves apply.

### `ADC`

Read the configured MCP3208 input once, without moving anything.
Replies: `OK ADC`, then `DONE ADC <status> <raw_count> <measured_z_um>`.

Raw count is 0..4095. Measured Z is `offset + raw_count * slope`, or `nan` when
`slope == 0` (not calibrated). Trust values only on status 0. A typical manual
calibration sequence is `Z <position>`, wait for measured mechanical settling,
then `ADC`; record the known displacement and raw ADC count. This firmware does
not fit or apply a calibration automatically. Set measured calibration in
`scan_config()` and rebuild when ready. Its current slope of 1.0 is a placeholder,
not evidence of a measured micron scale; use 0.0 to mark an uncalibrated sensor.

### `SCAN <x_extent_um> <x_spacing_um> <y_extent_um> <y_spacing_um> <sweep_hz> <x_speed_um_s> <origin> <return>`

Example: `SCAN 25 2.5 100 5 5 100 CENTER 1`.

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
negative X scans right to left. Each row sweeps toward increasing Y, followed by
unsampled flyback. The origin anchors the requested rectangle, not an image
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
positioning, ADC completion overhead, X movement, flyback, settling and return.
See [scan documentation](../scan/README.md) for quantization and timing details.

The image is retained, not sent during acquisition. A new accepted SCAN frees
and replaces the old image before allocating another, even if the new request
fails validation. X/Y/Z/MOVE/ADC leave the retained image intact.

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
fixed calibration used here. Configure microstepping in `main.cpp` instead.

## Python use

Install the client dependency into your Python environment:

```sh
python3 -m pip install -r python/requirements.txt
python3 python/microscope.py /dev/ttyACM0 ping
python3 python/microscope.py /dev/ttyACM0 x -10 100
python3 python/microscope.py /dev/ttyACM0 y -100
python3 python/microscope.py /dev/ttyACM0 z 25
python3 python/microscope.py /dev/ttyACM0 move 10 -100 25 100
python3 python/microscope.py /dev/ttyACM0 adc
python3 python/microscope.py /dev/ttyACM0 scan 25 2.5 100 5 5 100 --origin CENTER --output scan.csv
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
    status, commanded_z = scope.set_z(25)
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
        # image.x_um[row], image.y_um[column], image.z_um[row][column]
```

Client methods permit one reader/operation at a time. `stop()` only writes, so a
second thread can request cancellation while another waits for DONE. Low-level
`send()` is available for custom tools; do not mix raw asynchronous replies with
high-level methods unless you consume those replies yourself. Timeouts never
retry a motion command automatically; inspect STOP/STATUS before continuing.
CLI timeout/Ctrl-C sends STOP before closing the port. Scan CSV includes X/Y/Z
micron columns, including NaNs from partial images; metadata is printed separately.

The client uses [pySerial](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)
with finite read/write timeouts and retains partial serial lines across reads.
