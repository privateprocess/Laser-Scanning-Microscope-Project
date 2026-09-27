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

`motion/conversions.h` and `.cpp` contain shared DAC, pulse, speed, and ADC
conversions. `Scanner::Calibration` aliases that module's calibration type.
Defaults are -500..+500 um for both DAC channels, 500 um/revolution and 200 motor
full steps/revolution. At x8 microstepping the slow increment is 0.3125 um; DAC
increment is about 0.2442 um. Ranges depend on actual reference/gain/current-driver
and actuator calibration. ADC scale is `offset + raw_count * slope`.

Zero ADC slope means uncalibrated: raw ADC and manual DAC commands still work,
while scan is rejected. Zero settling times or zero relative travel limit also
permit DAC/ADC setup but disable operations that need those values. Supply
measured settling times and the allowed displacement from each operation's start.
A relative limit cannot enforce absolute mechanical travel across repeated jogs.
The main file currently contains a placeholder ADC slope of 1.0; it is not a
measured micron scale. Do not interpret it as calibrated data.

## Scan request

```cpp
auto image = scanner.scan({
    .x_extent_um = 25, .x_resolution_um = 2.5,
    .y_extent_um = 100, .y_resolution_um = 5,
    .sweep_hz = 5, .slow_speed_um_s = 100,
    .origin = Scanner::Origin::Center,
    .return_to_origin = true,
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

Before acquisition, both axes move to the first point and settle. Every row
sweeps toward increasing Y. At each point the ADC is sampled before the NEXT DAC
command. The last sample precedes flyback. Between rows the DAC returns to the
row start, X moves to its next absolute pulse target, and both axes settle.
Z holds its previous DAC setting during the entire scan.

Nominal dwell is `1 / (columns * sweep_hz)`. Flyback, X movement, initial/row
settling, ADC completion overhead, and return add time beyond `1 / sweep_hz` per
active row. Fast settling must cover adjacent steps, initial positioning, and
full-span flyback. There is no feedback-controlled ramp. Deadline overruns fail
rather than emitting compressed catch-up DAC commands. Slow motion has no
acceleration ramp; choose a speed the motor/stage can start at reliably.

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
`samples_acquired` counts stored measurements; unread Z cells are NaN. Failed
validation/allocation can leave null arrays; inspect status before dereferencing.

Storage is `4 * (rows * columns + rows + columns)` bytes:

| Grid | Array bytes |
| --- | ---: |
| 128 x 128 | 65 KiB |
| 256 x 256 | 258 KiB |
| 512 x 512 | 1,028 KiB |

The default budget is 256 KiB; allocation failure is reported. The Pico 2 linker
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
