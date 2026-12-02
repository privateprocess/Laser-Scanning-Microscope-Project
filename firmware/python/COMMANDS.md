# Example commands

Quick reference for driving the microscope. Full details: [protocol and client](../src/io/README.md).

Axes: `SX` = stage X (stepper, ±6000 µm from power-on), `T` = tracking coil (−500…500 µm),
`F` = focus coil (0…−1000 µm). These ranges come from `src/microscope_config.h`.

## Find the port

```sh
ls -l /dev/serial/by-id/                 # the microscope is usb-Raspberry_Pi_Pico_<serial>-if00
python3 -m serial.tools.list_ports -v    # it shows as "Pico - Board CDC"
```

Ignore the `Debug_Probe` entry. The by-id path never changes for a given board, so put it in
`local/settings.json` (gitignored; create it) and the prompt won't ask for it:

```json
{"SERIAL_PORT": "/dev/serial/by-id/usb-Raspberry_Pi_Pico_<serial>-if00"}
```

## Interactive prompt

Start it with `python3 microscope.py`, or press F5 in IDLE. Then:

```text
ping                      # → 2 (protocol version)
status                    # → ('IDLE', COMPLETED)
pos                       # current SX / T / F (T and F start at zero coil current)
adc                       # one signal reading: (status, raw, signal)
help scan                 # options for any command
quit
```

### Moves

```text
move-abs --t 0 --f -250              # set both coils (needed before relative coil moves)
move-rel --f -10                     # nudge focus by -10 µm
move-abs --sx 1500 --speed 200       # stage X to +1.5 mm at 200 µm/s (--speed is required with --sx)
move-rel --sx -100 --speed 200       # stage X back 100 µm
move-abs --sx 0 --speed 500          # back to the power-on position
```

### Focus sweep (Z-scan)

Steps focus out and back, reading the signal at each point, and saves a plot of both legs.
Afterwards focus goes back to where it was before the sweep. If focus had never been set, it
stays at `--start`.

```text
focus-sweep --show                   # 0 → -1000 → 0 µm, 101 points per leg, about 25 s
focus-sweep --start -200 --end -600 --points 201 --settle 0.05 --output data/focus_fine.png --show
```

Pick the focus value with the best signal, then set it with `move-abs --f <value>`.

### Raster scan

`scan <SX extent> <SX step> <T extent> <T step> <rows/s> <stage speed>` scans a rectangle
centred on the current position, then returns stage X to where it started.

**Keep rows/s at 3 or below.** The firmware doesn't enforce this limit, so it's up to you.

```text
scan 200 10 200 10 3 200 --image data/quick.png                                    # 21×21 sanity check (~12 s)
scan 800 8.08 800 8.08 3 500 --samples-per-point -1 --image data/scan_800um.png    # 100×100 at the 3 Hz maximum, ~32 readings per pixel (~55 s)
scan 800 8.08 800 8.08 1 500 --samples-per-point -1 --image data/scan_slow.png     # 100×100, ~100 readings per pixel (~2 min)
scan 500 5 400 4 2 100 --origin BOTTOM_LEFT --no-return --image data/corner.png    # current position = bottom-left corner
```

- **Points per axis** = `floor(extent / step) + 1`, so 800 / 8.08 gives 100 points.
- **`--samples-per-point -1`** averages as many readings as fit. With 100 columns that's about
  32 readings at 3 Hz, 50 at 2 Hz and 100 at 1 Hz. It never makes the scan slower.
- **Total time:** each row takes `1 / rows/s` to sweep plus a 0.2 s tracking flyback, so a
  100-row scan takes about 55 s at 3 Hz.
- **Output:** every scan saves `data/scan.csv`; use `--output` to choose another file, or
  `--no-csv` to skip it. `--image` also saves a PNG.
- **`timing`** explains a scan that failed with status 7 (timing overrun).

A typical session:

```text
ping
move-abs --t 0 --f -250
focus-sweep --show
move-abs --f -350
scan 800 8.08 800 8.08 3 500 --samples-per-point -1 --image data/sample1.png
```

Here `-350` stands for the best focus you read off the sweep plot.

## One-shot from a shell

These are the same commands with the port first, run from this directory:

```sh
PORT=/dev/serial/by-id/usb-Raspberry_Pi_Pico_<serial>-if00
python3 microscope.py $PORT ping
python3 microscope.py $PORT move-abs --t 0 --f -250
python3 microscope.py $PORT focus-sweep
python3 microscope.py $PORT scan 800 8.08 800 8.08 3 500 --samples-per-point -1 --image data/scan.png
```

## Raw serial

For a serial terminal such as `picocom $PORT`, send one command per line:

```text
PING
POS
MOVE_ABS T=0 F=-250
MOVE_REL SX=-10 SPEED=100
ADC
SCAN SX=800 SX_STEP=8.08 T=800 T_STEP=8.08 HZ=3 SPEED=500 SAMPLES=-1
FETCH
STOP
```

## If commands hang

- **Only one program can use the port at a time.** IDLE keeps it open while the prompt is
  running, so `quit` there first. A second session says "in use by another program";
  `fuser -v /dev/ttyACM0` shows what has it open.
- **Plug the Pico straight into the laptop, not a USB dock or hub.** The dock's hub
  dropped out repeatedly with full-speed devices. A dropout ends the session with
  "Lost the microscope"; start a new one once the Pico is back.
- **Don't feed 5 V into VSYS while USB is connected** (unless there's a diode on that supply).
  It caused bad boots and USB lockups.
- **Reset the Pico without unplugging** by going through the debug probe:
  ```sh
  ~/.pico-sdk/openocd/0.12.0+dev/openocd -s ~/.pico-sdk/openocd/0.12.0+dev/scripts \
    -f interface/cmsis-dap.cfg -f target/rp2350.cfg -c "init; reset run; shutdown"
  ```
- **`STOP` cancels the running job** but does not cut motor power or turn off the laser. It is
  not an emergency stop.
