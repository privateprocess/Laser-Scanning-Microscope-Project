# Using the microscope

Quick reference. Full details: [protocol and client](../src/io/README.md).

Axes: `SX` = stage X (stepper, ±6000 µm from power-on), `T` = tracking coil (−500…500 µm),
`F` = focus coil (0…−1000 µm). These ranges come from `src/microscope_config.h`. The ADC
reads the focus error signal (FES).

## Find the port

```sh
ls -l /dev/serial/by-id/                 # the microscope is usb-Raspberry_Pi_Pico_<serial>-if00
python3 -m serial.tools.list_ports -v    # it shows as "Pico - Board CDC"
```

Ignore the `Debug_Probe` entry. The by-id path never changes for a given board, so put it in
`local/settings.json` (gitignored; create it) and nothing will ask for it:

```json
{"SERIAL_PORT": "/dev/serial/by-id/usb-Raspberry_Pi_Pico_<serial>-if00"}
```

## Web UI

```sh
python3 webui/server.py               # then open http://127.0.0.1:8000
python3 webui/server.py --simulate    # try it without hardware
```

It connects to `SERIAL_PORT` at startup (or type a port and press Connect; `SIM` is the
simulator). Only one program can hold the port, so close the prompt or IDLE first. The page
only listens on 127.0.0.1.

- **Position / Jog:** live SX, T, F and FES. Step buttons per axis, absolute "Go", and keys:
  ←/→ stage X, ↑/↓ tracking, PgUp/PgDn focus, Esc = STOP.
- **Live:** the last 10 s of FES (with its min–max band and the setpoint), focus, SX and T.
- **Focus:** sweep focus to measure the S-curve. The UI finds the zero crossing, slope and
  capture range, and suggests servo gains. Then:
  1. **Use suggested**, then **Apply** sends the gains.
  2. **Focus & lock** moves focus to the zero crossing and locks.
  3. **Save calibration** keeps the S-curve and gains in `local/settings.json`. They are
     re-applied every time the UI connects.
- **Scan:** set the rectangle and press Start. Pixels appear as they are measured; switch
  between signal, focus and height. Every scan is saved to `data/scans/<date-time>/`
  (`scan.csv`, `scan.npz`, `signal.png`, `height.png`, `metadata.json`). Click a saved scan's
  name to view it again.
- **Console:** send any raw protocol command and see every reply.

### Focus-lock scanning, step by step

1. Jog focus until the FES chart shows the S-curve swing, or sweep a wide range
   (e.g. 0 → −1000 µm at 100 µm/s, 10 s).
2. Sweep a narrow range around it (e.g. ±20 µm at 50 µm/s) for an accurate slope.
3. Use suggested, Apply, Focus & lock. The lock chip turns green; the FES chart should sit on
   the setpoint line.
4. Tune if needed: raise KP/KI until it follows well, back off if it rings. A lost lock shows
   as LOCK LOST.
5. Start a scan. With the lock on, the **height** image is the surface: the focus coil position
   plus the remaining FES error converted to µm. A lost lock stops the scan (FOCUS_LOST) and
   keeps what was measured.

Heights are only as good as the focus calibration in `microscope_config.h` (µm per DAC code),
which is still an estimate. Treat them as relative until it is measured.

## Interactive prompt

Start it with `python3 microscope.py`, or press F5 in IDLE. Then:

```text
ping                      # → 3 (protocol version)
status                    # → ('IDLE', COMPLETED)
pos                       # current SX / T / F (T and F start at zero coil current)
adc                       # latest FES reading: (status, raw, signal)
help scan                 # options for any command
quit
```

### Moves

```text
move-abs --t 0 --f -250              # set both coils
move-rel --f -10                     # nudge focus by -10 µm (not while locked)
move-abs --sx 1500 --speed 200       # stage X to +1.5 mm at 200 µm/s (--speed is required with --sx)
move-rel --sx -100 --speed 200       # stage X back 100 µm
move-abs --sx 0 --speed 500          # back to the power-on position
```

### Focus sweep and lock

```text
focus-sweep --show                                  # 0 → -1000 µm at 100 µm/s (~10 s), plot the S-curve
focus-sweep --start -460 --end -500 --speed 50 --save-calibration   # fine sweep; store it and set the servo
servo                                               # show the gains
servo --kp 0.02 --ki 15                             # change gains (also while locked)
move-abs --f -479.7                                 # the zero crossing the sweep printed
lock
unlock
```

`--save-calibration` writes the S-curve and suggested gains to `local/settings.json` and sends
the gains to the firmware.

### Raster scan

`scan <SX extent> <SX step> <T extent> <T step> <rows/s> <stage speed>` scans a rectangle
centred on the current position, then returns stage X to where it started. If focus is
locked, the scan follows the surface.

**Keep rows/s at 3 or below.** The firmware doesn't enforce this limit, so it's up to you.

```text
scan 200 10 200 10 3 200 --image data/quick.png                                    # 21×21 sanity check (~12 s)
scan 800 8.08 800 8.08 3 500 --image data/s.png --height-image data/h.png          # 100×100 at 3 Hz (~55 s)
scan 500 5 400 4 2 100 --origin BOTTOM_LEFT --no-return --image data/corner.png    # current position = bottom-left corner
```

- **Points per axis** = `floor(extent / step) + 1`, so 800 / 8.08 gives 100 points.
- **Samples per pixel:** every FES sample in the pixel's window is averaged; the sampler runs
  at 5 kHz, so 100 columns at 3 Hz give about 16 samples per pixel, at 1 Hz about 48.
- **Total time:** each row takes `1 / rows/s` to sweep plus a 0.2 s tracking flyback, so a
  100-row scan takes about 55 s at 3 Hz.
- **Output:** every scan saves `data/scan.csv` (signal, focus and height per pixel); use
  `--output` to choose another file, or `--no-csv` to skip it. `--image` and `--height-image`
  also save PNGs. Height uses the saved S-curve calibration if there is one.
- **`timing`** explains a scan that failed with status 7 (timing overrun).

## One-shot from a shell

These are the same commands with the port first, run from this directory:

```sh
PORT=/dev/serial/by-id/usb-Raspberry_Pi_Pico_<serial>-if00
python3 microscope.py $PORT ping
python3 microscope.py $PORT move-abs --t 0 --f -250
python3 microscope.py $PORT focus-sweep
python3 microscope.py $PORT scan 800 8.08 800 8.08 3 500 --image data/scan.png
```

## Raw serial

For a serial terminal such as `picocom $PORT`, send one command per line:

```text
PING
POS
STREAM HZ=5
MOVE_ABS T=0 F=-250
FSWEEP F0=-460 F1=-500 SPEED=50
SERVO KP=0.01 KI=10 SET=2048 LOST=120 SIGN=1
LOCK 1
SCAN SX=800 SX_STEP=8.08 T=800 T_STEP=8.08 HZ=3 SPEED=500
FETCH
LOCK 0
STOP
```

## If commands hang

- **Only one program can use the port at a time.** IDLE, the prompt and the web UI each keep
  it open, so close the others first. A second session says "in use by another program";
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
- **`STOP` cancels the running job** but does not cut motor power, unlock focus or turn off the
  laser. It is not an emergency stop.
