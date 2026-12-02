#!/usr/bin/env python3
"""USB serial client for the laser scanning microscope (protocol v3).

Axes: SX = stage X (stepper), T = tracking coil, F = focus coil. The ADC reads
the focus error signal (FES). Units are microns, seconds and Hz. Run with no
arguments for an interactive prompt. Protocol reference: ../src/io/README.md.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass, field
from enum import IntEnum
import json
import math
from pathlib import Path
import shlex
import sys
import threading
import time
from typing import Callable

import microscope_config as settings

PROTOCOL_VERSION = 3
ORIGINS = ("CENTER", "BOTTOM_LEFT", "BOTTOM_RIGHT", "TOP_LEFT", "TOP_RIGHT")
TIMING_STAGES = ("none", "point_start", "dac_update", "adc_start", "adc_read", "point_end")
SERVO_STATES = ("LOCKED", "UNLOCKED", "LOST")
IMAGE_CHANNELS = ("signal", "focus", "height")


class Status(IntEnum):
    COMPLETED = 0
    BUSY = 1
    INVALID_CONFIGURATION = 2
    INVALID_PARAMETERS = 3
    RESOLUTION_TOO_FINE = 4
    MEMORY_LIMIT = 5
    ALLOCATION_FAILED = 6
    TIMING_OVERRUN = 7
    CANCELLED = 8
    MOTOR_DIAGNOSTIC = 9
    MOTOR_REJECTED = 10
    POSITION_UNKNOWN = 11
    FOCUS_LOST = 12
    FOCUS_LOCKED = 13


class ProtocolError(RuntimeError):
    pass


class DisconnectedError(ConnectionError):
    """The serial port failed: unplugged, USB dropout, or the Pico stopped responding."""


def _parse(convert, text: str):
    """Convert one reply field; malformed firmware output is a ProtocolError."""
    try:
        return convert(text)
    except ValueError as error:
        raise ProtocolError(f"Malformed reply field {text!r}") from error


def _status(text: str) -> Status:
    return _parse(lambda value: Status(int(value)), text)


def _number(value: float) -> str:
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("Command values must be finite")
    return format(value, ".17g")


def _key_values(fields: list[str]) -> dict[str, str]:
    """KEY=value fields as a dict; a field without '=' is a ProtocolError."""
    result = {}
    for item in fields:
        key, equals, value = item.partition("=")
        if not equals:
            raise ProtocolError(f"Malformed field {item!r}")
        result[key] = value
    return result


@dataclass
class Position:
    """Commanded position in microns; NaN = unknown or uncalibrated."""
    stage_x_um: float
    tracking_um: float
    focus_um: float

    @classmethod
    def parse(cls, fields: list[str]) -> Position:
        keys = [item.partition("=")[0] for item in fields]
        if keys != ["SX", "T", "F"]:
            raise ProtocolError(f"Invalid position {' '.join(fields)!r}")
        return cls(*(_parse(float, item.partition("=")[2]) for item in fields))


@dataclass
class Telemetry:
    """One TLM line. FES statistics cover the samples since the previous line."""
    ms: int
    stage_x_um: float
    tracking_um: float
    focus_um: float
    fes: float          # mean raw count; NaN if no samples
    fes_min: int
    fes_max: int
    samples: int
    locked: bool
    lost: bool
    overruns: int
    state: str          # IDLE, BUSY or TRANSFER
    progress: int       # records (pixels / sweep points) the current job has finished

    @classmethod
    def parse(cls, fields: list[str]) -> Telemetry:
        values = _key_values(fields)
        try:
            return cls(int(values["MS"]), float(values["SX"]), float(values["T"]),
                       float(values["F"]), float(values["FES"]), int(values["FES_MIN"]),
                       int(values["FES_MAX"]), int(values["N"]), values["LOCK"] == "1",
                       values["LOST"] == "1", int(values["OVR"]), values["STATE"],
                       int(values["PROG"]))
        except (KeyError, ValueError) as error:
            raise ProtocolError(f"Invalid telemetry {' '.join(fields)!r}") from error


@dataclass
class ServoSettings:
    kp: float
    ki: float
    kd: float
    setpoint: float
    lost: float
    sign: int
    state: str   # LOCKED, UNLOCKED or LOST
    rate_hz: float

    @classmethod
    def parse(cls, fields: list[str]) -> ServoSettings:
        values = _key_values(fields)
        try:
            result = cls(float(values["KP"]), float(values["KI"]), float(values["KD"]),
                         float(values["SET"]), float(values["LOST"]), int(values["SIGN"]),
                         values["STATE"], float(values["RATE"]))
        except (KeyError, ValueError) as error:
            raise ProtocolError(f"Invalid SERVO reply {' '.join(fields)!r}") from error
        if result.state not in SERVO_STATES or result.sign not in (-1, 1):
            raise ProtocolError(f"Invalid SERVO reply {' '.join(fields)!r}")
        return result


@dataclass
class ScanTiming:
    stage: str
    budget_us: int
    elapsed_us: int
    samples_per_pixel: int
    samples_completed: int


@dataclass
class ScanInfo:
    status: Status
    rows: int
    columns: int
    samples_acquired: int
    final_stage_x_um: float
    motor_was_late: bool

    @classmethod
    def parse(cls, fields: list[str]) -> ScanInfo:
        if len(fields) != 6 or fields[5] not in ("0", "1"):
            raise ProtocolError("Invalid scan metadata")
        info = cls(_status(fields[0]), _parse(int, fields[1]), _parse(int, fields[2]),
                   _parse(int, fields[3]), _parse(float, fields[4]), fields[5] == "1")
        if (min(info.rows, info.columns, info.samples_acquired) < 0
                or info.samples_acquired > info.rows * info.columns
                or not math.isfinite(info.final_stage_x_um)):
            raise ProtocolError("Invalid scan dimensions/counts")
        return info


@dataclass
class FocusCalibration:
    """The FES S-curve around focus, measured by a focus sweep.

    Height correction: the surface sits where the FES equals `setpoint`, so a
    lens at focus_um reading `fes` is off the surface by
    (fes - setpoint) / slope_counts_per_um.
    """
    setpoint: float               # FES count at the zero crossing
    slope_counts_per_um: float    # dFES / d(focus µm) at the crossing
    slope_counts_per_code: float  # dFES / d(focus DAC code) at the crossing
    zero_um: float                # focus position of the crossing during the sweep
    amplitude: float              # half the peak-to-peak FES (counts)
    capture_um: float             # distance between the peaks (the capture range)

    @property
    def sign(self) -> int:
        """SERVO SIGN: +1 if a higher FES needs a higher focus code."""
        return 1 if self.slope_counts_per_code < 0 else -1

    def height_um(self, focus_um: float, fes: float) -> float:
        return focus_um - (fes - self.setpoint) / self.slope_counts_per_um

    def suggested_gains(self, *, sampler_hz: float = 5000.0, loop_gain: float = 0.1,
                        integral_hz: float = 20.0) -> dict:
        """Conservative starting gains for SERVO; tune from there.

        Proportional: `loop_gain` codes of correction per code of error.
        Integral: closes the error at about `integral_hz`. No derivative.
        """
        gain = abs(self.slope_counts_per_code)
        return {"kp": loop_gain / gain, "ki": 2 * math.pi * integral_hz / gain, "kd": 0.0,
                "setpoint": self.setpoint, "lost": 0.6 * self.amplitude, "sign": self.sign}

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> FocusCalibration:
        return cls(**{name: float(data[name]) for name in cls.__dataclass_fields__})


@dataclass
class FocusSweep:
    """FSWEEP result: one point per focus DAC code (fes NaN = not measured)."""
    status: Status
    codes: list[int] = field(default_factory=list)
    focus_um: list[float] = field(default_factory=list)
    fes: list[float] = field(default_factory=list)

    def save_csv(self, path: str | Path) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["code", "focus_um", "fes"])
            writer.writerows(zip(self.codes, self.focus_um, self.fes))

    def save_plot(self, path: str | Path, *, show: bool = False,
                  calibration: FocusCalibration | None = None) -> None:
        """Plot FES against focus, marking the zero crossing if calibrated."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        if show:
            import matplotlib.pyplot as plt
            figure, axes = plt.subplots(layout="constrained")
        else:
            from matplotlib.backends.backend_agg import FigureCanvasAgg
            from matplotlib.figure import Figure
            figure = Figure(layout="constrained")
            FigureCanvasAgg(figure)
            axes = figure.subplots()
        try:
            axes.plot(self.focus_um, self.fes, "k.-", markersize=2)
            if calibration is not None:
                axes.axhline(calibration.setpoint, color="0.5", linewidth=0.8)
                axes.axvline(calibration.zero_um, color="0.5", linewidth=0.8)
            axes.set_xlabel("Commanded focus (µm)")
            axes.set_ylabel("FES (raw ADC count)")
            axes.set_title("Focus sweep")
            axes.grid(True, alpha=0.3)
            figure.savefig(path, dpi=settings.PLOT_DPI)
            if show:
                plt.show()
        finally:
            if show:
                plt.close(figure)


def analyze_s_curve(sweep: FocusSweep, *, min_amplitude: float = 20.0) -> FocusCalibration:
    """Find the FES S-curve in a sweep: its peaks, zero crossing and slope.

    Uses the strongest peak and trough. The setpoint is halfway between them;
    the slope is a straight-line fit over the central half of the swing.
    Raises ValueError if there is no clear S-curve.
    """
    points = [(c, u, f) for c, u, f in zip(sweep.codes, sweep.focus_um, sweep.fes)
              if math.isfinite(f) and math.isfinite(u)]
    if len(points) < 5:
        raise ValueError("Too few sweep points")
    codes = [p[0] for p in points]
    um = [p[1] for p in points]
    # A 5-point moving average keeps single noisy samples from becoming peaks.
    raw = [p[2] for p in points]
    smooth = [sum(raw[max(0, i - 2):i + 3]) / len(raw[max(0, i - 2):i + 3]) for i in range(len(raw))]
    top = max(range(len(smooth)), key=smooth.__getitem__)
    bottom = min(range(len(smooth)), key=smooth.__getitem__)
    amplitude = (smooth[top] - smooth[bottom]) / 2
    if amplitude < min_amplitude:
        raise ValueError(f"No S-curve: FES swing is only {2 * amplitude:.0f} counts")
    setpoint = (smooth[top] + smooth[bottom]) / 2
    first, last = sorted((top, bottom))
    if last - first < 2:
        raise ValueError("S-curve peaks are too close together to measure a slope")

    # Zero crossing nearest the middle of the two peaks.
    crossings = []
    for i in range(first, last):
        a, b = smooth[i] - setpoint, smooth[i + 1] - setpoint
        if a == 0 or a * b < 0:
            fraction = 0.0 if a == 0 else a / (a - b)
            crossings.append((i + fraction, um[i] + fraction * (um[i + 1] - um[i])))
    if not crossings:
        raise ValueError("S-curve has no zero crossing between its peaks")
    middle = (first + last) / 2
    zero_um = min(crossings, key=lambda c: abs(c[0] - middle))[1]

    # Straight-line fit (FES against code) over the central half of the swing.
    central = [i for i in range(first, last + 1) if abs(raw[i] - setpoint) < amplitude / 2]
    if len(central) < 2:
        central = [first, last]
    mean_code = sum(codes[i] for i in central) / len(central)
    mean_fes = sum(raw[i] for i in central) / len(central)
    spread = sum((codes[i] - mean_code) ** 2 for i in central)
    slope_code = sum((codes[i] - mean_code) * (raw[i] - mean_fes) for i in central) / spread
    um_per_code = (um[last] - um[first]) / (codes[last] - codes[first])
    return FocusCalibration(setpoint=setpoint, slope_counts_per_um=slope_code / um_per_code,
                            slope_counts_per_code=slope_code, zero_um=zero_um,
                            amplitude=amplitude, capture_um=abs(um[last] - um[first]))


@dataclass
class Image:
    info: ScanInfo
    stage_x_um: list[float]     # one per row
    tracking_um: list[float]    # one per column, increasing
    signal: list[list[float]]   # signal[row][column], mean FES; NaN = not acquired
    # Mean commanded focus per pixel (the height when locked); None = unknown.
    focus_um: list[list[float]] | None = None

    def __post_init__(self):
        if self.focus_um is None:
            self.focus_um = [[math.nan] * len(row) for row in self.signal]

    def height_um(self, calibration: FocusCalibration | None) -> list[list[float]]:
        """Surface height per pixel: focus corrected by the FES residual.

        Without a calibration, the commanded focus alone. Assumes the
        firmware's signal calibration is the raw-count placeholder.
        """
        if calibration is None:
            return [list(row) for row in self.focus_um]
        return [[calibration.height_um(f, s) for f, s in zip(focus_row, signal_row)]
                for focus_row, signal_row in zip(self.focus_um, self.signal)]

    def channel(self, name: str, calibration: FocusCalibration | None = None) -> list[list[float]]:
        if name == "signal":
            return self.signal
        if name == "focus":
            return self.focus_um
        if name == "height":
            return self.height_um(calibration)
        raise ValueError(f"channel must be one of {', '.join(IMAGE_CHANNELS)}")

    def save_csv(self, path: str | Path, calibration: FocusCalibration | None = None) -> None:
        """One line per pixel; NaN marks pixels a partial scan didn't reach."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        height = self.height_um(calibration)
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["stage_x_um", "tracking_um", "signal", "focus_um", "height_um"])
            for row, x in enumerate(self.stage_x_um):
                for column, t in enumerate(self.tracking_um):
                    writer.writerow([x, t, self.signal[row][column], self.focus_um[row][column],
                                     height[row][column]])

    def save_npz(self, path: str | Path, calibration: FocusCalibration | None = None) -> None:
        import numpy as np
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        np.savez(path, stage_x_um=np.asarray(self.stage_x_um), tracking_um=np.asarray(self.tracking_um),
                 signal=np.asarray(self.signal, dtype=float), focus_um=np.asarray(self.focus_um, dtype=float),
                 height_um=np.asarray(self.height_um(calibration), dtype=float))

    def save_image(self, path: str | Path, *, channel: str = "signal",
                   calibration: FocusCalibration | None = None, dpi: int = settings.PLOT_DPI) -> None:
        """Save a grayscale plot (format from the file extension, e.g. .png/.pdf).

        Stage X is horizontal, tracking vertical, at equal scale. Contrast spans
        the finite values (low = black). Missing pixels show a hatched
        background. A single-sample axis is drawn 1 µm wide.
        """
        import numpy as np
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.colors import LinearSegmentedColormap
        from matplotlib.figure import Figure

        def edges(coordinates):
            # Pixel edges halfway between sample coordinates.
            centers = np.asarray(coordinates, dtype=float)
            if centers.size == 1:
                return np.array([centers[0] - 0.5, centers[0] + 0.5])
            return np.concatenate(([centers[0] - (centers[1] - centers[0]) / 2],
                                   (centers[:-1] + centers[1:]) / 2,
                                   [centers[-1] + (centers[-1] - centers[-2]) / 2]))

        if not self.stage_x_um or not self.tracking_um:
            raise ValueError("Cannot plot an empty scan")
        values = np.ma.masked_invalid(np.asarray(self.channel(channel, calibration), dtype=float))
        if values.shape != (len(self.stage_x_um), len(self.tracking_um)):
            raise ValueError("Scan data shape does not match its coordinates")

        Path(path).parent.mkdir(parents=True, exist_ok=True)
        figure = Figure(figsize=(7, 6), layout="constrained")  # no GUI needed
        FigureCanvasAgg(figure)
        axes = figure.subplots()
        axes.patch.set_hatch("///")
        axes.patch.set_edgecolor("0.6")
        cmap = LinearSegmentedColormap.from_list("scan_gray", ["black", "white"])
        cmap.set_bad((0, 0, 0, 0))
        # Rows are stage X: transpose so X runs horizontally.
        mesh = axes.pcolormesh(edges(self.stage_x_um), edges(self.tracking_um), values.T,
                               cmap=cmap, shading="flat", rasterized=True)
        axes.set_aspect("equal")
        axes.set_xlabel("Stage X (µm)")
        axes.set_ylabel("Tracking (µm)")
        axes.set_title(f"Scan {channel}: {self.info.status.name} "
                       f"({self.info.samples_acquired}/{values.size} samples)")
        label = {"signal": "Signal (FES)", "focus": "Focus (µm)", "height": "Height (µm)"}[channel]
        figure.colorbar(mesh, ax=axes, label=label)
        figure.savefig(path, dpi=dpi)

    def save_all(self, directory: str | Path, *, calibration: FocusCalibration | None = None,
                 metadata: dict | None = None) -> list[Path]:
        """CSV, NPZ, signal and height plots and JSON metadata in one folder."""
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        paths = [directory / "scan.csv", directory / "scan.npz",
                 directory / "signal.png", directory / "height.png", directory / "metadata.json"]
        self.save_csv(paths[0], calibration)
        self.save_npz(paths[1], calibration)
        self.save_image(paths[2], channel="signal")
        self.save_image(paths[3], channel="height", calibration=calibration)
        record = {"info": {**asdict(self.info), "status": self.info.status.name},
                  "calibration": calibration.to_dict() if calibration else None,
                  **(metadata or {})}
        paths[4].write_text(json.dumps(record, indent=2, default=str) + "\n", encoding="utf-8")
        return paths


def saved_calibration() -> FocusCalibration | None:
    """The focus calibration saved in local/settings.json, if any."""
    data = settings.local_settings().get("focus_calibration")
    return FocusCalibration.from_dict(data) if data else None


class Microscope:
    """One connection to the firmware.

    Methods send one command and wait for its reply; use one thread at a time,
    except that stop() only writes and may be called from another thread.
    Asynchronous lines are handled while waiting (or in pump()): TLM goes to
    on_telemetry, scan pixels to on_pixel(k, signal, focus_um), sweep points
    to on_sweep_point(i, code, focus_um, fes). Nothing is ever retried
    automatically: after a timeout, the state of the hardware is unknown, so
    check status()/position() before continuing.
    """

    def __init__(self, port: str | None = None, *, timeout: float = settings.TIMEOUT_S,
                 reply_timeout: float = settings.REPLY_TIMEOUT_S, transport=None):
        """`timeout` bounds a whole command (a scan can take minutes);
        `reply_timeout` bounds replies that should be immediate."""
        # `transport` lets tests substitute a fake serial port.
        for value in (timeout, reply_timeout):
            if value <= 0 or not math.isfinite(value):
                raise ValueError("timeouts must be positive and finite")
        if transport is None:
            import serial
            try:
                # Exclusive: a second program on the port would steal replies.
                # The baud rate is ignored by USB CDC; any value works.
                transport = serial.Serial(port, baudrate=115200, timeout=0.1, write_timeout=2,
                                          exclusive=True)
            except serial.SerialException as error:
                if "lock" in str(error):
                    raise DisconnectedError(f"{port} is in use by another program "
                                            "(another prompt or IDLE session?)") from error
                raise DisconnectedError(f"Cannot open {port}: {error}") from error
        self.serial = transport
        self.timeout = timeout
        self.reply_timeout = reply_timeout
        self._buffer = bytearray()
        self._write_lock = threading.Lock()
        self._fetching = False  # P lines are FETCH replies, not live pixels
        self.on_telemetry: Callable[[Telemetry], None] | None = None
        self.on_pixel: Callable[[int, float, float], None] | None = None
        self.on_sweep_point: Callable[[int, int, float, float], None] | None = None
        self.on_unsolicited: Callable[[str], None] | None = None  # lines seen by pump()
        self.telemetry: Telemetry | None = None  # latest
        self.pixels: dict[int, tuple[float, float]] = {}  # live pixels of the last scan
        self._sweep: FocusSweep | None = None

    def close(self):
        # Discard unsent output first: otherwise closing can block for up to
        # 30 s waiting for a device that has stopped reading.
        try:
            self.serial.reset_output_buffer()
        except (AttributeError, OSError):
            pass
        self.serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    # ---- Low-level line IO ----

    def send(self, command: str):
        """Write one command line."""
        if any(ord(c) < 32 or ord(c) > 126 for c in command) or len(command) > 255:
            raise ValueError("Command must be one ASCII line of at most 255 characters")
        data = (command + "\n").encode("ascii")
        with self._write_lock:
            try:
                written = self.serial.write(data)
            except OSError as error:  # includes serial.SerialException and write timeouts
                raise DisconnectedError(f"Lost the microscope while sending {command!r}: "
                                        f"{error}") from error
            if written != len(data):
                raise ProtocolError("Partial serial write; motion state is unknown")

    def _read_line(self, deadline: float) -> str | None:
        """The next raw line, or None at the deadline."""
        # A read timeout can split a line, so partial bytes are kept.
        while True:
            newline = self._buffer.find(b"\n")
            if newline >= 0:
                data = bytes(self._buffer[:newline]).rstrip(b"\r")
                del self._buffer[:newline + 1]
                if len(data) > 512:
                    raise ProtocolError("Oversized response")
                try:
                    return data.decode("ascii")
                except UnicodeDecodeError as error:
                    raise ProtocolError("Non-ASCII response") from error
            if len(self._buffer) > 512:
                raise ProtocolError("Unterminated response")
            if time.monotonic() >= deadline:
                return None
            try:
                waiting = getattr(self.serial, "in_waiting", 0)
                self._buffer.extend(self.serial.read(max(1, min(waiting, 256))))
            except OSError as error:  # includes serial.SerialException
                raise DisconnectedError(f"Lost the microscope: {error}") from error

    def _dispatch(self, line: str) -> bool:
        """Handle an asynchronous line; False if it is a reply."""
        words = line.split()
        if not words:
            return True
        tag, fields = words[0], words[1:]
        if tag == "TLM":
            self.telemetry = Telemetry.parse(fields)
            if self.on_telemetry:
                self.on_telemetry(self.telemetry)
            return True
        if tag == "P" and not self._fetching:
            if len(fields) != 3:
                raise ProtocolError(f"Invalid pixel record {line!r}")
            k = _parse(int, fields[0])
            signal, focus = _parse(float, fields[1]), _parse(float, fields[2])
            self.pixels[k] = (signal, focus)
            if self.on_pixel:
                self.on_pixel(k, signal, focus)
            return True
        if tag == "W":
            if len(fields) != 4:
                raise ProtocolError(f"Invalid sweep record {line!r}")
            i, code = _parse(int, fields[0]), _parse(int, fields[1])
            focus, fes = _parse(float, fields[2]), _parse(float, fields[3])
            if self._sweep is not None:
                if i != len(self._sweep.codes):
                    raise ProtocolError("Missing or out-of-order sweep record")
                self._sweep.codes.append(code)
                self._sweep.focus_um.append(focus)
                self._sweep.fes.append(fes)
            if self.on_sweep_point:
                self.on_sweep_point(i, code, focus, fes)
            return True
        return False

    def _line(self, deadline: float) -> str:
        """The next reply line; asynchronous lines are dispatched on the way."""
        while True:
            line = self._read_line(deadline)
            if line is None:
                raise TimeoutError("No reply before the deadline (is the microscope connected "
                                   "and responding?); the command was not retried")
            if not self._dispatch(line):
                return line

    def pump(self, duration: float) -> None:
        """Handle asynchronous lines (telemetry) for `duration` seconds while idle.

        Other lines go to on_unsolicited (e.g. a late reply)."""
        deadline = time.monotonic() + duration
        while True:
            line = self._read_line(deadline)
            if line is None:
                return
            if not self._dispatch(line) and line.strip() and self.on_unsolicited:
                self.on_unsolicited(line)

    def _expect(self, prefix: str, deadline: float) -> list[str]:
        """Return the fields after `prefix` in the next reply line."""
        while True:
            line = self._line(deadline)
            if not line.strip():
                continue
            # READY appears on connect; OK STOP belongs to a stop() sent meanwhile.
            if line.startswith("READY ") or (line == "OK STOP" and prefix != "OK STOP"):
                continue
            if line.startswith("ERR ") or line.startswith("ABORT "):
                raise ProtocolError(line)
            if line == prefix or line.startswith(prefix + " "):
                return line.split()[len(prefix.split()):]
            raise ProtocolError(f"Expected {prefix!r}, got {line!r}")

    def _deadline(self) -> float:
        return time.monotonic() + self.timeout

    def _reply_deadline(self) -> float:
        """For replies the firmware sends at once: fail fast if it is not responding."""
        return time.monotonic() + min(self.timeout, self.reply_timeout)

    def _action(self, command: str, kind: str) -> list[str]:
        """Send a hardware command; return the fields of its DONE line."""
        self.send(command)
        self._expect("OK " + kind, self._reply_deadline())
        return self._expect("DONE " + kind, self._deadline())

    def raw(self, command: str, wait_s: float = 0.3) -> list[str]:
        """Send any command line; return the non-telemetry lines seen within wait_s."""
        self.send(command)
        deadline = time.monotonic() + wait_s
        lines = []
        while True:
            line = self._read_line(deadline)
            if line is None:
                return lines
            if line.split()[:1] != ["TLM"] and line.strip():
                lines.append(line)

    # ---- Commands ----

    def ping(self) -> int:
        self.send("PING")
        fields = self._expect("PONG", self._reply_deadline())
        if fields != [str(PROTOCOL_VERSION)]:
            raise ProtocolError(f"Firmware speaks protocol {' '.join(fields)!r}, "
                                f"client expects {PROTOCOL_VERSION}; reflash the firmware")
        return PROTOCOL_VERSION

    def status(self) -> tuple[str, Status]:
        """(IDLE/BUSY/TRANSFER, configuration status)."""
        self.send("STATUS")
        fields = self._expect("STATUS", self._reply_deadline())
        if len(fields) != 2 or fields[0] not in ("IDLE", "BUSY", "TRANSFER"):
            raise ProtocolError("Invalid STATUS response")
        return fields[0], _status(fields[1])

    def position(self) -> Position:
        self.send("POS")
        return Position.parse(self._expect("POS", self._reply_deadline()))

    def stop(self):
        """Request cancellation. The waiting call receives the DONE reply."""
        self.send("STOP")

    def scan_timing(self) -> ScanTiming:
        """Timing diagnostic of the last scan (after a TIMING_OVERRUN)."""
        self.send("TIMING")
        fields = self._expect("TIMING", self._reply_deadline())
        if len(fields) != 5 or fields[0] not in TIMING_STAGES:
            raise ProtocolError("Invalid TIMING response")
        values = [_parse(int, value) for value in fields[1:]]
        if any(value < 0 for value in values) or values[3] > values[2]:
            raise ProtocolError("Invalid TIMING values")
        return ScanTiming(fields[0], *values)

    def _move(self, kind: str, sx, t, f, speed) -> tuple[Status, Position]:
        if sx is None and t is None and f is None:
            raise ValueError("Give at least one of sx, t, f")
        if (sx is None) != (speed is None):
            raise ValueError("speed is required with sx, and only with sx")
        fields = [f"{key}={_number(value)}" for key, value in
                  (("SX", sx), ("T", t), ("F", f), ("SPEED", speed)) if value is not None]
        reply = self._action(" ".join([kind] + fields), kind)
        if not reply:
            raise ProtocolError(f"Invalid {kind} result")
        return _status(reply[0]), Position.parse(reply[1:])

    def move_abs(self, *, sx: float | None = None, t: float | None = None,
                 f: float | None = None, speed: float | None = None) -> tuple[Status, Position]:
        """Move the given axes to absolute positions (µm); speed (µm/s) is for sx.

        Waits for the moved axes to settle. Returns the position afterwards.
        """
        return self._move("MOVE_ABS", sx, t, f, speed)

    def move_rel(self, *, sx: float | None = None, t: float | None = None,
                 f: float | None = None, speed: float | None = None) -> tuple[Status, Position]:
        """Like move_abs, but by offsets from the current position."""
        return self._move("MOVE_REL", sx, t, f, speed)

    def read_adc(self) -> tuple[Status, int, float]:
        """(status, raw 12-bit FES count, calibrated signal or NaN)."""
        fields = self._action("ADC", "ADC")
        if len(fields) != 3 or not 0 <= _parse(int, fields[1]) <= 4095:
            raise ProtocolError("Invalid ADC result")
        return _status(fields[0]), int(fields[1]), _parse(float, fields[2])

    # ---- Focus servo and telemetry ----

    def lock(self) -> None:
        """Start the focus servo from the current focus (put focus near the zero first)."""
        self.send("LOCK 1")
        self._expect("OK LOCK", self._reply_deadline())

    def unlock(self) -> None:
        self.send("LOCK 0")
        self._expect("OK LOCK", self._reply_deadline())

    def servo(self, *, kp: float | None = None, ki: float | None = None, kd: float | None = None,
              setpoint: float | None = None, lost: float | None = None,
              sign: int | None = None) -> ServoSettings:
        """Change the given servo settings (any subset, also while locked); return all."""
        if sign is not None and sign not in (-1, 1):
            raise ValueError("sign must be 1 or -1")
        if lost is not None and lost < 0:
            raise ValueError("lost must be >= 0")
        fields = [f"{key}={_number(value)}" for key, value in
                  (("KP", kp), ("KI", ki), ("KD", kd), ("SET", setpoint), ("LOST", lost))
                  if value is not None]
        if sign is not None:
            fields.append(f"SIGN={sign}")
        self.send(" ".join(["SERVO"] + fields))
        return ServoSettings.parse(self._expect("SERVO", self._reply_deadline()))

    def stream(self, hz: float) -> None:
        """Telemetry lines at `hz` (0..50; 0 = off), handled while waiting or in pump()."""
        if not 0 <= hz <= 50:
            raise ValueError("hz must be 0..50")
        self.send(f"STREAM HZ={_number(hz)}")
        self._expect("OK STREAM", self._reply_deadline())

    def focus_sweep(self, *, start_um: float = settings.FOCUS_SWEEP_START_UM,
                    end_um: float = settings.FOCUS_SWEEP_END_UM,
                    speed_um_s: float = settings.FOCUS_SWEEP_SPEED_UM_S) -> FocusSweep:
        """Measure the FES S-curve: one point per focus code from start to end.

        The firmware ramps focus to start_um first and leaves it at end_um.
        Points arrive live (on_sweep_point) as well as in the result.
        """
        if not (math.isfinite(start_um) and math.isfinite(end_um) and start_um != end_um
                and math.isfinite(speed_um_s) and speed_um_s > 0):
            raise ValueError("Use distinct finite endpoints and a positive speed")
        command = (f"FSWEEP F0={_number(start_um)} F1={_number(end_um)} "
                   f"SPEED={_number(speed_um_s)}")
        self._sweep = FocusSweep(Status.COMPLETED)
        try:
            fields = self._action(command, "FSWEEP")
            sweep = self._sweep
        finally:
            self._sweep = None
        if len(fields) != 3:
            raise ProtocolError("Invalid FSWEEP result")
        sweep.status = _status(fields[0])
        if _parse(int, fields[2]) != len(sweep.codes):
            raise ProtocolError("Sweep point count does not match the records received")
        return sweep

    # ---- Scans ----

    def start_scan(self, *, sx_extent_um: float, sx_step_um: float, t_extent_um: float,
                   t_step_um: float, sweep_hz: float, speed_um_s: float,
                   origin: str = settings.SCAN_ORIGIN, return_to_origin: bool = True):
        """Start a raster scan; follow with wait_scan() (and fetch() for the image).

        Rows are stage X, columns tracking. Each pixel averages every FES
        sample in its window. If the focus lock is on, the scan follows the
        surface and stops with FOCUS_LOST if the lock is lost.
        """
        if origin not in ORIGINS:
            raise ValueError(f"origin must be one of {', '.join(ORIGINS)}")
        fields = [("SX", sx_extent_um), ("SX_STEP", sx_step_um), ("T", t_extent_um),
                  ("T_STEP", t_step_um), ("HZ", sweep_hz), ("SPEED", speed_um_s)]
        command = "SCAN " + " ".join(f"{key}={_number(value)}" for key, value in fields)
        command += f" ORIGIN={origin} RETURN={int(bool(return_to_origin))}"
        self.pixels = {}
        self.send(command)
        self._expect("OK SCAN", self._reply_deadline())

    def wait_scan(self) -> ScanInfo:
        """Wait for DONE SCAN; pixels arrive meanwhile (on_pixel, self.pixels)."""
        return ScanInfo.parse(self._expect("DONE SCAN", self._deadline()))

    def fetch(self, *, max_points: int = settings.MAX_FETCH_POINTS) -> Image:
        """Download the last scan's image (complete or partial)."""
        self.send("FETCH")
        self._fetching = True
        try:
            info = ScanInfo.parse(self._expect("BEGIN", self._reply_deadline()))
            deadline = self._deadline()
            count = info.rows * info.columns
            if not info.rows or not info.columns or count > max_points:
                raise ProtocolError("Image exceeds permitted dimensions")
            arrays = []
            for tag, size in (("SX", info.rows), ("T", info.columns)):
                values = []
                for i in range(size):
                    fields = self._expect(tag, deadline)
                    if len(fields) != 2 or _parse(int, fields[0]) != i:
                        raise ProtocolError("Missing or out-of-order image record")
                    value = _parse(float, fields[1])
                    if not math.isfinite(value):
                        raise ProtocolError("Invalid image coordinate")
                    values.append(value)
                arrays.append(values)
            signal, focus = [], []
            for k in range(count):
                fields = self._expect("P", deadline)
                if len(fields) != 3 or _parse(int, fields[0]) != k:
                    raise ProtocolError("Missing or out-of-order image record")
                s, f = _parse(float, fields[1]), _parse(float, fields[2])
                if math.isinf(s) or math.isinf(f):
                    raise ProtocolError("Invalid image value")
                signal.append(s)
                focus.append(f)
            self._expect("END", deadline)
        finally:
            self._fetching = False
        stage_x, tracking = arrays
        if sum(math.isfinite(value) for value in signal) != info.samples_acquired:
            raise ProtocolError("Sample count does not match received image")

        def grid(values):
            return [values[i:i + info.columns] for i in range(0, count, info.columns)]
        return Image(info, stage_x, tracking, grid(signal), grid(focus))


# ---- Command line / interactive prompt ----

def _parser(*, interactive: bool = False):
    parser = argparse.ArgumentParser(prog="" if interactive else None, description=__doc__)
    if not interactive:
        parser.add_argument("port", help="e.g. /dev/ttyACM0 or COM3; omit everything for a prompt")
        parser.add_argument("--timeout", type=float, default=settings.TIMEOUT_S)
    sub = parser.add_subparsers(dest="command", required=interactive)
    for name, text in (("ping", "Check the connection and protocol version"),
                       ("status", "Show IDLE/BUSY/TRANSFER and configuration status"),
                       ("pos", "Show the current position"),
                       ("timing", "Show the last scan's timing diagnostic"),
                       ("stop", "Cancel the running operation"),
                       ("adc", "Read the FES once"),
                       ("lock", "Lock focus onto the surface (from the current focus)"),
                       ("unlock", "Turn the focus servo off")):
        sub.add_parser(name, help=text)
    for name, text in (("move-abs", "Move axes to absolute positions"),
                       ("move-rel", "Move axes by offsets")):
        move = sub.add_parser(name, help=text)
        move.add_argument("--sx", type=float, help="stage X (µm)")
        move.add_argument("--t", type=float, help="tracking (µm)")
        move.add_argument("--f", type=float, help="focus (µm)")
        move.add_argument("--speed", type=float, help="stage X speed (µm/s), required with --sx")
    servo = sub.add_parser("servo", help="Show or change focus servo settings")
    servo.add_argument("--kp", type=float)
    servo.add_argument("--ki", type=float)
    servo.add_argument("--kd", type=float)
    servo.add_argument("--set", type=float, dest="setpoint", help="FES setpoint (raw counts)")
    servo.add_argument("--lost", type=float, help="|FES - setpoint| that means lock lost")
    servo.add_argument("--sign", type=int, choices=(-1, 1))
    sweep = sub.add_parser("focus-sweep", help="Measure the FES S-curve and plot it")
    sweep.add_argument("--start", type=float, default=settings.FOCUS_SWEEP_START_UM,
                       help="start focus in µm (default: %(default)s)")
    sweep.add_argument("--end", type=float, default=settings.FOCUS_SWEEP_END_UM,
                       help="end focus in µm (default: %(default)s)")
    sweep.add_argument("--speed", type=float, default=settings.FOCUS_SWEEP_SPEED_UM_S,
                       help="µm/s (default: %(default)s)")
    sweep.add_argument("--output", type=Path, default=settings.FOCUS_SWEEP_PLOT,
                       help="plot path (default: %(default)s)")
    sweep.add_argument("--show", action="store_true", help="also open the plot window")
    sweep.add_argument("--save-calibration", action="store_true",
                       help="store the S-curve in local/settings.json and set the servo from it")
    scan = sub.add_parser("scan", help="Raster scan, then save the results")
    scan.add_argument("sx_extent_um", type=float, help="stage X extent; sign = row direction")
    scan.add_argument("sx_step_um", type=float)
    scan.add_argument("t_extent_um", type=float, help="tracking extent (>= 0)")
    scan.add_argument("t_step_um", type=float)
    scan.add_argument("sweep_hz", type=float, help="rows per second while sampling")
    scan.add_argument("speed_um_s", type=float, help="stage X speed")
    scan.add_argument("--origin", default=settings.SCAN_ORIGIN, choices=ORIGINS)
    scan.add_argument("--no-return", action="store_true", help="leave stage X at the last row")
    scan.add_argument("--output", type=Path, default=settings.SCAN_CSV,
                      help="CSV path (default: %(default)s)")
    scan.add_argument("--no-csv", action="store_true", help="do not save a CSV file")
    scan.add_argument("--image", type=Path, help="also save a grayscale signal plot, e.g. scan.png")
    scan.add_argument("--height-image", type=Path, help="also save a height plot")
    return parser


def _execute(scope: Microscope, args) -> None:
    command = args.command
    if command == "ping":
        print(scope.ping())
    elif command == "status":
        print(scope.status())
    elif command == "pos":
        print(scope.position())
    elif command == "timing":
        print(scope.scan_timing())
    elif command == "stop":
        scope.stop()
        scope._expect("OK STOP", scope._reply_deadline())
        print("STOP requested")
    elif command == "adc":
        print(scope.read_adc())
    elif command == "lock":
        scope.lock()
        print("Locked")
    elif command == "unlock":
        scope.unlock()
        print("Unlocked")
    elif command == "servo":
        print(scope.servo(kp=args.kp, ki=args.ki, kd=args.kd, setpoint=args.setpoint,
                          lost=args.lost, sign=args.sign))
    elif command in ("move-abs", "move-rel"):
        move = scope.move_abs if command == "move-abs" else scope.move_rel
        print(move(sx=args.sx, t=args.t, f=args.f, speed=args.speed))
    elif command == "focus-sweep":
        result = scope.focus_sweep(start_um=args.start, end_um=args.end, speed_um_s=args.speed)
        print(f"{result.status.name}: {len(result.codes)} points")
        calibration = None
        try:
            calibration = analyze_s_curve(result)
            print(calibration)
        except ValueError as error:
            print(error)
        result.save_plot(args.output, show=args.show, calibration=calibration)
        print(f"Saved {args.output}")
        if args.save_calibration and calibration is not None:
            gains = calibration.suggested_gains()
            settings.save_local_settings({"focus_calibration": calibration.to_dict(), "servo": gains})
            print(scope.servo(**gains))
    elif command == "scan":
        scope.start_scan(sx_extent_um=args.sx_extent_um, sx_step_um=args.sx_step_um,
                         t_extent_um=args.t_extent_um, t_step_um=args.t_step_um,
                         sweep_hz=args.sweep_hz, speed_um_s=args.speed_um_s,
                         origin=args.origin, return_to_origin=not args.no_return)
        info = scope.wait_scan()
        print(info)
        if info.status == Status.TIMING_OVERRUN:
            print(scope.scan_timing())
        if info.samples_acquired:
            image = scope.fetch()
            if image.info != info:
                raise ProtocolError("Fetched image does not match completed scan")
            calibration = saved_calibration()
            if not args.no_csv:
                image.save_csv(args.output, calibration)
                print(f"Saved {args.output}")
            if args.image is not None:
                image.save_image(args.image)
                print(f"Saved {args.image}")
            if args.height_image is not None:
                image.save_image(args.height_image, channel="height", calibration=calibration)
                print(f"Saved {args.height_image}")


def interactive(port: str | None = None, *, timeout: float = settings.TIMEOUT_S) -> None:
    """Prompt for commands on one connection (also works from IDLE's Run Module).

    Uses the configured port, or asks for one. Ctrl-C, a timeout or an
    unexpected reply sends STOP and ends the session, so a late reply can't be
    mistaken for the next command's. A lost connection ends it too.
    """
    if port is None:
        port = settings.SERIAL_PORT
    if port is None:
        try:
            port = input("Serial port (e.g. COM3 or /dev/ttyACM0): ").strip()
        except (EOFError, KeyboardInterrupt):
            return
    if not port:
        print("No serial port specified.")
        return
    parser = _parser(interactive=True)
    try:
        scope = Microscope(port, timeout=timeout)
    except DisconnectedError as error:
        print(error)
        return
    with scope:
        print(f"Connected to {port}. Type help for commands; quit to disconnect.")
        try:
            while True:
                try:
                    line = input("microscope> ").strip()
                except EOFError:
                    break
                if not line:
                    continue
                if line.lower() in {"quit", "exit"}:
                    break
                try:
                    words = shlex.split(line)
                    if words[0].lower() == "help":
                        words = words[1:] + ["--help"]
                    else:
                        words[0] = words[0].lower()
                    args = parser.parse_args(words)
                except SystemExit:
                    continue  # argparse printed help or an error; keep the session
                except ValueError as error:
                    print(error)
                    continue
                try:
                    _execute(scope, args)
                except ValueError as error:
                    print(error)
                except ProtocolError as error:
                    if not str(error).startswith("ERR "):
                        raise
                    print(error)  # rejected before anything started
        except DisconnectedError as error:
            print(f"{error}\nSession closed; check the USB connection, then start a new one.")
        except (KeyboardInterrupt, TimeoutError, ProtocolError) as error:
            try:
                scope.stop()
                print(f"STOP requested; closing session. {error}")
            except DisconnectedError:
                print(f"Closing session; the microscope is not reachable. {error}")


def main():
    if len(sys.argv) == 1:
        interactive()
        return
    args = _parser().parse_args()
    if args.command is None:
        interactive(args.port, timeout=args.timeout)
        return
    try:
        with Microscope(args.port, timeout=args.timeout) as scope:
            try:
                _execute(scope, args)
            except (KeyboardInterrupt, TimeoutError):
                scope.stop()
                raise
    except DisconnectedError as error:
        sys.exit(f"Error: {error}")


if __name__ == "__main__":
    main()
