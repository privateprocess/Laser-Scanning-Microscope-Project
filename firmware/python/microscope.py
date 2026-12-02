#!/usr/bin/env python3
"""USB serial client for the laser scanning microscope (protocol v2).

Axes: SX = stage X (stepper), T = tracking coil, F = focus coil. Units are
microns, seconds and Hz. Run with no arguments for an interactive prompt.
Protocol reference: ../src/io/README.md.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from enum import IntEnum
import math
from pathlib import Path
import shlex
import sys
import threading
import time

import microscope_config as settings

PROTOCOL_VERSION = 2
ORIGINS = ("CENTER", "BOTTOM_LEFT", "BOTTOM_RIGHT", "TOP_LEFT", "TOP_RIGHT")
TIMING_STAGES = ("none", "point_start", "dac_update", "adc_start", "adc_read", "point_end")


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


@dataclass
class Position:
    """Commanded position in microns; NaN = unknown or uncalibrated."""
    stage_x_um: float
    tracking_um: float
    focus_um: float

    @classmethod
    def parse(cls, fields: list[str]) -> Position:
        keys = [field.partition("=")[0] for field in fields]
        if keys != ["SX", "T", "F"]:
            raise ProtocolError(f"Invalid position {' '.join(fields)!r}")
        return cls(*(_parse(float, field.partition("=")[2]) for field in fields))


@dataclass
class ScanTiming:
    stage: str
    budget_us: int
    elapsed_us: int
    readings_per_point: int
    readings_completed: int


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
class Image:
    info: ScanInfo
    stage_x_um: list[float]     # one per row
    tracking_um: list[float]    # one per column, increasing
    signal: list[list[float]]   # signal[row][column]; NaN = not acquired

    def save_csv(self, path: str | Path) -> None:
        """One line per pixel; NaN marks pixels a partial scan didn't reach."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["stage_x_um", "tracking_um", "signal"])
            for row, x in enumerate(self.stage_x_um):
                for column, t in enumerate(self.tracking_um):
                    writer.writerow([x, t, self.signal[row][column]])

    def save_image(self, path: str | Path, *, dpi: int = settings.PLOT_DPI) -> None:
        """Save a grayscale plot (format from the file extension, e.g. .png/.pdf).

        Stage X is horizontal, tracking vertical, at equal scale. Contrast spans
        the finite signal values (low = black). Missing pixels show a hatched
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
        values = np.ma.masked_invalid(np.asarray(self.signal, dtype=float))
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
        axes.set_title(f"Scan: {self.info.status.name} "
                       f"({self.info.samples_acquired}/{values.size} samples)")
        figure.colorbar(mesh, ax=axes, label="Signal")
        figure.savefig(path, dpi=dpi)


@dataclass
class FocusSweep:
    # (commanded focus µm, raw ADC count) for each leg.
    outward: list[tuple[float, int]]
    returning: list[tuple[float, int]]
    final_focus_um: float = math.nan  # where focus was left afterwards

    def save_plot(self, path: str | Path, *, show: bool = False) -> None:
        """Plot both legs separately, which reveals any hysteresis."""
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
            for samples, label, style in ((self.outward, "Outward", "k.-"),
                                           (self.returning, "Return", "k.--")):
                axes.plot([p[0] for p in samples], [p[1] for p in samples], style, label=label)
            axes.set_xlabel("Commanded focus (µm)")
            axes.set_ylabel("Signal (raw ADC count)")
            axes.set_title("Focus sweep: outward and return")
            axes.grid(True, alpha=0.3)
            axes.legend()
            figure.savefig(path, dpi=settings.PLOT_DPI)
            if show:
                plt.show()
        finally:
            if show:
                plt.close(figure)


class Microscope:
    """One connection to the firmware.

    Methods send one command and wait for its reply; use one thread at a time,
    except that stop() only writes and may be called from another thread.
    Nothing is ever retried automatically: after a timeout, the state of the
    hardware is unknown, so check status()/position() before continuing.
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

    def _line(self, deadline: float) -> str:
        # A read timeout can split a line, so partial bytes are kept.
        while True:
            newline = self._buffer.find(b"\n")
            if newline >= 0:
                data = bytes(self._buffer[:newline]).rstrip(b"\r")
                del self._buffer[:newline + 1]
                if len(data) > 512:
                    raise ProtocolError("Oversized response")
                return data.decode("ascii")
            if len(self._buffer) > 512:
                raise ProtocolError("Unterminated response")
            if time.monotonic() >= deadline:
                raise TimeoutError("No reply before the deadline (is the microscope connected "
                                   "and responding?); the command was not retried")
            try:
                waiting = getattr(self.serial, "in_waiting", 0)
                self._buffer.extend(self.serial.read(max(1, min(waiting, 256))))
            except OSError as error:  # includes serial.SerialException
                raise DisconnectedError(f"Lost the microscope: {error}") from error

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
        """(status, raw 12-bit count, calibrated signal or NaN)."""
        fields = self._action("ADC", "ADC")
        if len(fields) != 3 or not 0 <= _parse(int, fields[1]) <= 4095:
            raise ProtocolError("Invalid ADC result")
        return _status(fields[0]), int(fields[1]), _parse(float, fields[2])

    def sweep_focus(self, *, start_um: float = settings.FOCUS_SWEEP_START_UM,
                    end_um: float = settings.FOCUS_SWEEP_END_UM,
                    points: int = settings.FOCUS_SWEEP_POINTS,
                    settle_s: float = settings.FOCUS_SWEEP_SETTLE_S) -> FocusSweep:
        """Step focus start → end → start, reading the raw ADC at each point,
        then move focus back to where it was before the sweep.

        `points` per leg, both endpoints included. Waits `settle_s` after each
        move. If focus had never been set, it is left at `start_um`. Stops
        where it is on the first failure (no return).
        """
        if (not math.isfinite(start_um) or not math.isfinite(end_um)
                or start_um == end_um or not math.isfinite(end_um - start_um)
                or not isinstance(points, int) or points < 2
                or not math.isfinite(settle_s) or settle_s <= 0):
            raise ValueError("Use distinct finite endpoints, points >= 2, and settle > 0")
        original_um = self.position().focus_um
        result = FocusSweep([], [])
        for indices, samples in ((range(points), result.outward),
                                 (range(points - 1, -1, -1), result.returning)):
            for i in indices:
                status, position = self.move_abs(f=start_um + (end_um - start_um) * i / (points - 1))
                if status != Status.COMPLETED or not math.isfinite(position.focus_um):
                    raise ProtocolError(f"Focus sweep move failed: {status.name}")
                time.sleep(settle_s)
                status, raw, _ = self.read_adc()
                if status != Status.COMPLETED:
                    raise ProtocolError(f"Focus sweep ADC read failed: {status.name}")
                samples.append((position.focus_um, raw))
        result.final_focus_um = result.returning[-1][0]
        if math.isfinite(original_um):
            status, position = self.move_abs(f=original_um)
            if status != Status.COMPLETED:
                raise ProtocolError(f"Focus sweep return move failed: {status.name}")
            result.final_focus_um = position.focus_um
        return result

    def start_scan(self, *, sx_extent_um: float, sx_step_um: float, t_extent_um: float,
                   t_step_um: float, sweep_hz: float, speed_um_s: float,
                   origin: str = settings.SCAN_ORIGIN, return_to_origin: bool = True,
                   samples_per_point: int = settings.SCAN_SAMPLES_PER_POINT):
        """Start a raster scan; follow with wait_scan() and fetch().

        Rows are stage X, columns tracking. samples_per_point readings are
        averaged per pixel (-1 = as many as fit); this doesn't change sweep_hz.
        """
        if (isinstance(samples_per_point, bool) or not isinstance(samples_per_point, int)
                or (samples_per_point != -1 and not 1 <= samples_per_point <= 2**31 - 1)):
            raise ValueError("samples_per_point must be -1 or an integer from 1 to 2147483647")
        if origin not in ORIGINS:
            raise ValueError(f"origin must be one of {', '.join(ORIGINS)}")
        fields = [("SX", sx_extent_um), ("SX_STEP", sx_step_um), ("T", t_extent_um),
                  ("T_STEP", t_step_um), ("HZ", sweep_hz), ("SPEED", speed_um_s)]
        command = "SCAN " + " ".join(f"{key}={_number(value)}" for key, value in fields)
        command += f" ORIGIN={origin} RETURN={int(bool(return_to_origin))}"
        if samples_per_point != 1:
            command += f" SAMPLES={samples_per_point}"
        self.send(command)
        self._expect("OK SCAN", self._reply_deadline())

    def wait_scan(self) -> ScanInfo:
        return ScanInfo.parse(self._expect("DONE SCAN", self._deadline()))

    def fetch(self, *, max_points: int = settings.MAX_FETCH_POINTS) -> Image:
        """Download the last scan's image (complete or partial)."""
        self.send("FETCH")
        info = ScanInfo.parse(self._expect("BEGIN", self._reply_deadline()))
        deadline = self._deadline()
        count = info.rows * info.columns
        if not info.rows or not info.columns or count > max_points:
            raise ProtocolError("Image exceeds permitted dimensions")
        arrays = []
        for tag, size in (("SX", info.rows), ("T", info.columns), ("S", count)):
            values = []
            for i in range(size):
                fields = self._expect(tag, deadline)
                if len(fields) != 2 or _parse(int, fields[0]) != i:
                    raise ProtocolError("Missing or out-of-order image record")
                value = _parse(float, fields[1])
                if math.isinf(value) or (tag != "S" and not math.isfinite(value)):
                    raise ProtocolError("Invalid image value")
                values.append(value)
            arrays.append(values)
        self._expect("END", deadline)
        stage_x, tracking, signal = arrays
        if sum(math.isfinite(value) for value in signal) != info.samples_acquired:
            raise ProtocolError("Sample count does not match received image")
        rows = [signal[i:i + info.columns] for i in range(0, count, info.columns)]
        return Image(info, stage_x, tracking, rows)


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
                       ("adc", "Read the signal once")):
        sub.add_parser(name, help=text)
    for name, text in (("move-abs", "Move axes to absolute positions"),
                       ("move-rel", "Move axes by offsets")):
        move = sub.add_parser(name, help=text)
        move.add_argument("--sx", type=float, help="stage X (µm)")
        move.add_argument("--t", type=float, help="tracking (µm)")
        move.add_argument("--f", type=float, help="focus (µm)")
        move.add_argument("--speed", type=float, help="stage X speed (µm/s), required with --sx")
    sweep = sub.add_parser("focus-sweep", help="Sweep focus out and back, plotting the signal")
    sweep.add_argument("--start", type=float, default=settings.FOCUS_SWEEP_START_UM,
                       help="start focus in µm (default: %(default)s)")
    sweep.add_argument("--end", type=float, default=settings.FOCUS_SWEEP_END_UM,
                       help="turnaround focus in µm (default: %(default)s)")
    sweep.add_argument("--points", type=int, default=settings.FOCUS_SWEEP_POINTS,
                       help="samples per leg (default: %(default)s)")
    sweep.add_argument("--settle", type=float, default=settings.FOCUS_SWEEP_SETTLE_S,
                       help="seconds before each reading (default: %(default)s)")
    sweep.add_argument("--output", type=Path, default=settings.FOCUS_SWEEP_PLOT,
                       help="plot path (default: %(default)s)")
    sweep.add_argument("--show", action="store_true", help="also open the plot window")
    scan = sub.add_parser("scan", help="Raster scan, then save CSV/image")
    scan.add_argument("sx_extent_um", type=float, help="stage X extent; sign = row direction")
    scan.add_argument("sx_step_um", type=float)
    scan.add_argument("t_extent_um", type=float, help="tracking extent (>= 0)")
    scan.add_argument("t_step_um", type=float)
    scan.add_argument("sweep_hz", type=float, help="rows per second while sampling")
    scan.add_argument("speed_um_s", type=float, help="stage X speed")
    scan.add_argument("--origin", default=settings.SCAN_ORIGIN, choices=ORIGINS)
    scan.add_argument("--no-return", action="store_true", help="leave stage X at the last row")
    scan.add_argument("--samples-per-point", type=int, default=settings.SCAN_SAMPLES_PER_POINT,
                      help="readings averaged per pixel; -1 = as many as fit (default: %(default)s)")
    scan.add_argument("--output", type=Path, default=settings.SCAN_CSV,
                      help="CSV path (default: %(default)s)")
    scan.add_argument("--no-csv", action="store_true", help="do not save a CSV file")
    scan.add_argument("--image", type=Path, help="also save a grayscale plot, e.g. scan.png")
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
    elif command in ("move-abs", "move-rel"):
        move = scope.move_abs if command == "move-abs" else scope.move_rel
        print(move(sx=args.sx, t=args.t, f=args.f, speed=args.speed))
    elif command == "focus-sweep":
        result = scope.sweep_focus(start_um=args.start, end_um=args.end,
                                   points=args.points, settle_s=args.settle)
        result.save_plot(args.output, show=args.show)
        print(f"Saved {args.output}; focus returned to {result.final_focus_um:g} µm")
    elif command == "scan":
        scope.start_scan(sx_extent_um=args.sx_extent_um, sx_step_um=args.sx_step_um,
                         t_extent_um=args.t_extent_um, t_step_um=args.t_step_um,
                         sweep_hz=args.sweep_hz, speed_um_s=args.speed_um_s,
                         origin=args.origin, return_to_origin=not args.no_return,
                         samples_per_point=args.samples_per_point)
        info = scope.wait_scan()
        print(info)
        if info.status == Status.TIMING_OVERRUN:
            print(scope.scan_timing())
        if info.samples_acquired:
            image = scope.fetch()
            if image.info != info:
                raise ProtocolError("Fetched image does not match completed scan")
            if not args.no_csv:
                image.save_csv(args.output)
                print(f"Saved {args.output}")
            if args.image is not None:
                image.save_image(args.image)
                print(f"Saved {args.image}")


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
