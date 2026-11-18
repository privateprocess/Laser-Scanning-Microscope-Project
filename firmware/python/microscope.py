#!/usr/bin/env python3
"""USB CDC client for firmware protocol v1. Units: microns, seconds, Hz.

One reader/operation at a time. stop() only writes, so it may be called from a
second thread while wait_scan()/move_x() waits. The full image is transferred
AFTER acquisition. A timeout never retries a motion command automatically.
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


class ProtocolError(RuntimeError):
    pass


@dataclass
class ScanTiming:
    stage: str
    budget_us: int
    elapsed_us: int
    readings_per_point: int
    readings_completed: int


@dataclass
class ZSweep:
    # Each pair is (DAC-quantized commanded Z in microns, raw ADC count).
    outward: list[tuple[float, int]]
    returning: list[tuple[float, int]]

    def save_plot(self, path: str | Path, *, show: bool = False) -> None:
        """Plot both directions separately to reveal hysteresis; optionally display."""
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
                axes.plot([p[0] for p in samples], [p[1] for p in samples],
                          style, label=label)
            axes.set_xlabel("Commanded Z position (µm)")
            axes.set_ylabel("Signal (raw ADC count)")
            axes.set_title("Z sweep — outward and return")
            axes.grid(True, alpha=0.3)
            axes.legend()
            figure.savefig(path, dpi=settings.PLOT_DPI)
            if show:
                plt.show()
        finally:
            if show:
                plt.close(figure)


@dataclass
class ScanInfo:
    status: Status
    rows: int
    columns: int
    samples_acquired: int
    final_x_um: float
    motor_was_late: bool

    @classmethod
    def parse(cls, fields: list[str]) -> ScanInfo:
        if len(fields) != 6 or fields[5] not in ("0", "1"):
            raise ProtocolError("Invalid scan metadata")
        info = cls(_status(fields[0]), _parse(int, fields[1]), _parse(int, fields[2]),
                   _parse(int, fields[3]), _parse(float, fields[4]), fields[5] == "1")
        if (info.rows < 0 or info.columns < 0 or info.samples_acquired < 0
                or info.samples_acquired > info.rows * info.columns
                or not math.isfinite(info.final_x_um)):
            raise ProtocolError("Invalid scan dimensions/counts")
        return info


@dataclass
class Image:
    info: ScanInfo
    x_um: list[float]
    y_um: list[float]
    z_um: list[list[float]]  # z_um[row][column]; NaN means unread

    def save_csv(self, path: str | Path) -> None:
        """Write coordinates in microns; keep partial-scan NaNs visible."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["x_um", "y_um", "z_um"])
            for row, x in enumerate(self.x_um):
                for col, y in enumerate(self.y_um):
                    writer.writerow([x, y, self.z_um[row][col]])

    def save_image(self, path: str | Path, *, dpi: int = settings.PLOT_DPI) -> None:
        """Save a grayscale Matplotlib figure with X/Y axes and a Z colorbar.

        Contrast spans the finite Z samples (low=black, high=white). Unread
        samples reveal a hatched background. Pixel edges lie halfway between
        sample coordinates; a singleton axis uses a display width of 1 micron.
        The output format follows the filename extension, e.g. PNG or PDF.
        """
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        import numpy as np
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.colors import LinearSegmentedColormap
        from matplotlib.figure import Figure

        def edges(coordinates):
            centers = np.asarray(coordinates, dtype=float)
            if centers.size == 1:
                return np.array([centers[0] - 0.5, centers[0] + 0.5])
            return np.concatenate(([centers[0] - (centers[1] - centers[0]) / 2],
                                   (centers[:-1] + centers[1:]) / 2,
                                   [centers[-1] + (centers[-1] - centers[-2]) / 2]))

        if not self.x_um or not self.y_um:
            raise ValueError("Cannot plot an empty scan")
        z = np.ma.masked_invalid(np.asarray(self.z_um, dtype=float))
        if z.shape != (len(self.x_um), len(self.y_um)):
            raise ValueError("Scan data shape does not match its coordinates")

        # Use a standalone canvas so saving also works without a GUI/display.
        figure = Figure(figsize=(7, 6), layout="constrained")
        FigureCanvasAgg(figure)
        axes = figure.subplots()
        axes.patch.set_hatch("///")
        axes.patch.set_edgecolor("0.6")
        cmap = LinearSegmentedColormap.from_list("scan_gray", ["black", "white"])
        cmap.set_bad((0, 0, 0, 0))
        # Firmware rows are X, columns are Y. Transpose for Cartesian X/Y axes.
        mesh = axes.pcolormesh(edges(self.x_um), edges(self.y_um), z.T,
                              cmap=cmap, shading="flat", rasterized=True)
        axes.set_aspect("equal")
        axes.set_xlabel("X (µm)")
        axes.set_ylabel("Y (µm)")
        axes.set_title(f"Scan: {self.info.status.name} "
                       f"({self.info.samples_acquired}/{z.size} samples)")
        figure.colorbar(mesh, ax=axes, label="Measured Z (µm)")
        figure.savefig(path, dpi=dpi)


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


class Microscope:
    def __init__(self, port: str | None = None, *, timeout: float = settings.TIMEOUT_S,
                 transport=None):
        # Dependency injection permits protocol tests without pyserial or hardware.
        if timeout <= 0 or not math.isfinite(timeout):
            raise ValueError("timeout must be positive and finite")
        if transport is None:
            import serial
            transport = serial.Serial(port, baudrate=115200, timeout=0.1, write_timeout=2)
        self.serial = transport
        self.timeout = timeout
        self._buffer = bytearray()
        self._write_lock = threading.Lock()

    def close(self):
        self.serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def send(self, command: str):
        """Low-level line writer; never inject multiple commands or retry motion."""
        if any(ord(c) < 32 or ord(c) > 126 for c in command) or len(command) > 255:
            raise ValueError("Command must be one ASCII line of at most 255 characters")
        data = (command + "\n").encode("ascii")
        with self._write_lock:
            if self.serial.write(data) != len(data):
                raise ProtocolError("Partial serial write; motion state is unknown")

    def _line(self, deadline: float) -> str:
        # A serial timeout may split a line. Retain partial bytes across reads.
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
                raise TimeoutError("Serial deadline expired; command was not retried. Use STOP/STATUS.")
            self._buffer.extend(self.serial.read(max(1, min(getattr(self.serial, "in_waiting", 0), 256))))

    def _expect(self, prefix: str, deadline: float) -> list[str]:
        while True:
            line = self._line(deadline)
            # Empty framing lines carry no response. Keep the same deadline;
            # never resend the command or discard a nonempty unexpected reply.
            if not line.strip():
                continue
            if line.startswith("READY ") or (line == "OK STOP" and prefix != "OK STOP"):
                continue
            if line.startswith("ERR ") or line.startswith("ABORT "):
                raise ProtocolError(line)
            if line == prefix or line.startswith(prefix + " "):
                return line.split()[len(prefix.split()):]
            raise ProtocolError(f"Expected {prefix!r}, got {line!r}")

    def ping(self) -> int:
        self.send("PING")
        fields = self._expect("PONG", time.monotonic() + self.timeout)
        if fields != ["1"]:
            raise ProtocolError("Unsupported firmware protocol")
        return 1

    def status(self) -> tuple[str, Status]:
        """Use when idle, or use send/read manually for interleaved raw commands."""
        self.send("STATUS")
        fields = self._expect("STATUS", time.monotonic() + self.timeout)
        if len(fields) != 2 or fields[0] not in ("IDLE", "BUSY", "TRANSFER"):
            raise ProtocolError("Invalid STATUS response")
        return fields[0], _status(fields[1])

    def scan_timing(self) -> ScanTiming:
        """Read the retained scan's timing diagnostic after its DONE response."""
        self.send("TIMING")
        fields = self._expect("TIMING", time.monotonic() + self.timeout)
        stages = {"none", "point_start", "dac_update", "adc_start", "adc_read", "point_end"}
        if len(fields) != 5 or fields[0] not in stages:
            raise ProtocolError("Invalid TIMING response")
        values = [_parse(int, value) for value in fields[1:]]
        if any(value < 0 for value in values) or values[3] > values[2]:
            raise ProtocolError("Invalid TIMING values")
        return ScanTiming(fields[0], *values)

    def stop(self):
        """Request cooperative stop. The waiting operation consumes OK STOP/DONE."""
        self.send("STOP")

    def _action(self, command: str, kind: str) -> list[str]:
        self.send(command)
        deadline = time.monotonic() + self.timeout
        self._expect("OK " + kind, deadline)
        return self._expect("DONE " + kind, deadline)

    def move_x(self, distance_um: float, speed_um_s: float) -> tuple[Status, float]:
        fields = self._action(f"X {_number(distance_um)} {_number(speed_um_s)}", "X")
        if len(fields) != 2:
            raise ProtocolError("Invalid X result")
        return _status(fields[0]), _parse(float, fields[1])

    def set_y(self, position_um: float) -> tuple[Status, float]:
        """Absolute DAC-A position; caller must allow mechanical settling."""
        fields = self._action(f"Y {_number(position_um)}", "Y")
        if len(fields) != 2:
            raise ProtocolError("Invalid Y result")
        return _status(fields[0]), _parse(float, fields[1])

    def move(self, dx_um: float, y_um: float, z_um: float,
             speed_um_s: float) -> tuple[Status, float, float, float]:
        """Relative stepper X plus absolute DAC Y/Z, validated as one command."""
        values = " ".join(_number(v) for v in (dx_um, y_um, z_um, speed_um_s))
        fields = self._action("MOVE " + values, "MOVE")
        if len(fields) != 4:
            raise ProtocolError("Invalid MOVE result")
        return (_status(fields[0]), _parse(float, fields[1]), _parse(float, fields[2]),
                _parse(float, fields[3]))

    def set_z(self, position_um: float) -> tuple[Status, float]:
        """Absolute DAC-B position; caller must allow mechanical settling."""
        fields = self._action(f"Z {_number(position_um)}", "Z")
        if len(fields) != 2:
            raise ProtocolError("Invalid Z result")
        return _status(fields[0]), _parse(float, fields[1])

    def read_adc(self) -> tuple[Status, int, float]:
        """Return status, raw 12-bit count, calibrated Z (NaN if uncalibrated)."""
        fields = self._action("ADC", "ADC")
        if len(fields) != 3 or not 0 <= _parse(int, fields[1]) <= 4095:
            raise ProtocolError("Invalid ADC result")
        return _status(fields[0]), int(fields[1]), _parse(float, fields[2])

    def sweep_z(self, *, start_um: float = settings.Z_SWEEP_START_UM,
                end_um: float = settings.Z_SWEEP_END_UM,
                points: int = settings.Z_SWEEP_POINTS,
                settle_s: float = settings.Z_SWEEP_SETTLE_S) -> ZSweep:
        """Step start→end→start, reading raw ADC after each settling pause.

        Defaults are in microscope_config.py; the protocol cannot
        query that calibration. Adjust endpoints if firmware calibration changes.
        points includes both endpoints on EACH leg. The 0.1 s default is a trial
        settling delay, not a measured actuator specification. On failure or
        interruption, issue no further moves (including no automatic return).
        """
        if (not math.isfinite(start_um) or not math.isfinite(end_um)
                or start_um == end_um or not math.isfinite(end_um - start_um)
                or not isinstance(points, int) or points < 2
                or not math.isfinite(settle_s) or settle_s <= 0):
            raise ValueError("Use distinct finite endpoints, points >= 2, and settle > 0")
        result = ZSweep([], [])
        for indices, samples in ((range(points), result.outward),
                                 (range(points - 1, -1, -1), result.returning)):
            for i in indices:
                position = start_um + (end_um - start_um) * (i / (points - 1))
                status, actual = self.set_z(position)
                if status != Status.COMPLETED:
                    raise ProtocolError(f"Z sweep move failed: {status.name}")
                if not math.isfinite(actual):
                    raise ProtocolError("Z sweep returned an invalid position")
                time.sleep(settle_s)
                status, raw, _ = self.read_adc()
                if status != Status.COMPLETED:
                    raise ProtocolError(f"Z sweep ADC read failed: {status.name}")
                samples.append((actual, raw))
        return result

    def start_scan(self, *, x_extent_um: float, x_resolution_um: float,
                   y_extent_um: float, y_resolution_um: float, sweep_hz: float,
                   slow_speed_um_s: float, origin: str = settings.SCAN_ORIGIN,
                   return_to_origin: bool = True,
                   samples_per_point: int = settings.SCAN_SAMPLES_PER_POINT):
        """Start a raster with an exact ADC average count, or -1 for maximum.

        Readings are spread through the settled part of each point's dwell;
        increasing the count does not extend the requested sweep period.
        """
        if (isinstance(samples_per_point, bool) or not isinstance(samples_per_point, int)
                or (samples_per_point != -1 and not 1 <= samples_per_point <= 2147483647)):
            raise ValueError("samples_per_point must be -1 or an integer from 1 to 2147483647")
        if origin not in {"CENTER", "BOTTOM_LEFT", "BOTTOM_RIGHT", "TOP_LEFT", "TOP_RIGHT"}:
            raise ValueError("Unknown origin")
        values = (x_extent_um, x_resolution_um, y_extent_um, y_resolution_um,
                  sweep_hz, slow_speed_um_s)
        # Preserve the original command for default single-reading acquisition.
        averaging = "" if samples_per_point == 1 else f" {samples_per_point}"
        self.send("SCAN " + " ".join(map(_number, values)) +
                  f" {origin} {int(bool(return_to_origin))}" + averaging)
        self._expect("OK SCAN", time.monotonic() + self.timeout)

    def wait_scan(self) -> ScanInfo:
        return ScanInfo.parse(self._expect("DONE SCAN", time.monotonic() + self.timeout))

    def fetch(self, *, max_points: int = settings.MAX_FETCH_POINTS) -> Image:
        """Fetch the retained full/partial image; rejects missing/out-of-order data."""
        self.send("FETCH")
        deadline = time.monotonic() + self.timeout
        info = ScanInfo.parse(self._expect("BEGIN", deadline))
        count = info.rows * info.columns
        if not info.rows or not info.columns or count > max_points:
            raise ProtocolError("Image exceeds permitted dimensions")
        arrays = []
        for tag, size in (("X", info.rows), ("Y", info.columns), ("Z", count)):
            values = []
            for i in range(size):
                fields = self._expect(tag, deadline)
                if len(fields) != 2 or _parse(int, fields[0]) != i:
                    raise ProtocolError("Missing or out-of-order image coordinate")
                value = _parse(float, fields[1])
                if math.isinf(value) or (tag != "Z" and not math.isfinite(value)):
                    raise ProtocolError("Invalid image coordinate")
                values.append(value)
            arrays.append(values)
        self._expect("END", deadline)
        x, y, z = arrays
        if sum(math.isfinite(value) for value in z) != info.samples_acquired:
            raise ProtocolError("Sample count does not match received image")
        return Image(info, x, y, [z[i:i + info.columns] for i in range(0, count, info.columns)])


def _parser(*, interactive: bool = False):
    parser = argparse.ArgumentParser(
        prog="" if interactive else None, description=__doc__)
    if not interactive:
        parser.add_argument("port", help="e.g. /dev/ttyACM0 or COM3; omit all arguments for an interactive prompt")
        parser.add_argument("--timeout", type=float, default=settings.TIMEOUT_S)
    sub = parser.add_subparsers(dest="command", required=interactive)
    for name in ("ping", "status", "timing", "stop", "adc"):
        sub.add_parser(name)
    x = sub.add_parser("x")
    x.add_argument("distance_um", type=float)
    x.add_argument("speed_um_s", type=float)
    y = sub.add_parser("y")
    y.add_argument("position_um", type=float)
    move = sub.add_parser("move")
    for argument in ("dx_um", "y_um", "z_um", "speed_um_s"):
        move.add_argument(argument, type=float)
    z = sub.add_parser("z")
    z.add_argument("position_um", type=float)
    sweep = sub.add_parser("z-sweep", help="Sweep Z out and back, plotting ADC signal")
    sweep.add_argument("--start", type=float, default=settings.Z_SWEEP_START_UM, help="Start Z in µm (default: %(default)s)")
    sweep.add_argument("--end", type=float, default=settings.Z_SWEEP_END_UM, help="Turnaround Z in µm (default: %(default)s)")
    sweep.add_argument("--points", type=int, default=settings.Z_SWEEP_POINTS, help="Samples per leg (default: %(default)s)")
    sweep.add_argument("--settle", type=float, default=settings.Z_SWEEP_SETTLE_S, help="Seconds before each ADC read (default: %(default)s)")
    sweep.add_argument("--output", type=Path, default=settings.Z_SWEEP_PLOT,
                       help="Plot path (default: %(default)s)")
    sweep.add_argument("--show", action="store_true", help="Also open the plot window")
    scan = sub.add_parser("scan")
    scan.add_argument("x_extent_um", type=float)
    scan.add_argument("x_resolution_um", type=float)
    scan.add_argument("y_extent_um", type=float)
    scan.add_argument("y_resolution_um", type=float)
    scan.add_argument("sweep_hz", type=float)
    scan.add_argument("slow_speed_um_s", type=float)
    scan.add_argument("--origin", default=settings.SCAN_ORIGIN)
    scan.add_argument("--no-return", action="store_true")
    scan.add_argument("--samples-per-point", type=int, default=settings.SCAN_SAMPLES_PER_POINT,
                      help="ADC readings averaged per point; -1 = maximum fitting the dwell (default: %(default)s)")
    scan.add_argument("--output", type=Path, default=settings.SCAN_CSV,
                      help="CSV path (default: %(default)s)")
    scan.add_argument("--no-csv", action="store_true", help="Do not save a CSV file")
    scan.add_argument("--image", type=Path,
                      help="Also save a grayscale figure, e.g. scan.png")
    return parser


def _execute(scope: Microscope, args) -> None:
    if args.command == "ping": print(scope.ping())
    elif args.command == "status": print(scope.status())
    elif args.command == "timing": print(scope.scan_timing())
    elif args.command == "stop":
        scope.stop()
        scope._expect("OK STOP", time.monotonic() + scope.timeout)
        print("STOP requested")
    elif args.command == "adc": print(scope.read_adc())
    elif args.command == "x": print(scope.move_x(args.distance_um, args.speed_um_s))
    elif args.command == "y": print(scope.set_y(args.position_um))
    elif args.command == "move": print(scope.move(args.dx_um, args.y_um, args.z_um, args.speed_um_s))
    elif args.command == "z": print(scope.set_z(args.position_um))
    elif args.command == "z-sweep":
        result = scope.sweep_z(start_um=args.start, end_um=args.end,
                              points=args.points, settle_s=args.settle)
        result.save_plot(args.output, show=args.show)
        print(f"Saved {args.output}; Z returned to {result.returning[-1][0]:g} µm")
    elif args.command == "scan":
        scope.start_scan(x_extent_um=args.x_extent_um, x_resolution_um=args.x_resolution_um,
            y_extent_um=args.y_extent_um, y_resolution_um=args.y_resolution_um,
            sweep_hz=args.sweep_hz, slow_speed_um_s=args.slow_speed_um_s,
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
    """Run sequential commands on one connection; suitable for IDLE's Run Module.

    No arguments uses the configured port, or prompts if it is None.
    Commands use the CLI syntax without the
    port. Ctrl-C requests STOP and closes the session, including while waiting
    for a move/scan. Timeouts also close it so late replies cannot be mistaken
    for the next command's response.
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
    with Microscope(port, timeout=timeout) as scope:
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
                    # argparse help/errors must not exit the IDLE session.
                    continue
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
                    print(error)  # Rejected command; no operation was started.
        except (KeyboardInterrupt, TimeoutError, ProtocolError) as error:
            scope.stop()
            print(f"STOP requested; closing session. {error}")


def main():
    if len(sys.argv) == 1:
        interactive()
        return
    args = _parser().parse_args()
    if args.command is None:
        interactive(args.port, timeout=args.timeout)
        return
    with Microscope(args.port, timeout=args.timeout) as scope:
        try:
            _execute(scope, args)
        except (KeyboardInterrupt, TimeoutError):
            scope.stop()
            raise


if __name__ == "__main__":
    main()
