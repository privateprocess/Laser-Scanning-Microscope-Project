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
import threading
import time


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
        info = cls(Status(int(fields[0])), int(fields[1]), int(fields[2]),
                   int(fields[3]), float(fields[4]), fields[5] == "1")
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
        with open(path, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["x_um", "y_um", "z_um"])
            for row, x in enumerate(self.x_um):
                for col, y in enumerate(self.y_um):
                    writer.writerow([x, y, self.z_um[row][col]])


def _number(value: float) -> str:
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("Command values must be finite")
    return format(value, ".17g")


class Microscope:
    def __init__(self, port: str | None = None, *, timeout: float = 120.0,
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
        return fields[0], Status(int(fields[1]))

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
        return Status(int(fields[0])), float(fields[1])

    def set_y(self, position_um: float) -> tuple[Status, float]:
        """Absolute DAC-A position; caller must allow mechanical settling."""
        fields = self._action(f"Y {_number(position_um)}", "Y")
        if len(fields) != 2:
            raise ProtocolError("Invalid Y result")
        return Status(int(fields[0])), float(fields[1])

    def move(self, dx_um: float, y_um: float, z_um: float,
             speed_um_s: float) -> tuple[Status, float, float, float]:
        """Relative stepper X plus absolute DAC Y/Z, validated as one command."""
        values = " ".join(_number(v) for v in (dx_um, y_um, z_um, speed_um_s))
        fields = self._action("MOVE " + values, "MOVE")
        if len(fields) != 4:
            raise ProtocolError("Invalid MOVE result")
        return Status(int(fields[0])), float(fields[1]), float(fields[2]), float(fields[3])

    def set_z(self, position_um: float) -> tuple[Status, float]:
        """Absolute DAC-B position; caller must allow mechanical settling."""
        fields = self._action(f"Z {_number(position_um)}", "Z")
        if len(fields) != 2:
            raise ProtocolError("Invalid Z result")
        return Status(int(fields[0])), float(fields[1])

    def read_adc(self) -> tuple[Status, int, float]:
        """Return status, raw 12-bit count, calibrated Z (NaN if uncalibrated)."""
        fields = self._action("ADC", "ADC")
        if len(fields) != 3 or not 0 <= int(fields[1]) <= 4095:
            raise ProtocolError("Invalid ADC result")
        return Status(int(fields[0])), int(fields[1]), float(fields[2])

    def start_scan(self, *, x_extent_um: float, x_resolution_um: float,
                   y_extent_um: float, y_resolution_um: float, sweep_hz: float,
                   slow_speed_um_s: float, origin: str = "CENTER",
                   return_to_origin: bool = True):
        if origin not in {"CENTER", "BOTTOM_LEFT", "BOTTOM_RIGHT", "TOP_LEFT", "TOP_RIGHT"}:
            raise ValueError("Unknown origin")
        values = (x_extent_um, x_resolution_um, y_extent_um, y_resolution_um,
                  sweep_hz, slow_speed_um_s)
        self.send("SCAN " + " ".join(map(_number, values)) + f" {origin} {int(bool(return_to_origin))}")
        self._expect("OK SCAN", time.monotonic() + self.timeout)

    def wait_scan(self) -> ScanInfo:
        return ScanInfo.parse(self._expect("DONE SCAN", time.monotonic() + self.timeout))

    def fetch(self, *, max_points: int = 1_000_000) -> Image:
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
                if len(fields) != 2 or int(fields[0]) != i:
                    raise ProtocolError("Missing or out-of-order image coordinate")
                value = float(fields[1])
                if math.isinf(value) or (tag != "Z" and not math.isfinite(value)):
                    raise ProtocolError("Invalid image coordinate")
                values.append(value)
            arrays.append(values)
        self._expect("END", deadline)
        x, y, z = arrays
        if sum(math.isfinite(value) for value in z) != info.samples_acquired:
            raise ProtocolError("Sample count does not match received image")
        return Image(info, x, y, [z[i:i + info.columns] for i in range(0, count, info.columns)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="e.g. /dev/ttyACM0 or COM3")
    parser.add_argument("--timeout", type=float, default=120)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("ping", "status", "stop", "adc"):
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
    scan = sub.add_parser("scan")
    scan.add_argument("x_extent_um", type=float)
    scan.add_argument("x_resolution_um", type=float)
    scan.add_argument("y_extent_um", type=float)
    scan.add_argument("y_resolution_um", type=float)
    scan.add_argument("sweep_hz", type=float)
    scan.add_argument("slow_speed_um_s", type=float)
    scan.add_argument("--origin", default="CENTER")
    scan.add_argument("--no-return", action="store_true")
    scan.add_argument("--output", type=Path, default=Path("scan.csv"))
    args = parser.parse_args()
    with Microscope(args.port, timeout=args.timeout) as scope:
        try:
            if args.command == "ping": print(scope.ping())
            elif args.command == "status": print(scope.status())
            elif args.command == "stop":
                scope.stop()
                scope._expect("OK STOP", time.monotonic() + scope.timeout)
                print("STOP requested")
            elif args.command == "adc": print(scope.read_adc())
            elif args.command == "x": print(scope.move_x(args.distance_um, args.speed_um_s))
            elif args.command == "y": print(scope.set_y(args.position_um))
            elif args.command == "move": print(scope.move(args.dx_um, args.y_um, args.z_um, args.speed_um_s))
            elif args.command == "z": print(scope.set_z(args.position_um))
            else:
                scope.start_scan(x_extent_um=args.x_extent_um, x_resolution_um=args.x_resolution_um,
                    y_extent_um=args.y_extent_um, y_resolution_um=args.y_resolution_um,
                    sweep_hz=args.sweep_hz, slow_speed_um_s=args.slow_speed_um_s,
                    origin=args.origin, return_to_origin=not args.no_return)
                info = scope.wait_scan()
                print(info)
                if info.samples_acquired:
                    image = scope.fetch()
                    if image.info != info:
                        raise ProtocolError("Fetched image does not match completed scan")
                    image.save_csv(args.output)
                    print(f"Saved {args.output}")
        except (KeyboardInterrupt, TimeoutError):
            scope.stop()
            raise


if __name__ == "__main__":
    main()
