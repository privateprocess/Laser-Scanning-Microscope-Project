"""A simulated microscope that speaks protocol v3, for trying the web UI and
client without hardware: Microscope(transport=SimulatedSerial()).

The sample is a gently tilted surface with bumps; the focus error signal is an
S-curve around it (zero at focus, about 40 counts per µm, peaks 5 µm out). The
focus servo is idealized: while locked, focus sits on the surface plus a
little noise, and the lock is lost if the surface leaves the servo limits.
Moves, sweeps and telemetry run in real time; scans run 3x faster than the
hardware would, to keep a demo brisk.
"""
from __future__ import annotations

import math
import queue
import random
import threading
import time

FOCUS_ZERO_UM, FOCUS_FULL_UM = 0.0, -1000.0     # focus calibration (code 0 / 4095)
TRACKING_ZERO_UM, TRACKING_FULL_UM = -500.0, 500.0
UM_PER_PULSE = 0.3125
SAMPLER_HZ = 5000.0


def focus_um(code: float) -> float:
    return FOCUS_ZERO_UM + code / 4095 * (FOCUS_FULL_UM - FOCUS_ZERO_UM)


def focus_code(um: float) -> int | None:
    fraction = (um - FOCUS_ZERO_UM) / (FOCUS_FULL_UM - FOCUS_ZERO_UM)
    return round(fraction * 4095) if 0 <= fraction <= 1 else None


def tracking_um(code: float) -> float:
    return TRACKING_ZERO_UM + code / 4095 * (TRACKING_FULL_UM - TRACKING_ZERO_UM)


def tracking_code(um: float) -> int | None:
    fraction = (um - TRACKING_ZERO_UM) / (TRACKING_FULL_UM - TRACKING_ZERO_UM)
    return round(fraction * 4095) if 0 <= fraction <= 1 else None


def surface_um(x: float, t: float) -> float:
    """Height (focus position in focus) of the simulated sample at stage X, tracking."""
    bumps = 1.5 * math.exp(-((x - 20) ** 2 + (t - 10) ** 2) / 300)
    ridge = 0.8 * math.sin(x / 15) * math.cos(t / 25)
    return -480.0 + 0.01 * x - 0.005 * t + bumps + ridge


def fes_at(focus: float, surface: float) -> float:
    """S-curve: 2048 in focus, +/-200 count peaks 5 um either side, flat far away."""
    d = focus - surface
    return 2048 - 200 * (d / 5) * math.exp(0.5 * (1 - (d / 5) ** 2)) + random.gauss(0, 2)


def count(extent: float, step: float) -> int:
    intervals = abs(extent) / step
    nearest = round(intervals)
    return int(nearest if abs(intervals - nearest) <= 1e-9 * max(1, intervals) else math.floor(intervals)) + 1


class SimulatedSerial:
    """Serial-port stand-in: write() takes command lines, read() returns replies."""

    def __init__(self):
        self._out = bytearray()
        self._out_lock = threading.Lock()
        self._jobs: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._closed = False
        self.pulses = 0
        self.tracking = 2048
        self.focus = 2048
        self.locked = False
        self.lost = False
        self.servo = {"KP": 0.0, "KI": 0.0, "KD": 0.0, "SET": 2048.0, "LOST": 0.0, "SIGN": 1}
        self.busy = False
        self.progress = 0
        self.stream_period = 0.0
        self.image = None
        self.samples: list[float] = []
        self._emit("READY 3")
        threading.Thread(target=self._worker, daemon=True).start()
        threading.Thread(target=self._telemetry, daemon=True).start()

    # ---- serial interface ----

    @property
    def in_waiting(self) -> int:
        with self._out_lock:
            return len(self._out)

    def read(self, size: int) -> bytes:
        deadline = time.monotonic() + 0.05
        while time.monotonic() < deadline:
            with self._out_lock:
                if self._out:
                    data = bytes(self._out[:size])
                    del self._out[:size]
                    return data
            time.sleep(0.002)
        return b""

    def write(self, data: bytes) -> int:
        for line in data.decode("ascii").splitlines():
            self._command(line.split())
        return len(data)

    def reset_output_buffer(self):
        pass

    def close(self):
        self._closed = True

    # ---- helpers ----

    def _emit(self, line: str) -> None:
        with self._out_lock:
            self._out.extend((line + "\n").encode("ascii"))

    @property
    def x_um(self) -> float:
        return self.pulses * UM_PER_PULSE

    def _surface(self) -> float:
        return surface_um(self.x_um, tracking_um(self.tracking))

    def _sample(self) -> float:
        """One FES reading; also runs the idealized servo."""
        surface = self._surface()
        if self.locked:
            code = focus_code(surface + random.gauss(0, 0.02))
            if code is None:
                self.locked, self.lost = False, True
            else:
                self.focus = code
        value = fes_at(focus_um(self.focus), surface)
        if self.locked and self.servo["LOST"] > 0 and abs(value - self.servo["SET"]) > self.servo["LOST"]:
            self.locked, self.lost = False, True
        self.samples.append(value)
        return value

    def _position(self) -> str:
        return f"SX={self.x_um:.17g} T={tracking_um(self.tracking):.17g} F={focus_um(self.focus):.17g}"

    def _servo_line(self) -> str:
        s = self.servo
        state = "LOCKED" if self.locked else "LOST" if self.lost else "UNLOCKED"
        return (f"SERVO KP={s['KP']:.9g} KI={s['KI']:.9g} KD={s['KD']:.9g} SET={s['SET']:.9g} "
                f"LOST={s['LOST']:.9g} SIGN={s['SIGN']} STATE={state} RATE={SAMPLER_HZ:.9g}")

    # ---- commands ----

    def _command(self, words: list[str]) -> None:
        if not words:
            return
        name, args = words[0], dict(w.split("=", 1) for w in words[1:] if "=" in w)
        if name == "PING":
            self._emit("PONG 3")
        elif name == "STATUS":
            self._emit(f"STATUS {'BUSY' if self.busy else 'IDLE'} 0")
        elif name == "POS":
            self._emit(f"POS {self._position()}")
        elif name == "STOP":
            self._stop.set()
            self._emit("OK STOP")
        elif name == "LOCK":
            if words[1:] == ["1"]:
                if self.busy:
                    self._emit("ERR BUSY")
                    return
                self.locked, self.lost = True, False
            else:
                self.locked = False
            self._emit("OK LOCK")
        elif name == "SERVO":
            for key, value in args.items():
                self.servo[key] = int(value) if key == "SIGN" else float(value)
            self._emit(self._servo_line())
        elif name == "STREAM":
            hz = float(args.get("HZ", 0))
            self.stream_period = 1 / hz if hz > 0 else 0.0
            self._emit("OK STREAM")
        elif name == "TIMING":
            self._emit("TIMING none 0 0 0 0")
        elif name == "FETCH":
            self._fetch()
        elif name in ("MOVE_ABS", "MOVE_REL", "ADC", "SCAN", "FSWEEP"):
            if self.busy:
                self._emit("ERR BUSY")
                return
            self.busy = True
            self.progress = 0
            self._stop.clear()
            self._emit(f"OK {name}")
            self._jobs.put((name, args))
        else:
            self._emit("ERR SYNTAX")

    def _fetch(self) -> None:
        if self.image is None:
            self._emit("ERR NO_IMAGE")
            return
        image = self.image
        self._emit("BEGIN " + image["summary"])
        for i, x in enumerate(image["x"]):
            self._emit(f"SX {i} {x:.9g}")
        for j, t in enumerate(image["t"]):
            self._emit(f"T {j} {t:.9g}")
        for k, (s, f) in enumerate(zip(image["signal"], image["focus"])):
            self._emit(f"P {k} {s:.9g} {f:.9g}")
        self._emit("END")

    # ---- jobs (worker thread) ----

    def _worker(self) -> None:
        while not self._closed:
            try:
                name, args = self._jobs.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                getattr(self, "_job_" + name.lower())(args)
            finally:
                self.busy = False

    def _wait(self, seconds: float) -> bool:
        """Sleep while sampling; False if STOP arrived."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._sample()
            if self._stop.wait(0.005):
                return False
        return True

    def _job_move_abs(self, args, relative=False) -> None:
        status = 0
        targets = {}
        for key, to_code in (("T", tracking_code), ("F", focus_code)):
            if key in args:
                current = tracking_um(self.tracking) if key == "T" else focus_um(self.focus)
                code = to_code(float(args[key]) + (current if relative else 0))
                if code is None:
                    status = 3
                targets[key] = code
        if "F" in args and self.locked:
            status = 13
        if "SX" in args:
            target = float(args["SX"]) + (self.x_um if relative else 0)
            if abs(target) > 6000:
                status = 3
            targets["SX"] = round(target / UM_PER_PULSE)
        if status == 0:
            self.tracking = targets.get("T", self.tracking)
            self.focus = targets.get("F", self.focus)
            if "SX" in targets:
                speed = float(args["SPEED"]) / UM_PER_PULSE
                while self.pulses != targets["SX"]:
                    self.pulses += 1 if targets["SX"] > self.pulses else -1
                    if not self._wait(1 / speed if speed < 2000 else 0):
                        status = 8
                        break
            if status == 0 and not self._wait(0.05):
                status = 8
        name = "MOVE_REL" if relative else "MOVE_ABS"
        self._emit(f"DONE {name} {status} {self._position()}")

    def _job_move_rel(self, args) -> None:
        self._job_move_abs(args, relative=True)

    def _job_adc(self, args) -> None:
        raw = int(min(4095, max(0, self._sample())))
        self._emit(f"DONE ADC 0 {raw} {raw}")

    def _job_fsweep(self, args) -> None:
        start, end = focus_code(float(args["F0"])), focus_code(float(args["F1"]))
        speed = float(args["SPEED"])
        if self.locked:
            self._emit("DONE FSWEEP 13 0 0")
            return
        if start is None or end is None or speed <= 0:
            self._emit("DONE FSWEEP 3 0 0")
            return
        step = 1 if end >= start else -1
        dwell = abs(focus_um(1) - focus_um(0)) / speed
        self.focus = start
        points = abs(end - start) + 1
        completed = 0
        status = 0
        for i in range(points):
            self.focus = start + step * i
            self.samples = []
            if not self._wait(dwell / 4):
                status = 8
                break
            value = sum(self.samples) / len(self.samples)
            self._emit(f"W {i} {self.focus} {focus_um(self.focus):.9g} {value:.9g}")
            completed += 1
            self.progress = completed
        self._emit(f"DONE FSWEEP {status} {points} {completed}")

    def _job_scan(self, args) -> None:
        sx, sx_step = float(args["SX"]), float(args["SX_STEP"])
        t, t_step = float(args["T"]), float(args["T_STEP"])
        hz = float(args["HZ"])
        rows, columns = count(sx, sx_step), count(t, t_step)
        origin_pulses = self.pulses
        locked_scan = self.locked
        xs = [(-abs(sx) / 2 + r * sx_step) * (1 if sx >= 0 else -1) for r in range(rows)]
        ts = [-t / 2 + c * t_step for c in range(columns)]
        signal = [math.nan] * (rows * columns)
        focus = [math.nan] * (rows * columns)
        status, done = 0, 0
        point = 1 / hz / columns
        for r, x in enumerate(xs):
            self.pulses = origin_pulses + round(x / UM_PER_PULSE)
            for c, tt in enumerate(ts):
                self.tracking = tracking_code(tt) or 2048
                self.samples = []
                if not self._wait(point / 3):  # sped up 3x to keep the demo brisk
                    status = 8
                    break
                if locked_scan and self.lost:
                    status = 12
                    break
                k = r * columns + c
                signal[k] = sum(self.samples) / len(self.samples)
                focus[k] = focus_um(self.focus)
                done += 1
                self.progress = done
                self._emit(f"P {k} {signal[k]:.9g} {focus[k]:.9g}")
            if status:
                break
        if status == 0 and args.get("RETURN", "1") == "1":
            self.pulses = origin_pulses
        final = (self.pulses - origin_pulses) * UM_PER_PULSE
        summary = f"{status} {rows} {columns} {done} {final:.17g} 0"
        self.image = {"summary": summary, "x": xs, "t": ts, "signal": signal, "focus": focus}
        self._emit("DONE SCAN " + summary)

    # ---- telemetry ----

    def _telemetry(self) -> None:
        start = time.monotonic()
        while not self._closed:
            period = self.stream_period
            if not period:
                time.sleep(0.05)
                continue
            readings = [self._sample() for _ in range(25)] if not self.busy else list(self.samples[-25:])
            readings = readings or [2048.0]
            mean = sum(readings) / len(readings)
            self._emit(f"TLM MS={int((time.monotonic() - start) * 1000)} {self._position()} "
                       f"FES={mean:.6g} FES_MIN={int(min(readings))} FES_MAX={int(max(readings))} "
                       f"N={len(readings)} LOCK={int(self.locked)} LOST={int(self.lost)} OVR=0 "
                       f"STATE={'BUSY' if self.busy else 'IDLE'} PROG={self.progress}")
            time.sleep(period)
