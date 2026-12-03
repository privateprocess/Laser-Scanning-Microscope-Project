#!/usr/bin/env python3
"""Local web UI for the microscope: python3 webui/server.py, then open the printed URL.

One device thread owns the serial connection and runs actions in order.
While idle it handles telemetry. The browser gets live data (telemetry,
scan pixels, sweep points, log lines) over Server-Sent Events from /events
and sends actions as JSON to POST /api/<action>. STOP skips the queue.
Standard library only (plus the client's pyserial, numpy and matplotlib).
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time
import traceback
from urllib.parse import unquote, urlparse

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import microscope  # noqa: E402
from microscope import (DisconnectedError, FocusCalibration, Microscope, ProtocolError,  # noqa: E402
                        Status, analyze_s_curve)
import microscope_config as settings  # noqa: E402

STATIC_DIR = Path(__file__).resolve().parent / "static"
LONG_ACTIONS = {"scan", "sweep"}  # answered at once; results arrive as events
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8", ".png": "image/png", ".csv": "text/csv",
                 ".json": "application/json", ".npz": "application/octet-stream"}


def clean(value):
    """JSON-safe copy: NaN/Inf become null (browsers reject NaN in JSON)."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, Status):
        return value.name
    return value


def grid_count(extent: float, step: float) -> int:
    """Points along one scan axis, as the firmware counts them."""
    intervals = abs(extent) / step
    nearest = round(intervals)
    whole = nearest if abs(intervals - nearest) <= 1e-9 * max(1.0, intervals) else math.floor(intervals)
    return int(whole) + 1


class Hub:
    """Fan-out of events to every connected browser."""

    def __init__(self):
        self._clients: list[queue.Queue] = []
        self._lock = threading.Lock()

    def subscribe(self) -> queue.Queue:
        client = queue.Queue(maxsize=5000)
        with self._lock:
            self._clients.append(client)
        return client

    def unsubscribe(self, client: queue.Queue) -> None:
        with self._lock:
            if client in self._clients:
                self._clients.remove(client)

    def publish(self, event: str, data) -> None:
        message = f"event: {event}\ndata: {json.dumps(clean(data))}\n\n"
        with self._lock:
            clients = list(self._clients)
        for client in clients:
            try:
                client.put_nowait(message)
            except queue.Full:
                pass  # a stalled browser misses events rather than blocking the device


class Device:
    """Owns the Microscope; runs actions on its own thread."""

    def __init__(self, hub: Hub):
        self.hub = hub
        self.scope: Microscope | None = None
        self.port: str | None = None
        self.busy: str | None = None  # name of the running action
        self.servo: dict | None = None
        self.calibration: FocusCalibration | None = microscope.saved_calibration()
        self.suggested: dict | None = None
        self.sweep: dict | None = None
        self.last_scan: dict | None = None
        self._actions: queue.Queue = queue.Queue()
        self._thread = threading.Thread(target=self._run, name="device", daemon=True)
        self._thread.start()

    # ---- Called from HTTP threads ----

    def submit(self, action: str, params: dict, wait: bool = True, timeout: float = 600):
        if action == "stop":
            return self.stop()
        done = threading.Event()
        box = {}
        self._actions.put((action, params, done, box))
        if not wait:
            return {"queued": True}
        if not done.wait(timeout):
            raise TimeoutError(f"{action} did not finish in {timeout} s")
        if "error" in box:
            raise box["error"]
        return box.get("result")

    def stop(self):
        if self.scope is None:
            return {"stopped": False}
        try:
            self.scope.stop()  # write only: safe while the device thread waits
        except DisconnectedError as error:
            self.log(str(error))
        self.log("STOP sent")
        return {"stopped": True}

    def state(self) -> dict:
        return {"connected": self.scope is not None, "port": self.port, "busy": self.busy,
                "servo": self.servo,
                "calibration": self.calibration.to_dict() if self.calibration else None,
                "suggested": self.suggested, "sweep": self.sweep, "last_scan": self.last_scan,
                "default_port": settings.SERIAL_PORT}

    # ---- Device thread ----

    def log(self, text: str) -> None:
        self.hub.publish("log", {"time": time.strftime("%H:%M:%S"), "text": text})

    def _publish_state(self) -> None:
        self.hub.publish("state", self.state())

    def _run(self) -> None:
        while True:
            try:
                action, params, done, box = self._actions.get(timeout=0.05)
            except queue.Empty:
                self._idle()
                continue
            self.busy = action
            self._publish_state()
            try:
                box["result"] = getattr(self, f"_do_{action}")(**params)
            except DisconnectedError as error:
                box["error"] = error
                self.hub.publish("action_failed", {"action": action, "error": str(error)})
                self._drop(str(error))
            except Exception as error:  # reported to the browser, never kills the thread
                box["error"] = error
                self.hub.publish("action_failed", {"action": action, "error": str(error)})
                self.log(f"{action} failed: {error}")
                if not isinstance(error, (ProtocolError, ValueError, TimeoutError)):
                    traceback.print_exc()
            finally:
                self.busy = None
                done.set()
                self._publish_state()

    def _idle(self) -> None:
        if self.scope is None:
            return
        try:
            self.scope.pump(0.05)
        except DisconnectedError as error:
            self._drop(str(error))
        except ProtocolError as error:
            self.log(f"Protocol error: {error}")

    def _drop(self, reason: str) -> None:
        if self.scope is not None:
            try:
                self.scope.close()
            except OSError:
                pass
        self.scope = None
        self.log(f"Disconnected: {reason}")
        self._publish_state()

    def _need_scope(self) -> Microscope:
        if self.scope is None:
            raise ValueError("Not connected")
        return self.scope

    # ---- Actions (device thread only) ----

    def _do_connect(self, port: str | None = None) -> dict:
        port = port or settings.SERIAL_PORT
        if not port:
            raise ValueError("No serial port given")
        if self.scope is not None:
            self._drop("reconnecting")
        if port == "SIM":
            from simulator import SimulatedSerial
            scope = Microscope(transport=SimulatedSerial())
        else:
            scope = Microscope(port)
        try:
            scope.ping()
        except Exception:
            scope.close()
            raise
        scope.on_telemetry = lambda t: self.hub.publish("telemetry", asdict(t))
        scope.on_pixel = lambda k, s, f: self.hub.publish("pixel", [k, s, f])
        scope.on_sweep_point = lambda i, c, u, fes: self.hub.publish("sweep_point", [i, c, u, fes])
        scope.on_unsolicited = lambda line: self.log(f"< {line}")
        self.scope, self.port = scope, port
        saved = settings.local_settings().get("servo")
        self.servo = asdict(scope.servo(**saved) if saved else scope.servo())
        scope.stream(settings.STREAM_HZ)
        self.log(f"Connected to {port}" + (" (saved servo settings applied)" if saved else ""))
        return {"port": port}

    def _do_disconnect(self) -> dict:
        if self.scope is not None:
            try:
                self.scope.stream(0)
            except (ProtocolError, TimeoutError, DisconnectedError):
                pass
            self._drop("by request")
        return {}

    def _do_move(self, mode: str = "rel", sx=None, t=None, f=None, speed=None) -> dict:
        scope = self._need_scope()
        move = scope.move_abs if mode == "abs" else scope.move_rel
        status, position = move(sx=sx, t=t, f=f, speed=speed if sx is not None else None)
        if status != Status.COMPLETED:
            self.log(f"Move: {status.name}")
        return {"status": status.name, "position": asdict(position)}

    def _do_lock(self, on: bool = True) -> dict:
        scope = self._need_scope()
        scope.lock() if on else scope.unlock()
        self.servo = asdict(scope.servo())
        self.log("Focus locked" if on else "Focus unlocked")
        return self.servo

    def _do_focus_and_lock(self) -> dict:
        """Move focus to the calibrated zero crossing, then lock."""
        scope = self._need_scope()
        if self.calibration is None:
            raise ValueError("Run a focus sweep first")
        status, _ = scope.move_abs(f=self.calibration.zero_um)
        if status != Status.COMPLETED:
            raise ValueError(f"Move to focus failed: {status.name}")
        return self._do_lock(True)

    def _do_servo(self, **changes) -> dict:
        scope = self._need_scope()
        changes = {k: (int(v) if k == "sign" else float(v)) for k, v in changes.items()
                   if v is not None and v != ""}
        self.servo = asdict(scope.servo(**changes))
        return self.servo

    def _do_sweep(self, start: float, end: float, speed: float) -> dict:
        scope = self._need_scope()
        self.hub.publish("sweep_started", {"start": start, "end": end, "speed": speed})
        sweep = scope.focus_sweep(start_um=float(start), end_um=float(end), speed_um_s=float(speed))
        self.sweep = {"status": sweep.status.name, "codes": sweep.codes,
                      "focus_um": sweep.focus_um, "fes": sweep.fes}
        result = {"sweep": self.sweep, "calibration": None, "suggested": None, "error": None}
        try:
            calibration = analyze_s_curve(sweep)
            self.calibration = calibration
            self.suggested = calibration.suggested_gains(sampler_hz=(self.servo or {}).get("rate_hz", 5000))
            result.update(calibration=calibration.to_dict(), suggested=self.suggested)
            self.log(f"S-curve: zero at {calibration.zero_um:.2f} µm, "
                     f"slope {calibration.slope_counts_per_um:.1f} counts/µm, "
                     f"capture {calibration.capture_um:.1f} µm")
        except ValueError as error:
            result["error"] = str(error)
            self.log(f"Sweep: {error}")
        self._last_sweep = sweep
        self.hub.publish("sweep_done", result)
        return result

    def _do_save_sweep(self) -> dict:
        sweep = getattr(self, "_last_sweep", None)
        if sweep is None:
            raise ValueError("No sweep to save")
        folder = settings.DATA_DIR / "sweeps" / datetime.now().strftime("%Y%m%d-%H%M%S")
        sweep.save_csv(folder / "sweep.csv")
        sweep.save_plot(folder / "sweep.png", calibration=self.calibration)
        self.log(f"Saved sweep to {folder}")
        return {"folder": str(folder)}

    def _do_save_calibration(self) -> dict:
        """Keep the S-curve and the current servo settings in local/settings.json."""
        updates = {}
        if self.calibration is not None:
            updates["focus_calibration"] = self.calibration.to_dict()
        if self.servo is not None:
            updates["servo"] = {key: self.servo[key] for key in
                                ("kp", "ki", "kd", "setpoint", "lost", "sign")}
        settings.save_local_settings(updates)
        self.log(f"Saved {', '.join(updates)} to {settings.LOCAL_SETTINGS}")
        return updates

    def _do_scan(self, sx_extent: float, sx_step: float, t_extent: float, t_step: float,
                 hz: float, speed: float, origin: str = "CENTER", return_to_origin: bool = True,
                 note: str = "") -> dict:
        scope = self._need_scope()
        params = {"sx_extent_um": float(sx_extent), "sx_step_um": float(sx_step),
                  "t_extent_um": float(t_extent), "t_step_um": float(t_step),
                  "sweep_hz": float(hz), "speed_um_s": float(speed), "origin": origin,
                  "return_to_origin": bool(return_to_origin)}
        rows = grid_count(params["sx_extent_um"], params["sx_step_um"])
        columns = grid_count(params["t_extent_um"], params["t_step_um"])
        start_position = asdict(scope.position())
        self.servo = asdict(scope.servo())
        locked = self.servo["state"] == "LOCKED"
        self.hub.publish("scan_started", {"rows": rows, "columns": columns, "params": params,
                                          "locked": locked})
        # Allow for the scan's own duration: rows at `hz`, plus flyback and moves.
        scope.timeout = max(settings.TIMEOUT_S, 3 * rows / params["sweep_hz"] + 60)
        try:
            scope.start_scan(**params)
            info = scope.wait_scan()
        finally:
            scope.timeout = settings.TIMEOUT_S
        self.log(f"Scan {info.status.name}: {info.samples_acquired}/{info.rows * info.columns} pixels")
        result = {"info": asdict(info)}
        if info.samples_acquired:
            image = scope.fetch()
            folder = settings.SCANS_DIR / datetime.now().strftime("%Y%m%d-%H%M%S")
            metadata = {"parameters": params, "note": note, "locked": locked,
                        "start_position": start_position, "servo": self.servo,
                        "time": datetime.now().isoformat(timespec="seconds")}
            image.save_all(folder, calibration=self.calibration, metadata=metadata)
            result.update(folder=folder.name, stage_x_um=image.stage_x_um,
                          tracking_um=image.tracking_um, signal=image.signal,
                          focus_um=image.focus_um, height_um=image.height_um(self.calibration))
            self.log(f"Saved scan to {folder}")
        self.last_scan = {"folder": result.get("folder"), "status": info.status.name}
        self.hub.publish("scan_done", result)
        return result

    def _do_raw(self, command: str) -> dict:
        lines = self._need_scope().raw(command.strip())
        self.log(f"> {command.strip()}")
        for line in lines:
            self.log(f"< {line}")
        return {"lines": lines}


def inside(root: Path, relative: str) -> Path | None:
    """Resolve a URL path under root; None if it would escape root."""
    relative = unquote(relative)
    if "\0" in relative:
        return None
    target = (root / relative).resolve()
    return target if target.is_relative_to(root.resolve()) else None


def load_scan(folder: str) -> dict | None:
    """A saved scan's arrays and metadata, for viewing in the browser."""
    import numpy as np
    path = inside(settings.SCANS_DIR, folder)
    if path is None or not (path / "scan.npz").is_file():
        return None
    try:
        meta = json.loads((path / "metadata.json").read_text())
    except (OSError, ValueError):
        meta = {}
    with np.load(path / "scan.npz") as data:
        return {"folder": path.name, "rows": len(data["stage_x_um"]),
                "columns": len(data["tracking_um"]), "stage_x_um": data["stage_x_um"].tolist(),
                "tracking_um": data["tracking_um"].tolist(), "signal": data["signal"].tolist(),
                "focus_um": data["focus_um"].tolist(), "params": meta.get("parameters"),
                "locked": meta.get("locked"), "status": meta.get("info", {}).get("status")}


def list_ports() -> list[dict]:
    try:
        from serial.tools import list_ports as tools
    except ImportError:
        return []
    return [{"device": p.device, "description": p.description} for p in tools.comports()]


def list_scans(limit: int = 30) -> list[dict]:
    if not settings.SCANS_DIR.is_dir():
        return []
    folders = sorted((p for p in settings.SCANS_DIR.iterdir() if p.is_dir()), reverse=True)[:limit]
    result = []
    for folder in folders:
        try:
            meta = json.loads((folder / "metadata.json").read_text())
        except (OSError, ValueError):
            meta = {}
        result.append({"folder": folder.name, "status": meta.get("info", {}).get("status"),
                       "locked": meta.get("locked"), "note": meta.get("note", ""),
                       "parameters": meta.get("parameters")})
    return result


def make_handler(device: Device, hub: Hub):
    class Handler(BaseHTTPRequestHandler):
        server_version = "MicroscopeUI/1"

        def log_message(self, format, *args):  # keep the terminal quiet
            pass

        def _send(self, code: int, body: bytes, content_type: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code: int, data) -> None:
            self._send(code, json.dumps(clean(data)).encode(), "application/json")

        def _file(self, path: Path | None) -> None:
            try:
                if path is None:
                    raise FileNotFoundError
                body = path.read_bytes()
            except OSError:
                self._json(404, {"error": "not found"})
                return
            self._send(200, body, CONTENT_TYPES.get(path.suffix, "application/octet-stream"))

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                self._file(STATIC_DIR / "index.html")
            elif path.startswith("/static/"):
                self._file(inside(STATIC_DIR, path[len("/static/"):]))
            elif path.startswith("/scans/"):
                self._file(inside(settings.SCANS_DIR, path[len("/scans/"):]))
            elif path.startswith("/api/scan/"):
                scan = load_scan(path[len("/api/scan/"):])
                self._json(200 if scan else 404, scan or {"error": "no such scan"})
            elif path == "/api/state":
                self._json(200, device.state())
            elif path == "/api/ports":
                self._json(200, list_ports())
            elif path == "/api/scans":
                self._json(200, list_scans())
            elif path == "/events":
                self._events()
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            path = urlparse(self.path).path
            if not path.startswith("/api/"):
                self._json(404, {"error": "not found"})
                return
            action = path[len("/api/"):]
            if action != "stop" and not hasattr(Device, f"_do_{action}"):
                self._json(404, {"error": f"unknown action {action}"})
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                params = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(params, dict):
                    raise ValueError("Send a JSON object")
                if device.busy in LONG_ACTIONS and action != "stop":
                    raise ValueError(f"Busy ({device.busy}); press STOP first")
                result = device.submit(action, params, wait=action not in LONG_ACTIONS)
                self._json(200, {"ok": True, "result": result})
            except (ValueError, TypeError, ProtocolError, TimeoutError, DisconnectedError,
                    OSError) as error:
                self._json(400, {"ok": False, "error": str(error)})

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            client = hub.subscribe()
            try:
                self.wfile.write(f"event: state\ndata: {json.dumps(clean(device.state()))}\n\n".encode())
                self.wfile.flush()
                while True:
                    try:
                        message = client.get(timeout=15)
                    except queue.Empty:
                        message = ": keep-alive\n\n"
                    self.wfile.write(message.encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                hub.unsubscribe(client)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=settings.WEBUI_PORT, help="HTTP port")
    parser.add_argument("--serial", default=settings.SERIAL_PORT,
                        help="serial port to connect at startup (default: from settings)")
    parser.add_argument("--simulate", action="store_true",
                        help="use a simulated microscope (also: connect to port SIM)")
    args = parser.parse_args()
    if args.simulate:
        args.serial = "SIM"
    hub = Hub()
    device = Device(hub)
    if args.serial:
        device.submit("connect", {"port": args.serial}, wait=False)
    # Local only: the UI can move hardware, so it must not be reachable from the network.
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(device, hub))
    server.daemon_threads = True
    print(f"Microscope UI on http://127.0.0.1:{args.port}  (Ctrl-C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        device.stop()
        server.server_close()


if __name__ == "__main__":
    main()
