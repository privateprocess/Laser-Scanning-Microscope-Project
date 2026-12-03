"""Tests of the web UI server against the simulated microscope (no hardware, no browser)."""
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parent / "webui"))
import microscope_config as settings  # noqa: E402
import server  # noqa: E402


class WebUiTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        root = Path(self.directory.name)
        self.patches = [patch.object(settings, "DATA_DIR", root),
                        patch.object(settings, "SCANS_DIR", root / "scans"),
                        patch.object(settings, "LOCAL_DIR", root / "local"),
                        patch.object(settings, "LOCAL_SETTINGS", root / "local" / "settings.json"),
                        patch.object(settings, "STREAM_HZ", 20)]
        for p in self.patches:
            p.start()
        self.hub = server.Hub()
        self.device = server.Device(self.hub)
        self.http = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(self.device, self.hub))
        self.http.daemon_threads = True
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.http.server_address[1]}"
        self.events = []
        threading.Thread(target=self._listen, daemon=True).start()
        time.sleep(0.2)

    def tearDown(self):
        self.device.submit("disconnect", {})
        self.http.shutdown()
        self.http.server_close()
        for p in self.patches:
            p.stop()
        self.directory.cleanup()

    def _listen(self):
        try:
            with urllib.request.urlopen(self.base + "/events", timeout=60) as response:
                name = None
                for raw in response:
                    line = raw.decode().rstrip("\n")
                    if line.startswith("event: "):
                        name = line[7:]
                    elif line.startswith("data: "):
                        self.events.append((name, json.loads(line[6:])))
        except OSError:
            pass

    def post(self, action, params=None):
        request = urllib.request.Request(self.base + "/api/" + action,
                                         data=json.dumps(params or {}).encode(),
                                         headers={"Content-Type": "application/json"})
        try:
            return json.loads(urllib.request.urlopen(request, timeout=60).read())
        except urllib.error.HTTPError as error:
            return json.loads(error.read())

    def get(self, path):
        return json.loads(urllib.request.urlopen(self.base + path, timeout=10).read())

    def wait_for(self, event, timeout=20):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for name, data in self.events:
                if name == event:
                    return data
            time.sleep(0.05)
        self.fail(f"no {event} event")

    def test_session(self):
        self.assertFalse(self.get("/api/state")["connected"])
        self.assertIn("Not connected", self.post("move", {"mode": "rel", "t": 1})["error"])
        self.assertTrue(self.post("connect", {"port": "SIM"})["ok"])
        self.assertTrue(self.get("/api/state")["connected"])

        moved = self.post("move", {"mode": "abs", "f": -470})
        self.assertEqual(moved["result"]["status"], "COMPLETED")
        self.assertAlmostEqual(moved["result"]["position"]["focus_um"], -470, delta=0.2)

        # Sweep through focus; the S-curve is found and gains suggested.
        self.assertEqual(self.post("sweep", {"start": -465, "end": -495, "speed": 300})["result"],
                         {"queued": True})
        done = self.wait_for("sweep_done")
        self.assertIsNone(done["error"])
        self.assertAlmostEqual(done["calibration"]["zero_um"], -480, delta=1)
        self.assertTrue(any(name == "sweep_point" for name, _ in self.events))
        servo = self.post("servo", done["suggested"])["result"]
        self.assertEqual(servo["sign"], done["suggested"]["sign"])
        self.assertEqual(self.post("focus_and_lock")["result"]["state"], "LOCKED")
        self.assertEqual(self.post("move", {"mode": "rel", "f": 1})["result"]["status"], "FOCUS_LOCKED")

        # A small locked scan streams pixels and is saved.
        self.assertTrue(self.post("scan", {"sx_extent": 4, "sx_step": 2, "t_extent": 4, "t_step": 2,
                                           "hz": 3, "speed": 300, "note": "test"})["ok"])
        started = self.wait_for("scan_started")
        self.assertEqual((started["rows"], started["columns"], started["locked"]), (3, 3, True))
        self.assertIn("Busy", self.post("scan", {"sx_extent": 0, "sx_step": 1, "t_extent": 0,
                                                 "t_step": 1, "hz": 1, "speed": 1})["error"])
        result = self.wait_for("scan_done")
        self.assertEqual(result["info"]["status"], "COMPLETED")
        self.assertEqual(sum(1 for name, _ in self.events if name == "pixel"), 9)
        self.assertEqual(len(result["height_um"]), 3)
        folder = Path(settings.SCANS_DIR) / result["folder"]
        self.assertTrue((folder / "height.png").is_file())
        metadata = json.loads((folder / "metadata.json").read_text())
        self.assertEqual((metadata["note"], metadata["locked"]), ("test", True))
        self.assertIsNotNone(metadata["calibration"])

        saved = self.get("/api/scan/" + result["folder"])
        self.assertEqual((saved["rows"], saved["columns"], saved["locked"]), (3, 3, True))
        self.assertEqual(self.get("/api/scans")[0]["folder"], result["folder"])
        png = urllib.request.urlopen(f"{self.base}/scans/{result['folder']}/signal.png").read()
        self.assertTrue(png.startswith(b"\x89PNG"))

        # Calibration and servo settings persist locally; telemetry flows.
        self.post("save_calibration")
        local = settings.local_settings()
        self.assertIn("focus_calibration", local)
        self.assertEqual(local["servo"]["sign"], done["suggested"]["sign"])
        self.assertTrue(self.post("save_sweep")["ok"])
        self.assertIn("SERVO", self.post("raw", {"command": "SERVO"})["result"]["lines"][0])
        time.sleep(0.3)
        self.assertTrue(any(name == "telemetry" for name, _ in self.events))
        self.assertTrue(self.post("lock", {"on": False})["ok"])

    def test_bad_requests(self):
        self.assertEqual(self.post("format_disk")["error"], "unknown action format_disk")
        request = urllib.request.Request(self.base + "/api/move", data=b"[1, 2]")
        with self.assertRaises(urllib.error.HTTPError) as caught:
            urllib.request.urlopen(request)
        self.assertEqual(caught.exception.code, 400)
        caught.exception.close()
        for path in ("/scans/..%2f..%2fmicroscope.py", "/scans/%00", "/static/../server.py",
                     "/api/scan/..%2fsecret"):
            with self.assertRaises(urllib.error.HTTPError) as caught:
                urllib.request.urlopen(self.base + path)
            self.assertEqual(caught.exception.code, 404)
            caught.exception.close()
        self.assertEqual(self.post("stop")["result"], {"stopped": False})

    def test_clean_replaces_non_finite_numbers(self):
        self.assertEqual(server.clean({"a": [float("nan"), 1.5, float("inf")]}),
                         {"a": [None, 1.5, None]})
        self.assertEqual([server.grid_count(*a) for a in ((1.25, 0.625), (-4, 2), (0, 1), (23, 10))],
                         [3, 3, 1, 3])


if __name__ == "__main__":
    unittest.main()
