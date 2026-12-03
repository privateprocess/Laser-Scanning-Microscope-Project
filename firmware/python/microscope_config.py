"""Python client defaults; restart Python after editing.

Firmware settings (calibration, limits, timing) are in ../src/microscope_config.h.
Command-line options and API arguments override these.

Machine-specific values (serial port, servo gains, focus calibration) go in
local/settings.json, which git ignores. Its upper-case keys override the
constants below, e.g. {"SERIAL_PORT": "/dev/serial/by-id/usb-Raspberry_Pi_Pico_..."}.
Other keys are read through local_settings() / saved with save_local_settings().
"""
import json
from pathlib import Path

SERIAL_PORT = None  # None asks at startup; set it in local/settings.json

TIMEOUT_S = 300.0   # longest wait for one command (a large scan can take minutes)
REPLY_TIMEOUT_S = 3.0  # wait for replies that should be immediate (PING, POS, OK ...)

# Scratch output, ignored by git. Copy keepers to pictures/finals/.
DATA_DIR = Path(__file__).resolve().parent / "data"
SCAN_CSV = DATA_DIR / "scan.csv"
FOCUS_SWEEP_PLOT = DATA_DIR / "focus_sweep.png"
PLOT_DPI = 200
MAX_FETCH_POINTS = 1_000_000

SCAN_ORIGIN = "CENTER"
SCANS_DIR = DATA_DIR / "scans"  # the web UI saves one folder per scan here

# Focus sweep (FSWEEP). Keep inside the firmware's focus calibration range (the
# client can't read it). At most about 460 µm/s with the firmware's current
# settings (each 0.244 µm code step must last ~520 µs).
FOCUS_SWEEP_START_UM = 0.0
FOCUS_SWEEP_END_UM = -1000.0
FOCUS_SWEEP_SPEED_UM_S = 100.0

# Web UI
WEBUI_PORT = 8000
STREAM_HZ = 20  # telemetry lines per second

# ---- Local overrides (gitignored) ----------------------------------------
LOCAL_DIR = Path(__file__).resolve().parent / "local"
LOCAL_SETTINGS = LOCAL_DIR / "settings.json"


def local_settings() -> dict:
    """Contents of local/settings.json, or {} if it doesn't exist."""
    try:
        with open(LOCAL_SETTINGS, encoding="utf-8") as file:
            data = json.load(file)
    except FileNotFoundError:
        return {}
    if not isinstance(data, dict):
        raise ValueError(f"{LOCAL_SETTINGS} must hold a JSON object")
    return data


def save_local_settings(updates: dict) -> None:
    """Merge `updates` into local/settings.json (takes effect for overrides on restart)."""
    data = local_settings()
    data.update(updates)
    LOCAL_DIR.mkdir(parents=True, exist_ok=True)
    temporary = LOCAL_SETTINGS.with_suffix(".tmp")
    with open(temporary, "w", encoding="utf-8") as file:
        json.dump(data, file, indent=2, sort_keys=True)
        file.write("\n")
    temporary.replace(LOCAL_SETTINGS)


globals().update({key: value for key, value in local_settings().items() if key.isupper()})
