"""Python client defaults; restart Python after editing.

Firmware settings (calibration, limits, timing) are in ../src/microscope_config.h.
Command-line options and API arguments override these.
"""
from pathlib import Path

SERIAL_PORT = None  # None asks at startup; or e.g. "/dev/ttyACM0" / "COM3"
SERIAL_PORT = "/dev/ttyACM1"

TIMEOUT_S = 300.0   # longest wait for one command (a large scan can take minutes)
REPLY_TIMEOUT_S = 3.0  # wait for replies that should be immediate (PING, POS, OK ...)

# Scratch output, ignored by git. Copy keepers to pictures/finals/.
DATA_DIR = Path(__file__).resolve().parent / "data"
SCAN_CSV = DATA_DIR / "scan.csv"
FOCUS_SWEEP_PLOT = DATA_DIR / "focus_sweep.png"
PLOT_DPI = 200
MAX_FETCH_POINTS = 1_000_000

SCAN_ORIGIN = "CENTER"
SCAN_SAMPLES_PER_POINT = 1

# Focus sweep. Keep inside the firmware's focus calibration range (the client
# can't read it). The settle time is a trial value, not a measured one.
FOCUS_SWEEP_START_UM = 0.0
FOCUS_SWEEP_END_UM = -1000.0
FOCUS_SWEEP_POINTS = 101
FOCUS_SWEEP_SETTLE_S = 0.1
