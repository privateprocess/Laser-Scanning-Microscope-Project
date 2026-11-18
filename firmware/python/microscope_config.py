"""Python client defaults. Restart the script/IDLE shell after editing.

Hardware settings live in ../src/microscope_config.h and require rebuilding and
flashing. This file does not change firmware calibration or motion limits.
Explicit command-line options/API arguments override these client defaults.
"""
from pathlib import Path

# None prompts for a port in interactive mode; alternatively set '/dev/ttyACM0'.
SERIAL_PORT = None
TIMEOUT_S = 300.0

# Output paths are independent of IDLE's/terminal's working directory.
DATA_DIR = Path(__file__).resolve().parent / "data"
SCAN_CSV = DATA_DIR / "scan.csv"
Z_SWEEP_PLOT = DATA_DIR / "z_sweep.png"
PLOT_DPI = 200
MAX_FETCH_POINTS = 1_000_000

SCAN_ORIGIN = "CENTER"
SCAN_SAMPLES_PER_POINT = 1

# The protocol cannot query Z calibration. Keep these within the firmware's
# calibrated range when changing actuators. Settling here is the Python Z sweep
# pause only; it does not change the firmware's raster/MOVE settling times.
Z_SWEEP_START_UM = 0.0
Z_SWEEP_END_UM = -1000.0
Z_SWEEP_POINTS = 101
Z_SWEEP_SETTLE_S = 0.1
