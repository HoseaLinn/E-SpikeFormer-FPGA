#!/usr/bin/env python3
"""One-command launcher for ZCU102 300.000 MHz (BUILD_ID=0x26122811) SD-card image-storage inference.

Usage examples:
  python run_sd.py                               # Full 50,000-image (5,000 x 10) SD-card inference + INA226 PL7 power report
  python run_sd.py --images 5000 --skip-power    # Quick 5,000-image (500 x 10) subset verification from SD card
  python run_sd.py --out-dir <report_dir>        # Write JSON/TXT reports and prediction binaries to a custom directory
"""

import sys
from pathlib import Path

sys.dont_write_bytecode = True

BOARD_DIR = Path(__file__).resolve().parent / "scripts/zcu102/round_flow/board"
sys.path.insert(0, str(BOARD_DIR))

if not any(a in sys.argv[1:] for a in ("--best", "--version", "--bit", "--latest")):
    sys.argv.insert(1, "--best")
if not any(a in sys.argv[1:] for a in ("--eth", "--sd", "--transport")):
    sys.argv.append("--sd")

from deploy_and_run_r6_full50k import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
