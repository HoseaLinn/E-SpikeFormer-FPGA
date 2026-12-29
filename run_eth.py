#!/usr/bin/env python3
"""One-command launcher for ZCU102 300.000 MHz (BUILD_ID=0x26122811) Gigabit Ethernet image-streaming inference.

Usage examples:
  python run_eth.py --images 10 --skip-power     # Zero-dataset 10-image smoke test (uses built-in weights/campaign10.bin)
  python run_eth.py                              # Full 50,000-image zero-bubble Ethernet streaming + INA226 PL7 power report
  python run_eth.py --images 5000 --skip-power   # Quick 5,000-image subset verification over Gigabit Ethernet
  python run_eth.py --dataset-dir <chunks_path>  # Specify custom packed ImageNet-1K chunks directory (or set SPIKFORMER_DATASET_DIR)
  python run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10  # Pin explicit host/board IPv4 (recommended on Linux / multi-NIC)
"""

import sys
from pathlib import Path

sys.dont_write_bytecode = True

BOARD_DIR = Path(__file__).resolve().parent / "scripts/zcu102/round_flow/board"
sys.path.insert(0, str(BOARD_DIR))

if not any(a in sys.argv[1:] for a in ("--best", "--version", "--bit", "--latest")):
    sys.argv.insert(1, "--best")
if not any(a in sys.argv[1:] for a in ("--eth", "--sd", "--transport")):
    sys.argv.append("--eth")

from deploy_and_run_r6_full50k import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
