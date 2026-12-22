# Pre-Built ZCU102 300.000 MHz Bitstream & Boot Image (`0x26122201`)

- `spikformer_zcu102_300mhz.bit` (25.28 MiB): 300.000 MHz signed-off PL bitstream (`WNS = +0.007 ns`, `WHS = +0.010 ns`, `1,346 DSP48E2`, `719 BRAM36`, `181,815 LUTs`, `255,475 FFs`, `0` severe DRCs). Supports both Gigabit Ethernet 1,024-slot ring streaming (`python run_eth.py`) and FAT32 SD-card chunked inference (`python run_sd.py`).
- `spikformer_zcu102_300mhz.hwh` (365.5 KiB): Vivado hardware handoff metadata matching the signed-off ZCU102 block design.
- `BOOT.BIN` (25.61 MiB): Standalone SD power-on boot image (`fsbl.elf` + `spikformer_zcu102_300mhz.bit` + `spikformer_sd.elf`).
- `circuit_versions.json`: Active circuit version registry read by `run_eth.py` and `run_sd.py`.
- `SHA256SUMS.txt` & `MANIFEST.json`: Cryptographic checksums and Vivado/board sign-off records.
