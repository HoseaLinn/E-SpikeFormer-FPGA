# Pre-Built ZCU102 300.000 MHz Bitstream & Boot Image (r10s, 0x26120901)

- `spikformer_300mhz_r10s_26120901.bit` (25.28 MiB): 300.000 MHz signed-off PL bitstream (`WNS = +0.010 ns`, `WHS = +0.010 ns`). Supports both Gigabit Ethernet 1024-slot ring streaming (`python run_eth.py`) and FAT32 SD-card chunked inference (`python run_sd.py`).
- `BOOT.BIN` (25.61 MiB): Standalone SD power-on boot image (`fsbl.elf` + `spikformer_300mhz_r10s_26120901.bit` + `spikformer_sd.elf`).
- `circuit_versions.json`: Active circuit version registry read by `run_eth.py` and `run_sd.py`.
- `SHA256SUMS.txt` & `MANIFEST.json`: Cryptographic checksums and Vivado/board sign-off records.
