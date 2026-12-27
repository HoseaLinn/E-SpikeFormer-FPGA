# Pre-Built ZCU102 300.000 MHz Bitstream & Boot Image (`0x26122611`)

- `spikformer_zcu102_300mhz.bit` (25.28 MiB): Signed 300.000 MHz dual-HP (`HP0 + HP1`) PL bitstream (`WNS = +0.062 ns`, `WHS = +0.003 ns`, `1,442 DSP48E2`, `172,807 LUTs`, `235,501 FFs`, `689 BRAM36`, `0` severe DRCs). Supports both 1GbE ring streaming (`python run_eth.py`) and FAT32 SD-card inference (`python run_sd.py`).
- `spikformer_zcu102_300mhz.xsa` & `spikformer_zcu102_300mhz.hwh`: Vivado `2025.1` hardware platform archive and handoff metadata.
- `BOOT.BIN` (25.61 MiB): Standalone SD power-on boot image (`fsbl.elf` + `spikformer_zcu102_300mhz.bit` + `spikformer_sd.elf`).
- `circuit_versions.json`, `SHA256SUMS.txt`, `MANIFEST.json`: Version registry, checksums, and sign-off summary.
