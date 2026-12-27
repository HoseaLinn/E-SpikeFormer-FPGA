# Pre-Built ZCU102 300.000 MHz Bitstream, Checkpoint & Boot Image (`0x26122721`)

- `spikformer_zcu102_300mhz.bit` (25.28 MiB): Signed 300.000 MHz dual-HP (`HP0 + 128-bit HP1`) PL bitstream (`WNS = +0.004 ns`, `WHS = +0.010 ns`, `WPWS = +0.167 ns`, `1,442 DSP48E2`, `168,790 LUTs`, `232,251 FFs`, `660.5 BRAM` [`519 RAMB36 + 283 RAMB18`], `33,409 CLBs`, `0` severe DRCs). Supports 1GbE ring streaming (`python run_eth.py`), SD-card inference (`python run_sd.py`), and single-bitstream 8-mode ablation (`run_8mode_ablation_board.py`).
- `spikformer_zcu102_300mhz_post_route.dcp` (177.22 MiB, tracked via Git LFS): Signed Vivado `2025.1` post-route design checkpoint (`git lfs pull` to download) for independent timing, utilization, DRC, and power inspection.
- `spikformer_zcu102_300mhz.xsa` & `spikformer_zcu102_300mhz.hwh`: Vivado `2025.1` hardware platform archive and handoff metadata.
- `BOOT.BIN` (25.61 MiB): ZCU102 SD boot image (`fsbl.elf` + `spikformer_zcu102_300mhz.bit` + `spikformer_sd.elf`).
- `circuit_versions.json`, `SHA256SUMS.txt`, `MANIFEST.json`: Version registry, checksums, and sign-off summary.
