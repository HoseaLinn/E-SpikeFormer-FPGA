# Pre-Built ZCU102 300.000 MHz Bitstream, Checkpoint & Boot Image (`0x26122811`)

- `spikformer_zcu102_300mhz.bit` (25.28 MiB): Signed 300.000 MHz dual-HP (`HP0 + 128-bit HP1`) PL bitstream with runtime-loadable W10A3 weight tables (`WNS = +0.010 ns`, `WHS = +0.010 ns`, `WPWS = +0.167 ns`, `1,441 DSP48E2`, `172,924 LUTs`, `237,062 FFs`, `709 BRAM` [`543 RAMB36 + 332 RAMB18`], `33,568 CLBs`, `0` severe DRCs). Supports 1GbE ring streaming (`python run_eth.py`), SD-card inference (`python run_sd.py`), runtime weight hot-swap (`load_weights.tcl`), and single-bitstream 8-mode ablation (`run_8mode_ablation_board.py`).
- `spikformer_zcu102_300mhz_post_route.dcp` (180.82 MiB, tracked via Git LFS): Signed Vivado `2025.1` post-route design checkpoint (`git lfs pull` to download) for independent timing, utilization, DRC, and power inspection.
- `spikformer_zcu102_300mhz.xsa` & `spikformer_zcu102_300mhz.hwh`: Vivado `2025.1` hardware platform archive and handoff metadata.
- `BOOT.BIN` (25.61 MiB): ZCU102 SD boot image (`fsbl.elf` + `spikformer_zcu102_300mhz.bit` + `spikformer_sd.elf`).
- `circuit_versions.json`, `SHA256SUMS.txt`, `MANIFEST.json`: Version registry, checksums, and sign-off summary.
