# Production SystemVerilog / Verilog RTL (`r10s`, `300.000 MHz`, `BUILD_ID = 0x26120901`)

This directory contains all `75` synthesizable hardware modules (74 `.sv` + `v5_p24_production_bd_wrapper.v`) and the production filelist `v5_p24_spikformer_production.f` corresponding directly to [`../bitstream/spikformer_300mhz_r10s_26120901.bit`](../bitstream/spikformer_300mhz_r10s_26120901.bit).

| Metric | Signed-Off Value |
| ------ | ---------------- |
| Target Device / Board | `xczu9eg-ffvb1156-2-e` / Xilinx ZCU102 |
| PL Core Clock | `300.000 MHz` (`3.333 ns`, `0.200 ns` input jitter) |
| Post-Route Setup (`WNS` / `TNS`) | **`+0.010 ns` / `0.000 ns`** (`0` failing across `841,546` endpoints) |
| Post-Route Hold (`WHS` / `THS`) | **`+0.010 ns` / `0.000 ns`** (`0` failing across `841,546` endpoints) |
| Severe DRCs | `0` |
| Dual-Mode Image Transport | Gigabit Ethernet `1,024`-slot DDR4 ring (`run_eth.py`) & FAT32 SD chunked batch (`run_sd.py`) |

Cryptographic SHA-256 digests for all HDL files in this directory are recorded in `SOURCE_SHA256SUMS.txt`.
