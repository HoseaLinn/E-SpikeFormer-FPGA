# ZCU102 `300.000 MHz` Verilator Fullchain Simulation (`0x26122811`)

- `tb_ten.sv` & `simulation_top.sv`: Pipelined (`P_WD`, `P_WS`, `P_DD`, `P_DS`) 300.000 MHz dual-port (`HP0` + 128-bit `HP1` sequential `weights/tf_stream.bin`) DDR4 campaign testbench with runtime `weights/conv_table.bin` loading and 10-image golden Q6 logit oracle (`weights/campaign10.bin` & `weights/golden_logits_q6.bin`).
- `tb_ten_serial.sv` & `simulation_top_serial.sv`: Serial (`S_WD`, `S_WS`, `S_DD`, `S_DS`) non-pipelined fullchain testbench for runtime ablation verification.
- `tb_axil.sv`: Standalone AXI-Lite runtime weight-table register test (`0x260..0x27C`).
- `tf_trace.svh`: Read-only Transformer tile access observer.
- `tb_tile_pair.sv`: Standalone `4,096`-output mathematical equivalence verifier for dual-tile `F(2×2, 3×3)` Winograd `DSP48E2` packing.
- `fast_dsp48e2.sv`: Cycle- and bit-exact behavioral `DSP48E2` model (including `SIMD = FOUR12` 4×12-bit attention accumulators).
- `delayed_bufgce.sv`: Delayed `BUFGCE` clock-enable gate model (`--delayed-ce`).
- `run_verilator.py`: Single-command Verilator compile & bit-exact golden Q6 logit verification runner.

## Quick Verification Commands

Run from the repository root (requires **Verilator ≥ 5.028** under Linux or Windows WSL, plus `XILINX_VIVADO` for Xilinx AXI simulation models):

```powershell
# 1. Dual-tile Winograd DSP48E2 packing unit test (4,096 exact checks)
python sim/run_verilator.py --tile-test --jobs 8

# 2. Default pipelined Winograd dual-tile fullchain (P_WD): ~662.8k cyc/img (~452.6 FPS sim), bit-exact 1,000-class Q6 logits
python sim/run_verilator.py --mode P_WD --images 5 --asserts --jobs 8

# 3. Compare against pipelined direct dual-position convolution (P_DD) reusing compiled binary
python sim/run_verilator.py --mode P_DD --images 5 --skip-compile
```

## Verified `300.000 MHz` 8-Mode Single-Bitstream ZCU102 On-Board & Oracle Results

| Mode | Inter-Image Schedule | `3×3` Convolution | On-Board Steady Cycles / Image | On-Board FPS / GOPS (`300 MHz`) | PL Energy (`mJ/img`) | Golden Q6 Logits |
|---|---|---|---:|---:|---:|---|
| **`P_WD`** | **Pipelined (`N=32`)** | **Winograd Dual-Tile (`2 tiles/DSP`)** | **`664,745.4`** (`662,799` sim) | **`451.30 FPS` / `1,725.4 GOPS`** | **`24.92 mJ`** | **`EXACT`** |
| `P_WS` | Pipelined (`N=32`) | Winograd Single-Tile (`1 tile/DSP`) | `965,343.4` | `310.77 FPS` / `1,188.1 GOPS` | `31.95 mJ` | `EXACT` |
| `P_DD` | Pipelined (`N=32`) | Direct Dual-Position (`2 pos/DSP`) | `1,033,787.9` | `290.19 FPS` / `1,109.4 GOPS` | `32.75 mJ` | `EXACT` |
| `P_DS` | Pipelined (`N=32`) | Direct Single-Position (`1 pos/DSP`) | `1,770,213.1` | `169.47 FPS` / `647.9 GOPS` | `47.23 mJ` | `EXACT` |
| `S_WD` | Serial (`N=1`) | Winograd Dual-Tile (`2 tiles/DSP`) | `1,428,460.7` | `209.91 FPS` / `802.5 GOPS` | `30.11 mJ` | `EXACT` |
| `S_WS` | Serial (`N=1`) | Winograd Single-Tile (`1 tile/DSP`) | `1,723,128.0` | `174.03 FPS` / `665.3 GOPS` | `36.11 mJ` | `EXACT` |
| `S_DD` | Serial (`N=1`) | Direct Dual-Position (`2 pos/DSP`) | `1,794,045.0` | `167.15 FPS` / `639.0 GOPS` | `36.70 mJ` | `EXACT` |
| `S_DS` | Serial (`N=1`) | Direct Single-Position (`1 pos/DSP`) | `2,530,515.2` | `118.51 FPS` / `453.1 GOPS` | `49.10 mJ` | `EXACT` |
