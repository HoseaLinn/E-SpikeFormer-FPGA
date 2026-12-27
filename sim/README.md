# ZCU102 `300.000 MHz` Verilator Fullchain Simulation (`0x26122721`)

- `tb_ten.sv` & `simulation_top.sv`: Pipelined (`P_WD`, `P_WS`, `P_DD`, `P_DS`) 300.000 MHz dual-port (`HP0` + 128-bit `HP1` sequential `weights/tf_stream.bin`) DDR4 campaign testbench with 10-image golden Q6 logit oracle (`weights/campaign10.bin` & `weights/golden_logits_q6.bin`).
- `tb_ten_serial.sv` & `simulation_top_serial.sv`: Serial (`S_WD`, `S_WS`, `S_DD`, `S_DS`) non-pipelined fullchain testbench for runtime ablation verification.
- `tf_trace.svh`: Read-only Transformer tile access observer.
- `tb_tile_pair.sv`: Standalone `4,096`-output mathematical equivalence verifier for dual-tile `F(2×2, 3×3)` Winograd `DSP48E2` packing.
- `fast_dsp48e2.sv`: Cycle- and bit-exact behavioral `DSP48E2` model (including `SIMD = FOUR12` 4×12-bit attention accumulators).
- `delayed_bufgce.sv`: Delayed `BUFGCE` clock-enable gate model (`--delayed-ce`).
- `run_verilator.py`: Single-command Verilator compile & bit-exact golden Q6 logit verification runner.

## Quick Verification Commands

Run from the repository root (requires **Verilator ≥ 5.028** under Linux or Windows WSL, plus `XILINX_VIVADO` for Xilinx AXI infrastructure simulation models):

```powershell
# 1. Dual-tile Winograd DSP48E2 packing unit test (4,096 exact checks)
python sim/run_verilator.py --tile-test --jobs 8

# 2. Default pipelined Winograd dual-tile fullchain (P_WD): ~731.7k cyc/img (~410.0 FPS, 99.12% dual-engine overlap), bit-exact 1,000-class Q6 logits
python sim/run_verilator.py --mode P_WD --images 5 --asserts --jobs 8

# 3. Compare against pipelined direct dual-position convolution (P_DD) reusing compiled binary
python sim/run_verilator.py --mode P_DD --images 5 --skip-compile
```

## Verified `300.000 MHz` 8-Mode Single-Bitstream ZCU102 On-Board & Oracle Results

| Mode | Inter-Image Schedule | `3×3` Convolution | On-Board Steady Cycles / Image | On-Board FPS / GOPS (`300 MHz`) | PL Energy (`mJ/img`) | Golden Q6 Logits |
|---|---|---|---:|---:|---:|---|
| **`P_WD`** | **Pipelined (`N=32`)** | **Winograd Dual-Tile (`2 tiles/DSP`)** | **`733,831.3`** (`731,740.5` sim) | **`408.81 FPS` / `1,562.9 GOPS`** | **`24.24 mJ`** | **`EXACT`** |
| `P_WS` | Pipelined (`N=32`) | Winograd Single-Tile (`1 tile/DSP`) | `1,030,453.5` | `291.13 FPS` / `1,113.0 GOPS` | `30.23 mJ` | `EXACT` |
| `P_DD` | Pipelined (`N=32`) | Direct Dual-Position (`2 pos/DSP`) | `1,101,412.3` | `272.38 FPS` / `1,041.3 GOPS` | `30.73 mJ` | `EXACT` |
| `P_DS` | Pipelined (`N=32`) | Direct Single-Position (`1 pos/DSP`) | `1,837,820.9` | `163.24 FPS` / `624.1 GOPS` | `42.43 mJ` | `EXACT` |
| `S_WD` | Serial (`N=1`) | Winograd Dual-Tile (`2 tiles/DSP`) | `1,506,797.4` | `199.00 FPS` / `760.8 GOPS` | `29.53 mJ` | `EXACT` |
| `S_WS` | Serial (`N=1`) | Winograd Single-Tile (`1 tile/DSP`) | `1,803,621.3` | `166.26 FPS` / `635.6 GOPS` | `35.32 mJ` | `EXACT` |
| `S_DD` | Serial (`N=1`) | Direct Dual-Position (`2 pos/DSP`) | `1,874,569.6` | `159.97 FPS` / `611.6 GOPS` | `35.86 mJ` | `EXACT` |
| `S_DS` | Serial (`N=1`) | Direct Single-Position (`1 pos/DSP`) | `2,611,019.7` | `114.86 FPS` / `439.1 GOPS` | `47.60 mJ` | `EXACT` |
