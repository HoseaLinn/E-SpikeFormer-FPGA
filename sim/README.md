# Cycle-Accurate 300 MHz Fullchain RTL Simulation

This directory contains the cycle-accurate 300.000 MHz AXI-HP0 fullchain testbench and bit-exact 10-image golden Q6 logit verifier (`weights/campaign10.bin` & `weights/golden_logits_q6.bin`, 10,000 logits total).

## Files

- `tb_ten.sv`: 300 MHz AXI-HP0 DDR4 campaign testbench with 10-image golden Q6 logit oracle and decoupled pipeline accounting checks.
- `simulation_top.sv`: Passive per-image window observer (`SPK_IMAGE_WINDOW`, `DSP_WINDOW`, `TRAFFIC_WINDOW`) with strict `STATIC_C1_ACTIVE_VIOLATION` assertion verifying `c1_grant == 0` and `c1_busy == 0` on every cycle.
- `fast_dsp48e2.sv`: Behavioral Xilinx `DSP48E2` model for fast simulation.
- `delayed_bufgce.sv`: Delayed `BUFGCE` clock-enable behavioral model (`--delayed-ce`).
- `tb_tile_pair.sv`: Standalone Winograd paired-tile unit test (`--tile-test`, 4,096 outputs checked against independent scalar MACs).
- `run_verilator.py`: One-command Verilator compile & run driver (supports native Linux and Windows via WSL).

## Running Simulation

### Option A: Verilator (Fastest — Linux or Windows + WSL)

Requires **Verilator ≥ 5.026** (for default input port value support) and Xilinx Vivado simulation IP files (`XILINX_VIVADO` set if Vivado is not in a standard path):

```bash
# Full 10-image cycle-accurate verification with RTL assertions and delayed BUFGCE modeling
python sim/run_verilator.py --images 10 --asserts --delayed-ce --jobs 8

# Fast standalone Winograd paired-tile unit test (4,096 outputs)
python sim/run_verilator.py --tile-test --jobs 8
```

Expected verified 10-image output (`--images 10 --asserts --delayed-ce`):

```text
[PASS]    Dual_Engine (300 MHz): 1,123,915.1 cyc/img | 266.92 FPS | 1,020.48 GOPS | ovlp=92.9% | logits=10000/10000 EXACT
```

### Option B: Vivado XSim (Native Windows or Linux, No Verilator Needed)

```bash
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts
```
