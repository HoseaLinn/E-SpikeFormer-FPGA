# 300.000 MHz Fullchain RTL Simulation

- `tb_ten.sv` & `simulation_top.sv`: Pipelined (`P_WD`, `P_WS`, `P_DD`, `P_DS`) 300.000 MHz dual-port (`HP0 + HP1`) testbench with 10-image golden Q6 logit oracle (`weights/campaign10.bin` & `weights/golden_logits_q6.bin`).
- `tb_ten_serial.sv` & `simulation_top_serial.sv`: Serial (`S_WD`, `S_WS`, `S_DD`, `S_DS`) ablation testbench.
- `tb_tile_pair.sv`: Standalone `4,096`-output dual-tile Winograd `DSP48E2` packing unit test.
- `fast_dsp48e2.sv` & `delayed_bufgce.sv`: Behavioral `DSP48E2` (`SIMD = FOUR12`) and delayed `BUFGCE` models.
- `run_verilator.py`: One-command Verilator driver (requires **Verilator ≥ 5.028** on Linux or Windows WSL + `XILINX_VIVADO`).

## Commands

```bash
# 1. Dual-tile Winograd unit test (4,096 outputs)
python sim/run_verilator.py --tile-test --jobs 8

# 2. Default pipelined Winograd dual-tile fullchain (P_WD) with 1,000-class Q6 oracle
python sim/run_verilator.py --mode P_WD --images 5 --asserts --jobs 8

# 3. Native Vivado XSim alternative (Windows or Linux, no Verilator needed)
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts
```
