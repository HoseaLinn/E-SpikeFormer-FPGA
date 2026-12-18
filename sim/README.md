# Cycle-Accurate 300 MHz Full-Chain RTL Simulation (Vivado XSim)

Run the bit-exact 10-image full-chain RTL verification against `weights/golden_logits_q6.bin`:

```powershell
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10
```
