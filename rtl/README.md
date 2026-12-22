# Synthesizable RTL — Decoupled Dual-Engine E-SpikeFormer Accelerator

All top-level wrappers (`v5_p24_production_bd_wrapper.v`, `v5_p24_production_axi_lite_top.sv`, `v5_p24_production_pipeline.sv`, `v5_p24_dual_core_fullchain.sv`) implement the signed-off **300.000 MHz Decoupled Dual-Engine** configuration (`1,346 DSP48E2`, `719 BRAM36`, `181,815 CLB LUTs`, `255,475 CLB FFs` on ZCU102 `xczu9eg-ffvb1156-2-e`):

- **Decoupled Dual Engines (`STATIC_SHARED_ARRAY = 1`)**: The Conv engine owns its `744`-DSP (`4 clusters × 6 PEs × 31 DSPs + 1 fabric lane/row`) paired-tile Winograd $F(2\times2, 3\times3)$ array exclusively while the Transformer runs concurrently on its standalone `504`-DSP hybrid DSP/LUT private linear fabric (`2 spatial lanes × 252 DSPs`) and `8`-lane parallel spike-driven self-attention unit across dual-context cross-image buffers.
- **Packed RGB Stem**: `84`-DSP tap-4 row-streaming phase-morphing stem (`ENABLE_PHASE_MORPH_STEM = 1`, `STEM_TAPS_PER_CYCLE = 4`, `STEM_NATIVE_INPUT_DSP = 1`) plus `14` auxiliary DSPs (`744 + 504 + 84 + 14 = 1,346` total `DSP48E2`).
- **Key Architectural Parameters**:
  - `ENABLE_INTER_IMAGE_PIPELINE = 1`, `ENABLE_EARLY_CONV_PRESTART = 1`, `ENABLE_LOAN_WEIGHT_PREFETCH = 0`
  - `ENABLE_WINOGRAD_F23 = 1`, `ENABLE_CONV_DUAL_POSITION = 1`, `ENABLE_FULL_NATIVE_CONV_PRODUCT = 1`, `ENABLE_R9_DSP_PAIR = 1`, `ENABLE_R8_ZERO_HOLD = 1`
  - `ATTENTION_LANES = 8`, `TF_PRIVATE_SPATIAL_LANES = 2`, `TF_DW_TAPS_PER_PE = 9`, `CONV_DW_TAPS_PER_PE = 25`
- **Multi-Branch Clock Gating**: Primary MMCM clock plus 6 parallel `BUFGCE` sub-engine clock domains (`u_bufgce_*`) with balanced clock delay groups.

See `v5_p24_spikformer_production.f` for the ordered synthesis/simulation file list and `SOURCE_SHA256SUMS.txt` for LF-normalized SHA-256 checksums.
