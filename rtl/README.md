# Synthesizable RTL (`BUILD_ID = 0x26122811`)

All 80 active SystemVerilog / Verilog modules in `rtl/` constitute the signed `300.000 MHz` (`1,441 DSP48E2`, `172,924 CLB LUTs`, `237,062 FFs`, `709 BRAM` [`543 RAMB36 + 332 RAMB18`], `33,568 CLBs`, `WNS = +0.010 ns`, `WHS = +0.010 ns`, `WPWS = +0.167 ns`) ZCU102 hardware implementation:

- **Runtime-Loadable W10A3 Weights & Dynamic 768-Channel Winograd High-Bit Restoration**:
  - AXI-Lite runtime weight table (`0x260` magic `0x57545231`, `0x264` TF stream length, `0x268..0x278` 128-entry Conv descriptor table) and per-row dynamic sideband RAMs support arbitrary W10A3 weight hot-swapping without resynthesis.
- **Balanced Decoupled Dual-Engine Pipeline (`P_WD` default)**:
  - **Convolution Domain**: Early next-image RGB Stem overlap (`stem_elastic_buffer`), 1-cycle/position Stage 1 cropping (`v5_p24_stage1_crop_controller.sv`), `744 DSP` (`24 × 31`) dual-tile `F(2×2, 3×3)` Winograd PE array fed by the zero-bubble raster pair feeder (`v10_raster_pair_feeder.sv`), and streaming `Stage 2 -> Stage 3` repacker.
  - **Transformer Domain**: Dual-position ping-pong pair reader (`pingpong_pair_reader`), up to 31-tile ahead Transformer weight prefetch queue reusing 512-row BRAM stripes, `504 DSP` private linear fabric, and `96 DSP` (`SIMD = FOUR12`) lossless 12-bit monotonic saturating `multi-spike` attention (`v9_sat_attention_subsystem.sv`).
- **Dual 128-bit PS AXI-HP Ports (`S_AXI_HP0_FPD` + `S_AXI_HP1_FPD`) & Single-Bitstream 8-Mode Ablation Control**:
  - Runtime registers `REG_WINOGRAD_LAYER_ENABLE` (`0x214`) and `REG_V8_WINO_ABL_CTRL` (`0x234`) switch across all 8 scheduling × convolution modes (`P_WD`, `P_WS`, `P_DD`, `P_DS`, `S_WD`, `S_WS`, `S_DD`, `S_DS`) on a single bitstream.

See [`v5_p24_spikformer_production.f`](v5_p24_spikformer_production.f) for the ordered synthesis/simulation file list, [`SOURCE_SHA256SUMS.txt`](SOURCE_SHA256SUMS.txt) for LF-normalized SHA-256 checksums, and [`../bitstream/MANIFEST.json`](../bitstream/MANIFEST.json) for signed Vivado `300.000 MHz` timing, utilization, and on-board verification summaries.
