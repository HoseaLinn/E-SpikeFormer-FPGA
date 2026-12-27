# Synthesizable RTL (`BUILD_ID = 0x26122721`)

All 80 active SystemVerilog / Verilog modules in `rtl/` constitute the signed `300.000 MHz` (`1,442 DSP48E2`, `168,790 CLB LUTs`, `232,251 FFs`, `660.5 BRAM` [`519 RAMB36 + 283 RAMB18`], `33,409 CLBs`, `WNS = +0.004 ns`, `WHS = +0.010 ns`, `WPWS = +0.167 ns`) ZCU102 hardware implementation:

- **Balanced Decoupled Dual-Engine Pipeline (`P_WD` default, `>99%` steady-state overlap)**:
  - `STATIC_SHARED_ARRAY = 1`, `ENABLE_INTER_IMAGE_PIPELINE = 1`, `ENABLE_EARLY_CONV_PRESTART = 1`
  - **Convolution Domain (`842 DSPs`)**: `744 DSP` (`24 × 31`) dual-tile `F(2×2, 3×3)` Winograd PE array fed by the zero-bubble single-column raster pair feeder (`v10_raster_pair_feeder.sv`), `86 DSP` RGB Stem (`v5_rgb_stem16_tap4_datapath.sv`), `12 DSP` Conv control/addressing, and streaming `Stage 2 -> Stage 3` activation repacker (`v5_p24_stage2_to_stage3_repacker.sv`).
  - **Transformer Domain (`600 DSPs`)**: `504 DSP` dual-position private linear/depthwise compute fabric (`v8_tf_dual_position_compute.sv`) + `96 DSP` (`SIMD = FOUR12`) lossless 12-bit monotonic saturating `multi-spike` attention subsystem (`v9_acc4x12.sv`, `v9_sat_event_lane.sv`, `v9_sat_attention_subsystem.sv`).
- **Dual 128-bit PS AXI-HP Ports (`S_AXI_HP0_FPD` + `S_AXI_HP1_FPD`)**:
  - `m_axi` (`HP0`): input RGB image ring, Conv weights/biases, and result writeback.
  - `m_axi_tf` (`HP1`): dedicated end-to-end 128-bit sequential Transformer weight & bias stream (`v13_tf_stream_port.sv`, `v13_tf_stream_refill.sv`, `v13_tf_bitplane_decoder.sv`) reading `weights/tf_stream.bin` (`0x25000000`, `4,246,128` B).
- **Pre-Duplicated `BUFGCE` Clock-Enable Domains & Single-Bitstream 8-Mode Ablation Control**:
  - Dedicated `BUFGCE` clock-enable register replicas allow pre-route physical locking (`ce_chain_place.tcl`) and 1-pass `300.000 MHz` timing closure.
  - Runtime registers `REG_WINOGRAD_LAYER_ENABLE` (`0x214`) and `REG_V8_WINO_ABL_CTRL` (`0x234`) switch across all 8 scheduling × convolution modes (`P_WD`, `P_WS`, `P_DD`, `P_DS`, `S_WD`, `S_WS`, `S_DD`, `S_DS`) on a single bitstream (`HP1` remains active across all 8 modes).

See [`v5_p24_spikformer_production.f`](v5_p24_spikformer_production.f) for the ordered synthesis/simulation file list, [`SOURCE_SHA256SUMS.txt`](SOURCE_SHA256SUMS.txt) for LF-normalized SHA-256 checksums, and [`../bitstream/MANIFEST.json`](../bitstream/MANIFEST.json) for signed Vivado `300.000 MHz` timing, utilization, and on-board verification summaries.
