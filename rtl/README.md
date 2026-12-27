# Synthesizable RTL (`BUILD_ID = 0x26122611`, 300.000 MHz)

All 77 active SystemVerilog / Verilog modules in `rtl/` implement the signed-off **300.000 MHz Dual-HP Decoupled Dual-Engine** ZCU102 design (`1,442 DSP48E2`, `172,807 CLB LUTs`, `235,501 FFs`, `689 BRAM36`, `WNS = +0.062 ns`, `WHS = +0.003 ns`):

- **Convolution Domain (`842 DSPs`)**: `744 DSP` (`24 × 31`) dual-tile `F(2×2, 3×3)` Winograd PE array fed by the zero-bubble single-column raster pair feeder (`v10_raster_pair_feeder.sv`), plus `86 DSP` RGB Stem and `12 DSP` control/addressing.
- **Transformer Domain (`600 DSPs`)**: `504 DSP` dual-position private linear/depthwise fabric (`v8_tf_dual_position_compute.sv`) + `96 DSP` (`SIMD = FOUR12`) lossless 12-bit monotonic saturating `multi-spike` attention subsystem (`v9_acc4x12.sv`, `v9_sat_event_lane.sv`, `v9_sat_attention_subsystem.sv`).
- **Dual 128-bit PS AXI-HP Ports (`S_AXI_HP0_FPD` + `S_AXI_HP1_FPD`)**: Dedicated read-only `m_axi_tf` (`HP1`) port for Transformer bitplane-compressed weights alongside `m_axi` (`HP0`).

See [`v5_p24_spikformer_production.f`](v5_p24_spikformer_production.f) for the synthesis/simulation file list and [`SOURCE_SHA256SUMS.txt`](SOURCE_SHA256SUMS.txt) for LF-normalized SHA-256 checksums.
