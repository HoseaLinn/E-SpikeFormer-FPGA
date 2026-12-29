`timescale 1ns/1ps

// Independent Transformer linear endpoint. The existing 444-DSP arithmetic
// moves here; it is not duplicated in the shared Conv/TF operator.
// 2026-09-26: decode next-tile transport into a narrow-write BRAM staging
// bank while the current tile computes. After every result drains, activation
// copies one 320-bit record/cycle into a single 32-deep RAM32M work bank.
// The DDR/decode phases overlap compute without replicating the wide work bank.
module v8_tf_private_linear_endpoint #(
    parameter integer SPATIAL_LANES = 1,
    parameter integer POS_W = 8,
    parameter integer POSITION_COUNT_W = 8,
    parameter integer GROUP_W = 7,
    parameter integer OUTPUT_W = 10,
    parameter integer TILE_TAG_W = 16,
    parameter integer ACC_W = 48,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter integer STATIC_SHARED_ARRAY = 0
)(
    input wire att_share_valid,
    input wire [863:0] att_share_a,
    input wire [95:0] att_share_b,
    output wire [895:0] att_share_p,
    input logic clk, rst_n, clear,
    input logic stage_begin_valid,
    output logic stage_begin_ready,
    input logic [GROUP_W-1:0] stage_begin_group_count,
    input logic [4:0] stage_begin_output_count,
    input logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    input tri0 stage_begin_depthwise,
    input tri0 [OUTPUT_W-1:0] stage_begin_output_base,
    input tri0 stage_discard,
    input logic stage_weight_valid,
    output logic stage_weight_ready,
    input logic [127:0] stage_weight_data,
    input logic stage_weight_last,
    input logic stage_bias_valid,
    output logic stage_bias_ready,
    input logic [127:0] stage_bias_data,
    input logic stage_bias_last,
    output logic stage_done, stage_active, staged_ready,
    output wire stage_full,
    input logic activate_valid,
    input tri0 use_unowned_activate_block,
    input tri0 activate_block_start,
    output logic activate_ready,
    output logic copy_active,
    output logic copy_done,
    input logic start_valid,
    output logic start_ready,
    input logic [POSITION_COUNT_W-1:0] cfg_position_count,
    input logic [GROUP_W-1:0] cfg_group_count,
    input logic [OUTPUT_W-1:0] cfg_output_base,
    input logic [TILE_TAG_W-1:0] cfg_tile_tag,
    input tri0 cfg_depthwise,
    input logic cfg_use_group_mask,
    input logic group_mask_valid,
    output logic group_mask_ready,
    input logic [POS_W-1:0] group_mask_position,
    input logic [23:0] group_mask_bits,
    output logic busy, done, fault,
    output logic activation_req_valid,
    input logic activation_req_ready,
    output logic [POS_W-1:0] activation_req_position,
    output logic [GROUP_W-1:0] activation_req_group,
    input logic activation_rsp_valid,
    output logic activation_rsp_ready,
    input logic [POS_W-1:0] activation_rsp_position,
    input logic [GROUP_W-1:0] activation_rsp_group,
    input logic [383:0] activation_rsp_parallel_spike,
    input logic [95:0] activation_rsp_spike,
    input logic [31:0] activation_rsp_lane_valid,
    output logic result_valid,
    input logic result_ready,
    output wire [POS_W-1:0] result_position,
    output wire [OUTPUT_W-1:0] result_output_base,
    output wire [TILE_TAG_W-1:0] result_tile_tag,
    output wire [23:0] result_pe_mask,
    output wire [24*ACC_W-1:0] result_acc,
    input wire power_root_clk
);
    generate if((SPATIAL_LANES>=1 && SPATIAL_LANES<=3) || SPATIAL_LANES==4)begin:g_quad
        v8_zcu102_parallel_linear_endpoint #(
            .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
            .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
            .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
            .SPATIAL_LANES(SPATIAL_LANES),.POS_W(POS_W),.POSITION_COUNT_W(POSITION_COUNT_W),.GROUP_W(GROUP_W),
            .OUTPUT_W(OUTPUT_W),.TILE_TAG_W(TILE_TAG_W),.ACC_W(ACC_W)
        ) parallel_endpoint(.*);
    end else begin:g_unsupported
        initial $fatal(1, "TF_PRIVATE_SPATIAL_LANES");
    end endgenerate
endmodule
