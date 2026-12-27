`timescale 1ns/1ps

// Synthesizable control-only vertical slice for the complete P24 Transformer.
//
// The supervisor owns no MAC, attention or GAP arithmetic.  It consumes the
// frozen 84-entry program through v5_p24_transformer_program_adapter and
// sequences abstract child interfaces that map directly onto the production
// weighted layer, attention operand store, attention core and P24 GAP block.
//
// Architectural routing:
//   * normal weighted results remain in the weighted layer's ping-pong store;
//   * Q/K/V descriptors begin an operand-store load before weighted compute;
//   * attention results preload the inactive activation epoch, then swap;
//   * program 81 residual-joins locally, then routes P24 batches only to GAP;
//   * eight GAP spike batches are buffered, preloaded and atomically swapped;
//   * the 42 head batches are serialized to 1,000 ordered logits and accepted
//     by one online Top-5 reducer; rank zero also supplies the legacy Top-1.
//
// There is deliberately no activation DDR interface.  Compact weight AXI is
// owned by the weighted child and is represented here only by per-layer
// accounting inputs and immutable payload/descriptor address outputs.
module v5_p24_transformer_supervisor #(
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    parameter integer PE_COUNT = 24,
    parameter integer POSITIONS = 196,
    parameter integer POS_W = 8,
    parameter integer CHANNEL_W = 10,
    parameter integer TILE_W = 6,
    parameter integer TILE_TAG_W = 16,
    // Production default retires the complete 0..83 program.  A lower value
    // enables bounded real-child vertical-slice verification without forking
    // or weakening the 84-descriptor controller.
    parameter integer LAST_PROGRAM_INDEX = 83,
    // G3 may retire a weighted descriptor in the same cycle in which its
    // completion certificate becomes final.  The disabled path retains the
    // original S_WEIGHTED_RUN -> S_ADVANCE transition for a strict ablation.
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    // Only the production fullchain sets this bit.  There the outer owner
    // has already converted held CLEAR into an accepted registered pulse.
    // Standalone users retain the original state-qualified clear contract.
    parameter integer CLEAR_INPUT_PREQUALIFIED = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  tri1 winograd_layer_enable,

    input  logic clear,
    output logic clear_ready,
    input  logic start_valid,
    output logic start_ready,
    // Runtime scheduling-range contract. Every field is sampled only on
    // start_valid/start_ready and remain immutable until the run retires or
    // is cleared.  LAST_PROGRAM_INDEX remains the synthesis-time upper bound.
    input  logic [6:0] runtime_first_program_index,
    input  logic [6:0] runtime_last_program_index,
    input  logic runtime_context_slot,
    input  logic runtime_expect_result,
    input  logic runtime_p3_external_source,
    input  logic [1:0] runtime_resident_consumer_count,
    input  logic [7:0] runtime_generation,
    input  logic [63:0] weight_payload_base,
    input  logic [63:0] bias_payload_base,

    output logic busy,
    output logic done,
    output logic fault,
    // Sticky local supervisor/child fault with the weighted fabric-returned
    // fault deliberately excluded.  The wrapper combines this with the
    // weighted layer's separately proven local endpoint fault.
    output logic local_endpoint_fault,
    output logic [4:0] state,
    output logic descriptor_retired,
    output logic [6:0] current_program_index,
    output logic [3:0] current_op_class,

    // Production weighted-layer command.  Every field is a direct mapping to
    // v5_p24_transformer_weighted_layer.  weighted_gap_tee_enable is a route
    // hint for the wrapper: idx81 is external-only after its residual join,
    // so the existing external_batch is consumed directly by GAP.  No local
    // activation write or epoch swap is required after the final Stage4 FC2.
    output logic weighted_clear,
    input  logic weighted_clear_ready,
    output logic weighted_start_valid,
    input  logic weighted_start_ready,
    output logic [6:0] weighted_program_index,
    output logic [8:0] weighted_source_layer_index,
    output logic [2:0] weighted_stage_id,
    output logic [2:0] weighted_block_id,
    output logic [8:0] weighted_position_count,
    output logic [15:0] weighted_in_h,
    output logic [15:0] weighted_in_w,
    output logic [15:0] weighted_out_h,
    output logic [15:0] weighted_out_w,
    output logic [15:0] weighted_in_channels,
    output logic [5:0] weighted_in_channel_shift,
    output logic [5:0] weighted_group_count,
    output logic [1:0] weighted_kernel_size,
    output logic [1:0] weighted_stride,
    output logic [1:0] weighted_padding,
    output logic weighted_linear_mode,
    output logic weighted_depthwise,
    output logic [5:0] weighted_output_tile_base,
    output logic [9:0] weighted_output_channels,
    output logic [63:0] weighted_weight_payload_base,
    output logic [63:0] weighted_bias_payload_base,
    output logic [63:0] weighted_weight_legacy_base,
    output logic [63:0] weighted_bias_base_row,
    output logic [5:0] weighted_output_shift,
    output logic weighted_residual_add,
    output logic weighted_save_identity,
    output logic weighted_external_route,
    output logic weighted_external_activation_source,
    output logic weighted_gap_tee_enable,
    output logic weighted_context_slot,
    output logic [1:0] weighted_resident_consumer_count,
    output logic [7:0] weighted_generation,
    output logic [TILE_TAG_W-1:0] weighted_tile_tag_base,
    output logic [5:0] weighted_p24_tile_count,
    output logic [4:0] weighted_p24_tail_count,
    input  logic weighted_busy,
    input  logic weighted_done,
    input  logic weighted_fault,
    input  logic [63:0] weighted_tiles_completed,
    input  logic [63:0] weighted_axi_read_commands,
    input  logic [63:0] weighted_axi_read_beats,
    input  logic [63:0] weighted_legacy_demand_ddr_requests,

    // Unified postprocess batch boundary.  Q/K/V/head use the weighted
    // layer's external route; idx81 is the external-only GAP route.
    input  logic weighted_batch_valid,
    output logic weighted_batch_ready,
    input  logic weighted_batch_context_slot,
    input  logic [POS_W-1:0] weighted_batch_position,
    input  logic [CHANNEL_W-1:0] weighted_batch_output_base,
    input  logic [PE_COUNT-1:0] weighted_batch_pe_mask,
    input  logic [PE_COUNT*32-1:0] weighted_batch_value_q6,
    input  logic [PE_COUNT*3-1:0] weighted_batch_spike_q0,

    // v5_p24_attention_operand_store load interface.
    output logic operand_clear,
    output logic operand_load_begin_valid,
    input  logic operand_load_begin_ready,
    output logic [1:0] operand_load_mode,
    output logic [CHANNEL_W-1:0] operand_load_channels,
    output logic [4:0] operand_load_dk,
    output logic [6:0] operand_load_dv,
    output logic operand_load_context_slot,
    output logic [1:0] operand_load_context_count,
    output logic [7:0] operand_load_generation,
    output logic operand_load_batch_valid,
    input  logic operand_load_batch_ready,
    output logic operand_load_batch_context,
    output logic [POS_W-1:0] operand_load_batch_position,
    output logic [CHANNEL_W-1:0] operand_load_batch_output_base,
    output logic [PE_COUNT-1:0] operand_load_batch_pe_mask,
    output logic [PE_COUNT*3-1:0] operand_load_batch_spike,
    input  logic operand_load_busy,
    input  logic operand_load_done,
    input  logic operand_fault,
    input  logic [63:0] operand_legacy_ddr_requests,

    // v5_p24_attention_core command and P24 result boundary.
    output logic attention_clear,
    input  logic attention_clear_ready,
    output logic attention_start_valid,
    input  logic attention_start_ready,
    output logic [4:0] attention_cfg_dk,
    output logic [6:0] attention_cfg_dv,
    output logic [5:0] attention_cfg_scale_num,
    output logic attention_cfg_context_slot,
    output logic [7:0] attention_cfg_generation,
    input  logic attention_busy,
    input  logic attention_done,
    input  logic attention_fault,
    input  logic attention_out_valid,
    output logic attention_out_ready,
    input  logic [POS_W-1:0] attention_out_position,
    input  logic [CHANNEL_W-1:0] attention_out_output_base,
    input  logic [4:0] attention_out_tile,
    input  logic [PE_COUNT-1:0] attention_out_pe_mask,
    input  logic [PE_COUNT*3-1:0] attention_out_spike,
    input  logic [63:0] attention_legacy_ddr_requests,

    // Inactive-epoch preload/swap boundary on the production weighted layer.
    output logic activation_preload_wr_valid,
    input  logic activation_preload_wr_ready,
    output logic [POS_W-1:0] activation_preload_wr_position,
    output logic [TILE_W-1:0] activation_preload_wr_tile,
    output logic [4:0] activation_preload_wr_valid_lanes,
    output logic [PE_COUNT*3-1:0] activation_preload_wr_data,
    output logic activation_preload_swap_valid,
    input  logic activation_preload_swap_ready,
    input  logic activation_preload_swap_done,

    // v5_p24_gap_vector_accumulator boundary.
    output logic gap_clear,
    input  logic gap_clear_ready,
    output logic gap_frame_begin_valid,
    input  logic gap_frame_begin_ready,
    output logic gap_in_valid,
    input  logic gap_in_ready,
    output logic [POS_W-1:0] gap_in_position,
    output logic [CHANNEL_W-1:0] gap_in_output_base,
    output logic [PE_COUNT-1:0] gap_in_pe_mask,
    output logic [PE_COUNT*32-1:0] gap_in_value_q6,
    input  logic gap_out_valid,
    output logic gap_out_ready,
    input  logic [CHANNEL_W-1:0] gap_out_output_base,
    input  logic [PE_COUNT-1:0] gap_out_pe_mask,
    input  logic [PE_COUNT*32-1:0] gap_out_value_q6,
    input  logic [PE_COUNT*3-1:0] gap_out_spike_q0,
    input  logic gap_busy,
    input  logic gap_done,
    input  logic gap_fault,
    input  logic [63:0] gap_legacy_ddr_requests,

    // Ordered scalar logit stream.  The exact externally accepted stream also
    // feeds the internal Top-5 reducer, so output backpressure cannot create a
    // board-visible/reducer-visible ordering mismatch.
    output logic logit_valid,
    input  logic logit_ready,
    output logic [9:0] logit_index,
    output logic signed [31:0] logit_q6,
    output logic top1_valid,
    output logic [9:0] top1_index,
    output logic signed [31:0] top1_logit_q6,
    output logic top5_valid,
    input  logic top5_ready,
    output logic [49:0] top5_indices,
    output logic signed [159:0] top5_logits,

    // Architectural/accounting proof points.
    output logic [7:0] retired_descriptors,
    output logic [7:0] weighted_descriptors,
    output logic [7:0] normal_weighted_descriptors,
    output logic [7:0] q_descriptors,
    output logic [7:0] k_descriptors,
    output logic [7:0] v_descriptors,
    output logic [7:0] attention_descriptors,
    output logic [7:0] gap_descriptors,
    output logic [7:0] head_descriptors,
    output logic [15:0] weighted_tiles,
    output logic [15:0] attention_starts,
    output logic [15:0] gap_starts,
    output logic [15:0] head_starts,
    output logic [15:0] external_activation_starts,
    output logic [63:0] qkv_batches,
    output logic [63:0] attention_batches,
    output logic [63:0] gap_input_batches,
    output logic [63:0] gap_output_batches,
    output logic [63:0] head_batches,
    output logic [63:0] head_logits,
    output logic [63:0] activation_swaps,
    output logic [63:0] compact_axi_read_commands,
    output logic [63:0] compact_axi_read_beats,
    output logic [63:0] activation_demand_ddr_requests,
    output logic [63:0] legacy_or_demand_ddr_requests
);
    localparam logic [3:0] OP_ATTENTION = 4'd3;
    localparam logic [3:0] OP_GAP       = 4'd4;

    typedef enum logic [4:0] {
        S_IDLE                = 5'd0,
        S_DESCRIPTOR          = 5'd1,
        S_GAP_FRAME_BEGIN     = 5'd2,
        S_OPERAND_LOAD_BEGIN  = 5'd3,
        S_WEIGHTED_START      = 5'd4,
        S_WEIGHTED_RUN        = 5'd5,
        S_ATTENTION_START     = 5'd6,
        S_ATTENTION_RUN       = 5'd7,
        S_ATTENTION_SWAP_REQ  = 5'd8,
        S_ATTENTION_SWAP_WAIT = 5'd9,
        S_GAP_WAIT            = 5'd10,
        S_GAP_PRELOAD         = 5'd11,
        S_GAP_SWAP_REQ        = 5'd12,
        S_GAP_SWAP_WAIT       = 5'd13,
        S_ADVANCE             = 5'd14,
        S_DONE                = 5'd15,
        S_NEXT_DESCRIPTOR     = 5'd16,
        S_DESCRIPTOR_DISPATCH = 5'd17,
        S_FAULT               = 5'd31
    } supervisor_state_t;

    localparam int B_IDLE                = 0;
    localparam int B_DESCRIPTOR          = 1;
    localparam int B_GAP_FRAME_BEGIN     = 2;
    localparam int B_OPERAND_LOAD_BEGIN  = 3;
    localparam int B_WEIGHTED_START      = 4;
    localparam int B_WEIGHTED_RUN        = 5;
    localparam int B_ATTENTION_START     = 6;
    localparam int B_ATTENTION_RUN       = 7;
    localparam int B_ATTENTION_SWAP_REQ  = 8;
    localparam int B_ATTENTION_SWAP_WAIT = 9;
    localparam int B_GAP_WAIT            = 10;
    localparam int B_GAP_PRELOAD         = 11;
    localparam int B_GAP_SWAP_REQ        = 12;
    localparam int B_GAP_SWAP_WAIT       = 13;
    localparam int B_ADVANCE             = 14;
    localparam int B_DONE                = 15;
    localparam int B_NEXT_DESCRIPTOR     = 16;
    localparam int B_DESCRIPTOR_DISPATCH = 17;
    localparam int B_FAULT               = 18;
    localparam logic [18:0] OH_IDLE                = 19'h00001;
    localparam logic [18:0] OH_DESCRIPTOR          = 19'h00002;
    localparam logic [18:0] OH_GAP_FRAME_BEGIN     = 19'h00004;
    localparam logic [18:0] OH_OPERAND_LOAD_BEGIN  = 19'h00008;
    localparam logic [18:0] OH_WEIGHTED_START      = 19'h00010;
    localparam logic [18:0] OH_WEIGHTED_RUN        = 19'h00020;
    localparam logic [18:0] OH_ATTENTION_START     = 19'h00040;
    localparam logic [18:0] OH_ATTENTION_RUN       = 19'h00080;
    localparam logic [18:0] OH_ATTENTION_SWAP_REQ  = 19'h00100;
    localparam logic [18:0] OH_ATTENTION_SWAP_WAIT = 19'h00200;
    localparam logic [18:0] OH_GAP_WAIT            = 19'h00400;
    localparam logic [18:0] OH_GAP_PRELOAD         = 19'h00800;
    localparam logic [18:0] OH_GAP_SWAP_REQ        = 19'h01000;
    localparam logic [18:0] OH_GAP_SWAP_WAIT       = 19'h02000;
    localparam logic [18:0] OH_ADVANCE             = 19'h04000;
    localparam logic [18:0] OH_DONE                = 19'h08000;
    localparam logic [18:0] OH_NEXT_DESCRIPTOR     = 19'h10000;
    localparam logic [18:0] OH_DESCRIPTOR_DISPATCH = 19'h20000;
    localparam logic [18:0] OH_FAULT               = 19'h40000;

    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [18:0] state_oh_q;
    logic [18:0] state_oh_d;
    supervisor_state_t state_q;

    always_comb begin
        unique case (1'b1)
            state_oh_q[B_IDLE]:                state_q = S_IDLE;
            state_oh_q[B_DESCRIPTOR]:          state_q = S_DESCRIPTOR;
            state_oh_q[B_GAP_FRAME_BEGIN]:     state_q = S_GAP_FRAME_BEGIN;
            state_oh_q[B_OPERAND_LOAD_BEGIN]:  state_q = S_OPERAND_LOAD_BEGIN;
            state_oh_q[B_WEIGHTED_START]:      state_q = S_WEIGHTED_START;
            state_oh_q[B_WEIGHTED_RUN]:        state_q = S_WEIGHTED_RUN;
            state_oh_q[B_ATTENTION_START]:     state_q = S_ATTENTION_START;
            state_oh_q[B_ATTENTION_RUN]:       state_q = S_ATTENTION_RUN;
            state_oh_q[B_ATTENTION_SWAP_REQ]:  state_q = S_ATTENTION_SWAP_REQ;
            state_oh_q[B_ATTENTION_SWAP_WAIT]: state_q = S_ATTENTION_SWAP_WAIT;
            state_oh_q[B_GAP_WAIT]:            state_q = S_GAP_WAIT;
            state_oh_q[B_GAP_PRELOAD]:         state_q = S_GAP_PRELOAD;
            state_oh_q[B_GAP_SWAP_REQ]:        state_q = S_GAP_SWAP_REQ;
            state_oh_q[B_GAP_SWAP_WAIT]:       state_q = S_GAP_SWAP_WAIT;
            state_oh_q[B_ADVANCE]:             state_q = S_ADVANCE;
            state_oh_q[B_DONE]:                state_q = S_DONE;
            state_oh_q[B_NEXT_DESCRIPTOR]:     state_q = S_NEXT_DESCRIPTOR;
            state_oh_q[B_DESCRIPTOR_DISPATCH]: state_q = S_DESCRIPTOR_DISPATCH;
            default:                           state_q = S_FAULT;
        endcase
    end
    logic [6:0] head_batches_sat_q;
    logic [10:0] head_logits_sat_q;
    logic fault_q;
    logic endpoint_fault_q;
    logic clear_fire;
    logic child_clear_all_ready;
    logic clear_state_safe;
    logic start_fire;
    logic runtime_range_valid;
    logic child_fault_any;
    logic local_child_fault_any;
    logic [6:0] run_first_program_index_q;
    logic [6:0] run_last_program_index_q;
    logic run_context_slot_q;
    logic run_expect_result_q;
    logic run_p3_external_source_q;
    logic [1:0] run_resident_consumer_count_q;
    logic [7:0] run_generation_q;

    // The ROM/adapter decode terminates at this capture bank.  No decoded
    // field is allowed to fan directly into a running child or the global
    // supervisor FSM: S_DESCRIPTOR captures once and the following dispatch
    // cycle consumes only these local registers.  This deliberately spends
    // one fixed cycle per descriptor to remove the complete program-decode
    // control cone from the 200 MHz datapath.
    logic descriptor_valid;
    logic descriptor_weighted;
    logic descriptor_attention;
    logic descriptor_gap;
    logic descriptor_head;
    logic descriptor_normal;
    logic descriptor_q;
    logic descriptor_k;
    logic descriptor_v;
    logic [8:0] descriptor_source_layer;
    logic [3:0] descriptor_op_class;
    logic [2:0] descriptor_stage;
    logic [2:0] descriptor_block;
    logic [15:0] descriptor_in_h;
    logic [15:0] descriptor_in_w;
    logic [15:0] descriptor_out_h;
    logic [15:0] descriptor_out_w;
    logic [8:0] descriptor_positions;
    logic [15:0] descriptor_in_channels;
    logic [9:0] descriptor_out_channels;
    logic [1:0] descriptor_kernel;
    logic [1:0] descriptor_stride;
    logic [1:0] descriptor_padding;
    logic [5:0] descriptor_groups;
    logic [5:0] descriptor_input_shift;
    logic [5:0] descriptor_output_shift;
    logic descriptor_linear;
    logic descriptor_depthwise;
    logic descriptor_residual;
    logic descriptor_save_identity;
    logic descriptor_promote_swap;
    logic descriptor_preserve_source;
    logic [31:0] descriptor_weight_base;
    logic [15:0] descriptor_weight_records;
    logic [14:0] descriptor_bias_base;
    logic [5:0] descriptor_tiles;
    logic [5:0] descriptor_last_tile_q;
    logic [4:0] descriptor_tail;
    logic [15:0] descriptor_raw_flags;
    logic [6:0] descriptor_program_index_q;
    logic descriptor_is_idx0_q;
    logic descriptor_is_idx81_q;
    logic descriptor_is_idx82_q;
    logic descriptor_is_last_q;

    // Combinational adapter boundary; these signals only drive the capture
    // bank above.  Keeping the two namespaces explicit makes accidental
    // decode-to-runtime bypasses visible in review and timing reports.
    logic adapter_descriptor_valid;
    logic adapter_descriptor_weighted;
    logic adapter_descriptor_attention;
    logic adapter_descriptor_gap;
    logic adapter_descriptor_head;
    logic adapter_descriptor_normal;
    logic adapter_descriptor_q;
    logic adapter_descriptor_k;
    logic adapter_descriptor_v;
    logic [8:0] adapter_descriptor_source_layer;
    logic [3:0] adapter_descriptor_op_class;
    logic [2:0] adapter_descriptor_stage;
    logic [2:0] adapter_descriptor_block;
    logic [15:0] adapter_descriptor_in_h;
    logic [15:0] adapter_descriptor_in_w;
    logic [15:0] adapter_descriptor_out_h;
    logic [15:0] adapter_descriptor_out_w;
    logic [8:0] adapter_descriptor_positions;
    logic [15:0] adapter_descriptor_in_channels;
    logic [9:0] adapter_descriptor_out_channels;
    logic [1:0] adapter_descriptor_kernel;
    logic [1:0] adapter_descriptor_stride;
    logic [1:0] adapter_descriptor_padding;
    logic [5:0] adapter_descriptor_groups;
    logic [5:0] adapter_descriptor_input_shift;
    logic [5:0] adapter_descriptor_output_shift;
    logic adapter_descriptor_linear;
    logic adapter_descriptor_depthwise;
    logic adapter_descriptor_residual;
    logic adapter_descriptor_save_identity;
    logic adapter_descriptor_promote_swap;
    logic adapter_descriptor_preserve_source;
    logic [31:0] adapter_descriptor_weight_base;
    logic [15:0] adapter_descriptor_weight_records;
    logic [14:0] adapter_descriptor_bias_base;
    logic [5:0] adapter_descriptor_tiles;
    logic [4:0] adapter_descriptor_tail;
    logic [15:0] adapter_descriptor_raw_flags;

    logic weighted_done_seen_q;
    logic operand_done_seen_q;
    logic attention_done_seen_q;
    logic gap_done_seen_q;
    logic weighted_done_now;
    logic operand_done_now;
    logic attention_done_now;
    logic gap_done_now;
    logic weighted_completion_cert;
    logic weighted_tiles_account_ok;
    logic weighted_retire_coissue;

    logic [15:0] descriptor_expected_batches_q;
    // Both per-descriptor counters start at zero and increment only below
    // their 16-bit expected count. Thus 0 <= count <= 65535 is inductive,
    // including excess-input fault cases; no legal or malformed increment
    // can overflow this width. Aggregate public 64-bit counters stay intact.
    (* extract_enable = "no" *) logic [15:0] descriptor_batches_q;
    logic [5:0] weighted_expected_tile_q;
    logic [CHANNEL_W-1:0] weighted_expected_output_base_q;
    logic [POS_W-1:0] weighted_expected_position_q;
    logic weighted_expected_context_q;
    logic [PE_COUNT-1:0] weighted_expected_mask;
    logic weighted_batch_metadata_ok;
    logic weighted_batch_fire;
    logic head_batch_fire;

    logic [5:0] attention_tile_count_q;
    logic [5:0] attention_last_tile_q;
    logic [4:0] attention_tail_count_q;
    logic [15:0] attention_expected_batches_q;
    (* extract_enable = "no" *) logic [15:0] attention_descriptor_batches_q;
    logic [5:0] attention_expected_tile_q;
    logic [CHANNEL_W-1:0] attention_expected_output_base_q;
    logic [POS_W-1:0] attention_expected_position_q;
    logic [PE_COUNT-1:0] attention_expected_mask;
    logic attention_batch_metadata_ok;
    logic attention_out_fire;

    // Eight P24 GAP batches are sufficient for the 192-channel head input.
    logic [PE_COUNT*3-1:0] gap_spike_buffer_q [0:7];
    logic [3:0] gap_buffer_count_q;
    logic [2:0] gap_preload_index_q;
    logic gap_capture_enable_q;
    logic gap_out_metadata_ok;
    logic gap_out_fire;

    // One held head batch is serialized over at most 24 cycles.  A one-entry
    // elastic dispatch register cuts the variable packed-vector slice from
    // the five-parallel-comparator online Top-5 reducer.  The register can be
    // popped and replaced in the same cycle, so the normal scalar path keeps
    // II=1 while a stalled external consumer sees a stable payload.
    logic head_batch_valid_q;
    logic [CHANNEL_W-1:0] head_batch_base_q;
    logic [PE_COUNT*32-1:0] head_batch_value_q;
    logic [4:0] head_batch_lane_q;
    logic [4:0] head_batch_lane_count_q;
    logic head_dispatch_valid_q;
    logic [9:0] head_dispatch_index_q;
    logic signed [31:0] head_dispatch_logit_q;
    logic head_dispatch_ready;
    logic head_dispatch_push;
    logic logit_fire;
    logic top5_in_ready;
    logic top5_fault;
    logic [9:0] top5_accepted_logits;
    logic [63:0] top5_completed_frames;
    logic top5_result_fire;

    integer reset_gap_i;

    function automatic logic [PE_COUNT-1:0] low_lane_mask(
        input logic [4:0] lane_count
    );
        integer lane;
        begin
            low_lane_mask = '0;
            for (lane = 0; lane < PE_COUNT; lane = lane + 1)
                if (lane < lane_count)
                    low_lane_mask[lane] = 1'b1;
        end
    endfunction

    function automatic logic [CHANNEL_W-1:0] tile_output_base(
        input logic [5:0] tile
    );
        begin
            tile_output_base = CHANNEL_W'((tile << 4) + (tile << 3));
        end
    endfunction

    v5_p24_transformer_program_adapter #(
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),.ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23)) u_program_adapter (
        .winograd_layer_enable(winograd_layer_enable),
        .program_index(current_program_index),
        .descriptor_valid(adapter_descriptor_valid),
        .weighted_eligible(adapter_descriptor_weighted),
        .attention_op(adapter_descriptor_attention),
        .gap_op(adapter_descriptor_gap),
        .head_op(adapter_descriptor_head),
        .normal_result_route(adapter_descriptor_normal),
        .q_result_route(adapter_descriptor_q),
        .k_result_route(adapter_descriptor_k),
        .v_result_route(adapter_descriptor_v),
        .source_layer_index(adapter_descriptor_source_layer),
        .op_class(adapter_descriptor_op_class),
        .stage_id(adapter_descriptor_stage),
        .block_id(adapter_descriptor_block),
        .in_h(adapter_descriptor_in_h),
        .in_w(adapter_descriptor_in_w),
        .out_h(adapter_descriptor_out_h),
        .out_w(adapter_descriptor_out_w),
        .position_count(adapter_descriptor_positions),
        .in_channels(adapter_descriptor_in_channels),
        .out_channels(adapter_descriptor_out_channels),
        .kernel_size(adapter_descriptor_kernel),
        .stride(adapter_descriptor_stride),
        .padding(adapter_descriptor_padding),
        .group_count(adapter_descriptor_groups),
        .input_channel_shift(adapter_descriptor_input_shift),
        .output_shift(adapter_descriptor_output_shift),
        .linear_mode(adapter_descriptor_linear),
        .depthwise(adapter_descriptor_depthwise),
        .residual_add(adapter_descriptor_residual),
        .save_identity(adapter_descriptor_save_identity),
        .promote_swap(adapter_descriptor_promote_swap),
        .preserve_source(adapter_descriptor_preserve_source),
        .legacy_weight_base_record(adapter_descriptor_weight_base),
        .weight_record_count(adapter_descriptor_weight_records),
        .compact_bias_base_row(adapter_descriptor_bias_base),
        .p24_tile_count(adapter_descriptor_tiles),
        .p24_tail_count(adapter_descriptor_tail),
        .raw_flags(adapter_descriptor_raw_flags)
    );

    always_comb begin
        state = 5'd31;
        case (1'b1)
            state_oh_q[B_IDLE]:                state = 5'd0;
            state_oh_q[B_DESCRIPTOR]:          state = 5'd1;
            state_oh_q[B_GAP_FRAME_BEGIN]:     state = 5'd2;
            state_oh_q[B_OPERAND_LOAD_BEGIN]:  state = 5'd3;
            state_oh_q[B_WEIGHTED_START]:      state = 5'd4;
            state_oh_q[B_WEIGHTED_RUN]:        state = 5'd5;
            state_oh_q[B_ATTENTION_START]:     state = 5'd6;
            state_oh_q[B_ATTENTION_RUN]:       state = 5'd7;
            state_oh_q[B_ATTENTION_SWAP_REQ]:  state = 5'd8;
            state_oh_q[B_ATTENTION_SWAP_WAIT]: state = 5'd9;
            state_oh_q[B_GAP_WAIT]:            state = 5'd10;
            state_oh_q[B_GAP_PRELOAD]:         state = 5'd11;
            state_oh_q[B_GAP_SWAP_REQ]:        state = 5'd12;
            state_oh_q[B_GAP_SWAP_WAIT]:       state = 5'd13;
            state_oh_q[B_ADVANCE]:             state = 5'd14;
            state_oh_q[B_DONE]:                state = 5'd15;
            state_oh_q[B_NEXT_DESCRIPTOR]:     state = 5'd16;
            state_oh_q[B_DESCRIPTOR_DISPATCH]: state = 5'd17;
            default:                           state = 5'd31;
        endcase
    end
    assign fault = fault_q;
    assign busy = !state_oh_q[B_IDLE] && !state_oh_q[B_FAULT];
    assign current_op_class = descriptor_valid ? descriptor_op_class : 4'd0;
    assign child_fault_any = weighted_fault || operand_fault ||
                             attention_fault || gap_fault || top5_fault ||
                             (legacy_or_demand_ddr_requests != 0);
    assign local_child_fault_any = operand_fault || attention_fault ||
        gap_fault || top5_fault || (legacy_or_demand_ddr_requests != 0);
    assign local_endpoint_fault = endpoint_fault_q || local_child_fault_any;

    assign child_clear_all_ready = weighted_clear_ready &&
        attention_clear_ready && gap_clear_ready;
    assign clear_state_safe = state_oh_q[B_IDLE] ||
                              state_oh_q[B_FAULT];
    assign clear_ready = rst_n && clear_state_safe &&
        child_clear_all_ready;
    assign clear_fire = clear && clear_ready;
    assign start_ready = rst_n && !clear && !fault_q && top5_in_ready &&
                         state_oh_q[B_IDLE] && !child_fault_any;
    assign start_fire = start_valid && start_ready;
    assign runtime_range_valid =
        (runtime_first_program_index <= runtime_last_program_index) &&
        (runtime_last_program_index <= 7'(LAST_PROGRAM_INDEX)) &&
        (runtime_generation != 8'd0) &&
        (runtime_expect_result ==
         (runtime_last_program_index == 7'(LAST_PROGRAM_INDEX))) &&
        (!runtime_p3_external_source ||
         ((runtime_first_program_index >= 7'd4) &&
          (runtime_first_program_index <= 7'd6) &&
          (runtime_last_program_index == runtime_first_program_index))) &&
        ((runtime_resident_consumer_count == 2'd1) ||
         ((runtime_resident_consumer_count == 2'd2) &&
          (runtime_first_program_index >= 7'd4) &&
          (runtime_first_program_index <= 7'd6) &&
          (runtime_last_program_index == runtime_first_program_index) &&
          (runtime_context_slot == 1'b0) &&
          runtime_p3_external_source && !runtime_expect_result));

    // In the production composition clear is already an accepted pulse, so
    // bypassing the duplicate state decode removes state_q -> child BRAM EN/
    // WE paths.  Constant parameter folding leaves the standalone behavior
    // bit-for-bit unchanged.
    assign weighted_clear = clear &&
        ((CLEAR_INPUT_PREQUALIFIED != 0) || clear_state_safe);
    assign operand_clear = weighted_clear;
    assign attention_clear = weighted_clear;
    assign gap_clear = weighted_clear;

    // Direct weighted-layer descriptor mapping.
    assign weighted_start_valid = state_oh_q[B_WEIGHTED_START] && !fault_q;
    assign weighted_program_index = descriptor_program_index_q;
    assign weighted_source_layer_index = descriptor_source_layer;
    assign weighted_stage_id = descriptor_stage;
    assign weighted_block_id = descriptor_block;
    assign weighted_position_count = descriptor_positions;
    assign weighted_in_h = descriptor_in_h;
    assign weighted_in_w = descriptor_in_w;
    assign weighted_out_h = descriptor_out_h;
    assign weighted_out_w = descriptor_out_w;
    assign weighted_in_channels = descriptor_in_channels;
    assign weighted_in_channel_shift = descriptor_input_shift;
    assign weighted_group_count = descriptor_groups;
    assign weighted_kernel_size = descriptor_kernel;
    assign weighted_stride = descriptor_stride;
    assign weighted_padding = descriptor_padding;
    assign weighted_linear_mode = descriptor_linear;
    assign weighted_depthwise = descriptor_depthwise;
    assign weighted_output_tile_base = 6'd0;
    assign weighted_output_channels = descriptor_out_channels;
    assign weighted_weight_payload_base = weight_payload_base;
    assign weighted_bias_payload_base = bias_payload_base;
    assign weighted_weight_legacy_base = {32'd0, descriptor_weight_base};
    assign weighted_bias_base_row = {49'd0, descriptor_bias_base};
    assign weighted_output_shift = descriptor_output_shift;
    assign weighted_residual_add = descriptor_residual;
    // idx81 terminates the spatial frame into GAP.  Its residual identity is
    // read, but no later operator consumes a newly saved identity epoch.
    // Registered equivalent of the legacy audit expression
    // (current_program_index != 7'd81); no live ROM index bypass is present.
    assign weighted_save_identity = descriptor_save_identity &&
                                    !descriptor_is_idx81_q;
    assign weighted_external_route = descriptor_q || descriptor_k ||
                                      descriptor_v || descriptor_head ||
                                      descriptor_is_idx81_q;
    assign weighted_external_activation_source =
        descriptor_is_idx0_q ||
        (((descriptor_program_index_q >= 7'd4) &&
          (descriptor_program_index_q <= 7'd6)) &&
         run_p3_external_source_q);
    assign weighted_gap_tee_enable = descriptor_is_idx81_q;
    assign weighted_context_slot = run_context_slot_q;
    assign weighted_resident_consumer_count =
        run_resident_consumer_count_q;
    assign weighted_generation = run_generation_q;
    assign weighted_tile_tag_base =
        {3'd0, descriptor_program_index_q, 6'd0};
    assign weighted_p24_tile_count = descriptor_tiles;
    assign weighted_p24_tail_count = descriptor_tail;

    assign operand_load_begin_valid =
        state_oh_q[B_OPERAND_LOAD_BEGIN] && !fault_q;
    assign operand_load_mode = descriptor_q ? 2'd0 :
                               descriptor_k ? 2'd1 : 2'd2;
    assign operand_load_channels = descriptor_out_channels;
    assign operand_load_dk = (descriptor_stage == 3'd3) ? 5'd16 : 5'd24;
    assign operand_load_dv = (descriptor_stage == 3'd3) ? 7'd64 : 7'd96;
    assign operand_load_context_slot = run_context_slot_q;
    assign operand_load_context_count = run_resident_consumer_count_q;
    assign operand_load_generation = run_generation_q;
    assign operand_load_batch_context = weighted_batch_context_slot;

    assign attention_start_valid =
        state_oh_q[B_ATTENTION_START] && !fault_q;
    assign attention_cfg_dk =
        (descriptor_stage == 3'd3) ? 5'd16 : 5'd24;
    assign attention_cfg_dv =
        (descriptor_stage == 3'd3) ? 7'd64 : 7'd96;
    assign attention_cfg_scale_num =
        (descriptor_stage == 3'd3) ? 6'd32 : 6'd26;
    assign attention_cfg_context_slot = run_context_slot_q;
    assign attention_cfg_generation = run_generation_q;

    assign gap_frame_begin_valid =
        state_oh_q[B_GAP_FRAME_BEGIN] && !fault_q;

    always_comb begin
        if (weighted_expected_tile_q == descriptor_last_tile_q)
            weighted_expected_mask = low_lane_mask(descriptor_tail);
        else
            weighted_expected_mask = {PE_COUNT{1'b1}};
        weighted_batch_metadata_ok =
            (weighted_batch_context_slot ==
             weighted_expected_context_q) &&
            (weighted_batch_position == weighted_expected_position_q) &&
            (weighted_batch_output_base ==
             weighted_expected_output_base_q) &&
            (weighted_batch_pe_mask == weighted_expected_mask);

        if ({1'b0, attention_out_tile} == attention_last_tile_q)
            attention_expected_mask =
                low_lane_mask(attention_tail_count_q);
        else
            attention_expected_mask = {PE_COUNT{1'b1}};
        attention_batch_metadata_ok =
            (attention_out_position < POS_W'(POSITIONS)) &&
            ({1'b0, attention_out_tile} <= attention_last_tile_q) &&
            (attention_out_output_base == tile_output_base({1'b0, attention_out_tile})) &&
            (attention_out_pe_mask == attention_expected_mask);

        gap_out_metadata_ok =
            (gap_out_output_base ==
             tile_output_base({2'd0, gap_buffer_count_q})) &&
            (gap_out_pe_mask == {PE_COUNT{1'b1}});
    end

    // Batch route mux.  Only the selected local consumer can apply
    // backpressure to the weighted child.
    always_comb begin
        weighted_batch_ready = 1'b0;
        operand_load_batch_valid = 1'b0;
        operand_load_batch_position = weighted_batch_position;
        operand_load_batch_output_base = weighted_batch_output_base;
        operand_load_batch_pe_mask = weighted_batch_pe_mask;
        operand_load_batch_spike = weighted_batch_spike_q0;
        gap_in_valid = 1'b0;
        gap_in_position = weighted_batch_position;
        gap_in_output_base = weighted_batch_output_base;
        gap_in_pe_mask = weighted_batch_pe_mask;
        gap_in_value_q6 = weighted_batch_value_q6;

        if (state_oh_q[B_WEIGHTED_RUN] &&
            (descriptor_q || descriptor_k || descriptor_v)) begin
            operand_load_batch_valid = weighted_batch_valid;
            weighted_batch_ready = operand_load_batch_ready;
        end else if (state_oh_q[B_WEIGHTED_RUN] &&
                     descriptor_is_idx81_q) begin
            gap_in_valid = weighted_batch_valid;
            weighted_batch_ready = gap_in_ready;
        end else if (state_oh_q[B_WEIGHTED_RUN] && descriptor_head) begin
            weighted_batch_ready = !head_batch_valid_q;
        end
    end

    assign weighted_batch_fire = weighted_batch_valid &&
                                 weighted_batch_ready;
    wire weighted_batch_bad_offer_c =
        state_oh_q[B_WEIGHTED_RUN] && weighted_batch_valid &&
        (!weighted_batch_metadata_ok ||
         (descriptor_batches_q >= descriptor_expected_batches_q));
    // This is the head route's exact ready/valid rendezvous, expressed
    // directly so the wide held payload does not inherit the route-mux ready
    // cone.  The simulation contract below proves it remains equivalent to
    // the canonical weighted handshake whenever the head route is selected.
    assign head_batch_fire = weighted_batch_valid &&
                             state_oh_q[B_WEIGHTED_RUN] &&
                             descriptor_head && !head_batch_valid_q;

    // Attention writes directly into the inactive activation epoch.  GAP
    // uses the same port only after its eight outputs have been buffered.
    always_comb begin
        activation_preload_wr_valid = 1'b0;
        activation_preload_wr_position = '0;
        activation_preload_wr_tile = '0;
        activation_preload_wr_valid_lanes = '0;
        activation_preload_wr_data = '0;
        activation_preload_swap_valid = 1'b0;
        attention_out_ready = 1'b0;

        if (state_oh_q[B_ATTENTION_RUN]) begin
            activation_preload_wr_valid = attention_out_valid;
            activation_preload_wr_position = attention_out_position;
            activation_preload_wr_tile =
                TILE_W'(attention_out_tile);
            activation_preload_wr_valid_lanes =
                (attention_out_pe_mask == {PE_COUNT{1'b1}}) ?
                5'd24 : 5'd8;
            activation_preload_wr_data = attention_out_spike;
            attention_out_ready = activation_preload_wr_ready;
        end else if (state_oh_q[B_GAP_PRELOAD]) begin
            activation_preload_wr_valid = 1'b1;
            activation_preload_wr_position = '0;
            activation_preload_wr_tile = TILE_W'(gap_preload_index_q);
            activation_preload_wr_valid_lanes = 5'd24;
            activation_preload_wr_data =
                gap_spike_buffer_q[gap_preload_index_q];
        end

        if (state_oh_q[B_ATTENTION_SWAP_REQ] ||
            state_oh_q[B_GAP_SWAP_REQ])
            activation_preload_swap_valid = 1'b1;
    end

    assign attention_out_fire = attention_out_valid && attention_out_ready;
    assign gap_out_ready = gap_capture_enable_q &&
                           (gap_buffer_count_q < 4'd8) && !fault_q;
    assign gap_out_fire = gap_out_valid && gap_out_ready;

    // The count owns committed GAP slots. Capture only the next unowned
    // slot, independent of metadata, child faults, and ready/valid routing.
    // The original validated handshake below alone advances the count.
    // Once all eight slots are owned, every payload is held for preload.
    always_ff @(posedge clk) begin
        if (gap_buffer_count_q < 4'd8)
            gap_spike_buffer_q[gap_buffer_count_q[2:0]] <= gap_out_spike_q0;
    end


    assign logit_valid = head_dispatch_valid_q && !fault_q && top5_in_ready;
    assign logit_index = head_dispatch_index_q;
    assign logit_q6 = head_dispatch_logit_q;
    assign logit_fire = logit_valid && logit_ready;
    assign head_dispatch_ready = !head_dispatch_valid_q || logit_fire;
    assign head_dispatch_push = head_batch_valid_q && head_dispatch_ready;
    assign top5_result_fire = top5_valid && top5_ready;

    v5_p24_top5_reducer #(
        .CLASS_COUNT(1000), .INDEX_W(10), .LOGIT_W(32)
    ) u_top5_reducer (
        .clk(clk), .rst_n(rst_n), .clear(clear_fire),
        .in_valid(logit_fire), .in_ready(top5_in_ready),
        .in_index(logit_index), .in_logit(logit_q6),
        .in_last(logit_index == 10'd999),
        .result_valid(top5_valid), .result_ready(top5_ready),
        .top5_indices(top5_indices), .top5_logits(top5_logits),
        .busy(), .fault(top5_fault),
        .accepted_logits(top5_accepted_logits),
        .completed_frames(top5_completed_frames)
    );

    assign weighted_done_now = weighted_done_seen_q || weighted_done;
    assign operand_done_now = operand_done_seen_q || operand_load_done;
    assign attention_done_now = attention_done_seen_q || attention_done;
    assign gap_done_now = gap_done_seen_q || gap_done;

    // A weighted descriptor may retire only after every consumer-specific
    // completion condition is certified.  Keeping this predicate explicit
    // makes the G3 co-issue path use exactly the same safety boundary as the
    // legacy S_ADVANCE path.
    always_comb begin
        if (descriptor_q || descriptor_k || descriptor_v) begin
            weighted_completion_cert =
                weighted_done_now && operand_done_now &&
                (descriptor_batches_q == descriptor_expected_batches_q);
        end else if (descriptor_is_idx81_q) begin
            weighted_completion_cert =
                weighted_done_now &&
                (descriptor_batches_q == descriptor_expected_batches_q);
        end else if (descriptor_head) begin
            weighted_completion_cert =
                weighted_done_now && !head_batch_valid_q &&
                !head_dispatch_valid_q &&
                (descriptor_batches_q == 16'd42) &&
                (head_batches_sat_q == 7'd42) &&
                (head_logits_sat_q == 11'd1000) &&
                top5_result_fire;
        end else begin
            weighted_completion_cert = weighted_done_now;
        end
    end

    assign weighted_tiles_account_ok =
        descriptor_head ?
            (weighted_tiles_completed == 64'd42) :
            (weighted_tiles_completed == 64'(descriptor_tiles));
    assign weighted_retire_coissue =
        (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
        state_oh_q[B_WEIGHTED_RUN] &&
        weighted_completion_cert && weighted_tiles_account_ok;

    assign activation_demand_ddr_requests = 64'd0;
    assign legacy_or_demand_ddr_requests =
        weighted_legacy_demand_ddr_requests +
        operand_legacy_ddr_requests + attention_legacy_ddr_requests +
        gap_legacy_ddr_requests;

    // Held head data is reachable only while head_batch_valid_q is set.  Its
    // accepted-beat write therefore has no reset/clear/child-fault selector:
    // those control paths invalidate the token, and a coincident final write
    // is unreachable.  Keeping this payload in its own process also prevents
    // the common metadata/fault and route-mux ready cones from entering the
    // wide packed-vector clock enable.
    always_ff @(posedge clk) begin : head_batch_payload_capture
        if (head_batch_fire) begin
            head_batch_base_q <= weighted_batch_output_base;
            head_batch_value_q <= weighted_batch_value_q6;
            head_batch_lane_count_q <=
                (weighted_batch_pe_mask == {PE_COUNT{1'b1}}) ?
                5'd24 : 5'd16;
        end
    end

    // Sampling a free dispatch slot does not publish a logit. The original
    // valid-token process below retains reset, clear and child-fault priority.
    // A visible stalled payload is held; an accepted token has the same index
    // and lane value on the same cycle as before. Wide data no longer inherits
    // the combinational child-fault tree through its clock enable.
    always_ff @(posedge clk) begin : head_dispatch_payload_capture
        if (head_dispatch_ready) begin
            head_dispatch_index_q <= head_batch_base_q + head_batch_lane_q;
            head_dispatch_logit_q <= $signed(head_batch_value_q[
                head_batch_lane_q*32 +: 32]);
        end
    end

    always_comb begin : supervisor_state_next
        state_oh_d = state_oh_q;
        if (clear_fire) begin
            state_oh_d = OH_IDLE;
        end else if (child_fault_any) begin
            state_oh_d = OH_FAULT;
        end else begin
            if (gap_out_fire && !gap_out_metadata_ok)
                state_oh_d = OH_FAULT;
            if (weighted_batch_bad_offer_c && weighted_batch_ready)
                state_oh_d = OH_FAULT;
            if (attention_out_fire &&
                (!attention_batch_metadata_ok ||
                 (attention_descriptor_batches_q >=
                  attention_expected_batches_q)))
                state_oh_d = OH_FAULT;
            if (logit_fire && (logit_index != head_logits[9:0]))
                state_oh_d = OH_FAULT;

            unique case (1'b1)
                state_oh_q[B_IDLE]: begin
                    if (start_fire)
                        state_oh_d = runtime_range_valid ?
                            OH_DESCRIPTOR : OH_FAULT;
                end
                state_oh_q[B_DESCRIPTOR]: begin
                    if (!adapter_descriptor_valid ||
                        (current_program_index >= 7'd84))
                        state_oh_d = OH_FAULT;
                    else
                        state_oh_d = OH_DESCRIPTOR_DISPATCH;
                end
                state_oh_q[B_DESCRIPTOR_DISPATCH]: begin
                    if (!descriptor_valid) begin
                        state_oh_d = OH_FAULT;
                    end else if (descriptor_weighted) begin
                        if (descriptor_q || descriptor_k || descriptor_v)
                            state_oh_d = OH_OPERAND_LOAD_BEGIN;
                        else if (descriptor_is_idx81_q)
                            state_oh_d = OH_GAP_FRAME_BEGIN;
                        else
                            state_oh_d = OH_WEIGHTED_START;
                    end else if (descriptor_attention) begin
                        state_oh_d = OH_ATTENTION_START;
                    end else if (descriptor_gap) begin
                        if (!descriptor_is_idx82_q || !gap_capture_enable_q)
                            state_oh_d = OH_FAULT;
                        else
                            state_oh_d = OH_GAP_WAIT;
                    end else begin
                        state_oh_d = OH_FAULT;
                    end
                end
                state_oh_q[B_GAP_FRAME_BEGIN]: begin
                    if (gap_frame_begin_valid && gap_frame_begin_ready)
                        state_oh_d = OH_WEIGHTED_START;
                end
                state_oh_q[B_OPERAND_LOAD_BEGIN]: begin
                    if (operand_load_begin_valid && operand_load_begin_ready)
                        state_oh_d = OH_WEIGHTED_START;
                end
                state_oh_q[B_WEIGHTED_START]: begin
                    if (weighted_start_valid && weighted_start_ready)
                        state_oh_d = OH_WEIGHTED_RUN;
                end
                state_oh_q[B_WEIGHTED_RUN]: begin
                    if (weighted_completion_cert) begin
                        if (!weighted_tiles_account_ok)
                            state_oh_d = OH_FAULT;
                        else if (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0)
                            state_oh_d = descriptor_is_last_q ?
                                OH_DONE : OH_NEXT_DESCRIPTOR;
                        else
                            state_oh_d = OH_ADVANCE;
                    end
                end
                state_oh_q[B_ATTENTION_START]: begin
                    if (attention_start_valid && attention_start_ready)
                        state_oh_d = OH_ATTENTION_RUN;
                end
                state_oh_q[B_ATTENTION_RUN]: begin
                    if (attention_done_now &&
                        (attention_descriptor_batches_q ==
                         attention_expected_batches_q))
                        state_oh_d = OH_ATTENTION_SWAP_REQ;
                end
                state_oh_q[B_ATTENTION_SWAP_REQ]: begin
                    if (activation_preload_swap_valid &&
                        activation_preload_swap_ready)
                        state_oh_d = activation_preload_swap_done ?
                            OH_ADVANCE : OH_ATTENTION_SWAP_WAIT;
                end
                state_oh_q[B_ATTENTION_SWAP_WAIT]: begin
                    if (activation_preload_swap_done)
                        state_oh_d = OH_ADVANCE;
                end
                state_oh_q[B_GAP_WAIT]: begin
                    if (gap_done_now && (gap_buffer_count_q == 4'd8))
                        state_oh_d = OH_GAP_PRELOAD;
                end
                state_oh_q[B_GAP_PRELOAD]: begin
                    if (activation_preload_wr_valid &&
                        activation_preload_wr_ready &&
                        (gap_preload_index_q == 3'd7))
                        state_oh_d = OH_GAP_SWAP_REQ;
                end
                state_oh_q[B_GAP_SWAP_REQ]: begin
                    if (activation_preload_swap_valid &&
                        activation_preload_swap_ready)
                        state_oh_d = activation_preload_swap_done ?
                            OH_ADVANCE : OH_GAP_SWAP_WAIT;
                end
                state_oh_q[B_GAP_SWAP_WAIT]: begin
                    if (activation_preload_swap_done)
                        state_oh_d = OH_ADVANCE;
                end
                state_oh_q[B_ADVANCE]: begin
                    state_oh_d = descriptor_is_last_q ?
                        OH_DONE : OH_NEXT_DESCRIPTOR;
                end
                state_oh_q[B_NEXT_DESCRIPTOR]: begin
                    state_oh_d = OH_DESCRIPTOR;
                end
                state_oh_q[B_DONE]: begin
                    state_oh_d = OH_IDLE;
                end
                state_oh_q[B_FAULT]: begin
                    state_oh_d = OH_FAULT;
                end
                default: begin
                    state_oh_d = OH_FAULT;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin : supervisor_state_reg
        if (!rst_n)
            state_oh_q <= OH_IDLE;
        else
            state_oh_q <= state_oh_d;
    end

    always_ff @(posedge clk) begin : supervisor_control
        done <= 1'b0;
        descriptor_retired <= 1'b0;
        top1_valid <= 1'b0;

        if (!rst_n) begin
            fault_q <= 1'b0;
            endpoint_fault_q <= 1'b0;
            current_program_index <= '0;
            run_first_program_index_q <= '0;
            run_last_program_index_q <= 7'(LAST_PROGRAM_INDEX);
            run_context_slot_q <= 1'b0;
            run_expect_result_q <= 1'b1;
            run_p3_external_source_q <= 1'b0;
            run_resident_consumer_count_q <= 2'd1;
            run_generation_q <= 8'd0;
            descriptor_valid <= 1'b0;
            descriptor_is_idx0_q <= 1'b0;
            descriptor_is_idx81_q <= 1'b0;
            descriptor_is_idx82_q <= 1'b0;
            descriptor_is_last_q <= 1'b0;
            weighted_done_seen_q <= 1'b0;
            operand_done_seen_q <= 1'b0;
            attention_done_seen_q <= 1'b0;
            gap_done_seen_q <= 1'b0;
            descriptor_expected_batches_q <= '0;
            descriptor_batches_q <= '0;
            weighted_expected_tile_q <= '0;
            weighted_expected_output_base_q <= '0;
            weighted_expected_position_q <= '0;
            weighted_expected_context_q <= 1'b0;
            attention_tile_count_q <= '0;
            attention_last_tile_q <= 6'h3f;
            attention_tail_count_q <= '0;
            attention_expected_batches_q <= '0;
            attention_descriptor_batches_q <= '0;
            attention_expected_tile_q <= '0;
            attention_expected_output_base_q <= '0;
            attention_expected_position_q <= '0;
            gap_buffer_count_q <= '0;
            gap_preload_index_q <= '0;
            gap_capture_enable_q <= 1'b0;
            head_batch_valid_q <= 1'b0;
            head_batch_lane_q <= '0;
            head_dispatch_valid_q <= 1'b0;
            top1_index <= '0;
            top1_logit_q6 <= '0;
            retired_descriptors <= '0;
            weighted_descriptors <= '0;
            normal_weighted_descriptors <= '0;
            q_descriptors <= '0;
            k_descriptors <= '0;
            v_descriptors <= '0;
            attention_descriptors <= '0;
            gap_descriptors <= '0;
            head_descriptors <= '0;
            weighted_tiles <= '0;
            attention_starts <= '0;
            gap_starts <= '0;
            head_starts <= '0;
            external_activation_starts <= '0;
            qkv_batches <= '0;
            attention_batches <= '0;
            gap_input_batches <= '0;
            gap_output_batches <= '0;
            head_batches <= '0;
            head_logits <= '0;
            head_batches_sat_q <= '0;
            head_logits_sat_q <= '0;
            activation_swaps <= '0;
            compact_axi_read_commands <= '0;
            compact_axi_read_beats <= '0;
        end else if (clear_fire) begin
            fault_q <= 1'b0;
            endpoint_fault_q <= 1'b0;
            current_program_index <= '0;
            run_first_program_index_q <= '0;
            run_last_program_index_q <= 7'(LAST_PROGRAM_INDEX);
            run_context_slot_q <= 1'b0;
            run_expect_result_q <= 1'b1;
            run_p3_external_source_q <= 1'b0;
            run_resident_consumer_count_q <= 2'd1;
            run_generation_q <= 8'd0;
            descriptor_valid <= 1'b0;
            descriptor_is_idx0_q <= 1'b0;
            descriptor_is_idx81_q <= 1'b0;
            descriptor_is_idx82_q <= 1'b0;
            descriptor_is_last_q <= 1'b0;
            weighted_done_seen_q <= 1'b0;
            operand_done_seen_q <= 1'b0;
            attention_done_seen_q <= 1'b0;
            gap_done_seen_q <= 1'b0;
            gap_capture_enable_q <= 1'b0;
            gap_buffer_count_q <= '0;
            gap_preload_index_q <= '0;
            head_batch_valid_q <= 1'b0;
            head_dispatch_valid_q <= 1'b0;
            retired_descriptors <= '0;
            weighted_descriptors <= '0;
            normal_weighted_descriptors <= '0;
            q_descriptors <= '0;
            k_descriptors <= '0;
            v_descriptors <= '0;
            attention_descriptors <= '0;
            gap_descriptors <= '0;
            head_descriptors <= '0;
            weighted_tiles <= '0;
            attention_starts <= '0;
            gap_starts <= '0;
            head_starts <= '0;
            external_activation_starts <= '0;
            qkv_batches <= '0;
            attention_batches <= '0;
            gap_input_batches <= '0;
            gap_output_batches <= '0;
            head_batches <= '0;
            head_logits <= '0;
            head_batches_sat_q <= '0;
            head_logits_sat_q <= '0;
            activation_swaps <= '0;
            compact_axi_read_commands <= '0;
            compact_axi_read_beats <= '0;
            top1_index <= '0;
            top1_logit_q6 <= '0;
        end else if (child_fault_any) begin
            fault_q <= 1'b1;
            if (local_child_fault_any)
                endpoint_fault_q <= 1'b1;
            head_batch_valid_q <= 1'b0;
            head_dispatch_valid_q <= 1'b0;
        end else begin
            if (state_oh_q[B_WEIGHTED_RUN] && weighted_done)
                weighted_done_seen_q <= 1'b1;
            if (state_oh_q[B_WEIGHTED_RUN] && operand_load_done)
                operand_done_seen_q <= 1'b1;
            if (state_oh_q[B_ATTENTION_RUN] && attention_done)
                attention_done_seen_q <= 1'b1;
            if (gap_capture_enable_q && gap_done)
                gap_done_seen_q <= 1'b1;

            if (gap_out_fire) begin
                if (!gap_out_metadata_ok) begin
                    fault_q <= 1'b1;
                    endpoint_fault_q <= 1'b1;
                end else begin
                    gap_buffer_count_q <= gap_buffer_count_q + 1'b1;
                    gap_output_batches <= gap_output_batches + 64'd1;
                end
            end

            // Keep the head control token on the original validated-commit
            // contract.  The payload process above may capture on a malformed
            // or fault-coincident handshake, but this block cannot publish it
            // unless the same metadata/count checks that guarded the original
            // nested write succeed.
            if (head_batch_fire) begin
                if (weighted_batch_metadata_ok &&
                    (descriptor_batches_q <
                     descriptor_expected_batches_q)) begin
                    head_batch_valid_q <= 1'b1;
                    head_batch_lane_q <= '0;
                    head_batches <= head_batches + 64'd1;
                    if (head_batches_sat_q != 7'd63)
                        head_batches_sat_q <= head_batches_sat_q + 7'd1;
                end
            end

            if (weighted_batch_bad_offer_c && weighted_batch_ready) begin
                fault_q <= 1'b1;
                endpoint_fault_q <= 1'b1;
            end else if (weighted_batch_fire) begin
                begin
                    descriptor_batches_q <= descriptor_batches_q + 16'd1;
                    if (descriptor_q || descriptor_k || descriptor_v)
                        qkv_batches <= qkv_batches + 64'd1;
                    if (descriptor_is_idx81_q)
                        gap_input_batches <= gap_input_batches + 64'd1;

                    if (weighted_expected_position_q ==
                        descriptor_positions - 1'b1) begin
                        weighted_expected_position_q <= '0;
                        if ((run_resident_consumer_count_q == 2'd2) &&
                            (weighted_expected_context_q == 1'b0)) begin
                            weighted_expected_context_q <= 1'b1;
                        end else begin
                            weighted_expected_context_q <=
                                run_context_slot_q;
                            weighted_expected_tile_q <=
                                weighted_expected_tile_q + 1'b1;
                            weighted_expected_output_base_q <=
                                (weighted_expected_tile_q == 6'd63) ? '0 :
                                (weighted_expected_output_base_q + CHANNEL_W'(24));
                        end
                    end else begin
                        weighted_expected_position_q <=
                            weighted_expected_position_q + 1'b1;
                    end
                end
            end

            // Registered elastic scalar dispatch.  A simultaneous downstream
            // acceptance and source push replaces the old payload without an
            // empty bubble.  The source lane advances when captured here, not
            // when the downstream reducer eventually accepts the payload.
            if (head_dispatch_push) begin
                head_dispatch_valid_q <= 1'b1;
                if (head_batch_lane_q ==
                    head_batch_lane_count_q - 1'b1) begin
                    head_batch_valid_q <= 1'b0;
                    head_batch_lane_q <= '0;
                end else begin
                    head_batch_lane_q <= head_batch_lane_q + 1'b1;
                end
            end else if (logit_fire) begin
                head_dispatch_valid_q <= 1'b0;
            end

            if (attention_out_fire) begin
                if (!attention_batch_metadata_ok ||
                    (attention_descriptor_batches_q >=
                     attention_expected_batches_q)) begin
                    fault_q <= 1'b1;
                    endpoint_fault_q <= 1'b1;
                end else begin
                    attention_descriptor_batches_q <=
                        attention_descriptor_batches_q + 16'd1;
                    attention_batches <= attention_batches + 64'd1;
                    if (attention_expected_position_q == POSITIONS - 1) begin
                        attention_expected_position_q <= '0;
                        attention_expected_tile_q <=
                            attention_expected_tile_q + 1'b1;
                        attention_expected_output_base_q <=
                            (attention_expected_tile_q == 6'd63) ? '0 :
                            (attention_expected_output_base_q + CHANNEL_W'(24));
                    end else begin
                        attention_expected_position_q <=
                            attention_expected_position_q + 1'b1;
                    end
                end
            end

            if (logit_fire) begin
                if (logit_index != head_logits[9:0]) begin
                    fault_q <= 1'b1;
                    endpoint_fault_q <= 1'b1;
                end else begin
                    head_logits <= head_logits + 64'd1;
                    if (head_logits_sat_q != 11'd1024)
                        head_logits_sat_q <= head_logits_sat_q + 11'd1;
                end
            end

            // The legacy Top-1 is rank zero of the single Top-5 datapath.
            // It pulses only when the backpressured Top-5 result is accepted.
            if (top5_result_fire) begin
                top1_valid <= 1'b1;
                top1_index <= top5_indices[0 +: 10];
                top1_logit_q6 <= $signed(top5_logits[0 +: 32]);
            end

            unique case (1'b1)
                state_oh_q[B_IDLE]: begin
                    if (start_fire) begin
                        fault_q <= 1'b0;
                        endpoint_fault_q <= 1'b0;
                        run_first_program_index_q <=
                            runtime_first_program_index;
                        run_last_program_index_q <=
                            runtime_last_program_index;
                        run_context_slot_q <= runtime_context_slot;
                        run_expect_result_q <= runtime_expect_result;
                        run_p3_external_source_q <=
                            runtime_p3_external_source;
                        run_resident_consumer_count_q <=
                            runtime_resident_consumer_count;
                        run_generation_q <= runtime_generation;
                        current_program_index <=
                            runtime_first_program_index;
                        descriptor_valid <= 1'b0;
                        retired_descriptors <= '0;
                        weighted_descriptors <= '0;
                        normal_weighted_descriptors <= '0;
                        q_descriptors <= '0;
                        k_descriptors <= '0;
                        v_descriptors <= '0;
                        attention_descriptors <= '0;
                        gap_descriptors <= '0;
                        head_descriptors <= '0;
                        weighted_tiles <= '0;
                        attention_starts <= '0;
                        gap_starts <= '0;
                        head_starts <= '0;
                        external_activation_starts <= '0;
                        qkv_batches <= '0;
                        attention_batches <= '0;
                        gap_input_batches <= '0;
                        gap_output_batches <= '0;
                        head_batches <= '0;
                        head_logits <= '0;
                        head_batches_sat_q <= '0;
                        head_logits_sat_q <= '0;
                        activation_swaps <= '0;
                        compact_axi_read_commands <= '0;
                        compact_axi_read_beats <= '0;
                        gap_capture_enable_q <= 1'b0;
                        gap_buffer_count_q <= '0;
                        head_batch_valid_q <= 1'b0;
                        head_dispatch_valid_q <= 1'b0;
                        top1_index <= '0;
                        top1_logit_q6 <= '0;
                        if (!runtime_range_valid) begin
                            // Accept malformed commands so software observes
                            // a deterministic sticky fault rather than an
                            // indefinitely backpressured start transaction.
                            fault_q <= 1'b1;
                            endpoint_fault_q <= 1'b1;
                        end
                    end
                end

                state_oh_q[B_DESCRIPTOR]: begin
                    if (!adapter_descriptor_valid ||
                        (current_program_index >= 7'd84)) begin
                        fault_q <= 1'b1;
                        endpoint_fault_q <= 1'b1;
                    end else begin
                        descriptor_valid <= adapter_descriptor_valid;
                        descriptor_weighted <= adapter_descriptor_weighted;
                        descriptor_attention <= adapter_descriptor_attention;
                        descriptor_gap <= adapter_descriptor_gap;
                        descriptor_head <= adapter_descriptor_head;
                        descriptor_normal <= adapter_descriptor_normal;
                        descriptor_q <= adapter_descriptor_q;
                        descriptor_k <= adapter_descriptor_k;
                        descriptor_v <= adapter_descriptor_v;
                        descriptor_source_layer <=
                            adapter_descriptor_source_layer;
                        descriptor_op_class <= adapter_descriptor_op_class;
                        descriptor_stage <= adapter_descriptor_stage;
                        descriptor_block <= adapter_descriptor_block;
                        descriptor_in_h <= adapter_descriptor_in_h;
                        descriptor_in_w <= adapter_descriptor_in_w;
                        descriptor_out_h <= adapter_descriptor_out_h;
                        descriptor_out_w <= adapter_descriptor_out_w;
                        descriptor_positions <= adapter_descriptor_positions;
                        descriptor_in_channels <=
                            adapter_descriptor_in_channels;
                        descriptor_out_channels <=
                            adapter_descriptor_out_channels;
                        descriptor_kernel <= adapter_descriptor_kernel;
                        descriptor_stride <= adapter_descriptor_stride;
                        descriptor_padding <= adapter_descriptor_padding;
                        descriptor_groups <= adapter_descriptor_groups;
                        descriptor_input_shift <=
                            adapter_descriptor_input_shift;
                        descriptor_output_shift <=
                            adapter_descriptor_output_shift;
                        descriptor_linear <= adapter_descriptor_linear;
                        descriptor_depthwise <= adapter_descriptor_depthwise;
                        descriptor_residual <= adapter_descriptor_residual;
                        descriptor_save_identity <=
                            adapter_descriptor_save_identity;
                        descriptor_promote_swap <=
                            adapter_descriptor_promote_swap;
                        descriptor_preserve_source <=
                            adapter_descriptor_preserve_source;
                        descriptor_weight_base <=
                            adapter_descriptor_weight_base;
                        descriptor_weight_records <=
                            adapter_descriptor_weight_records;
                        descriptor_bias_base <= adapter_descriptor_bias_base;
                        descriptor_tiles <= adapter_descriptor_tiles;
                        descriptor_last_tile_q <=
                            adapter_descriptor_tiles - 1'b1;
                        descriptor_tail <= adapter_descriptor_tail;
                        descriptor_raw_flags <=
                            adapter_descriptor_raw_flags;
                        descriptor_program_index_q <= current_program_index;
                        descriptor_is_idx0_q <=
                            (current_program_index == 7'd0);
                        descriptor_is_idx81_q <=
                            (current_program_index == 7'd81);
                        descriptor_is_idx82_q <=
                            (current_program_index == 7'd82);
                        descriptor_is_last_q <=
                            (current_program_index ==
                             run_last_program_index_q);
                    end
                end

                state_oh_q[B_DESCRIPTOR_DISPATCH]: begin
                    if (!descriptor_valid) begin
                        fault_q <= 1'b1;
                        endpoint_fault_q <= 1'b1;
                    end else if (descriptor_weighted) begin
                        // Pre-initialize weighted run trackers before S_WEIGHTED_START
                        // so weighted_start_ready does not drive their CE pins.
                        weighted_done_seen_q <= 1'b0;
                        descriptor_expected_batches_q <=
                            16'(descriptor_positions) *
                            16'(descriptor_tiles) *
                            16'(run_resident_consumer_count_q);
                        weighted_expected_tile_q <= '0;
                        weighted_expected_output_base_q <= '0;
                        weighted_expected_position_q <= '0;
                        weighted_expected_context_q <= run_context_slot_q;
                    end else if (descriptor_attention) begin
                        // Pre-initialize attention run trackers before S_ATTENTION_START
                        // so attention_start_ready does not drive their CE pins.
                        attention_done_seen_q <= 1'b0;
                        attention_expected_tile_q <= '0;
                        attention_expected_output_base_q <= '0;
                        attention_expected_position_q <= '0;
                        if (descriptor_stage == 3'd3) begin
                            attention_tile_count_q <= 6'd22;
                            attention_last_tile_q <= 6'd21;
                            attention_tail_count_q <= 5'd8;
                            attention_expected_batches_q <= 16'd4312;
                        end else begin
                            attention_tile_count_q <= 6'd32;
                            attention_last_tile_q <= 6'd31;
                            attention_tail_count_q <= 5'd24;
                            attention_expected_batches_q <= 16'd6272;
                        end
                    end else if (descriptor_gap) begin
                        if (!descriptor_is_idx82_q ||
                            !gap_capture_enable_q) begin
                            fault_q <= 1'b1;
                            endpoint_fault_q <= 1'b1;
                        end
                    end else begin
                        fault_q <= 1'b1;
                        endpoint_fault_q <= 1'b1;
                    end
                end

                state_oh_q[B_GAP_FRAME_BEGIN]: begin
                    if (gap_frame_begin_valid && gap_frame_begin_ready) begin
                        gap_starts <= gap_starts + 16'd1;
                        gap_capture_enable_q <= 1'b1;
                        gap_done_seen_q <= 1'b0;
                        gap_buffer_count_q <= '0;
                        gap_preload_index_q <= '0;
                    end
                end

                state_oh_q[B_OPERAND_LOAD_BEGIN]: begin
                    if (operand_load_begin_valid &&
                        operand_load_begin_ready) begin
                        operand_done_seen_q <= 1'b0;
                    end
                end

                state_oh_q[B_WEIGHTED_START]: begin
                    if (weighted_start_valid && weighted_start_ready) begin
                        descriptor_batches_q <= '0;
                        if (descriptor_head)
                            head_starts <= head_starts + 16'd1;
                        if (descriptor_is_idx0_q)
                            external_activation_starts <=
                                external_activation_starts + 16'd1;
                    end
                end

                state_oh_q[B_WEIGHTED_RUN]: begin
                    if (weighted_completion_cert) begin
                        if (!weighted_tiles_account_ok) begin
                            fault_q <= 1'b1;
                            endpoint_fault_q <= 1'b1;
                        end else if
                            (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) begin
                            // Lifetime residency guarantees that all weighted
                            // consumers are drained at this boundary, so the
                            // retirement record can be committed without the
                            // otherwise empty S_ADVANCE cycle.
                            descriptor_retired <= 1'b1;
                            retired_descriptors <= retired_descriptors + 1'b1;
                            weighted_descriptors <=
                                weighted_descriptors + 1'b1;
                            weighted_tiles <=
                                weighted_tiles + descriptor_tiles;
                            compact_axi_read_commands <=
                                compact_axi_read_commands +
                                weighted_axi_read_commands;
                            compact_axi_read_beats <=
                                compact_axi_read_beats +
                                weighted_axi_read_beats;
                            if (descriptor_normal)
                                normal_weighted_descriptors <=
                                    normal_weighted_descriptors + 1'b1;
                            if (descriptor_q)
                                q_descriptors <= q_descriptors + 1'b1;
                            if (descriptor_k)
                                k_descriptors <= k_descriptors + 1'b1;
                            if (descriptor_v)
                                v_descriptors <= v_descriptors + 1'b1;
                            if (descriptor_head)
                                head_descriptors <=
                                    head_descriptors + 1'b1;
                        end
                    end
                end

                state_oh_q[B_ATTENTION_START]: begin
                    if (attention_start_valid && attention_start_ready) begin
                        attention_descriptor_batches_q <= '0;
                        attention_starts <= attention_starts + 16'd1;
                    end
                end

                state_oh_q[B_ATTENTION_RUN]: begin end

                state_oh_q[B_ATTENTION_SWAP_REQ]: begin
                    if (activation_preload_swap_valid &&
                        activation_preload_swap_ready &&
                        activation_preload_swap_done) begin
                        activation_swaps <= activation_swaps + 64'd1;
                    end
                end

                state_oh_q[B_ATTENTION_SWAP_WAIT]: begin
                    if (activation_preload_swap_done) begin
                        activation_swaps <= activation_swaps + 64'd1;
                    end
                end

                state_oh_q[B_GAP_WAIT]: begin
                    if (gap_done_now && (gap_buffer_count_q == 4'd8)) begin
                        gap_preload_index_q <= '0;
                    end
                end

                state_oh_q[B_GAP_PRELOAD]: begin
                    if (activation_preload_wr_valid &&
                        activation_preload_wr_ready &&
                        (gap_preload_index_q != 3'd7)) begin
                        gap_preload_index_q <=
                            gap_preload_index_q + 1'b1;
                    end
                end

                state_oh_q[B_GAP_SWAP_REQ]: begin
                    if (activation_preload_swap_valid &&
                        activation_preload_swap_ready &&
                        activation_preload_swap_done) begin
                        activation_swaps <= activation_swaps + 64'd1;
                    end
                end

                state_oh_q[B_GAP_SWAP_WAIT]: begin
                    if (activation_preload_swap_done) begin
                        activation_swaps <= activation_swaps + 64'd1;
                    end
                end

                state_oh_q[B_ADVANCE]: begin
                    descriptor_retired <= 1'b1;
                    retired_descriptors <= retired_descriptors + 1'b1;
                    if (descriptor_weighted) begin
                        weighted_descriptors <= weighted_descriptors + 1'b1;
                        weighted_tiles <= weighted_tiles + descriptor_tiles;
                        compact_axi_read_commands <=
                            compact_axi_read_commands +
                            weighted_axi_read_commands;
                        compact_axi_read_beats <= compact_axi_read_beats +
                                                 weighted_axi_read_beats;
                        if (descriptor_normal)
                            normal_weighted_descriptors <=
                                normal_weighted_descriptors + 1'b1;
                        if (descriptor_q)
                            q_descriptors <= q_descriptors + 1'b1;
                        if (descriptor_k)
                            k_descriptors <= k_descriptors + 1'b1;
                        if (descriptor_v)
                            v_descriptors <= v_descriptors + 1'b1;
                        if (descriptor_head)
                            head_descriptors <= head_descriptors + 1'b1;
                    end else if (descriptor_attention) begin
                        attention_descriptors <=
                            attention_descriptors + 1'b1;
                    end else if (descriptor_gap) begin
                        gap_descriptors <= gap_descriptors + 1'b1;
                        gap_capture_enable_q <= 1'b0;
                    end
                end

                // Keep current_program_index stable for the complete cycle in
                // which descriptor_retired is observable.  Advancing in a
                // separate state makes the pulse/index pair unambiguous to a
                // downstream trace or performance counter.
                state_oh_q[B_NEXT_DESCRIPTOR]: begin
                    current_program_index <=
                        current_program_index + 1'b1;
                end

                state_oh_q[B_DONE]: begin
                    done <= 1'b1;
                end

                state_oh_q[B_FAULT]: begin end

                default: begin
                    fault_q <= 1'b1;
                    endpoint_fault_q <= 1'b1;
                end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !$onehot(state_oh_q))
            $fatal(1, "P24_TRANSFORMER_SUPERVISOR_ONEHOT_DRIFT");
    end
    logic weighted_start_stalled_q;
    logic [175:0] weighted_start_hold_q;
    logic logit_stalled_q;
    logic [41:0] logit_hold_q;
    logic head_payload_capture_q;
    logic [CHANNEL_W-1:0] head_payload_base_hold_q;
    logic [PE_COUNT*32-1:0] head_payload_value_hold_q;
    logic [4:0] head_payload_lane_count_hold_q;
    logic child_fault_seen_q;

    initial begin
        if ((PE_COUNT != 24) || (POSITIONS != 196) ||
            (POS_W != 8) || (CHANNEL_W != 10) ||
            (TILE_W < 5) || (TILE_TAG_W != 16) ||
            (LAST_PROGRAM_INDEX < 0) || (LAST_PROGRAM_INDEX > 83) ||
            ((CLEAR_INPUT_PREQUALIFIED != 0) &&
             (CLEAR_INPUT_PREQUALIFIED != 1)))
            $fatal(1, "P24_TRANSFORMER_SUPERVISOR_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            weighted_start_stalled_q <= 1'b0;
            weighted_start_hold_q <= '0;
            logit_stalled_q <= 1'b0;
            logit_hold_q <= '0;
            head_payload_capture_q <= 1'b0;
            child_fault_seen_q <= 1'b0;
        end else begin
            if ((CLEAR_INPUT_PREQUALIFIED != 0) && clear &&
                (!clear_state_safe || !child_clear_all_ready))
                $fatal(1,
                    "P24_SUPERVISOR_PREQUALIFIED_CLEAR_CONTRACT");
            if (head_batch_fire !==
                (weighted_batch_fire && descriptor_head))
                $fatal(1, "P24_SUPERVISOR_HEAD_FIRE_MISMATCH");
            if (head_payload_capture_q &&
                ({head_batch_base_q, head_batch_value_q,
                  head_batch_lane_count_q} !==
                 {head_payload_base_hold_q, head_payload_value_hold_q,
                  head_payload_lane_count_hold_q}))
                $fatal(1, "P24_SUPERVISOR_HEAD_PAYLOAD_CAPTURE_MISMATCH");
            head_payload_capture_q <= head_batch_fire;
            if (head_batch_fire) begin
                head_payload_base_hold_q <= weighted_batch_output_base;
                head_payload_value_hold_q <= weighted_batch_value_q6;
                head_payload_lane_count_hold_q <=
                    (weighted_batch_pe_mask == {PE_COUNT{1'b1}}) ?
                    5'd24 : 5'd16;
            end
            if (head_batch_valid_q &&
                $isunknown({head_batch_base_q, head_batch_value_q,
                            head_batch_lane_q,
                            head_batch_lane_count_q}))
                $fatal(1, "P24_SUPERVISOR_HEAD_VISIBLE_PAYLOAD_UNKNOWN");
            if (child_fault_seen_q &&
                ((!fault_q) || (state_q != S_FAULT) ||
                 head_batch_valid_q || head_dispatch_valid_q))
                $fatal(1, "P24_SUPERVISOR_CHILD_FAULT_NOT_FAIL_CLOSED");
            child_fault_seen_q <= child_fault_any;

            if (start_valid && !start_ready && (state_q == S_IDLE))
                $fatal(1, "P24_SUPERVISOR_START_REJECTED");
            if (descriptor_retired && !descriptor_valid)
                $fatal(1, "P24_SUPERVISOR_RETIRED_INVALID_DESCRIPTOR");
            if (weighted_retire_coissue &&
                (!weighted_completion_cert || !weighted_tiles_account_ok ||
                 !descriptor_weighted))
                $fatal(1, "P24_SUPERVISOR_G3_RETIRE_CERTIFICATE");
            if ((state_q == S_DESCRIPTOR_DISPATCH) &&
                ((descriptor_program_index_q != current_program_index) ||
                 (descriptor_is_idx0_q !=
                  (descriptor_program_index_q == 7'd0)) ||
                 (descriptor_is_idx81_q !=
                  (descriptor_program_index_q == 7'd81)) ||
                 (descriptor_is_idx82_q !=
                  (descriptor_program_index_q == 7'd82)) ||
                 (descriptor_is_last_q !=
                  (descriptor_program_index_q ==
                   run_last_program_index_q))))
                $fatal(1, "P24_SUPERVISOR_DESCRIPTOR_CAPTURE_MISMATCH");
            if ((state_q != S_IDLE) && (state_q != S_FAULT) &&
                ((run_first_program_index_q > run_last_program_index_q) ||
                 (run_last_program_index_q > 7'(LAST_PROGRAM_INDEX))))
                $fatal(1, "P24_SUPERVISOR_LOCKED_RANGE_INVALID");
            if (weighted_start_stalled_q &&
                ({weighted_program_index, weighted_position_count,
                  weighted_in_channels, weighted_output_channels,
                  weighted_group_count, weighted_weight_legacy_base,
                  weighted_bias_base_row} !== weighted_start_hold_q))
                $fatal(1, "P24_SUPERVISOR_WEIGHTED_START_UNSTABLE");
            weighted_start_stalled_q <=
                weighted_start_valid && !weighted_start_ready;
            if (weighted_start_valid && !weighted_start_ready)
                weighted_start_hold_q <= {
                    weighted_program_index, weighted_position_count,
                    weighted_in_channels, weighted_output_channels,
                    weighted_group_count, weighted_weight_legacy_base,
                    weighted_bias_base_row
                };

            // A sticky child/protocol fault cancels owned dispatch tokens.
            // The independent CHILD_FAULT_NOT_FAIL_CLOSED assertion above
            // still requires fault state and both Head valid bits cleared.
            // Before fault is registered, normal stall stability is checked.
            if (logit_stalled_q && !fault_q &&
                ((!logit_valid) ||
                 ({logit_index, logit_q6} !== logit_hold_q)))
                $fatal(1, "P24_SUPERVISOR_LOGIT_UNSTABLE");
            logit_stalled_q <= logit_valid && !logit_ready;
            if (logit_valid && !logit_ready)
                logit_hold_q <= {logit_index, logit_q6};

            if ((state_q == S_WEIGHTED_RUN) && descriptor_head &&
                weighted_batch_valid && head_batch_valid_q &&
                weighted_batch_ready)
                $fatal(1, "P24_SUPERVISOR_HEAD_BATCH_OVERWRITE");
            if ((state_q == S_GAP_PRELOAD) && (gap_buffer_count_q != 4'd8))
                $fatal(1, "P24_SUPERVISOR_GAP_PRELOAD_UNCOMMITTED_SLOT");
            if (gap_out_fire && (gap_buffer_count_q >= 4'd8))
                $fatal(1, "P24_SUPERVISOR_GAP_BUFFER_OVERFLOW");
            if (top1_valid &&
                ((head_logits != 64'd1000) || (top1_index >= 10'd1000)))
                $fatal(1, "P24_SUPERVISOR_TOP1_CONTRACT");
            if (top5_valid && (top5_accepted_logits != 10'd1000))
                $fatal(1, "P24_SUPERVISOR_TOP5_COUNT_CONTRACT");
            if (top5_result_fire &&
                (top5_indices[0 +: 10] >= 10'd1000))
                $fatal(1, "P24_SUPERVISOR_TOP5_RANK0_CONTRACT");
            if (activation_demand_ddr_requests != 0)
                $fatal(1, "P24_SUPERVISOR_ACTIVATION_DDR_REQUEST");
        end
    end
    // synthesis translate_on
`endif
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear_fire) begin
        if ((head_batches_sat_q == 7'd42) !== (head_batches == 64'd42))
            $fatal(1, "TF_SUP_HEAD_BATCHES_SAT_DRIFT");
        if ((head_logits_sat_q == 11'd1000) !== (head_logits == 64'd1000))
            $fatal(1, "TF_SUP_HEAD_LOGITS_SAT_DRIFT");
        if (descriptor_valid &&
            (descriptor_last_tile_q !== (descriptor_tiles - 1'b1)))
            $fatal(1, "TF_SUP_DESC_LAST_TILE_SHADOW_MISMATCH");
        if (weighted_expected_output_base_q !==
            tile_output_base(weighted_expected_tile_q))
            $fatal(1, "TF_SUP_WEIGHTED_BASE_SHADOW_MISMATCH");
        if (attention_last_tile_q !== (attention_tile_count_q - 1'b1))
            $fatal(1, "TF_SUP_ATTN_LAST_TILE_SHADOW_MISMATCH");
        if (attention_expected_output_base_q !==
            tile_output_base(attention_expected_tile_q))
            $fatal(1, "TF_SUP_ATTN_BASE_SHADOW_MISMATCH");
    end
    // synthesis translate_on
`endif
endmodule
