`timescale 1ns/1ps

// Production composition of the P24 Transformer datapath.
//
// The controller is the same parameterized supervisor used by the complete
// 84-descriptor program.  All children instantiated here are real datapaths:
//   resident weighted layer + Stage3 entry provider,
//   resident Q/K/V operand store + attention core,
//   local attention/GAP preload and activation-epoch swaps,
//   GAP accumulator and online Top-5 reducer (inside the supervisor).
//
// LAST_PROGRAM_INDEX defaults to 83.  Setting it to 8 creates the bounded
// Stage3 block0 vertical slice used by the first real-child integration gate;
// no child is replaced by a behavioral stub in either configuration.
module v5_p24_transformer_snn_core #(
    parameter integer ATTENTION_LANES = 8,
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_TF_PRIVATE_LINEAR = 0,
    parameter integer TF_PRIVATE_SPATIAL_LANES = 2,
    parameter bit ENABLE_RESULT_LOOKAHEAD = 1'b1,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LAST_PROGRAM_INDEX = 83,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_OUTSTANDING_BURSTS = 1,
    parameter integer USE_EXTERNAL_COMPUTE = 0,
    parameter integer ENABLE_JOINT_SUPPORT_SKIP = 1,
    parameter integer ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 0,
    // Production timing boundary.  Set to zero for the exact historical
    // direct cursor-to-operand-store request ablation.
    parameter integer ENABLE_KTV_REQUEST_PIPELINE = 1,
    parameter integer ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 0,
    parameter integer ENABLE_CONTEXT_TILE_FUSION = 1,
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 0,
    parameter integer ENABLE_TF_MASK_PREFETCH = 0,
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    parameter integer ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH =
        ENABLE_G3_LIFETIME_RESIDENT_COSCHED,
    parameter integer CLEAR_INPUT_PREQUALIFIED = 0,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter bit ENABLE_R7_POSTPROCESS_HOLD = 1'b0,
    parameter integer STATIC_SHARED_ARRAY = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  tri1 winograd_layer_enable,
    input  tri1 tf_support_full_positions,

    input  logic clear,
    output logic clear_ready,
    input  logic start_valid,
    output logic start_ready,
    input  logic [6:0] runtime_first_program_index,
    input  logic [6:0] runtime_last_program_index,
    input  logic runtime_context_slot,
    input  logic runtime_expect_result,
    input  logic runtime_p3_external_source,
    input  logic [1:0] runtime_resident_consumer_count,
    input  logic [7:0] runtime_generation,
    input  tri0 predecoded_cmd_valid,
    input  tri0 predecoded_start_legal,
    input  tri0 predecoded_mode_front,
    input  tri0 predecoded_mode_p4_ext,
    input  tri0 predecoded_mode_p4_ext_pair,
    input  tri0 predecoded_mode_ge5,
    // Control-only restore command between the two image suffixes.
    // It reloads one published P3 context into the inactive activation epoch
    // and atomically swaps that epoch without acquiring the compute fabric.
    input  tri0 restore_start_valid,
    output logic restore_start_ready,
    input  tri0 restore_context_slot,
    input  tri0 [7:0] restore_generation,
    output logic restore_busy,
    output logic restore_done,
    output logic restore_fault,
    input  logic [63:0] weight_payload_base,
    input  logic [63:0] bias_payload_base,

    // Stage2 -> Stage3 whole-frame local handoff.  Records are ordered
    // position-major, two 32-channel groups per 28x28 position.
    input  logic stage3_preload_valid,
    output logic stage3_preload_ready,
    input  logic [10:0] stage3_preload_addr,
    input  logic [95:0] stage3_preload_data,
    input  logic stage3_preload_last,
    output logic stage3_preload_done,
    output logic stage3_frame_ready,

    // Client-1 endpoint of the unique shared replay-compute fabric.
    output logic external_compute_stage_begin_valid,
    input  logic external_compute_stage_begin_ready,
    output logic [6:0] external_compute_stage_begin_group_count,
    output logic [4:0] external_compute_stage_begin_output_count,
    output logic [15:0] external_compute_stage_begin_tile_tag,
    output logic external_compute_stage_weight_valid,
    input  logic external_compute_stage_weight_ready,
    output logic [63:0] external_compute_stage_weight_data,
    output logic external_compute_stage_weight_last,
    output logic external_compute_stage_bias_valid,
    input  logic external_compute_stage_bias_ready,
    output logic [63:0] external_compute_stage_bias_data,
    output logic external_compute_stage_bias_last,
    input  logic external_compute_stage_done,
    input  logic external_compute_stage_active,
    input  logic external_compute_staged_ready,
    output logic external_compute_activate_valid,
    input  logic external_compute_activate_ready,
    input  logic external_compute_copy_active,
    input  logic external_compute_copy_done,
    output logic external_compute_start_valid,
    input  logic external_compute_start_ready,
    output logic [7:0] external_compute_cfg_position_count,
    output logic [6:0] external_compute_cfg_group_count,
    output logic external_compute_cfg_depthwise,
    output logic external_compute_cfg_dual_position,
    output logic external_compute_cfg_winograd_f23,
    output logic [9:0] external_compute_cfg_output_base,
    output logic [15:0] external_compute_cfg_tile_tag,
    output logic external_compute_group_mask_valid,
    input  logic external_compute_group_mask_ready,
    output logic [7:0] external_compute_group_mask_position,
    output logic [(ENABLE_WINOGRAD_F23 ? 48 : 36)-1:0] external_compute_group_mask_bits,
    input  logic external_compute_busy,
    input  logic external_compute_done,
    input  logic external_compute_fault,
    input  logic external_compute_activation_req_valid,
    output logic external_compute_activation_req_ready,
    input  logic [7:0] external_compute_activation_req_position,
    input  logic [6:0] external_compute_activation_req_group,
    output logic external_compute_activation_rsp_valid,
    input  logic external_compute_activation_rsp_ready,
    output logic [7:0] external_compute_activation_rsp_position,
    output logic [6:0] external_compute_activation_rsp_group,
    output logic [95:0] external_compute_activation_rsp_spike,
    output logic [32*6-1:0] external_compute_activation_rsp_winograd_spike,
    output logic [4:0] external_compute_activation_rsp_winograd_component,
    output logic [31:0] external_compute_activation_rsp_lane_valid,
    output logic [PE_COUNT*TF_DW_TAPS_PER_PE*3-1:0] external_compute_activation_rsp_dw_spike,
    output logic [767:0]
        external_compute_activation_rsp_pe_lane_valid,
    input  logic external_compute_result_valid,
    input  tri0 external_compute_result_follow_valid,
    output logic external_compute_result_ready,
    input  logic [7:0] external_compute_result_position,
    input  logic [9:0] external_compute_result_output_base,
    input  logic [15:0] external_compute_result_tile_tag,
    input  logic [23:0] external_compute_result_pe_mask,
    input  logic [1151:0] external_compute_result_acc,
    output logic compute_quiescent,
    output logic private_linear_active,
    // Safe return path for shared-fabric c1_endpoint_fault.  This signal is
    // structurally independent of external_compute_fault.
    output logic external_endpoint_fault,

    // Compact transformer weight/bias AXI4 read master.
    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready,

    // Ordered head stream plus board-friendly Top-1/Top-5 result boundary.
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

    output logic busy,
    output logic done,
    output logic fault,
    output logic [4:0] state,
    output logic descriptor_retired,
    output logic [6:0] current_program_index,
    output logic [3:0] current_op_class,
    output logic [7:0] retired_descriptors,
    output logic [7:0] weighted_descriptors,
    output logic [7:0] attention_descriptors,
    output logic [15:0] weighted_tiles,

    output logic activation_active_valid,
    output logic activation_active_epoch,
    output logic activation_write_epoch,
    output logic [63:0] total_cycles,
    output logic [63:0] current_weighted_layer_cycles,
    output logic [63:0] current_attention_cycles,
    output logic [63:0] current_operand_load_cycles,
    output logic [63:0] stage3_provider_cycles,
    output logic [63:0] compact_axi_read_commands,
    output logic [63:0] compact_axi_read_beats,
    output logic [63:0] qkv_batches,
    output logic [63:0] attention_batches,
    output logic [63:0] activation_swaps,
    output logic [63:0] activation_demand_ddr_requests,
    output logic [63:0] legacy_or_demand_ddr_requests,
    output logic [63:0] stage3_provider_requests,
    output logic [63:0] stage3_provider_responses,
    output logic [63:0] stage3_provider_physical_reads,
    output logic [63:0] stage3_provider_padding
);
    localparam integer POS_W = 8;
    localparam integer CHANNEL_W = 10;
    localparam integer TILE_W = 6;
    localparam integer TILE_TAG_W = 16;
    localparam integer P3_RECORDS = 1176;
    localparam logic [15:0] P3_EPOCH_FIRST = 16'h0001;
    // G2 is the network-level exact event-support switch.  The legacy
    // attention-only parameter remains a compatibility override, but final
    // factorial builds hold it at zero so one G2 bit controls resident-linear
    // group masks and the exact Q/K/V joint-support schedule together.
    localparam integer G2_ATTENTION_EVENT_SUPPORT =
        ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) ||
         (ENABLE_JOINT_SUPPORT_SKIP != 0));

    // P3 generation remains the board-visible campaign fence.  Epoch is the
    // physical context incarnation: incrementing it on every FRONT capture
    // makes context 0 reusable after the 0->1->0 scheduler wrap without
    // weakening the dual-context store's exact-tuple ABA/replay guard.
    function automatic logic [15:0] next_p3_epoch(
        input logic [15:0] current_epoch_i
    );
        begin
            next_p3_epoch = (&current_epoch_i) ? P3_EPOCH_FIRST :
                            (current_epoch_i + 16'd1);
        end
    endfunction

    function automatic logic [15:0] select_p3_epoch(
        input logic context_i,
        input logic [15:0] context0_epoch_i,
        input logic [15:0] context1_epoch_i
    );
        begin
            unique case (context_i)
                1'b0: select_p3_epoch = context0_epoch_i;
                1'b1: select_p3_epoch = context1_epoch_i;
                default: select_p3_epoch = 16'd0;
            endcase
        end
    endfunction

    logic supervisor_clear_ready;
    logic supervisor_start_valid;
    logic supervisor_start_ready;
    logic supervisor_busy;
    logic supervisor_done;
    logic supervisor_fault;
    logic supervisor_local_endpoint_fault;
    (* extract_enable = "no" *) logic cycle_active_q;
    logic runtime_source_ready;

    typedef enum logic [4:0] {
        C_IDLE              = 5'd0,
        C_CAPTURE_BEGIN     = 5'd1,
        C_LEASE_FIRST       = 5'd2,
        C_LEASE_SECOND      = 5'd3,
        C_SUPERVISOR_START  = 5'd4,
        C_SUPERVISOR_RUN    = 5'd5,
        C_FRAME_RELEASE     = 5'd6,
        C_RELEASE_FIRST     = 5'd7,
        C_RELEASE_SECOND    = 5'd8,
        C_RESTORE_LEASE     = 5'd9,
        C_RESTORE_STREAM    = 5'd10,
        C_RESTORE_SWAP      = 5'd11,
        C_RESTORE_SWAP_WAIT = 5'd12,
        C_RESTORE_RELEASE   = 5'd13,
        C_DONE              = 5'd14,
        C_FAULT             = 5'd31
    } core_control_state_t;

    localparam int B_CTRL_IDLE              = 0;
    localparam int B_CTRL_CAPTURE_BEGIN     = 1;
    localparam int B_CTRL_LEASE_FIRST       = 2;
    localparam int B_CTRL_LEASE_SECOND      = 3;
    localparam int B_CTRL_SUPERVISOR_START  = 4;
    localparam int B_CTRL_SUPERVISOR_RUN    = 5;
    localparam int B_CTRL_FRAME_RELEASE     = 6;
    localparam int B_CTRL_RELEASE_FIRST     = 7;
    localparam int B_CTRL_RELEASE_SECOND    = 8;
    localparam int B_CTRL_RESTORE_LEASE     = 9;
    localparam int B_CTRL_RESTORE_STREAM    = 10;
    localparam int B_CTRL_RESTORE_SWAP      = 11;
    localparam int B_CTRL_RESTORE_SWAP_WAIT = 12;
    localparam int B_CTRL_RESTORE_RELEASE   = 13;
    localparam int B_CTRL_DONE              = 14;
    localparam int B_CTRL_FAULT             = 15;
    localparam logic [15:0] OH_CTRL_IDLE = 16'h0001;

    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [15:0] ctrl_state_oh_q;
    logic [15:0] ctrl_state_oh_d;
    core_control_state_t control_state_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_idle_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_capture_begin_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_lease_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_lease_second_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_release_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_release_second_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_frame_release_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic ctrl_is_restore_req_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 32 *)
    logic ctrl_is_restore_mux_q;
    (* extract_enable = "no", shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic restore_req_lt_limit_q;
    (* extract_enable = "no" *) logic control_fault_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic external_endpoint_fault_q;
    // Client-local samples of the shared resource's level/event status.  The
    // shared buffer sits in a different congested physical region; consuming
    // its raw status in weighted/attention control rebuilt long owner-to-CE
    // paths.  A uniform one-cycle sample preserves event ordering and makes
    // the Transformer boundary the timing cut.
    logic external_compute_stage_done_q;
    logic external_compute_stage_active_q;
    logic external_compute_staged_ready_q;
    logic external_compute_copy_active_q;
    logic external_compute_copy_done_q;
    logic external_compute_busy_q;
    logic external_compute_done_q;
    logic external_compute_result_valid_q;
    logic weighted_external_compute_result_ready;
    (* extract_enable = "no" *) logic control_restore_q;
    (* extract_enable = "no" *) logic [6:0] command_first_q;
    (* extract_enable = "no" *) logic [6:0] command_last_q;
    (* extract_enable = "no" *) logic command_context_q;
    (* extract_enable = "no" *) logic command_expect_result_q;
    (* extract_enable = "no" *) logic command_p3_source_q;
    (* extract_enable = "no" *) logic [1:0] command_consumer_count_q;
    (* extract_enable = "no" *) logic [7:0] command_generation_q;
    // Snapshot both resident P3 incarnation certificates at command accept.
    // FRONT replaces only its selected snapshot with next_p3_epoch(); paired
    // P4 therefore remains valid even when the two contexts have different
    // capture incarnations.
    (* extract_enable = "no" *) logic [15:0] command_p3_epoch0_q;
    (* extract_enable = "no" *) logic [15:0] command_p3_epoch1_q;
    (* extract_enable = "no", keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 16 *)
    logic command_p3_context_q;
    (* extract_enable = "no", keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 16 *)
    logic [15:0] command_selected_p3_epoch_q;
    (* extract_enable = "no" *) logic command_is_front_q;
    (* extract_enable = "no" *) logic command_is_p4_q;
    (* extract_enable = "no" *) logic command_is_suffix_q;
    logic command_start_legal_c;
    logic command_source_ready_c;
    logic command_start_fire;
    logic restore_start_fire;
    (* extract_enable = "no" *) logic [7:0] restore_req_position_q;
    (* extract_enable = "no" *) logic [2:0] restore_req_tile_q;
    (* extract_enable = "no" *) logic [10:0] restore_requests_q;
    (* extract_enable = "no" *) logic [10:0] restore_responses_q;

    // Weighted child command/status.
    logic weighted_clear;
    logic weighted_clear_ready;
    logic weighted_start_valid;
    logic weighted_start_ready;
    logic [6:0] weighted_program_index;
    logic [8:0] weighted_source_layer_index;
    logic [2:0] weighted_stage_id;
    logic [2:0] weighted_block_id;
    logic [8:0] weighted_position_count;
    logic [15:0] weighted_in_h;
    logic [15:0] weighted_in_w;
    logic [15:0] weighted_out_h;
    logic [15:0] weighted_out_w;
    logic [15:0] weighted_in_channels;
    logic [5:0] weighted_in_channel_shift;
    logic [5:0] weighted_group_count;
    logic [1:0] weighted_kernel_size;
    logic [1:0] weighted_stride;
    logic [1:0] weighted_padding;
    logic weighted_linear_mode;
    logic weighted_depthwise;
    logic [5:0] weighted_output_tile_base;
    logic [9:0] weighted_output_channels;
    logic [63:0] weighted_weight_payload_base;
    logic [63:0] weighted_bias_payload_base;
    logic [63:0] weighted_weight_legacy_base;
    logic [63:0] weighted_bias_base_row;
    logic [5:0] weighted_output_shift;
    logic weighted_residual_add;
    logic weighted_save_identity;
    logic weighted_external_route;
    logic weighted_external_activation_source;
    logic weighted_gap_tee_enable;
    logic weighted_context_slot;
    logic [1:0] weighted_resident_consumer_count;
    logic [7:0] weighted_generation;
    logic [TILE_TAG_W-1:0] weighted_tile_tag_base;
    logic [5:0] weighted_p24_tile_count;
    logic [4:0] weighted_p24_tail_count;
    logic weighted_busy;
    logic weighted_done;
    logic weighted_fault;
    // Child completion/status is consumed only by the supervisor.  Sampling
    // it at this boundary prevents the external weight streamer's descriptor
    // occupancy/fault cone from crossing attention and operand-store control
    // before terminating on the supervisor FSM.  A one-cycle delay preserves
    // both level semantics and the single-cycle done event.
    logic weighted_busy_q;
    logic weighted_done_q;
    logic weighted_fault_q;
    logic weighted_local_endpoint_fault;
    logic weighted_compute_quiescent;
    logic [63:0] weighted_tiles_completed;
    logic [63:0] weighted_axi_read_commands;
    logic [63:0] weighted_axi_read_beats;
    logic [63:0] weighted_legacy_demand_ddr_requests;

    logic weighted_batch_valid;
    logic weighted_batch_ready;
    logic [POS_W-1:0] weighted_batch_position;
    logic [CHANNEL_W-1:0] weighted_batch_output_base;
    logic [TILE_TAG_W-1:0] weighted_batch_tile_tag;
    logic weighted_batch_resident_consumer;
    logic [PE_COUNT-1:0] weighted_batch_pe_mask;
    logic [PE_COUNT*32-1:0] weighted_batch_value_q6;
    logic [PE_COUNT*3-1:0] weighted_batch_spike_q0;

    // One-entry elastic boundary between the physically large weighted child
    // and the Transformer supervisor.  The payload registers intentionally
    // have no reset; only valid is reset/cleared.  A simultaneous dequeue and
    // enqueue is accepted every cycle, preserving II=1 while cutting both the
    // supervisor route mux and its ready path at this module boundary.
    logic weighted_batch_raw_valid;
    logic weighted_batch_raw_ready;
    logic [POS_W-1:0] weighted_batch_raw_position;
    logic [CHANNEL_W-1:0] weighted_batch_raw_output_base;
    logic [TILE_TAG_W-1:0] weighted_batch_raw_tile_tag;
    logic weighted_batch_raw_resident_consumer;
    logic [PE_COUNT-1:0] weighted_batch_raw_pe_mask;
    logic [PE_COUNT*32-1:0] weighted_batch_raw_value_q6;
    logic [PE_COUNT*3-1:0] weighted_batch_raw_spike_q0;

    logic activation_preload_wr_valid;
    logic activation_preload_wr_ready;
    logic [POS_W-1:0] activation_preload_wr_position;
    logic [TILE_W-1:0] activation_preload_wr_tile;
    logic [4:0] activation_preload_wr_valid_lanes;
    logic [PE_COUNT*3-1:0] activation_preload_wr_data;
    logic activation_preload_swap_valid;
    logic activation_preload_swap_ready;
    logic activation_preload_swap_done;

    logic supervisor_activation_preload_wr_valid;
    logic supervisor_activation_preload_wr_ready;
    logic [POS_W-1:0] supervisor_activation_preload_wr_position;
    logic [TILE_W-1:0] supervisor_activation_preload_wr_tile;
    logic [4:0] supervisor_activation_preload_wr_valid_lanes;
    logic [PE_COUNT*3-1:0] supervisor_activation_preload_wr_data;
    logic supervisor_activation_preload_swap_valid;
    logic supervisor_activation_preload_swap_ready;
    logic supervisor_activation_preload_swap_done;

    // Stage3 entry provider <-> weighted external activation boundary.
    logic stage3_provider_busy;
    logic stage3_provider_done;
    logic stage3_provider_fault;
    logic stage3_cfg_valid;
    logic stage3_cfg_ready;
    logic stage3_req_valid;
    logic stage3_req_ready;
    logic [POS_W-1:0] stage3_req_position;
    logic [5:0] stage3_req_group;
    logic stage3_rsp_valid;
    logic stage3_rsp_ready;
    logic [POS_W-1:0] stage3_rsp_position;
    logic [4:0] stage3_rsp_group;
    logic [95:0] stage3_rsp_spike;
    logic [31:0] stage3_rsp_lane_valid;
    logic [PE_COUNT*2*3-1:0] stage3_rsp_dw_spike;
    logic [PE_COUNT*32-1:0] stage3_rsp_pe_lane_valid;
    logic [63:0] stage3_provider_req_bp;
    logic [63:0] stage3_provider_rsp_bp;
    logic stage3_frame_release_valid;
    logic stage3_frame_release_ready;

    // Weighted-layer provider boundary.  P0 selects the Stage3 handoff
    // provider; paired P4 or a single direct P5/P6 command selects the
    // published P3 context store.
    logic weighted_ext_source_ready;
    logic weighted_ext_cfg_valid;
    logic weighted_ext_cfg_context;
    logic weighted_ext_cfg_ready;
    logic weighted_ext_req_valid;
    logic weighted_ext_req_ready;
    logic [POS_W-1:0] weighted_ext_req_position;
    logic [5:0] weighted_ext_req_group;
    logic weighted_ext_rsp_valid;
    logic weighted_ext_rsp_ready;
    logic [POS_W-1:0] weighted_ext_rsp_position;
    logic [5:0] weighted_ext_rsp_group;
    logic [95:0] weighted_ext_rsp_spike;
    logic [31:0] weighted_ext_rsp_lane_valid;

    logic [1:0] weighted_identity_context_valid;
    logic [15:0] weighted_identity_context_generation;
    logic weighted_p3_write_fire;
    logic weighted_p3_write_context;
    logic [POS_W-1:0] weighted_p3_write_position;
    logic [4:0] weighted_p3_write_tile;
    logic [4:0] weighted_p3_write_valid_lanes;
    logic [PE_COUNT*3-1:0] weighted_p3_write_data;

    logic p3_capture_begin_valid;
    logic p3_capture_begin_ready;
    logic p3_capture_ready;
    logic p3_capture_publish;
    logic p3_capture_publish_context;
    logic [15:0] p3_capture_publish_generation;
    logic [15:0] p3_capture_publish_epoch;
    logic p3_lease_valid;
    logic p3_lease_ready;
    logic p3_lease_context;
    logic p3_lease_grant;
    logic p3_release_valid;
    logic p3_release_ready;
    logic p3_release_context;
    logic p3_release_done;
    logic p3_read_req_valid;
    logic p3_read_req_ready;
    logic p3_read_req_context;
    logic p3_read_rsp_valid;
    logic p3_read_rsp_ready;
    logic p3_read_rsp_context;
    logic [7:0] p3_read_rsp_position;
    logic [1:0] p3_read_rsp_group;
    logic [95:0] p3_read_rsp_data;
    logic p3_restore_req_valid;
    logic p3_restore_req_ready;
    logic p3_restore_rsp_valid;
    logic p3_restore_rsp_ready;
    logic [7:0] p3_restore_rsp_position;
    logic [2:0] p3_restore_rsp_tile;
    logic [4:0] p3_restore_rsp_valid_lanes;
    logic [71:0] p3_restore_rsp_data;
    logic [1:0] p3_context_valid;
    logic [1:0] p3_context_leased;
    logic [31:0] p3_context_generation;
    logic [31:0] p3_context_epoch;
    logic p3_fault;
    logic p3_provider_context_q;

    // Operand-store load and attention read interfaces.
    logic operand_clear;
    logic operand_load_begin_valid;
    logic operand_load_begin_ready;
    logic operand_load_begin_raw_valid;
    logic operand_load_begin_raw_ready;
    logic operand_load_begin_accept_q;
    logic operand_load_begin_issued_q;
    logic [1:0] operand_load_mode;
    logic [CHANNEL_W-1:0] operand_load_channels;
    logic [4:0] operand_load_dk;
    logic [6:0] operand_load_dv;
    logic operand_load_context_slot;
    logic [1:0] operand_load_context_count;
    logic [7:0] operand_load_generation;
    logic operand_load_batch_valid;
    logic operand_load_batch_ready;
    logic operand_load_batch_context;
    logic [POS_W-1:0] operand_load_batch_position;
    logic [CHANNEL_W-1:0] operand_load_batch_output_base;
    logic [PE_COUNT-1:0] operand_load_batch_pe_mask;
    logic [PE_COUNT*3-1:0] operand_load_batch_spike;
    logic operand_load_busy;
    logic operand_load_done;
    logic operand_fault;
    logic operand_q_valid;
    logic operand_q_selected_valid;
    logic [1:0] operand_q_sealed;
    logic [2*CHANNEL_W-1:0] operand_q_context_channels;
    logic [9:0] operand_q_context_dk;
    logic [15:0] operand_q_context_generation;
    logic operand_k_valid;
    logic operand_v_valid;
    logic [63:0] operand_legacy_ddr_requests;
    logic [63:0] operand_batches_accepted;
    logic [63:0] operand_batches_dequeued;
    logic [63:0] operand_batches_processed;
    logic [63:0] operand_background_flush_cycles;
    logic [63:0] operand_flush_accept_overlap_cycles;
    logic [63:0] operand_flush_dequeue_overlap_cycles;
    logic [63:0] operand_flush_true_commit_overlap_cycles;
    logic [63:0] operand_flush_overlap_cycles;
    logic [63:0] operand_flush_boundary_wait_cycles;
    logic [63:0] operand_flush_boundary_conflict_episodes;
    logic [63:0] operand_flush_boundary_conflict_resolutions;
    logic [63:0] operand_flush_boundary_conflict_progress_cycles;
    logic [63:0] operand_flush_boundary_conflict_unsafe_events;
    logic [63:0] operand_final_flush_wait_cycles;
    logic [63:0] operand_flush_collision_attempts;

    logic q_req_valid, q_read_window;
    logic q_req_ready;
    logic [2:0] q_req_head;
    logic [POS_W-1:0] q_req_position;
    logic [4:0] q_req_dk;
    logic q_rsp_valid;
    logic q_rsp_ready;
    logic [PE_COUNT*3-1:0] q_rsp_data;
    logic [PE_COUNT-1:0] q_rsp_lane_valid;
    logic k_req_valid;
    logic k_req_ready;
    logic [8:0] k_req_channel_base;
    logic [2:0] k_req_group;
    logic k_rsp_valid;
    logic k_rsp_ready;
    logic [ATTENTION_LANES*32*3-1:0] k_rsp_data;
    logic v_req_valid;
    logic v_req_ready;
    logic [CHANNEL_W-1:0] v_req_channel;
    logic [2:0] v_req_group;
    logic v_rsp_valid;
    logic v_rsp_ready;
    logic [32*3-1:0] v_rsp_data;
    logic [8:0] k_support_channel_base;
    logic [CHANNEL_W-1:0] v_support_channel;
    logic [6:0] k_group_support;
    logic [6:0] v_group_support;

    // Attention command/result boundary.
    logic attention_clear;
    logic attention_clear_ready;
    logic attention_start_valid;
    logic attention_start_ready;
    logic [4:0] attention_cfg_dk;
    logic [6:0] attention_cfg_dv;
    logic [5:0] attention_cfg_scale_num;
    logic attention_cfg_context_slot;
    logic [7:0] attention_cfg_generation;
    logic attention_busy;
    logic attention_done;
    logic attention_fault;
    logic [3:0] attention_state;
    logic attention_out_valid;
    logic attention_out_ready;
    logic [POS_W-1:0] attention_out_position;
    logic [CHANNEL_W-1:0] attention_out_output_base;
    logic [PE_COUNT-1:0] attention_out_pe_mask;
    logic [PE_COUNT*19-1:0] attention_out_qctx;
    logic [PE_COUNT*19-1:0] attention_out_scaled;
    logic [PE_COUNT*3-1:0] attention_out_spike;
    logic attention_context_valid;
    logic [CHANNEL_W-1:0] attention_context_global_v;
    logic [4:0] attention_context_dk_base;
    logic [ATTENTION_LANES*12-1:0] attention_context_data;
    logic [63:0] attention_legacy_ddr_requests;

    // GAP child boundary (inactive in the Stage3 block0 slice, production
    // connected for the default complete program).
    logic gap_clear;
    logic gap_clear_ready;
    logic gap_frame_begin_valid;
    logic gap_frame_begin_ready;
    logic gap_in_valid;
    logic gap_in_ready;
    logic [POS_W-1:0] gap_in_position;
    logic [CHANNEL_W-1:0] gap_in_output_base;
    logic [PE_COUNT-1:0] gap_in_pe_mask;
    logic [PE_COUNT*32-1:0] gap_in_value_q6;
    logic gap_out_valid;
    logic gap_out_ready;
    logic [CHANNEL_W-1:0] gap_out_output_base;
    logic [PE_COUNT-1:0] gap_out_pe_mask;
    logic [PE_COUNT*32-1:0] gap_out_value_q6;
    logic [PE_COUNT*3-1:0] gap_out_spike_q0;
    logic gap_busy;
    logic gap_done;
    logic gap_fault;
    logic [63:0] gap_legacy_ddr_requests;

    logic [7:0] unused_normal_weighted_descriptors;
    logic [7:0] unused_q_descriptors;
    logic [7:0] unused_k_descriptors;
    logic [7:0] unused_v_descriptors;
    logic [7:0] unused_gap_descriptors;
    logic [7:0] unused_head_descriptors;
    logic [15:0] unused_attention_starts;
    logic [15:0] unused_gap_starts;
    logic [15:0] unused_head_starts;
    logic [15:0] unused_external_activation_starts;
    logic [63:0] unused_gap_input_batches;
    logic [63:0] unused_gap_output_batches;
    logic [63:0] unused_head_batches;
    logic [63:0] unused_head_logits;

    assign operand_q_selected_valid =
        operand_q_sealed[attention_cfg_context_slot] &&
        (operand_q_context_generation[
             attention_cfg_context_slot*8 +: 8] ==
         attention_cfg_generation) &&
        (operand_q_context_dk[
             attention_cfg_context_slot*5 +: 5] ==
         attention_cfg_dk) &&
        (operand_q_context_channels[
             attention_cfg_context_slot*CHANNEL_W +: CHANNEL_W] ==
         CHANNEL_W'(8 * attention_cfg_dk));

    // The wrapper accepts one immutable coarse command, prepares its local
    // P3 lifecycle certificate, and only then exposes it to the historical
    // Transformer supervisor.  This keeps context/generation/mode off every
    // deep datapath cone while preserving the legacy child command protocol.
    wire command_start_legal_raw_c =
        (runtime_generation != 8'd0) &&
        (runtime_first_program_index <= runtime_last_program_index) &&
        (runtime_last_program_index <= 7'(LAST_PROGRAM_INDEX)) &&
        (runtime_expect_result ==
         (runtime_last_program_index == 7'(LAST_PROGRAM_INDEX))) &&
        (!runtime_p3_external_source ||
         ((runtime_first_program_index >= 7'd4) &&
          (runtime_first_program_index <= 7'd6) &&
          (runtime_last_program_index == runtime_first_program_index))) &&
        ((runtime_resident_consumer_count == 2'd1) ||
         ((runtime_resident_consumer_count == 2'd2) &&
          runtime_p3_external_source &&
          (runtime_first_program_index >= 7'd4) &&
          (runtime_first_program_index <= 7'd6) &&
          (runtime_last_program_index == runtime_first_program_index) &&
          !runtime_context_slot));
    assign command_start_legal_c = predecoded_cmd_valid ?
        predecoded_start_legal : command_start_legal_raw_c;

    wire command_mode_front_c = predecoded_cmd_valid ?
        predecoded_mode_front : (runtime_first_program_index == 7'd0);
    wire command_mode_p4_ext_c = predecoded_cmd_valid ?
        predecoded_mode_p4_ext :
        ((runtime_first_program_index >= 7'd4) &&
         (runtime_first_program_index <= 7'd6) &&
         (runtime_last_program_index == runtime_first_program_index) &&
         runtime_p3_external_source);
    wire command_mode_p4_ext_pair_c = predecoded_cmd_valid ?
        predecoded_mode_p4_ext_pair :
        (command_mode_p4_ext_c && (runtime_resident_consumer_count == 2'd2));
    wire command_mode_ge5_c = predecoded_cmd_valid ?
        predecoded_mode_ge5 :
        (!command_mode_p4_ext_c && (runtime_first_program_index >= 7'd5));

    wire source_ready_front_c = stage3_frame_ready && p3_capture_begin_ready;
    wire source_ready_p4_slot_c =
        p3_context_valid[runtime_context_slot] &&
        !p3_context_leased[runtime_context_slot] &&
        (p3_context_generation[runtime_context_slot*16 +: 16] ==
         {8'd0, runtime_generation}) &&
        (p3_context_epoch[runtime_context_slot*16 +: 16] != 16'd0);
    wire source_ready_p4_ctx1_c =
        p3_context_valid[1] && !p3_context_leased[1] &&
        (p3_context_generation[16 +: 16] == {8'd0, runtime_generation}) &&
        (p3_context_epoch[16 +: 16] != 16'd0);
    wire source_ready_ge5_c = activation_active_valid &&
        weighted_identity_context_valid[runtime_context_slot] &&
        (weighted_identity_context_generation[runtime_context_slot*8 +: 8] ==
         runtime_generation) &&
        operand_q_sealed[runtime_context_slot] &&
        (operand_q_context_generation[runtime_context_slot*8 +: 8] ==
         runtime_generation) &&
        (operand_q_context_dk[runtime_context_slot*5 +: 5] == 5'd16) &&
        (operand_q_context_channels[runtime_context_slot*CHANNEL_W +: CHANNEL_W] ==
         CHANNEL_W'(128));

    always_comb begin
        command_source_ready_c = 1'b0;
        if (command_mode_front_c) begin
            command_source_ready_c = source_ready_front_c;
        end else if (command_mode_p4_ext_c) begin
            command_source_ready_c = source_ready_p4_slot_c &&
                (!command_mode_p4_ext_pair_c || source_ready_p4_ctx1_c);
        end else if (command_mode_ge5_c) begin
            command_source_ready_c = source_ready_ge5_c;
        end
    end

`ifdef V5_SIM_ASSERTS
    always_comb begin
        control_state_q = C_FAULT;
        case (1'b1)
            ctrl_state_oh_q[B_CTRL_IDLE]:              control_state_q = C_IDLE;
            ctrl_state_oh_q[B_CTRL_CAPTURE_BEGIN]:     control_state_q = C_CAPTURE_BEGIN;
            ctrl_state_oh_q[B_CTRL_LEASE_FIRST]:       control_state_q = C_LEASE_FIRST;
            ctrl_state_oh_q[B_CTRL_LEASE_SECOND]:      control_state_q = C_LEASE_SECOND;
            ctrl_state_oh_q[B_CTRL_SUPERVISOR_START]:  control_state_q = C_SUPERVISOR_START;
            ctrl_state_oh_q[B_CTRL_SUPERVISOR_RUN]:    control_state_q = C_SUPERVISOR_RUN;
            ctrl_state_oh_q[B_CTRL_FRAME_RELEASE]:     control_state_q = C_FRAME_RELEASE;
            ctrl_state_oh_q[B_CTRL_RELEASE_FIRST]:     control_state_q = C_RELEASE_FIRST;
            ctrl_state_oh_q[B_CTRL_RELEASE_SECOND]:    control_state_q = C_RELEASE_SECOND;
            ctrl_state_oh_q[B_CTRL_RESTORE_LEASE]:     control_state_q = C_RESTORE_LEASE;
            ctrl_state_oh_q[B_CTRL_RESTORE_STREAM]:    control_state_q = C_RESTORE_STREAM;
            ctrl_state_oh_q[B_CTRL_RESTORE_SWAP]:      control_state_q = C_RESTORE_SWAP;
            ctrl_state_oh_q[B_CTRL_RESTORE_SWAP_WAIT]: control_state_q = C_RESTORE_SWAP_WAIT;
            ctrl_state_oh_q[B_CTRL_RESTORE_RELEASE]:   control_state_q = C_RESTORE_RELEASE;
            ctrl_state_oh_q[B_CTRL_DONE]:              control_state_q = C_DONE;
            ctrl_state_oh_q[B_CTRL_FAULT]:             control_state_q = C_FAULT;
            default:                                   control_state_q = C_FAULT;
        endcase
    end
    always_ff @(posedge clk) if (rst_n && !clear && predecoded_cmd_valid && start_valid) begin
        if (command_start_legal_c !== command_start_legal_raw_c)
            $fatal(1, "TF_PREDECODED_START_LEGAL_MISMATCH");
        if (command_mode_front_c !== (runtime_first_program_index == 7'd0))
            $fatal(1, "TF_PREDECODED_MODE_FRONT_MISMATCH");
        if (command_mode_p4_ext_c !==
            ((runtime_first_program_index >= 7'd4) &&
             (runtime_first_program_index <= 7'd6) &&
             (runtime_last_program_index == runtime_first_program_index) &&
             runtime_p3_external_source))
            $fatal(1, "TF_PREDECODED_MODE_P4_EXT_MISMATCH");
        if (command_mode_p4_ext_pair_c !==
            (((runtime_first_program_index >= 7'd4) &&
              (runtime_first_program_index <= 7'd6) &&
              (runtime_last_program_index == runtime_first_program_index) &&
              runtime_p3_external_source) &&
             (runtime_resident_consumer_count == 2'd2)))
            $fatal(1, "TF_PREDECODED_MODE_P4_PAIR_MISMATCH");
        if (command_mode_ge5_c !==
            (!((runtime_first_program_index >= 7'd4) &&
               (runtime_first_program_index <= 7'd6) &&
               (runtime_last_program_index == runtime_first_program_index) &&
               runtime_p3_external_source) &&
             (runtime_first_program_index >= 7'd5)))
            $fatal(1, "TF_PREDECODED_MODE_GE5_MISMATCH");
    end
`else
    assign control_state_q = C_IDLE;
`endif

    wire start_ready_local_c = rst_n && !clear &&
        ctrl_is_idle_q && !fault &&
        command_start_legal_c && command_source_ready_c;
    wire restore_start_ready_local_c = rst_n && !clear &&
        ctrl_is_idle_q && !fault &&
        (restore_generation != 8'd0) &&
        p3_context_valid[restore_context_slot] &&
        !p3_context_leased[restore_context_slot] &&
        weighted_identity_context_valid[restore_context_slot] &&
        (weighted_identity_context_generation[
             restore_context_slot*8 +: 8] == restore_generation) &&
        (p3_context_generation[
             restore_context_slot*16 +: 16] ==
         {8'd0, restore_generation}) &&
        (p3_context_epoch[
             restore_context_slot*16 +: 16] != 16'd0);

    assign start_ready = start_ready_local_c && !restore_start_valid;
    assign command_start_fire = start_valid && start_ready;
    assign restore_start_ready = restore_start_ready_local_c && !start_valid;
    assign restore_start_fire = restore_start_valid && restore_start_ready;

    assign supervisor_start_valid =
        ctrl_state_oh_q[B_CTRL_SUPERVISOR_START] && !fault;
    assign runtime_source_ready =
        command_p3_source_q ?
            p3_context_leased[command_context_q] :
            ((command_first_q == 7'd0) ? stage3_frame_ready :
             activation_active_valid);
    assign clear_ready = supervisor_clear_ready &&
        ((ctrl_is_idle_q && !stage3_provider_busy) ||
         ctrl_state_oh_q[B_CTRL_FAULT]);
    assign busy = !ctrl_is_idle_q &&
                  !ctrl_state_oh_q[B_CTRL_DONE] &&
                  !ctrl_state_oh_q[B_CTRL_FAULT];
    assign restore_busy = busy && control_restore_q;
    assign done = ctrl_state_oh_q[B_CTRL_DONE] && !control_restore_q &&
                  !fault;
    assign restore_done = ctrl_state_oh_q[B_CTRL_DONE] &&
                          control_restore_q && !fault;
    assign fault = control_fault_q || supervisor_fault ||
                   stage3_provider_fault || p3_fault;
    assign restore_fault = fault;
    assign compute_quiescent = weighted_compute_quiescent;
    assign external_endpoint_fault = external_endpoint_fault_q;

    // The shared fabric consumes only a registered endpoint indication.  All
    // raw Transformer diagnostics remain local and are already sticky in the
    // core fault state; registering their compact OR prevents a P3/control
    // fault from traversing the shared fabric and rebuilding a long
    // combinational fault cone inside the inactive Conv core.
    always_ff @(posedge clk) begin
        if (!rst_n || clear)
            external_endpoint_fault_q <= 1'b0;
        else
            external_endpoint_fault_q <= stage3_provider_fault || p3_fault ||
                weighted_local_endpoint_fault ||
                supervisor_local_endpoint_fault;
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            external_compute_stage_done_q <= 1'b0;
            external_compute_stage_active_q <= 1'b0;
            external_compute_staged_ready_q <= 1'b0;
            external_compute_copy_active_q <= 1'b0;
            external_compute_copy_done_q <= 1'b0;
            external_compute_busy_q <= 1'b0;
            external_compute_done_q <= 1'b0;
        end else begin
            external_compute_stage_done_q <= external_compute_stage_done;
            external_compute_stage_active_q <= external_compute_stage_active;
            external_compute_staged_ready_q <= external_compute_staged_ready;
            external_compute_copy_active_q <= external_compute_copy_active;
            external_compute_copy_done_q <= external_compute_copy_done;
            external_compute_busy_q <= external_compute_busy;
            external_compute_done_q <= external_compute_done;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            weighted_busy_q <= 1'b0;
            weighted_done_q <= 1'b0;
            weighted_fault_q <= 1'b0;
        end else begin
            weighted_busy_q <= weighted_busy;
            weighted_done_q <= weighted_done;
            weighted_fault_q <= weighted_fault;
        end
    end

    // The shared result queue already holds payload stable until READY.  This
    // one-bit presentation token therefore cuts VALID without duplicating the
    // 1210-bit result payload.  Upstream READY is issued only when the weighted
    // endpoint actually retires the retained beat. Optional lookahead retains
    // that token only when the source certifies the next owned result; the
    // default enables zero-bubble consecutive presentation.
    assign external_compute_result_ready =
        external_compute_result_valid_q &&
        weighted_external_compute_result_ready;
    v5_p24_result_presentation_token #(
        .ENABLE_LOOKAHEAD(ENABLE_RESULT_LOOKAHEAD)
    ) u_result_presentation (
        .clk(clk), .rst_n(rst_n), .clear(clear || external_compute_fault),
        .source_valid(external_compute_result_valid),
        .source_follow_valid(external_compute_result_follow_valid),
        .consumer_ready(weighted_external_compute_result_ready),
        .presented_valid(external_compute_result_valid_q)
    );

    assign p3_capture_begin_valid = ctrl_is_capture_begin_q &&
        !control_fault_q && !supervisor_fault &&
        !stage3_provider_fault && !p3_fault;
    assign p3_lease_valid = ctrl_is_lease_q &&
        !control_fault_q && !supervisor_fault &&
        !stage3_provider_fault && !p3_fault;
    assign p3_lease_context =
        ctrl_is_lease_second_q ? 1'b1 : command_p3_context_q;
    assign p3_release_valid = ctrl_is_release_q &&
        !control_fault_q && !supervisor_fault &&
        !stage3_provider_fault && !p3_fault;
    assign p3_release_context =
        ctrl_is_release_second_q ? 1'b1 : command_p3_context_q;
    assign stage3_frame_release_valid = ctrl_is_frame_release_q &&
        !control_fault_q && !supervisor_fault &&
        !stage3_provider_fault && !p3_fault;

    assign p3_restore_req_valid = ctrl_is_restore_req_q &&
        restore_req_lt_limit_q &&
        !control_fault_q && !supervisor_fault &&
        !stage3_provider_fault && !p3_fault;
    assign p3_restore_rsp_ready = ctrl_is_restore_req_q &&
        activation_preload_wr_ready &&
        !control_fault_q && !supervisor_fault &&
        !stage3_provider_fault && !p3_fault;

    assign supervisor_activation_preload_wr_ready =
        !ctrl_is_restore_mux_q ?
            activation_preload_wr_ready : 1'b0;
    assign supervisor_activation_preload_swap_ready =
        (!ctrl_state_oh_q[B_CTRL_RESTORE_SWAP] &&
         !ctrl_state_oh_q[B_CTRL_RESTORE_SWAP_WAIT]) ?
            activation_preload_swap_ready : 1'b0;
    assign supervisor_activation_preload_swap_done =
        (!ctrl_state_oh_q[B_CTRL_RESTORE_SWAP] &&
         !ctrl_state_oh_q[B_CTRL_RESTORE_SWAP_WAIT]) ?
            activation_preload_swap_done : 1'b0;

    always_comb begin
        activation_preload_wr_valid =
            supervisor_activation_preload_wr_valid;
        activation_preload_wr_position =
            supervisor_activation_preload_wr_position;
        activation_preload_wr_tile =
            supervisor_activation_preload_wr_tile;
        activation_preload_wr_valid_lanes =
            supervisor_activation_preload_wr_valid_lanes;
        activation_preload_wr_data =
            supervisor_activation_preload_wr_data;
        activation_preload_swap_valid =
            supervisor_activation_preload_swap_valid;
        if (ctrl_is_restore_mux_q) begin
            activation_preload_wr_valid = p3_restore_rsp_valid;
            activation_preload_wr_position = p3_restore_rsp_position;
            activation_preload_wr_tile = {3'd0, p3_restore_rsp_tile};
            activation_preload_wr_valid_lanes =
                p3_restore_rsp_valid_lanes;
            activation_preload_wr_data = p3_restore_rsp_data;
        end
        if (ctrl_state_oh_q[B_CTRL_RESTORE_SWAP])
            activation_preload_swap_valid = 1'b1;
    end

    wire front_p3_postcheck_bad_c =
        !p3_context_valid[command_context_q] ||
        (p3_context_generation[command_context_q*16 +: 16] !=
         {8'd0, command_generation_q}) ||
        (p3_context_epoch[command_context_q*16 +: 16] !=
         select_p3_epoch(
             command_context_q,
             command_p3_epoch0_q,
             command_p3_epoch1_q)) ||
        !weighted_identity_context_valid[command_context_q] ||
        (weighted_identity_context_generation[command_context_q*8 +: 8] !=
         command_generation_q);

    always_comb begin
        ctrl_state_oh_d = ctrl_state_oh_q;
        if (clear) begin
            ctrl_state_oh_d = OH_CTRL_IDLE;
        end else begin
            if (start_valid && restore_start_valid && ctrl_is_idle_q) begin
                ctrl_state_oh_d = 16'b1 << B_CTRL_FAULT;
            end else if (command_start_fire) begin
                ctrl_state_oh_d =
                    (runtime_first_program_index == 7'd0) ?
                        (16'b1 << B_CTRL_CAPTURE_BEGIN) :
                    runtime_p3_external_source ?
                        (16'b1 << B_CTRL_LEASE_FIRST) :
                        (16'b1 << B_CTRL_SUPERVISOR_START);
            end else if (restore_start_fire) begin
                ctrl_state_oh_d = 16'b1 << B_CTRL_RESTORE_LEASE;
            end

            case (1'b1)
                ctrl_state_oh_q[B_CTRL_IDLE]: begin end
                ctrl_state_oh_q[B_CTRL_CAPTURE_BEGIN]: begin
                    if (p3_capture_begin_valid && p3_capture_begin_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_SUPERVISOR_START;
                end
                ctrl_state_oh_q[B_CTRL_LEASE_FIRST]: begin
                    if (p3_lease_valid && p3_lease_ready) begin
                        if (command_consumer_count_q == 2'd2)
                            ctrl_state_oh_d = 16'b1 << B_CTRL_LEASE_SECOND;
                        else
                            ctrl_state_oh_d =
                                16'b1 << B_CTRL_SUPERVISOR_START;
                    end
                end
                ctrl_state_oh_q[B_CTRL_LEASE_SECOND]: begin
                    if (p3_lease_valid && p3_lease_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_SUPERVISOR_START;
                end
                ctrl_state_oh_q[B_CTRL_SUPERVISOR_START]: begin
                    if (supervisor_start_valid && supervisor_start_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_SUPERVISOR_RUN;
                end
                ctrl_state_oh_q[B_CTRL_SUPERVISOR_RUN]: begin
                    if (supervisor_done) begin
                        if (command_is_front_q) begin
                            if (front_p3_postcheck_bad_c)
                                ctrl_state_oh_d = 16'b1 << B_CTRL_FAULT;
                            else
                                ctrl_state_oh_d =
                                    16'b1 << B_CTRL_FRAME_RELEASE;
                        end else if (command_is_p4_q) begin
                            ctrl_state_oh_d = 16'b1 << B_CTRL_RELEASE_FIRST;
                        end else begin
                            ctrl_state_oh_d = 16'b1 << B_CTRL_DONE;
                        end
                    end
                end
                ctrl_state_oh_q[B_CTRL_FRAME_RELEASE]: begin
                    if (stage3_frame_release_valid &&
                        stage3_frame_release_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_DONE;
                end
                ctrl_state_oh_q[B_CTRL_RELEASE_FIRST]: begin
                    if (p3_release_valid && p3_release_ready) begin
                        if (command_consumer_count_q == 2'd2)
                            ctrl_state_oh_d = 16'b1 << B_CTRL_RELEASE_SECOND;
                        else
                            ctrl_state_oh_d = 16'b1 << B_CTRL_DONE;
                    end
                end
                ctrl_state_oh_q[B_CTRL_RELEASE_SECOND]: begin
                    if (p3_release_valid && p3_release_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_DONE;
                end
                ctrl_state_oh_q[B_CTRL_RESTORE_LEASE]: begin
                    if (p3_lease_valid && p3_lease_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_RESTORE_STREAM;
                end
                ctrl_state_oh_q[B_CTRL_RESTORE_STREAM]: begin
                    if (p3_restore_rsp_valid && p3_restore_rsp_ready &&
                        (restore_responses_q == 11'(P3_RECORDS - 1)))
                        ctrl_state_oh_d = 16'b1 << B_CTRL_RESTORE_SWAP;
                end
                ctrl_state_oh_q[B_CTRL_RESTORE_SWAP]: begin
                    if (activation_preload_swap_valid &&
                        activation_preload_swap_ready) begin
                        if (activation_preload_swap_done)
                            ctrl_state_oh_d =
                                16'b1 << B_CTRL_RESTORE_RELEASE;
                        else
                            ctrl_state_oh_d =
                                16'b1 << B_CTRL_RESTORE_SWAP_WAIT;
                    end
                end
                ctrl_state_oh_q[B_CTRL_RESTORE_SWAP_WAIT]: begin
                    if (activation_preload_swap_done)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_RESTORE_RELEASE;
                end
                ctrl_state_oh_q[B_CTRL_RESTORE_RELEASE]: begin
                    if (p3_release_valid && p3_release_ready)
                        ctrl_state_oh_d = 16'b1 << B_CTRL_DONE;
                end
                ctrl_state_oh_q[B_CTRL_DONE]:
                    ctrl_state_oh_d = OH_CTRL_IDLE;
                ctrl_state_oh_q[B_CTRL_FAULT]: begin end
                default:
                    ctrl_state_oh_d = 16'b1 << B_CTRL_FAULT;
            endcase

            if (weighted_p3_write_fire && !p3_capture_ready)
                ctrl_state_oh_d = 16'b1 << B_CTRL_FAULT;

            if (command_p3_source_q &&
                ((weighted_ext_req_valid && weighted_ext_req_ready &&
                  (weighted_ext_req_group > 6'd3)) ||
                 (p3_read_rsp_valid && p3_read_rsp_ready &&
                  (p3_read_rsp_context != p3_provider_context_q))))
                ctrl_state_oh_d = 16'b1 << B_CTRL_FAULT;

            if (!ctrl_is_idle_q &&
                !ctrl_state_oh_q[B_CTRL_FAULT] &&
                (supervisor_fault || stage3_provider_fault || p3_fault))
                ctrl_state_oh_d = 16'b1 << B_CTRL_FAULT;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            ctrl_state_oh_q          <= OH_CTRL_IDLE;
            ctrl_is_idle_q           <= 1'b1;
            ctrl_is_capture_begin_q  <= 1'b0;
            ctrl_is_lease_q          <= 1'b0;
            ctrl_is_lease_second_q   <= 1'b0;
            ctrl_is_release_q        <= 1'b0;
            ctrl_is_release_second_q <= 1'b0;
            ctrl_is_frame_release_q  <= 1'b0;
            ctrl_is_restore_req_q    <= 1'b0;
            ctrl_is_restore_mux_q    <= 1'b0;
        end else begin
            ctrl_state_oh_q          <= ctrl_state_oh_d;
            ctrl_is_idle_q           <= ctrl_state_oh_d[B_CTRL_IDLE];
            ctrl_is_capture_begin_q  <= ctrl_state_oh_d[B_CTRL_CAPTURE_BEGIN];
            ctrl_is_lease_q          <= ctrl_state_oh_d[B_CTRL_LEASE_FIRST] ||
                                        ctrl_state_oh_d[B_CTRL_LEASE_SECOND] ||
                                        ctrl_state_oh_d[B_CTRL_RESTORE_LEASE];
            ctrl_is_lease_second_q   <= ctrl_state_oh_d[B_CTRL_LEASE_SECOND];
            ctrl_is_release_q        <= ctrl_state_oh_d[B_CTRL_RELEASE_FIRST] ||
                                        ctrl_state_oh_d[B_CTRL_RELEASE_SECOND] ||
                                        ctrl_state_oh_d[B_CTRL_RESTORE_RELEASE];
            ctrl_is_release_second_q <= ctrl_state_oh_d[B_CTRL_RELEASE_SECOND];
            ctrl_is_frame_release_q  <= ctrl_state_oh_d[B_CTRL_FRAME_RELEASE];
            ctrl_is_restore_req_q    <= ctrl_state_oh_d[B_CTRL_RESTORE_STREAM];
            ctrl_is_restore_mux_q    <= ctrl_state_oh_d[B_CTRL_RESTORE_STREAM];
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            restore_req_lt_limit_q <= 1'b0;
            control_fault_q <= 1'b0;
            control_restore_q <= 1'b0;
            command_first_q <= 7'd0;
            command_last_q <= 7'(LAST_PROGRAM_INDEX);
            command_context_q <= 1'b0;
            command_expect_result_q <= 1'b1;
            command_p3_source_q <= 1'b0;
            command_consumer_count_q <= 2'd1;
            command_generation_q <= 8'd0;
            command_p3_epoch0_q <= 16'd0;
            command_p3_epoch1_q <= 16'd0;
            command_p3_context_q <= 1'b0;
            command_selected_p3_epoch_q <= 16'd0;
            command_is_front_q <= 1'b0;
            command_is_p4_q <= 1'b0;
            command_is_suffix_q <= 1'b0;
            p3_provider_context_q <= 1'b0;
            restore_req_position_q <= '0;
            restore_req_tile_q <= '0;
            restore_requests_q <= '0;
            restore_responses_q <= '0;
            cycle_active_q <= 1'b0;
            total_cycles <= '0;
        end else begin
            if (start_valid && restore_start_valid &&
                ctrl_is_idle_q) begin
                control_fault_q <= 1'b1;
            end else if (command_start_fire) begin
                command_first_q <= runtime_first_program_index;
                command_last_q <= runtime_last_program_index;
                command_context_q <= runtime_context_slot;
                command_p3_context_q <= runtime_context_slot;
                command_expect_result_q <= runtime_expect_result;
                command_p3_source_q <= runtime_p3_external_source;
                command_consumer_count_q <=
                    runtime_resident_consumer_count;
                command_generation_q <= runtime_generation;
                command_p3_epoch0_q <= p3_context_epoch[0 +: 16];
                command_p3_epoch1_q <= p3_context_epoch[16 +: 16];
                if (runtime_first_program_index == 7'd0) begin
                    unique case (runtime_context_slot)
                        1'b0: begin
                            command_p3_epoch0_q <= next_p3_epoch(
                                p3_context_epoch[0 +: 16]);
                            command_selected_p3_epoch_q <= next_p3_epoch(
                                p3_context_epoch[0 +: 16]);
                        end
                        1'b1: begin
                            command_p3_epoch1_q <= next_p3_epoch(
                                p3_context_epoch[16 +: 16]);
                            command_selected_p3_epoch_q <= next_p3_epoch(
                                p3_context_epoch[16 +: 16]);
                        end
                        default: begin
                            command_p3_epoch0_q <= 16'd0;
                            command_p3_epoch1_q <= 16'd0;
                            command_selected_p3_epoch_q <= 16'd0;
                        end
                    endcase
                end else begin
                    command_selected_p3_epoch_q <= select_p3_epoch(
                        runtime_context_slot, p3_context_epoch[0 +: 16],
                        p3_context_epoch[16 +: 16]);
                end
                command_is_front_q <=
                    (runtime_first_program_index == 7'd0);
                command_is_p4_q <= runtime_p3_external_source &&
                    (runtime_first_program_index >= 7'd4) &&
                    (runtime_first_program_index <= 7'd6) &&
                    (runtime_last_program_index ==
                     runtime_first_program_index);
                command_is_suffix_q <=
                    (runtime_first_program_index >= 7'd5);
                control_restore_q <= 1'b0;
                cycle_active_q <= 1'b1;
                total_cycles <= '0;
            end else if (restore_start_fire) begin
                command_context_q <= restore_context_slot;
                command_p3_context_q <= restore_context_slot;
                command_generation_q <= restore_generation;
                command_p3_epoch0_q <= p3_context_epoch[0 +: 16];
                command_p3_epoch1_q <= p3_context_epoch[16 +: 16];
                command_selected_p3_epoch_q <= select_p3_epoch(
                    restore_context_slot, p3_context_epoch[0 +: 16],
                    p3_context_epoch[16 +: 16]);
                command_first_q <= 7'd0;
                command_last_q <= 7'd0;
                command_expect_result_q <= 1'b0;
                command_p3_source_q <= 1'b0;
                command_consumer_count_q <= 2'd1;
                command_is_front_q <= 1'b0;
                command_is_p4_q <= 1'b0;
                command_is_suffix_q <= 1'b0;
                control_restore_q <= 1'b1;
                restore_req_position_q <= '0;
                restore_req_tile_q <= '0;
                restore_requests_q <= '0;
                restore_req_lt_limit_q <= (11'(P3_RECORDS) != 11'd0);
                restore_responses_q <= '0;
            end else if (cycle_active_q) begin
                total_cycles <= total_cycles + 64'd1;
                if (ctrl_state_oh_q[B_CTRL_DONE] || fault)
                    cycle_active_q <= 1'b0;
            end

            if (ctrl_state_oh_q[B_CTRL_SUPERVISOR_RUN] &&
                supervisor_done && command_is_front_q &&
                front_p3_postcheck_bad_c)
                control_fault_q <= 1'b1;

            if (ctrl_state_oh_q[B_CTRL_RESTORE_STREAM]) begin
                if (p3_restore_req_valid && p3_restore_req_ready) begin
                    restore_requests_q <= restore_requests_q + 1'b1;
                    restore_req_lt_limit_q <=
                        ((restore_requests_q + 11'd1) < 11'(P3_RECORDS));
                    if (restore_req_tile_q == 3'd5) begin
                        restore_req_tile_q <= 3'd0;
                        restore_req_position_q <=
                            restore_req_position_q + 1'b1;
                    end else begin
                        restore_req_tile_q <= restore_req_tile_q + 1'b1;
                    end
                end
                if (p3_restore_rsp_valid && p3_restore_rsp_ready)
                    restore_responses_q <= restore_responses_q + 1'b1;
            end

            if (!(|ctrl_state_oh_q))
                control_fault_q <= 1'b1;

            if (command_p3_source_q && weighted_ext_cfg_valid &&
                weighted_ext_cfg_ready)
                p3_provider_context_q <= weighted_ext_cfg_context;

            if (weighted_p3_write_fire && !p3_capture_ready)
                control_fault_q <= 1'b1;

            if (command_p3_source_q &&
                ((weighted_ext_req_valid && weighted_ext_req_ready &&
                  (weighted_ext_req_group > 6'd3)) ||
                 (p3_read_rsp_valid && p3_read_rsp_ready &&
                  (p3_read_rsp_context != p3_provider_context_q))))
                control_fault_q <= 1'b1;

            if (!ctrl_is_idle_q &&
                !ctrl_state_oh_q[B_CTRL_FAULT] &&
                (supervisor_fault || stage3_provider_fault || p3_fault))
                control_fault_q <= 1'b1;
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (!$onehot(ctrl_state_oh_q))
            $fatal(1, "TF_CTRL_STATE_NOT_ONEHOT");
        if (ctrl_is_idle_q !== (control_state_q == C_IDLE))
            $fatal(1, "TF_CTRL_IDLE_FLAG_DRIFT");
        if (ctrl_is_capture_begin_q !== (control_state_q == C_CAPTURE_BEGIN))
            $fatal(1, "TF_CTRL_CAPTURE_BEGIN_FLAG_DRIFT");
        if (ctrl_is_lease_q !==
            ((control_state_q == C_LEASE_FIRST) ||
             (control_state_q == C_LEASE_SECOND) ||
             (control_state_q == C_RESTORE_LEASE)))
            $fatal(1, "TF_CTRL_LEASE_FLAG_DRIFT");
        if (ctrl_is_lease_second_q !== (control_state_q == C_LEASE_SECOND))
            $fatal(1, "TF_CTRL_LEASE_SECOND_FLAG_DRIFT");
        if (ctrl_is_release_q !==
            ((control_state_q == C_RELEASE_FIRST) ||
             (control_state_q == C_RELEASE_SECOND) ||
             (control_state_q == C_RESTORE_RELEASE)))
            $fatal(1, "TF_CTRL_RELEASE_FLAG_DRIFT");
        if (ctrl_is_release_second_q !== (control_state_q == C_RELEASE_SECOND))
            $fatal(1, "TF_CTRL_RELEASE_SECOND_FLAG_DRIFT");
        if (ctrl_is_frame_release_q !== (control_state_q == C_FRAME_RELEASE))
            $fatal(1, "TF_CTRL_FRAME_RELEASE_FLAG_DRIFT");
        if (ctrl_is_restore_req_q !== (control_state_q == C_RESTORE_STREAM))
            $fatal(1, "TF_CTRL_RESTORE_REQ_FLAG_DRIFT");
        if (ctrl_is_restore_mux_q !== (control_state_q == C_RESTORE_STREAM))
            $fatal(1, "TF_CTRL_RESTORE_MUX_FLAG_DRIFT");
        if (ctrl_is_restore_req_q &&
            (restore_req_lt_limit_q !== (restore_requests_q < 11'(P3_RECORDS))))
            $fatal(1, "TF_CTRL_RESTORE_LIMIT_FLAG_DRIFT");
    end
    // synthesis translate_on
`endif

    v5_p24_stage3_downsample_activation_provider u_stage3_provider (
        .clk(clk), .rst_n(rst_n), .clear(weighted_clear),
        .preload_valid(stage3_preload_valid),
        .preload_ready(stage3_preload_ready),
        .preload_addr(stage3_preload_addr),
        .preload_data(stage3_preload_data),
        .preload_last(stage3_preload_last),
        .preload_done(stage3_preload_done),
        .frame_ready(stage3_frame_ready),
        .frame_release_valid(stage3_frame_release_valid),
        .frame_release_ready(stage3_frame_release_ready),
        .cfg_valid(stage3_cfg_valid), .cfg_ready(stage3_cfg_ready),
        .busy(stage3_provider_busy), .done(stage3_provider_done),
        .fault(stage3_provider_fault),
        .req_valid(stage3_req_valid), .req_ready(stage3_req_ready),
        .req_position(stage3_req_position),
        .req_group(stage3_req_group[4:0]),
        .rsp_valid(stage3_rsp_valid), .rsp_ready(stage3_rsp_ready),
        .rsp_position(stage3_rsp_position), .rsp_group(stage3_rsp_group),
        .activation_rsp_spike(stage3_rsp_spike),
        .activation_rsp_lane_valid(stage3_rsp_lane_valid),
        .activation_rsp_dw_spike(stage3_rsp_dw_spike),
        .activation_rsp_pe_lane_valid(stage3_rsp_pe_lane_valid),
        .accepted_requests(stage3_provider_requests),
        .retired_responses(stage3_provider_responses),
        .physical_reads(stage3_provider_physical_reads),
        .padding_responses(stage3_provider_padding),
        .request_backpressure_cycles(stage3_provider_req_bp),
        .response_backpressure_cycles(stage3_provider_rsp_bp),
        .run_cycles(stage3_provider_cycles)
    );

    logic p3_restore_rsp_raw_valid;
    logic p3_restore_rsp_raw_ready;
    logic [7:0] p3_restore_rsp_raw_position;
    logic [2:0] p3_restore_rsp_raw_tile;
    logic [4:0] p3_restore_rsp_raw_valid_lanes;
    logic [71:0] p3_restore_rsp_raw_data;
    v5_p24_ready_cut_head_tail2 #(
        .PAYLOAD_W(8 + 3 + 5 + 72)
    ) u_p3_restore_rsp_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear || ctrl_is_idle_q),
        .s_valid(p3_restore_rsp_raw_valid),
        .s_ready(p3_restore_rsp_raw_ready),
        .s_payload({p3_restore_rsp_raw_position,
                    p3_restore_rsp_raw_tile,
                    p3_restore_rsp_raw_valid_lanes,
                    p3_restore_rsp_raw_data}),
        .m_valid(p3_restore_rsp_valid),
        .m_ready(p3_restore_rsp_ready),
        .m_payload({p3_restore_rsp_position,
                    p3_restore_rsp_tile,
                    p3_restore_rsp_valid_lanes,
                    p3_restore_rsp_data})
    );

    logic p3_read_req_cut_s_ready;
    logic [7:0] p3_read_req_cut_position;
    logic [1:0] p3_read_req_cut_group;
    v5_p24_ready_cut_head_tail2 #(
        .PAYLOAD_W(1 + 8 + 2)
    ) u_p3_read_req_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear || ctrl_is_idle_q ||
               ctrl_state_oh_q[B_CTRL_FAULT]),
        .s_valid(weighted_ext_req_valid && command_p3_source_q &&
                 (weighted_ext_req_group <= 6'd3)),
        .s_ready(p3_read_req_cut_s_ready),
        .s_payload({p3_provider_context_q,
                    weighted_ext_req_position,
                    weighted_ext_req_group[1:0]}),
        .m_valid(p3_read_req_valid),
        .m_ready(p3_read_req_ready),
        .m_payload({p3_read_req_context,
                    p3_read_req_cut_position,
                    p3_read_req_cut_group})
    );

    v5_p24_dual_context_store u_p3_context_store (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .capture_begin_valid(p3_capture_begin_valid),
        .capture_begin_ready(p3_capture_begin_ready),
        .capture_begin_context(command_p3_context_q),
        .capture_begin_generation({8'd0, command_generation_q}),
        .capture_begin_epoch(command_selected_p3_epoch_q),
        .capture_begin_expected_count(11'(P3_RECORDS)),
        .capture_valid(weighted_p3_write_fire),
        .capture_ready(p3_capture_ready),
        .capture_context(weighted_p3_write_context),
        .capture_generation({8'd0, command_generation_q}),
        .capture_epoch(command_selected_p3_epoch_q),
        .capture_position(weighted_p3_write_position),
        .capture_tile(weighted_p3_write_tile[2:0]),
        .capture_valid_lanes(weighted_p3_write_valid_lanes),
        .capture_data(weighted_p3_write_data),
        .capture_last((weighted_p3_write_position == 8'd195) &&
                      (weighted_p3_write_tile == 5'd5)),
        .capture_active(), .capture_active_context(),
        .capture_next_position(), .capture_next_tile(),
        .capture_publish(p3_capture_publish),
        .capture_publish_context(p3_capture_publish_context),
        .capture_publish_generation(p3_capture_publish_generation),
        .capture_publish_epoch(p3_capture_publish_epoch),
        .lease_valid(p3_lease_valid), .lease_ready(p3_lease_ready),
        .lease_context(p3_lease_context),
        .lease_generation({8'd0, command_generation_q}),
        .lease_epoch(ctrl_is_lease_second_q ?
            command_p3_epoch1_q : command_selected_p3_epoch_q),
        .lease_grant(p3_lease_grant), .lease_grant_context(),
        .release_valid(p3_release_valid),
        .release_ready(p3_release_ready),
        .release_context(p3_release_context),
        .release_generation({8'd0, command_generation_q}),
        .release_epoch(ctrl_is_release_second_q ?
            command_p3_epoch1_q : command_selected_p3_epoch_q),
        .release_done(p3_release_done), .release_done_context(),
        .read_req_valid(p3_read_req_valid),
        .read_req_ready(p3_read_req_ready),
        .read_req_context(p3_read_req_context),
        .read_req_generation({8'd0, command_generation_q}),
        .read_req_epoch(select_p3_epoch(
            p3_read_req_context, command_p3_epoch0_q,
            command_p3_epoch1_q)),
        .read_req_position(p3_read_req_cut_position),
        .read_req_group(p3_read_req_cut_group),
        .read_rsp_valid(p3_read_rsp_valid),
        .read_rsp_ready(p3_read_rsp_ready),
        .read_rsp_context(p3_read_rsp_context),
        .read_rsp_generation(), .read_rsp_epoch(),
        .read_rsp_position(p3_read_rsp_position),
        .read_rsp_group(p3_read_rsp_group),
        .read_rsp_data(p3_read_rsp_data),
        .restore_req_valid(p3_restore_req_valid),
        .restore_req_ready(p3_restore_req_ready),
        .restore_req_context(command_p3_context_q),
        .restore_req_generation({8'd0, command_generation_q}),
        .restore_req_epoch(command_selected_p3_epoch_q),
        .restore_req_position(restore_req_position_q),
        .restore_req_tile(restore_req_tile_q),
        .restore_rsp_valid(p3_restore_rsp_raw_valid),
        .restore_rsp_ready(p3_restore_rsp_raw_ready),
        .restore_rsp_context(), .restore_rsp_generation(),
        .restore_rsp_epoch(),
        .restore_rsp_position(p3_restore_rsp_raw_position),
        .restore_rsp_tile(p3_restore_rsp_raw_tile),
        .restore_rsp_valid_lanes(p3_restore_rsp_raw_valid_lanes),
        .restore_rsp_data(p3_restore_rsp_raw_data),
        .context_valid(p3_context_valid),
        .context_leased(p3_context_leased),
        .context_generation(p3_context_generation),
        .context_epoch(p3_context_epoch),
        .fault(p3_fault)
    );

    assign weighted_ext_source_ready = command_p3_source_q ?
        (p3_context_leased[command_context_q] &&
         ((command_consumer_count_q != 2'd2) ||
          p3_context_leased[1])) : stage3_frame_ready;
    assign stage3_cfg_valid = weighted_ext_cfg_valid &&
                              !command_p3_source_q;
    assign weighted_ext_cfg_ready = command_p3_source_q ?
        weighted_ext_source_ready : stage3_cfg_ready;
    assign stage3_req_valid = weighted_ext_req_valid &&
                              !command_p3_source_q;
    assign stage3_req_position = weighted_ext_req_position;
    assign stage3_req_group = weighted_ext_req_group;
    assign weighted_ext_req_ready = command_p3_source_q ?
        p3_read_req_cut_s_ready : stage3_req_ready;
    assign stage3_rsp_ready = !command_p3_source_q ?
        weighted_ext_rsp_ready : 1'b0;
    assign p3_read_rsp_ready = command_p3_source_q ?
        weighted_ext_rsp_ready : 1'b0;

    always_comb begin
        weighted_ext_rsp_valid = stage3_rsp_valid;
        weighted_ext_rsp_position = stage3_rsp_position;
        weighted_ext_rsp_group = {1'b0, stage3_rsp_group};
        weighted_ext_rsp_spike = stage3_rsp_spike;
        weighted_ext_rsp_lane_valid = stage3_rsp_lane_valid;
        if (command_p3_source_q) begin
            weighted_ext_rsp_valid = p3_read_rsp_valid;
            weighted_ext_rsp_position = p3_read_rsp_position;
            weighted_ext_rsp_group = {4'd0, p3_read_rsp_group};
            weighted_ext_rsp_spike = p3_read_rsp_data;
            weighted_ext_rsp_lane_valid = 32'hffff_ffff;
        end
    end

    wire att_share_valid;
    wire [863:0] att_share_a;
    wire [95:0] att_share_b;
    wire [895:0] att_share_p;
    v5_p24_transformer_weighted_layer #(
        .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
        .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
        .ENABLE_TF_PRIVATE_LINEAR(ENABLE_TF_PRIVATE_LINEAR),
        .PRIVATE_SPATIAL_LANES(TF_PRIVATE_SPATIAL_LANES),
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .PE_COUNT(PE_COUNT), .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS),
        .USE_EXTERNAL_COMPUTE(USE_EXTERNAL_COMPUTE),
        .ENABLE_EXACT_EVENT_SUPPORT(
            ENABLE_G2_EXACT_EVENT_SUPPORT || ENABLE_TF_MASK_PREFETCH),
        .MIN_EVENT_SUPPORT_GROUPS(2),
        .MIN_PRIVATE_EVENT_SUPPORT_GROUPS(2),
        .MAX_EVENT_SUPPORT_GROUPS(ENABLE_TF_MASK_PREFETCH ? 24 : 36),
        // The compact exact synopsis now covers every resident TF position.
        .EVENT_SUPPORT_POSITIONS(196),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH(
            ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH),
        .ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT(1)
    ) u_weighted_layer (
        .att_share_valid(att_share_valid),.att_share_a(att_share_a),
        .att_share_b(att_share_b),.att_share_p(att_share_p),

        .tf_support_full_positions(tf_support_full_positions),
        .winograd_layer_enable(winograd_layer_enable),
        .clk(clk), .rst_n(rst_n),
        .clear(weighted_clear), .clear_ready(weighted_clear_ready),
        .preload_activation_wr_valid(activation_preload_wr_valid),
        .preload_activation_wr_ready(activation_preload_wr_ready),
        .preload_activation_wr_position(activation_preload_wr_position),
        .preload_activation_wr_tile(activation_preload_wr_tile[4:0]),
        .preload_activation_wr_valid_lanes(
            activation_preload_wr_valid_lanes),
        .preload_activation_wr_data(activation_preload_wr_data),
        .preload_activation_swap_valid(activation_preload_swap_valid),
        .preload_activation_swap_ready(activation_preload_swap_ready),
        .preload_activation_swap_done(activation_preload_swap_done),
        .activation_active_valid(activation_active_valid),
        .activation_active_epoch(activation_active_epoch),
        .activation_write_epoch(activation_write_epoch),
        .external_activation_source_ready(weighted_ext_source_ready),
        .external_activation_cfg_valid(weighted_ext_cfg_valid),
        .external_activation_cfg_context_slot(weighted_ext_cfg_context),
        .external_activation_cfg_ready(weighted_ext_cfg_ready),
        .external_activation_req_valid(weighted_ext_req_valid),
        .external_activation_req_ready(weighted_ext_req_ready),
        .external_activation_req_position(weighted_ext_req_position),
        .external_activation_req_group(weighted_ext_req_group),
        .external_activation_rsp_valid(weighted_ext_rsp_valid),
        .external_activation_rsp_ready(weighted_ext_rsp_ready),
        .external_activation_rsp_position(weighted_ext_rsp_position),
        .external_activation_rsp_group(weighted_ext_rsp_group),
        .external_activation_rsp_spike(weighted_ext_rsp_spike),
        .external_activation_rsp_lane_valid(weighted_ext_rsp_lane_valid),
        .external_activation_rsp_dw_spike(stage3_rsp_dw_spike),
        .external_activation_rsp_pe_lane_valid(
            stage3_rsp_pe_lane_valid),
        .external_activation_rsp_depthwise(1'b0),
        .external_compute_stage_begin_valid(
            external_compute_stage_begin_valid),
        .external_compute_stage_begin_ready(
            external_compute_stage_begin_ready),
        .external_compute_stage_begin_group_count(
            external_compute_stage_begin_group_count),
        .external_compute_stage_begin_output_count(
            external_compute_stage_begin_output_count),
        .external_compute_stage_begin_tile_tag(
            external_compute_stage_begin_tile_tag),
        .external_compute_stage_weight_valid(
            external_compute_stage_weight_valid),
        .external_compute_stage_weight_ready(
            external_compute_stage_weight_ready),
        .external_compute_stage_weight_data(
            external_compute_stage_weight_data),
        .external_compute_stage_weight_last(
            external_compute_stage_weight_last),
        .external_compute_stage_bias_valid(
            external_compute_stage_bias_valid),
        .external_compute_stage_bias_ready(
            external_compute_stage_bias_ready),
        .external_compute_stage_bias_data(
            external_compute_stage_bias_data),
        .external_compute_stage_bias_last(
            external_compute_stage_bias_last),
        .external_compute_stage_done(external_compute_stage_done_q),
        .external_compute_stage_active(external_compute_stage_active_q),
        .external_compute_staged_ready(external_compute_staged_ready_q),
        .external_compute_activate_valid(
            external_compute_activate_valid),
        .external_compute_activate_ready(
            external_compute_activate_ready),
        .external_compute_copy_active(external_compute_copy_active_q),
        .external_compute_copy_done(external_compute_copy_done_q),
        .external_compute_start_valid(external_compute_start_valid),
        .external_compute_start_ready(external_compute_start_ready),
        .external_compute_cfg_position_count(
            external_compute_cfg_position_count),
        .external_compute_cfg_group_count(
            external_compute_cfg_group_count),
        .external_compute_cfg_depthwise(external_compute_cfg_depthwise),
        .external_compute_cfg_dual_position(external_compute_cfg_dual_position),
        .external_compute_cfg_winograd_f23(external_compute_cfg_winograd_f23),
        .external_compute_cfg_output_base(
            external_compute_cfg_output_base),
        .external_compute_cfg_tile_tag(external_compute_cfg_tile_tag),
        .external_compute_group_mask_valid(
            external_compute_group_mask_valid),
        .external_compute_group_mask_ready(
            external_compute_group_mask_ready),
        .external_compute_group_mask_position(
            external_compute_group_mask_position),
        .external_compute_group_mask_bits(
            external_compute_group_mask_bits),
        .external_compute_busy(external_compute_busy_q),
        .external_compute_done(external_compute_done_q),
        .external_compute_fault(external_compute_fault),
        .external_compute_activation_req_valid(
            external_compute_activation_req_valid),
        .external_compute_activation_req_ready(
            external_compute_activation_req_ready),
        .external_compute_activation_req_position(
            external_compute_activation_req_position),
        .external_compute_activation_req_group(
            external_compute_activation_req_group),
        .external_compute_activation_rsp_valid(
            external_compute_activation_rsp_valid),
        .external_compute_activation_rsp_ready(
            external_compute_activation_rsp_ready),
        .external_compute_activation_rsp_position(
            external_compute_activation_rsp_position),
        .external_compute_activation_rsp_group(
            external_compute_activation_rsp_group),
        .external_compute_activation_rsp_spike(
            external_compute_activation_rsp_spike),
        .external_compute_activation_rsp_winograd_spike(external_compute_activation_rsp_winograd_spike),
        .external_compute_activation_rsp_winograd_component(external_compute_activation_rsp_winograd_component),
        .external_compute_activation_rsp_lane_valid(
            external_compute_activation_rsp_lane_valid),
        .external_compute_activation_rsp_dw_spike(
            external_compute_activation_rsp_dw_spike),
        .external_compute_activation_rsp_pe_lane_valid(
            external_compute_activation_rsp_pe_lane_valid),
        .external_compute_result_valid(external_compute_result_valid_q),
        .external_compute_result_ready(
            weighted_external_compute_result_ready),
        .external_compute_result_position(external_compute_result_position),
        .external_compute_result_output_base(
            external_compute_result_output_base),
        .external_compute_result_tile_tag(
            external_compute_result_tile_tag),
        .external_compute_result_pe_mask(external_compute_result_pe_mask),
        .external_compute_result_acc(external_compute_result_acc),
        .compute_quiescent(weighted_compute_quiescent),
        .private_linear_active(private_linear_active),
        .layer_start_valid(weighted_start_valid),
        .layer_start_ready(weighted_start_ready),
        .layer_program_index(weighted_program_index),
        .layer_position_count(weighted_position_count[7:0]),
        .layer_in_h(weighted_in_h), .layer_in_w(weighted_in_w),
        .layer_out_h(weighted_out_h), .layer_out_w(weighted_out_w),
        .layer_in_channels(weighted_in_channels),
        .layer_in_channel_shift(weighted_in_channel_shift),
        .layer_group_count(weighted_group_count),
        .layer_kernel_size(weighted_kernel_size),
        .layer_stride(weighted_stride), .layer_padding(weighted_padding),
        .layer_linear_mode(weighted_linear_mode),
        .layer_depthwise(weighted_depthwise),
        .layer_output_tile_base(weighted_output_tile_base),
        .layer_output_channels(weighted_output_channels),
        .layer_weight_payload_base(weighted_weight_payload_base),
        .layer_bias_payload_base(weighted_bias_payload_base),
        .layer_weight_legacy_base(weighted_weight_legacy_base),
        .layer_bias_base_row(weighted_bias_base_row),
        .layer_output_shift(weighted_output_shift),
        .layer_residual_add(weighted_residual_add),
        .layer_save_identity(weighted_save_identity),
        .layer_external_route(weighted_external_route),
        .layer_external_activation_source(
            weighted_external_activation_source),
        .layer_generation(weighted_generation),
        .layer_context_slot(weighted_context_slot),
        .layer_resident_consumer_count(
            weighted_resident_consumer_count),
        .layer_tile_tag_base(weighted_tile_tag_base),
        .layer_busy(weighted_busy), .layer_done(weighted_done),
        .layer_fault(weighted_fault),
        .local_endpoint_fault(weighted_local_endpoint_fault), .layer_state(),
        .active_output_tile(), .active_output_base(), .active_tile_tag(),
        .active_weight_addr(), .active_bias_addr(),
        .active_resident_consumer(),
        .resident_consumers_remaining(),
        .identity_context_valid(weighted_identity_context_valid),
        .identity_context_generation(
            weighted_identity_context_generation),
        .p3_activation_write_fire(weighted_p3_write_fire),
        .p3_activation_write_context(weighted_p3_write_context),
        .p3_activation_write_position(weighted_p3_write_position),
        .p3_activation_write_tile(weighted_p3_write_tile),
        .p3_activation_write_valid_lanes(
            weighted_p3_write_valid_lanes),
        .p3_activation_write_data(weighted_p3_write_data),
        .external_batch_valid(weighted_batch_raw_valid),
        .external_batch_ready(weighted_batch_raw_ready),
        .external_batch_position(weighted_batch_raw_position),
        .external_batch_output_base(weighted_batch_raw_output_base),
        .external_batch_tile_tag(weighted_batch_raw_tile_tag),
        .external_batch_resident_consumer(
            weighted_batch_raw_resident_consumer),
        .external_batch_pe_mask(weighted_batch_raw_pe_mask),
        .external_batch_value_q6(weighted_batch_raw_value_q6),
        .external_batch_spike_q0(weighted_batch_raw_spike_q0),
        .layer_cycles(current_weighted_layer_cycles),
        .tile_descriptors_issued(),
        .tiles_completed(weighted_tiles_completed), .result_batches(),
        .activation_batches_written(), .identity_batches_read(),
        .identity_batches_written(), .local_replay_groups(),
        .refill_compute_overlap_cycles(),
        .axi_read_commands(weighted_axi_read_commands),
        .axi_read_beats(weighted_axi_read_beats), .external_batches(),
        .resident_consumer_runs_completed(),
        .resident_refcount_loads(), .resident_refcount_decrements(),
        .resident_final_release_certificates(),
        .legacy_demand_ddr_requests(weighted_legacy_demand_ddr_requests),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
        .m_axi_rready(m_axi_rready)
`ifdef V5_SIM_ASSERTS
        , .sim_router_descriptor_ready_block(1'b0)
`endif
    );

    assign weighted_batch_raw_ready =
        !weighted_batch_valid || weighted_batch_ready;

    always_ff @(posedge clk) begin : weighted_batch_elastic_boundary
        if (!rst_n || weighted_clear) begin
            weighted_batch_valid <= 1'b0;
        end else if (weighted_batch_raw_ready) begin
            weighted_batch_valid <= weighted_batch_raw_valid;
            if (weighted_batch_raw_valid) begin
                weighted_batch_position <= weighted_batch_raw_position;
                weighted_batch_output_base <= weighted_batch_raw_output_base;
                weighted_batch_tile_tag <= weighted_batch_raw_tile_tag;
                weighted_batch_resident_consumer <=
                    weighted_batch_raw_resident_consumer;
                weighted_batch_pe_mask <= weighted_batch_raw_pe_mask;
                weighted_batch_value_q6 <= weighted_batch_raw_value_q6;
                weighted_batch_spike_q0 <= weighted_batch_raw_spike_q0;
            end
        end
    end

    // Break the operand-store READY return path at the core boundary.  The
    // supervisor holds VALID in S_OPERAND_LOAD_BEGIN; one raw store handshake
    // is remembered by issued_q and reported upstream as a registered,
    // single-cycle acceptance pulse.  Blocking raw VALID after that handshake
    // prevents the supervisor's extra acknowledgement cycle from issuing the
    // same begin twice.
    assign operand_load_begin_raw_valid =
        operand_load_begin_valid && !operand_load_begin_issued_q;
    // A simultaneous child fault may cancel the supervisor VALID in the
    // cycle after the store accepted the raw request.  Mask that stale
    // registered acknowledgement rather than reporting acceptance to a
    // command that no longer exists; the accepted store state is discarded
    // by the subsequent global clear.
    assign operand_load_begin_ready = operand_load_begin_accept_q &&
                                      operand_load_begin_valid;

    always_ff @(posedge clk) begin : operand_load_begin_timing_cut
        if (!rst_n || operand_clear) begin
            operand_load_begin_accept_q <= 1'b0;
            operand_load_begin_issued_q <= 1'b0;
        end else begin
            operand_load_begin_accept_q <=
                operand_load_begin_raw_valid &&
                operand_load_begin_raw_ready;
            if (!operand_load_begin_valid)
                operand_load_begin_issued_q <= 1'b0;
            else if (operand_load_begin_raw_valid &&
                     operand_load_begin_raw_ready)
                operand_load_begin_issued_q <= 1'b1;
        end
    end

    v5_p24_attention_operand_store #(
        .A(ATTENTION_LANES),
        .ENABLE_JOINT_SUPPORT(G2_ATTENTION_EVENT_SUPPORT),
        .ENABLE_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .ENABLE_DECOUPLED_SUPPORT_QUERY(ENABLE_KTV_REQUEST_PIPELINE)
    ) u_operand_store (
        .clk(clk), .rst_n(rst_n), .clear(operand_clear),
        .load_begin_valid(operand_load_begin_raw_valid),
        .load_begin_ready(operand_load_begin_raw_ready),
        .load_mode(operand_load_mode), .load_channels(operand_load_channels),
        .load_dk(operand_load_dk), .load_dv(operand_load_dv),
        .load_context_slot(operand_load_context_slot),
        .load_context_count(operand_load_context_count),
        .load_generation(operand_load_generation),
        .load_batch_valid(operand_load_batch_valid),
        .load_batch_ready(operand_load_batch_ready),
        .load_batch_context(operand_load_batch_context),
        .load_batch_position(operand_load_batch_position),
        .load_batch_output_base(operand_load_batch_output_base),
        .load_batch_pe_mask(operand_load_batch_pe_mask),
        .load_batch_spike(operand_load_batch_spike),
        .load_busy(operand_load_busy), .load_done(operand_load_done),
        .fault(operand_fault), .q_valid(operand_q_valid),
        .q_sealed(operand_q_sealed),
        .q_context_channels(operand_q_context_channels),
        .q_context_dk(operand_q_context_dk),
        .q_context_generation(operand_q_context_generation),
        .k_valid(operand_k_valid), .v_valid(operand_v_valid),
        .q_req_valid(q_req_valid), .q_req_ready(q_req_ready), .q_read_window(q_read_window),
        .q_req_context_slot(attention_cfg_context_slot),
        .q_req_generation(attention_cfg_generation),
        .q_req_head(q_req_head), .q_req_position(q_req_position),
        .q_req_dk(q_req_dk), .q_rsp_valid(q_rsp_valid),
        .q_rsp_ready(q_rsp_ready), .q_rsp_data(q_rsp_data),
        .q_rsp_lane_valid(q_rsp_lane_valid),
        .k_req_valid(k_req_valid), .k_req_ready(k_req_ready),
        .k_req_channel_base(k_req_channel_base),
        .k_req_group(k_req_group), .k_rsp_valid(k_rsp_valid),
        .k_rsp_ready(k_rsp_ready), .k_rsp_data(k_rsp_data),
        .v_req_valid(v_req_valid), .v_req_ready(v_req_ready),
        .v_req_channel(v_req_channel), .v_req_group(v_req_group),
        .v_rsp_valid(v_rsp_valid), .v_rsp_ready(v_rsp_ready),
        .v_rsp_data(v_rsp_data),
        .support_k_channel_base(k_support_channel_base),
        .support_v_channel(v_support_channel),
        .k_group_support(k_group_support),
        .v_group_support(v_group_support),
        .load_cycles(current_operand_load_cycles),
        .batches_accepted(operand_batches_accepted),
        .batches_dequeued(operand_batches_dequeued),
        .batches_processed(operand_batches_processed),
        .scalars_accepted(), .packed_groups_written(),
        .load_backpressure_cycles(),
        .background_flush_cycles(operand_background_flush_cycles),
        .flush_accept_overlap_cycles(
            operand_flush_accept_overlap_cycles),
        .flush_dequeue_overlap_cycles(
            operand_flush_dequeue_overlap_cycles),
        .flush_true_commit_overlap_cycles(
            operand_flush_true_commit_overlap_cycles),
        .flush_overlap_cycles(operand_flush_overlap_cycles),
        .flush_boundary_wait_cycles(operand_flush_boundary_wait_cycles),
        .flush_boundary_conflict_episodes(
            operand_flush_boundary_conflict_episodes),
        .flush_boundary_conflict_resolutions(
            operand_flush_boundary_conflict_resolutions),
        .flush_boundary_conflict_progress_cycles(
            operand_flush_boundary_conflict_progress_cycles),
        .flush_boundary_conflict_unsafe_events(
            operand_flush_boundary_conflict_unsafe_events),
        .final_flush_wait_cycles(operand_final_flush_wait_cycles),
        .flush_collision_attempts(operand_flush_collision_attempts),
        .q_rows_read(), .k_vector_reads(),
        .v_group_reads(), .legacy_ddr_requests(operand_legacy_ddr_requests)
    );

    logic attention_out_raw_valid;
    logic attention_out_raw_ready;
    logic [POS_W-1:0] attention_out_raw_position;
    logic [CHANNEL_W-1:0] attention_out_raw_output_base;
    logic [PE_COUNT-1:0] attention_out_raw_pe_mask;
    logic [PE_COUNT*3-1:0] attention_out_raw_spike;

    (* DONT_TOUCH = "TRUE" *) logic attn_clk_en_q = 1'b1;
    logic [5:0] attn_awake_pipe_q = 6'h3F;
    logic [3:0] attn_drain_q = 4'hF;
    logic attn_pending_clear_q = 1'b0;
    logic attention_clear_ready_raw;
    logic attention_start_ready_raw;
    wire attn_awake = attn_clk_en_q && attn_awake_pipe_q[5];

    wire attn_active_c = !rst_n || clear || attention_clear || attn_pending_clear_q ||
        !attention_clear_ready_raw || attention_start_valid ||
        attention_busy || attention_done || attention_fault ||
        q_req_valid || q_rsp_valid || k_req_valid || k_rsp_valid || v_req_valid || v_rsp_valid ||
        attention_out_raw_valid || attention_out_valid || attention_context_valid;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            attn_drain_q         <= 4'hF;
            attn_clk_en_q        <= 1'b1;
            attn_awake_pipe_q    <= 6'h3F;
            attn_pending_clear_q <= 1'b0;
        end else begin
            if (attn_active_c) begin
                attn_drain_q  <= 4'd12;
                attn_clk_en_q <= 1'b1;
            end else if (attn_drain_q != 4'd0) begin
                attn_drain_q  <= attn_drain_q - 4'd1;
                attn_clk_en_q <= 1'b1;
            end else begin
                attn_clk_en_q <= 1'b0;
            end

            if (!attn_clk_en_q || (!attn_active_c && attn_drain_q == 4'd0))
                attn_awake_pipe_q <= 6'b000000;
            else
                attn_awake_pipe_q <= {attn_awake_pipe_q[4:0], 1'b1};

            if (attention_clear && !attn_awake)
                attn_pending_clear_q <= 1'b1;
            else if (attn_awake)
                attn_pending_clear_q <= 1'b0;
        end
    end

    wire attention_clear_to_core = (attention_clear && attn_awake) || (attn_pending_clear_q && attn_awake);
    wire attention_start_to_core = attention_start_valid && attn_awake && !attn_pending_clear_q;
    assign attention_clear_ready = attention_clear_ready_raw && !attn_pending_clear_q;
    assign attention_start_ready = attention_start_ready_raw && attn_awake && !attn_pending_clear_q;

    wire attn_clk;
`ifdef SYNTHESIS
    (* keep = "true", equivalent_register_removal = "no" *)
    logic attn_clk_en_neg_q = 1'b1;
    always_ff @(negedge clk) attn_clk_en_neg_q <= attn_clk_en_q;
    (* DONT_TOUCH = "TRUE" *)
    BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_attn (
        .I(clk),
        .CE(attn_clk_en_neg_q),
        .O(attn_clk)
    );
`else
    assign attn_clk = clk;
    always_ff @(posedge clk) if (rst_n && !attn_awake) begin
        if (attention_clear_to_core || attention_start_to_core ||
            attention_busy || attention_done || attention_fault ||
            q_req_valid || k_req_valid || v_req_valid ||
            attention_out_raw_valid || attention_context_valid)
            $fatal(1, "ATTN_BUFGCE_SLEEP_VIOLATION");
    end
`endif

    v5_p24_attention_core #(
        .A(ATTENTION_LANES),
        .ENABLE_JOINT_SUPPORT_SKIP(G2_ATTENTION_EVENT_SUPPORT),
        .ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS(
            ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS),
        .ENABLE_KTV_REQUEST_PIPELINE(ENABLE_KTV_REQUEST_PIPELINE),
        .ENABLE_QCTX_SLOT_RECYCLE_COISSUE(
            ENABLE_QCTX_SLOT_RECYCLE_COISSUE),
        .ENABLE_CONTEXT_TILE_FUSION(ENABLE_CONTEXT_TILE_FUSION)
    ) u_attention_core (
        .att_share_valid(att_share_valid),.att_share_a(att_share_a),
        .att_share_b(att_share_b),.att_share_p(att_share_p),

        .clk(attn_clk), .rst_n(rst_n),
        .clear(attention_clear_to_core), .clear_ready(attention_clear_ready_raw),
        .start_valid(attention_start_to_core),
        .start_ready(attention_start_ready_raw),
        .cfg_dk(attention_cfg_dk), .cfg_dv(attention_cfg_dv),
        .cfg_scale_num(attention_cfg_scale_num),
        .operand_q_valid(operand_q_selected_valid),
        .operand_k_valid(operand_k_valid),
        .operand_v_valid(operand_v_valid), .operand_fault(operand_fault),
        .busy(attention_busy), .done(attention_done),
        .fault(attention_fault), .state(attention_state),
        .q_req_valid(q_req_valid), .q_req_ready(q_req_ready), .q_read_window(q_read_window),
        .q_req_head(q_req_head), .q_req_position(q_req_position),
        .q_req_dk(q_req_dk), .q_rsp_valid(q_rsp_valid),
        .q_rsp_ready(q_rsp_ready), .q_rsp_data(q_rsp_data),
        .q_rsp_lane_valid(q_rsp_lane_valid),
        .k_req_valid(k_req_valid), .k_req_ready(k_req_ready),
        .k_req_channel_base(k_req_channel_base), .k_req_group(k_req_group),
        .k_rsp_valid(k_rsp_valid), .k_rsp_ready(k_rsp_ready),
        .k_rsp_data(k_rsp_data),
        .v_req_valid(v_req_valid), .v_req_ready(v_req_ready),
        .v_req_channel(v_req_channel), .v_req_group(v_req_group),
        .v_rsp_valid(v_rsp_valid), .v_rsp_ready(v_rsp_ready),
        .v_rsp_data(v_rsp_data),
        .k_support_channel_base(k_support_channel_base),
        .v_support_channel(v_support_channel),
        .k_group_support(k_group_support),
        .v_group_support(v_group_support),
        .out_valid(attention_out_raw_valid), .out_ready(attention_out_raw_ready),
        .out_position(attention_out_raw_position),
        .out_output_base(attention_out_raw_output_base),
        .out_pe_mask(attention_out_raw_pe_mask),
        .out_qctx(attention_out_qctx), .out_scaled(attention_out_scaled),
        .out_spike(attention_out_raw_spike),
        .context_valid(attention_context_valid),
        .context_global_v(attention_context_global_v),
        .context_dk_base(attention_context_dk_base),
        .context_data(attention_context_data),
        .run_cycles(current_attention_cycles), .ktv_cycles(),
        .qctx_cycles(), .ktv_issues(), .ktv_dense_equivalent_issues(),
        .ktv_skipped_groups(), .ktv_zero_support_contexts(),
        .ktv_support_prep_cycles(), .qctx_issues(),
        .reducer_lane_issues(), .context_slices_written(),
        .output_batches(), .output_scalars(), .ktv_max_ii1_streak(),
        .qctx_max_ii1_streak(), .slot_wait_cycles(),
        .qctx_issue_bubbles(),
        .legacy_ddr_requests(attention_legacy_ddr_requests)
    );

    v5_p24_ready_cut_head_tail2 #(
        .PAYLOAD_W(POS_W + CHANNEL_W + PE_COUNT + PE_COUNT*3)
    ) u_attention_out_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear || attention_clear),
        .s_valid(attention_out_raw_valid),
        .s_ready(attention_out_raw_ready),
        .s_payload({attention_out_raw_position,
                    attention_out_raw_output_base,
                    attention_out_raw_pe_mask,
                    attention_out_raw_spike}),
        .m_valid(attention_out_valid),
        .m_ready(attention_out_ready),
        .m_payload({attention_out_position,
                    attention_out_output_base,
                    attention_out_pe_mask,
                    attention_out_spike})
    );

    v5_p24_gap_vector_accumulator #(
        .PE_COUNT(PE_COUNT), .CHANNEL_W(CHANNEL_W)
    ) u_gap (
        .clk(clk), .rst_n(rst_n), .clear(gap_clear),
        .clear_ready(gap_clear_ready),
        .frame_begin_valid(gap_frame_begin_valid),
        .frame_begin_ready(gap_frame_begin_ready),
        .in_valid(gap_in_valid), .in_ready(gap_in_ready),
        .in_position(gap_in_position), .in_output_base(gap_in_output_base),
        .in_pe_mask(gap_in_pe_mask), .in_value_q6(gap_in_value_q6),
        .out_valid(gap_out_valid), .out_ready(gap_out_ready),
        .out_output_base(gap_out_output_base),
        .out_pe_mask(gap_out_pe_mask), .out_value_q6(gap_out_value_q6),
        .out_spike_q0(gap_out_spike_q0), .busy(gap_busy), .done(gap_done),
        .fault(gap_fault), .run_cycles(), .input_batches(),
        .input_scalars(), .divide_cycles(), .output_batches(),
        .legacy_ddr_requests(gap_legacy_ddr_requests)
    );

    v5_p24_transformer_supervisor #(
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .PE_COUNT(PE_COUNT), .LAST_PROGRAM_INDEX(LAST_PROGRAM_INDEX),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .CLEAR_INPUT_PREQUALIFIED(CLEAR_INPUT_PREQUALIFIED)
    ) u_supervisor (
        .winograd_layer_enable(winograd_layer_enable),
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .clear_ready(supervisor_clear_ready),
        .start_valid(supervisor_start_valid),
        .start_ready(supervisor_start_ready),
        .runtime_first_program_index(command_first_q),
        .runtime_last_program_index(command_last_q),
        .runtime_context_slot(command_context_q),
        .runtime_expect_result(command_expect_result_q),
        .runtime_p3_external_source(command_p3_source_q),
        .runtime_resident_consumer_count(
            command_consumer_count_q),
        .runtime_generation(command_generation_q),
        .weight_payload_base(weight_payload_base),
        .bias_payload_base(bias_payload_base),
        .busy(supervisor_busy), .done(supervisor_done),
        .fault(supervisor_fault),
        .local_endpoint_fault(supervisor_local_endpoint_fault), .state(state),
        .descriptor_retired(descriptor_retired),
        .current_program_index(current_program_index),
        .current_op_class(current_op_class),
        .weighted_clear(weighted_clear),
        .weighted_clear_ready(weighted_clear_ready),
        .weighted_start_valid(weighted_start_valid),
        .weighted_start_ready(weighted_start_ready),
        .weighted_program_index(weighted_program_index),
        .weighted_source_layer_index(weighted_source_layer_index),
        .weighted_stage_id(weighted_stage_id),
        .weighted_block_id(weighted_block_id),
        .weighted_position_count(weighted_position_count),
        .weighted_in_h(weighted_in_h), .weighted_in_w(weighted_in_w),
        .weighted_out_h(weighted_out_h), .weighted_out_w(weighted_out_w),
        .weighted_in_channels(weighted_in_channels),
        .weighted_in_channel_shift(weighted_in_channel_shift),
        .weighted_group_count(weighted_group_count),
        .weighted_kernel_size(weighted_kernel_size),
        .weighted_stride(weighted_stride),
        .weighted_padding(weighted_padding),
        .weighted_linear_mode(weighted_linear_mode),
        .weighted_depthwise(weighted_depthwise),
        .weighted_output_tile_base(weighted_output_tile_base),
        .weighted_output_channels(weighted_output_channels),
        .weighted_weight_payload_base(weighted_weight_payload_base),
        .weighted_bias_payload_base(weighted_bias_payload_base),
        .weighted_weight_legacy_base(weighted_weight_legacy_base),
        .weighted_bias_base_row(weighted_bias_base_row),
        .weighted_output_shift(weighted_output_shift),
        .weighted_residual_add(weighted_residual_add),
        .weighted_save_identity(weighted_save_identity),
        .weighted_external_route(weighted_external_route),
        .weighted_external_activation_source(
            weighted_external_activation_source),
        .weighted_gap_tee_enable(weighted_gap_tee_enable),
        .weighted_context_slot(weighted_context_slot),
        .weighted_resident_consumer_count(
            weighted_resident_consumer_count),
        .weighted_generation(weighted_generation),
        .weighted_tile_tag_base(weighted_tile_tag_base),
        .weighted_p24_tile_count(weighted_p24_tile_count),
        .weighted_p24_tail_count(weighted_p24_tail_count),
        .weighted_busy(weighted_busy_q), .weighted_done(weighted_done_q),
        .weighted_fault(weighted_fault_q),
        .weighted_tiles_completed(weighted_tiles_completed),
        .weighted_axi_read_commands(weighted_axi_read_commands),
        .weighted_axi_read_beats(weighted_axi_read_beats),
        .weighted_legacy_demand_ddr_requests(
            weighted_legacy_demand_ddr_requests),
        .weighted_batch_valid(weighted_batch_valid),
        .weighted_batch_ready(weighted_batch_ready),
        .weighted_batch_context_slot(
            weighted_batch_resident_consumer),
        .weighted_batch_position(weighted_batch_position),
        .weighted_batch_output_base(weighted_batch_output_base),
        .weighted_batch_pe_mask(weighted_batch_pe_mask),
        .weighted_batch_value_q6(weighted_batch_value_q6),
        .weighted_batch_spike_q0(weighted_batch_spike_q0),
        .operand_clear(operand_clear),
        .operand_load_begin_valid(operand_load_begin_valid),
        .operand_load_begin_ready(operand_load_begin_ready),
        .operand_load_mode(operand_load_mode),
        .operand_load_channels(operand_load_channels),
        .operand_load_dk(operand_load_dk),
        .operand_load_dv(operand_load_dv),
        .operand_load_context_slot(operand_load_context_slot),
        .operand_load_context_count(operand_load_context_count),
        .operand_load_generation(operand_load_generation),
        .operand_load_batch_valid(operand_load_batch_valid),
        .operand_load_batch_ready(operand_load_batch_ready),
        .operand_load_batch_context(operand_load_batch_context),
        .operand_load_batch_position(operand_load_batch_position),
        .operand_load_batch_output_base(operand_load_batch_output_base),
        .operand_load_batch_pe_mask(operand_load_batch_pe_mask),
        .operand_load_batch_spike(operand_load_batch_spike),
        .operand_load_busy(operand_load_busy),
        .operand_load_done(operand_load_done), .operand_fault(operand_fault),
        .operand_legacy_ddr_requests(operand_legacy_ddr_requests),
        .attention_clear(attention_clear),
        .attention_clear_ready(attention_clear_ready),
        .attention_start_valid(attention_start_valid),
        .attention_start_ready(attention_start_ready),
        .attention_cfg_dk(attention_cfg_dk),
        .attention_cfg_dv(attention_cfg_dv),
        .attention_cfg_scale_num(attention_cfg_scale_num),
        .attention_cfg_context_slot(attention_cfg_context_slot),
        .attention_cfg_generation(attention_cfg_generation),
        .attention_busy(attention_busy), .attention_done(attention_done),
        .attention_fault(attention_fault),
        .attention_out_valid(attention_out_valid),
        .attention_out_ready(attention_out_ready),
        .attention_out_position(attention_out_position),
        .attention_out_output_base(attention_out_output_base),
        .attention_out_pe_mask(attention_out_pe_mask),
        .attention_out_spike(attention_out_spike),
        .attention_legacy_ddr_requests(attention_legacy_ddr_requests),
        .activation_preload_wr_valid(
            supervisor_activation_preload_wr_valid),
        .activation_preload_wr_ready(
            supervisor_activation_preload_wr_ready),
        .activation_preload_wr_position(
            supervisor_activation_preload_wr_position),
        .activation_preload_wr_tile(
            supervisor_activation_preload_wr_tile),
        .activation_preload_wr_valid_lanes(
            supervisor_activation_preload_wr_valid_lanes),
        .activation_preload_wr_data(
            supervisor_activation_preload_wr_data),
        .activation_preload_swap_valid(
            supervisor_activation_preload_swap_valid),
        .activation_preload_swap_ready(
            supervisor_activation_preload_swap_ready),
        .activation_preload_swap_done(
            supervisor_activation_preload_swap_done),
        .gap_clear(gap_clear), .gap_clear_ready(gap_clear_ready),
        .gap_frame_begin_valid(gap_frame_begin_valid),
        .gap_frame_begin_ready(gap_frame_begin_ready),
        .gap_in_valid(gap_in_valid), .gap_in_ready(gap_in_ready),
        .gap_in_position(gap_in_position),
        .gap_in_output_base(gap_in_output_base),
        .gap_in_pe_mask(gap_in_pe_mask),
        .gap_in_value_q6(gap_in_value_q6),
        .gap_out_valid(gap_out_valid), .gap_out_ready(gap_out_ready),
        .gap_out_output_base(gap_out_output_base),
        .gap_out_pe_mask(gap_out_pe_mask),
        .gap_out_value_q6(gap_out_value_q6),
        .gap_out_spike_q0(gap_out_spike_q0),
        .gap_busy(gap_busy), .gap_done(gap_done), .gap_fault(gap_fault),
        .gap_legacy_ddr_requests(gap_legacy_ddr_requests),
        .logit_valid(logit_valid), .logit_ready(logit_ready),
        .logit_index(logit_index), .logit_q6(logit_q6),
        .top1_valid(top1_valid), .top1_index(top1_index),
        .top1_logit_q6(top1_logit_q6),
        .top5_valid(top5_valid), .top5_ready(top5_ready),
        .top5_indices(top5_indices), .top5_logits(top5_logits),
        .retired_descriptors(retired_descriptors),
        .weighted_descriptors(weighted_descriptors),
        .normal_weighted_descriptors(unused_normal_weighted_descriptors),
        .q_descriptors(unused_q_descriptors),
        .k_descriptors(unused_k_descriptors),
        .v_descriptors(unused_v_descriptors),
        .attention_descriptors(attention_descriptors),
        .gap_descriptors(unused_gap_descriptors),
        .head_descriptors(unused_head_descriptors),
        .weighted_tiles(weighted_tiles),
        .attention_starts(unused_attention_starts),
        .gap_starts(unused_gap_starts), .head_starts(unused_head_starts),
        .external_activation_starts(unused_external_activation_starts),
        .qkv_batches(qkv_batches),
        .attention_batches(attention_batches),
        .gap_input_batches(unused_gap_input_batches),
        .gap_output_batches(unused_gap_output_batches),
        .head_batches(unused_head_batches), .head_logits(unused_head_logits),
        .activation_swaps(activation_swaps),
        .compact_axi_read_commands(compact_axi_read_commands),
        .compact_axi_read_beats(compact_axi_read_beats),
        .activation_demand_ddr_requests(activation_demand_ddr_requests),
        .legacy_or_demand_ddr_requests(legacy_or_demand_ddr_requests)
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic weighted_batch_expect_q;
    logic weighted_batch_stalled_q;
    logic operand_load_begin_raw_accept_prev_q;
    logic [POS_W+CHANNEL_W+TILE_TAG_W+1+PE_COUNT+PE_COUNT*32+
           PE_COUNT*3-1:0] weighted_batch_expect_payload_q;
    logic [POS_W+CHANNEL_W+TILE_TAG_W+1+PE_COUNT+PE_COUNT*32+
           PE_COUNT*3-1:0] weighted_batch_stall_payload_q;

    initial begin
        if ((PE_COUNT != 24) || (LAST_PROGRAM_INDEX < 0) ||
            (LAST_PROGRAM_INDEX > 83) || (AXI_ADDR_W != 32) ||
            ((ENABLE_JOINT_SUPPORT_SKIP != 0) &&
             (ENABLE_JOINT_SUPPORT_SKIP != 1)) ||
            ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
             (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 1)) ||
            ((ENABLE_KTV_REQUEST_PIPELINE != 0) &&
             (ENABLE_KTV_REQUEST_PIPELINE != 1)) ||
            ((ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) &&
             (ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 1)) ||
            ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
             (ENABLE_G2_EXACT_EVENT_SUPPORT != 1)) ||
            ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
             (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1)) ||
            ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
             (ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 1)))
            $fatal(1, "P24_TRANSFORMER_SNN_CORE_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || weighted_clear) begin
            weighted_batch_expect_q <= 1'b0;
            weighted_batch_stalled_q <= 1'b0;
            operand_load_begin_raw_accept_prev_q <= 1'b0;
        end else begin
            if (operand_load_begin_accept_q !==
                operand_load_begin_raw_accept_prev_q)
                $fatal(1,
                    "P24_TRANSFORMER_OPERAND_BEGIN_ACCEPT_PIPE_MISMATCH");
            if (operand_load_begin_ready &&
                !operand_load_begin_valid)
                $fatal(1,
                    "P24_TRANSFORMER_OPERAND_BEGIN_ACCEPT_WITHOUT_VALID");
            if (operand_load_begin_raw_valid &&
                operand_load_begin_issued_q)
                $fatal(1,
                    "P24_TRANSFORMER_OPERAND_BEGIN_REISSUE");
            operand_load_begin_raw_accept_prev_q <=
                operand_load_begin_raw_valid &&
                operand_load_begin_raw_ready;

            if (weighted_batch_expect_q &&
                (!weighted_batch_valid ||
                 ({weighted_batch_position,
                   weighted_batch_output_base,
                   weighted_batch_tile_tag,
                   weighted_batch_resident_consumer,
                   weighted_batch_pe_mask,
                   weighted_batch_value_q6,
                   weighted_batch_spike_q0} !==
                  weighted_batch_expect_payload_q)))
                $fatal(1,
                    "P24_TRANSFORMER_BATCH_ELASTIC_PAYLOAD_MISMATCH");

            if (weighted_batch_stalled_q &&
                (!weighted_batch_valid ||
                 ({weighted_batch_position,
                   weighted_batch_output_base,
                   weighted_batch_tile_tag,
                   weighted_batch_resident_consumer,
                   weighted_batch_pe_mask,
                   weighted_batch_value_q6,
                   weighted_batch_spike_q0} !==
                  weighted_batch_stall_payload_q)))
                $fatal(1,
                    "P24_TRANSFORMER_BATCH_ELASTIC_STALL_UNSTABLE");

            weighted_batch_expect_q <=
                weighted_batch_raw_valid && weighted_batch_raw_ready;
            if (weighted_batch_raw_valid && weighted_batch_raw_ready)
                weighted_batch_expect_payload_q <= {
                    weighted_batch_raw_position,
                    weighted_batch_raw_output_base,
                    weighted_batch_raw_tile_tag,
                    weighted_batch_raw_resident_consumer,
                    weighted_batch_raw_pe_mask,
                    weighted_batch_raw_value_q6,
                    weighted_batch_raw_spike_q0
                };

            weighted_batch_stalled_q <=
                weighted_batch_valid && !weighted_batch_ready;
            if (weighted_batch_valid && !weighted_batch_ready)
                weighted_batch_stall_payload_q <= {
                    weighted_batch_position,
                    weighted_batch_output_base,
                    weighted_batch_tile_tag,
                    weighted_batch_resident_consumer,
                    weighted_batch_pe_mask,
                    weighted_batch_value_q6,
                    weighted_batch_spike_q0
                };
        end

        if (rst_n && (activation_demand_ddr_requests != 0 ||
                      legacy_or_demand_ddr_requests != 0))
            $fatal(1, "P24_TRANSFORMER_SNN_CORE_DDR_CONTRACT");
        if (rst_n && supervisor_start_valid && command_is_front_q &&
            !stage3_frame_ready)
            $fatal(1, "P24_TRANSFORMER_SNN_CORE_START_WITHOUT_STAGE3_FRAME");
        if (rst_n && p3_capture_begin_valid && p3_capture_begin_ready &&
            ($isunknown(select_p3_epoch(
                 command_context_q, command_p3_epoch0_q,
                 command_p3_epoch1_q)) ||
             (select_p3_epoch(
                  command_context_q, command_p3_epoch0_q,
                  command_p3_epoch1_q) == 16'd0) ||
             (select_p3_epoch(
                  command_context_q, command_p3_epoch0_q,
                  command_p3_epoch1_q) ==
              p3_context_epoch[command_context_q*16 +: 16])))
            $fatal(1, "P24_TRANSFORMER_P3_CAPTURE_EPOCH_REPLAY");
        if (rst_n && p3_lease_valid && p3_lease_ready &&
            (select_p3_epoch(
                 p3_lease_context, command_p3_epoch0_q,
                 command_p3_epoch1_q) !=
             p3_context_epoch[p3_lease_context*16 +: 16]))
            $fatal(1, "P24_TRANSFORMER_P3_LEASE_EPOCH_DRIFT");
        if (rst_n &&
            ((command_p3_context_q !== command_context_q) ||
             (command_selected_p3_epoch_q !==
              select_p3_epoch(command_context_q, command_p3_epoch0_q,
                              command_p3_epoch1_q))))
            $fatal(1, "P24_TRANSFORMER_P3_SELECTED_EPOCH_SHADOW_MISMATCH");
    end
    // synthesis translate_on
`endif
endmodule

// Payload stays in the source's existing owned result banks. Lookahead only
// preserves the presentation token on a retire edge with a certified next
// head. No payload register, new ownership or combinational READY is added.
module v5_p24_result_presentation_token #(
    parameter bit ENABLE_LOOKAHEAD = 1'b1
)(
    input logic clk, rst_n, clear,
    input logic source_valid, source_follow_valid, consumer_ready,
    output logic presented_valid
);
    always_ff @(posedge clk) begin
        if (!rst_n || clear)
            presented_valid <= 1'b0;
        else if (presented_valid) begin
            if (consumer_ready)
                presented_valid <= ENABLE_LOOKAHEAD && source_follow_valid;
        end else if (source_valid)
            presented_valid <= 1'b1;
    end
endmodule
