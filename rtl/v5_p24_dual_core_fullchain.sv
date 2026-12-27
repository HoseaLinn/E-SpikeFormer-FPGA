`timescale 1ns/1ps

// Functional integration boundary for the V5 logical dual-Core architecture.
//
//   resident RGB image
//     -> Conv-Based SNN Core (Stage1/Stage2)
//     -> local P24-to-P32 repacker
//     -> Transformer-Based SNN Core (Stage3/Stage4/GAP/head)
//     -> held Top1 result
//
// No activation crosses DDR between the two cores.  Only compact layer
// weights/biases are exposed to external memory services.  This composition
// SHARE_COMPUTE_FABRIC=0 preserves the historical self-contained children.
// SHARE_COMPUTE_FABRIC=1 externalizes both replay endpoints into one physical
// P24 staged-buffer/operator/cluster hierarchy.  Ownership changes only after
// the retiring endpoint and physical pipeline have drained.
module v5_p24_dual_core_fullchain #(
    parameter integer ATTENTION_LANES = 8,
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_TF_PRIVATE_LINEAR = 0,
    parameter integer TF_PRIVATE_SPATIAL_LANES = 2,
    parameter bit ENABLE_TF_RESULT_LOOKAHEAD = 1'b1,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    // 2026-09-15: exact sparse high-bit correction and C16 paired components.
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_OUTSTANDING_BURSTS = 1,
    parameter integer SHARE_COMPUTE_FABRIC = 0,
    parameter integer USE_SIGNED12_IDENTITY = 0,
    // Keep direct/fullchain users on the frozen DW2 ABI unless they opt in.
    // The production pipeline explicitly selects the DW4 candidate.
    parameter integer CONV_DW_TAPS_PER_PE = 2,
    parameter integer CONV_RESULT_JOIN_INPUT_FIFO_DEPTH = 2,
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 0,
    parameter integer STEM_TAPS_PER_CYCLE = 1,
    parameter integer STEM_NATIVE_INPUT_DSP = 0,
    parameter integer ENABLE_DEDICATED_CONV_REPLAY = 0,
    parameter integer ENABLE_PAIRED_CONV_BORROW = 0,
    // Compile Transformer direct arithmetic only; Conv retains exact F23.
    // Existing runtime algorithm hints remain gated by compile capabilities.
    parameter integer ENABLE_DEDICATED_TF_DIRECT_ONLY = 0,
    // Exact registered product mapping; no extra arithmetic pipeline stage.
    parameter integer ENABLE_FULL_NATIVE_CONV_PRODUCT = 0,
    // -1 preserves the selected legacy half/full mapping.
    parameter integer CONV_NATIVE_PRODUCT_PE_COUNT = -1,
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    // Generic fullchain users remain on the strict attention baseline unless
    // they explicitly select the production candidate features.
    parameter integer TRANSFORMER_ENABLE_JOINT_SUPPORT_SKIP = 0,
    parameter integer TRANSFORMER_ENABLE_CONTEXT_TILE_FUSION = 0,
    parameter integer TRANSFORMER_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 0,
    parameter integer TRANSFORMER_ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 0,
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 0,
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    parameter integer ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 0,
    // Separate raw Stem lease and two resident stripe generations.
    parameter integer ENABLE_PHASE_G4_DUAL_BUFFER = 0,
    parameter integer ENABLE_LOAN_WEIGHT_PREFETCH = 0,
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    parameter integer
        TRANSFORMER_ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH =
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter bit ENABLE_R7_POSTPROCESS_HOLD = 1'b0,
    parameter integer ENABLE_R9_DSP_PAIR = 0,
    parameter integer ENABLE_R8_ZERO_HOLD = 0,
    parameter integer STATIC_SHARED_ARRAY = 1,
    parameter integer ENABLE_CONV_DUAL_POSITION = 1
)(
    input  logic clk,
    input  logic rst_n,

    input  logic clear,
    output logic clear_ready,
    input  logic start_valid,
    output logic start_ready,

    // Cross-image private-prefix launch.  In shared-fabric mode this starts
    // the next image's Conv chain while the current Transformer command owns
    // P24.  The Conv chain completes Stem, then is backpressured at its first
    // external-compute transaction until a later FRONT command adopts it.
    input  tri0 conv_prestart_valid,
    output logic conv_prestart_ready,
    output logic conv_prestart_pending,
    // Sticky certificate from the active/prestarted Conv child: its Stem has
    // retired and the single resident RGB bank is safe to refill.
    output logic conv_stem_input_released,
    // Enables fine-grained P24 lending only for the V8 continuous campaign.
    // Legacy and unconnected instantiations retain the P82 command schedule.
    input  tri0 inter_image_attention_loan_enable,
    // C0 physically owns the shared fabric for a speculative Conv loan.  The
    // production AXI hierarchy uses the same registered ownership fact.
    output logic conv_compute_loan_active,
    // Independent Conv compute owns its local replay array. This is DDR
    // admission state, never a claim to the Transformer replay array.
    output logic conv_parallel_weight_active,
    output logic transformer_private_linear_active,

    // Optional coarse-command sideband.  Defaults preserve the historical
    // single-image FRONT command when an existing named-port instantiation
    // leaves these ports open.  All fields are sampled atomically with the
    // outer start ready/valid handshake.
    input  tri0 command_enable,
    input  tri0 [2:0] command_kind,
    input  tri0 command_context,
    input  tri0 [3:0] command_tag,
    input  tri0 [7:0] command_generation,
    input  tri0 [6:0] command_first_program,
    input  tri1 [5:0] winograd_layer_enable,
    input  tri0 [2:0] wino_abl_ctrl,
    input  tri1 tf_support_full_positions,
    input  tri0 [6:0] command_last_program,
    input  tri0 [7:0] command_logical_count,
    input  tri0 [1:0] command_p3_source,
    input  tri0 command_expect_result,
    input  tri0 command_pair,

    // Preprocessed image and resident Stem parameters.
    input  logic stem_image_wr_valid,
    output logic stem_image_wr_ready,
    input  logic [15:0] stem_image_wr_addr,
    input  logic [29:0] stem_image_wr_data,
    input  logic stem_weight_wr_valid,
    output logic stem_weight_wr_ready,
    input  logic [9:0] stem_weight_wr_addr,
    input  logic [29:0] stem_weight_wr_data,
    input  logic stem_bias_wr_valid,
    output logic stem_bias_wr_ready,
    input  logic [3:0] stem_bias_wr_addr,
    input  logic signed [47:0] stem_bias_wr_data,

    // Conv compact weight/bias payload service.
    output logic conv_weight_request_valid,
    input  logic conv_weight_request_ready,
    output logic [4:0] conv_weight_request_op,
    output logic [4:0] conv_weight_request_tile,
    output logic [8:0] conv_weight_request_output_base,
    output logic [4:0] conv_weight_request_output_count,
    output logic [7:0] conv_weight_request_group_count,
    output logic [15:0] conv_weight_request_tag,
    input  logic conv_weight_data_valid,
    output logic conv_weight_data_ready,
    input  logic [63:0] conv_weight_data,
    input  logic conv_weight_data_last,
    input  logic conv_bias_data_valid,
    output logic conv_bias_data_ready,
    input  logic [63:0] conv_bias_data,
    input  logic conv_bias_data_last,

    // Transformer compact weight/bias AXI read master.
    input  logic [63:0] transformer_weight_payload_base,
    input  logic [63:0] transformer_bias_payload_base,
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

    output logic result_valid,
    input  logic result_ready,
    output logic [9:0] top1_index,
    output logic signed [31:0] top1_logit_q6,
    output logic top5_valid,
    input  logic top5_ready,
    output logic [49:0] top5_indices,
    output logic signed [159:0] top5_logits,

    output logic busy,
    output logic done,
    input  tri1 done_ready,
    output logic [2:0] done_kind,
    output logic done_context,
    output logic [3:0] done_tag,
    output logic [7:0] done_generation,
    output logic [7:0] done_logical_count,
    output logic fault,
    output logic [3:0] inference_state,
    output logic [63:0] total_cycles,
    output logic [63:0] conv_segment_cycles,
    output logic [63:0] handoff_segment_cycles,
    output logic [63:0] transformer_segment_cycles,
    output logic [63:0] restore_segment_cycles,
    output logic [63:0] conv_reported_cycles,
    output logic [63:0] stem_cycles,
    output logic [63:0] conv_replay_cycles,
    output logic [63:0] crop_cycles,
    output logic [63:0] repacker_cycles,
    output logic [63:0] transformer_reported_cycles,
    output logic [63:0] conv_activation_ddr_requests,
    output logic [63:0] transformer_activation_ddr_requests,
    output logic [63:0] transformer_legacy_ddr_requests,
    output logic [63:0] p94_builds_started,
    output logic [63:0] p94_ordinary_generations,
    output logic [63:0] p94_g4_generations,
    output logic [63:0] p94_ordinary_w2_payload_commits,
    output logic [63:0] p94_g4_w2_payload_commits,
    output logic [63:0] p94_w2_payload_accepts,
    output logic [63:0] p94_w2_payload_rejects,
    output logic [63:0] p94_support_physical_commits,
    output logic [63:0] p94_builds_completed,
    output logic [63:0] p94_payload_seals,
    output logic [63:0] p94_support_seals,
    output logic [63:0] p94_publications,
    output logic [63:0] p94_publish_rejects,
    output logic [63:0] p94_active_payload_switches,
    output logic [63:0] p94_active_support_switches,
    output logic [63:0] p94_masks_emitted,
    output logic [63:0] p94_exact_masks,
    output logic [63:0] p94_dense_fallback_masks,
    output logic [63:0] p94_dropped_w2_commits,
    output logic [63:0] p94_poisoned_builds,
    output logic [63:0] p94_failopen_transitions,
    output logic [63:0] p94_session_disable_events,
    output logic [63:0] p94_policy_dense_bypasses,
    output logic [63:0] p94_policy_ineligible_starts,
    output logic [63:0] p94_exact_tag_match_masks,
    output logic [63:0] p94_tag_mismatch_exact_masks,
    output logic [63:0] p94_exact_skips_tag_exact,
    output logic [63:0] p94_recovered_skips,
    output logic [63:0] p94_recovered_skips_tag_exact,
    output logic [63:0] p94_fallback_skips,
    output logic [63:0] p94_expected_count_faults,
    output logic [63:0] p94_atomic_publish_mismatches,
    output logic [63:0] p94_query_before_publish_faults,

    // Optional read-only campaign diagnostics. These inputs never affect any
    // compute/owner/control predicate, and do not reset on internal clear.
    input tri0 diag_campaign_begin,
    input tri0 diag_campaign_tick,
    input tri0 diag_campaign_finish,
    input tri0 diag_campaign_abort,
    output wire [319:0] diag_owner_words,
    output wire diag_owner_ready,
    output wire diag_owner_overflow,
    output wire diag_owner_invalid
);
    logic clear_fire;
    logic clear_accept;
    logic clear_commit_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 64 *)
    logic clear_commit_conv_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic clear_commit_conv_id_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic clear_commit_conv_join_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic clear_commit_conv_prov_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic clear_commit_conv_prov_ready_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic clear_commit_conv_frame_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 64 *)
    logic clear_commit_tf_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic clear_commit_owner_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 64 *)
    logic clear_commit_shared_q;
    logic [2:0] wino_abl_ctrl_r;
    always_ff @(posedge clk) begin
        if (!rst_n) wino_abl_ctrl_r <= 3'd0;
        else wino_abl_ctrl_r <= wino_abl_ctrl;
    end
    logic clear_ready_q;
    logic clear_seen_q;


    logic supervisor_start_valid;
    logic supervisor_start_ready;
    logic supervisor_start_fire;
    logic command_pending_q;
    logic conv_start_valid;
    logic conv_start_ready;
    logic conv_busy;
    logic conv_done;
    logic conv_fault;
    logic handoff_start_valid;
    logic handoff_start_ready;
    logic handoff_busy;
    logic handoff_done;
    logic handoff_fault;
    logic transformer_start_valid;
    logic transformer_start_ready;
    logic transformer_busy;
    logic transformer_done;
    logic transformer_fault;
    logic transformer_core_fault_checked;
    logic owner_conv_core_done_q;
    logic owner_conv_core_fault_q;
    logic owner_transformer_core_done_q;
    logic owner_transformer_core_fault_q;
    logic [7:0] transformer_retired_descriptors;
    logic [8:0] transformer_measured_logical_count;
    logic transformer_retire_count_fault;
    logic transformer_clear_ready;
    logic transformer_top1_valid;
    logic [9:0] transformer_top1_index;
    logic signed [31:0] transformer_top1_logit;

    logic restore_start_valid;
    logic restore_start_ready;
    logic restore_busy;
    logic restore_done;
    logic restore_fault;

    localparam logic [2:0] COMMAND_KIND_FRONT = 3'd0;
    localparam logic [2:0] COMMAND_KIND_RESTORE = 3'd3;
    localparam logic [6:0] LEGACY_LAST_PROGRAM = 7'd83;

    logic command_start_fire;
    logic [2:0] command_kind_selected;
    logic command_context_selected;
    logic [3:0] command_tag_selected;
    logic [7:0] command_generation_selected;
    logic [6:0] command_first_program_selected;
    logic [6:0] command_last_program_selected;
    logic [7:0] command_logical_count_selected;
    logic [1:0] command_p3_source_selected;
    logic command_expect_result_selected;
    logic command_pair_selected;

    logic [2:0] command_kind_q;
    logic command_context_q;
    logic [3:0] command_tag_q;
    logic [7:0] command_generation_q;
    logic [6:0] command_first_program_q;
    logic [6:0] command_last_program_q;
    logic [7:0] command_logical_count_q;
    logic [1:0] command_p3_source_q;
    logic command_expect_result_q;
    logic command_pair_q;
    (* extract_enable = "no" *) logic command_tf_start_legal_q;
    (* extract_enable = "no" *) logic command_tf_mode_front_q;
    (* extract_enable = "no" *) logic command_tf_mode_p4_ext_q;
    (* extract_enable = "no" *) logic command_tf_mode_p4_ext_pair_q;
    (* extract_enable = "no" *) logic command_tf_mode_ge5_q;
    logic runtime_p3_source_selected;
    logic [1:0] runtime_resident_consumer_count;

    logic conv_final_req_valid;
    logic conv_final_req_ready;
    logic [11:0] conv_final_req_addr12;
    logic conv_final_rsp_valid;
    logic conv_final_rsp_ready;
    logic [14:0] conv_final_rsp_addr15;
    logic [71:0] conv_final_rsp_data;
    logic conv_final_available;
    logic [14:0] conv_final_records;
    logic conv_final_early_ready;
    logic conv_final_commit_certificate_valid;
    logic [13:0] conv_final_committed_positions;
    logic conv_final_commit_valid;
    logic [13:0] conv_final_commit_position;
    logic [15:0] conv_final_commit_tile_tag;

    logic stage3_preload_valid;
    logic stage3_preload_ready;
    logic [10:0] stage3_preload_addr;
    logic [95:0] stage3_preload_data;
    logic stage3_preload_last;
    logic stage3_preload_done;
    logic stage3_frame_ready;
    logic [63:0] repacker_read_requests;
    logic [63:0] repacker_read_responses;
    logic [63:0] repacker_output_records;
    logic repacker_lifetime_resident_active;
    logic [63:0] repacker_producer_wait_cycles;
    logic [63:0] repacker_lifetime_resident_starts;
    logic [63:0] repacker_strict_fallback_starts;
    logic [63:0] supervisor_handoff_overlap_cycles;
    logic [63:0] supervisor_handoff_early_starts;

    logic [63:0] unused_conv_weight_requests;
    logic [63:0] unused_identity_records;
    logic [63:0] unused_spike_records;
    logic [63:0] unused_assembled_records;

    // Inference-supervisor commands are either passed directly to the
    // self-contained cores or sequenced through the shared-owner adapter.
    logic conv_core_start_valid;
    logic owner_conv_core_start_valid;
    logic conv_core_start_ready;
    logic conv_core_done;
    logic conv_core_fault;
    logic conv_core_quiescent;
    logic conv_core_checkpoint;
    logic conv_core_pause;
    logic conv_endpoint_fault;
    logic transformer_core_start_valid;
    logic transformer_core_start_ready;
    logic transformer_core_done;
    logic transformer_core_fault;
    logic transformer_core_quiescent;
    logic [6:0] transformer_current_program_index;
    logic [3:0] transformer_current_op_class;
    logic transformer_compute_loan_window;
    logic transformer_endpoint_fault;
    localparam integer SHARED_FABRIC_DW_TAPS =
        (ENABLE_DEDICATED_CONV_REPLAY && !ENABLE_PAIRED_CONV_BORROW) ? TF_DW_TAPS_PER_PE : CONV_DW_TAPS_PER_PE;
    localparam integer SHARED_FABRIC_MAX_GROUPS =
        (ENABLE_DEDICATED_CONV_REPLAY && !ENABLE_PAIRED_CONV_BORROW) ?
        (ENABLE_WINOGRAD_F23 ? 48 : 36) : (ENABLE_WINOGRAD_F23 ? 128 : 72);
    logic parallel_conv_done_q;
    logic conv_prestart_active_q;
    logic conv_prestart_fire;
    logic conv_prestart_eligible;
    logic conv_prestart_offer;
    logic conv_core_loan_demand;
    logic raw_transformer_compute_loan_opportunity;
    logic conv_loan_demand_armed;

    logic c0_acquire_valid;
    logic c0_acquire_ready;
    logic c0_grant;
    logic c0_release_valid;
    logic c0_release_ready;
    logic c1_acquire_valid;
    logic c1_acquire_ready;
    logic c1_grant;
    logic c1_release_valid;
    logic c1_release_ready;
    logic shared_fabric_fault;
    // The raw fabric fault remains inside the fabric for first-visible-cycle
    // ingress suppression.  Each remote consumer receives an independent
    // local register so one global fault net cannot rebuild a three-branch
    // high-fanout control cone across both cores and the owner supervisor.
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 16 *)
    logic shared_fabric_fault_conv_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 16 *)
    logic shared_fabric_fault_transformer_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 16 *)
    logic shared_fabric_fault_owner_q;
    logic shared_owner_valid;
    logic shared_owner_id;
    logic shared_pipeline_idle;
    logic [63:0] shared_joined_replay_groups;

    // Conv/client-0 external replay endpoint.
    logic c0_stage_begin_valid;
    logic c0_stage_begin_ready;
    logic [7:0] c0_stage_begin_group_count;
    logic [4:0] c0_stage_begin_output_count;
    logic [15:0] c0_stage_begin_tile_tag;
    logic c0_stage_weight_valid;
    logic c0_stage_weight_ready;
    logic [63:0] c0_stage_weight_data;
    logic c0_stage_weight_last;
    logic c0_stage_bias_valid;
    logic c0_stage_bias_ready;
    logic [63:0] c0_stage_bias_data;
    logic c0_stage_bias_last;
    logic c0_stage_done;
    logic c0_stage_active;
    logic c0_staged_ready;
    logic c0_activate_valid;
    logic c0_activate_ready;
    logic c0_copy_active;
    logic c0_copy_done;
    logic c0_operator_start_valid;
    logic c0_operator_start_ready;
    logic [13:0] c0_cfg_position_count;
    logic [7:0] c0_cfg_group_count;
    logic c0_cfg_depthwise;
    logic c0_cfg_dual_position;
    logic c0_cfg_winograd_f23;
    logic [191:0] c0_activation_rsp_winograd_spike;
    logic [4:0] c0_activation_rsp_winograd_component;
    logic c0_cfg_activation_zero_group_skip;
    logic [9:0] c0_cfg_output_base;
    logic [15:0] c0_cfg_tile_tag;
    logic c0_operator_busy;
    logic c0_operator_done;
    logic c0_group_mask_valid;
    logic c0_group_mask_ready;
    logic [13:0] c0_group_mask_position;
    logic [(ENABLE_WINOGRAD_F23 ? 128 : 72)-1:0] c0_group_mask_bits;
    logic c0_activation_req_valid;
    logic c0_activation_req_ready;
    logic [13:0] c0_activation_req_position;
    logic [6:0] c0_activation_req_group;
    logic c0_activation_rsp_valid;
    logic c0_activation_rsp_ready;
    logic [13:0] c0_activation_rsp_position;
    logic [6:0] c0_activation_rsp_group;
    logic [95:0] c0_activation_rsp_spike;
    logic [31:0] c0_activation_rsp_lane_valid;
    logic [24*SHARED_FABRIC_DW_TAPS*3-1:0]
        c0_activation_rsp_dw_spike;
    logic [767:0] c0_activation_rsp_pe_lane_valid;
    logic c0_result_valid;
    logic c0_result_ready;
    logic [13:0] c0_result_position;
    logic [9:0] c0_result_output_base;
    logic [15:0] c0_result_tile_tag;
    logic [23:0] c0_result_pe_mask;
    logic [1151:0] c0_result_acc;

    // Transformer/client-1 external replay endpoint.
    logic c1_stage_begin_valid;
    logic c1_stage_begin_ready;
    logic [6:0] c1_stage_begin_group_count;
    logic [4:0] c1_stage_begin_output_count;
    logic [15:0] c1_stage_begin_tile_tag;
    logic c1_stage_weight_valid;
    logic c1_stage_weight_ready;
    logic [63:0] c1_stage_weight_data;
    logic c1_stage_weight_last;
    logic c1_stage_bias_valid;
    logic c1_stage_bias_ready;
    logic [63:0] c1_stage_bias_data;
    logic c1_stage_bias_last;
    logic c1_stage_done;
    logic c1_stage_active;
    logic c1_staged_ready;
    logic c1_activate_valid;
    logic c1_activate_ready;
    logic c1_copy_active;
    logic c1_copy_done;
    logic c1_operator_start_valid;
    logic c1_operator_start_ready;
    logic [7:0] c1_cfg_position_count;
    logic [6:0] c1_cfg_group_count;
    logic c1_cfg_depthwise;
    logic c1_cfg_dual_position;
    logic c1_cfg_winograd_f23;
    logic [191:0] c1_activation_rsp_winograd_spike;
    logic [4:0] c1_activation_rsp_winograd_component;
    logic [9:0] c1_cfg_output_base;
    logic [15:0] c1_cfg_tile_tag;
    logic c1_operator_busy;
    logic c1_operator_done;
    logic c1_group_mask_valid;
    logic c1_group_mask_ready;
    logic [7:0] c1_group_mask_position;
    logic [(ENABLE_WINOGRAD_F23 ? 48 : 36)-1:0] c1_group_mask_bits;
    logic c1_activation_req_valid;
    logic c1_activation_req_ready;
    logic [7:0] c1_activation_req_position;
    logic [6:0] c1_activation_req_group;
    logic c1_activation_rsp_valid;
    logic c1_activation_rsp_ready;
    logic [7:0] c1_activation_rsp_position;
    logic [6:0] c1_activation_rsp_group;
    logic [95:0] c1_activation_rsp_spike;
    logic [31:0] c1_activation_rsp_lane_valid;
    logic [24*TF_DW_TAPS_PER_PE*3-1:0] c1_activation_rsp_dw_spike;
    logic [24*SHARED_FABRIC_DW_TAPS*3-1:0]
        c1_fabric_activation_rsp_dw_spike;
    logic [767:0] c1_activation_rsp_pe_lane_valid;
    logic c1_result_valid;
    logic c1_result_follow_valid;
    logic c1_result_ready;
    logic [7:0] c1_result_position;
    logic [9:0] c1_result_output_base;
    logic [15:0] c1_result_tile_tag;
    logic [23:0] c1_result_pe_mask;
    logic [1151:0] c1_result_acc;

    v8_campaign_owner_diag u_campaign_owner_diag (
        .clk(clk), .rst_n(rst_n),
        .sample_begin(diag_campaign_begin),
        .sample_tick(diag_campaign_tick),
        .sample_finish(diag_campaign_finish),
        .sample_abort(diag_campaign_abort),
        .owner_flags({c1_stage_active, c0_stage_active,
                      c1_copy_active, c0_copy_active,
                      c1_operator_busy, c0_operator_busy,
                      c1_grant, c0_grant}),
        .words(diag_owner_words), .ready(diag_owner_ready),
        .overflow(diag_owner_overflow), .invalid(diag_owner_invalid)
    );

    assign clear_ready = clear_ready_q;
    // Client 1 preserves the historical DW2 ABI even when Client 0 enables
    // a wider DW4/DW8 Conv fabric. Transformer programs do contain depthwise
    // operators, so widen each PE slice independently: lanes 0/1 retain the
    // original two taps and all additional lanes are certified zero.
    // Whole-bus low-side zero extension would concatenate adjacent DW2 PEs
    // into one DW4 PE and corrupt every Transformer depthwise layer.
    always_comb begin
        c1_fabric_activation_rsp_dw_spike = '0;
        for (int c1_dw_pe = 0; c1_dw_pe < 24; c1_dw_pe++) begin
            c1_fabric_activation_rsp_dw_spike[
                c1_dw_pe*SHARED_FABRIC_DW_TAPS*3 +: TF_DW_TAPS_PER_PE*3] =
                c1_activation_rsp_dw_spike[c1_dw_pe*TF_DW_TAPS_PER_PE*3 +: TF_DW_TAPS_PER_PE*3];
        end
    end

    // Legacy callers issue one complete P0..P83 context-0 inference.  The
    // optional coarse sideband replaces that descriptor only when explicitly
    // enabled; the selected descriptor is captured on the same edge as start.
    always_comb begin
        command_kind_selected = COMMAND_KIND_FRONT;
        command_context_selected = 1'b0;
        command_tag_selected = 4'd0;
        command_generation_selected = 8'd1;
        command_first_program_selected = 7'd0;
        command_last_program_selected = LEGACY_LAST_PROGRAM;
        command_logical_count_selected = 8'd84;
        command_p3_source_selected = 2'b00;
        command_expect_result_selected = 1'b1;
        command_pair_selected = 1'b0;
        if (command_enable) begin
            command_kind_selected = command_kind;
            command_context_selected = command_context;
            command_tag_selected = command_tag;
            command_generation_selected = command_generation;
            command_first_program_selected = command_first_program;
            command_last_program_selected = command_last_program;
            command_logical_count_selected = command_logical_count;
            command_p3_source_selected = command_p3_source;
            command_expect_result_selected = command_expect_result;
            command_pair_selected = command_pair;
        end
    end

    assign clear_accept = clear && clear_ready_q && !clear_seen_q;
    // Register the accepted request before broadcasting it to every child.
    // This keeps the registered readiness observation from becoming the root
    // of a same-cycle reset/control tree spanning the complete Conv,
    // Transformer, owner and shared-compute hierarchy.
    assign clear_fire = clear_commit_q;
    // Retain one external command locally before presenting it to the
    // inference supervisor.  Commands are sparse, so the added cycle has no
    // throughput consequence; it terminates the supervisor state/READY cone
    // before the complete command register bank.
    assign supervisor_start_valid = command_pending_q && !clear &&
                                    !clear_commit_q;
    assign start_ready = rst_n && !command_pending_q && !clear &&
                         !clear_commit_q;
    assign command_start_fire = start_valid && start_ready;
    assign supervisor_start_fire = supervisor_start_valid &&
                                   supervisor_start_ready;
    assign runtime_p3_source_selected =
        command_p3_source_q[command_context_q];
    assign runtime_resident_consumer_count = command_pair_q ? 2'd2 : 2'd1;
    logic static_c0_ready_for_start;
    assign conv_prestart_eligible = (SHARE_COMPUTE_FABRIC != 0) && rst_n &&
        !clear && !clear_commit_q && !conv_prestart_active_q &&
        !conv_core_fault && ((STATIC_SHARED_ARRAY == 0) || static_c0_ready_for_start);
    assign conv_prestart_ready = conv_prestart_eligible &&
                                 conv_core_start_ready;
    assign conv_prestart_offer = conv_prestart_eligible &&
                                 conv_prestart_valid;
    assign conv_prestart_fire = conv_prestart_valid &&
                                conv_prestart_ready;
    assign conv_prestart_pending = conv_prestart_active_q;
    // A completed speculative Conv remains adoptable through the existing
    // owner's sticky completion ledger. Stop requesting DDR after completion;
    // no shared-fabric loan, checkpoint recall, or forced clear is involved.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire || conv_prestart_fire || ((STATIC_SHARED_ARRAY != 0) && conv_done))
            parallel_conv_done_q <= 1'b0;
        else if (conv_prestart_active_q && conv_core_done)
            parallel_conv_done_q <= 1'b1;
    end
    assign conv_parallel_weight_active =
        ((ENABLE_DEDICATED_CONV_REPLAY != 0) || (STATIC_SHARED_ARRAY != 0)) && conv_prestart_active_q &&
        !parallel_conv_done_q && !clear && !clear_commit_q;

    // VALID describes an offered start, independently of the child's READY.
    // The previous use of conv_prestart_fire fed the child's supervisor-IDLE
    // decode through this parent and back into the child's state enables.
    // The accepting edge is unchanged: offer && child READY equals the
    // upstream prestart handshake. Resident-write/start fencing remains in
    // the child, and clear/fault still withdraw the offer immediately.
    assign conv_core_start_valid = owner_conv_core_start_valid ||
                                   conv_prestart_offer;
    // Derive the completion count from the physical retirement ledger rather
    // than echoing an untrusted command field.  Each paired Q/K/V command
    // contains one physical descriptor that certifies two logical contexts.
    assign transformer_measured_logical_count =
        9'(transformer_retired_descriptors) *
        9'(runtime_resident_consumer_count);
    assign done_logical_count =
        (command_kind_q == COMMAND_KIND_RESTORE) ? 8'd0 :
        transformer_measured_logical_count[7:0];
    assign transformer_retire_count_fault = transformer_core_done &&
        ((transformer_measured_logical_count > 9'd255) ||
         (transformer_measured_logical_count[7:0] !=
          command_logical_count_q));
    assign transformer_core_fault_checked = transformer_core_fault ||
        transformer_retire_count_fault;

    // Attention is an opportunity to lend the whole P24 fabric, not by itself
    // proof that Conv needs it.  Admission therefore waits for a registered
    // READY-independent Conv weight demand.  Once admitted, the arm remains
    // sticky for the complete Attention opportunity so W_REQUEST -> W_STREAM
    // cannot immediately recall the loan and create grant thrashing/livelock.
    // Registered owner fault cuts are used here instead of rebuilding a raw
    // core/fabric fault cone into owner control.
    wire loan_opportunity_env_ok =
        (STATIC_SHARED_ARRAY == 0) &&
        ((ENABLE_DEDICATED_CONV_REPLAY == 0) || ENABLE_PAIRED_CONV_BORROW) &&
        inter_image_attention_loan_enable && conv_prestart_active_q &&
        !parallel_conv_done_q &&
        transformer_core_quiescent && transformer_busy &&
        !clear && !clear_commit_q &&
        !owner_conv_core_fault_q && !owner_transformer_core_fault_q &&
        !shared_fabric_fault_owner_q;
    logic tf_suffix_loan_program_ok;
    always_comb begin
        unique case (transformer_current_program_index)
            7'd11, 7'd12,
            7'd21, 7'd22,
            7'd31, 7'd32,
            7'd41, 7'd42,
            7'd51, 7'd52,
            7'd60, 7'd61, 7'd62, 7'd63,
            7'd72, 7'd73,
            7'd83: tf_suffix_loan_program_ok = 1'b0;
            default: tf_suffix_loan_program_ok =
                (transformer_current_program_index >= 7'd7) &&
                (transformer_current_program_index <= 7'd82);
        endcase
    end
    assign raw_transformer_compute_loan_opportunity =
        loan_opportunity_env_ok &&
        (command_tf_mode_ge5_q ?
         (!transformer_core_done && tf_suffix_loan_program_ok) :
         ((transformer_current_op_class == 4'd3) ||
          (transformer_current_op_class == 4'd4) ||
          (transformer_private_linear_active && transformer_current_op_class!=4'd5)));
    v5_p24_attention_loan_demand_gate u_attention_loan_demand_gate (
        .clk(clk), .rst_n(rst_n), .clear(clear_fire),
        .raw_opportunity(raw_transformer_compute_loan_opportunity),
        .conv_demand(conv_core_loan_demand),
        .loan_window(transformer_compute_loan_window),
        .demand_armed(conv_loan_demand_armed)
    );

    // Only the inference supervisor observes the handshake-qualified selected
    // descriptor.  Every downstream Transformer and restore runtime field is
    // sourced from this register bank, never from live command inputs.
    wire cmd_sel_p3_ext_c = command_p3_source_selected[command_context_selected];
    wire [1:0] cmd_sel_cons_cnt_c = command_pair_selected ? 2'd2 : 2'd1;
    wire cmd_sel_is_p456_single_c =
        (command_first_program_selected >= 7'd4) &&
        (command_first_program_selected <= 7'd6) &&
        (command_last_program_selected == command_first_program_selected);
    wire cmd_sel_tf_start_legal_c =
        (command_generation_selected != 8'd0) &&
        (command_first_program_selected <= command_last_program_selected) &&
        (command_last_program_selected <= LEGACY_LAST_PROGRAM) &&
        (command_expect_result_selected ==
         (command_last_program_selected == LEGACY_LAST_PROGRAM)) &&
        (!cmd_sel_p3_ext_c || cmd_sel_is_p456_single_c) &&
        ((cmd_sel_cons_cnt_c == 2'd1) ||
         ((cmd_sel_cons_cnt_c == 2'd2) && cmd_sel_p3_ext_c &&
          cmd_sel_is_p456_single_c && !command_context_selected));
    wire cmd_sel_tf_mode_front_c = (command_first_program_selected == 7'd0);
    wire cmd_sel_tf_mode_p4_ext_c = cmd_sel_is_p456_single_c && cmd_sel_p3_ext_c;
    wire cmd_sel_tf_mode_p4_ext_pair_c =
        cmd_sel_tf_mode_p4_ext_c && command_pair_selected;
    wire cmd_sel_tf_mode_ge5_c =
        !cmd_sel_tf_mode_p4_ext_c && (command_first_program_selected >= 7'd5);

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            command_pending_q <= 1'b0;
            command_kind_q <= COMMAND_KIND_FRONT;
            command_context_q <= 1'b0;
            command_tag_q <= 4'd0;
            command_generation_q <= 8'd1;
            command_first_program_q <= 7'd0;
            command_last_program_q <= LEGACY_LAST_PROGRAM;
            command_logical_count_q <= 8'd84;
            command_p3_source_q <= 2'b00;
            command_expect_result_q <= 1'b1;
            command_pair_q <= 1'b0;
            command_tf_start_legal_q <= 1'b1;
            command_tf_mode_front_q <= 1'b1;
            command_tf_mode_p4_ext_q <= 1'b0;
            command_tf_mode_p4_ext_pair_q <= 1'b0;
            command_tf_mode_ge5_q <= 1'b0;
        end else begin
            if (supervisor_start_fire)
                command_pending_q <= 1'b0;
            if (command_start_fire) begin
                command_pending_q <= 1'b1;
                command_kind_q <= command_kind_selected;
                command_context_q <= command_context_selected;
                command_tag_q <= command_tag_selected;
                command_generation_q <= command_generation_selected;
                command_first_program_q <= command_first_program_selected;
                command_last_program_q <= command_last_program_selected;
                command_logical_count_q <= command_logical_count_selected;
                command_p3_source_q <= command_p3_source_selected;
                command_expect_result_q <= command_expect_result_selected;
                command_pair_q <= command_pair_selected;
                command_tf_start_legal_q <= cmd_sel_tf_start_legal_c;
                command_tf_mode_front_q <= cmd_sel_tf_mode_front_c;
                command_tf_mode_p4_ext_q <= cmd_sel_tf_mode_p4_ext_c;
                command_tf_mode_p4_ext_pair_q <= cmd_sel_tf_mode_p4_ext_pair_c;
                command_tf_mode_ge5_q <= cmd_sel_tf_mode_ge5_c;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            conv_prestart_active_q <= 1'b0;
        end else begin
            if (conv_prestart_fire)
                conv_prestart_active_q <= 1'b1;
            // The later FRONT handshake adopts the already-running Conv
            // child.  No second start pulse is sent to that child.
            if (conv_start_valid && conv_start_ready)
                conv_prestart_active_q <= 1'b0;
            // An early Conv completion remains adoptable; the owner retains
            // its done certificate until the matching FRONT command.
            if (conv_core_fault)
                conv_prestart_active_q <= 1'b0;
        end
    end

    // clear_ready is a registered observation of the deepest child readiness.
    // A held clear level is accepted exactly once.  clear_commit_q delivers
    // that request to every child on the following active edge and blocks a
    // start throughout the delivery cycle.  clear_ready drops for the
    // registered acknowledgement bubble and only returns after the children
    // have sampled clear_fire, so the outer pipeline keeps its clear request
    // asserted until this local two-stage transaction is complete.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            clear_commit_q <= 1'b0;
            clear_commit_conv_q <= 1'b0;
            clear_commit_conv_id_q <= 1'b0;
            clear_commit_conv_join_q <= 1'b0;
            clear_commit_conv_prov_q <= 1'b0;
            clear_commit_conv_prov_ready_q <= 1'b0;
            clear_commit_conv_frame_q <= 1'b0;
            clear_commit_tf_q <= 1'b0;
            clear_commit_owner_q <= 1'b0;
            clear_commit_shared_q <= 1'b0;
            clear_ready_q <= 1'b0;
            clear_seen_q <= 1'b0;
        end else begin
            clear_commit_q <= clear_accept;
            clear_commit_conv_q <= clear_accept;
            clear_commit_conv_id_q <= clear_accept;
            clear_commit_conv_join_q <= clear_accept;
            clear_commit_conv_prov_q <= clear_accept;
            clear_commit_conv_prov_ready_q <= clear_accept;
            clear_commit_conv_frame_q <= clear_accept;
            clear_commit_tf_q <= clear_accept;
            clear_commit_owner_q <= clear_accept;
            clear_commit_shared_q <= clear_accept;
            if (!clear) begin
                clear_seen_q <= 1'b0;
                clear_ready_q <= transformer_clear_ready;
            end else if (clear_accept) begin
                clear_seen_q <= 1'b1;
                clear_ready_q <= 1'b0;
            end else if (clear_commit_q) begin
                // The children sample clear_fire on this edge.  Their ready
                // outputs still carry the pre-clear value until after the
                // edge, so sampling them here would falsely acknowledge
                // completion for one cycle.
                clear_ready_q <= 1'b0;
            end else begin
                // This is the registered completion acknowledgement.  It may
                // return high while clear remains asserted, but clear_seen_q
                // prevents the level request from being accepted again.
                clear_ready_q <= transformer_clear_ready;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            shared_fabric_fault_conv_q <= 1'b0;
            shared_fabric_fault_transformer_q <= 1'b0;
            shared_fabric_fault_owner_q <= 1'b0;
        end else begin
            shared_fabric_fault_conv_q <= shared_fabric_fault;
            shared_fabric_fault_transformer_q <= shared_fabric_fault;
            shared_fabric_fault_owner_q <= shared_fabric_fault;
        end
    end

    // The physically remote compute-owner FSM consumes sampled completion /
    // fault pairs from both cores so neither core's supervisor can traverse
    // owner and shared-operator control in the same cycle.  Each pair is
    // sampled together to preserve the owner's completion classification.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            owner_conv_core_done_q <= 1'b0;
            owner_conv_core_fault_q <= 1'b0;
            owner_transformer_core_done_q <= 1'b0;
            owner_transformer_core_fault_q <= 1'b0;
        end else begin
            owner_conv_core_done_q <= conv_core_done;
            owner_conv_core_fault_q <= conv_core_fault;
            owner_transformer_core_done_q <= transformer_core_done;
            owner_transformer_core_fault_q <=
                transformer_core_fault_checked;
        end
    end

    v5_p24_dual_core_inference_supervisor #(
        .ENABLE_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED)
    ) u_inference_supervisor (
        .clk(clk), .rst_n(rst_n), .clear(clear_fire),
        .start_valid(supervisor_start_valid),
        .start_ready(supervisor_start_ready),
        .start_kind(command_kind_q),
        .start_context(command_context_q),
        .start_tag(command_tag_q),
        .start_generation(command_generation_q),
        .start_expect_result(command_expect_result_q),
        .conv_start_valid(conv_start_valid),
        .conv_start_ready(conv_start_ready),
        .conv_done(conv_done), .conv_fault(conv_fault),
        .handoff_start_valid(handoff_start_valid),
        .handoff_start_ready(handoff_start_ready),
        .handoff_early_ready(conv_final_early_ready &&
                             conv_final_commit_certificate_valid &&
                             (conv_final_committed_positions != 0)),
        .handoff_done(handoff_done), .handoff_fault(handoff_fault),
        .restore_start_valid(restore_start_valid),
        .restore_start_ready(restore_start_ready),
        .restore_done(restore_done),
        .restore_fault(restore_fault),
        .transformer_start_valid(transformer_start_valid),
        .transformer_start_ready(transformer_start_ready),
        .transformer_done(transformer_done),
        .transformer_fault(transformer_fault),
        .transformer_top1_valid(transformer_top1_valid),
        .transformer_top1_index(transformer_top1_index),
        .transformer_top1_logit_q6(transformer_top1_logit),
        .result_valid(result_valid), .result_ready(result_ready),
        .result_top1_index(top1_index),
        .result_top1_logit_q6(top1_logit_q6),
        .busy(busy), .done(done), .done_ready(done_ready),
        .done_kind(done_kind), .done_context(done_context),
        .done_tag(done_tag), .done_generation(done_generation),
        .fault(fault),
        .state(inference_state), .total_cycles(total_cycles),
        .conv_cycles(conv_segment_cycles),
        .handoff_cycles(handoff_segment_cycles),
        .transformer_cycles(transformer_segment_cycles),
        .restore_cycles(restore_segment_cycles),
        .handoff_overlap_cycles(supervisor_handoff_overlap_cycles),
        .handoff_early_starts(supervisor_handoff_early_starts)
    );

    generate
        if (SHARE_COMPUTE_FABRIC == 0) begin : g_self_contained_compute
`ifdef V5_SIM_ASSERTS
            initial $display(
                "V5_P24_DUAL_FULLCHAIN_COMPUTE_ELAB kind=self_contained path=%m");
`endif
            assign owner_conv_core_start_valid = conv_start_valid;
            assign conv_core_pause = 1'b0;
            assign conv_compute_loan_active = 1'b0;
            assign conv_start_ready = conv_core_start_ready;
            assign conv_done = conv_core_done;
            assign conv_fault = conv_core_fault;
            assign transformer_core_start_valid = transformer_start_valid;
            assign transformer_start_ready = transformer_core_start_ready;
            assign transformer_done = transformer_core_done;
            assign transformer_fault = transformer_core_fault_checked;

            // Explicit tie-offs preserve the historical child ABI and make
            // every default-mode input deterministic even though neither
            // external endpoint is elaborated below the children.
            assign shared_fabric_fault = 1'b0;
            assign c0_stage_begin_ready = 1'b0;
            assign c0_stage_weight_ready = 1'b0;
            assign c0_stage_bias_ready = 1'b0;
            assign c0_stage_done = 1'b0;
            assign c0_stage_active = 1'b0;
            assign c0_staged_ready = 1'b0;
            assign c0_activate_ready = 1'b0;
            assign c0_copy_active = 1'b0;
            assign c0_copy_done = 1'b0;
            assign c0_operator_start_ready = 1'b0;
            assign c0_operator_busy = 1'b0;
            assign c0_operator_done = 1'b0;
            assign c0_group_mask_ready = 1'b0;
            assign c0_activation_req_valid = 1'b0;
            assign c0_activation_req_position = '0;
            assign c0_activation_req_group = '0;
            assign c0_activation_rsp_ready = 1'b0;
            assign c0_result_valid = 1'b0;
            assign c0_result_position = '0;
            assign c0_result_output_base = '0;
            assign c0_result_tile_tag = '0;
            assign c0_result_pe_mask = '0;
            assign c0_result_acc = '0;

            assign c1_stage_begin_ready = 1'b0;
            assign c1_stage_weight_ready = 1'b0;
            assign c1_stage_bias_ready = 1'b0;
            assign c1_stage_done = 1'b0;
            assign c1_stage_active = 1'b0;
            assign c1_staged_ready = 1'b0;
            assign c1_activate_ready = 1'b0;
            assign c1_copy_active = 1'b0;
            assign c1_copy_done = 1'b0;
            assign c1_operator_start_ready = 1'b0;
            assign c1_operator_busy = 1'b0;
            assign c1_operator_done = 1'b0;
            assign c1_group_mask_ready = 1'b0;
            assign c1_activation_req_valid = 1'b0;
            assign c1_activation_req_position = '0;
            assign c1_activation_req_group = '0;
            assign c1_activation_rsp_ready = 1'b0;
            assign c1_result_valid = 1'b0;
            assign c1_result_follow_valid = 1'b0;
            assign c1_result_position = '0;
            assign c1_result_output_base = '0;
            assign c1_result_tile_tag = '0;
            assign c1_result_pe_mask = '0;
            assign c1_result_acc = '0;
            assign shared_joined_replay_groups = '0;
        end else begin : g_shared_compute
`ifdef V5_SIM_ASSERTS
            initial $display(
                "V5_P24_DUAL_FULLCHAIN_COMPUTE_ELAB kind=shared_p24 path=%m staged=1 operator=1 cluster=4 internal=0");
`endif
            v5_p24_dual_compute_owner_supervisor #(
                .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY)
            ) u_compute_owner (
                .clk(clk), .rst_n(rst_n), .clear(clear_commit_owner_q),
                .conv_prestart_fire_in(conv_prestart_fire),
                .static_c0_ready_for_start(static_c0_ready_for_start),
                .conv_supervisor_start_valid(conv_start_valid),
                .conv_supervisor_start_ready(conv_start_ready),
                .conv_supervisor_done(conv_done),
                .conv_supervisor_fault(conv_fault),
                .transformer_supervisor_start_valid(
                    transformer_start_valid),
                .transformer_supervisor_start_ready(
                    transformer_start_ready),
                .transformer_supervisor_done(transformer_done),
                .transformer_supervisor_fault(transformer_fault),
                .conv_core_start_valid(owner_conv_core_start_valid),
                .conv_core_start_ready(conv_core_start_ready),
                .conv_core_prestarted(conv_prestart_active_q),
                .conv_core_done(owner_conv_core_done_q),
                .conv_core_quiescent(conv_core_quiescent),
                .conv_core_checkpoint(conv_core_checkpoint),
                .conv_core_fault(owner_conv_core_fault_q),
                .transformer_core_start_valid(
                    transformer_core_start_valid),
                .transformer_core_start_ready(
                    transformer_core_start_ready),
                .transformer_core_done(owner_transformer_core_done_q),
                .transformer_core_quiescent(
                    transformer_core_quiescent),
                .transformer_compute_loan_window(
                    transformer_compute_loan_window),
                .transformer_core_fault(owner_transformer_core_fault_q),
                .conv_core_pause(conv_core_pause),
                .conv_compute_loan_active(conv_compute_loan_active),
                .c0_acquire_valid(c0_acquire_valid),
                .c0_acquire_ready(c0_acquire_ready),
                .c0_grant(c0_grant),
                .c0_release_valid(c0_release_valid),
                .c0_release_ready(c0_release_ready),
                .c1_acquire_valid(c1_acquire_valid),
                .c1_acquire_ready(c1_acquire_ready),
                .c1_grant(c1_grant),
                .c1_release_valid(c1_release_valid),
                .c1_release_ready(c1_release_ready),
                .shared_fabric_fault(shared_fabric_fault_owner_q),
                .busy(), .fault(), .state(), .conv_phase_active(),
                .transformer_phase_active(),
                .c1_preacquired_for_handoff(),
                .completed_commands(), .completed_full_inferences(),
                .completed_inferences(), .c0_acquisitions(),
                .c0_releases(), .c1_acquisitions(), .c1_releases(),
                .conv_core_starts(), .conv_core_done_events(),
                .conv_supervisor_done_events(),
                .transformer_core_starts(),
                .transformer_core_done_events(),
                .transformer_supervisor_done_events(),
                .c0_acquire_wait_cycles(), .c0_grant_wait_cycles(),
                .c0_release_wait_cycles(), .c0_quiescent_wait_cycles(),
                .c1_acquire_wait_cycles(), .c1_grant_wait_cycles(),
                .c1_release_wait_cycles(), .c1_quiescent_wait_cycles(),
                .c1_handoff_overlap_cycles(), .fault_events()
            );

            v5_p24_shared_replay_compute_fabric #(
                .ENABLE_R9_DSP_PAIR(ENABLE_R9_DSP_PAIR),
                .ENABLE_R8_ZERO_HOLD(ENABLE_R8_ZERO_HOLD),
                .CLIENT1_ONLY(ENABLE_DEDICATED_CONV_REPLAY && !ENABLE_PAIRED_CONV_BORROW),
                .CLIENT0_ONLY((STATIC_SHARED_ARRAY != 0) && !(ENABLE_DEDICATED_CONV_REPLAY && !ENABLE_PAIRED_CONV_BORROW)),
                .USE_ALL_ACTIVE_BRAM(1), // All 24 shared active rows in BRAM
                .DISABLE_WINOGRAD_DATAPATH(ENABLE_DEDICATED_TF_DIRECT_ONLY && !ENABLE_PAIRED_CONV_BORROW),
                .ENABLE_DUAL_POSITION((ENABLE_CONV_DUAL_POSITION != 0) &&
                                      ((ENABLE_TF_PRIVATE_LINEAR == 0) ||
                                       (!ENABLE_DEDICATED_CONV_REPLAY && !ENABLE_PAIRED_CONV_BORROW))),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
                .PE_COUNT(24), .LANES(32), .BW_W(10),
                .BW_BIAS(32), .BW_ACC(48),
                .MAX_POSITIONS((ENABLE_DEDICATED_CONV_REPLAY && !ENABLE_PAIRED_CONV_BORROW) ? 196 : 12544),
                .CLIENT1_MAX_POSITIONS(196),
                .MAX_GROUPS(SHARED_FABRIC_MAX_GROUPS), .MAX_OUTPUTS(1000),
                .TILE_TAG_W(16),
                .DW_TAPS_PER_PE(SHARED_FABRIC_DW_TAPS),
                .ENABLE_FULL_NATIVE_PRODUCT(ENABLE_FULL_NATIVE_CONV_PRODUCT),
                .NATIVE_PRODUCT_PE_COUNT(CONV_NATIVE_PRODUCT_PE_COUNT),
                .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
                    ENABLE_ACTIVATION_ZERO_GROUP_SKIP),
                .ENABLE_TF_MASK_PREFETCH(1),
        .ENABLE_G2_EXACT_EVENT_SUPPORT(
                    ENABLE_G2_EXACT_EVENT_SUPPORT),
                .ENABLE_OP05_P24P8_E32(
                    ENABLE_OP05_P24P8_E32),
                .POS_W(14), .CLIENT1_POS_W(8)
            ) u_shared_compute_fabric (
                .clk(clk), .rst_n(rst_n), .clear(clear_commit_shared_q),
                .wino_abl_ctrl(wino_abl_ctrl_r),
                .clear_next(clear_accept),
                .c0_acquire_valid(c0_acquire_valid),
                .c0_acquire_ready(c0_acquire_ready),
                .c0_grant(c0_grant),
                .c0_release_valid(c0_release_valid),
                .c0_release_ready(c0_release_ready),
                .c0_quiescent(conv_core_quiescent ||
                              conv_core_checkpoint),
                .c0_endpoint_fault(conv_endpoint_fault),
                .c0_stage_begin_valid(c0_stage_begin_valid),
                .c0_stage_begin_ready(c0_stage_begin_ready),
                .c0_stage_begin_group_count(c0_stage_begin_group_count),
                .c0_stage_begin_output_count(c0_stage_begin_output_count),
                .c0_stage_begin_tile_tag(c0_stage_begin_tile_tag),
                .c0_stage_weight_valid(c0_stage_weight_valid),
                .c0_stage_weight_ready(c0_stage_weight_ready),
                .c0_stage_weight_data(c0_stage_weight_data),
                .c0_stage_weight_last(c0_stage_weight_last),
                .c0_stage_bias_valid(c0_stage_bias_valid),
                .c0_stage_bias_ready(c0_stage_bias_ready),
                .c0_stage_bias_data(c0_stage_bias_data),
                .c0_stage_bias_last(c0_stage_bias_last),
                .c0_stage_done(c0_stage_done),
                .c0_stage_active(c0_stage_active),
                .c0_staged_ready(c0_staged_ready),
                .c0_activate_valid(c0_activate_valid),
                .c0_activate_ready(c0_activate_ready),
                .c0_copy_active(c0_copy_active),
                .c0_copy_done(c0_copy_done),
                .c0_start_valid(c0_operator_start_valid),
                .c0_start_ready(c0_operator_start_ready),
                .c0_cfg_position_count(c0_cfg_position_count),
                .c0_cfg_group_count(c0_cfg_group_count),
                .c0_cfg_depthwise(c0_cfg_depthwise),
                .c0_cfg_dual_position(c0_cfg_dual_position),
                .c0_cfg_winograd_f23(c0_cfg_winograd_f23),
                .c0_cfg_activation_zero_group_skip(
                    c0_cfg_activation_zero_group_skip),
                .c0_cfg_output_base(c0_cfg_output_base),
                .c0_cfg_tile_tag(c0_cfg_tile_tag),
                .c0_busy(c0_operator_busy), .c0_done(c0_operator_done),
                .c0_group_mask_valid(c0_group_mask_valid),
                .c0_group_mask_ready(c0_group_mask_ready),
                .c0_group_mask_position(c0_group_mask_position),
                .c0_group_mask_bits(c0_group_mask_bits),
                .c0_activation_req_valid(c0_activation_req_valid),
                .c0_activation_req_ready(c0_activation_req_ready),
                .c0_activation_req_position(c0_activation_req_position),
                .c0_activation_req_group(c0_activation_req_group),
                .c0_activation_rsp_valid(c0_activation_rsp_valid),
                .c0_activation_rsp_ready(c0_activation_rsp_ready),
                .c0_activation_rsp_position(c0_activation_rsp_position),
                .c0_activation_rsp_group(c0_activation_rsp_group),
                .c0_activation_rsp_spike(c0_activation_rsp_spike),
                .c0_activation_rsp_winograd_spike(c0_activation_rsp_winograd_spike),
                .c0_activation_rsp_winograd_component(c0_activation_rsp_winograd_component),
                .c0_activation_rsp_lane_valid(
                    c0_activation_rsp_lane_valid),
                .c0_activation_rsp_dw_spike(c0_activation_rsp_dw_spike),
                .c0_activation_rsp_pe_lane_valid(
                    c0_activation_rsp_pe_lane_valid),
                .c0_result_valid(c0_result_valid),
                .c0_result_ready(c0_result_ready),
                .c0_result_position(c0_result_position),
                .c0_result_output_base(c0_result_output_base),
                .c0_result_tile_tag(c0_result_tile_tag),
                .c0_result_pe_mask(c0_result_pe_mask),
                .c0_result_acc(c0_result_acc),

                // Static mode removes both directions of the old C1 datapath.
                // Keep endpoint fault monitoring and the optional dynamic mode.
                .c1_acquire_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_acquire_valid),
                .c1_acquire_ready(c1_acquire_ready),
                .c1_grant(c1_grant),
                .c1_release_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_release_valid),
                .c1_release_ready(c1_release_ready),
                .c1_quiescent((STATIC_SHARED_ARRAY != 0) ? 1'b1 : transformer_core_quiescent),
                // Deliberately use the endpoint-only fault return.  The
                // ordinary Transformer fault includes fabric fault feedback
                // and would form a combinational self-fault loop here.
                .c1_endpoint_fault((STATIC_SHARED_ARRAY != 0) ? 1'b0 : transformer_endpoint_fault),
                .c1_stage_begin_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_begin_valid),
                .c1_stage_begin_ready(c1_stage_begin_ready),
                .c1_stage_begin_group_count((STATIC_SHARED_ARRAY != 0) ? '0 : {1'b0, c1_stage_begin_group_count}),
                .c1_stage_begin_output_count((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_begin_output_count),
                .c1_stage_begin_tile_tag((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_begin_tile_tag),
                .c1_stage_weight_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_weight_valid),
                .c1_stage_weight_ready(c1_stage_weight_ready),
                .c1_stage_weight_data((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_weight_data),
                .c1_stage_weight_last((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_weight_last),
                .c1_stage_bias_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_bias_valid),
                .c1_stage_bias_ready(c1_stage_bias_ready),
                .c1_stage_bias_data((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_bias_data),
                .c1_stage_bias_last((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_bias_last),
                .c1_stage_done(c1_stage_done),
                .c1_stage_active(c1_stage_active),
                .c1_staged_ready(c1_staged_ready),
                .c1_activate_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activate_valid),
                .c1_activate_ready(c1_activate_ready),
                .c1_copy_active(c1_copy_active),
                .c1_copy_done(c1_copy_done),
                .c1_start_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_operator_start_valid),
                .c1_start_ready(c1_operator_start_ready),
                .c1_cfg_position_count((STATIC_SHARED_ARRAY != 0) ? '0 : c1_cfg_position_count),
                .c1_cfg_group_count((STATIC_SHARED_ARRAY != 0) ? '0 : {1'b0, c1_cfg_group_count}),
                .c1_cfg_depthwise((STATIC_SHARED_ARRAY != 0) ? '0 : c1_cfg_depthwise),
                .c1_cfg_dual_position((STATIC_SHARED_ARRAY != 0) ? '0 : c1_cfg_dual_position),
                .c1_cfg_winograd_f23((STATIC_SHARED_ARRAY != 0) ? '0 : c1_cfg_winograd_f23),
                .c1_cfg_output_base((STATIC_SHARED_ARRAY != 0) ? '0 : c1_cfg_output_base),
                .c1_cfg_tile_tag((STATIC_SHARED_ARRAY != 0) ? '0 : c1_cfg_tile_tag),
                .c1_busy(c1_operator_busy), .c1_done(c1_operator_done),
                .c1_group_mask_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_group_mask_valid),
                .c1_group_mask_ready(c1_group_mask_ready),
                .c1_group_mask_position((STATIC_SHARED_ARRAY != 0) ? '0 : c1_group_mask_position),
                .c1_group_mask_bits((STATIC_SHARED_ARRAY != 0) ? '0 : {{(ENABLE_WINOGRAD_F23 ? 80 : 36){1'b0}}, c1_group_mask_bits}),
                .c1_activation_req_valid(c1_activation_req_valid),
                .c1_activation_req_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_req_ready),
                .c1_activation_req_position(c1_activation_req_position),
                .c1_activation_req_group(c1_activation_req_group),
                .c1_activation_rsp_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_valid),
                .c1_activation_rsp_ready(c1_activation_rsp_ready),
                .c1_activation_rsp_position((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_position),
                .c1_activation_rsp_group((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_group),
                .c1_activation_rsp_spike((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_spike),
                .c1_activation_rsp_winograd_spike((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_winograd_spike),
                .c1_activation_rsp_winograd_component((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_winograd_component),
                .c1_activation_rsp_lane_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_lane_valid),
                .c1_activation_rsp_dw_spike((STATIC_SHARED_ARRAY != 0) ? '0 : c1_fabric_activation_rsp_dw_spike),
                .c1_activation_rsp_pe_lane_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_pe_lane_valid),
                .c1_result_valid(c1_result_valid),
                .c1_result_follow_valid(c1_result_follow_valid),
                .c1_result_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_ready),
                .c1_result_position(c1_result_position),
                .c1_result_output_base(c1_result_output_base),
                .c1_result_tile_tag(c1_result_tile_tag),
                .c1_result_pe_mask(c1_result_pe_mask),
                .c1_result_acc(c1_result_acc),
                .owner_valid(shared_owner_valid),
                .owner_id(shared_owner_id),
                .pipeline_idle(shared_pipeline_idle),
                .fault(shared_fabric_fault),
                .owner_acquisitions(), .owner_releases(),
                .drain_wait_cycles(), .structural_operator_instances(),
                .structural_cluster_instances(),
                .structural_staged_buffer_instances(),
                .run_cycles(), .activation_requests(),
                .weight_replay_requests(),
                .joined_replay_groups(shared_joined_replay_groups),
                .scalar_equivalent_groups(), .result_batches(),
                .source_join_wait_cycles(), .result_backpressure_cycles()
            );
        end
    endgenerate

    v5_p24_conv_stage12_chain #(
        .ENABLE_R7_COARSE_CLOCK_GATING(((ENABLE_R7_COARSE_CLOCK_GATING == 1) || (ENABLE_R7_COARSE_CLOCK_GATING == 3)) ? 1 : 0),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .ENABLE_DUAL_POSITION((ENABLE_CONV_DUAL_POSITION != 0) &&
                              SHARE_COMPUTE_FABRIC &&
                              (ENABLE_DEDICATED_CONV_REPLAY == 0) &&
                              !ENABLE_PAIRED_CONV_BORROW),
        .ENABLE_PAIRED_CONV_BORROW(ENABLE_PAIRED_CONV_BORROW),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
        .USE_EXTERNAL_COMPUTE(SHARE_COMPUTE_FABRIC &&
                              (ENABLE_DEDICATED_CONV_REPLAY == 0)),
        .ENABLE_LOCAL_BPC_REPLAY(ENABLE_DEDICATED_CONV_REPLAY),
        .ENABLE_FULL_NATIVE_CONV_PRODUCT(ENABLE_FULL_NATIVE_CONV_PRODUCT),
        .CONV_NATIVE_PRODUCT_PE_COUNT(CONV_NATIVE_PRODUCT_PE_COUNT),
        .USE_SIGNED12_IDENTITY(USE_SIGNED12_IDENTITY),
        .DW_TAPS_PER_PE(CONV_DW_TAPS_PER_PE),
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(
            ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION),
        .ENABLE_STEM_STAGE1_ROW_STREAMING(
            ENABLE_STEM_STAGE1_ROW_STREAMING),
        .STEM_TAPS_PER_CYCLE(STEM_TAPS_PER_CYCLE),
        .STEM_NATIVE_INPUT_DSP(STEM_NATIVE_INPUT_DSP),
        .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
            ENABLE_ACTIVATION_ZERO_GROUP_SKIP),
        .ENABLE_G2_EXACT_EVENT_SUPPORT(
            ENABLE_G2_EXACT_EVENT_SUPPORT),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .ENABLE_G4_VERSIONED_RESIDENT_TRANSITION(
            ENABLE_G4_VERSIONED_RESIDENT_TRANSITION),
        .ENABLE_PHASE_G4_DUAL_BUFFER(ENABLE_PHASE_G4_DUAL_BUFFER),
        .ENABLE_LOAN_WEIGHT_PREFETCH(ENABLE_LOAN_WEIGHT_PREFETCH),
        .ENABLE_G2_G4_COVERSIONED_SUPPORT(
            ENABLE_G2_G4_COVERSIONED_SUPPORT),
        .ENABLE_OP05_P24P8_E32(ENABLE_OP05_P24P8_E32),
        .RESULT_JOIN_INPUT_FIFO_DEPTH(
            CONV_RESULT_JOIN_INPUT_FIFO_DEPTH),
        .USE_DEDICATED_ID_CLEAR(1'b1)
    ) u_conv_core (
        .clk(clk), .rst_n(rst_n), .clear(clear_commit_conv_q),
        .clear_id_dedicated(clear_commit_conv_id_q),
        .clear_join_dedicated(clear_commit_conv_join_q),
        .clear_prov_dedicated(clear_commit_conv_prov_q),
        .clear_prov_ready_dedicated(clear_commit_conv_prov_ready_q),
        .clear_frame_dedicated(clear_commit_conv_frame_q),
        .winograd_layer_enable(winograd_layer_enable[4:0]),
        .wino_abl_ctrl(wino_abl_ctrl_r),
        .stem_image_wr_valid(stem_image_wr_valid),
        .stem_image_wr_ready(stem_image_wr_ready),
        .stem_image_wr_addr(stem_image_wr_addr),
        .stem_image_wr_data(stem_image_wr_data),
        .stem_weight_wr_valid(stem_weight_wr_valid),
        .stem_weight_wr_ready(stem_weight_wr_ready),
        .stem_weight_wr_addr(stem_weight_wr_addr),
        .stem_weight_wr_data(stem_weight_wr_data),
        .stem_bias_wr_valid(stem_bias_wr_valid),
        .stem_bias_wr_ready(stem_bias_wr_ready),
        .stem_bias_wr_addr(stem_bias_wr_addr),
        .stem_bias_wr_data(stem_bias_wr_data),
        .start_valid(conv_core_start_valid),
        .start_ready(conv_core_start_ready),
        .busy(conv_busy), .done(conv_core_done), .fault(conv_core_fault),
        .chain_state(), .active_stripe(),
        .stem_input_released(conv_stem_input_released),
        .service_request_valid(conv_weight_request_valid),
        .service_request_ready(conv_weight_request_ready),
        .service_request_op(conv_weight_request_op),
        .service_request_tile(conv_weight_request_tile),
        .service_request_output_base(conv_weight_request_output_base),
        .service_request_output_count(conv_weight_request_output_count),
        .service_request_group_count(conv_weight_request_group_count),
        .service_request_tag(conv_weight_request_tag),
        .weight_data_valid(conv_weight_data_valid),
        .weight_data_ready(conv_weight_data_ready),
        .weight_data(conv_weight_data),
        .weight_data_last(conv_weight_data_last),
        .bias_data_valid(conv_bias_data_valid),
        .bias_data_ready(conv_bias_data_ready),
        .bias_data(conv_bias_data), .bias_data_last(conv_bias_data_last),
        .external_stage_begin_valid(c0_stage_begin_valid),
        .external_stage_begin_ready(c0_stage_begin_ready),
        .external_stage_begin_group_count(c0_stage_begin_group_count),
        .external_stage_begin_output_count(c0_stage_begin_output_count),
        .external_stage_begin_tile_tag(c0_stage_begin_tile_tag),
        .external_stage_weight_valid(c0_stage_weight_valid),
        .external_stage_weight_ready(c0_stage_weight_ready),
        .external_stage_weight_data(c0_stage_weight_data),
        .external_stage_weight_last(c0_stage_weight_last),
        .external_stage_bias_valid(c0_stage_bias_valid),
        .external_stage_bias_ready(c0_stage_bias_ready),
        .external_stage_bias_data(c0_stage_bias_data),
        .external_stage_bias_last(c0_stage_bias_last),
        .external_stage_done(c0_stage_done),
        .external_stage_active(c0_stage_active),
        .external_staged_ready(c0_staged_ready),
        .external_activate_valid(c0_activate_valid),
        .external_activate_ready(c0_activate_ready),
        .external_copy_active(c0_copy_active),
        .external_copy_done(c0_copy_done),
        .external_operator_start_valid(c0_operator_start_valid),
        .external_operator_start_ready(c0_operator_start_ready),
        .external_operator_cfg_position_count(c0_cfg_position_count),
        .external_operator_cfg_group_count(c0_cfg_group_count),
        .external_operator_cfg_depthwise(c0_cfg_depthwise),
        .external_operator_cfg_dual_position(c0_cfg_dual_position),
        .external_operator_cfg_winograd_f23(c0_cfg_winograd_f23),
        .external_operator_cfg_activation_zero_group_skip(
            c0_cfg_activation_zero_group_skip),
        .external_operator_cfg_output_base(c0_cfg_output_base),
        .external_operator_cfg_tile_tag(c0_cfg_tile_tag),
        .external_operator_busy(c0_operator_busy),
        .external_operator_done(c0_operator_done),
        .external_operator_joined_groups(shared_joined_replay_groups),
        .external_group_mask_valid(c0_group_mask_valid),
        .external_group_mask_ready(c0_group_mask_ready),
        .external_group_mask_position(c0_group_mask_position),
        .external_group_mask_bits(c0_group_mask_bits),
        .external_activation_req_valid(c0_activation_req_valid),
        .external_activation_req_ready(c0_activation_req_ready),
        .external_activation_req_position(c0_activation_req_position),
        .external_activation_req_group(c0_activation_req_group),
        .external_activation_rsp_valid(c0_activation_rsp_valid),
        .external_activation_rsp_ready(c0_activation_rsp_ready),
        .external_activation_rsp_position(c0_activation_rsp_position),
        .external_activation_rsp_group(c0_activation_rsp_group),
        .external_activation_rsp_spike(c0_activation_rsp_spike),
        .external_activation_rsp_winograd_spike(c0_activation_rsp_winograd_spike),
        .external_activation_rsp_winograd_component(c0_activation_rsp_winograd_component),
        .external_activation_rsp_lane_valid(c0_activation_rsp_lane_valid),
        .external_activation_rsp_dw_spike(c0_activation_rsp_dw_spike),
        .external_activation_rsp_pe_lane_valid(
            c0_activation_rsp_pe_lane_valid),
        .external_result_valid(c0_result_valid),
        .external_result_ready(c0_result_ready),
        .external_result_position(c0_result_position),
        .external_result_output_base(c0_result_output_base),
        .external_result_tile_tag(c0_result_tile_tag),
        .external_result_pe_mask(c0_result_pe_mask),
        .external_result_acc(c0_result_acc),
        .external_compute_fault(shared_fabric_fault_conv_q),
        .external_compute_interleave(
            (STATIC_SHARED_ARRAY == 0) &&
            (ENABLE_DEDICATED_CONV_REPLAY == 0) &&
            inter_image_attention_loan_enable && conv_prestart_active_q),
        .external_compute_pause(conv_core_pause),
        .external_compute_quiescent(conv_core_quiescent),
        .external_compute_checkpoint(conv_core_checkpoint),
        .external_compute_loan_demand(conv_core_loan_demand),
        .external_endpoint_fault(conv_endpoint_fault),
        .result_valid(), .result_op(), .result_position(),
        .result_output_base(), .result_pe_mask(), .result_value_q6(),
        .result_spike_q0(),
        .final_read_req_valid(conv_final_req_valid),
        .final_read_req_ready(conv_final_req_ready),
        .final_read_req_addr({3'd0, conv_final_req_addr12}),
        .final_read_rsp_valid(conv_final_rsp_valid),
        .final_read_rsp_ready(conv_final_rsp_ready),
        .final_read_rsp_addr(conv_final_rsp_addr15),
        .final_read_rsp_data(conv_final_rsp_data),
        .final_output_available(conv_final_available),
        .final_output_records(conv_final_records),
        .final_output_early_ready(conv_final_early_ready),
        .final_output_commit_certificate_valid(
            conv_final_commit_certificate_valid),
        .final_output_committed_positions(
            conv_final_committed_positions),
        .final_output_commit_valid(conv_final_commit_valid),
        .final_output_commit_position(conv_final_commit_position),
        .final_output_commit_tile_tag(conv_final_commit_tile_tag),
        .total_cycles(conv_reported_cycles), .stem_cycles(stem_cycles),
        .p24_core_cycles(conv_replay_cycles), .crop_cycles(crop_cycles),
        .compact_weight_requests(unused_conv_weight_requests),
        .identity_records_loaded(unused_identity_records),
        .spike_records_loaded(unused_spike_records),
        .assembled_records_loaded(unused_assembled_records),
        .activation_ddr_requests(conv_activation_ddr_requests),
        .p94_builds_started(p94_builds_started),
        .p94_ordinary_generations(p94_ordinary_generations),
        .p94_g4_generations(p94_g4_generations),
        .p94_ordinary_w2_payload_commits(
            p94_ordinary_w2_payload_commits),
        .p94_g4_w2_payload_commits(p94_g4_w2_payload_commits),
        .p94_w2_payload_accepts(p94_w2_payload_accepts),
        .p94_w2_payload_rejects(p94_w2_payload_rejects),
        .p94_support_physical_commits(p94_support_physical_commits),
        .p94_builds_completed(p94_builds_completed),
        .p94_payload_seals(p94_payload_seals),
        .p94_support_seals(p94_support_seals),
        .p94_publications(p94_publications),
        .p94_publish_rejects(p94_publish_rejects),
        .p94_active_payload_switches(p94_active_payload_switches),
        .p94_active_support_switches(p94_active_support_switches),
        .p94_masks_emitted(p94_masks_emitted),
        .p94_exact_masks(p94_exact_masks),
        .p94_dense_fallback_masks(p94_dense_fallback_masks),
        .p94_dropped_w2_commits(p94_dropped_w2_commits),
        .p94_poisoned_builds(p94_poisoned_builds),
        .p94_failopen_transitions(p94_failopen_transitions),
        .p94_session_disable_events(p94_session_disable_events),
        .p94_policy_dense_bypasses(p94_policy_dense_bypasses),
        .p94_policy_ineligible_starts(p94_policy_ineligible_starts),
        .p94_exact_tag_match_masks(p94_exact_tag_match_masks),
        .p94_tag_mismatch_exact_masks(p94_tag_mismatch_exact_masks),
        .p94_exact_skips_tag_exact(p94_exact_skips_tag_exact),
        .p94_recovered_skips(p94_recovered_skips),
        .p94_recovered_skips_tag_exact(p94_recovered_skips_tag_exact),
        .p94_fallback_skips(p94_fallback_skips),
        .p94_expected_count_faults(p94_expected_count_faults),
        .p94_atomic_publish_mismatches(p94_atomic_publish_mismatches),
        .p94_query_before_publish_faults(p94_query_before_publish_faults)
    );

    v5_p24_stage2_to_stage3_repacker #(
        .ENABLE_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED)
    ) u_handoff (
        .clk(clk), .rst_n(rst_n), .clear(clear_commit_conv_q),
        .start_valid(handoff_start_valid),
        .start_ready(handoff_start_ready),
        .frame_read_req_valid(conv_final_req_valid),
        .frame_read_req_ready(conv_final_req_ready),
        .frame_read_req_addr(conv_final_req_addr12),
        .frame_read_rsp_valid(conv_final_rsp_valid),
        .frame_read_rsp_ready(conv_final_rsp_ready),
        .frame_read_rsp_addr(conv_final_rsp_addr15[11:0]),
        .frame_read_rsp_data(conv_final_rsp_data),
        .frame_commit_certificate_valid(
            conv_final_commit_certificate_valid),
        .frame_committed_positions(
            conv_final_committed_positions[9:0]),
        .stage3_preload_valid(stage3_preload_valid),
        .stage3_preload_ready(stage3_preload_ready),
        .stage3_preload_addr(stage3_preload_addr),
        .stage3_preload_data(stage3_preload_data),
        .stage3_preload_last(stage3_preload_last),
        .busy(handoff_busy), .done(handoff_done), .fault(handoff_fault),
        .total_cycles(repacker_cycles),
        .frame_read_requests(repacker_read_requests),
        .frame_read_responses(repacker_read_responses),
        .stage3_preload_records(repacker_output_records),
        .lifetime_resident_active(repacker_lifetime_resident_active),
        .producer_wait_cycles(repacker_producer_wait_cycles),
        .lifetime_resident_starts(repacker_lifetime_resident_starts),
        .strict_fallback_starts(repacker_strict_fallback_starts)
    );

    v5_p24_transformer_snn_core #(
        .ENABLE_R7_COARSE_CLOCK_GATING(((ENABLE_R7_COARSE_CLOCK_GATING == 1) || (ENABLE_R7_COARSE_CLOCK_GATING == 2)) ? 1 : 0),
        .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
        .ENABLE_RESULT_LOOKAHEAD(ENABLE_TF_RESULT_LOOKAHEAD),
        .ENABLE_TF_PRIVATE_LINEAR(ENABLE_TF_PRIVATE_LINEAR),
        .TF_PRIVATE_SPATIAL_LANES(TF_PRIVATE_SPATIAL_LANES),
        .ATTENTION_LANES(ATTENTION_LANES),
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23 && !ENABLE_DEDICATED_TF_DIRECT_ONLY),
        .PE_COUNT(24), .LAST_PROGRAM_INDEX(83),
        .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS),
        .USE_EXTERNAL_COMPUTE(SHARE_COMPUTE_FABRIC),
        .ENABLE_JOINT_SUPPORT_SKIP(
            TRANSFORMER_ENABLE_JOINT_SUPPORT_SKIP),
        .ENABLE_CONTEXT_TILE_FUSION(
            TRANSFORMER_ENABLE_CONTEXT_TILE_FUSION),
        .ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS(
            TRANSFORMER_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS),
        .ENABLE_QCTX_SLOT_RECYCLE_COISSUE(
            TRANSFORMER_ENABLE_QCTX_SLOT_RECYCLE_COISSUE),
        .ENABLE_TF_MASK_PREFETCH(1),
        .ENABLE_G2_EXACT_EVENT_SUPPORT(
            ENABLE_G2_EXACT_EVENT_SUPPORT),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH(
            TRANSFORMER_ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH),
        // clear_fire is the registered, handshake-qualified pulse generated
        // by this fullchain's outer clear transaction.
        .CLEAR_INPUT_PREQUALIFIED(1)
    ) u_transformer_core (
        .clk(clk), .rst_n(rst_n), .clear(clear_commit_tf_q),
        .winograd_layer_enable(winograd_layer_enable[5]),
        .tf_support_full_positions(tf_support_full_positions),
        .clear_ready(transformer_clear_ready),
        .start_valid(transformer_core_start_valid),
        .start_ready(transformer_core_start_ready),
        .runtime_first_program_index(command_first_program_q),
        .runtime_last_program_index(command_last_program_q),
        .runtime_context_slot(command_context_q),
        .runtime_expect_result(command_expect_result_q),
        .runtime_p3_external_source(runtime_p3_source_selected),
        .runtime_resident_consumer_count(
            runtime_resident_consumer_count),
        .runtime_generation(command_generation_q),
        .predecoded_cmd_valid(1'b1),
        .predecoded_start_legal(command_tf_start_legal_q),
        .predecoded_mode_front(command_tf_mode_front_q),
        .predecoded_mode_p4_ext(command_tf_mode_p4_ext_q),
        .predecoded_mode_p4_ext_pair(command_tf_mode_p4_ext_pair_q),
        .predecoded_mode_ge5(command_tf_mode_ge5_q),
        .restore_start_valid(restore_start_valid),
        .restore_start_ready(restore_start_ready),
        .restore_context_slot(command_context_q),
        .restore_generation(command_generation_q),
        .restore_busy(restore_busy),
        .restore_done(restore_done),
        .restore_fault(restore_fault),
        .weight_payload_base(transformer_weight_payload_base),
        .bias_payload_base(transformer_bias_payload_base),
        .stage3_preload_valid(stage3_preload_valid),
        .stage3_preload_ready(stage3_preload_ready),
        .stage3_preload_addr(stage3_preload_addr),
        .stage3_preload_data(stage3_preload_data),
        .stage3_preload_last(stage3_preload_last),
        .stage3_preload_done(stage3_preload_done),
        .stage3_frame_ready(stage3_frame_ready),
        .external_compute_stage_begin_valid(c1_stage_begin_valid),
        .external_compute_stage_begin_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_begin_ready),
        .external_compute_stage_begin_group_count(
            c1_stage_begin_group_count),
        .external_compute_stage_begin_output_count(
            c1_stage_begin_output_count),
        .external_compute_stage_begin_tile_tag(c1_stage_begin_tile_tag),
        .external_compute_stage_weight_valid(c1_stage_weight_valid),
        .external_compute_stage_weight_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_weight_ready),
        .external_compute_stage_weight_data(c1_stage_weight_data),
        .external_compute_stage_weight_last(c1_stage_weight_last),
        .external_compute_stage_bias_valid(c1_stage_bias_valid),
        .external_compute_stage_bias_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_bias_ready),
        .external_compute_stage_bias_data(c1_stage_bias_data),
        .external_compute_stage_bias_last(c1_stage_bias_last),
        .external_compute_stage_done((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_done),
        .external_compute_stage_active((STATIC_SHARED_ARRAY != 0) ? '0 : c1_stage_active),
        .external_compute_staged_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_staged_ready),
        .external_compute_activate_valid(c1_activate_valid),
        .external_compute_activate_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activate_ready),
        .external_compute_copy_active((STATIC_SHARED_ARRAY != 0) ? '0 : c1_copy_active),
        .external_compute_copy_done((STATIC_SHARED_ARRAY != 0) ? '0 : c1_copy_done),
        .external_compute_start_valid(c1_operator_start_valid),
        .external_compute_start_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_operator_start_ready),
        .external_compute_cfg_position_count(c1_cfg_position_count),
        .external_compute_cfg_group_count(c1_cfg_group_count),
        .external_compute_cfg_depthwise(c1_cfg_depthwise),
        .external_compute_cfg_dual_position(c1_cfg_dual_position),
        .external_compute_cfg_winograd_f23(c1_cfg_winograd_f23),
        .external_compute_cfg_output_base(c1_cfg_output_base),
        .external_compute_cfg_tile_tag(c1_cfg_tile_tag),
        .external_compute_group_mask_valid(c1_group_mask_valid),
        .external_compute_group_mask_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_group_mask_ready),
        .external_compute_group_mask_position(c1_group_mask_position),
        .external_compute_group_mask_bits(c1_group_mask_bits),
        .external_compute_busy((STATIC_SHARED_ARRAY != 0) ? '0 : c1_operator_busy),
        .external_compute_done((STATIC_SHARED_ARRAY != 0) ? '0 : c1_operator_done),
        .external_compute_fault(shared_fabric_fault_transformer_q),
        .external_compute_activation_req_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_req_valid),
        .external_compute_activation_req_ready(c1_activation_req_ready),
        .external_compute_activation_req_position((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_req_position),
        .external_compute_activation_req_group((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_req_group),
        .external_compute_activation_rsp_valid(c1_activation_rsp_valid),
        .external_compute_activation_rsp_ready((STATIC_SHARED_ARRAY != 0) ? '0 : c1_activation_rsp_ready),
        .external_compute_activation_rsp_position(
            c1_activation_rsp_position),
        .external_compute_activation_rsp_group(c1_activation_rsp_group),
        .external_compute_activation_rsp_spike(c1_activation_rsp_spike),
        .external_compute_activation_rsp_winograd_spike(c1_activation_rsp_winograd_spike),
        .external_compute_activation_rsp_winograd_component(c1_activation_rsp_winograd_component),
        .external_compute_activation_rsp_lane_valid(
            c1_activation_rsp_lane_valid),
        .external_compute_activation_rsp_dw_spike(
            c1_activation_rsp_dw_spike),
        .external_compute_activation_rsp_pe_lane_valid(
            c1_activation_rsp_pe_lane_valid),
        .external_compute_result_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_valid),
        .external_compute_result_follow_valid((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_follow_valid),
        .external_compute_result_ready(c1_result_ready),
        .external_compute_result_position((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_position),
        .external_compute_result_output_base((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_output_base),
        .external_compute_result_tile_tag((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_tile_tag),
        .external_compute_result_pe_mask((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_pe_mask),
        .external_compute_result_acc((STATIC_SHARED_ARRAY != 0) ? '0 : c1_result_acc),
        .compute_quiescent(transformer_core_quiescent),
        .private_linear_active(transformer_private_linear_active),
        .external_endpoint_fault(transformer_endpoint_fault),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
        .m_axi_rready(m_axi_rready),
        .logit_valid(), .logit_ready(1'b1), .logit_index(),
        .logit_q6(), .top1_valid(transformer_top1_valid),
        .top1_index(transformer_top1_index),
        .top1_logit_q6(transformer_top1_logit),
        .top5_valid(top5_valid), .top5_ready(top5_ready),
        .top5_indices(top5_indices), .top5_logits(top5_logits),
        .busy(transformer_busy), .done(transformer_core_done),
        .fault(transformer_core_fault), .state(), .descriptor_retired(),
        .current_program_index(transformer_current_program_index),
        .current_op_class(transformer_current_op_class),
        .retired_descriptors(transformer_retired_descriptors),
        .weighted_descriptors(),
        .attention_descriptors(), .weighted_tiles(),
        .activation_active_valid(), .activation_active_epoch(),
        .activation_write_epoch(),
        .total_cycles(transformer_reported_cycles),
        .current_weighted_layer_cycles(), .current_attention_cycles(),
        .current_operand_load_cycles(), .stage3_provider_cycles(),
        .compact_axi_read_commands(), .compact_axi_read_beats(),
        .qkv_batches(), .attention_batches(), .activation_swaps(),
        .activation_demand_ddr_requests(
            transformer_activation_ddr_requests),
        .legacy_or_demand_ddr_requests(
            transformer_legacy_ddr_requests),
        .stage3_provider_requests(), .stage3_provider_responses(),
        .stage3_provider_physical_reads(), .stage3_provider_padding()
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic clear_accept_prev_q;
    initial begin
        if ((TF_PRIVATE_SPATIAL_LANES < 1) || (TF_PRIVATE_SPATIAL_LANES > 4) ||
            (CONV_NATIVE_PRODUCT_PE_COUNT < -1) || (CONV_NATIVE_PRODUCT_PE_COUNT > 6) ||
            ((CONV_NATIVE_PRODUCT_PE_COUNT >= 0) && !ENABLE_DEDICATED_CONV_REPLAY))
            $fatal(1,"UNSUPPORTED_ZCU_PARALLEL_PRODUCT_CONFIGURATION");
        if ((ENABLE_FULL_NATIVE_CONV_PRODUCT != 0) &&
            (ENABLE_FULL_NATIVE_CONV_PRODUCT != 1))
            $fatal(1,"FULL_NATIVE_CONV_PRODUCT_BOOLEAN");
        if (((ENABLE_DEDICATED_TF_DIRECT_ONLY != 0) &&
             (ENABLE_DEDICATED_TF_DIRECT_ONLY != 1)) ||
            ((ENABLE_DEDICATED_TF_DIRECT_ONLY != 0) &&
             (ENABLE_DEDICATED_CONV_REPLAY == 0)))
            $fatal(1,"DEDICATED_TF_DIRECT_ONLY_REQUIRES_DEDICATED_FABRIC");
        if ((ENABLE_DEDICATED_CONV_REPLAY != 0) &&
            ((ENABLE_DEDICATED_CONV_REPLAY != 1) ||
             (SHARE_COMPUTE_FABRIC != 1) || (ENABLE_OP05_P24P8_E32 != 0)))
            $fatal(1,"DEDICATED_CONV_REPLAY_PARAMETER_CONTRACT");
        if ((SHARE_COMPUTE_FABRIC != 0) &&
            (SHARE_COMPUTE_FABRIC != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_SHARE_COMPUTE_PARAMETER");
        if ((USE_SIGNED12_IDENTITY != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_SIGNED12_PARAMETER");
        if ((CONV_DW_TAPS_PER_PE != 2) &&
            (CONV_DW_TAPS_PER_PE != 4) &&
            (CONV_DW_TAPS_PER_PE != 8) && (CONV_DW_TAPS_PER_PE != 16) && (CONV_DW_TAPS_PER_PE != 25))
            $fatal(1, "V5_DUAL_FULLCHAIN_DW_TAPS_PARAMETER");
        if ((CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 2) &&
            (CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 4))
            $fatal(1, "V5_DUAL_FULLCHAIN_RESULT_JOIN_DEPTH_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_PHASE_MORPH_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_RSHR_RECEPTIVE_FIELD_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_PHASE_MORPH_STEM == 0))
            $fatal(1, "V5_DUAL_FULLCHAIN_RSHR_REQUIRES_PHASE_MORPH");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_ROW_STREAMING_PARAMETER");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            ((ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION == 0)))
            $fatal(1, "V5_DUAL_FULLCHAIN_ROW_STREAMING_REQUIRES_PHASE_RSHR");
        if ((STEM_TAPS_PER_CYCLE != 1) &&
            (STEM_TAPS_PER_CYCLE != 4))
            $fatal(1, "V5_DUAL_FULLCHAIN_STEM_TAPS_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_PHASE_REQUIRES_SIGNED12");
        if ((TRANSFORMER_ENABLE_JOINT_SUPPORT_SKIP != 0) &&
            (TRANSFORMER_ENABLE_JOINT_SUPPORT_SKIP != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_JOINT_SUPPORT_PARAMETER");
        if ((TRANSFORMER_ENABLE_CONTEXT_TILE_FUSION != 0) &&
            (TRANSFORMER_ENABLE_CONTEXT_TILE_FUSION != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_CONTEXT_TILE_PARAMETER");
        if ((TRANSFORMER_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
            (TRANSFORMER_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_KTV_FIRST_ISSUE_PARAMETER");
        if ((TRANSFORMER_ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) &&
            (TRANSFORMER_ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_QCTX_RECYCLE_PARAMETER");
        if ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_G2_EXACT_SUPPORT_PARAMETER");
        if ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
            (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_G3_LIFETIME_PARAMETER");
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_G4_VERSIONED_PARAMETER");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_G2_G4_COVERSION_PARAMETER");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (ENABLE_OP05_P24P8_E32 != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_OP05_P24P8_PARAMETER");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (SHARE_COMPUTE_FABRIC == 0))
            $fatal(1, "V5_DUAL_FULLCHAIN_OP05_REQUIRES_SHARED_COMPUTE");
        if ((TRANSFORMER_ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
            (TRANSFORMER_ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 1))
            $fatal(1, "V5_DUAL_FULLCHAIN_G3_COLAUNCH_PARAMETER");
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            clear_accept_prev_q <= 1'b0;
        end else begin
            if ((STATIC_SHARED_ARRAY != 0) && (c1_grant || c1_operator_busy || c1_stage_active))
                $fatal(1, "STATIC_C1_ACTIVE_VIOLATION");
            if (clear_commit_q !== clear_accept_prev_q)
                $fatal(1, "V5_DUAL_FULLCHAIN_CLEAR_COMMIT_DELAY");
            clear_accept_prev_q <= clear_accept;
        end
        if (rst_n && clear_seen_q && clear_accept)
            $fatal(1, "V5_DUAL_FULLCHAIN_REPEATED_CLEAR_ACCEPT");
        if (rst_n && clear_commit_q && !clear_seen_q)
            $fatal(1, "V5_DUAL_FULLCHAIN_CLEAR_COMMIT_WITHOUT_ACCEPT");
        if (rst_n && clear_commit_q && clear_ready_q)
            $fatal(1, "V5_DUAL_FULLCHAIN_CLEAR_READY_DURING_COMMIT");
        if (rst_n && clear_commit_q && start_ready)
            $fatal(1, "V5_DUAL_FULLCHAIN_START_READY_DURING_CLEAR_COMMIT");
        if (rst_n && !clear_fire) begin
            if (handoff_start_valid && handoff_start_ready &&
                (!(conv_final_available ||
                   ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
                    conv_final_early_ready &&
                    conv_final_commit_certificate_valid &&
                    (conv_final_committed_positions != 0))) ||
                 (conv_final_records != 15'd2352)))
                $fatal(1, "V5_DUAL_CORE_HANDOFF_WITHOUT_STAGE2_FRAME");
            if (transformer_start_valid && transformer_start_ready &&
                (command_kind_q == COMMAND_KIND_FRONT) &&
                (!stage3_frame_ready || (repacker_output_records != 1568)))
                $fatal(1, "V5_DUAL_CORE_TRANSFORMER_WITHOUT_PRELOAD");
            if (busy && ((conv_activation_ddr_requests != 0) ||
                         (transformer_activation_ddr_requests != 0)))
                $fatal(1, "V5_DUAL_CORE_ACTIVATION_DDR_REQUEST");
        end
    end
    // synthesis translate_on
`endif
endmodule

// Small, separately testable admission gate for coarse whole-P24 lending.
// Demand starts a loan epoch; it does not terminate one.  Termination remains
// tied to the end of the Transformer Attention opportunity so ownership stays
// stable after Conv consumes the parked request and demand naturally falls.
module v5_p24_attention_loan_demand_gate (
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic raw_opportunity,
    input  logic conv_demand,
    output logic loan_window,
    output logic demand_armed
);
    logic demand_arm_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || !raw_opportunity)
            demand_arm_q <= 1'b0;
        else if (conv_demand)
            demand_arm_q <= 1'b1;
    end

    // The direct demand term opens the window on the first registered demand
    // cycle; demand_arm_q then preserves it without an extra bubble.
    assign loan_window = rst_n && !clear && raw_opportunity &&
                         (demand_arm_q || conv_demand);
    assign demand_armed = rst_n && !clear && raw_opportunity && demand_arm_q;

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    property p_attention_loan_demand_arms_epoch;
        @(posedge clk) disable iff (!rst_n || clear)
        // Check the captured epoch bit. The public output is intentionally
        // masked when the opportunity closes on this next sample.
        raw_opportunity && conv_demand |=> demand_arm_q;
    endproperty
    property p_attention_loan_arm_sticks_during_opportunity;
        @(posedge clk) disable iff (!rst_n || clear)
        demand_armed && raw_opportunity
            |=> !raw_opportunity || demand_armed;
    endproperty
    property p_attention_loan_opportunity_end_clears_arm;
        @(posedge clk) disable iff (!rst_n || clear)
        !raw_opportunity |=> !demand_armed;
    endproperty
    property p_attention_loan_needs_first_demand;
        @(posedge clk) disable iff (!rst_n || clear)
        raw_opportunity && !demand_armed && !conv_demand
            |-> !loan_window;
    endproperty

    assert property (p_attention_loan_demand_arms_epoch)
        else $fatal(1, "P24_ATTENTION_LOAN_DEMAND_DID_NOT_ARM");
    assert property (p_attention_loan_arm_sticks_during_opportunity)
        else $fatal(1, "P24_ATTENTION_LOAN_ARM_DROPPED_EARLY");
    assert property (p_attention_loan_opportunity_end_clears_arm)
        else $fatal(1, "P24_ATTENTION_LOAN_ARM_OUTLIVED_OPPORTUNITY");
    assert property (p_attention_loan_needs_first_demand)
        else $fatal(1, "P24_ATTENTION_LOAN_ENTERED_WITHOUT_DEMAND");

    always_ff @(posedge clk) begin
        if (rst_n && !clear) begin
            if (loan_window && !raw_opportunity)
                $fatal(1, "P24_ATTENTION_LOAN_WITHOUT_OPPORTUNITY");
            if (demand_armed && !raw_opportunity)
                $fatal(1, "P24_ATTENTION_LOAN_ARM_OUTSIDE_OPPORTUNITY");
        end
    end
    // synthesis translate_on
`endif
endmodule

// Diagnostic-only sampled observer. Word 0 counts precisely the sampled tick
// edges; words 1..7 partition those edges. Words 8..9 overlap the idle buckets.
// The single sample register wall adds one clock of visibility latency, not
// a cycle to inference. COUNT_W is reduced only in the bounded overflow test.
module v8_campaign_owner_diag #(
    parameter integer COUNT_W = 32
)(
    input wire clk, rst_n,
    input wire sample_begin, sample_tick, sample_finish, sample_abort,
    input wire [7:0] owner_flags,
    output wire [10*COUNT_W-1:0] words,
    output logic ready, overflow, invalid
);
    logic begin_q, tick_q, finish_q, abort_q, active_q;
    logic [7:0] flags_q;
    logic [COUNT_W-1:0] counters [0:9];
    logic [9:0] increments;
    logic bad_owner;
    integer bucket;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            begin_q <= 1'b0; tick_q <= 1'b0;
            finish_q <= 1'b0; abort_q <= 1'b0; flags_q <= '0;
        end else begin
            begin_q <= sample_begin; tick_q <= sample_tick;
            finish_q <= sample_finish; abort_q <= sample_abort;
            flags_q <= owner_flags;
        end
    end
    always_comb begin
        bucket = 7;
        if (flags_q[2]) bucket = 1;
        else if (flags_q[3]) bucket = 2;
        else if (flags_q[0]) bucket = flags_q[4] ? 3 : 5;
        else if (flags_q[1]) bucket = flags_q[5] ? 4 : 6;
        increments = '0;
        increments[0] = tick_q;
        increments[bucket] = tick_q;
        increments[8] = tick_q && flags_q[0] &&
                        !flags_q[2] && flags_q[6];
        increments[9] = tick_q && flags_q[1] &&
                        !flags_q[3] && flags_q[7];
        bad_owner = (flags_q[0] && flags_q[1]) ||
                    (flags_q[2] && !flags_q[0]) ||
                    (flags_q[3] && !flags_q[1]);
    end
    for (genvar g = 0; g < 10; g = g + 1) begin : g_word
        assign words[g*COUNT_W+:COUNT_W] = counters[g];
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            active_q <= 1'b0; ready <= 1'b0;
            overflow <= 1'b0; invalid <= 1'b0;
            for (integer i = 0; i < 10; i = i + 1) counters[i] <= '0;
        end else if (abort_q) begin
            active_q <= 1'b0; ready <= 1'b0; invalid <= 1'b1;
        end else if (begin_q) begin
            active_q <= 1'b1; ready <= 1'b0; overflow <= 1'b0;
            invalid <= tick_q && bad_owner;
            for (integer i = 0; i < 10; i = i + 1)
                counters[i] <= COUNT_W'(increments[i]);
        end else if (active_q) begin
            for (integer i = 0; i < 10; i = i + 1) begin
                if (increments[i]) begin
                    counters[i] <= counters[i] + 1'b1;
                    if (&counters[i]) overflow <= 1'b1;
                end
            end
            if (tick_q && bad_owner) invalid <= 1'b1;
            if (finish_q) begin active_q <= 1'b0; ready <= 1'b1; end
        end
    end
endmodule

// Each completed core command contributes its four already-existing phase
// counts exactly once. These are command envelopes, not physical owner time:
// inter-image prestart/loan work may execute inside a Transformer envelope.
module v8_campaign_command_diag #(
    parameter integer COUNT_W = 32
)(
    input wire clk, rst_n,
    input wire sample_begin, sample_finish, sample_abort,
    input wire command_fire,
    input wire [255:0] command_cycles,
    output wire [5*COUNT_W-1:0] words,
    output logic ready, overflow
);
    logic begin_q, finish_q, abort_q, fire_q, active_q;
    logic [4*COUNT_W-1:0] values_q;
    logic value_overflow_q;
    logic [COUNT_W-1:0] counters [0:4];
    wire [COUNT_W:0] sums [0:3];
    for (genvar g = 0; g < 4; g = g + 1) begin : g_sum
        assign sums[g] = {1'b0, values_q[g*COUNT_W+:COUNT_W]} +
                         {1'b0, counters[g]};
    end
    for (genvar g = 0; g < 5; g = g + 1) begin : g_word
        assign words[g*COUNT_W+:COUNT_W] = counters[g];
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            begin_q <= 1'b0; finish_q <= 1'b0;
            abort_q <= 1'b0; fire_q <= 1'b0; values_q <= '0;
            value_overflow_q <= 1'b0;
        end else begin
            begin_q <= sample_begin; finish_q <= sample_finish;
            abort_q <= sample_abort; fire_q <= command_fire;
            if (command_fire) begin
                for (integer i = 0; i < 4; i = i + 1)
                    values_q[i*COUNT_W+:COUNT_W] <= command_cycles[i*64+:COUNT_W];
                value_overflow_q <=
                    (|command_cycles[0*64+COUNT_W+:64-COUNT_W]) ||
                    (|command_cycles[1*64+COUNT_W+:64-COUNT_W]) ||
                    (|command_cycles[2*64+COUNT_W+:64-COUNT_W]) ||
                    (|command_cycles[3*64+COUNT_W+:64-COUNT_W]);
            end
        end
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            active_q <= 1'b0; ready <= 1'b0; overflow <= 1'b0;
            for (integer i = 0; i < 5; i = i + 1) counters[i] <= '0;
        end else if (abort_q) begin
            active_q <= 1'b0; ready <= 1'b0;
        end else if (begin_q) begin
            active_q <= 1'b1; ready <= 1'b0; overflow <= 1'b0;
            for (integer i = 0; i < 5; i = i + 1) counters[i] <= '0;
        end else if (active_q) begin
            if (fire_q) begin
                for (integer i = 0; i < 4; i = i + 1) begin
                    counters[i] <= sums[i][COUNT_W-1:0];
                    if (sums[i][COUNT_W]) overflow <= 1'b1;
                end
                if (value_overflow_q) overflow <= 1'b1;
                counters[4] <= counters[4] + 1'b1;
                if (&counters[4]) overflow <= 1'b1;
            end
            if (finish_q) begin active_q <= 1'b0; ready <= 1'b1; end
        end
    end
endmodule
