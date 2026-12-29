`timescale 1ns/1ps

// Complete dense-packed Stage1/Stage2 production Conv chain.
//
// RGB image and stem parameters are written once into the resident stem.
// A start command then executes:
//   7 x {stem halo stripe -> local identity/spike preload -> five operators
//        -> unique-row crop}
//   1 x {assembled 112x112x16 preload -> seventeen operators}
// The final 28x28x64 frame remains resident as 2,352 P24 records.  No
// activation path in this module has a DDR port; only compact weight-tile
// requests leave the chain.
module v5_p24_conv_stage12_chain #(
    parameter integer ENABLE_DUAL_POSITION = 0,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    // 2026-09-15: exact sparse high-bit correction and C16 paired components.
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    // Production candidate defaults to four private depthwise taps/issue.
    // Override to two for the frozen baseline ablation.
    // Keep reusable/block-level instantiations compatible with the frozen
    // DW2 regressions.  The production pipeline explicitly selects DW4.
    parameter integer DW_TAPS_PER_PE = 2,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 48,
    parameter integer USE_EXTERNAL_COMPUTE = 0,
    parameter integer ENABLE_PAIRED_CONV_BORROW = 0,
    parameter integer USE_SIGNED12_IDENTITY = 0,
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    // Default-off overlap candidate.  When enabled, Stage1 may consume a
    // prefix whose provider and identity records have both physically
    // committed while Stem continues producing later rows.
    // Early Stem of the next image overlaps the array work of this image. Off in the serial ablation build.
    parameter integer EARLY_STEM = 1,
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 0,
    // Exact RGB K7 Stem issue width.  One preserves the retained production
    // implementation; four selects the independently bit-exact four-bank
    // 4+3 tap-row candidate.
    parameter integer STEM_TAPS_PER_CYCLE = 1,
    parameter integer STEM_NATIVE_INPUT_DSP = 0,
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 0,
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    parameter integer ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 0,
    // Separate raw Stem lease and two resident stripe generations.
    parameter integer ENABLE_PHASE_G4_DUAL_BUFFER = 0,
    parameter integer ENABLE_LOAN_WEIGHT_PREFETCH = 0,
    parameter integer ENABLE_LOCAL_BPC_REPLAY = 0,
    // Exact registered product mapping; no extra arithmetic pipeline stage.
    parameter integer ENABLE_FULL_NATIVE_CONV_PRODUCT = 0,
    // -1 preserves the selected legacy half/full mapping.
    parameter integer CONV_NATIVE_PRODUCT_PE_COUNT = -1,
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    parameter integer RESULT_JOIN_INPUT_FIFO_DEPTH = 2,
    parameter integer MAX_OPS = 32,
    parameter integer MAX_POSITIONS = 12544,
    parameter integer MAX_CHANNELS = 256,
    parameter integer MAX_OUTPUTS = 256,
    parameter integer MAX_GROUPS = (ENABLE_WINOGRAD_F23 ? 128 : 72),
    parameter integer MAX_FRAME_RECORDS = 18816,
    parameter integer MAX_IDENTITY_RECORDS = 6272,
    parameter integer OP_W = 5,
    parameter integer POS_W = 14,
    parameter integer POSITION_COUNT_W = 14,
    parameter integer CHANNEL_W = 9,
    parameter integer OUTPUT_W = 9,
    parameter integer EXTERNAL_OUTPUT_W = 10,
    parameter integer GROUP_ADDR_W = 7,
    parameter integer GROUP_COUNT_W = 8,
    parameter integer RECORD_ADDR_W = 15,
    parameter integer RECORD_COUNT_W = 15,
    parameter integer OUTPUT_COUNT_W = 5,
    parameter integer TILE_TAG_W = 16,
    parameter bit USE_DEDICATED_ID_CLEAR = 1'b0,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter bit ENABLE_R7_POSTPROCESS_HOLD = 1'b0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  tri0  clear_id_dedicated,
    input  tri0  clear_join_dedicated,
    input  tri0  clear_prov_dedicated,
    input  tri0  clear_prov_ready_dedicated,
    input  tri0  clear_frame_dedicated,

    // Campaign-stable diagnostic bits for normal ops5/10/11/15/16.
    input  tri1 [4:0] winograd_layer_enable,
    input  tri0 [2:0] wino_abl_ctrl,

    // Resident RGB image and stem parameter preload.  Transfers are accepted
    // only while the inference sequencer and stem are idle.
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

    input  logic start_valid,
    output logic start_ready,
    output logic busy,
    output logic done,
    output logic fault,
    output logic [5:0] chain_state,
    output logic [2:0] active_stripe,
    // Once the phase-morph Stem has retired its final serializer beat, the
    // resident RGB input is no longer read by this child.  Keep this level
    // asserted until the next child start so a following image may refill the
    // single RGB bank while the current child continues through Stage1/2.
    output logic stem_input_released,

    // Compact payload service.  service_request_op is the immutable payload
    // operator ID: 17..21 for every Stage1_1 stripe and 0..16 afterward.
    output logic service_request_valid,
    input  logic service_request_ready,
    output logic [OP_W-1:0] service_request_op,
    output logic [4:0] service_request_tile,
    output logic [OUTPUT_W-1:0] service_request_output_base,
    output logic [OUTPUT_COUNT_W-1:0] service_request_output_count,
    output logic [GROUP_COUNT_W-1:0] service_request_group_count,
    output logic [TILE_TAG_W-1:0] service_request_tag,
    input  logic weight_data_valid,
    output logic weight_data_ready,
    input  logic [63:0] weight_data,
    input  logic weight_data_last,
    input  logic bias_data_valid,
    output logic bias_data_ready,
    input  logic [63:0] bias_data,
    input  logic bias_data_last,

    // Optional client-0 endpoint for the unique phase-shared compute fabric.
    // In the default internal mode these outputs stay inactive and all inputs
    // are ignored, preserving the frozen Stage1/Stage2 integration ABI.
    output logic external_stage_begin_valid,
    input  logic external_stage_begin_ready,
    output logic [GROUP_COUNT_W-1:0]
        external_stage_begin_group_count,
    output logic [OUTPUT_COUNT_W-1:0]
        external_stage_begin_output_count,
    output logic [TILE_TAG_W-1:0] external_stage_begin_tile_tag,
    output logic external_stage_weight_valid,
    input  logic external_stage_weight_ready,
    output logic [63:0] external_stage_weight_data,
    output logic external_stage_weight_last,
    output logic external_stage_bias_valid,
    input  logic external_stage_bias_ready,
    output logic [63:0] external_stage_bias_data,
    output logic external_stage_bias_last,
    input  logic external_stage_done,
    input  logic external_stage_active,
    input  logic external_staged_ready,
    output logic external_activate_valid,
    input  logic external_activate_ready,
    input  logic external_copy_active,
    input  logic external_copy_done,

    output logic external_operator_start_valid,
    input  logic external_operator_start_ready,
    output logic [POSITION_COUNT_W-1:0]
        external_operator_cfg_position_count,
    output logic [GROUP_COUNT_W-1:0]
        external_operator_cfg_group_count,
    output logic external_operator_cfg_depthwise,
    output logic external_operator_cfg_dual_position,
    output logic external_operator_cfg_winograd_f23,
    output logic external_operator_cfg_activation_zero_group_skip,
    output logic [EXTERNAL_OUTPUT_W-1:0]
        external_operator_cfg_output_base,
    output logic [TILE_TAG_W-1:0] external_operator_cfg_tile_tag,
    input  logic external_operator_busy,
    input  logic external_operator_done,
    input  logic [63:0] external_operator_joined_groups,

    output logic external_group_mask_valid,
    input  logic external_group_mask_ready,
    output logic [POS_W-1:0] external_group_mask_position,
    output logic [MAX_GROUPS-1:0] external_group_mask_bits,

    input  logic external_activation_req_valid,
    output logic external_activation_req_ready,
    input  logic [POS_W-1:0] external_activation_req_position,
    input  logic [GROUP_ADDR_W-1:0] external_activation_req_group,
    output logic external_activation_rsp_valid,
    input  logic external_activation_rsp_ready,
    output logic [POS_W-1:0] external_activation_rsp_position,
    output logic [GROUP_ADDR_W-1:0] external_activation_rsp_group,
    output logic [LANES*3-1:0] external_activation_rsp_spike,
    output logic [LANES*6-1:0] external_activation_rsp_winograd_spike,
    output logic [4:0] external_activation_rsp_winograd_component,
    output logic [LANES-1:0] external_activation_rsp_lane_valid,
    output logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        external_activation_rsp_dw_spike,
    output logic [PE_COUNT*LANES-1:0]
        external_activation_rsp_pe_lane_valid,

    input  logic external_result_valid,
    output logic external_result_ready,
    input  logic [POS_W-1:0] external_result_position,
    input  logic [EXTERNAL_OUTPUT_W-1:0]
        external_result_output_base,
    input  logic [TILE_TAG_W-1:0] external_result_tile_tag,
    input  logic [PE_COUNT-1:0] external_result_pe_mask,
    input  logic [PE_COUNT*BW_ACC-1:0] external_result_acc,
    input  logic external_compute_fault,
    input  tri0 external_compute_interleave,
    input  tri0 external_compute_pause,
    output logic external_compute_quiescent,
    output logic external_compute_checkpoint,
    output logic external_compute_loan_demand,
    output logic external_endpoint_fault,

    // Non-backpressured batch trace.  Production may leave it unconnected.
    output logic result_valid,
    output logic [OP_W-1:0] result_op,
    output logic [POS_W-1:0] result_position,
    output logic [OUTPUT_W-1:0] result_output_base,
    output logic [PE_COUNT-1:0] result_pe_mask,
    output logic [PE_COUNT*32-1:0] result_value_q6,
    output logic [PE_COUNT*3-1:0] result_spike_q0,

    // Resident Stage2 output readback for the Stage2->Stage3 repacker.
    input  logic final_read_req_valid,
    output logic final_read_req_ready,
    input  logic [RECORD_ADDR_W-1:0] final_read_req_addr,
    output logic final_read_rsp_valid,
    input  logic final_read_rsp_ready,
    output logic [RECORD_ADDR_W-1:0] final_read_rsp_addr,
    output logic [PE_COUNT*3-1:0] final_read_rsp_data,
    output logic final_output_available,
    output logic [RECORD_COUNT_W-1:0] final_output_records,
    output logic final_output_early_ready,
    output logic final_output_commit_certificate_valid,
    output logic [POSITION_COUNT_W-1:0]
        final_output_committed_positions,
    output logic final_output_commit_valid,
    output logic [POS_W-1:0] final_output_commit_position,
    output logic [TILE_TAG_W-1:0] final_output_commit_tile_tag,

    output logic [63:0] total_cycles,
    output logic [63:0] stem_cycles,
    output logic [63:0] p24_core_cycles,
    output logic [63:0] crop_cycles,
    output logic [63:0] compact_weight_requests,
    output logic [63:0] identity_records_loaded,
    output logic [63:0] spike_records_loaded,
    output logic [63:0] assembled_records_loaded,
    output logic [63:0] activation_ddr_requests,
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
    output logic [63:0] p94_query_before_publish_faults
);
    logic supervisor_core_clear_raw;
    // The supervisor emits a one-cycle clear epoch between stripes and before
    // the normal Stage1/2 pass.  Give each physical consumer an independent
    // registered root so the supervisor state decode cannot cross the whole
    // Conv core and shared replay fabric in one 200 MHz cycle.
    (* shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 32 *)
    logic start_cmd_clear_q;
    (* shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 32 *)
    logic descriptor_clear_q;
    (* shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 32 *)
    logic weight_remap_clear_q;
    (* shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 16 *)
    logic p24_core_clear_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic p24_core_id_clear_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic p24_core_join_clear_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic p24_core_prov_clear_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic p24_core_prov_ready_clear_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic p24_core_frame_clear_q;
    (* shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 32 *)
    logic crop_clear_q;
    logic start_cmd_clear;
    logic descriptor_clear;
    logic weight_remap_clear;
    logic p24_core_clear;
    logic p24_core_id_clear;
    logic p24_core_join_clear;
    logic p24_core_prov_clear;
    logic p24_core_prov_ready_clear;
    logic p24_core_frame_clear;
    logic crop_clear;
    logic execution_stripe_mode;
    logic assembly_frame_clear;
    logic assembly_frame_complete;
    logic [13:0] assembly_stored_entries;

    logic [6:0] schedule_stem_row_start;
    logic [5:0] schedule_tile_row_count;
    logic [5:0] schedule_crop_row_start;
    logic [6:0] schedule_global_row_start;
    logic [5:0] schedule_output_row_count;
    logic [5:0] schedule_support_r2_row_start;
    logic [5:0] schedule_support_r2_row_count;
    logic [5:0] schedule_support_r1_row_start;
    logic [5:0] schedule_support_r1_row_count;
    // V10: whole 2x2 tile rows for Winograd conv1. The first stripe grows downwards, the last one upwards.
    wire tile_r1_round = (ENABLE_WINOGRAD_F23 != 0) && (&winograd_layer_enable) && schedule_support_r1_row_count[0];
    wire [5:0] tile_r1_row_start = schedule_support_r1_row_start - 6'(tile_r1_round && (schedule_support_r1_row_start != 0));
    wire [5:0] tile_r1_row_count = schedule_support_r1_row_count + 6'(tile_r1_round);

    // Keep the supervisor's native idle certificate separate from the public
    // start handshake.  Resident tuple cuts must be able to drain while their
    // pending state deliberately masks public start_ready.
    logic supervisor_start_ready_raw;
    logic supervisor_start_valid_gated;
    logic resident_write_ready;
    logic stem_image_resident_write_ready;
    logic resident_start_permit;
    logic stem_start;
    logic stem_busy;
    logic stem_done_raw;
    logic stem_done_q;
    logic stem_done;
    // Complete one-entry tuple cuts between the DDR preloader and both Stem
    // implementations.  After the one-cycle fill, simultaneous drain/replace
    // preserves sustained II=1.  Valid is reset-bearing architectural state;
    // image/bias payload has no reset and is reachable only through valid.
    (* shreg_extract = "no" *) logic stem_image_cut_valid_q;
    (* shreg_extract = "no" *) logic [15:0] stem_image_cut_addr_q;
    (* shreg_extract = "no", max_fanout = 8 *)
    logic [29:0] stem_image_cut_data_q;
    logic stem_image_cut_push;
    logic stem_image_cut_pop;

    (* shreg_extract = "no" *) logic stem_weight_cut_valid_q;
    (* shreg_extract = "no" *) logic [9:0] stem_weight_cut_addr_q;
    // The complete tuple cut is also the physical source for all 64 Tap4
    // weight banks.  Bound each synthesized data replica to one local bank
    // family; this is a same-edge register replication only and does not add
    // another preload stage or change the valid/address alignment.
    (* shreg_extract = "no", max_fanout = 8 *)
    logic [29:0] stem_weight_cut_data_q;
    logic stem_weight_cut_push;
    logic stem_weight_cut_pop;

    (* shreg_extract = "no" *) logic stem_bias_cut_valid_q;
    (* shreg_extract = "no" *) logic [3:0] stem_bias_cut_addr_q;
    (* shreg_extract = "no", max_fanout = 8 *)
    logic signed [47:0] stem_bias_cut_data_q;
    logic stem_bias_cut_push;
    logic stem_bias_cut_pop;
    logic stem_result_valid_raw;
    logic [13:0] stem_result_pos_raw;
    logic [3:0] stem_result_out_raw;
    logic signed [31:0] stem_result_value_q6_raw;
    logic [2:0] stem_result_spike_q0;
    logic stem_output_wr_valid_raw;
    logic [13:0] stem_output_wr_addr_raw;
    logic [95:0] stem_output_wr_data_raw;

    // 2-stage clk-domain midpoint + replica slices isolating u_stem (stem_clk BUFGCE)
    // from u_stem_phase_packer and u_stem_stripe across the die.
    (* shreg_extract = "no" *)
    logic stem_mid_done_q, stem_mid_q6_valid_q, stem_mid_spike_valid_q;
    (* shreg_extract = "no" *)
    logic [13:0] stem_mid_q6_pos_q, stem_mid_spike_addr_q;
    (* shreg_extract = "no" *)
    logic [3:0] stem_mid_q6_out_q;
    (* shreg_extract = "no" *)
    logic signed [31:0] stem_mid_q6_val_q;
    (* shreg_extract = "no" *)
    logic [95:0] stem_mid_spike_data_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic packer_stem_q6_valid_q, stripe_stem_q6_valid_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [13:0] packer_stem_q6_pos_q, stripe_stem_q6_pos_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [3:0] packer_stem_q6_out_q, stripe_stem_q6_out_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic signed [31:0] packer_stem_q6_val_q, stripe_stem_q6_val_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic packer_stem_spike_valid_q, stripe_stem_spike_valid_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [13:0] packer_stem_spike_addr_q, stripe_stem_spike_addr_q;
    (* equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [95:0] packer_stem_spike_data_q, stripe_stem_spike_data_q;
    logic [63:0] stem_total_cycles_i;
    logic [63:0] stem_mac_cycles_i;

    logic stripe_frame_begin_valid;
    logic stripe_frame_begin_ready;
    logic stripe_frame_begin_done;
    logic stripe_frame_commit_valid;
    logic stripe_frame_commit_ready;
    logic stripe_frame_configured;
    logic stripe_capture_active;
    logic stripe_frame_complete;
    logic stripe_frame_fault;
    logic [6:0] stripe_active_global_row_start;
    logic [4:0] stripe_active_row_count;
    logic [11:0] stripe_active_position_count;

    logic stripe_spike_req_valid;
    logic stripe_spike_req_ready;
    logic [4:0] stripe_spike_req_row;
    logic [6:0] stripe_spike_req_column;
    logic stripe_spike_rsp_valid;
    logic stripe_spike_rsp_ready;
    logic [4:0] stripe_spike_rsp_row;
    logic [6:0] stripe_spike_rsp_column;
    logic [71:0] stripe_spike_rsp_data;
    logic stripe_identity_req_valid;
    logic stripe_identity_req_ready;
    logic [11:0] stripe_identity_req_position;
    logic stripe_identity_rsp_valid;
    logic stripe_identity_rsp_ready;
    logic [11:0] stripe_identity_rsp_position;
    logic [1:0] stripe_identity_rsp_tile;
    logic [4:0] stripe_identity_rsp_valid_lanes;
    logic [383:0] stripe_identity_rsp_q6;

    logic phase_lease_active;
    logic [3:0] phase_epoch;
    logic phase_packer_begin_valid;
    logic phase_packer_begin_ready;
    logic phase_capture_active;
    logic phase_capture_complete;
    logic phase_capture_fault;
    logic phase_row_commit_valid;
    logic [3:0] phase_row_commit_epoch;
    logic [7:0] phase_committed_row_count;
    logic phase_capture_rows_ready;
    logic phase_raw_wr_quiesce;
    logic phase_raw_clear_safe;
    logic phase_provider_packer_wr_valid;
    logic phase_provider_packer_wr_ready;
    logic phase_provider_raw_wr_valid;
    logic phase_provider_raw_wr_ready;
    logic [3:0] phase_provider_raw_wr_bank;
    logic [10:0] phase_provider_raw_wr_addr;
    logic [71:0] phase_provider_raw_wr_data;
    logic phase_provider_raw_wr_commit;
    logic phase_provider_raw_wr_idle;
    logic phase_provider_raw_rd_idle;
    logic phase_identity_packer_wr_valid;
    logic phase_identity_packer_wr_ready;
    logic phase_identity_raw_wr_valid;
    logic phase_identity_raw_wr_ready;
    logic [12:0] phase_identity_raw_wr_addr;
    logic [287:0] phase_identity_raw_wr_data;
    logic phase_identity_raw_wr_commit;
    logic phase_identity_raw_wr_idle;
    logic phase_identity_raw_rd_idle;

    logic phase_provider_raw_rd_req_valid;
    logic phase_provider_raw_rd_req_ready;
    logic [3:0] phase_provider_raw_rd_req_bank;
    logic [10:0] phase_provider_raw_rd_req_addr;
    logic [13:0] phase_provider_raw_rd_req_tag;
    logic phase_provider_raw_rd_rsp_valid;
    logic phase_provider_raw_rd_rsp_ready;
    logic [13:0] phase_provider_raw_rd_rsp_tag;
    logic [71:0] phase_provider_raw_rd_rsp_data;

    logic phase_stripe_begin_valid;
    logic phase_stripe_begin_ready;
    logic phase_stripe_begin_done;
    logic phase_spill_wr_valid;
    logic phase_spill_wr_ready;
    logic [11:0] phase_spill_wr_position;
    logic [71:0] phase_spill_wr_data;
    logic phase_spill_commit;
    logic phase_spill_complete;
    logic phase_spill_rd_req_valid;
    logic phase_spill_rd_req_ready;
    logic [13:0] phase_spill_rd_req_position;
    logic phase_spill_rd_rsp_valid;
    logic phase_spill_rd_rsp_ready;
    logic [11:0] phase_spill_rd_rsp_position;
    logic [71:0] phase_spill_rd_rsp_data;
    logic phase_temp_wr_valid;
    logic phase_temp_wr_ready;
    logic [13:0] phase_temp_wr_position;
    logic [255:0] phase_temp_wr_q6;
    logic phase_temp_complete;
    logic phase_temp_rd_req_valid;
    logic phase_temp_rd_req_ready;
    logic [13:0] phase_temp_rd_req_position;
    logic phase_temp_rd_rsp_valid;
    logic phase_temp_rd_rsp_ready;
    logic [11:0] phase_temp_rd_rsp_position;
    logic [255:0] phase_temp_rd_rsp_q6;
    logic phase_buffer_fault;
    logic phase_buffer_quiescent;
    logic [13:0] phase_global_position_base_raw;
    logic [13:0] phase_global_position_base_q;
    logic phase_global_position_base_valid_q;
    logic phase_stripe_begin_fire;

    logic descriptor_start_valid;
    logic descriptor_start_ready;
    logic descriptor_start_ready_raw;
    logic descriptor_stripe_mode;
    logic [5:0] descriptor_stripe_h;
    logic descriptor_busy;
    logic descriptor_done;
    logic descriptor_fault;
    logic descriptor_active_stripe_mode;
    logic [5:0] descriptor_active_stripe_h;
    logic [OP_W:0] descriptor_cfg_op_count;
    logic desc_wr_valid;
    logic desc_wr_ready;
    logic [OP_W-1:0] desc_wr_index;
    logic [4:0] desc_logical_op;
    logic [15:0] desc_input_h;
    logic [15:0] desc_input_w;
    logic [15:0] desc_stored_row_base;
    logic [15:0] desc_stored_row_count;
    logic [RECORD_COUNT_W-1:0] desc_input_record_count;
    logic [15:0] desc_output_row_base;
    logic [15:0] desc_output_h;
    logic [15:0] desc_output_w;
    logic [POSITION_COUNT_W-1:0] desc_position_count;
    logic [CHANNEL_W-1:0] desc_input_channels;
    logic [GROUP_COUNT_W-1:0] desc_group_count;
    logic [1:0] desc_kernel_size;
    logic [1:0] desc_stride;
    logic [1:0] desc_padding;
    logic desc_depthwise;
    logic [OUTPUT_W-1:0] desc_output_channels;
    logic [RECORD_COUNT_W-1:0] desc_output_record_count;
    logic [5:0] desc_output_shift;
    logic desc_residual_add;
    logic desc_save_identity;

    logic identity_begin_valid;
    logic identity_begin_ready;
    logic identity_begin_done;
    logic [13:0] identity_position_count;
    logic [8:0] identity_channel_count;
    logic [RECORD_COUNT_W-1:0] identity_record_count;
    logic core_identity_wr_valid;
    logic core_identity_wr_ready;
    logic [POS_W-1:0] core_identity_wr_position;
    logic [1:0] core_identity_wr_tile;
    logic [4:0] core_identity_wr_valid_lanes;
    logic [PE_COUNT*16-1:0] core_identity_wr_q6;
    logic core_identity_commit;
    logic core_identity_complete;

    logic core_input_prepare_valid;
    logic core_input_prepare_ready;
    logic core_input_prepare_issue_valid_q;
    logic core_input_prepare_issue_ready;
    logic core_input_prepare_done;
    logic core_input_load_valid;
    logic core_input_load_ready;
    logic [15:0] core_input_load_row;
    logic [15:0] core_input_load_column;
    logic [CHANNEL_W-1:0] core_input_load_channel_tile;
    logic [PE_COUNT*3-1:0] core_input_load_data;
    logic core_input_load_commit;
    logic supervisor_core_start_valid;
    logic supervisor_core_start_ready;
    logic core_start_cmd_valid_q;
    logic [OP_W:0] core_start_cmd_op_count_q;
    logic core_start_valid;
    logic core_start_ready;
    logic core_busy;
    logic core_done;
    logic core_fault;
    logic supervisor_core_fault;
    logic supervisor_descriptor_fault;
    logic supervisor_crop_fault;
    logic supervisor_weight_remap_fault;
    logic [4:0] core_state;

    logic core_weight_request_valid;
    logic core_weight_request_ready;
    logic [OP_W-1:0] core_weight_request_op;
    logic [4:0] core_weight_request_tile;
    logic [OUTPUT_W-1:0] core_weight_request_output_base;
    logic [OUTPUT_COUNT_W-1:0] core_weight_request_output_count;
    logic [GROUP_COUNT_W-1:0] core_weight_request_group_count;
    logic [TILE_TAG_W-1:0] core_weight_request_tag;
    logic remap_fault;

    logic core_output_read_req_valid;
    logic core_output_read_req_ready;
    logic [RECORD_ADDR_W-1:0] core_output_read_req_addr;
    logic core_output_read_rsp_valid;
    logic core_output_read_rsp_ready;
    logic [RECORD_ADDR_W-1:0] core_output_read_rsp_addr;
    logic [PE_COUNT*3-1:0] core_output_read_rsp_data;
    logic core_output_frame_commit_valid;
    logic [POS_W-1:0] core_output_frame_commit_position;
    logic [TILE_TAG_W-1:0] core_output_frame_commit_tile_tag;
    logic [POSITION_COUNT_W-1:0]
        core_output_frame_committed_positions;
    logic core_output_frame_commit_certificate_valid;
    logic final_output_early_lease_q;
    logic final_output_read_lease;
    logic core_output_frame_complete;
    logic [RECORD_COUNT_W-1:0] core_output_frame_records;
    logic [63:0] core_total_cycles_i;
    logic [63:0] core_completed_ops_i;
    logic [63:0] core_completed_tiles_i;
    logic [63:0] core_result_batches_i;
    logic [63:0] core_local_replay_groups_i;
    logic [63:0] core_local_promote_records_i;
    logic [63:0] core_weight_overlap_cycles_i;
    logic [63:0] core_identity_read_batches_i;
    logic [63:0] core_identity_write_batches_i;
    logic [63:0] core_identity_bypass_batches_i;
    logic [63:0] core_activation_ddr_requests_i;
    logic [63:0] core_p94_builds_started_i;
    logic [63:0] core_p94_ordinary_generations_i;
    logic [63:0] core_p94_g4_generations_i;
    logic [63:0] core_p94_ordinary_w2_payload_commits_i;
    logic [63:0] core_p94_g4_w2_payload_commits_i;
    logic [63:0] core_p94_w2_payload_accepts_i;
    logic [63:0] core_p94_w2_payload_rejects_i;
    logic [63:0] core_p94_support_physical_commits_i;
    logic [63:0] core_p94_builds_completed_i;
    logic [63:0] core_p94_payload_seals_i;
    logic [63:0] core_p94_support_seals_i;
    logic [63:0] core_p94_publications_i;
    logic [63:0] core_p94_publish_rejects_i;
    logic [63:0] core_p94_active_payload_switches_i;
    logic [63:0] core_p94_active_support_switches_i;
    logic [63:0] core_p94_masks_emitted_i;
    logic [63:0] core_p94_exact_masks_i;
    logic [63:0] core_p94_dense_fallback_masks_i;
    logic [63:0] core_p94_dropped_w2_commits_i;
    logic [63:0] core_p94_poisoned_builds_i;
    logic [63:0] core_p94_failopen_transitions_i;
    logic [63:0] core_p94_session_disable_events_i;
    logic [63:0] core_p94_policy_dense_bypasses_i;
    logic [63:0] core_p94_policy_ineligible_starts_i;
    logic [63:0] core_p94_exact_tag_match_masks_i;
    logic [63:0] core_p94_tag_mismatch_exact_masks_i;
    logic [63:0] core_p94_exact_skips_tag_exact_i;
    logic [63:0] core_p94_recovered_skips_i;
    logic [63:0] core_p94_recovered_skips_tag_exact_i;
    logic [63:0] core_p94_fallback_skips_i;
    logic [63:0] core_p94_expected_count_faults_i;
    logic [63:0] core_p94_atomic_publish_mismatches_i;
    logic [63:0] core_p94_query_before_publish_faults_i;

    logic crop_start_valid;
    logic crop_start_ready;
    logic [5:0] crop_tile_h;
    logic [5:0] crop_row_start;
    logic [6:0] crop_global_row_start;
    logic [5:0] crop_output_row_count;
    logic crop_busy;
    logic crop_done;
    logic crop_fault;
    logic crop_core_req_valid;
    logic crop_core_req_ready;
    logic [RECORD_ADDR_W-1:0] crop_core_req_addr;
    logic crop_core_rsp_valid;
    logic crop_core_rsp_ready;
    logic [RECORD_ADDR_W-1:0] crop_core_rsp_addr;
    logic [71:0] crop_core_rsp_data;
    logic crop_assembly_wr_valid;
    logic crop_assembly_wr_ready;
    logic [13:0] crop_assembly_wr_global_pos;
    logic [47:0] crop_assembly_wr_spike48;
    logic [63:0] crop_cycles_i;
    logic [63:0] crop_accepted_requests_i;
    logic [63:0] crop_accepted_responses_i;

    logic assembly_load_rd_en;
    logic [13:0] assembly_load_rd_global_pos;
    logic assembly_load_valid;
    logic [13:0] assembly_load_global_pos;
    logic [95:0] assembly_load_data96;

    logic stem_run_completed_pulse;
    logic core_run_completed_pulse;
    logic crop_run_completed_pulse;

    assign start_cmd_clear = clear || start_cmd_clear_q;
    assign descriptor_clear = clear || descriptor_clear_q;
    assign weight_remap_clear = clear || weight_remap_clear_q;
    assign p24_core_clear = clear || p24_core_clear_q;
    assign p24_core_id_clear =
        (USE_DEDICATED_ID_CLEAR ? clear_id_dedicated : clear) ||
        p24_core_id_clear_q;
    assign p24_core_join_clear =
        (USE_DEDICATED_ID_CLEAR ? clear_join_dedicated : clear) ||
        p24_core_join_clear_q;
    assign p24_core_prov_clear =
        (USE_DEDICATED_ID_CLEAR ? clear_prov_dedicated : clear) ||
        p24_core_prov_clear_q;
    assign p24_core_prov_ready_clear =
        (USE_DEDICATED_ID_CLEAR ? clear_prov_ready_dedicated : clear) ||
        p24_core_prov_ready_clear_q;
    assign p24_core_frame_clear =
        (USE_DEDICATED_ID_CLEAR ? clear_frame_dedicated : clear) ||
        p24_core_frame_clear_q;
    assign crop_clear = clear || crop_clear_q;
    assign phase_global_position_base_raw =
        ({7'd0, schedule_stem_row_start} << 7) -
        ({7'd0, schedule_stem_row_start} << 4);
    assign phase_stripe_begin_fire = phase_stripe_begin_valid &&
                                     phase_stripe_begin_ready;
    // Capture the complete row*112 position base at the already-existing
    // accepted stripe-begin boundary.  The Core starts only after begin_done,
    // descriptor load and input preparation, so this register cuts the
    // schedule/stripe fanout without adding a scheduler state or bubble.
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            phase_global_position_base_q <= '0;
            phase_global_position_base_valid_q <= 1'b0;
        end else begin
            // Retain the payload until the next accepted begin, but revoke its
            // per-stripe certificate at the existing internal-clear boundary.
            if (supervisor_core_clear_raw)
                phase_global_position_base_valid_q <= 1'b0;
            if (phase_stripe_begin_fire) begin
                phase_global_position_base_q <=
                    phase_global_position_base_raw;
                phase_global_position_base_valid_q <= 1'b1;
            end
        end
    end
    logic stripe_capture_rows_ge_req;
    always_comb begin
        unique case (active_stripe)
            3'd0: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd23);
            3'd1: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd41);
            3'd2: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd59);
            3'd3: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd77);
            3'd4: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd95);
            3'd5: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd112);
            3'd6: stripe_capture_rows_ge_req = (phase_committed_row_count >= 8'd112);
            default: stripe_capture_rows_ge_req = 1'b1;
        endcase
    end
    assign phase_capture_rows_ready =
        phase_row_commit_valid &&
        (phase_row_commit_epoch == phase_epoch) &&
        stripe_capture_rows_ge_req;
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (stripe_capture_rows_ge_req !==
            (phase_committed_row_count >=
             ({1'b0, schedule_stem_row_start} +
              {2'b00, schedule_tile_row_count})))
            $fatal(1, "CHAIN_CAPTURE_ROWS_GE_REQ_DRIFT");
    end
    // synthesis translate_on
`endif
    assign phase_provider_raw_wr_valid =
        phase_provider_packer_wr_valid && !phase_raw_wr_quiesce;
    assign phase_provider_packer_wr_ready =
        phase_provider_raw_wr_ready && !phase_raw_wr_quiesce;
    assign phase_identity_raw_wr_valid =
        phase_identity_packer_wr_valid && !phase_raw_wr_quiesce;
    assign phase_identity_packer_wr_ready =
        phase_identity_raw_wr_ready && !phase_raw_wr_quiesce;
    // During a streaming clear the Core gates new raw commands first.  These
    // four idle certificates then prove that no accepted command or response
    // can be discarded by the registered local-clear boundary.
    assign phase_raw_clear_safe =
        phase_provider_raw_wr_idle &&
        phase_identity_raw_wr_idle &&
        phase_provider_raw_rd_idle &&
        phase_identity_raw_rd_idle;
    // The descriptor loader gives clear priority over start in its sequential
    // process, while its native ready output only describes the idle state.
    // Mask ready at this local registered clear boundary so the supervisor
    // cannot observe a handshake that the loader discards on the same edge.
    assign descriptor_start_ready = descriptor_start_ready_raw &&
        !descriptor_clear;
    // Faults already present at the beginning of an accepted internal clear
    // epoch are discarded with the component state on the delivery edge.
    // Mask only that registered delivery cycle; run-time faults remain live.
    // The local P24 clear resets core-owned faults, but the shared external
    // compute fabric is outside that clear domain.  Keep its live fault visible
    // while masking only the core-owned stale fault during clear delivery.
    // All local diagnostics are sampled into the core's sticky registered
    // endpoint fault on their detection edge.  Use that boundary here instead
    // of feeding the raw diagnostic OR cone back into supervisor control.
    assign supervisor_core_fault = external_compute_fault ||
        (external_endpoint_fault && !p24_core_clear_q);
    assign supervisor_descriptor_fault = descriptor_fault &&
        !descriptor_clear_q;
    assign supervisor_crop_fault = crop_fault && !crop_clear_q;
    assign supervisor_weight_remap_fault = remap_fault &&
        !weight_remap_clear_q;
    // Static Stem parameters retain the historical supervisor-idle/stem-idle
    // admission boundary.  The RGB bank may be refilled earlier, but only
    // after the phase-morph Stem has emitted a conservative sticky release
    // certificate.  The non-phase path executes Stem once per stripe, so the
    // guard below intentionally never releases that configuration early.
    v5_p24_stem_input_release_guard #(
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM)
    ) u_stem_input_release_guard (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .start_fire(start_valid && start_ready),
        .stem_run_completed_pulse(stem_run_completed_pulse),
        .supervisor_start_ready(supervisor_start_ready_raw),
        .stem_busy(stem_busy), .fault(fault),
        .stem_input_released(stem_input_released),
        .image_write_ready(stem_image_resident_write_ready),
        .static_write_ready(resident_write_ready)
    );
    (* DONT_TOUCH = "TRUE" *) logic stem_clk_en_q = 1'b1;
    logic [5:0] stem_awake_pipe_q = 6'h3F;
    logic [3:0] stem_drain_q = 4'hF;
    logic stem_pending_start_q = 1'b0;
    logic stem_busy_raw;
    // Early Stem: once the RGB frame of the next image is complete, its Stem starts at once; the results wait in
    // u_stem_elastic until the array lends its activation RAM. The first image after a clear or after new Stem weights
    // still waits for the supervisor, so no frame is ever computed with half-loaded weights.
    logic stem_rgb_full_q, stem_auto_q, stem_early_q, stem_early_start_q, stem_hold, stem_elastic_empty, stem_elastic_fault;
    logic stem_pos_valid, stem_pos_ready; logic [47:0] stem_pos_spike; logic [159:0] stem_pos_q10;
    wire stem_supervisor_start = stem_start && !stem_early_q;
    wire stem_go = stem_early_start_q || stem_supervisor_start;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stem_rgb_full_q <= 1'b0; stem_auto_q <= 1'b0; stem_early_q <= 1'b0; stem_early_start_q <= 1'b0;
        end else begin
            stem_early_start_q <= (EARLY_STEM != 0) && stem_rgb_full_q && stem_auto_q && !stem_busy && !stem_early_q && !stem_early_start_q && !stem_go &&
                                  !stem_weight_cut_valid_q && !stem_bias_cut_valid_q;
            if (stem_early_start_q) stem_early_q <= 1'b1; else if (stem_start) stem_early_q <= 1'b0;
            if (stem_go) stem_rgb_full_q <= 1'b0; else if (stem_image_cut_pop && stem_image_cut_addr_q == 16'd50175) stem_rgb_full_q <= 1'b1;
            if (stem_weight_cut_pop || stem_bias_cut_pop) stem_auto_q <= 1'b0; else if (stem_supervisor_start) stem_auto_q <= 1'b1;
        end
    end
    wire stem_awake = stem_clk_en_q && stem_awake_pipe_q[5];

    assign stem_image_wr_ready = stem_image_resident_write_ready &&
                                 (stem_awake || !stem_image_cut_valid_q);
    assign stem_weight_wr_ready = resident_write_ready &&
                                  !stem_weight_cut_valid_q;
    assign stem_bias_wr_ready = resident_write_ready &&
                                !stem_bias_cut_valid_q;

    assign stem_image_cut_push = stem_image_wr_valid &&
                                 stem_image_wr_ready;
    assign stem_image_cut_pop = stem_image_cut_valid_q &&
                                stem_image_resident_write_ready &&
                                stem_awake;
    assign stem_weight_cut_push = stem_weight_wr_valid &&
                                  stem_weight_wr_ready;
    assign stem_weight_cut_pop = stem_weight_cut_valid_q &&
                                 resident_write_ready &&
                                 stem_awake;
    assign stem_bias_cut_push = stem_bias_wr_valid &&
                                stem_bias_wr_ready;
    assign stem_bias_cut_pop = stem_bias_cut_valid_q &&
                               resident_write_ready &&
                               stem_awake;

    // A live upstream resident tuple also closes the start boundary.  This
    // prevents an empty cut from accepting the final warm-image/cold-bias
    // tuple on the same edge that an already-asserted start_valid is accepted.
    // The supervisor input is gated by the identical predicate; masking only
    // this module's output ready would not stop the supervisor's internal
    // start_fire.
    wire resident_start_idle_q_ok =
        rst_n && !clear && (!stem_busy || stem_early_q || stem_early_start_q) &&
        !stem_image_cut_valid_q && !stem_weight_cut_valid_q &&
        !stem_bias_cut_valid_q;
    assign resident_start_permit = resident_start_idle_q_ok &&
        !stem_image_wr_valid && !stem_weight_wr_valid &&
        !stem_bias_wr_valid;
    assign start_ready = supervisor_start_ready_raw &&
                         resident_start_permit;
    assign supervisor_start_valid_gated = start_valid &&
                                           resident_start_permit;

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stem_image_cut_valid_q <= 1'b0;
            stem_bias_cut_valid_q <= 1'b0;
        end else begin
            // Drain first, then let an accepted upstream tuple replace it.
            // The image slot sustains simultaneous pop/push; static bias
            // uses an empty-slot admission rule and intentionally inserts a bubble.
            if (stem_image_cut_pop)
                stem_image_cut_valid_q <= 1'b0;
            if (stem_image_cut_push)
                stem_image_cut_valid_q <= 1'b1;
            if (stem_bias_cut_pop)
                stem_bias_cut_valid_q <= 1'b0;
            if (stem_bias_cut_push)
                stem_bias_cut_valid_q <= 1'b1;
        end

        // Payload is not architectural without its paired valid bit.  Keeping
        // these tuple fields outside reset/clear removes those controls from
        // the physical image-bank and bias-bank payload cones.
        if (stem_image_cut_push) begin
            stem_image_cut_addr_q <= stem_image_wr_addr;
            stem_image_cut_data_q <= stem_image_wr_data;
        end
        if (!stem_bias_cut_valid_q) begin
            stem_bias_cut_addr_q <= stem_bias_wr_addr;
            stem_bias_cut_data_q <= stem_bias_wr_data;
        end
    end

    // Static parameters use independent non-fall-through slots. Payload is
    // sampled while empty; only an accepted tuple sets its validity. This
    // keeps global ownership/READY off the wide payload clock enables.
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stem_weight_cut_valid_q <= 1'b0;
        end else begin
            if (stem_weight_cut_pop)
                stem_weight_cut_valid_q <= 1'b0;
            if (stem_weight_cut_push)
                stem_weight_cut_valid_q <= 1'b1;
        end
        if (!stem_weight_cut_valid_q) begin
            stem_weight_cut_addr_q <= stem_weight_wr_addr;
            stem_weight_cut_data_q <= stem_weight_wr_data;
        end
    end

    // Non-fall-through one-entry command cut.  The supervisor retires its
    // local enqueue without seeing the Conv core's deep start_ready cone;
    // the buffered command then waits independently until the core accepts
    // it.  Core start is infrequent, so the intentional no-bypass bubble has
    // negligible cycle cost and removes a full cross-hierarchy ready path.
    assign supervisor_core_start_ready = rst_n && !start_cmd_clear &&
                                         !core_start_cmd_valid_q;
    assign core_start_valid = core_start_cmd_valid_q;
    always_ff @(posedge clk) begin
        if (!rst_n || start_cmd_clear) begin
            core_start_cmd_valid_q <= 1'b0;
        end else begin
            if (core_start_cmd_valid_q && core_start_ready)
                core_start_cmd_valid_q <= 1'b0;
            if (supervisor_core_start_valid &&
                supervisor_core_start_ready) begin
                core_start_cmd_valid_q <= 1'b1;
                core_start_cmd_op_count_q <= descriptor_cfg_op_count;
            end
        end
    end

    // input_prepare is a once-per-stripe/layer command.  Terminate the P24
    // core's deep combinational READY cone in this local one-entry command
    // slot instead of feeding it back into the Conv supervisor state decode.
    // The supervisor may advance as soon as its command is retained; the core
    // still consumes that command only on its native READY handshake.
    assign core_input_prepare_ready = rst_n && !p24_core_clear &&
                                      !core_input_prepare_issue_valid_q;
    always_ff @(posedge clk) begin
        if (!rst_n || p24_core_clear) begin
            core_input_prepare_issue_valid_q <= 1'b0;
        end else if (core_input_prepare_issue_valid_q) begin
            if (core_input_prepare_issue_ready)
                core_input_prepare_issue_valid_q <= 1'b0;
        end else if (core_input_prepare_valid && core_input_prepare_ready) begin
            core_input_prepare_issue_valid_q <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            start_cmd_clear_q <= 1'b0;
            descriptor_clear_q <= 1'b0;
            weight_remap_clear_q <= 1'b0;
            p24_core_clear_q <= 1'b0;
            p24_core_id_clear_q <= 1'b0;
            p24_core_join_clear_q <= 1'b0;
            p24_core_prov_clear_q <= 1'b0;
            p24_core_prov_ready_clear_q <= 1'b0;
            p24_core_frame_clear_q <= 1'b0;
            crop_clear_q <= 1'b0;
        end else begin
            start_cmd_clear_q <= supervisor_core_clear_raw;
            descriptor_clear_q <= supervisor_core_clear_raw;
            weight_remap_clear_q <= supervisor_core_clear_raw;
            p24_core_clear_q <= supervisor_core_clear_raw;
            p24_core_id_clear_q <= supervisor_core_clear_raw;
            p24_core_join_clear_q <= supervisor_core_clear_raw;
            p24_core_prov_clear_q <= supervisor_core_clear_raw;
            p24_core_prov_ready_clear_q <= supervisor_core_clear_raw;
            p24_core_frame_clear_q <= supervisor_core_clear_raw;
            crop_clear_q <= supervisor_core_clear_raw;
        end
    end

    wire stem_active_c = !rst_n || clear || start_valid ||
        stem_image_wr_valid || stem_weight_wr_valid || stem_bias_wr_valid ||
        stem_image_cut_valid_q || stem_weight_cut_valid_q || stem_bias_cut_valid_q ||
        phase_packer_begin_valid || stripe_frame_begin_valid ||
        stem_go || stem_rgb_full_q || stem_pending_start_q || stem_busy_raw ||
        stem_done_raw || stem_mid_done_q || stem_done_q ||
        stem_result_valid_raw || stem_mid_q6_valid_q ||
        stem_output_wr_valid_raw || stem_mid_spike_valid_q ||
        packer_stem_q6_valid_q || packer_stem_spike_valid_q;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            stem_drain_q         <= 4'hF;
            stem_clk_en_q        <= 1'b1;
            stem_awake_pipe_q    <= 6'h3F;
            stem_pending_start_q <= 1'b0;
        end else begin
            if (stem_active_c) begin
                stem_drain_q  <= 4'd12;
                stem_clk_en_q <= 1'b1;
            end else if (stem_drain_q != 4'd0) begin
                stem_drain_q  <= stem_drain_q - 4'd1;
                stem_clk_en_q <= 1'b1;
            end else begin
                stem_clk_en_q <= 1'b0;
            end

            if (!stem_clk_en_q || (!stem_active_c && stem_drain_q == 4'd0))
                stem_awake_pipe_q <= 6'b000000;
            else
                stem_awake_pipe_q <= {stem_awake_pipe_q[4:0], 1'b1};

            if (clear)
                stem_pending_start_q <= 1'b0;
            else if (stem_go && !stem_awake)
                stem_pending_start_q <= 1'b1;
            else if (stem_awake)
                stem_pending_start_q <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stem_mid_done_q <= 1'b0;
            stem_mid_q6_valid_q <= 1'b0;
            stem_mid_spike_valid_q <= 1'b0;
            stem_done_q <= 1'b0;
            packer_stem_q6_valid_q <= 1'b0;
            stripe_stem_q6_valid_q <= 1'b0;
            packer_stem_spike_valid_q <= 1'b0;
            stripe_stem_spike_valid_q <= 1'b0;
        end else begin
            stem_mid_done_q <= stem_done_raw;
            stem_mid_q6_valid_q <= stem_result_valid_raw;
            stem_mid_spike_valid_q <= stem_output_wr_valid_raw;
            stem_done_q <= stem_mid_done_q;
            packer_stem_q6_valid_q <= stem_mid_q6_valid_q;
            stripe_stem_q6_valid_q <= stem_mid_q6_valid_q;
            packer_stem_spike_valid_q <= stem_mid_spike_valid_q;
            stripe_stem_spike_valid_q <= stem_mid_spike_valid_q;
        end
        if (stem_result_valid_raw) begin
            stem_mid_q6_pos_q <= stem_result_pos_raw;
            stem_mid_q6_out_q <= stem_result_out_raw;
            stem_mid_q6_val_q <= stem_result_value_q6_raw;
        end
        if (stem_mid_q6_valid_q) begin
            packer_stem_q6_pos_q <= stem_mid_q6_pos_q;
            stripe_stem_q6_pos_q <= stem_mid_q6_pos_q;
            packer_stem_q6_out_q <= stem_mid_q6_out_q;
            stripe_stem_q6_out_q <= stem_mid_q6_out_q;
            packer_stem_q6_val_q <= stem_mid_q6_val_q;
            stripe_stem_q6_val_q <= stem_mid_q6_val_q;
        end
        if (stem_output_wr_valid_raw) begin
            stem_mid_spike_addr_q <= stem_output_wr_addr_raw;
            stem_mid_spike_data_q <= stem_output_wr_data_raw;
        end
        if (stem_mid_spike_valid_q) begin
            packer_stem_spike_addr_q <= stem_mid_spike_addr_q;
            stripe_stem_spike_addr_q <= stem_mid_spike_addr_q;
            packer_stem_spike_data_q <= stem_mid_spike_data_q;
            stripe_stem_spike_data_q <= stem_mid_spike_data_q;
        end
    end
    assign stem_done = stem_done_q;

    wire stem_start_to_core = (stem_go && stem_awake) || (stem_pending_start_q && stem_awake);
    assign stem_busy = stem_busy_raw || stem_pending_start_q ||
        stem_mid_done_q || stem_mid_q6_valid_q || stem_mid_spike_valid_q ||
        stem_done_q || packer_stem_q6_valid_q || packer_stem_spike_valid_q;
    wire stem_clk;
`ifdef SYNTHESIS
    (* keep = "true", equivalent_register_removal = "no" *)
    logic stem_clk_en_neg_q = 1'b1;
    always_ff @(negedge clk) stem_clk_en_neg_q <= stem_clk_en_q;
    (* DONT_TOUCH = "TRUE" *)
    BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_stem (
        .I(clk),
        .CE(stem_clk_en_neg_q),
        .O(stem_clk)
    );
`else
    assign stem_clk = clk;
    always_ff @(posedge clk) if (rst_n && !stem_awake) begin
        if (stem_image_cut_pop || stem_weight_cut_pop || stem_bias_cut_pop ||
            stem_start_to_core || stem_busy_raw || stem_done_raw ||
            stem_result_valid_raw || stem_output_wr_valid_raw)
            $fatal(1, "STEM_BUFGCE_SLEEP_VIOLATION");
    end
`endif

    generate
        if (STEM_TAPS_PER_CYCLE == 4) begin : g_stem_tap4
            v5_conv_stem16_tap4_snn_core #(
                .NATIVE_INPUT_DSP(STEM_NATIVE_INPUT_DSP)
            ) u_stem (
                .hold(stem_hold),
                .clk(stem_clk), .rst_n(rst_n),
                .image_wr_valid(stem_image_cut_pop),
                .image_wr_addr(stem_image_cut_addr_q),
                .image_wr_data(stem_image_cut_data_q),
                .weight_wr_valid(stem_weight_cut_pop),
                .weight_wr_addr(stem_weight_cut_addr_q),
                .weight_wr_data(stem_weight_cut_data_q),
                .bias_wr_valid(stem_bias_cut_pop),
                .bias_wr_addr(stem_bias_cut_addr_q),
                .bias_wr_data(stem_bias_cut_data_q),
                .cfg_out_row_start((ENABLE_PHASE_MORPH_STEM != 0) ?
                    16'd0 : {9'd0, schedule_stem_row_start}),
                .cfg_out_row_count((ENABLE_PHASE_MORPH_STEM != 0) ?
                    16'd112 : {10'd0, schedule_tile_row_count}),
                .start(stem_start_to_core), .busy(stem_busy_raw), .done(stem_done_raw),
                .result_valid(stem_result_valid_raw),
                .result_pos(stem_result_pos_raw),
                .result_out(stem_result_out_raw),
                .result_value_q6(stem_result_value_q6_raw),
                .result_spike_q0(stem_result_spike_q0),
                .output_wr_valid(stem_output_wr_valid_raw),
                .output_wr_addr(stem_output_wr_addr_raw),
                .output_wr_data(stem_output_wr_data_raw),
                .total_cycles(stem_total_cycles_i),
                .mac_cycles(stem_mac_cycles_i)
            );
        end else begin : g_stem_tap1
            v5_conv_stem16_snn_core u_stem (
                .clk(stem_clk), .rst_n(rst_n),
                .image_wr_valid(stem_image_cut_pop),
                .image_wr_addr(stem_image_cut_addr_q),
                .image_wr_data(stem_image_cut_data_q),
                .weight_wr_valid(stem_weight_cut_pop),
                .weight_wr_addr(stem_weight_cut_addr_q),
                .weight_wr_data(stem_weight_cut_data_q),
                .bias_wr_valid(stem_bias_cut_pop),
                .bias_wr_addr(stem_bias_cut_addr_q),
                .bias_wr_data(stem_bias_cut_data_q),
                .cfg_out_row_start((ENABLE_PHASE_MORPH_STEM != 0) ?
                    16'd0 : {9'd0, schedule_stem_row_start}),
                .cfg_out_row_count((ENABLE_PHASE_MORPH_STEM != 0) ?
                    16'd112 : {10'd0, schedule_tile_row_count}),
                .start(stem_start_to_core), .busy(stem_busy_raw), .done(stem_done_raw),
                .result_valid(stem_result_valid_raw),
                .result_pos(stem_result_pos_raw),
                .result_out(stem_result_out_raw),
                .result_value_q6(stem_result_value_q6_raw),
                .result_spike_q0(stem_result_spike_q0),
                .output_wr_valid(stem_output_wr_valid_raw),
                .output_wr_addr(stem_output_wr_addr_raw),
                .output_wr_data(stem_output_wr_data_raw),
                .total_cycles(stem_total_cycles_i),
                .mac_cycles(stem_mac_cycles_i)
            );
        end
    endgenerate

    stem_elastic_buffer #(.DEPTH_LOG2(12)) u_stem_elastic (
        .clk(clk), .rst_n(rst_n), .clear(clear), .stem_active(stem_busy),
        .stem_spike_valid(packer_stem_spike_valid_q), .stem_spike_data(packer_stem_spike_data_q),
        .stem_q6_valid(packer_stem_q6_valid_q), .stem_q6_channel(packer_stem_q6_out_q), .stem_q6_value(packer_stem_q6_val_q),
        .hold(stem_hold), .empty(stem_elastic_empty), .fault(stem_elastic_fault),
        .pos_valid(stem_pos_valid), .pos_ready(stem_pos_ready), .pos_spike(stem_pos_spike), .pos_q10(stem_pos_q10));
    logic stem_packer_fault;
    assign phase_capture_fault = stem_packer_fault || stem_elastic_fault;

    v5_p24_stem_phase_packer #(
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .POSITION_COUNT(12544), .POS_W(14),
        .PROVIDER_ADDR_W(11), .IDENTITY_ADDR_W(13)
    ) u_stem_phase_packer (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .begin_valid(phase_packer_begin_valid),
        .begin_ready(phase_packer_begin_ready),
        .begin_epoch(phase_epoch),
        .capture_active(phase_capture_active),
        .complete(phase_capture_complete), .fault(stem_packer_fault),
        .pos_valid(stem_pos_valid), .pos_ready(stem_pos_ready), .pos_spike(stem_pos_spike), .pos_q10(stem_pos_q10),
        .provider_wr_valid(phase_provider_packer_wr_valid),
        .provider_wr_ready(phase_provider_packer_wr_ready),
        .provider_wr_bank(phase_provider_raw_wr_bank),
        .provider_wr_addr(phase_provider_raw_wr_addr),
        .provider_wr_data(phase_provider_raw_wr_data),
        .provider_wr_commit(phase_provider_raw_wr_commit),
        .provider_wr_idle(phase_provider_raw_wr_idle),
        .identity_wr_valid(phase_identity_packer_wr_valid),
        .identity_wr_ready(phase_identity_packer_wr_ready),
        .identity_wr_addr(phase_identity_raw_wr_addr),
        .identity_wr_data(phase_identity_raw_wr_data),
        .identity_wr_commit(phase_identity_raw_wr_commit),
        .identity_wr_idle(phase_identity_raw_wr_idle),
        .row_commit_valid(phase_row_commit_valid),
        .row_commit_epoch(phase_row_commit_epoch),
        .committed_row_count(phase_committed_row_count)
    );

    v5_p24_stem_stripe_buffer #(
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM)
    ) u_stem_stripe (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .frame_begin_valid(stripe_frame_begin_valid),
        .frame_begin_ready(stripe_frame_begin_ready),
        .frame_begin_done(stripe_frame_begin_done),
        .frame_global_row_start(schedule_stem_row_start),
        .frame_row_count(schedule_tile_row_count[4:0]),
        .stem_spike_valid(stripe_stem_spike_valid_q && (ENABLE_PHASE_MORPH_STEM == 0)),
        .stem_spike_position(stripe_stem_spike_addr_q),
        .stem_spike_data(stripe_stem_spike_data_q),
        .stem_q6_valid(stripe_stem_q6_valid_q && (ENABLE_PHASE_MORPH_STEM == 0)),
        .stem_q6_position(stripe_stem_q6_pos_q),
        .stem_q6_channel(stripe_stem_q6_out_q),
        .stem_q6_value(stripe_stem_q6_val_q),
        .frame_commit_valid(stripe_frame_commit_valid),
        .frame_commit_ready(stripe_frame_commit_ready),
        .configured(stripe_frame_configured),
        .capture_active(stripe_capture_active),
        .frame_complete(stripe_frame_complete),
        .fault(stripe_frame_fault),
        .active_global_row_start(stripe_active_global_row_start),
        .active_row_count(stripe_active_row_count),
        .active_position_count(stripe_active_position_count),
        .spike_rd_req_valid(stripe_spike_req_valid),
        .spike_rd_req_ready(stripe_spike_req_ready),
        .spike_rd_req_row(stripe_spike_req_row),
        .spike_rd_req_column(stripe_spike_req_column),
        .spike_rd_rsp_valid(stripe_spike_rsp_valid),
        .spike_rd_rsp_ready(stripe_spike_rsp_ready),
        .spike_rd_rsp_row(stripe_spike_rsp_row),
        .spike_rd_rsp_column(stripe_spike_rsp_column),
        .spike_rd_rsp_data(stripe_spike_rsp_data),
        .identity_rd_req_valid(stripe_identity_req_valid),
        .identity_rd_req_ready(stripe_identity_req_ready),
        .identity_rd_req_position(stripe_identity_req_position),
        .identity_rd_rsp_valid(stripe_identity_rsp_valid),
        .identity_rd_rsp_ready(stripe_identity_rsp_ready),
        .identity_rd_rsp_position(stripe_identity_rsp_position),
        .identity_rd_rsp_tile(stripe_identity_rsp_tile),
        .identity_rd_rsp_valid_lanes(stripe_identity_rsp_valid_lanes),
        .identity_rd_rsp_q6(stripe_identity_rsp_q6),
        .phase_frame_begin_valid(phase_stripe_begin_valid),
        .phase_frame_begin_ready(phase_stripe_begin_ready),
        .phase_frame_begin_done(phase_stripe_begin_done),
        .phase_global_row_start(schedule_stem_row_start),
        .phase_row_count(schedule_tile_row_count[4:0]),
        .phase_temp_row_count(
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) ?
            schedule_support_r2_row_count[4:0] :
            schedule_tile_row_count[4:0]),
        .phase_epoch(phase_epoch),
        .phase_spill_wr_valid(phase_spill_wr_valid),
        .phase_spill_wr_ready(phase_spill_wr_ready),
        .phase_spill_wr_position(phase_spill_wr_position),
        .phase_spill_wr_data(phase_spill_wr_data),
        .phase_spill_commit(phase_spill_commit),
        .phase_spill_complete(phase_spill_complete),
        .phase_spill_rd_req_valid(phase_spill_rd_req_valid),
        .phase_spill_rd_req_ready(phase_spill_rd_req_ready),
        .phase_spill_rd_req_position(
            phase_spill_rd_req_position[11:0]),
        .phase_spill_rd_rsp_valid(phase_spill_rd_rsp_valid),
        .phase_spill_rd_rsp_ready(phase_spill_rd_rsp_ready),
        .phase_spill_rd_rsp_position(phase_spill_rd_rsp_position),
        .phase_spill_rd_rsp_data(phase_spill_rd_rsp_data),
        .phase_temp_wr_valid(phase_temp_wr_valid),
        .phase_temp_wr_ready(phase_temp_wr_ready),
        .phase_temp_wr_position(phase_temp_wr_position[11:0]),
        .phase_temp_wr_q6(phase_temp_wr_q6),
        .phase_temp_complete(phase_temp_complete),
        .phase_temp_rd_req_valid(phase_temp_rd_req_valid),
        .phase_temp_rd_req_ready(phase_temp_rd_req_ready),
        .phase_temp_rd_req_position(
            phase_temp_rd_req_position[11:0]),
        .phase_temp_rd_rsp_valid(phase_temp_rd_rsp_valid),
        .phase_temp_rd_rsp_ready(phase_temp_rd_rsp_ready),
        .phase_temp_rd_rsp_position(phase_temp_rd_rsp_position),
        .phase_temp_rd_rsp_q6(phase_temp_rd_rsp_q6),
        .phase_fault(phase_buffer_fault),
        .phase_quiescent(phase_buffer_quiescent),
        .accepted_spike_writes(), .accepted_q6_writes(),
        .spike_read_requests(), .spike_read_responses(),
        .identity_read_requests(), .identity_read_responses()
    );

    v5_p24_conv_descriptor_loader #(
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
        .PE_COUNT(PE_COUNT), .DW_TAPS_PER_PE(DW_TAPS_PER_PE),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(
            ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION),
        .MAX_OPS(MAX_OPS),
        .MAX_POSITIONS(MAX_POSITIONS), .MAX_CHANNELS(MAX_CHANNELS),
        .MAX_OUTPUTS(MAX_OUTPUTS), .MAX_GROUPS(MAX_GROUPS),
        .MAX_FRAME_RECORDS(MAX_FRAME_RECORDS)
    ) u_descriptor_loader (
        .clk(clk), .rst_n(rst_n), .clear(descriptor_clear),
        .winograd_layer_enable(winograd_layer_enable),
        .start_valid(descriptor_start_valid),
        .start_ready(descriptor_start_ready_raw),
        .stripe_mode(descriptor_stripe_mode),
        .stripe_h(descriptor_stripe_h),
        .stripe_crop_row_start(schedule_crop_row_start),
        .stripe_output_row_count(schedule_output_row_count),
        .stripe_support_r2_row_start(schedule_support_r2_row_start),
        .stripe_support_r2_row_count(schedule_support_r2_row_count),
        .stripe_support_r1_row_start(tile_r1_row_start),
        .stripe_support_r1_row_count(tile_r1_row_count),
        .busy(descriptor_busy),
        .done(descriptor_done), .fault(descriptor_fault),
        .active_stripe_mode(descriptor_active_stripe_mode),
        .active_stripe_h(descriptor_active_stripe_h),
        .cfg_op_count(descriptor_cfg_op_count),
        .desc_wr_valid(desc_wr_valid), .desc_wr_ready(desc_wr_ready),
        .desc_wr_index(desc_wr_index), .desc_logical_op(desc_logical_op),
        .desc_input_h(desc_input_h), .desc_input_w(desc_input_w),
        .desc_stored_row_base(desc_stored_row_base),
        .desc_stored_row_count(desc_stored_row_count),
        .desc_input_record_count(desc_input_record_count),
        .desc_output_row_base(desc_output_row_base),
        .desc_output_h(desc_output_h), .desc_output_w(desc_output_w),
        .desc_position_count(desc_position_count),
        .desc_input_channels(desc_input_channels),
        .desc_group_count(desc_group_count),
        .desc_kernel_size(desc_kernel_size), .desc_stride(desc_stride),
        .desc_padding(desc_padding), .desc_depthwise(desc_depthwise),
        .desc_output_channels(desc_output_channels),
        .desc_output_record_count(desc_output_record_count),
        .desc_output_shift(desc_output_shift),
        .desc_residual_add(desc_residual_add),
        .desc_save_identity(desc_save_identity)
    );

    v5_p24_conv_weight_op_remap #(
        .OP_W(OP_W), .OUTPUT_W(OUTPUT_W),
        .OUTPUT_COUNT_W(OUTPUT_COUNT_W),
        .GROUP_COUNT_W(GROUP_COUNT_W), .TILE_TAG_W(TILE_TAG_W)
    ) u_weight_remap (
        .clk(clk), .rst_n(rst_n), .clear(weight_remap_clear),
        .stripe_mode(execution_stripe_mode),
        .core_request_valid(core_weight_request_valid),
        .core_request_ready(core_weight_request_ready),
        .core_request_op(core_weight_request_op),
        .core_request_tile(core_weight_request_tile),
        .core_request_output_base(core_weight_request_output_base),
        .core_request_output_count(core_weight_request_output_count),
        .core_request_group_count(core_weight_request_group_count),
        .core_request_tag(core_weight_request_tag),
        .service_request_valid(service_request_valid),
        .service_request_ready(service_request_ready),
        .service_request_op(service_request_op),
        .service_request_tile(service_request_tile),
        .service_request_output_base(service_request_output_base),
        .service_request_output_count(service_request_output_count),
        .service_request_group_count(service_request_group_count),
        .service_request_tag(service_request_tag), .fault(remap_fault)
    );

    v5_p24_conv_snn_core #(
        .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .ENABLE_DUAL_POSITION(ENABLE_DUAL_POSITION),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
        .PE_COUNT(PE_COUNT), .LANES(LANES), .BW_W(BW_W),
        .DW_TAPS_PER_PE(DW_TAPS_PER_PE),
        .BW_BIAS(BW_BIAS), .BW_ACC(BW_ACC),
        .USE_EXTERNAL_COMPUTE(USE_EXTERNAL_COMPUTE),
        .ENABLE_PAIRED_CONV_BORROW(ENABLE_PAIRED_CONV_BORROW),
        .ENABLE_LOCAL_BPC_REPLAY(ENABLE_LOCAL_BPC_REPLAY),
        .ENABLE_FULL_NATIVE_CONV_PRODUCT(ENABLE_FULL_NATIVE_CONV_PRODUCT),
        .CONV_NATIVE_PRODUCT_PE_COUNT(CONV_NATIVE_PRODUCT_PE_COUNT),
        // Independent DAE candidate switch; core default remains disabled.
        .USE_SIGNED12_IDENTITY(USE_SIGNED12_IDENTITY),
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(
            ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION),
        .ENABLE_STEM_STAGE1_ROW_STREAMING(
            ENABLE_STEM_STAGE1_ROW_STREAMING),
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
            RESULT_JOIN_INPUT_FIFO_DEPTH),
        .EXTERNAL_OUTPUT_W(EXTERNAL_OUTPUT_W),
        .MAX_OPS(MAX_OPS),
        .MAX_POSITIONS(MAX_POSITIONS), .MAX_CHANNELS(MAX_CHANNELS),
        .MAX_OUTPUTS(MAX_OUTPUTS), .MAX_GROUPS(MAX_GROUPS),
        .MAX_FRAME_RECORDS(MAX_FRAME_RECORDS),
        .MAX_IDENTITY_RECORDS(MAX_IDENTITY_RECORDS),
        .TILE_TAG_W(TILE_TAG_W),
        .USE_DEDICATED_ID_CLEAR(USE_DEDICATED_ID_CLEAR)
    ) u_p24_core (
        .clk(clk), .rst_n(rst_n), .clear(p24_core_clear),
        .clear_id_dedicated(p24_core_id_clear),
        .clear_join_dedicated(p24_core_join_clear),
        .clear_prov_dedicated(p24_core_prov_clear),
        .clear_prov_ready_dedicated(p24_core_prov_ready_clear),
        .clear_frame_dedicated(p24_core_frame_clear),
        .winograd_layer_enable(winograd_layer_enable),
        .wino_abl_ctrl(wino_abl_ctrl),
        .desc_wr_valid(desc_wr_valid), .desc_wr_ready(desc_wr_ready),
        .desc_wr_index(desc_wr_index), .desc_logical_op(desc_logical_op),
        .desc_input_h(desc_input_h),
        .desc_input_w(desc_input_w),
        .desc_stored_row_base(desc_stored_row_base),
        .desc_stored_row_count(desc_stored_row_count),
        .desc_input_record_count(desc_input_record_count),
        .desc_output_row_base(desc_output_row_base),
        .desc_output_h(desc_output_h), .desc_output_w(desc_output_w),
        .desc_position_count(desc_position_count),
        .desc_input_channels(desc_input_channels),
        .desc_group_count(desc_group_count),
        .desc_kernel_size(desc_kernel_size), .desc_stride(desc_stride),
        .desc_padding(desc_padding), .desc_depthwise(desc_depthwise),
        .desc_output_channels(desc_output_channels),
        .desc_output_record_count(desc_output_record_count),
        .desc_output_shift(desc_output_shift),
        .desc_residual_add(desc_residual_add),
        .desc_save_identity(desc_save_identity),
        .input_prepare_valid(core_input_prepare_issue_valid_q),
        .input_prepare_ready(core_input_prepare_issue_ready),
        .input_prepare_done(core_input_prepare_done),
        .input_load_valid(core_input_load_valid),
        .input_load_ready(core_input_load_ready),
        .input_load_row(core_input_load_row),
        .input_load_column(core_input_load_column),
        .input_load_channel_tile(core_input_load_channel_tile),
        .input_load_data(core_input_load_data),
        .input_load_commit(core_input_load_commit),
        .identity_preload_begin_valid(identity_begin_valid),
        .identity_preload_begin_ready(identity_begin_ready),
        .identity_preload_begin_done(identity_begin_done),
        .identity_preload_position_count(identity_position_count),
        .identity_preload_channel_count(identity_channel_count),
        .identity_preload_record_count(identity_record_count),
        .identity_preload_wr_valid(core_identity_wr_valid),
        .identity_preload_wr_ready(core_identity_wr_ready),
        .identity_preload_wr_position(core_identity_wr_position),
        .identity_preload_wr_tile(core_identity_wr_tile),
        .identity_preload_wr_valid_lanes(core_identity_wr_valid_lanes),
        .identity_preload_wr_q6(core_identity_wr_q6),
        .identity_preload_commit(core_identity_commit),
        .identity_preload_complete(core_identity_complete),
        .phase_morph_active(phase_lease_active),
        .phase_morph_global_position_base(phase_global_position_base_q),
        .phase_capture_complete(phase_capture_complete),
        .phase_capture_rows_ready(phase_capture_rows_ready),
        .phase_spill_complete(phase_spill_complete),
        .phase_temp_complete(phase_temp_complete),
        .phase_provider_raw_wr_valid(phase_provider_raw_wr_valid),
        .phase_provider_raw_wr_ready(phase_provider_raw_wr_ready),
        .phase_provider_raw_wr_bank(phase_provider_raw_wr_bank),
        .phase_provider_raw_wr_addr(phase_provider_raw_wr_addr),
        .phase_provider_raw_wr_data(phase_provider_raw_wr_data),
        .phase_provider_raw_wr_commit(phase_provider_raw_wr_commit),
        .phase_provider_raw_wr_idle(phase_provider_raw_wr_idle),
        .phase_provider_raw_rd_req_valid(
            phase_provider_raw_rd_req_valid),
        .phase_provider_raw_rd_req_ready(
            phase_provider_raw_rd_req_ready),
        .phase_provider_raw_rd_req_bank(
            phase_provider_raw_rd_req_bank),
        .phase_provider_raw_rd_req_addr(
            phase_provider_raw_rd_req_addr),
        .phase_provider_raw_rd_req_tag(phase_provider_raw_rd_req_tag),
        .phase_provider_raw_rd_rsp_valid(
            phase_provider_raw_rd_rsp_valid),
        .phase_provider_raw_rd_rsp_ready(
            phase_provider_raw_rd_rsp_ready),
        .phase_provider_raw_rd_rsp_tag(phase_provider_raw_rd_rsp_tag),
        .phase_provider_raw_rd_rsp_data(phase_provider_raw_rd_rsp_data),
        .phase_provider_raw_rd_idle(phase_provider_raw_rd_idle),
        .phase_identity_raw_wr_valid(phase_identity_raw_wr_valid),
        .phase_identity_raw_wr_ready(phase_identity_raw_wr_ready),
        .phase_identity_raw_wr_addr(phase_identity_raw_wr_addr),
        .phase_identity_raw_wr_data(phase_identity_raw_wr_data),
        .phase_identity_raw_wr_commit(phase_identity_raw_wr_commit),
        .phase_identity_raw_wr_idle(phase_identity_raw_wr_idle),
        .phase_identity_raw_rd_idle(phase_identity_raw_rd_idle),
        .phase_spill_rd_req_valid(phase_spill_rd_req_valid),
        .phase_spill_rd_req_ready(phase_spill_rd_req_ready),
        .phase_spill_rd_req_position(phase_spill_rd_req_position),
        .phase_spill_rd_rsp_valid(phase_spill_rd_rsp_valid),
        .phase_spill_rd_rsp_ready(phase_spill_rd_rsp_ready),
        .phase_spill_rd_rsp_position(
            {2'd0, phase_spill_rd_rsp_position}),
        .phase_spill_rd_rsp_data(phase_spill_rd_rsp_data),
        .phase_temp_wr_valid(phase_temp_wr_valid),
        .phase_temp_wr_ready(phase_temp_wr_ready),
        .phase_temp_wr_position(phase_temp_wr_position),
        .phase_temp_wr_q6(phase_temp_wr_q6),
        .phase_temp_rd_req_valid(phase_temp_rd_req_valid),
        .phase_temp_rd_req_ready(phase_temp_rd_req_ready),
        .phase_temp_rd_req_position(phase_temp_rd_req_position),
        .phase_temp_rd_rsp_valid(phase_temp_rd_rsp_valid),
        .phase_temp_rd_rsp_ready(phase_temp_rd_rsp_ready),
        .phase_temp_rd_rsp_position(
            {2'd0, phase_temp_rd_rsp_position}),
        .phase_temp_rd_rsp_q6(phase_temp_rd_rsp_q6),
        .start_valid(core_start_valid), .start_ready(core_start_ready),
        .cfg_op_count(core_start_cmd_op_count_q), .busy(core_busy),
        .done(core_done), .fault(core_fault), .core_state(core_state),
        .weight_tile_request_valid(core_weight_request_valid),
        .weight_tile_request_ready(core_weight_request_ready),
        .weight_tile_request_op(core_weight_request_op),
        .weight_tile_request_tile(core_weight_request_tile),
        .weight_tile_request_output_base(core_weight_request_output_base),
        .weight_tile_request_output_count(core_weight_request_output_count),
        .weight_tile_request_group_count(core_weight_request_group_count),
        .weight_tile_request_tag(core_weight_request_tag),
        .weight_data_valid(weight_data_valid),
        .weight_data_ready(weight_data_ready), .weight_data(weight_data),
        .weight_data_last(weight_data_last),
        .bias_data_valid(bias_data_valid), .bias_data_ready(bias_data_ready),
        .bias_data(bias_data), .bias_data_last(bias_data_last),
        .external_stage_begin_valid(external_stage_begin_valid),
        .external_stage_begin_ready(external_stage_begin_ready),
        .external_stage_begin_group_count(
            external_stage_begin_group_count),
        .external_stage_begin_output_count(
            external_stage_begin_output_count),
        .external_stage_begin_tile_tag(external_stage_begin_tile_tag),
        .external_stage_weight_valid(external_stage_weight_valid),
        .external_stage_weight_ready(external_stage_weight_ready),
        .external_stage_weight_data(external_stage_weight_data),
        .external_stage_weight_last(external_stage_weight_last),
        .external_stage_bias_valid(external_stage_bias_valid),
        .external_stage_bias_ready(external_stage_bias_ready),
        .external_stage_bias_data(external_stage_bias_data),
        .external_stage_bias_last(external_stage_bias_last),
        .external_stage_done(external_stage_done),
        .external_stage_active(external_stage_active),
        .external_staged_ready(external_staged_ready),
        .external_activate_valid(external_activate_valid),
        .external_activate_ready(external_activate_ready),
        .external_copy_active(external_copy_active),
        .external_copy_done(external_copy_done),
        .external_operator_start_valid(external_operator_start_valid),
        .external_operator_start_ready(external_operator_start_ready),
        .external_operator_cfg_position_count(
            external_operator_cfg_position_count),
        .external_operator_cfg_group_count(
            external_operator_cfg_group_count),
        .external_operator_cfg_depthwise(
            external_operator_cfg_depthwise),
        .external_operator_cfg_dual_position(
            external_operator_cfg_dual_position),
        .external_operator_cfg_winograd_f23(external_operator_cfg_winograd_f23),
        .external_operator_cfg_activation_zero_group_skip(
            external_operator_cfg_activation_zero_group_skip),
        .external_operator_cfg_output_base(
            external_operator_cfg_output_base),
        .external_operator_cfg_tile_tag(
            external_operator_cfg_tile_tag),
        .external_operator_busy(external_operator_busy),
        .external_operator_done(external_operator_done),
        .external_operator_joined_groups(
            external_operator_joined_groups),
        .external_group_mask_valid(external_group_mask_valid),
        .external_group_mask_ready(external_group_mask_ready),
        .external_group_mask_position(external_group_mask_position),
        .external_group_mask_bits(external_group_mask_bits),
        .external_activation_req_valid(external_activation_req_valid),
        .external_activation_req_ready(external_activation_req_ready),
        .external_activation_req_position(
            external_activation_req_position),
        .external_activation_req_group(external_activation_req_group),
        .external_activation_rsp_valid(external_activation_rsp_valid),
        .external_activation_rsp_ready(external_activation_rsp_ready),
        .external_activation_rsp_position(
            external_activation_rsp_position),
        .external_activation_rsp_group(external_activation_rsp_group),
        .external_activation_rsp_spike(external_activation_rsp_spike),
        .external_activation_rsp_winograd_spike(external_activation_rsp_winograd_spike),
        .external_activation_rsp_winograd_component(external_activation_rsp_winograd_component),
        .external_activation_rsp_lane_valid(
            external_activation_rsp_lane_valid),
        .external_activation_rsp_dw_spike(
            external_activation_rsp_dw_spike),
        .external_activation_rsp_pe_lane_valid(
            external_activation_rsp_pe_lane_valid),
        .external_result_valid(external_result_valid),
        .external_result_ready(external_result_ready),
        .external_result_position(external_result_position),
        .external_result_output_base(external_result_output_base),
        .external_result_tile_tag(external_result_tile_tag),
        .external_result_pe_mask(external_result_pe_mask),
        .external_result_acc(external_result_acc),
        .external_compute_fault(external_compute_fault),
        .external_compute_interleave(external_compute_interleave),
        .external_compute_pause(external_compute_pause),
        .external_compute_quiescent(external_compute_quiescent),
        .external_compute_checkpoint(external_compute_checkpoint),
        .external_compute_loan_demand(external_compute_loan_demand),
        .external_endpoint_fault(external_endpoint_fault),
        .result_valid(result_valid), .result_ready(1'b1),
        .result_op(result_op), .result_position(result_position),
        .result_output_base(result_output_base),
        .result_pe_mask(result_pe_mask), .result_value_q6(result_value_q6),
        .result_spike_q0(result_spike_q0),
        .output_read_req_valid(core_output_read_req_valid),
        .output_read_req_ready(core_output_read_req_ready),
        .output_read_req_addr(core_output_read_req_addr),
        .output_read_rsp_valid(core_output_read_rsp_valid),
        .output_read_rsp_ready(core_output_read_rsp_ready),
        .output_read_rsp_addr(core_output_read_rsp_addr),
        .output_read_rsp_data(core_output_read_rsp_data),
        .output_frame_commit_valid(core_output_frame_commit_valid),
        .output_frame_commit_position(core_output_frame_commit_position),
        .output_frame_commit_tile_tag(core_output_frame_commit_tile_tag),
        .output_frame_committed_positions(
            core_output_frame_committed_positions),
        .output_frame_commit_certificate_valid(
            core_output_frame_commit_certificate_valid),
        .output_frame_complete(core_output_frame_complete),
        .output_frame_records(core_output_frame_records),
        .total_cycles(core_total_cycles_i),
        .completed_ops(core_completed_ops_i),
        .completed_tiles(core_completed_tiles_i),
        .result_batches(core_result_batches_i),
        .local_replay_groups(core_local_replay_groups_i),
        .local_promote_records(core_local_promote_records_i),
        .weight_compute_overlap_cycles(core_weight_overlap_cycles_i),
        .identity_read_batches(core_identity_read_batches_i),
        .identity_write_batches(core_identity_write_batches_i),
        .identity_bypass_batches(core_identity_bypass_batches_i),
        .activation_ddr_requests(core_activation_ddr_requests_i),
        .p94_builds_started(core_p94_builds_started_i),
        .p94_ordinary_generations(core_p94_ordinary_generations_i),
        .p94_g4_generations(core_p94_g4_generations_i),
        .p94_ordinary_w2_payload_commits(
            core_p94_ordinary_w2_payload_commits_i),
        .p94_g4_w2_payload_commits(core_p94_g4_w2_payload_commits_i),
        .p94_w2_payload_accepts(core_p94_w2_payload_accepts_i),
        .p94_w2_payload_rejects(core_p94_w2_payload_rejects_i),
        .p94_support_physical_commits(
            core_p94_support_physical_commits_i),
        .p94_builds_completed(core_p94_builds_completed_i),
        .p94_payload_seals(core_p94_payload_seals_i),
        .p94_support_seals(core_p94_support_seals_i),
        .p94_publications(core_p94_publications_i),
        .p94_publish_rejects(core_p94_publish_rejects_i),
        .p94_active_payload_switches(
            core_p94_active_payload_switches_i),
        .p94_active_support_switches(
            core_p94_active_support_switches_i),
        .p94_masks_emitted(core_p94_masks_emitted_i),
        .p94_exact_masks(core_p94_exact_masks_i),
        .p94_dense_fallback_masks(core_p94_dense_fallback_masks_i),
        .p94_dropped_w2_commits(core_p94_dropped_w2_commits_i),
        .p94_poisoned_builds(core_p94_poisoned_builds_i),
        .p94_failopen_transitions(core_p94_failopen_transitions_i),
        .p94_session_disable_events(
            core_p94_session_disable_events_i),
        .p94_policy_dense_bypasses(
            core_p94_policy_dense_bypasses_i),
        .p94_policy_ineligible_starts(
            core_p94_policy_ineligible_starts_i),
        .p94_exact_tag_match_masks(core_p94_exact_tag_match_masks_i),
        .p94_tag_mismatch_exact_masks(
            core_p94_tag_mismatch_exact_masks_i),
        .p94_exact_skips_tag_exact(
            core_p94_exact_skips_tag_exact_i),
        .p94_recovered_skips(core_p94_recovered_skips_i),
        .p94_recovered_skips_tag_exact(
            core_p94_recovered_skips_tag_exact_i),
        .p94_fallback_skips(core_p94_fallback_skips_i),
        .p94_expected_count_faults(
            core_p94_expected_count_faults_i),
        .p94_atomic_publish_mismatches(
            core_p94_atomic_publish_mismatches_i),
        .p94_query_before_publish_faults(
            core_p94_query_before_publish_faults_i)
    );

    // Before the final run completes, the output-frame read port belongs to
    // the stripe crop controller.  Afterward ownership changes once to the
    // downstream Stage2->Stage3 repacker.
    assign final_output_read_lease = final_output_available ||
                                     final_output_early_lease_q;
    assign core_output_read_req_valid = final_output_read_lease ?
                                        final_read_req_valid : crop_core_req_valid;
    assign core_output_read_req_addr = final_output_read_lease ?
                                       final_read_req_addr : crop_core_req_addr;
    assign final_read_req_ready = final_output_read_lease &&
                                  core_output_read_req_ready;
    assign crop_core_req_ready = !final_output_read_lease &&
                                 core_output_read_req_ready;
    assign final_read_rsp_valid = final_output_read_lease &&
                                  core_output_read_rsp_valid;
    assign crop_core_rsp_valid = !final_output_read_lease &&
                                 core_output_read_rsp_valid;
    assign core_output_read_rsp_ready = final_output_read_lease ?
                                        final_read_rsp_ready : crop_core_rsp_ready;
    assign final_read_rsp_addr = core_output_read_rsp_addr;
    assign final_read_rsp_data = core_output_read_rsp_data;
    assign crop_core_rsp_addr = core_output_read_rsp_addr;
    assign crop_core_rsp_data = core_output_read_rsp_data;
    assign final_output_records = final_output_read_lease ?
                                  core_output_frame_records : '0;
    assign final_output_early_ready =
        (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
        final_output_early_lease_q &&
        (core_output_frame_committed_positions != 0);
    assign final_output_commit_certificate_valid =
        final_output_early_lease_q &&
        core_output_frame_commit_certificate_valid;
    assign final_output_committed_positions =
        final_output_commit_certificate_valid ?
            core_output_frame_committed_positions : '0;
    assign final_output_commit_valid = final_output_early_lease_q &&
                                       core_output_frame_commit_valid;
    assign final_output_commit_position = core_output_frame_commit_position;
    assign final_output_commit_tile_tag =
        core_output_frame_commit_tile_tag;

    // The certificate is admitted only during the final normal-pass output
    // tile (op16, output base 48 => tile tag 0x1002).  Once admitted it stays
    // live through Conv completion so the repacker can drain any exposed tail.
    always_ff @(posedge clk) begin
        if (!rst_n || clear || p24_core_clear_q ||
            (start_valid && start_ready)) begin
            final_output_early_lease_q <= 1'b0;
        end else if ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
                     (chain_state == 6'd29) &&
                     core_output_frame_commit_valid &&
                     core_output_frame_commit_certificate_valid &&
                     (core_output_frame_commit_tile_tag == 16'h1002)) begin
            final_output_early_lease_q <= 1'b1;
        end else if (supervisor_core_fault) begin
            final_output_early_lease_q <= 1'b0;
        end
    end

    logic crop_core_req_raw_valid;
    logic crop_core_req_raw_ready;
    logic [14:0] crop_core_req_raw_addr;
    v5_p24_ready_cut_head_tail2 #(
        .PAYLOAD_W(15)
    ) u_crop_req_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(crop_clear),
        .s_valid(crop_core_req_raw_valid),
        .s_ready(crop_core_req_raw_ready),
        .s_payload(crop_core_req_raw_addr),
        .m_valid(crop_core_req_valid),
        .m_ready(crop_core_req_ready),
        .m_payload(crop_core_req_addr)
    );

    v5_p24_stage1_crop_controller u_crop (
        .clk(clk), .rst_n(rst_n), .clear(crop_clear),
        .start_valid(crop_start_valid), .start_ready(crop_start_ready),
        .cfg_tile_h(crop_tile_h),
        .cfg_crop_row_start(crop_row_start),
        .cfg_global_row_start(crop_global_row_start),
        .cfg_output_row_count(crop_output_row_count),
        .busy(crop_busy), .done(crop_done), .fault(crop_fault),
        .core_read_req_valid(crop_core_req_raw_valid),
        .core_read_req_ready(crop_core_req_raw_ready),
        .core_read_req_addr(crop_core_req_raw_addr),
        .core_read_rsp_valid(crop_core_rsp_valid),
        .core_read_rsp_ready(crop_core_rsp_ready),
        .core_read_rsp_addr(crop_core_rsp_addr),
        .core_read_rsp_data(crop_core_rsp_data),
        .assembly_wr_valid(crop_assembly_wr_valid),
        .assembly_wr_ready(crop_assembly_wr_ready),
        .assembly_wr_global_pos(crop_assembly_wr_global_pos),
        .assembly_wr_spike48(crop_assembly_wr_spike48),
        .crop_cycles(crop_cycles_i),
        .accepted_requests(crop_accepted_requests_i),
        .accepted_responses(crop_accepted_responses_i)
    );

    v5_stage1_spike_assembly_buffer u_assembly (
        .clk(clk), .rst_n(rst_n), .frame_clear(assembly_frame_clear),
        .stripe_wr_valid(crop_assembly_wr_valid),
        .stripe_wr_ready(crop_assembly_wr_ready),
        .stripe_wr_global_pos(crop_assembly_wr_global_pos),
        .stripe_wr_spike48(crop_assembly_wr_spike48),
        .stored_entries(assembly_stored_entries),
        .frame_complete(assembly_frame_complete),
        .load_rd_en(assembly_load_rd_en),
        .load_rd_global_pos(assembly_load_rd_global_pos),
        .load_valid(assembly_load_valid),
        .load_global_pos(assembly_load_global_pos),
        .load_data96(assembly_load_data96)
    );

    v5_p24_conv_stage12_supervisor #(
        .PE_COUNT(PE_COUNT), .POS_W(POS_W),
        .RECORD_COUNT_W(RECORD_COUNT_W),
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(
            ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION),
        .ENABLE_STEM_STAGE1_ROW_STREAMING(
            ENABLE_STEM_STAGE1_ROW_STREAMING)
    ) u_supervisor (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .start_valid(supervisor_start_valid_gated),
        .start_ready(supervisor_start_ready_raw),
        .busy(busy), .done(done), .fault(fault),
        .chain_state(chain_state), .active_stripe(active_stripe),
        .execution_stripe_mode(execution_stripe_mode),
        .final_output_available(final_output_available),
        .schedule_stem_row_start(schedule_stem_row_start),
        .schedule_tile_row_count(schedule_tile_row_count),
        .schedule_crop_row_start(schedule_crop_row_start),
        .schedule_global_row_start(schedule_global_row_start),
        .schedule_output_row_count(schedule_output_row_count),
        .schedule_support_r2_row_start(schedule_support_r2_row_start),
        .schedule_support_r2_row_count(schedule_support_r2_row_count),
        .schedule_support_r1_row_start(schedule_support_r1_row_start),
        .schedule_support_r1_row_count(schedule_support_r1_row_count),
        .assembly_frame_clear(assembly_frame_clear),
        .assembly_frame_complete(assembly_frame_complete),
        .stripe_frame_begin_valid(stripe_frame_begin_valid),
        .stripe_frame_begin_ready(stripe_frame_begin_ready),
        .stripe_frame_begin_done(stripe_frame_begin_done),
        .stripe_frame_commit_valid(stripe_frame_commit_valid),
        .stripe_frame_commit_ready(stripe_frame_commit_ready),
        .stripe_frame_complete(stripe_frame_complete),
        .stripe_frame_fault(stripe_frame_fault),
        .stem_start(stem_start), .stem_busy(stem_busy && !stem_early_q),
        .stem_done(stem_done),
        .phase_lease_active(phase_lease_active),
        .phase_epoch(phase_epoch),
        .phase_packer_begin_valid(phase_packer_begin_valid),
        .phase_packer_begin_ready(phase_packer_begin_ready),
        .phase_capture_complete(phase_capture_complete),
        .phase_capture_fault(phase_capture_fault),
        .phase_row_commit_valid(phase_row_commit_valid),
        .phase_row_commit_epoch(phase_row_commit_epoch),
        .phase_committed_row_count(phase_committed_row_count),
        .phase_stripe_begin_valid(phase_stripe_begin_valid),
        .phase_stripe_begin_ready(phase_stripe_begin_ready),
        .phase_stripe_begin_done(phase_stripe_begin_done),
        .phase_provider_raw_rd_req_valid(
            phase_provider_raw_rd_req_valid),
        .phase_provider_raw_rd_req_ready(
            phase_provider_raw_rd_req_ready),
        .phase_provider_raw_rd_req_bank(
            phase_provider_raw_rd_req_bank),
        .phase_provider_raw_rd_req_addr(
            phase_provider_raw_rd_req_addr),
        .phase_provider_raw_rd_req_tag(phase_provider_raw_rd_req_tag),
        .phase_provider_raw_rd_rsp_valid(
            phase_provider_raw_rd_rsp_valid),
        .phase_provider_raw_rd_rsp_ready(
            phase_provider_raw_rd_rsp_ready),
        .phase_provider_raw_rd_rsp_tag(phase_provider_raw_rd_rsp_tag),
        .phase_provider_raw_rd_rsp_data(phase_provider_raw_rd_rsp_data),
        .phase_spill_wr_valid(phase_spill_wr_valid),
        .phase_spill_wr_ready(phase_spill_wr_ready),
        .phase_spill_wr_position(phase_spill_wr_position),
        .phase_spill_wr_data(phase_spill_wr_data),
        .phase_spill_commit(phase_spill_commit),
        .phase_spill_complete(phase_spill_complete),
        .phase_fault(phase_buffer_fault),
        .phase_quiescent(phase_buffer_quiescent &&
                         phase_provider_raw_wr_idle &&
                         phase_identity_raw_wr_idle &&
                         phase_provider_raw_rd_idle &&
                         phase_identity_raw_rd_idle),
        .phase_raw_wr_quiesce(phase_raw_wr_quiesce),
        .phase_raw_clear_safe(phase_raw_clear_safe),
        .core_clear(supervisor_core_clear_raw),
        .descriptor_start_valid(descriptor_start_valid),
        .descriptor_start_ready(descriptor_start_ready),
        .descriptor_stripe_mode(descriptor_stripe_mode),
        .descriptor_stripe_h(descriptor_stripe_h),
        .descriptor_done(descriptor_done),
        .descriptor_fault(supervisor_descriptor_fault),
        .identity_begin_valid(identity_begin_valid),
        .identity_begin_ready(identity_begin_ready),
        .identity_begin_done(identity_begin_done),
        .identity_position_count(identity_position_count),
        .identity_channel_count(identity_channel_count),
        .identity_record_count(identity_record_count),
        .stripe_identity_req_valid(stripe_identity_req_valid),
        .stripe_identity_req_ready(stripe_identity_req_ready),
        .stripe_identity_req_position(stripe_identity_req_position),
        .stripe_identity_rsp_valid(stripe_identity_rsp_valid),
        .stripe_identity_rsp_ready(stripe_identity_rsp_ready),
        .stripe_identity_rsp_position(stripe_identity_rsp_position),
        .stripe_identity_rsp_tile(stripe_identity_rsp_tile),
        .stripe_identity_rsp_valid_lanes(stripe_identity_rsp_valid_lanes),
        .stripe_identity_rsp_q6(stripe_identity_rsp_q6),
        .core_identity_wr_valid(core_identity_wr_valid),
        .core_identity_wr_ready(core_identity_wr_ready),
        .core_identity_wr_position(core_identity_wr_position),
        .core_identity_wr_tile(core_identity_wr_tile),
        .core_identity_wr_valid_lanes(core_identity_wr_valid_lanes),
        .core_identity_wr_q6(core_identity_wr_q6),
        .core_identity_commit(core_identity_commit),
        .core_identity_complete(core_identity_complete),
        .core_input_prepare_valid(core_input_prepare_valid),
        .core_input_prepare_ready(core_input_prepare_ready),
        .core_input_prepare_done(core_input_prepare_done),
        .stripe_spike_req_valid(stripe_spike_req_valid),
        .stripe_spike_req_ready(stripe_spike_req_ready),
        .stripe_spike_req_row(stripe_spike_req_row),
        .stripe_spike_req_column(stripe_spike_req_column),
        .stripe_spike_rsp_valid(stripe_spike_rsp_valid),
        .stripe_spike_rsp_ready(stripe_spike_rsp_ready),
        .stripe_spike_rsp_row(stripe_spike_rsp_row),
        .stripe_spike_rsp_column(stripe_spike_rsp_column),
        .stripe_spike_rsp_data(stripe_spike_rsp_data),
        .assembly_load_rd_en(assembly_load_rd_en),
        .assembly_load_rd_global_pos(assembly_load_rd_global_pos),
        .assembly_load_valid(assembly_load_valid),
        .assembly_load_global_pos(assembly_load_global_pos),
        .assembly_load_data96(assembly_load_data96),
        .core_input_load_valid(core_input_load_valid),
        .core_input_load_ready(core_input_load_ready),
        .core_input_load_row(core_input_load_row),
        .core_input_load_column(core_input_load_column),
        .core_input_load_channel_tile(core_input_load_channel_tile),
        .core_input_load_data(core_input_load_data),
        .core_input_load_commit(core_input_load_commit),
        .core_start_valid(supervisor_core_start_valid),
        .core_start_ready(supervisor_core_start_ready),
        .core_done(core_done),
        .core_fault(supervisor_core_fault),
        .core_output_frame_complete(core_output_frame_complete),
        .core_output_frame_records(core_output_frame_records),
        .crop_start_valid(crop_start_valid),
        .crop_start_ready(crop_start_ready), .crop_tile_h(crop_tile_h),
        .crop_row_start(crop_row_start),
        .crop_global_row_start(crop_global_row_start),
        .crop_output_row_count(crop_output_row_count),
        .crop_done(crop_done), .crop_fault(supervisor_crop_fault),
        .weight_remap_fault(supervisor_weight_remap_fault),
        .stem_run_completed_pulse(stem_run_completed_pulse),
        .core_run_completed_pulse(core_run_completed_pulse),
        .crop_run_completed_pulse(crop_run_completed_pulse),
        .total_cycles(total_cycles),
        .identity_records_loaded(identity_records_loaded),
        .spike_records_loaded(spike_records_loaded),
        .assembled_records_loaded(assembled_records_loaded)
    );

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stem_cycles <= '0;
            p24_core_cycles <= '0;
            crop_cycles <= '0;
            compact_weight_requests <= '0;
            activation_ddr_requests <= '0;
            p94_builds_started <= '0;
            p94_ordinary_generations <= '0;
            p94_g4_generations <= '0;
            p94_ordinary_w2_payload_commits <= '0;
            p94_g4_w2_payload_commits <= '0;
            p94_w2_payload_accepts <= '0;
            p94_w2_payload_rejects <= '0;
            p94_support_physical_commits <= '0;
            p94_builds_completed <= '0;
            p94_payload_seals <= '0;
            p94_support_seals <= '0;
            p94_publications <= '0;
            p94_publish_rejects <= '0;
            p94_active_payload_switches <= '0;
            p94_active_support_switches <= '0;
            p94_masks_emitted <= '0;
            p94_exact_masks <= '0;
            p94_dense_fallback_masks <= '0;
            p94_dropped_w2_commits <= '0;
            p94_poisoned_builds <= '0;
            p94_failopen_transitions <= '0;
            p94_session_disable_events <= '0;
            p94_policy_dense_bypasses <= '0;
            p94_policy_ineligible_starts <= '0;
            p94_exact_tag_match_masks <= '0;
            p94_tag_mismatch_exact_masks <= '0;
            p94_exact_skips_tag_exact <= '0;
            p94_recovered_skips <= '0;
            p94_recovered_skips_tag_exact <= '0;
            p94_fallback_skips <= '0;
            p94_expected_count_faults <= '0;
            p94_atomic_publish_mismatches <= '0;
            p94_query_before_publish_faults <= '0;
        end else begin
            if (start_valid && start_ready) begin
                stem_cycles <= '0;
                p24_core_cycles <= '0;
                crop_cycles <= '0;
                compact_weight_requests <= '0;
                activation_ddr_requests <= '0;
                p94_builds_started <= '0;
                p94_ordinary_generations <= '0;
                p94_g4_generations <= '0;
                p94_ordinary_w2_payload_commits <= '0;
                p94_g4_w2_payload_commits <= '0;
                p94_w2_payload_accepts <= '0;
                p94_w2_payload_rejects <= '0;
                p94_support_physical_commits <= '0;
                p94_builds_completed <= '0;
                p94_payload_seals <= '0;
                p94_support_seals <= '0;
                p94_publications <= '0;
                p94_publish_rejects <= '0;
                p94_active_payload_switches <= '0;
                p94_active_support_switches <= '0;
                p94_masks_emitted <= '0;
                p94_exact_masks <= '0;
                p94_dense_fallback_masks <= '0;
                p94_dropped_w2_commits <= '0;
                p94_poisoned_builds <= '0;
                p94_failopen_transitions <= '0;
                p94_session_disable_events <= '0;
                p94_policy_dense_bypasses <= '0;
                p94_policy_ineligible_starts <= '0;
                p94_exact_tag_match_masks <= '0;
                p94_tag_mismatch_exact_masks <= '0;
                p94_exact_skips_tag_exact <= '0;
                p94_recovered_skips <= '0;
                p94_recovered_skips_tag_exact <= '0;
                p94_fallback_skips <= '0;
                p94_expected_count_faults <= '0;
                p94_atomic_publish_mismatches <= '0;
                p94_query_before_publish_faults <= '0;
            end
            if (stem_run_completed_pulse)
                stem_cycles <= stem_cycles + stem_total_cycles_i;
            if (core_run_completed_pulse) begin
                p24_core_cycles <= p24_core_cycles + core_total_cycles_i;
                activation_ddr_requests <= activation_ddr_requests +
                                           core_activation_ddr_requests_i;
                p94_builds_started <= p94_builds_started +
                    core_p94_builds_started_i;
                p94_ordinary_generations <= p94_ordinary_generations +
                    core_p94_ordinary_generations_i;
                p94_g4_generations <= p94_g4_generations +
                    core_p94_g4_generations_i;
                p94_ordinary_w2_payload_commits <=
                    p94_ordinary_w2_payload_commits +
                    core_p94_ordinary_w2_payload_commits_i;
                p94_g4_w2_payload_commits <= p94_g4_w2_payload_commits +
                    core_p94_g4_w2_payload_commits_i;
                p94_w2_payload_accepts <= p94_w2_payload_accepts +
                    core_p94_w2_payload_accepts_i;
                p94_w2_payload_rejects <= p94_w2_payload_rejects +
                    core_p94_w2_payload_rejects_i;
                p94_support_physical_commits <=
                    p94_support_physical_commits +
                    core_p94_support_physical_commits_i;
                p94_builds_completed <= p94_builds_completed +
                    core_p94_builds_completed_i;
                p94_payload_seals <= p94_payload_seals +
                    core_p94_payload_seals_i;
                p94_support_seals <= p94_support_seals +
                    core_p94_support_seals_i;
                p94_publications <= p94_publications +
                    core_p94_publications_i;
                p94_publish_rejects <= p94_publish_rejects +
                    core_p94_publish_rejects_i;
                p94_active_payload_switches <=
                    p94_active_payload_switches +
                    core_p94_active_payload_switches_i;
                p94_active_support_switches <=
                    p94_active_support_switches +
                    core_p94_active_support_switches_i;
                p94_masks_emitted <= p94_masks_emitted +
                    core_p94_masks_emitted_i;
                p94_exact_masks <= p94_exact_masks +
                    core_p94_exact_masks_i;
                p94_dense_fallback_masks <= p94_dense_fallback_masks +
                    core_p94_dense_fallback_masks_i;
                p94_dropped_w2_commits <= p94_dropped_w2_commits +
                    core_p94_dropped_w2_commits_i;
                p94_poisoned_builds <= p94_poisoned_builds +
                    core_p94_poisoned_builds_i;
                p94_failopen_transitions <= p94_failopen_transitions +
                    core_p94_failopen_transitions_i;
                p94_session_disable_events <= p94_session_disable_events +
                    core_p94_session_disable_events_i;
                p94_policy_dense_bypasses <= p94_policy_dense_bypasses +
                    core_p94_policy_dense_bypasses_i;
                p94_policy_ineligible_starts <=
                    p94_policy_ineligible_starts +
                    core_p94_policy_ineligible_starts_i;
                p94_exact_tag_match_masks <= p94_exact_tag_match_masks +
                    core_p94_exact_tag_match_masks_i;
                p94_tag_mismatch_exact_masks <=
                    p94_tag_mismatch_exact_masks +
                    core_p94_tag_mismatch_exact_masks_i;
                p94_exact_skips_tag_exact <=
                    p94_exact_skips_tag_exact +
                    core_p94_exact_skips_tag_exact_i;
                p94_recovered_skips <= p94_recovered_skips +
                    core_p94_recovered_skips_i;
                p94_recovered_skips_tag_exact <=
                    p94_recovered_skips_tag_exact +
                    core_p94_recovered_skips_tag_exact_i;
                p94_fallback_skips <= p94_fallback_skips +
                    core_p94_fallback_skips_i;
                p94_expected_count_faults <= p94_expected_count_faults +
                    core_p94_expected_count_faults_i;
                p94_atomic_publish_mismatches <=
                    p94_atomic_publish_mismatches +
                    core_p94_atomic_publish_mismatches_i;
                p94_query_before_publish_faults <=
                    p94_query_before_publish_faults +
                    core_p94_query_before_publish_faults_i;
            end
            if (crop_run_completed_pulse)
                crop_cycles <= crop_cycles + crop_cycles_i;
            if (service_request_valid && service_request_ready)
                compact_weight_requests <= compact_weight_requests + 64'd1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic supervisor_core_clear_raw_prev_q;
    logic stem_image_cut_stalled_q;
    logic [15:0] stem_image_cut_stalled_addr_q;
    logic [29:0] stem_image_cut_stalled_data_q;
    logic stem_weight_cut_stalled_q;
    logic [9:0] stem_weight_cut_stalled_addr_q;
    logic [29:0] stem_weight_cut_stalled_data_q;
    logic stem_bias_cut_stalled_q;
    logic [3:0] stem_bias_cut_stalled_addr_q;
    logic signed [47:0] stem_bias_cut_stalled_data_q;
    logic [1:0] stem_image_cut_count_q;
    logic [1:0] stem_weight_cut_count_q;
    logic [1:0] stem_bias_cut_count_q;
    logic stem_weight_cut_clear_prev_q;
    initial begin
        if ((DW_TAPS_PER_PE != 2) && (DW_TAPS_PER_PE != 4) &&
            (DW_TAPS_PER_PE != 8) && (DW_TAPS_PER_PE != 16) && (DW_TAPS_PER_PE != 25))
            $fatal(1, "P24_STAGE12_DW_TAPS_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24_STAGE12_PHASE_MORPH_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $fatal(1, "P24_STAGE12_RSHR_RECEPTIVE_FIELD_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_PHASE_MORPH_STEM == 0))
            $fatal(1, "P24_STAGE12_RSHR_REQUIRES_PHASE_MORPH");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 1))
            $fatal(1, "P24_STAGE12_ROW_STREAMING_PARAMETER");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            ((ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION == 0)))
            $fatal(1, "P24_STAGE12_ROW_STREAMING_REQUIRES_PHASE_RSHR");
        if ((STEM_TAPS_PER_CYCLE != 1) &&
            (STEM_TAPS_PER_CYCLE != 4))
            $fatal(1, "P24_STAGE12_STEM_TAPS_PARAMETER");
        if ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24_STAGE12_G2_EXACT_SUPPORT_PARAMETER");
        if ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
            (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1))
            $fatal(1, "P24_STAGE12_G3_LIFETIME_PARAMETER");
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1))
            $fatal(1, "P24_STAGE12_G4_VERSIONED_PARAMETER");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "P24_STAGE12_G2_G4_COVERSION_PARAMETER");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (ENABLE_OP05_P24P8_E32 != 1))
            $fatal(1, "P24_STAGE12_OP05_P24P8_PARAMETER");
        if ((RESULT_JOIN_INPUT_FIFO_DEPTH != 2) &&
            (RESULT_JOIN_INPUT_FIFO_DEPTH != 4))
            $fatal(1, "P24_STAGE12_RESULT_JOIN_DEPTH_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "P24_STAGE12_PHASE_REQUIRES_SIGNED12");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            ((PE_COUNT != 24) || (POS_W != 14) ||
             (MAX_POSITIONS != 12544) ||
             (MAX_IDENTITY_RECORDS != 6272)))
            $fatal(1, "P24_STAGE12_PHASE_FIXED_GEOMETRY");
    end

    property p_phase_global_base_clear;
        @(posedge clk)
        (!rst_n || clear) |=>
            ((phase_global_position_base_q == 14'd0) &&
             !phase_global_position_base_valid_q);
    endproperty
    assert property (p_phase_global_base_clear);

    property p_phase_global_base_capture;
        @(posedge clk) disable iff (!rst_n || clear)
        phase_stripe_begin_fire |=>
            (phase_global_position_base_valid_q &&
             (phase_global_position_base_q ==
              $past(phase_global_position_base_raw)));
    endproperty
    assert property (p_phase_global_base_capture);

    property p_phase_global_base_stable_between_begins;
        @(posedge clk) disable iff (!rst_n || clear)
        !phase_stripe_begin_fire |=>
            $stable(phase_global_position_base_q);
    endproperty
    assert property (p_phase_global_base_stable_between_begins);

    property p_phase_global_base_certified_before_use;
        @(posedge clk) disable iff (!rst_n || clear)
        (phase_provider_raw_rd_req_valid || phase_spill_rd_req_valid ||
         phase_spill_rd_rsp_valid ||
         (phase_lease_active && core_start_valid)) |->
            phase_global_position_base_valid_q;
    endproperty
    assert property (p_phase_global_base_certified_before_use);

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            supervisor_core_clear_raw_prev_q <= 1'b0;
            stem_image_cut_stalled_q <= 1'b0;
            stem_image_cut_stalled_addr_q <= '0;
            stem_image_cut_stalled_data_q <= '0;
            stem_weight_cut_stalled_q <= 1'b0;
            stem_weight_cut_stalled_addr_q <= '0;
            stem_weight_cut_stalled_data_q <= '0;
            stem_bias_cut_stalled_q <= 1'b0;
            stem_bias_cut_stalled_addr_q <= '0;
            stem_bias_cut_stalled_data_q <= '0;
            stem_image_cut_count_q <= 2'd0;
            stem_weight_cut_count_q <= 2'd0;
            stem_bias_cut_count_q <= 2'd0;
            stem_weight_cut_clear_prev_q <= clear;
        end else begin
            if (stem_weight_cut_clear_prev_q &&
                (stem_image_cut_valid_q || stem_weight_cut_valid_q ||
                 stem_bias_cut_valid_q))
                $fatal(1, "P24_STAGE12_STEM_RESIDENT_CUT_SURVIVED_CLEAR");
            if ((stem_image_cut_count_q > 2'd1) ||
                (stem_weight_cut_count_q > 2'd1) ||
                (stem_bias_cut_count_q > 2'd1))
                $fatal(1, "P24_STAGE12_STEM_RESIDENT_CUT_COUNT_RANGE");
            if ((stem_image_cut_count_q[0] !== stem_image_cut_valid_q) ||
                (stem_weight_cut_count_q[0] !== stem_weight_cut_valid_q) ||
                (stem_bias_cut_count_q[0] !== stem_bias_cut_valid_q))
                $fatal(1, "P24_STAGE12_STEM_RESIDENT_CUT_COUNT_VALID_MISMATCH");

            if (stem_image_cut_stalled_q &&
                (!stem_image_cut_valid_q ||
                 (stem_image_cut_addr_q !==
                  stem_image_cut_stalled_addr_q) ||
                 (stem_image_cut_data_q !==
                  stem_image_cut_stalled_data_q)))
                $fatal(1, "P24_STAGE12_STEM_IMAGE_CUT_CHANGED_WHILE_STALLED");
            if (stem_weight_cut_stalled_q &&
                (!stem_weight_cut_valid_q ||
                 (stem_weight_cut_addr_q !==
                  stem_weight_cut_stalled_addr_q) ||
                 (stem_weight_cut_data_q !==
                  stem_weight_cut_stalled_data_q)))
                $fatal(1, "P24_STAGE12_STEM_WEIGHT_CUT_CHANGED_WHILE_STALLED");
            if (stem_bias_cut_stalled_q &&
                (!stem_bias_cut_valid_q ||
                 (stem_bias_cut_addr_q !== stem_bias_cut_stalled_addr_q) ||
                 (stem_bias_cut_data_q !==
                  stem_bias_cut_stalled_data_q)))
                $fatal(1, "P24_STAGE12_STEM_BIAS_CUT_CHANGED_WHILE_STALLED");

            if ((stem_image_cut_push && !stem_image_cut_pop &&
                 (stem_image_cut_count_q == 2'd1)) ||
                (stem_weight_cut_push && !stem_weight_cut_pop &&
                 (stem_weight_cut_count_q == 2'd1)) ||
                (stem_bias_cut_push && !stem_bias_cut_pop &&
                 (stem_bias_cut_count_q == 2'd1)))
                $fatal(1, "P24_STAGE12_STEM_RESIDENT_CUT_OVERFLOW");
            if ((stem_image_cut_pop &&
                 (stem_image_cut_count_q == 2'd0)) ||
                (stem_weight_cut_pop &&
                 (stem_weight_cut_count_q == 2'd0)) ||
                (stem_bias_cut_pop &&
                 (stem_bias_cut_count_q == 2'd0)))
                $fatal(1, "P24_STAGE12_STEM_RESIDENT_CUT_UNDERFLOW");

            if ((start_valid && start_ready) !==
                (supervisor_start_valid_gated &&
                 supervisor_start_ready_raw))
                $fatal(1, "P24_STAGE12_PUBLIC_SUPERVISOR_START_MISMATCH");
            if (start_valid && start_ready &&
                (stem_image_cut_valid_q || stem_weight_cut_valid_q ||
                 stem_bias_cut_valid_q))
                $fatal(1, "P24_STAGE12_START_WITH_PENDING_STEM_RESIDENT");
            if (stem_go &&
                (stem_image_cut_valid_q || stem_weight_cut_valid_q ||
                 stem_bias_cut_valid_q))
                $fatal(1, "P24_STAGE12_STEM_START_WITH_PENDING_RESIDENT");
            if (start_valid && start_ready &&
                (stem_image_wr_valid || stem_weight_wr_valid ||
                 stem_bias_wr_valid))
                $fatal(1, "P24_STAGE12_STEM_PRELOAD_OVERLAPS_START");
            if ((stem_image_cut_valid_q || stem_weight_cut_valid_q ||
                 stem_bias_cut_valid_q) && supervisor_start_ready_raw &&
                !stem_busy && !resident_write_ready)
                $fatal(1, "P24_STAGE12_STEM_RESIDENT_CUT_DRAIN_DEADLOCK");

            stem_image_cut_stalled_q <= stem_image_cut_valid_q &&
                                        !stem_image_cut_pop;
            if (stem_image_cut_valid_q && !stem_image_cut_pop) begin
                stem_image_cut_stalled_addr_q <= stem_image_cut_addr_q;
                stem_image_cut_stalled_data_q <= stem_image_cut_data_q;
            end
            stem_weight_cut_stalled_q <= stem_weight_cut_valid_q &&
                                         !stem_weight_cut_pop;
            if (stem_weight_cut_valid_q && !stem_weight_cut_pop) begin
                stem_weight_cut_stalled_addr_q <= stem_weight_cut_addr_q;
                stem_weight_cut_stalled_data_q <= stem_weight_cut_data_q;
            end
            stem_bias_cut_stalled_q <= stem_bias_cut_valid_q &&
                                       !stem_bias_cut_pop;
            if (stem_bias_cut_valid_q && !stem_bias_cut_pop) begin
                stem_bias_cut_stalled_addr_q <= stem_bias_cut_addr_q;
                stem_bias_cut_stalled_data_q <= stem_bias_cut_data_q;
            end

            unique case ({stem_image_cut_push, stem_image_cut_pop})
                2'b10: stem_image_cut_count_q <=
                    stem_image_cut_count_q + 1'b1;
                2'b01: stem_image_cut_count_q <=
                    stem_image_cut_count_q - 1'b1;
                default: stem_image_cut_count_q <= stem_image_cut_count_q;
            endcase
            unique case ({stem_weight_cut_push, stem_weight_cut_pop})
                2'b10: stem_weight_cut_count_q <=
                    stem_weight_cut_count_q + 1'b1;
                2'b01: stem_weight_cut_count_q <=
                    stem_weight_cut_count_q - 1'b1;
                default: stem_weight_cut_count_q <= stem_weight_cut_count_q;
            endcase
            unique case ({stem_bias_cut_push, stem_bias_cut_pop})
                2'b10: stem_bias_cut_count_q <=
                    stem_bias_cut_count_q + 1'b1;
                2'b01: stem_bias_cut_count_q <=
                    stem_bias_cut_count_q - 1'b1;
                default: stem_bias_cut_count_q <= stem_bias_cut_count_q;
            endcase
            stem_weight_cut_clear_prev_q <= clear;

            if ({start_cmd_clear_q, descriptor_clear_q,
                 weight_remap_clear_q, p24_core_clear_q, crop_clear_q} !==
                {5{supervisor_core_clear_raw_prev_q}})
                $fatal(1, "P24_STAGE12_LOCAL_CLEAR_DELAY_MISMATCH");
            if (descriptor_clear && descriptor_start_valid &&
                descriptor_start_ready)
                $fatal(1, "P24_STAGE12_DESCRIPTOR_START_DURING_CLEAR");
            if (descriptor_clear && descriptor_start_ready)
                $fatal(1, "P24_STAGE12_DESCRIPTOR_READY_DURING_CLEAR");
            if (start_cmd_clear && supervisor_core_start_valid &&
                supervisor_core_start_ready)
                $fatal(1, "P24_STAGE12_CORE_START_DURING_CLEAR");
            if (p24_core_clear_q && !external_compute_quiescent)
                $fatal(1, "P24_STAGE12_EXTERNAL_COMPUTE_ACTIVE_DURING_CLEAR");
            if (supervisor_core_clear_raw &&
                supervisor_core_clear_raw_prev_q)
                $fatal(1, "P24_STAGE12_CONSECUTIVE_INTERNAL_CLEAR");
            // Every raw-store clear delivered while a phase lease is active
            // must carry explicit quiesce and endpoint-idle certificates.
            // Do not qualify this invariant with row_commit_valid: that flag
            // is intentionally sticky across a completed epoch until the
            // next packer begin, so it cannot identify the reason for clear.
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                phase_lease_active &&
                (supervisor_core_clear_raw || p24_core_clear_q) &&
                !phase_raw_wr_quiesce)
                $fatal(1, "P24_STAGE12_ROW_STREAM_CLEAR_WITHOUT_RAW_QUIESCE");
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                phase_lease_active &&
                (supervisor_core_clear_raw || p24_core_clear_q) &&
                !phase_raw_clear_safe)
                $fatal(1, "P24_STAGE12_ROW_STREAM_CLEAR_WITH_RAW_ACTIVITY");
            if (phase_spill_rd_req_valid && phase_spill_rd_req_ready &&
                (phase_spill_rd_req_position[13:12] != 2'b00))
                $fatal(1, "P24_STAGE12_PHASE_SPILL_POSITION_TRUNCATION");
            if (phase_temp_wr_valid && phase_temp_wr_ready &&
                (phase_temp_wr_position[13:12] != 2'b00))
                $fatal(1, "P24_STAGE12_PHASE_TEMP_WRITE_TRUNCATION");
            if (phase_temp_rd_req_valid && phase_temp_rd_req_ready &&
                (phase_temp_rd_req_position[13:12] != 2'b00))
                $fatal(1, "P24_STAGE12_PHASE_TEMP_READ_TRUNCATION");
            supervisor_core_clear_raw_prev_q <= supervisor_core_clear_raw;

            if (done && (activation_ddr_requests != 0))
                $fatal(1, "P24_STAGE12_ACTIVATION_DDR_NONZERO");
            if (done &&
                (final_output_records != RECORD_COUNT_W'(2352)))
                $fatal(1, "P24_STAGE12_FINAL_RECORD_COUNT got=%0d",
                       final_output_records);
            if (service_request_valid && execution_stripe_mode &&
                (service_request_op < 17))
                $fatal(1, "P24_STAGE12_STRIPE_WEIGHT_REMAP got=%0d",
                       service_request_op);
            if (service_request_valid && !execution_stripe_mode &&
                (service_request_op > 16))
                $fatal(1, "P24_STAGE12_NORMAL_WEIGHT_REMAP got=%0d",
                       service_request_op);
        end
    end
    // synthesis translate_on
`endif
endmodule

// Small, independently testable release guard for the single resident RGB
// bank.  A phase-morph run consumes the source image exactly once; the legacy
// stripe path consumes it again for later stripes and therefore must retain
// the historical idle-only write boundary.
module v5_p24_stem_input_release_guard #(
    parameter integer ENABLE_PHASE_MORPH_STEM = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic start_fire,
    input  logic stem_run_completed_pulse,
    input  logic supervisor_start_ready,
    input  logic stem_busy,
    input  logic fault,
    output logic stem_input_released,
    output logic image_write_ready,
    output logic static_write_ready
);
    assign image_write_ready = rst_n && !clear && !fault && !stem_busy &&
        (supervisor_start_ready || stem_input_released);
    assign static_write_ready = rst_n && !clear &&
        supervisor_start_ready && !stem_busy;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || start_fire) begin
            stem_input_released <= 1'b0;
        end else if ((ENABLE_PHASE_MORPH_STEM != 0) &&
                     stem_run_completed_pulse) begin
            stem_input_released <= 1'b1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24_STEM_INPUT_RELEASE_PHASE_PARAMETER");
    end

    property p_non_phase_never_releases;
        @(posedge clk) disable iff (!rst_n || clear)
        (ENABLE_PHASE_MORPH_STEM == 0) |-> !stem_input_released;
    endproperty
    assert property (p_non_phase_never_releases);

    property p_release_sticky_until_boundary;
        @(posedge clk) disable iff (!rst_n || clear)
        stem_input_released && !start_fire |=> stem_input_released;
    endproperty
    assert property (p_release_sticky_until_boundary);
    // synthesis translate_on
`endif
endmodule
