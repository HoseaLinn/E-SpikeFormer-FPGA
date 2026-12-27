`timescale 1ns/1ps

// P24 Conv-Based SNN Core integration boundary.
//
// This revision closes a real, synthesizable local-replay loop for contiguous
// Stage1/Stage2 Conv operators:
//   * one native-72-bit banked activation provider,
//   * one P24 compact weight stage/active buffer,
//   * one 24-output local replay PE cluster,
//   * a pipelined Q6/MultiSpike postprocess path, and
//   * one compact P24 output frame store.
//
// Operators execute serially.  At a layer boundary the completed output frame
// is copied locally into the activation provider; no activation DDR request
// exists in this module.  Weight tiles may be staged while the current tile is
// computing.  The external Controller/AXI reader supplies compact weight and
// bias beats only after weight_tile_request handshakes.
//
// Residual/save-identity descriptors use the integrated P24 Q6 identity
// store.  Signed16 remains the default; USE_SIGNED12_IDENTITY selects the
// bit-exact native signed12 physical store and hard-faults any valid lane
// outside [-2048, 2047] without truncation.  A save mirrors each accepted
// postprocessed batch; a
// residual descriptor performs an ordered local read, bit-exact add before
// spike quantization, and may replace the saved identity in the same pass.
// Stage1 stem identity can be supplied through the explicit preload ABI.
// The current identity scope is C16/C32/C64 and at most 6,272 P24 records;
// unsupported identity geometry faults instead of silently dropping a skip.
module v5_p24_conv_snn_core #(
    parameter integer ENABLE_DUAL_POSITION = 0,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    // 2026-09-15: exact sparse high-bit correction and C16 paired components.
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer DW_TAPS_PER_PE = 2,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 48,
    // When set, the compact staged buffer and local replay operator are
    // supplied by the phase-shared Conv/Transformer compute fabric.  The
    // default keeps the historical self-contained hierarchy and ABI.
    parameter integer USE_EXTERNAL_COMPUTE = 0,
    parameter integer ENABLE_PAIRED_CONV_BORROW = 0,
    // Default zero preserves the board-proven signed16 identity hierarchy.
    // When one, the legacy store is not elaborated and four native 72-bit
    // signed12 banks implement the same external signed16 transaction ABI.
    parameter integer USE_SIGNED12_IDENTITY = 0,
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 0,
    // Exact dense-Conv activation-group suppression.  The provider emits one
    // sidecar mask per output position before the operator requests payload;
    // depthwise and unsupported geometries conservatively retain all groups.
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    // Global G2 uses a write-time canonical event-support sidecar instead of
    // rescanning the activation payload RAM.  The legacy switch above remains
    // an independently selectable ablation path.
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 0,
    // Global G3 permits certified reads from the final resident frame while
    // its last output-channel tile is still being committed.
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    // G4 removes capacity-safe local promotion bubbles without adding payload
    // BRAM.  The current activation lifetime occupies a circular bank span;
    // results stream into its free tail through the SDP write ports.  Any
    // transition whose two spans exceed the existing bank depth falls back to
    // the frozen frame-store promotion path.
    parameter integer ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 0,
    // Separate raw Stem lease and two resident stripe generations.
    parameter integer ENABLE_PHASE_G4_DUAL_BUFFER = 0,
    parameter integer ENABLE_LOAN_WEIGHT_PREFETCH = 0,
    parameter integer ENABLE_LOCAL_BPC_REPLAY = 0,
    // Exact registered product mapping; no extra arithmetic pipeline stage.
    parameter integer ENABLE_FULL_NATIVE_CONV_PRODUCT = 0,
    // -1 preserves the selected legacy half/full mapping.
    parameter integer CONV_NATIVE_PRODUCT_PE_COUNT = -1,
    // Default-off P94 path: payload RAM and exact-event support are built,
    // sealed, and published under one core-owned generation tag.  This is
    // deliberately separate from G2 so legacy G2 remains source-compatible.
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    // Default-off exact op05 output partition.  Tile0 keeps the production
    // P24 main array; tile1 is preloaded into the shared signed10 P8 sidecar
    // and both consume one activation/G2 event stream.
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    // The residual join must cover the ordered identity-store round trip.
    // Depth two is the frozen baseline; depth four is the latency-matched
    // elastic candidate and keeps all arithmetic and ordering bit-exact.
    parameter integer RESULT_JOIN_INPUT_FIFO_DEPTH = 2,
    parameter integer MAX_OPS = 32,
    parameter integer MAX_INPUT_H = 224,
    parameter integer MAX_INPUT_W = 224,
    parameter integer MAX_POSITIONS = 12544,
    parameter integer MAX_CHANNELS = 256,
    parameter integer MAX_OUTPUTS = 256,
    parameter integer MAX_GROUPS = (ENABLE_WINOGRAD_F23 ? 128 : 72),
    // 56x56x128 is the largest compact-P24 intermediate:
    // 3136 positions x ceil(128/24)=6 records = 18,816 records.
    parameter integer MAX_FRAME_RECORDS = 18816,
    // The largest residual identity is 56x56x32: 3136 x 2 P24 records.
    parameter integer MAX_IDENTITY_RECORDS = 6272,
    parameter integer PROVIDER_BANK_DEPTH =
        (ENABLE_PHASE_G4_DUAL_BUFFER != 0) ? 2048 : 1280,
    parameter integer PROVIDER_BANK_ADDR_W =
        (PROVIDER_BANK_DEPTH <= 1) ? 1 : $clog2(PROVIDER_BANK_DEPTH),
    parameter integer TILE_TAG_W = 16,
    parameter integer OP_W = (MAX_OPS <= 1) ? 1 : $clog2(MAX_OPS),
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    // The phase-shared fabric also serves the 1,000-class head and therefore
    // keeps a ten-bit output ABI even though Conv itself tops out at C256.
    parameter integer EXTERNAL_OUTPUT_W = 10,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer RECORD_ADDR_W =
        (MAX_FRAME_RECORDS <= 1) ? 1 : $clog2(MAX_FRAME_RECORDS),
    parameter integer RECORD_COUNT_W =
        (MAX_FRAME_RECORDS <= 1) ? 1 :
        $clog2(MAX_FRAME_RECORDS + 1),
    parameter integer OUTPUT_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1),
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

    // Campaign-stable op5/10/11/15/16 diagnostic mask. Descriptor loading
    // and execution must observe the same value; unconnected means all on.
    input  tri1 [4:0] winograd_layer_enable,
    input  tri0 [2:0] wino_abl_ctrl,

    // Descriptor RAM.  Descriptors are immutable after input_prepare begins.
    input  logic desc_wr_valid,
    output logic desc_wr_ready,
    input  logic [OP_W-1:0] desc_wr_index,
    input  logic [4:0] desc_logical_op,
    input  logic [15:0] desc_input_h,
    input  logic [15:0] desc_input_w,
    input  logic [15:0] desc_stored_row_base,
    input  logic [15:0] desc_stored_row_count,
    input  logic [RECORD_COUNT_W-1:0] desc_input_record_count,
    input  logic [15:0] desc_output_row_base,
    input  logic [15:0] desc_output_h,
    input  logic [15:0] desc_output_w,
    input  logic [POSITION_COUNT_W-1:0] desc_position_count,
    input  logic [CHANNEL_W-1:0] desc_input_channels,
    input  logic [GROUP_COUNT_W-1:0] desc_group_count,
    input  logic [1:0] desc_kernel_size,
    input  logic [1:0] desc_stride,
    input  logic [1:0] desc_padding,
    input  logic desc_depthwise,
    input  logic [OUTPUT_W-1:0] desc_output_channels,
    input  logic [RECORD_COUNT_W-1:0] desc_output_record_count,
    input  logic [5:0] desc_output_shift,
    input  logic desc_residual_add,
    input  logic desc_save_identity,

    // Configure descriptor zero and load its compact P24 input frame.
    input  logic input_prepare_valid,
    output logic input_prepare_ready,
    output logic input_prepare_done,
    input  logic input_load_valid,
    output logic input_load_ready,
    input  logic [15:0] input_load_row,
    input  logic [15:0] input_load_column,
    input  logic [CHANNEL_W-1:0] input_load_channel_tile,
    input  logic [PE_COUNT*3-1:0] input_load_data,
    input  logic input_load_commit,

    // Optional Stage1 stem-Q6 identity preload.  A begin/configure command is
    // followed by complete P24/P16/P8 signed16 records and one commit pulse.
    // The contract is independent of the spike-frame preload, but both must
    // finish before input_prepare/start can take ownership.
    input  logic identity_preload_begin_valid,
    output logic identity_preload_begin_ready,
    output logic identity_preload_begin_done,
    input  logic [POSITION_COUNT_W-1:0]
        identity_preload_position_count,
    input  logic [OUTPUT_W-1:0] identity_preload_channel_count,
    input  logic [RECORD_COUNT_W-1:0]
        identity_preload_record_count,
    input  logic identity_preload_wr_valid,
    output logic identity_preload_wr_ready,
    input  logic [POS_W-1:0] identity_preload_wr_position,
    input  logic [1:0] identity_preload_wr_tile,
    input  logic [4:0] identity_preload_wr_valid_lanes,
    input  logic [PE_COUNT*16-1:0] identity_preload_wr_q6,
    input  logic identity_preload_commit,
    output logic identity_preload_complete,

    // Liveness-certified Stage1 phase lease.  These ports are inert when
    // ENABLE_PHASE_MORPH_STEM=0 and therefore preserve the frozen core ABI.
    input  logic phase_morph_active,
    input  logic [POS_W-1:0] phase_morph_global_position_base,
    input  logic phase_capture_complete,
    input  logic phase_capture_rows_ready,
    input  logic phase_spill_complete,
    input  logic phase_temp_complete,

    input  logic phase_provider_raw_wr_valid,
    output logic phase_provider_raw_wr_ready,
    input  logic [3:0] phase_provider_raw_wr_bank,
    input  logic [PROVIDER_BANK_ADDR_W-1:0]
        phase_provider_raw_wr_addr,
    input  logic [71:0] phase_provider_raw_wr_data,
    output logic phase_provider_raw_wr_commit,
    output logic phase_provider_raw_wr_idle,
    input  logic phase_provider_raw_rd_req_valid,
    output logic phase_provider_raw_rd_req_ready,
    input  logic [3:0] phase_provider_raw_rd_req_bank,
    input  logic [PROVIDER_BANK_ADDR_W-1:0]
        phase_provider_raw_rd_req_addr,
    input  logic [13:0] phase_provider_raw_rd_req_tag,
    output logic phase_provider_raw_rd_rsp_valid,
    input  logic phase_provider_raw_rd_rsp_ready,
    output logic [13:0] phase_provider_raw_rd_rsp_tag,
    output logic [71:0] phase_provider_raw_rd_rsp_data,
    output logic phase_provider_raw_rd_idle,

    input  logic phase_identity_raw_wr_valid,
    output logic phase_identity_raw_wr_ready,
    input  logic [$clog2(MAX_IDENTITY_RECORDS)-1:0]
        phase_identity_raw_wr_addr,
    input  logic [287:0] phase_identity_raw_wr_data,
    output logic phase_identity_raw_wr_commit,
    output logic phase_identity_raw_wr_idle,
    output logic phase_identity_raw_rd_idle,

    output logic phase_spill_rd_req_valid,
    input  logic phase_spill_rd_req_ready,
    output logic [POS_W-1:0] phase_spill_rd_req_position,
    input  logic phase_spill_rd_rsp_valid,
    output logic phase_spill_rd_rsp_ready,
    input  logic [POS_W-1:0] phase_spill_rd_rsp_position,
    input  logic [71:0] phase_spill_rd_rsp_data,
    output logic phase_temp_wr_valid,
    input  logic phase_temp_wr_ready,
    output logic [POS_W-1:0] phase_temp_wr_position,
    output logic [255:0] phase_temp_wr_q6,
    output logic phase_temp_rd_req_valid,
    input  logic phase_temp_rd_req_ready,
    output logic [POS_W-1:0] phase_temp_rd_req_position,
    input  logic phase_temp_rd_rsp_valid,
    output logic phase_temp_rd_rsp_ready,
    input  logic [POS_W-1:0] phase_temp_rd_rsp_position,
    input  logic [255:0] phase_temp_rd_rsp_q6,

    input  logic start_valid,
    output logic start_ready,
    input  logic [OP_W:0] cfg_op_count,
    output logic busy,
    output logic done,
    output logic fault,
    output logic [4:0] core_state,

    // Compact per-output-tile weight service contract.
    output logic weight_tile_request_valid,
    input  logic weight_tile_request_ready,
    output logic [OP_W-1:0] weight_tile_request_op,
    output logic [4:0] weight_tile_request_tile,
    output logic [OUTPUT_W-1:0] weight_tile_request_output_base,
    output logic [OUTPUT_COUNT_W-1:0] weight_tile_request_output_count,
    output logic [GROUP_COUNT_W-1:0] weight_tile_request_group_count,
    output logic [TILE_TAG_W-1:0] weight_tile_request_tag,
    input  logic weight_data_valid,
    output logic weight_data_ready,
    input  logic [63:0] weight_data,
    input  logic weight_data_last,
    input  logic bias_data_valid,
    output logic bias_data_ready,
    input  logic [63:0] bias_data,
    input  logic bias_data_last,

    // Optional client-0 endpoint of v5_p24_shared_replay_compute_fabric.
    // These ports are inert when USE_EXTERNAL_COMPUTE=0.  Only narrow
    // AXI64/control/activation/result signals cross this boundary; the
    // 7,680-bit P24 weight row remains inside the unique shared fabric.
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
    // Legacy lending disables lookahead. The optional bounded lookahead
    // completes exposed work before recall; in either mode the
    // shared P24 fabric can be returned at a deterministic tile boundary.
    // pause is asserted by the owner before requesting that return.
    input  tri0 external_compute_interleave,
    input  tri0 external_compute_pause,
    output logic external_compute_quiescent,
    output logic external_compute_checkpoint,
    // Registered, READY-independent request to borrow the whole shared P24
    // fabric.  A parked request must remain visible while Transformer owns the
    // fabric and therefore cannot be derived from weight_tile_request_valid.
    output logic external_compute_loan_demand,
    output logic external_endpoint_fault,

    // Bit-exact P24/P16/P8 batch trace and resident final-frame readback.
    output logic result_valid,
    input  logic result_ready,
    output logic [OP_W-1:0] result_op,
    output logic [POS_W-1:0] result_position,
    output logic [OUTPUT_W-1:0] result_output_base,
    output logic [PE_COUNT-1:0] result_pe_mask,
    output logic [PE_COUNT*32-1:0] result_value_q6,
    output logic [PE_COUNT*3-1:0] result_spike_q0,

    input  logic output_read_req_valid,
    output logic output_read_req_ready,
    input  logic [RECORD_ADDR_W-1:0] output_read_req_addr,
    output logic output_read_rsp_valid,
    input  logic output_read_rsp_ready,
    output logic [RECORD_ADDR_W-1:0] output_read_rsp_addr,
    output logic [PE_COUNT*3-1:0] output_read_rsp_data,
    output logic output_frame_commit_valid,
    output logic [POS_W-1:0] output_frame_commit_position,
    output logic [TILE_TAG_W-1:0] output_frame_commit_tile_tag,
    output logic [POSITION_COUNT_W-1:0]
        output_frame_committed_positions,
    output logic output_frame_commit_certificate_valid,
    output logic output_frame_complete,
    output logic [RECORD_COUNT_W-1:0] output_frame_records,

    // Per-inference observability.
    output logic [63:0] total_cycles,
    output logic [63:0] completed_ops,
    output logic [63:0] completed_tiles,
    output logic [63:0] result_batches,
    output logic [63:0] local_replay_groups,
    output logic [63:0] local_promote_records,
    output logic [63:0] weight_compute_overlap_cycles,
    output logic [63:0] identity_read_batches,
    output logic [63:0] identity_write_batches,
    output logic [63:0] identity_bypass_batches,
    output logic [63:0] activation_ddr_requests,

    // P94 raw production observability.  Disabled configurations drive zero.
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
    typedef enum logic [4:0] {
        M_IDLE          = 5'd0,
        M_PREP_CFG      = 5'd1,
        M_PRELOAD       = 5'd2,
        M_READY         = 5'd3,
        M_IDENTITY_BEGIN= 5'd4,
        M_FRAME_BEGIN   = 5'd5,
        M_WAIT_WEIGHT   = 5'd6,
        M_WEIGHT_COPY   = 5'd7,
        M_OPERATOR_START= 5'd8,
        M_OPERATOR_RUN  = 5'd9,
        M_TILE_RECONFIG = 5'd10,
        M_NEXT_CFG      = 5'd11,
        M_PROMOTE       = 5'd12,
        M_FINISHED      = 5'd13,
        M_FRAME_DRAIN   = 5'd14,
        M_E32_TAIL_WAIT = 5'd15,
        M_E32_TAIL_COPY = 5'd16,
        M_E32_TAIL_DRAIN= 5'd17,
        M_SUPPORT_SEAL  = 5'd18,
        M_SUPPORT_PUBLISH=5'd19,
        M_BUILD_CONFIRM_PRELOAD=5'd20,
        M_BUILD_CONFIRM_G4=5'd21,
        M_BUILD_CONFIRM_PROMOTE=5'd22,
        M_PAIR_WEIGHT_WAIT = 5'd23,
        M_PAIR_WEIGHT_COPY = 5'd24,
        M_FAULT         = 5'd31
    } main_state_t;
    typedef enum logic [1:0] {
        W_IDLE,
        W_REQUEST,
        W_STREAM,
        W_READY
    } weight_state_t;

    (* fsm_encoding = "one_hot" *) main_state_t state_q;
    (* fsm_encoding = "one_hot" *) weight_state_t weight_state_q;
    // Remembers an exposed-but-stalled weight request.  The request side and
    // the shared staged-buffer side form an atomic rendezvous, so a loan
    // recall may suppress a request only before VALID has been observed.
    logic weight_request_committed_q;
    logic external_compute_loan_demand_q;
    logic loan_stop_common;
    logic loan_stop_idle;
    logic loan_stop_ready;
    logic loan_stop_boundary;
    logic loan_stop_parked_request;
    logic loan_demand_now;

    logic [4:0] logical_op_mem [0:MAX_OPS-1];
    logic [15:0] input_h_mem [0:MAX_OPS-1];
    logic [15:0] input_w_mem [0:MAX_OPS-1];
    logic [15:0] stored_row_base_mem [0:MAX_OPS-1];
    logic [15:0] stored_row_count_mem [0:MAX_OPS-1];
    logic [RECORD_COUNT_W-1:0] input_records_mem [0:MAX_OPS-1];
    logic [15:0] output_row_base_mem [0:MAX_OPS-1];
    logic [15:0] output_h_mem [0:MAX_OPS-1];
    // Precompute the exact 16-bit row bound on the same descriptor commit
    // edge. Keep original wrap/unknown/reset semantics and fault visibility.
    // This removes the descriptor-mux -> adder -> comparator chain from the
    // same-cycle G4 write protocol fault; no diagnostic is delayed.
    logic [15:0] output_row_end_mem [0:MAX_OPS-1];
    logic [15:0] output_w_mem [0:MAX_OPS-1];
    // 26101618: decode immutable output geometry on the descriptor V0
    // commit edge. Keep payload unreset, exactly like width/channel memories.
    // A never-written slot has unknown source fields, whose plain-case
    // reference rejects the profile; INIT=0 preserves that startup result.
    // GEN_GEOMETRY_METADATA_DECL_BEGIN
    (* ram_style="distributed" *) logic generation_geometry_mem [0:MAX_OPS-1];
    initial begin
        for (integer gi=0; gi<MAX_OPS; gi=gi+1)
            generation_geometry_mem[gi] = 1'b0;
    end
    // GEN_GEOMETRY_METADATA_DECL_END

    function automatic logic generation_geometry_profile_supported(
        input integer width,
        input integer channels
    );
        begin
            case ({width, channels})
                {32'd224, 32'd3}: generation_geometry_profile_supported = 1'b1;
                {32'd112, 32'd16}: generation_geometry_profile_supported = 1'b1;
                {32'd112, 32'd32}: generation_geometry_profile_supported = 1'b1;
                {32'd112, 32'd64}: generation_geometry_profile_supported = 1'b1;
                {32'd56, 32'd32}: generation_geometry_profile_supported = 1'b1;
                {32'd56, 32'd64}: generation_geometry_profile_supported = 1'b1;
                {32'd56, 32'd128}: generation_geometry_profile_supported = 1'b1;
                {32'd28, 32'd64}: generation_geometry_profile_supported = 1'b1;
                {32'd28, 32'd128}: generation_geometry_profile_supported = 1'b1;
                {32'd28, 32'd256}: generation_geometry_profile_supported = 1'b1;
                default: generation_geometry_profile_supported = 1'b0;
            endcase
        end
    endfunction
    logic [POSITION_COUNT_W-1:0] positions_mem [0:MAX_OPS-1];
    logic [CHANNEL_W-1:0] input_channels_mem [0:MAX_OPS-1];
    // 26101316: G4 geometry is immutable descriptor data. Decode it on the
    // existing V0 commit edge, beside its source fields, so current_op_q no
    // longer drives geometry arithmetic in the run-time READY/address cone.
    // No descriptor acceptance, configuration or compute latency is added.
    (* ram_style="distributed" *) logic [PROVIDER_BANK_ADDR_W:0]
        g4_normal_input_span_mem [0:MAX_OPS-1],
        g4_normal_output_span_mem [0:MAX_OPS-1],
        g4_phase_input_span_mem [0:MAX_OPS-1],
        g4_phase_output_span_mem [0:MAX_OPS-1];
    (* ram_style="distributed" *) logic g4_normal_fit_mem [0:MAX_OPS-1];
    (* ram_style="distributed" *) logic g4_phase_fit_mem [0:MAX_OPS-1];

    logic [GROUP_COUNT_W-1:0] group_count_mem [0:MAX_OPS-1];
    logic [1:0] kernel_size_mem [0:MAX_OPS-1];
    logic [1:0] stride_mem [0:MAX_OPS-1];
    logic [1:0] padding_mem [0:MAX_OPS-1];
    logic depthwise_mem [0:MAX_OPS-1];
    logic [OUTPUT_W-1:0] output_channels_mem [0:MAX_OPS-1];
    logic [RECORD_COUNT_W-1:0] output_records_mem [0:MAX_OPS-1];
    logic [5:0] output_shift_mem [0:MAX_OPS-1];
    logic residual_add_mem [0:MAX_OPS-1];
    logic save_identity_mem [0:MAX_OPS-1];
    // Shadow registers eliminating runtime *_mem[current_op_q] LUTRAM reads ([06]).
    logic [15:0] op2_output_row_base_q;
    logic [POSITION_COUNT_W-1:0] op2_positions_q;
    logic [4:0] op0_logical_op_q;
    logic [4:0] next_op_logical_op_q;
    (* max_fanout = 24 *) logic [4:0] cur_logical_op_q;
    logic [15:0] op0_input_h_q;
    logic [15:0] next_op_input_h_q;
    (* max_fanout = 24 *) logic [15:0] cur_input_h_q;
    logic [15:0] op0_input_w_q;
    logic [15:0] next_op_input_w_q;
    (* max_fanout = 24 *) logic [15:0] cur_input_w_q;
    logic [15:0] op0_stored_row_base_q;
    logic [15:0] next_op_stored_row_base_q;
    (* max_fanout = 24 *) logic [15:0] cur_stored_row_base_q;
    logic [15:0] op0_stored_row_count_q;
    logic [15:0] next_op_stored_row_count_q;
    (* max_fanout = 24 *) logic [15:0] cur_stored_row_count_q;
    logic [RECORD_COUNT_W-1:0] op0_input_records_q;
    logic [RECORD_COUNT_W-1:0] next_op_input_records_q;
    (* max_fanout = 24 *) logic [RECORD_COUNT_W-1:0] cur_input_records_q;
    logic [15:0] op0_output_row_base_q;
    logic [15:0] next_op_output_row_base_q;
    (* max_fanout = 24 *) logic [15:0] cur_output_row_base_q;
    logic [15:0] op0_output_h_q;
    logic [15:0] next_op_output_h_q;
    (* max_fanout = 24 *) logic [15:0] cur_output_h_q;
    logic [15:0] op0_output_row_end_q;
    logic [15:0] next_op_output_row_end_q;
    (* max_fanout = 24 *) logic [15:0] cur_output_row_end_q;
    logic [15:0] op0_output_w_q;
    logic [15:0] next_op_output_w_q;
    (* max_fanout = 24 *) logic [15:0] cur_output_w_q;
    logic op0_generation_geometry_q;
    logic next_op_generation_geometry_q;
    (* max_fanout = 24 *) logic cur_generation_geometry_q;
    logic [POSITION_COUNT_W-1:0] op0_positions_q;
    logic [POSITION_COUNT_W-1:0] next_op_positions_q;
    (* max_fanout = 24 *) logic [POSITION_COUNT_W-1:0] cur_positions_q;
    logic [CHANNEL_W-1:0] op0_input_channels_q;
    logic [CHANNEL_W-1:0] next_op_input_channels_q;
    (* max_fanout = 24 *) logic [CHANNEL_W-1:0] cur_input_channels_q;
    logic [PROVIDER_BANK_ADDR_W:0] op0_g4_normal_input_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] next_op_g4_normal_input_span_q;
    (* max_fanout = 24, extract_reset = "no", extract_enable = "no" *)
    logic [PROVIDER_BANK_ADDR_W:0] cur_g4_normal_input_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] op0_g4_normal_output_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] next_op_g4_normal_output_span_q;
    (* max_fanout = 24, extract_reset = "no", extract_enable = "no" *)
    logic [PROVIDER_BANK_ADDR_W:0] cur_g4_normal_output_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] op0_g4_phase_input_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] next_op_g4_phase_input_span_q;
    (* max_fanout = 24, extract_reset = "no", extract_enable = "no" *)
    logic [PROVIDER_BANK_ADDR_W:0] cur_g4_phase_input_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] op0_g4_phase_output_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] next_op_g4_phase_output_span_q;
    (* max_fanout = 24, extract_reset = "no", extract_enable = "no" *)
    logic [PROVIDER_BANK_ADDR_W:0] cur_g4_phase_output_span_q;
    logic op0_g4_normal_fit_q;
    logic next_op_g4_normal_fit_q;
    (* max_fanout = 24, extract_reset = "no", extract_enable = "no" *)
    logic cur_g4_normal_fit_q;
    logic op0_g4_phase_fit_q;
    logic next_op_g4_phase_fit_q;
    (* max_fanout = 24, extract_reset = "no", extract_enable = "no" *)
    logic cur_g4_phase_fit_q;
    logic [GROUP_COUNT_W-1:0] op0_group_count_q;
    logic [GROUP_COUNT_W-1:0] next_op_group_count_q;
    (* max_fanout = 24 *) logic [GROUP_COUNT_W-1:0] cur_group_count_q;
    logic [1:0] op0_kernel_size_q;
    logic [1:0] next_op_kernel_size_q;
    (* max_fanout = 24 *) logic [1:0] cur_kernel_size_q;
    logic [1:0] op0_stride_q;
    logic [1:0] next_op_stride_q;
    (* max_fanout = 24 *) logic [1:0] cur_stride_q;
    logic [1:0] op0_padding_q;
    logic [1:0] next_op_padding_q;
    (* max_fanout = 24 *) logic [1:0] cur_padding_q;
    logic op0_depthwise_q;
    logic next_op_depthwise_q;
    (* max_fanout = 24 *) logic cur_depthwise_q;
    logic [OUTPUT_W-1:0] op0_output_channels_q;
    logic [OUTPUT_W-1:0] next_op_output_channels_q;
    (* max_fanout = 24 *) logic [OUTPUT_W-1:0] cur_output_channels_q;
    logic [RECORD_COUNT_W-1:0] op0_output_records_q;
    logic [RECORD_COUNT_W-1:0] next_op_output_records_q;
    (* max_fanout = 24 *) logic [RECORD_COUNT_W-1:0] cur_output_records_q;
    logic [5:0] op0_output_shift_q;
    logic [5:0] next_op_output_shift_q;
    (* max_fanout = 24 *) logic [5:0] cur_output_shift_q;
    logic op0_residual_add_q;
    logic next_op_residual_add_q;
    (* max_fanout = 24 *) logic cur_residual_add_q;
    logic op0_save_identity_q;
    logic next_op_save_identity_q;
    (* max_fanout = 24 *) logic cur_save_identity_q;

    logic prepared_q;
    logic fault_q;
    logic done_q;
    logic [OP_W:0] op_count_q;
    logic [OP_W-1:0] current_op_q;
    logic [4:0] current_tile_q;
    logic [4:0] prefetch_tile_q;
    logic prefetch_next_op_q;
    // The descriptor arrays are written while idle and may infer LUTRAM.
    // Do not let their asynchronous current_op_q read feed the result/ready
    // network.  These per-operator hot controls are captured by the existing
    // provider configuration handshake, well before any result can arrive.
    // Keeping the three controls together also preserves the atomic contract
    // between result output, frame storage, and identity storage.
    (* keep = "true", max_fanout = 32 *) logic [5:0]
        current_output_shift_q;
    (* keep = "true", max_fanout = 32 *) logic
        current_residual_add_q;
    (* keep = "true", max_fanout = 32 *) logic
        current_save_identity_q;
    // Output-frame geometry is immutable for an operator.  Capture it on the
    // same provider-configuration handshake as the other hot controls so an
    // asynchronous descriptor read and current_op_q decode cannot reach the
    // frame-store BRAM control pins.  These payload registers intentionally
    // have no reset: frame_begin_valid_i is unreachable until one of the two
    // configuration handshakes below has loaded them.
    (* keep = "true", max_fanout = 32 *)
    logic [POSITION_COUNT_W-1:0] current_frame_position_count_q;
    (* keep = "true", max_fanout = 32 *)
    logic [CHANNEL_W-1:0] current_frame_channel_count_q;
    (* keep = "true", max_fanout = 32 *)
    logic [RECORD_COUNT_W-1:0] current_frame_record_count_q;
    // Promotion walks the immutable input geometry for the newly selected
    // operator.  Keep local copies beside the promotion counters so neither
    // the descriptor RAM address decode nor current_op_q reaches their CE/D
    // cones during the one-record-per-cycle response stream.
    (* keep = "true", max_fanout = 16 *)
    logic [RECORD_COUNT_W-1:0] current_promote_record_count_q;
    (* keep = "true", max_fanout = 16 *)
    logic [CHANNEL_W-1:0] current_promote_channel_count_q;
    (* keep = "true", max_fanout = 16 *)
    logic [15:0] current_promote_width_q;
    (* keep = "true", max_fanout = 16 *)
    logic [GROUP_COUNT_W-1:0] current_group_count_q;
    (* keep = "true", max_fanout = 16 *)
    logic current_depthwise_q;
    // Initial-frame preload correctness is bounded by MAX_FRAME_RECORDS, not
    // by the 64-bit performance-counter ABI used elsewhere in the Core.  Keep
    // this live completion counter at the descriptor's exact width so its
    // increment-plus-commit check cannot build a 64-bit carry chain into the
    // main state/fault registers.
    logic [RECORD_COUNT_W-1:0] preload_records_q;
    logic [RECORD_COUNT_W:0] preload_records_after_fire;
    // Break the Stage12 raw-response/tag cone before it reaches the preload
    // counter carry chain and the main state/fault controls.  Stage12 presents
    // COMMIT only after the final accepted LOAD, so this registered accounting
    // event changes neither the accepted record count nor the READY edge.
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no" *)
    logic provider_load_account_q;
    logic [63:0] tile_result_batches_q;
    // Snapshot the modular final index before any result can be accepted.
    // This removes descriptor decode plus increment/equality from the RUN
    // completion control path without changing its acceptance edge.
    logic [63:0] last_batch_index_q;
    logic operator_done_seen_q;
    initial begin
        if ((ENABLE_PAIRED_CONV_BORROW != 0) &&
            ((ENABLE_PAIRED_CONV_BORROW != 1) || (USE_EXTERNAL_COMPUTE != 0) ||
             (ENABLE_LOCAL_BPC_REPLAY != 1) || (ENABLE_OP05_P24P8_E32 != 0) ||
             (PE_COUNT != 24) || (LANES != 32) || (BW_ACC != 48) ||
             (EXTERNAL_OUTPUT_W < OUTPUT_W)))
            $fatal(1,"PAIR_CONV_STATIC_CONTRACT");
    end
    logic pair_active_q;
    logic pair_stage_external_q;
    logic pair_g4_tail_q;
    wire pair_eligible;

    logic op05_p24p8_active_q;
    logic op05_p24p8_candidate;
    logic [63:0] expected_tile_result_batches;
    (* keep = "true", max_fanout = 16 *) logic identity_preload_open_q;
    logic identity_preloaded_q;

    logic [RECORD_COUNT_W-1:0] promote_issue_q;
    logic [RECORD_COUNT_W-1:0] promote_retire_q;
    logic [15:0] promote_row_q;
    logic [15:0] promote_column_q;
    logic [4:0] promote_tile_q;

    // Descriptor geometry is validated once, immediately after each write.
    // Runtime control consumes only these one-bit caches; no descriptor
    // multiplier or long comparison tree is allowed in the active FSM cone.
    logic [MAX_OPS-1:0] descriptor_written_q;
    logic [MAX_OPS-1:0] descriptor_epoch_q;
    logic [MAX_OPS-1:0] descriptor_valid_q;
    logic [MAX_OPS-1:0] descriptor_pair_valid_q;
    logic descriptor_validation_idle;
    logic current_descriptor_ok;
    logic current_descriptor_pair_ok;
    logic [OP_W-1:0] cur_op_plus1_q;
    logic cur_has_next_op_q;
    logic cur_descriptor_pair_ok_q;

    typedef struct packed {
        logic [OP_W-1:0] index;
        logic epoch;
        logic [4:0] logical_op;
        logic [15:0] input_h;
        logic [15:0] input_w;
        logic [15:0] stored_row_base;
        logic [15:0] stored_row_count;
        logic [RECORD_COUNT_W-1:0] input_records;
        logic [15:0] output_row_base;
        logic [15:0] output_h;
        logic [15:0] output_w;
        logic [POSITION_COUNT_W-1:0] positions;
        logic [CHANNEL_W-1:0] input_channels;
        logic [GROUP_COUNT_W-1:0] group_count;
        logic [1:0] kernel_size;
        logic [1:0] stride;
        logic [1:0] padding;
        logic depthwise;
        logic [OUTPUT_W-1:0] output_channels;
        logic [RECORD_COUNT_W-1:0] output_records;
        logic [5:0] output_shift;
        logic residual_add;
        logic save_identity;
    } descriptor_validate_raw_t;

    logic descriptor_v0_valid_q;
    logic descriptor_v1_valid_q;
    logic descriptor_v2_valid_q;
    logic descriptor_v3_valid_q;
    descriptor_validate_raw_t descriptor_v0_q;
    descriptor_validate_raw_t descriptor_v1_raw_q;
    descriptor_validate_raw_t descriptor_v2_raw_q;
    logic [31:0] descriptor_v1_positions_q;
    logic [31:0] descriptor_v1_input_spatial_q;
    logic [4:0] descriptor_v1_input_tiles_q;
    logic [4:0] descriptor_v1_output_tiles_q;
    logic [15:0] descriptor_v1_groups_q;
    logic descriptor_v1_kernel_valid_q;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_normal_input_span;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_normal_output_span;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_phase_input_span;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_phase_output_span;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_v1_normal_input_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_v1_normal_output_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_v1_phase_input_span_q;
    logic [PROVIDER_BANK_ADDR_W:0] descriptor_v1_phase_output_span_q;
    logic [31:0] descriptor_v2_positions_q;
    logic [31:0] descriptor_v2_input_records_q;
    logic [31:0] descriptor_v2_output_records_q;
    logic [4:0] descriptor_v2_input_tiles_q;
    logic [4:0] descriptor_v2_output_tiles_q;
    logic [15:0] descriptor_v2_groups_q;
    logic descriptor_v2_kernel_valid_q;
    logic [OP_W-1:0] descriptor_v3_index_q;
    logic descriptor_v3_epoch_q;
    logic descriptor_v3_ok_q;

    // Pair checks are also localized to descriptor-write time.  Two
    // candidates cover an arbitrary rewrite with both neighbours.
    logic descriptor_pair_left_valid_q;
    logic descriptor_pair_right_valid_q;
    logic [OP_W-1:0] descriptor_pair_left_index_q;
    logic [OP_W-1:0] descriptor_pair_right_index_q;
    logic descriptor_pair_left_epoch_a_q;
    logic descriptor_pair_left_epoch_b_q;
    logic descriptor_pair_right_epoch_a_q;
    logic descriptor_pair_right_epoch_b_q;
    logic descriptor_pair_left_ok_q;
    logic descriptor_pair_right_ok_q;

    logic [4:0] current_tile_count;
    logic [4:0] prefetch_output_count;
    logic [OUTPUT_W-1:0] current_output_base;
    logic [OUTPUT_W-1:0] prefetch_output_base;
    logic [PE_COUNT-1:0] current_pe_mask;
    logic [PE_COUNT-1:0] prefetch_pe_mask;
    logic [TILE_TAG_W-1:0] current_tile_tag;
    logic [TILE_TAG_W-1:0] prefetch_tile_tag;

    // Declared before the provider/weight wiring because both blocks consume
    // the promotion response and stage-ready signals.
    logic frame_begin_valid_i;
    logic frame_begin_ready_i;
    logic frame_begin_fire;
    logic frame_write_ready_i;
    logic frame_fault_i;
    logic frame_read_req_valid_i;
    logic frame_read_req_ready_i;
    logic frame_read_req_ready_ext_i;
    logic [RECORD_ADDR_W-1:0] frame_read_req_addr_i;
    logic frame_read_rsp_valid_i;
    logic frame_read_rsp_ready_i;
    logic [RECORD_ADDR_W-1:0] frame_read_rsp_addr_i;
    logic [PE_COUNT*3-1:0] frame_read_rsp_data_i;
    logic frame_external_read_window;
    logic weight_stage_weight_ready_i;
    logic weight_stage_bias_ready_i;

    logic identity_frame_begin_valid_i;
    logic identity_frame_begin_ready_i;
    logic [POSITION_COUNT_W-1:0] identity_frame_positions_i;
    logic [OUTPUT_W-1:0] identity_frame_channels_i;
    logic [RECORD_COUNT_W-1:0] identity_frame_records_i;
    logic identity_store_wr_valid;
    logic identity_store_wr_ready;
    logic [POS_W-1:0] identity_store_wr_position;
    logic [1:0] identity_store_wr_tile;
    logic [4:0] identity_store_wr_valid_lanes;
    logic [PE_COUNT*16-1:0] identity_store_wr_q6;
    logic identity_store_wr_idle;
    logic identity_store_wr_cmd_idle_i;
    logic identity_store_wr_commit;
    logic identity_store_rd_req_valid;
    logic identity_store_rd_req_ready;
    logic [POS_W-1:0] identity_store_rd_req_position;
    logic [1:0] identity_store_rd_req_tile;
    logic [2:0] identity_join_rd_req_tile;
    logic identity_store_rd_rsp_valid;
    logic identity_store_rd_rsp_ready;
    logic [POS_W-1:0] identity_store_rd_rsp_position;
    logic [1:0] identity_store_rd_rsp_tile;
    logic [PE_COUNT*16-1:0] identity_store_rd_rsp_q6;
    logic identity_store_configured;
    logic identity_store_frame_complete;
    logic identity_store_fault;
    logic [POSITION_COUNT_W-1:0] identity_active_positions;
    logic [OUTPUT_W-1:0] identity_active_channels;
    logic [RECORD_COUNT_W-1:0] identity_active_records;
    logic identity_shape_match;
    logic identity_tile_bridge_fault;
    logic identity_tile_bridge_fault_q;
    logic phase_morph_active_q;
    logic phase_morph_active_i;
    logic phase_rshr_active_i;
    logic phase_stem_identity_op;
    logic phase_temp_identity_op;
    logic phase_temp_save_op;
    logic selected_identity_shape_match;
    logic identity_dispatch_wr_ready;
    logic phase_identity_raw_rd_req_valid;
    logic phase_identity_raw_rd_req_ready;
    logic [$clog2(MAX_IDENTITY_RECORDS)-1:0]
        phase_identity_raw_rd_req_addr;
    logic [13:0] phase_identity_raw_rd_req_tag;
    logic phase_identity_raw_rd_rsp_valid;
    logic phase_identity_raw_rd_rsp_ready;
    logic [13:0] phase_identity_raw_rd_rsp_tag;
    logic [287:0] phase_identity_raw_rd_rsp_data;
    logic normal_identity_rd_req_valid;
    logic normal_identity_rd_req_ready;
    logic normal_identity_rd_req_ready_no_phase_arb;
    logic normal_identity_rd_rsp_valid;
    logic normal_identity_rd_rsp_ready;
    logic [POS_W-1:0] normal_identity_rd_rsp_position;
    logic [1:0] normal_identity_rd_rsp_tile;
    logic [PE_COUNT*16-1:0] normal_identity_rd_rsp_q6;
    logic [POS_W:0] phase_global_identity_position;
    logic [POS_W:0] phase_global_identity_rsp_position;
    // Phase identity geometry is immutable for an operator.  Capture its
    // rebased offsets and bounds with the existing atomic provider-config
    // handshake so active raw reads do not traverse asynchronous descriptor
    // LUTRAM, compare/subtract logic, the ordered join, and 24 BRAM banks in
    // one cycle.
    logic [POS_W:0] phase_stem_identity_offset_q;
    // 2026-09-17: the stripe base is stable before provider configuration.
    // Fold its sum with the local offset here, removing one request-time
    // adder from address validation and the core-wide control enables.
    logic [POS_W:0] phase_global_stem_offset_q;
    logic [POS_W:0] phase_temp_identity_offset_q;
    logic [POS_W:0] phase_stem_position_limit_q;
    logic [POS_W:0] phase_temp_position_limit_q;
    logic [POS_W:0] phase_current_position_limit_q;
    logic phase_temp_base_valid_q;
    logic [POS_W:0] phase_spill_req_position_ext;
    logic [POS_W:0] phase_temp_req_position_ext;
    logic [POS_W:0] phase_temp_rsp_position_ext;
    logic [POS_W-1:0] phase_temp_logical_rsp_position;
    logic phase_stem_req_ready;
    logic phase_stem_rsp_valid;
    logic phase_stem_rsp_ready;
    logic [POS_W-1:0] phase_stem_rsp_position;
    logic [PE_COUNT*16-1:0] phase_stem_rsp_q6;
    logic [143:0] phase_selected_main144;
    logic [159:0] phase_reconstructed_q10;
    logic phase_identity_response_tag_fault;
    logic phase_identity_response_tag_fault_q;
    logic phase_identity_address_fault;
    logic phase_identity_address_fault_q;
    logic phase_temp_response_tag_fault;
    logic phase_temp_response_tag_fault_q;
    // The phase-temp response used to drive the ordered join directly.  Its
    // range comparison then propagated through the join's sticky-fault cone
    // and every core-wide state CE in one cycle.  This one-entry elastic wall
    // captures the complete response and its diagnostic together.  It is
    // throughput-neutral (consume and replace may occur on the same edge)
    // while adding one fixed response-latency cycle.
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic phase_temp_rsp_hold_valid_q;
    logic [POS_W-1:0] phase_temp_rsp_hold_position_q;
    logic [255:0] phase_temp_rsp_hold_q6_q;
    logic phase_temp_rsp_hold_bad_q;
    logic phase_temp_rsp_hold_ready;
    logic phase_temp_rsp_accept;

    function automatic [4:0] records_for_channels24(input integer channels);
        begin
            unique case (channels)
                3, 16, 24: records_for_channels24 = 5'd1;
                32:        records_for_channels24 = 5'd2;
                64:        records_for_channels24 = 5'd3;
                128:       records_for_channels24 = 5'd6;
                256:       records_for_channels24 = 5'd11;
                default:   records_for_channels24 = '0;
            endcase
        end
    endfunction

    // Exact per-bank circular span for the normal 17-operator program.  G4 is
    // deliberately fail-closed for any other geometry (including PhaseMorph
    // stripes) until a separate capacity certificate is added for that
    // lifetime domain.  Constants avoid inserting a live descriptor multiply
    // into the operator-boundary control path.
    function automatic [PROVIDER_BANK_ADDR_W:0] normal_provider_bank_span(
        input integer rows,
        input integer width,
        input integer channels
    );
        begin
            normal_provider_bank_span = '0;
            unique case (width)
                112: if ((rows == 112) && (channels == 16))
                         normal_provider_bank_span =
                             (PROVIDER_BANK_ADDR_W+1)'(784);
                56: if (rows == 56) begin
                    unique case (channels)
                        32: normal_provider_bank_span =
                                (PROVIDER_BANK_ADDR_W+1)'(392);
                        64: normal_provider_bank_span =
                                (PROVIDER_BANK_ADDR_W+1)'(616);
                        128: normal_provider_bank_span =
                                 (PROVIDER_BANK_ADDR_W+1)'(1176);
                        default: normal_provider_bank_span = '0;
                    endcase
                end
                28: begin
                    unique case (channels)
                        64: normal_provider_bank_span =
                                (rows == 28) ?
                                (PROVIDER_BANK_ADDR_W+1)'(168) : '0;
                        128: normal_provider_bank_span =
                                 (rows == 28) ?
                                 (PROVIDER_BANK_ADDR_W+1)'(308) : '0;
                        256: normal_provider_bank_span =
                                 (rows == 28) ?
                                 (PROVIDER_BANK_ADDR_W+1)'(560) : '0;
                        default: normal_provider_bank_span = '0;
                    endcase
                end
                default: normal_provider_bank_span = '0;
            endcase
        end
    endfunction

    function automatic [POS_W:0] phase_row_base112(
        input logic [15:0] row_value
    );
        integer row_position;
        begin
            // 112 = 64 + 32 + 16; keep address rebasing multiplier-free.
            row_position = (integer'(row_value) << 6) +
                           (integer'(row_value) << 5) +
                           (integer'(row_value) << 4);
            phase_row_base112 = (POS_W+1)'(row_position);
        end
    endfunction

    function automatic [PE_COUNT-1:0] low_mask(input integer count);
        integer index;
        begin
            low_mask = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                low_mask[index] = (index < count);
        end
    endfunction

    function automatic [OUTPUT_W-1:0] tile_to_output_base(
        input logic [4:0] tile
    );
        logic [OUTPUT_W-1:0] extended;
        begin
            extended = OUTPUT_W'(tile);
            tile_to_output_base = (extended << 4) + (extended << 3);
        end
    endfunction

    function automatic [15:0] descriptor_groups24(
        input logic [CHANNEL_W-1:0] channels,
        input logic [1:0] kernel_code,
        input logic depthwise
    );
        logic [15:0] reduction;
        begin
            reduction = '0;
            if (depthwise) begin
                unique case (kernel_code)
                    2'd1: descriptor_groups24 = 16'd1;
                    // K3 remains at most four-wide when the K7 datapath is
                    // configured for eight taps.
                    2'd3: descriptor_groups24 = 16'(
                        (9 + ((DW_TAPS_PER_PE > 4) ? 4 :
                              DW_TAPS_PER_PE) - 1) /
                        ((DW_TAPS_PER_PE > 4) ? 4 :
                         DW_TAPS_PER_PE));
                    2'd2: descriptor_groups24 = 16'(
                        (49 + DW_TAPS_PER_PE - 1) /
                        DW_TAPS_PER_PE);
                    default: descriptor_groups24 = '0;
                endcase
            end else begin
                unique case (kernel_code)
                    2'd1: reduction = 16'(channels);
                    2'd3: reduction =
                        (16'(channels) << 3) + 16'(channels);
                    2'd2: reduction =
                        (16'(channels) << 5) +
                        (16'(channels) << 4) + 16'(channels);
                    default: reduction = '0;
                endcase
                if (reduction == 0)
                    descriptor_groups24 = '0;
                else
                    descriptor_groups24 = (reduction + 16'd31) >> 5;
            end
        end
    endfunction

    function automatic [31:0] scale_records24(
        input logic [31:0] base,
        input logic [4:0] records
    );
        begin
            unique case (records)
                5'd1:  scale_records24 = base;
                5'd2:  scale_records24 = base << 1;
                5'd3:  scale_records24 = (base << 1) + base;
                5'd6:  scale_records24 = (base << 2) + (base << 1);
                5'd11: scale_records24 =
                    (base << 3) + (base << 1) + base;
                default: scale_records24 = '0;
            endcase
        end
    endfunction

    wire [OP_W-1:0] prefetch_op =
        prefetch_next_op_q ? cur_op_plus1_q : current_op_q;
    wire [OUTPUT_W-1:0] prefetch_op_output_channels =
        prefetch_next_op_q ? next_op_output_channels_q : cur_output_channels_q;
    wire [GROUP_COUNT_W-1:0] prefetch_group_count =
        prefetch_next_op_q ? next_op_group_count_q : cur_group_count_q;

    assign current_tile_count = records_for_channels24(
        cur_output_channels_q);
    assign current_output_base = tile_to_output_base(current_tile_q);
    assign prefetch_output_base = tile_to_output_base(prefetch_tile_q);
    always_comb begin
        integer current_remaining;
        integer prefetch_remaining;
        current_remaining = integer'(cur_output_channels_q) -
                            integer'(current_output_base);
        prefetch_remaining = integer'(prefetch_op_output_channels) -
                             integer'(prefetch_output_base);
        if (current_remaining >= PE_COUNT)
            current_pe_mask = {PE_COUNT{1'b1}};
        else
            current_pe_mask = low_mask(current_remaining);
        if (prefetch_remaining >= PE_COUNT) begin
            prefetch_output_count = 5'(PE_COUNT);
            prefetch_pe_mask = {PE_COUNT{1'b1}};
        end else begin
            prefetch_output_count = 5'(prefetch_remaining);
            prefetch_pe_mask = low_mask(prefetch_remaining);
        end
    end
    assign current_tile_tag = TILE_TAG_W'(
        (integer'(current_op_q) << 8) + integer'(current_tile_q));
    assign prefetch_tile_tag = TILE_TAG_W'(
        (integer'(prefetch_op) << 8) + integer'(prefetch_tile_q));

    // Default-closed, exact op05 eligibility.  A descriptor mismatch simply
    // retains the proven legacy two-tile P24 schedule.
    assign op05_p24p8_candidate =
        (ENABLE_OP05_P24P8_E32 != 0) &&
        (USE_EXTERNAL_COMPUTE != 0) &&
        !phase_morph_active_i &&
        (cur_logical_op_q == 5'd5) &&
        (current_op_q == OP_W'(5)) &&
        (cur_input_h_q == 16'd56) &&
        (cur_input_w_q == 16'd56) &&
        (cur_stored_row_base_q == 16'd0) &&
        (cur_stored_row_count_q == 16'd56) &&
        (cur_input_records_q ==
         RECORD_COUNT_W'(18816)) &&
        (cur_output_row_base_q == 16'd0) &&
        (cur_output_h_q == 16'd56) &&
        (cur_output_w_q == 16'd56) &&
        (cur_positions_q ==
         POSITION_COUNT_W'(3136)) &&
        (cur_input_channels_q == OUTPUT_W'(128)) &&
        (cur_group_count_q == GROUP_COUNT_W'(36)) &&
        (cur_kernel_size_q == 2'd3) &&
        (cur_stride_q == 2'd1) &&
        (cur_padding_q == 2'd1) &&
        !cur_depthwise_q &&
        (cur_output_channels_q == OUTPUT_W'(32)) &&
        (cur_output_records_q ==
         RECORD_COUNT_W'(6272)) &&
        (cur_output_shift_q == 3'd2) &&
        cur_residual_add_q &&
        !cur_save_identity_q;
    assign expected_tile_result_batches = (op05_p24p8_active_q || pair_active_q) ?
        (64'(cur_positions_q) << 1) :
        64'(cur_positions_q);

    assign descriptor_validation_idle =
        !(descriptor_v0_valid_q || descriptor_v1_valid_q ||
          descriptor_v2_valid_q || descriptor_v3_valid_q ||
          descriptor_pair_left_valid_q ||
          descriptor_pair_right_valid_q);
    assign current_descriptor_ok =
        descriptor_written_q[current_op_q] &&
        descriptor_valid_q[current_op_q];
    assign current_descriptor_pair_ok =
        descriptor_pair_valid_q[current_op_q];

    // Four short stages replace the former live descriptor multiplier and
    // comparison tree.  Only token/control state is reset; payload registers
    // are unreachable whenever their valid bit is clear.
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            descriptor_written_q <= '0;
            descriptor_epoch_q <= '0;
            descriptor_valid_q <= '0;
            descriptor_pair_valid_q <= '0;
            descriptor_v0_valid_q <= 1'b0;
            descriptor_v1_valid_q <= 1'b0;
            descriptor_v2_valid_q <= 1'b0;
            descriptor_v3_valid_q <= 1'b0;
            descriptor_pair_left_valid_q <= 1'b0;
            descriptor_pair_right_valid_q <= 1'b0;
        end else begin
            descriptor_v0_valid_q <= desc_wr_valid && desc_wr_ready;
            descriptor_v1_valid_q <= descriptor_v0_valid_q;
            descriptor_v2_valid_q <= descriptor_v1_valid_q;
            descriptor_v3_valid_q <= descriptor_v2_valid_q;
            descriptor_pair_left_valid_q <= 1'b0;
            descriptor_pair_right_valid_q <= 1'b0;

            // Commit an older validation token first.  A simultaneous rewrite
            // of the same index is invalidated later in this block and wins.
            if (descriptor_v3_valid_q &&
                descriptor_written_q[descriptor_v3_index_q] &&
                (descriptor_epoch_q[descriptor_v3_index_q] ==
                 descriptor_v3_epoch_q)) begin
                descriptor_valid_q[descriptor_v3_index_q] <=
                    descriptor_v3_ok_q;
            end
            if (descriptor_pair_left_valid_q &&
                descriptor_written_q[descriptor_pair_left_index_q] &&
                descriptor_written_q[
                    descriptor_pair_left_index_q + 1'b1] &&
                (descriptor_epoch_q[descriptor_pair_left_index_q] ==
                 descriptor_pair_left_epoch_a_q) &&
                (descriptor_epoch_q[
                    descriptor_pair_left_index_q + 1'b1] ==
                 descriptor_pair_left_epoch_b_q)) begin
                descriptor_pair_valid_q[
                    descriptor_pair_left_index_q] <=
                    descriptor_pair_left_ok_q;
            end
            if (descriptor_pair_right_valid_q &&
                descriptor_written_q[descriptor_pair_right_index_q] &&
                descriptor_written_q[
                    descriptor_pair_right_index_q + 1'b1] &&
                (descriptor_epoch_q[descriptor_pair_right_index_q] ==
                 descriptor_pair_right_epoch_a_q) &&
                (descriptor_epoch_q[
                    descriptor_pair_right_index_q + 1'b1] ==
                 descriptor_pair_right_epoch_b_q)) begin
                descriptor_pair_valid_q[
                    descriptor_pair_right_index_q] <=
                    descriptor_pair_right_ok_q;
            end

            if (desc_wr_valid && desc_wr_ready) begin
                descriptor_v0_q.index <= desc_wr_index;
                descriptor_v0_q.epoch <=
                    ~descriptor_epoch_q[desc_wr_index];
                descriptor_v0_q.logical_op <= desc_logical_op;
                descriptor_v0_q.input_h <= desc_input_h;
                descriptor_v0_q.input_w <= desc_input_w;
                descriptor_v0_q.stored_row_base <= desc_stored_row_base;
                descriptor_v0_q.stored_row_count <= desc_stored_row_count;
                descriptor_v0_q.input_records <= desc_input_record_count;
                descriptor_v0_q.output_row_base <= desc_output_row_base;
                descriptor_v0_q.output_h <= desc_output_h;
                descriptor_v0_q.output_w <= desc_output_w;
                descriptor_v0_q.positions <= desc_position_count;
                descriptor_v0_q.input_channels <= desc_input_channels;
                descriptor_v0_q.group_count <= desc_group_count;
                descriptor_v0_q.kernel_size <= desc_kernel_size;
                descriptor_v0_q.stride <= desc_stride;
                descriptor_v0_q.padding <= desc_padding;
                descriptor_v0_q.depthwise <= desc_depthwise;
                descriptor_v0_q.output_channels <= desc_output_channels;
                descriptor_v0_q.output_records <=
                    desc_output_record_count;
                descriptor_v0_q.output_shift <= desc_output_shift;
                descriptor_v0_q.residual_add <= desc_residual_add;
                descriptor_v0_q.save_identity <= desc_save_identity;
            end

            if (descriptor_v0_valid_q) begin
                descriptor_v1_raw_q <= descriptor_v0_q;
                descriptor_v1_positions_q <=
                    descriptor_v0_q.output_h * descriptor_v0_q.output_w;
                descriptor_v1_input_spatial_q <=
                    descriptor_v0_q.stored_row_count *
                    descriptor_v0_q.input_w;
                descriptor_v1_input_tiles_q <= records_for_channels24(
                    descriptor_v0_q.input_channels);
                descriptor_v1_output_tiles_q <= records_for_channels24(
                    descriptor_v0_q.output_channels);
                descriptor_v1_groups_q <= (ENABLE_WINOGRAD_F23 &&
                    winograd_for_slot(OP_W'(descriptor_v0_q.logical_op))) ?
                    ((w2d_for_slot(OP_W'(descriptor_v0_q.logical_op)) &&
                     (descriptor_v0_q.logical_op!=20 || !descriptor_v0_q.output_h[0])) ? (16'(descriptor_v0_q.input_channels)>>1) :
                     ((16'(descriptor_v0_q.input_channels)*16'd12+16'd31)>>5)) : descriptor_groups24(
                    descriptor_v0_q.input_channels,
                    descriptor_v0_q.kernel_size,
                    descriptor_v0_q.depthwise);
                descriptor_v1_kernel_valid_q <=
                    (descriptor_v0_q.kernel_size == 2'd1) ||
                    (descriptor_v0_q.kernel_size == 2'd2) ||
                    (descriptor_v0_q.kernel_size == 2'd3);
                descriptor_v1_normal_input_span_q <=
                    descriptor_normal_input_span;
                descriptor_v1_normal_output_span_q <=
                    descriptor_normal_output_span;
                descriptor_v1_phase_input_span_q <=
                    descriptor_phase_input_span;
                descriptor_v1_phase_output_span_q <=
                    descriptor_phase_output_span;

                if (descriptor_v0_q.index != 0) begin
                    descriptor_pair_left_valid_q <=
                        descriptor_written_q[
                            descriptor_v0_q.index - 1'b1] &&
                        descriptor_written_q[descriptor_v0_q.index];
                    descriptor_pair_left_index_q <=
                        descriptor_v0_q.index - 1'b1;
                    descriptor_pair_left_epoch_a_q <=
                        descriptor_epoch_q[
                            descriptor_v0_q.index - 1'b1];
                    descriptor_pair_left_epoch_b_q <=
                        descriptor_epoch_q[descriptor_v0_q.index];
                    descriptor_pair_left_ok_q <=
                        (output_h_mem[
                            descriptor_v0_q.index - 1'b1] ==
                         descriptor_v0_q.stored_row_count) &&
                        (output_w_mem[
                            descriptor_v0_q.index - 1'b1] ==
                         descriptor_v0_q.input_w) &&
                        (output_channels_mem[
                            descriptor_v0_q.index - 1'b1] ==
                         descriptor_v0_q.input_channels) &&
                        (output_records_mem[
                            descriptor_v0_q.index - 1'b1] ==
                         descriptor_v0_q.input_records);
                end
                if (descriptor_v0_q.index < OP_W'(MAX_OPS - 1)) begin
                    descriptor_pair_right_valid_q <=
                        descriptor_written_q[descriptor_v0_q.index] &&
                        descriptor_written_q[
                            descriptor_v0_q.index + 1'b1];
                    descriptor_pair_right_index_q <=
                        descriptor_v0_q.index;
                    descriptor_pair_right_epoch_a_q <=
                        descriptor_epoch_q[descriptor_v0_q.index];
                    descriptor_pair_right_epoch_b_q <=
                        descriptor_epoch_q[
                            descriptor_v0_q.index + 1'b1];
                    descriptor_pair_right_ok_q <=
                        (descriptor_v0_q.output_h ==
                         stored_row_count_mem[
                            descriptor_v0_q.index + 1'b1]) &&
                        (descriptor_v0_q.output_w ==
                         input_w_mem[
                            descriptor_v0_q.index + 1'b1]) &&
                        (descriptor_v0_q.output_channels ==
                         input_channels_mem[
                            descriptor_v0_q.index + 1'b1]) &&
                        (descriptor_v0_q.output_records ==
                         input_records_mem[
                            descriptor_v0_q.index + 1'b1]);
                end
            end

            if (descriptor_v1_valid_q) begin
                descriptor_v2_raw_q <= descriptor_v1_raw_q;
                descriptor_v2_positions_q <= descriptor_v1_positions_q;
                descriptor_v2_input_records_q <= scale_records24(
                    descriptor_v1_input_spatial_q,
                    descriptor_v1_input_tiles_q);
                descriptor_v2_output_records_q <= scale_records24(
                    descriptor_v1_positions_q,
                    descriptor_v1_output_tiles_q);
                descriptor_v2_input_tiles_q <=
                    descriptor_v1_input_tiles_q;
                descriptor_v2_output_tiles_q <=
                    descriptor_v1_output_tiles_q;
                descriptor_v2_groups_q <= descriptor_v1_groups_q;
                descriptor_v2_kernel_valid_q <=
                    descriptor_v1_kernel_valid_q;
            end

            if (descriptor_v2_valid_q) begin
                descriptor_v3_index_q <= descriptor_v2_raw_q.index;
                descriptor_v3_epoch_q <= descriptor_v2_raw_q.epoch;
                descriptor_v3_ok_q <=
                    (PE_COUNT == 24) && (LANES == 32) &&
                    descriptor_v2_kernel_valid_q &&
                    (descriptor_v2_raw_q.input_h != 0) &&
                    (descriptor_v2_raw_q.input_h <= MAX_INPUT_H) &&
                    (descriptor_v2_raw_q.input_w != 0) &&
                    (descriptor_v2_raw_q.input_w <= MAX_INPUT_W) &&
                    (descriptor_v2_raw_q.stored_row_count != 0) &&
                    (({1'b0, descriptor_v2_raw_q.stored_row_base} +
                      {1'b0, descriptor_v2_raw_q.stored_row_count}) <=
                     {1'b0, descriptor_v2_raw_q.input_h}) &&
                    (descriptor_v2_positions_q ==
                     descriptor_v2_raw_q.positions) &&
                    (descriptor_v2_input_records_q ==
                     descriptor_v2_raw_q.input_records) &&
                    (descriptor_v2_output_records_q ==
                     descriptor_v2_raw_q.output_records) &&
                    (descriptor_v2_raw_q.input_records <=
                     MAX_FRAME_RECORDS) &&
                    (descriptor_v2_raw_q.output_records <=
                     MAX_FRAME_RECORDS) &&
                    (descriptor_v2_input_tiles_q != 0) &&
                    (descriptor_v2_output_tiles_q != 0) &&
                    (descriptor_v2_groups_q <= MAX_GROUPS) &&
                    (descriptor_v2_raw_q.group_count ==
                     descriptor_v2_groups_q) &&
                    ((descriptor_v2_raw_q.stride == 1) ||
                     (descriptor_v2_raw_q.stride == 2)) &&
                    ((descriptor_v2_raw_q.output_shift == 0) ||
                     (descriptor_v2_raw_q.output_shift == 2)) &&
                    (!(descriptor_v2_raw_q.residual_add ||
                       descriptor_v2_raw_q.save_identity) ||
                     (((descriptor_v2_raw_q.output_channels == 16) ||
                       (descriptor_v2_raw_q.output_channels == 32) ||
                       (descriptor_v2_raw_q.output_channels == 64)) &&
                      (descriptor_v2_raw_q.output_records <=
                       MAX_IDENTITY_RECORDS)));
            end

            if (desc_wr_valid && desc_wr_ready) begin
                descriptor_written_q[desc_wr_index] <= 1'b1;
                descriptor_epoch_q[desc_wr_index] <=
                    ~descriptor_epoch_q[desc_wr_index];
                descriptor_valid_q[desc_wr_index] <= 1'b0;
                descriptor_pair_valid_q[desc_wr_index] <= 1'b0;
                if (desc_wr_index != 0)
                    descriptor_pair_valid_q[desc_wr_index - 1'b1] <=
                        1'b0;
            end
        end
    end

    // The current-frame geometry is captured atomically at provider_cfg_fire.
    // Consume that local snapshot throughout identity selection as well: an
    // asynchronous descriptor-array read here otherwise crosses the identity
    // store and result-join ready/fault cones before reaching the main FSM CE.
    assign identity_shape_match = identity_store_configured &&
        (identity_active_positions == current_frame_position_count_q) &&
        (identity_active_channels == current_frame_channel_count_q) &&
        (identity_active_records == current_frame_record_count_q);
    // The phase lease spans acquire through release, so a one-cycle local
    // sample remains asserted for every data transaction while terminating
    // the Conv supervisor's wide state decode at the core boundary.
    always_ff @(posedge clk) begin
        if (!rst_n || clear)
            phase_morph_active_q <= 1'b0;
        else
            phase_morph_active_q <= phase_morph_active;
    end
    assign phase_morph_active_i = (ENABLE_PHASE_MORPH_STEM != 0) &&
                                  phase_morph_active_q;
    assign phase_rshr_active_i =
        (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
        phase_morph_active_i;
    // Stripe descriptors occupy execution slots 0..4.  Slot 2 is logical
    // op19 (Stem residual in, temporary residual out); slot 4 is logical op21
    // (temporary residual in).  Assertions below bind these roles to the
    // expected descriptor flags and C16 geometry.
    assign phase_stem_identity_op = phase_morph_active_i &&
                                    (current_op_q == OP_W'(2));
    assign phase_temp_save_op = phase_stem_identity_op;
    assign phase_temp_identity_op = phase_morph_active_i &&
                                    (current_op_q == OP_W'(4));
    assign selected_identity_shape_match = phase_stem_identity_op ?
        (((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) ?
          phase_capture_rows_ready : phase_capture_complete) &&
         phase_spill_complete) :
        (phase_temp_identity_op ? phase_temp_complete :
         identity_shape_match);
    assign identity_store_rd_req_tile = identity_join_rd_req_tile[1:0];
    assign identity_tile_bridge_fault = identity_store_rd_req_valid &&
                                        identity_join_rd_req_tile[2];

    // ------------------------------------------------------------------
    // Native P24 activation provider
    // ------------------------------------------------------------------
    logic provider_cfg_valid;
    logic provider_cfg_ready;
    logic provider_load_valid;
    logic provider_load_ready;
    logic [15:0] provider_load_row;
    logic [15:0] provider_load_column;
    logic [CHANNEL_W-1:0] provider_load_tile;
    logic [PE_COUNT*3-1:0] provider_load_data;
    logic provider_req_valid;
    logic provider_req_ready;
    logic [POS_W-1:0] provider_req_position;
    logic [GROUP_ADDR_W-1:0] provider_req_group;
    logic provider_rsp_valid;
    logic provider_rsp_ready;
    logic [POS_W-1:0] provider_rsp_position;
    logic [GROUP_ADDR_W-1:0] provider_rsp_group;
    logic [LANES*3-1:0] provider_rsp_spike;
    logic [LANES*6-1:0] provider_rsp_winograd_spike;
    logic [4:0] provider_rsp_winograd_component;
    // Execution slots 0..4 can hold stripe logical ops17..21; they always
    // remain direct. Normal-pass execution slots equal the logical op id.
    function automatic logic winograd_for_slot(input logic [OP_W-1:0] slot);
        case (slot)
            5: winograd_for_slot = winograd_layer_enable[0];
            10: winograd_for_slot = winograd_layer_enable[1];
            11: winograd_for_slot = winograd_layer_enable[2];
            15: winograd_for_slot = winograd_layer_enable[3];
            16: winograd_for_slot = winograd_layer_enable[4];
            4, 20, 21: winograd_for_slot =
                (ENABLE_F23_EXACT_EXTENSION != 0) && (&winograd_layer_enable);
            default: winograd_for_slot = 1'b0;
        endcase
    endfunction
    function automatic logic w2d_for_slot(input logic [OP_W-1:0] op);
        case(op)
            4,5,10,11,15,16,20,21:w2d_for_slot=1'b1;
            default:w2d_for_slot=1'b0;
        endcase
    endfunction
    wire current_winograd_2d = (ENABLE_WINOGRAD_F23 != 0) &&
        winograd_for_slot(OP_W'(cur_logical_op_q)) &&
        w2d_for_slot(OP_W'(cur_logical_op_q)) &&
        (cur_logical_op_q!=20 || cur_group_count_q==8);
    wire current_winograd_f23 = (ENABLE_WINOGRAD_F23 != 0) &&
        winograd_for_slot(OP_W'(cur_logical_op_q));
    wire current_dual_position = (ENABLE_DUAL_POSITION != 0) &&
        (ENABLE_ACTIVATION_ZERO_GROUP_SKIP == 0) &&
        (ENABLE_G2_EXACT_EVENT_SUPPORT == 0) &&
        !cur_depthwise_q && !current_winograd_f23 && (wino_abl_ctrl[2] || !w2d_for_slot(OP_W'(cur_logical_op_q))) &&
        (cur_input_channels_q != CHANNEL_W'(3)) &&
        (cur_group_count_q >= GROUP_COUNT_W'(2)) &&
        !cur_output_w_q[0] && !cur_positions_q[0] &&
        !op05_p24p8_candidate;
    logic [LANES-1:0] provider_rsp_lane_valid;
    logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] provider_rsp_dw_spike;
    logic [PE_COUNT*LANES-1:0] provider_rsp_pe_lane_valid;
    logic provider_rsp_depthwise;
    logic provider_busy;

    // 26101410: a registered-credit response boundary prevents operator
    // metadata/READY from returning through the banked provider request path.
    // Preserve the complete direct, Winograd and depthwise payload together.
    logic provider_raw_valid,provider_raw_ready,provider_raw_busy;
    logic [POS_W-1:0] provider_raw_position;
    logic [GROUP_ADDR_W-1:0] provider_raw_group;
    logic [LANES*3-1:0] provider_raw_spike;
    logic [LANES*6-1:0] provider_raw_winograd_spike;
    logic [5-1:0] provider_raw_winograd_component;
    logic [LANES-1:0] provider_raw_lane_valid;
    logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] provider_raw_dw_spike;
    logic [PE_COUNT*LANES-1:0] provider_raw_pe_lane_valid;
    logic [1-1:0] provider_raw_depthwise;
    logic provider_done;
    logic provider_fault;
    // The provider already exposes a sticky registered fault.  Add a local
    // diagnostic cut before it enters the core-wide state/fault mux so the
    // provider decode pipeline cannot be merged into those global endpoints.
    logic provider_fault_cut_q;
    logic [63:0] provider_ddr_requests;
    logic provider_group_mask_valid;
    logic provider_group_mask_ready;
    logic [POS_W-1:0] provider_group_mask_position;
    logic [MAX_GROUPS-1:0] provider_group_mask_bits;
    logic provider_group_mask_enable;
    logic p94_exact_skip_profile_eligible;
    // Accepted operator-start event delayed by one cycle before it enters the
    // provider.  This is a deterministic register wall between descriptor
    // policy and provider preload/state control.
    (* keep = "true", shreg_extract = "no" *)
    logic provider_group_mask_start_q;
    logic operator_busy;
    logic provider_generation_write_valid;
    logic provider_generation_write_ready;
    logic provider_generation_write_ready_run_mode;
    logic provider_generation_write_commit;
    logic provider_generation_write_idle;
    logic provider_support_ordinary_w2_commit;
    logic provider_support_g4_w2_commit;
    logic provider_generation_write_fire;
    logic [15:0] g4_write_row_q;
    logic [15:0] g4_write_column_q;
    logic [1:0] g4_quad_phase_q;
    logic [POS_W-1:0] g4_expected_position_q;
    logic [OUTPUT_W-1:0] g4_expected_output_base_q;
    logic [RECORD_COUNT_W-1:0] g4_expected_records_q;
    logic [RECORD_COUNT_W-1:0] g4_write_records_q;
    logic [RECORD_COUNT_W-1:0] g4_commit_records_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [PROVIDER_BANK_ADDR_W-1:0] g4_resident_base_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic g4_versioned_input_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic g4_previous_transition_direct_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [PROVIDER_BANK_ADDR_W-1:0] g4_next_base_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no", max_fanout = 16 *)
    logic g4_direct_transition_q;
    logic [PROVIDER_BANK_ADDR_W:0] g4_current_span;
    logic [PROVIDER_BANK_ADDR_W:0] g4_output_span;
    logic [PROVIDER_BANK_ADDR_W+1:0] g4_combined_span;
    logic [PROVIDER_BANK_ADDR_W:0] g4_next_base_sum;
    logic [PROVIDER_BANK_ADDR_W-1:0] g4_next_base;
    logic g4_active;
    logic g4_direct_transition;
    logic g4_generation_sink_ready;
    logic g4_write_protocol_fault;
    logic g4_transition_counts_match;
    // Same-edge certificates track the EXACT modular counter equality.
    // Move the count comparison before the register boundary; do not add
    // a cycle to generation publication or relax its fail-closed barrier.
    (* keep="true", equivalent_register_removal="no" *)
    logic g4_write_count_match_q, g4_commit_count_match_q;
    localparam integer ENABLE_P94_COVERSION =
        ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
         (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0));

    typedef enum logic [1:0] {
        P94_BUILD_NONE = 2'd0,
        P94_BUILD_PRELOAD = 2'd1,
        P94_BUILD_G4 = 2'd2,
        P94_BUILD_PROMOTE = 2'd3
    } p94_build_context_t;
    p94_build_context_t p94_build_context_q;
    logic p94_support_session_q;
    logic p94_build_failed_q;
    logic p94_build_accepted_q;
    logic p94_payload_seal_sent_q;
    logic p94_publish_sent_q;
    logic [63:0] p94_build_accept_base_q;
    logic [63:0] p94_drop_base_q;

    // The core is the single authoritative owner of the payload/support tag.
    logic [7:0] support_epoch_q;
    logic [7:0] support_generation_q;
    logic support_slot_q;
    logic [15:0] support_sequence_q;
    logic [7:0] support_successor_epoch;
    logic [7:0] support_successor_generation;
    logic support_successor_slot;
    logic [15:0] support_successor_sequence;
    logic p94_inactive_target_slot;
    logic [7:0] p94_build_target_epoch_q;
    logic [7:0] p94_build_target_generation_q;
    logic p94_build_target_slot_q;
    logic [15:0] p94_build_target_sequence_q;
    logic [7:0] p94_build_target_epoch_i;
    logic [7:0] p94_build_target_generation_i;
    logic p94_build_target_slot_i;
    logic [15:0] p94_build_target_sequence_i;

    logic provider_support_build_cfg_valid;
    logic provider_support_build_cfg_ready;
    logic provider_support_build_cfg_accepted;
    logic provider_support_build_cfg_rejected;
    logic provider_support_payload_seal_valid;
    logic provider_support_payload_seal_accepted;
    logic provider_support_payload_seal_rejected;
    logic provider_support_sealed;
    logic provider_support_build_publishable;
    logic provider_support_publish_valid;
    logic provider_support_publish_ready;
    logic provider_support_publish_accepted;
    logic provider_support_publish_rejected;
    logic provider_support_build_poisoned;
    logic provider_support_cfg_active_match;
    logic provider_support_active_valid;
    logic [7:0] provider_support_active_epoch;
    logic [7:0] provider_support_active_generation;
    logic provider_support_active_slot;
    logic [15:0] provider_support_active_sequence;
    logic [63:0] provider_support_payload_commits_accepted;
    logic [63:0] provider_support_payload_commits_rejected;
    logic [63:0] provider_support_physical_commits;
    logic [63:0] provider_support_generations_completed;
    logic [63:0] provider_support_payload_seals_accepted;
    logic [63:0] provider_support_payload_seals_rejected;
    logic [63:0] provider_support_publications_accepted;
    logic [63:0] provider_support_publications_rejected;
    logic [63:0] provider_support_poisoned_builds;
    logic [63:0] provider_support_dropped_w2_commits;
    logic [63:0] provider_support_exact_masks;
    logic [63:0] provider_support_fallback_masks;
    logic provider_support_group_mask_exact;
    logic p94_build_start_preload;
    logic p94_build_start_g4;
    logic p94_build_start_promote;
    logic p94_build_start_any;
    logic p94_build_target_is_successor;
    logic p94_build_handshake;
    logic p94_support_failure;
    logic p94_support_count_match;
    logic provider_support_publish_accepted_barrier;
    logic p94_atomic_publish_check_q;
    logic [7:0] p94_atomic_expected_epoch_q;
    logic [7:0] p94_atomic_expected_generation_q;
    logic p94_atomic_expected_slot_q;
    logic [15:0] p94_atomic_expected_sequence_q;
    logic p94_atomic_post_commit_match;
    logic p94_transaction_skip_enable_q;
    logic p94_transaction_tag_exact_q;
    logic [7:0] p94_transaction_epoch_q;
    logic [7:0] p94_transaction_generation_q;
    logic p94_transaction_slot_q;
    logic [15:0] p94_transaction_sequence_q;
    // A "recovered" skip is narrower than an exact skip: it is a skip that
    // would have been lost by the payload-only G4 path because the active
    // payload came from a direct versioned transition.  Latch that provenance
    // with the same transaction certificate instead of sampling mutable
    // operator-boundary state while responses retire.
    logic p94_transaction_g4_versioned_input_q;
    logic operator_skip_enable_cfg;
    logic p94_mask_fire;
    logic p94_transaction_active_tag_match;
    logic [63:0] p94_mask_skipped_groups;
    localparam integer ENABLE_ANY_EXACT_GROUP_SKIP =
        ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) ||
         (ENABLE_G2_EXACT_EVENT_SUPPORT != 0));
    logic operator_start_valid;
    logic operator_start_ready;

    function automatic [63:0] p94_count_skipped_groups(
        input logic [MAX_GROUPS-1:0] mask_bits,
        input logic [GROUP_COUNT_W-1:0] group_count
    );
        integer group_index;
        begin
            p94_count_skipped_groups = 64'd0;
            for (group_index = 0; group_index < MAX_GROUPS;
                 group_index = group_index + 1)
                if ((group_index < group_count) && !mask_bits[group_index])
                    p94_count_skipped_groups =
                        p94_count_skipped_groups + 1'b1;
        end
    endfunction

    // Each phase slot is disjoint from raw Stem [0,784) and from the
    // other live generation: [784,1416), [1416,2048). No phase wrap.
    // Row-bank skew uses absolute row; address offsets use stored row base.
    function automatic [PROVIDER_BANK_ADDR_W:0] phase_provider_bank_span(
        input integer rows, width, channels
    );
        begin
            phase_provider_bank_span = '0;
            if ((width == 112) && (rows > 0) && (rows <= 30))
                case (channels)
                    16: phase_provider_bank_span = (PROVIDER_BANK_ADDR_W+1)'((rows << 3) - rows);
                    32: phase_provider_bank_span = (PROVIDER_BANK_ADDR_W+1)'((rows << 4) - (rows << 1));
                    64: phase_provider_bank_span = (PROVIDER_BANK_ADDR_W+1)'((rows << 4) + (rows << 2) + rows);
                    default: phase_provider_bank_span = '0;
                endcase
        end
    endfunction
    assign descriptor_normal_input_span =
        normal_provider_bank_span(descriptor_v0_q.stored_row_count,
            descriptor_v0_q.input_w, descriptor_v0_q.input_channels);
    assign descriptor_normal_output_span =
        normal_provider_bank_span(descriptor_v0_q.output_h,
            descriptor_v0_q.output_w, descriptor_v0_q.output_channels);
    assign descriptor_phase_input_span =
        phase_provider_bank_span(descriptor_v0_q.stored_row_count,
            descriptor_v0_q.input_w, descriptor_v0_q.input_channels);
    assign descriptor_phase_output_span =
        phase_provider_bank_span(descriptor_v0_q.output_h,
            descriptor_v0_q.output_w, descriptor_v0_q.output_channels);
    // Match the original combined-span width, including generic parameters.
    wire [PROVIDER_BANK_ADDR_W+1:0] descriptor_combined_normal_span =
        descriptor_v1_normal_input_span_q + descriptor_v1_normal_output_span_q;
    wire phase_g4_active = (ENABLE_PHASE_G4_DUAL_BUFFER != 0) &&
                          phase_morph_active_i;
    wire [PROVIDER_BANK_ADDR_W-1:0] phase_g4_current_base =
        g4_versioned_input_q ? g4_resident_base_q :
                              PROVIDER_BANK_ADDR_W'(784);
    assign g4_active =
        (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
        (!phase_morph_active_i || phase_g4_active);
    assign g4_current_span = phase_g4_active ?
        cur_g4_phase_input_span_q :
        cur_g4_normal_input_span_q;
    assign g4_output_span = phase_g4_active ?
        cur_g4_phase_output_span_q :
        cur_g4_normal_output_span_q;

`ifdef V5_SIM_ASSERTS
    // Continuously compare the predecoded fields with the original geometry
    // arithmetic after the unchanged descriptor publication barrier.
    wire [PROVIDER_BANK_ADDR_W:0] g4_input_reference = phase_g4_active ?
        phase_provider_bank_span(stored_row_count_mem[current_op_q],
            input_w_mem[current_op_q], input_channels_mem[current_op_q]) :
        normal_provider_bank_span(stored_row_count_mem[current_op_q],
            input_w_mem[current_op_q], input_channels_mem[current_op_q]);
    wire [PROVIDER_BANK_ADDR_W:0] g4_output_reference = phase_g4_active ?
        phase_provider_bank_span(output_h_mem[current_op_q],
            output_w_mem[current_op_q], output_channels_mem[current_op_q]) :
        normal_provider_bank_span(output_h_mem[current_op_q],
            output_w_mem[current_op_q], output_channels_mem[current_op_q]);
    wire [PROVIDER_BANK_ADDR_W+1:0] g4_combined_reference =
        g4_input_reference + g4_output_reference;
    wire g4_fit_reference = (g4_input_reference != 0) &&
        (g4_output_reference != 0) && (phase_g4_active ?
        ((g4_input_reference <= 632) && (g4_output_reference <= 632)) :
        (g4_combined_reference <= PROVIDER_BANK_DEPTH));
    always @(posedge clk) if(rst_n && !clear &&
        descriptor_validation_idle && current_descriptor_ok) begin
        if(g4_current_span !== g4_input_reference ||
           g4_output_span !== g4_output_reference ||
           (phase_g4_active ? g4_phase_fit_mem[current_op_q] :
                             g4_normal_fit_mem[current_op_q]) !== g4_fit_reference)
            $fatal(1,"G4_DESCRIPTOR_PREDECODE_MISMATCH op=%0d",current_op_q);
    end
    always @(posedge clk) if (rst_n && !clear) begin
        if (prefetch_next_op_q && (cur_op_plus1_q !== (current_op_q + 1'b1)))
            $fatal(1, "CONV_PREFETCH_OP_PLUS1_MISMATCH op=%0d cached=%0d",
                current_op_q, cur_op_plus1_q);
        if ((state_q == M_WEIGHT_COPY) || (state_q == M_OPERATOR_RUN) ||
            (state_q == M_E32_TAIL_DRAIN)) begin
            if ((cur_op_plus1_q !== (current_op_q + 1'b1)) ||
                (cur_has_next_op_q !== (current_op_q + 1'b1 < op_count_q)) ||
                (cur_descriptor_pair_ok_q !== current_descriptor_pair_ok))
                $fatal(1, "CONV_OP_ADVANCE_CACHE_MISMATCH op=%0d cnt=%0d",
                    current_op_q, op_count_q);
        end
    end
`endif
    assign g4_combined_span = g4_current_span + g4_output_span;
    assign g4_next_base_sum =
        {1'b0, g4_resident_base_q} + g4_current_span;
    assign g4_next_base = phase_g4_active ?
        ((phase_g4_current_base == PROVIDER_BANK_ADDR_W'(784)) ?
         PROVIDER_BANK_ADDR_W'(1416) : PROVIDER_BANK_ADDR_W'(784)) :
        (g4_next_base_sum >= PROVIDER_BANK_DEPTH) ?
        PROVIDER_BANK_ADDR_W'(
            g4_next_base_sum - PROVIDER_BANK_DEPTH) :
        PROVIDER_BANK_ADDR_W'(g4_next_base_sum);
    assign g4_direct_transition = g4_active &&
        (current_op_q + 1'b1 < op_count_q) &&
        (phase_g4_active ? cur_g4_phase_fit_q :
                           cur_g4_normal_fit_q);
    assign g4_generation_sink_ready =
        !g4_direct_transition_q || provider_generation_write_ready_run_mode;
    assign g4_transition_counts_match =
        g4_write_count_match_q && g4_commit_count_match_q;

    assign support_successor_generation = support_generation_q + 8'd1;
    assign support_successor_epoch =
        (support_generation_q == 8'hff) ?
        (support_epoch_q + 8'd1) : support_epoch_q;
    assign p94_inactive_target_slot = ~support_slot_q;
    assign support_successor_slot = p94_inactive_target_slot;
    assign support_successor_sequence = support_sequence_q + 16'd1;

    assign p94_build_start_preload = (ENABLE_P94_COVERSION != 0) &&
        p94_support_session_q && (state_q == M_PREP_CFG);
    assign p94_build_start_g4 = (ENABLE_P94_COVERSION != 0) &&
        p94_support_session_q && (state_q == M_FRAME_BEGIN) &&
        g4_direct_transition;
    assign p94_build_start_promote = (ENABLE_P94_COVERSION != 0) &&
        p94_support_session_q && (state_q == M_NEXT_CFG) &&
        !g4_previous_transition_direct_q;
    assign p94_build_start_any = p94_build_start_preload ||
        p94_build_start_g4 || p94_build_start_promote;
    assign p94_build_target_is_successor = !p94_build_start_preload;
    assign p94_build_target_epoch_i = p94_build_start_any ?
        (p94_build_target_is_successor ? support_successor_epoch :
         support_epoch_q) : p94_build_target_epoch_q;
    assign p94_build_target_generation_i = p94_build_start_any ?
        (p94_build_target_is_successor ? support_successor_generation :
         support_generation_q) : p94_build_target_generation_q;
    assign p94_build_target_slot_i = p94_build_start_any ?
        (p94_build_target_is_successor ? support_successor_slot :
         support_slot_q) : p94_build_target_slot_q;
    assign p94_build_target_sequence_i = p94_build_start_any ?
        (p94_build_target_is_successor ? support_successor_sequence :
         support_sequence_q) : p94_build_target_sequence_q;
    assign provider_support_build_cfg_valid = p94_build_start_any &&
        provider_generation_write_idle &&
        (p94_build_start_g4 ? frame_begin_ready_i : provider_cfg_ready);
    assign p94_build_handshake = provider_support_build_cfg_valid &&
        provider_support_build_cfg_ready;
    assign p94_support_failure = p94_support_session_q &&
        (provider_support_build_cfg_rejected ||
         provider_support_payload_seal_rejected ||
         provider_support_publish_rejected ||
         provider_support_build_poisoned ||
         (provider_support_dropped_w2_commits != p94_drop_base_q));
    assign p94_support_count_match =
        ((provider_support_payload_commits_accepted -
          p94_build_accept_base_q) ==
         ((p94_build_context_q == P94_BUILD_G4) ?
          g4_expected_records_q :
          cur_input_records_q));
    assign provider_support_publish_accepted_barrier =
        provider_support_publish_valid && provider_support_publish_ready;
    // The publish barrier changes the payload tag in this core and the active
    // support slot in P91 on the same edge.  Audit that commit one beat later,
    // after both nonblocking updates are observable, and compare both sides
    // with the tag captured at the barrier.
    assign p94_atomic_post_commit_match =
        provider_support_active_valid &&
        (provider_support_active_epoch == support_epoch_q) &&
        (provider_support_active_generation == support_generation_q) &&
        (provider_support_active_slot == support_slot_q) &&
        (provider_support_active_sequence == support_sequence_q) &&
        (support_epoch_q == p94_atomic_expected_epoch_q) &&
        (support_generation_q == p94_atomic_expected_generation_q) &&
        (support_slot_q == p94_atomic_expected_slot_q) &&
        (support_sequence_q == p94_atomic_expected_sequence_q);
    // Keep policy applicability independent from tag availability.  A K7
    // depthwise or one-group operator is intentionally dense; it is not a
    // missing-certificate failure.  This shared predicate drives both the
    // datapath and the P94 diagnostic ledger so the two cannot drift.
    assign p94_exact_skip_profile_eligible =
        (ENABLE_ANY_EXACT_GROUP_SKIP != 0) &&
        !current_depthwise_q && !current_winograd_f23 &&
        (current_group_count_q > GROUP_COUNT_W'(1));
    assign provider_group_mask_enable =
        p94_exact_skip_profile_eligible &&
        ((ENABLE_P94_COVERSION != 0) ?
         (p94_support_session_q && provider_support_cfg_active_match) :
         !(g4_active && g4_versioned_input_q));
    assign operator_skip_enable_cfg = operator_busy ?
        p94_transaction_skip_enable_q : provider_group_mask_enable;
    assign p94_mask_fire = provider_group_mask_valid &&
                           provider_group_mask_ready;
    assign p94_transaction_active_tag_match =
        provider_support_active_valid &&
        (provider_support_active_epoch == p94_transaction_epoch_q) &&
        (provider_support_active_generation ==
         p94_transaction_generation_q) &&
        (provider_support_active_slot == p94_transaction_slot_q) &&
        (provider_support_active_sequence ==
         p94_transaction_sequence_q);
    assign p94_mask_skipped_groups = p94_count_skipped_groups(
        provider_group_mask_bits, current_group_count_q);

    // A direct successor generation is published only after the accepted and
    // physical-commit counts are sealed.  Keeping VALID low on a mismatch lets
    // cfg_ready act as the writer-drained barrier, so a fault cannot accept a
    // half-published provider configuration on the same edge.
    // A lookahead refill exposed before recall is a committed transaction.
    // Let that single next tile finish; do not start another refill while
    // paused. An unexposed request can park at the ordinary stop certificate.
    // No stream is canceled and shared ownership is retained until drain.
    wire loan_prefetch_enabled = (ENABLE_LOAN_WEIGHT_PREFETCH != 0) &&
                                external_compute_interleave;
    wire loan_prefetch_committed = loan_prefetch_enabled &&
        ((weight_state_q == W_STREAM) || (weight_state_q == W_READY) ||
         ((weight_state_q == W_REQUEST) && weight_request_committed_q));
    assign provider_cfg_valid = ((state_q == M_PREP_CFG) &&
                                 (!p94_build_start_preload ||
                                  (provider_support_build_cfg_ready &&
                                   provider_generation_write_idle))) ||
                                ((state_q == M_TILE_RECONFIG) &&
                                 (!external_compute_pause || loan_prefetch_committed)) ||
                                ((state_q == M_NEXT_CFG) &&
                                 (!external_compute_pause || loan_prefetch_committed) &&
                                 (!g4_previous_transition_direct_q ||
                                  ((ENABLE_P94_COVERSION != 0) &&
                                   provider_support_active_valid &&
                                   (provider_support_active_epoch ==
                                    support_epoch_q) &&
                                   (provider_support_active_generation ==
                                    support_generation_q) &&
                                   (provider_support_active_slot ==
                                    support_slot_q) &&
                                   (provider_support_active_sequence ==
                                    support_sequence_q)) ||
                                  g4_transition_counts_match) &&
                                 (!p94_build_start_promote ||
                                  (provider_support_build_cfg_ready &&
                                   provider_generation_write_idle)));
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", extract_enable = "no" *)
    logic state_is_preload_ctrl_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", extract_enable = "no" *)
    logic state_is_promote_ctrl_q;

    assign provider_load_valid = state_is_preload_ctrl_q ?
                                 input_load_valid :
                                 (state_is_promote_ctrl_q &&
                                  frame_read_rsp_valid_i);
    assign provider_load_row = (state_q == M_PRELOAD) ?
                               input_load_row : promote_row_q;
    assign provider_load_column = (state_q == M_PRELOAD) ?
                                  input_load_column :
                                  promote_column_q;
    assign provider_load_tile = (state_q == M_PRELOAD) ?
                                input_load_channel_tile :
                                CHANNEL_W'(promote_tile_q);
    assign provider_load_data = (state_q == M_PRELOAD) ?
                                input_load_data : frame_read_rsp_data_i;
    assign input_load_ready = (state_q == M_PRELOAD) &&
                              provider_load_ready;

    v5_p24_conv_banked_window_provider #(
        .EXCLUSIVE_LOAD_PHASE(1),
        .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
        .ENABLE_GENERATION_GEOMETRY_PREDECODE(1),
        .ENABLE_DUAL_POSITION(ENABLE_DUAL_POSITION),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
        .PE_COUNT(PE_COUNT),
        .LANES(LANES),
        .DW_TAPS_PER_PE(DW_TAPS_PER_PE),
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .ENABLE_VERSIONED_GENERATION_WRITE(
            ENABLE_G4_VERSIONED_RESIDENT_TRANSITION),
        .ENABLE_EXACT_EVENT_SUPPORT(ENABLE_G2_EXACT_EVENT_SUPPORT),
        .ENABLE_G2_G4_COVERSIONED_SUPPORT(
            ENABLE_G2_G4_COVERSIONED_SUPPORT),
        .ENABLE_LEGACY_OCCUPANCY_SCANNER(
            ENABLE_ACTIVATION_ZERO_GROUP_SKIP),
        .BANK_COUNT(16),
        .BANK_DEPTH(PROVIDER_BANK_DEPTH),
        .MAX_INPUT_H(MAX_INPUT_H),
        .MAX_INPUT_W(MAX_INPUT_W),
        .MAX_CHANNELS(MAX_CHANNELS),
        .MAX_OUTPUT_POSITIONS(MAX_POSITIONS),
        .MAX_GROUPS(MAX_GROUPS),
        .MAX_RECORDS(MAX_FRAME_RECORDS),
        .POS_W(POS_W),
        .POSITION_COUNT_W(POSITION_COUNT_W),
        .CHANNEL_W(CHANNEL_W),
        .GROUP_ADDR_W(GROUP_ADDR_W),
        .GROUP_COUNT_W(GROUP_COUNT_W),
        .RECORD_COUNT_W(RECORD_COUNT_W),
        .USE_DEDICATED_DW25_CLEAR(USE_DEDICATED_ID_CLEAR)
    ) u_activation_provider (
        .clk(clk), .rst_n(rst_n),
        .clear(USE_DEDICATED_ID_CLEAR ? clear_prov_dedicated : clear),
        .clear_dw25_dedicated(clear),
        .clear_ready_dedicated(USE_DEDICATED_ID_CLEAR ? clear_prov_ready_dedicated : clear),
        .cfg_valid(provider_cfg_valid), .cfg_ready(provider_cfg_ready),
        .cfg_input_h(cur_input_h_q),
        .cfg_input_w(cur_input_w_q),
        .cfg_stored_row_base(cur_stored_row_base_q),
        .cfg_stored_row_count(cur_stored_row_count_q),
        .cfg_record_count(cur_input_records_q),
        .cfg_output_row_base(cur_output_row_base_q),
        .cfg_output_h(cur_output_h_q),
        .cfg_output_w(cur_output_w_q),
        .cfg_position_count(cur_positions_q),
        .cfg_input_channels(cur_input_channels_q),
        .cfg_group_count(cur_group_count_q),
        .cfg_dual_position(current_dual_position),
        .cfg_winograd_f23(current_winograd_f23),
        .wino_abl_ctrl(wino_abl_ctrl),
        .cfg_kernel_size(cur_kernel_size_q),
        .cfg_stride(cur_stride_q),
        .cfg_padding(cur_padding_q),
        .cfg_depthwise(cur_depthwise_q),
        .cfg_output_channel_base(current_output_base),
        .cfg_pe_mask(current_pe_mask),
        .cfg_reuse_support(state_q == M_TILE_RECONFIG),
        .cfg_bank_addr_base(phase_morph_active_i ?
            (phase_g4_active ? phase_g4_current_base : PROVIDER_BANK_ADDR_W'(784)) :
            (g4_active ? g4_resident_base_q : '0)),
        .phase_raw_lease_active(phase_morph_active_i),
        // Keep the optional phase lease electrically inert when the feature
        // is disabled.  Legacy/unit-level instantiations may leave these
        // inputs open; allowing X/Z to reach load_ready would poison the
        // ordinary preload handshake despite phase_morph_active_i=0.
        .phase_raw_wr_valid(phase_morph_active_i &&
                            phase_provider_raw_wr_valid),
        .phase_raw_wr_ready(phase_provider_raw_wr_ready),
        .phase_raw_wr_bank(phase_provider_raw_wr_bank),
        .phase_raw_wr_addr(phase_provider_raw_wr_addr),
        .phase_raw_wr_data(phase_provider_raw_wr_data),
        .phase_raw_wr_commit(phase_provider_raw_wr_commit),
        .phase_raw_wr_idle(phase_provider_raw_wr_idle),
        .phase_raw_rd_req_valid(phase_morph_active_i &&
                                phase_provider_raw_rd_req_valid),
        .phase_raw_rd_req_ready(phase_provider_raw_rd_req_ready),
        .phase_raw_rd_req_bank(phase_provider_raw_rd_req_bank),
        .phase_raw_rd_req_addr(phase_provider_raw_rd_req_addr),
        .phase_raw_rd_req_tag(phase_provider_raw_rd_req_tag),
        .phase_raw_rd_rsp_valid(phase_provider_raw_rd_rsp_valid),
        .phase_raw_rd_rsp_ready(phase_provider_raw_rd_rsp_ready),
        .phase_raw_rd_rsp_tag(phase_provider_raw_rd_rsp_tag),
        .phase_raw_rd_rsp_data(phase_provider_raw_rd_rsp_data),
        .phase_raw_rd_idle(phase_provider_raw_rd_idle),
        .load_phase_active(state_is_preload_ctrl_q || state_is_promote_ctrl_q),
        .load_valid(provider_load_valid), .load_ready(provider_load_ready),
        .load_row(provider_load_row), .load_column(provider_load_column),
        .load_channel_tile(provider_load_tile),
        .load_data(provider_load_data),
        .batch_write_valid(1'b0), .batch_write_ready(),
        .batch_write_row('0), .batch_write_column('0),
        .batch_write_channel_base('0), .batch_write_pe_mask('0),
        .batch_write_spike('0),
        .generation_write_valid(provider_generation_write_valid),
        .generation_write_ready(provider_generation_write_ready),
        .generation_write_ready_run_mode(provider_generation_write_ready_run_mode),
        .generation_write_row(g4_write_row_q),
        .generation_write_column(g4_write_column_q),
        .generation_write_channel_base(result_output_base),
        .generation_write_pe_mask(result_pe_mask),
        .generation_write_spike(result_spike_q0),
        .generation_write_row_base(
            cur_output_row_base_q),
        .generation_write_row_count(cur_output_h_q),
        .generation_write_geometry_supported(cur_generation_geometry_q),
        .generation_write_width(cur_output_w_q),
        .generation_write_channels(
            CHANNEL_W'(cur_output_channels_q)),
        .generation_write_bank_addr_base(g4_next_base_q),
        .generation_write_commit(provider_generation_write_commit),
        .generation_write_idle(provider_generation_write_idle),
        .support_ordinary_w2_commit(
            provider_support_ordinary_w2_commit),
        .support_g4_w2_commit(provider_support_g4_w2_commit),
        .support_build_cfg_valid(provider_support_build_cfg_valid),
        .support_build_cfg_ready(provider_support_build_cfg_ready),
        .support_build_cfg_bootstrap(
            p94_build_start_preload && !provider_support_active_valid),
        .support_build_cfg_tile_major(p94_build_start_g4),
        .support_build_parent_epoch(support_epoch_q),
        .support_build_parent_generation(support_generation_q),
        .support_build_parent_slot(support_slot_q),
        .support_build_parent_sequence(support_sequence_q),
        .support_build_target_epoch(p94_build_target_epoch_i),
        .support_build_target_generation(p94_build_target_generation_i),
        .support_build_target_slot(p94_build_target_slot_i),
        .support_build_target_sequence(p94_build_target_sequence_i),
        .support_build_input_h(p94_build_start_g4 ?
            cur_output_h_q : cur_input_h_q),
        .support_build_input_w(p94_build_start_g4 ?
            cur_output_w_q : cur_input_w_q),
        .support_build_stored_row_base(p94_build_start_g4 ?
            cur_output_row_base_q :
            cur_stored_row_base_q),
        .support_build_stored_row_count(p94_build_start_g4 ?
            cur_output_h_q :
            cur_stored_row_count_q),
        .support_build_input_channels(p94_build_start_g4 ?
            CHANNEL_W'(cur_output_channels_q) :
            cur_input_channels_q),
        .support_build_expected_payload_commits(p94_build_start_g4 ?
            32'(cur_output_records_q) :
            32'(cur_input_records_q)),
        .support_build_cfg_accepted(provider_support_build_cfg_accepted),
        .support_build_cfg_rejected(provider_support_build_cfg_rejected),
        .support_payload_seal_valid(provider_support_payload_seal_valid),
        .support_payload_seal_accepted(
            provider_support_payload_seal_accepted),
        .support_payload_seal_rejected(
            provider_support_payload_seal_rejected),
        .support_sealed(provider_support_sealed),
        .support_build_publishable(provider_support_build_publishable),
        .support_publish_valid(provider_support_publish_valid),
        .support_publish_ready(provider_support_publish_ready),
        .support_publish_accepted(provider_support_publish_accepted),
        .support_publish_rejected(provider_support_publish_rejected),
        .support_build_poisoned(provider_support_build_poisoned),
        .cfg_bind_published_support(
            (ENABLE_P94_COVERSION != 0) && p94_support_session_q),
        .cfg_payload_epoch(support_epoch_q),
        .cfg_payload_generation(support_generation_q),
        .cfg_payload_slot(support_slot_q),
        .cfg_payload_sequence(support_sequence_q),
        .support_cfg_active_match(provider_support_cfg_active_match),
        .support_active_valid(provider_support_active_valid),
        .support_active_epoch(provider_support_active_epoch),
        .support_active_generation(provider_support_active_generation),
        .support_active_slot(provider_support_active_slot),
        .support_active_sequence(provider_support_active_sequence),
        .support_payload_commits_accepted(
            provider_support_payload_commits_accepted),
        .support_payload_commits_rejected(
            provider_support_payload_commits_rejected),
        .support_physical_commits(provider_support_physical_commits),
        .support_generations_completed(
            provider_support_generations_completed),
        .support_payload_seals_accepted(
            provider_support_payload_seals_accepted),
        .support_payload_seals_rejected(
            provider_support_payload_seals_rejected),
        .support_publications_accepted(
            provider_support_publications_accepted),
        .support_publications_rejected(
            provider_support_publications_rejected),
        .support_poisoned_builds(provider_support_poisoned_builds),
        .support_dropped_w2_commits(
            provider_support_dropped_w2_commits),
        .support_exact_masks(provider_support_exact_masks),
        .support_fallback_masks(provider_support_fallback_masks),
        .support_group_mask_exact(provider_support_group_mask_exact),
        .group_mask_start(provider_group_mask_start_q),
        .group_mask_valid(provider_group_mask_valid),
        .group_mask_ready(provider_group_mask_ready),
        .group_mask_position(provider_group_mask_position),
        .group_mask_bits(provider_group_mask_bits),
        .req_valid(provider_req_valid), .req_ready(provider_req_ready),
        .req_position(provider_req_position), .req_group(provider_req_group),
        .rsp_valid(provider_raw_valid), .rsp_ready(provider_raw_ready),
        .rsp_position(provider_raw_position), .rsp_group(provider_raw_group),
        .activation_rsp_spike(provider_raw_spike),
        .activation_rsp_winograd_spike(provider_raw_winograd_spike),
        .activation_rsp_winograd_component(provider_raw_winograd_component),
        .activation_rsp_lane_valid(provider_raw_lane_valid),
        .activation_rsp_dw_spike(provider_raw_dw_spike),
        .activation_rsp_pe_lane_valid(provider_raw_pe_lane_valid),
        .rsp_depthwise(provider_raw_depthwise),
        .busy(provider_raw_busy), .done(provider_done), .fault(provider_fault),
        .accepted_requests(), .retired_responses(), .physical_reads(),
        .bank_conflicts(), .loaded_records(), .batch_writes(),
        .batch_tail_writes(), .response_backpressure_cycles(),
        .accepted_ii1_pairs(), .max_parallel_reads(),
        .ddr_requests(provider_ddr_requests)
    );


    generate
        // Native Conv also needs a registered response credit boundary when
        // the optional paired borrower is disabled. Preserve the complete
        // response payload and the existing busy/drain accounting.
        if (ENABLE_PAIRED_CONV_BORROW != 0 ||
            (USE_EXTERNAL_COMPUTE == 0 &&
             ENABLE_FULL_NATIVE_CONV_PRODUCT != 0)) begin : g_provider_response_credit_cut
            localparam integer PAYLOAD_W=(POS_W)+(GROUP_ADDR_W)+(LANES*3)+(LANES*6)+(5)+(LANES)+(PE_COUNT*DW_TAPS_PER_PE*3)+(PE_COUNT*LANES)+(1);
            v5_p24_ready_cut_precapture_ring2 #(.PAYLOAD_W(PAYLOAD_W)) u_response_cut (
                .clk(clk),.rst_n(rst_n),.clear(clear),
                .s_valid(provider_raw_valid),.s_ready(provider_raw_ready),
                .s_payload({provider_raw_position,provider_raw_group,provider_raw_spike,provider_raw_winograd_spike,provider_raw_winograd_component,provider_raw_lane_valid,provider_raw_dw_spike,provider_raw_pe_lane_valid,provider_raw_depthwise}),
                .m_valid(provider_rsp_valid),.m_ready(provider_rsp_ready),
                .m_payload({provider_rsp_position,provider_rsp_group,provider_rsp_spike,provider_rsp_winograd_spike,provider_rsp_winograd_component,provider_rsp_lane_valid,provider_rsp_dw_spike,provider_rsp_pe_lane_valid,provider_rsp_depthwise}));
            // A response held at this boundary is still live provider work.
            assign provider_busy=provider_raw_busy || provider_rsp_valid;
        end else begin : g_provider_response_direct
            assign provider_rsp_valid=provider_raw_valid;
            assign provider_raw_ready=provider_rsp_ready;
            assign {provider_rsp_position,provider_rsp_group,provider_rsp_spike,provider_rsp_winograd_spike,provider_rsp_winograd_component,provider_rsp_lane_valid,provider_rsp_dw_spike,provider_rsp_pe_lane_valid,provider_rsp_depthwise}={provider_raw_position,provider_raw_group,provider_raw_spike,provider_raw_winograd_spike,provider_raw_winograd_component,provider_raw_lane_valid,provider_raw_dw_spike,provider_raw_pe_lane_valid,provider_raw_depthwise};
            assign provider_busy=provider_raw_busy;
        end
    endgenerate

    // ------------------------------------------------------------------
    // Compact staged/active weight tile
    // ------------------------------------------------------------------
    logic weight_stage_begin_valid;
    logic weight_stage_begin_ready;
    logic weight_stage_done;
    logic weight_staged_ready;
    logic weight_activate_valid;
    logic weight_activate_ready;
    logic weight_copy_done;
    logic weight_buffer_fault;
    logic weight_replay_req_valid;
    logic weight_replay_req_ready;
    logic [GROUP_ADDR_W-1:0] weight_replay_req_group;
    logic weight_replay_rsp_valid;
    logic weight_replay_rsp_ready;
    logic [PE_COUNT*LANES*BW_W-1:0] weight_replay_rsp_weight;
    logic [PE_COUNT*BW_BIAS-1:0] weight_replay_rsp_bias;
    logic [PE_COUNT-1:0] weight_replay_rsp_pe_mask;
    logic [GROUP_ADDR_W-1:0] weight_replay_rsp_group;
    logic weight_replay_rsp_last_group;
    logic [TILE_TAG_W-1:0] weight_replay_rsp_tile_tag;

    assign weight_tile_request_valid =
        (weight_state_q == W_REQUEST) && weight_stage_begin_ready &&
        (!external_compute_pause || weight_request_committed_q ||
         ((ENABLE_PAIRED_CONV_BORROW != 0) &&
          (!pair_stage_external_q || pair_active_q)));
    // Pair admission reserves the lease before either engine starts. Recall
    // may prevent the next pair, but must drain this admitted tail refill.

    assign weight_tile_request_op = prefetch_op;
    assign weight_tile_request_tile = prefetch_tile_q;
    assign weight_tile_request_output_base = prefetch_output_base;
    assign weight_tile_request_output_count = prefetch_output_count;
    assign weight_tile_request_group_count = prefetch_group_count;
    assign weight_tile_request_tag = prefetch_tile_tag;
    assign weight_stage_begin_valid = weight_tile_request_valid &&
                                      weight_tile_request_ready;
    assign weight_data_ready = (weight_state_q == W_STREAM) &&
                               weight_stage_weight_ready_i;
    assign bias_data_ready = (weight_state_q == W_STREAM) &&
                             weight_stage_bias_ready_i;
    assign weight_activate_valid =
        ((state_q == M_WAIT_WEIGHT) ||
         (state_q == M_E32_TAIL_WAIT) ||
         (state_q == M_PAIR_WEIGHT_WAIT)) &&
        (weight_state_q == W_READY);

    generate
        if (USE_EXTERNAL_COMPUTE == 0) begin : g_internal_weight_buffer
            wire pair_local_weight_stage_begin_ready;
            wire pair_local_weight_stage_weight_ready_i;
            wire pair_local_weight_stage_bias_ready_i;
            wire pair_local_weight_stage_done;
            wire pair_local_weight_staged_ready;
            wire pair_local_weight_activate_ready;
            wire pair_local_weight_copy_done;
            wire pair_local_weight_buffer_fault;
            assign weight_stage_begin_ready = pair_stage_external_q ? external_stage_begin_ready : pair_local_weight_stage_begin_ready;
            assign weight_stage_weight_ready_i = pair_stage_external_q ? external_stage_weight_ready : pair_local_weight_stage_weight_ready_i;
            assign weight_stage_bias_ready_i = pair_stage_external_q ? external_stage_bias_ready : pair_local_weight_stage_bias_ready_i;
            assign weight_stage_done = pair_stage_external_q ? external_stage_done : pair_local_weight_stage_done;
            assign weight_staged_ready = pair_stage_external_q ? external_staged_ready : pair_local_weight_staged_ready;
            assign weight_activate_ready = pair_stage_external_q ? external_activate_ready : pair_local_weight_activate_ready;
            assign weight_copy_done = pair_stage_external_q ? external_copy_done : pair_local_weight_copy_done;
            assign weight_buffer_fault = pair_stage_external_q ? external_compute_fault : pair_local_weight_buffer_fault;
            v5_p24_compact_weight_tile_staged_buffer #(
                .ENABLE_BPC_STAGE(ENABLE_LOCAL_BPC_REPLAY),
                .ENABLE_ADAPTIVE_RESIDENCY(ENABLE_LOCAL_BPC_REPLAY),
                .ACTIVE_BRAM_ROWS_PER_CLUSTER(ENABLE_LOCAL_BPC_REPLAY ? 6 : 1),
                .ACTIVE_EXTRA_BRAM_CLUSTERS(0),
                .PE_COUNT(PE_COUNT), .LANES(LANES), .BW_W(BW_W),
                .BW_BIAS(BW_BIAS), .BW_ACC(BW_BIAS),
                .MAX_GROUPS(MAX_GROUPS), .TILE_TAG_W(TILE_TAG_W),
                .GROUP_ADDR_W(GROUP_ADDR_W),
                .GROUP_COUNT_W(GROUP_COUNT_W),
                .OUTPUT_COUNT_W(OUTPUT_COUNT_W)
            ) u_weight_buffer (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .idle_cleanup(1'b0),
                .fault_abort_clear(1'b0),
                .stage_begin_valid(weight_stage_begin_valid && !pair_stage_external_q),
                .stage_begin_ready(pair_local_weight_stage_begin_ready),
                .stage_begin_group_count(prefetch_group_count),
                .stage_begin_output_count(prefetch_output_count),
                .stage_begin_tile_tag(prefetch_tile_tag),
                // This Conv instance never selects the optional op05 P8
                // sidecar.  Keep the selector deterministic instead of
                // relying on an omitted-port default during elaboration.
                .stage_begin_tail_sidecar(1'b0),
                .stage_weight_valid(weight_data_valid && !pair_stage_external_q &&
                                    (weight_state_q == W_STREAM)),
                .stage_weight_ready(pair_local_weight_stage_weight_ready_i),
                .stage_weight_data(weight_data),
                .stage_weight_last(weight_data_last),
                .stage_bias_valid(bias_data_valid && !pair_stage_external_q &&
                                  (weight_state_q == W_STREAM)),
                .stage_bias_ready(pair_local_weight_stage_bias_ready_i),
                .stage_bias_data(bias_data),
                .stage_bias_last(bias_data_last),
                .stage_done(pair_local_weight_stage_done), .stage_active(),
                .staged_ready(pair_local_weight_staged_ready),
                .stage_weight_beat_lane(),
                .stage_weight_output_cursor(),
                .stage_weight_group_cursor(),
                .stage_bias_pair_cursor(),
                .activate_valid(weight_activate_valid && !pair_stage_external_q),
                .activate_ready(pair_local_weight_activate_ready),
                .copy_active(), .copy_done(pair_local_weight_copy_done),
                .replay_req_valid(weight_replay_req_valid),
                .replay_req_ready(weight_replay_req_ready),
                .replay_req_group(weight_replay_req_group),
                .replay_rsp_valid(weight_replay_rsp_valid),
                .replay_rsp_ready(weight_replay_rsp_ready),
                .replay_rsp_weight(weight_replay_rsp_weight),
                .replay_rsp_bias(weight_replay_rsp_bias),
                .replay_rsp_pe_mask(weight_replay_rsp_pe_mask),
                .replay_rsp_group(weight_replay_rsp_group),
                .replay_rsp_last_group(weight_replay_rsp_last_group),
                .replay_rsp_tile_tag(weight_replay_rsp_tile_tag),
                .active_valid(), .active_pe_mask(),
                .active_group_count(), .active_tile_tag(),
                .tail_replay_req_valid(1'b0),
                .tail_replay_req_ready(),
                .tail_replay_req_group('0),
                .tail_replay_rsp_valid(),
                .tail_replay_rsp_ready(1'b0),
                .tail_replay_rsp_weight(),
                .tail_replay_rsp_bias(),
                .tail_replay_rsp_pe_mask(),
                .tail_replay_rsp_group(),
                .tail_replay_rsp_last_group(),
                .tail_replay_rsp_tile_tag(),
                .tail_active_valid(),
                .tail_active_group_count(),
                .tail_active_tile_tag(),
                .protocol_fault(pair_local_weight_buffer_fault),
                .staged_weight_beats(), .staged_bias_beats(),
                .staged_weight_records(), .copied_records(),
                .conservative_copy_cycles(), .replay_requests(),
                .replay_backpressure_cycles()
            );

            assign external_stage_begin_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_stage_external_q && weight_stage_begin_valid) : '0;
            assign external_stage_begin_group_count = (ENABLE_PAIRED_CONV_BORROW != 0) ? (prefetch_group_count) : '0;
            assign external_stage_begin_output_count = (ENABLE_PAIRED_CONV_BORROW != 0) ? (prefetch_output_count) : '0;
            assign external_stage_begin_tile_tag = (ENABLE_PAIRED_CONV_BORROW != 0) ? (prefetch_tile_tag) : '0;
            assign external_stage_weight_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_stage_external_q && weight_data_valid && (weight_state_q == W_STREAM)) : '0;
            assign external_stage_weight_data = (ENABLE_PAIRED_CONV_BORROW != 0) ? (weight_data) : '0;
            assign external_stage_weight_last = (ENABLE_PAIRED_CONV_BORROW != 0) ? (weight_data_last) : '0;
            assign external_stage_bias_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_stage_external_q && bias_data_valid && (weight_state_q == W_STREAM)) : '0;
            assign external_stage_bias_data = (ENABLE_PAIRED_CONV_BORROW != 0) ? (bias_data) : '0;
            assign external_stage_bias_last = (ENABLE_PAIRED_CONV_BORROW != 0) ? (bias_data_last) : '0;
            assign external_activate_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_stage_external_q && weight_activate_valid) : '0;
        end else begin : g_external_weight_buffer
            assign weight_stage_begin_ready =
                external_stage_begin_ready;
            assign weight_stage_weight_ready_i =
                external_stage_weight_ready;
            assign weight_stage_bias_ready_i =
                external_stage_bias_ready;
            assign weight_stage_done = external_stage_done;
            assign weight_staged_ready = external_staged_ready;
            assign weight_activate_ready = external_activate_ready;
            assign weight_copy_done = external_copy_done;
            assign weight_buffer_fault = external_compute_fault;

            assign external_stage_begin_valid = weight_stage_begin_valid;
            assign external_stage_begin_group_count =
                prefetch_group_count;
            assign external_stage_begin_output_count =
                prefetch_output_count;
            assign external_stage_begin_tile_tag = prefetch_tile_tag;
            assign external_stage_weight_valid =
                weight_data_valid && (weight_state_q == W_STREAM);
            assign external_stage_weight_data = weight_data;
            assign external_stage_weight_last = weight_data_last;
            assign external_stage_bias_valid =
                bias_data_valid && (weight_state_q == W_STREAM);
            assign external_stage_bias_data = bias_data;
            assign external_stage_bias_last = bias_data_last;
            assign external_activate_valid = weight_activate_valid;
        end
    endgenerate

    // ------------------------------------------------------------------
    // Local replay operator and pipelined postprocess
    // ------------------------------------------------------------------
    wire pair_result_tail;
    logic operator_done;
    logic operator_fault;
    logic operator_result_valid;
    logic operator_result_ready;
    logic [POS_W-1:0] operator_result_position;
    logic [OUTPUT_W-1:0] operator_result_output_base;
    logic [TILE_TAG_W-1:0] operator_result_tile_tag;
    logic [PE_COUNT-1:0] operator_result_pe_mask;
    logic [PE_COUNT*BW_ACC-1:0] operator_result_acc;
    logic [63:0] operator_joined_groups;
    logic external_output_base_overflow;
    logic external_resource_quiescent;

    assign pair_eligible = (ENABLE_PAIRED_CONV_BORROW != 0) &&
        (USE_EXTERNAL_COMPUTE == 0) && !current_depthwise_q &&
        !current_dual_position &&
        !operator_skip_enable_cfg && !op05_p24p8_active_q &&
        (current_tile_q + 1'b1 < current_tile_count) &&
        (current_group_count_q > 1);

    assign operator_start_valid = (state_q == M_OPERATOR_START);
    generate
        if (USE_EXTERNAL_COMPUTE == 0) begin : g_internal_operator
            // Adjacent channel tiles share one accepted activation stream.
            // The second arithmetic engine is the existing leased P24 fabric.
            wire pair_local_operator_start_ready;
            wire pair_local_operator_busy,pair_local_operator_done,pair_local_operator_fault;
            wire pair_local_operator_result_valid,pair_local_operator_result_ready;
            wire [POS_W-1:0] pair_local_operator_result_position;
            wire [OUTPUT_W-1:0] pair_local_operator_result_output_base;
            wire [TILE_TAG_W-1:0] pair_local_operator_result_tile_tag;
            wire [PE_COUNT-1:0] pair_local_operator_result_pe_mask;
            wire [PE_COUNT*BW_ACC-1:0] pair_local_operator_result_acc;
            wire [63:0] pair_local_operator_joined_groups;
            wire pair_local_provider_req_valid,pair_local_provider_rsp_ready;
            wire [POS_W-1:0] pair_local_provider_req_position;
            wire [GROUP_ADDR_W-1:0] pair_local_provider_req_group;
            wire pair_join_a_ready,pair_join_b_ready,pair_join_valid,pair_join_fault,pair_join_idle;
            wire [POS_W+GROUP_ADDR_W-1:0] pair_join_data;
            localparam integer PAIR_ACT_W=POS_W+GROUP_ADDR_W+LANES*10+5;
            wire pair_fork_ready,pair_fork_idle,pair_a_valid,pair_b_valid;
            wire [PAIR_ACT_W-1:0] pair_a_packet,pair_b_packet;
            wire [POS_W-1:0] pair_a_position,pair_b_position;
            wire [GROUP_ADDR_W-1:0] pair_a_group,pair_b_group;
            wire [LANES*3-1:0] pair_a_spike,pair_b_spike;
            wire [LANES*6-1:0] pair_a_winograd_spike,pair_b_winograd_spike;
            wire [4:0] pair_a_winograd_component,pair_b_winograd_component;
            wire [LANES-1:0] pair_a_lane_valid,pair_b_lane_valid;
            assign {pair_a_position,pair_a_group,pair_a_spike,pair_a_winograd_spike,
                    pair_a_winograd_component,pair_a_lane_valid}=pair_a_packet;
            assign {pair_b_position,pair_b_group,pair_b_spike,pair_b_winograd_spike,
                    pair_b_winograd_component,pair_b_lane_valid}=pair_b_packet;
            v8_p24_lockstep_request_join #(.DATA_W(POS_W+GROUP_ADDR_W),.DEPTH(4)) pair_request (
                .clk(clk),.rst_n(rst_n),.clear(clear || !pair_active_q),
                .a_valid(pair_local_provider_req_valid),.a_ready(pair_join_a_ready),
                .a_data({pair_local_provider_req_position,pair_local_provider_req_group}),
                .b_valid(external_activation_req_valid),.b_ready(pair_join_b_ready),
                .b_data({external_activation_req_position,external_activation_req_group}),
                .out_valid(pair_join_valid),.out_ready(provider_req_ready),.out_data(pair_join_data),
                .fault(pair_join_fault),.quiescent(pair_join_idle));
            assign provider_req_valid=pair_active_q ? pair_join_valid : pair_local_provider_req_valid;
            assign {provider_req_position,provider_req_group}=pair_active_q ?
                pair_join_data : {pair_local_provider_req_position,pair_local_provider_req_group};
            v8_p24_broadcast_fifo #(.DATA_W(PAIR_ACT_W),.DEPTH(4)) pair_activation (
                .clk(clk),.rst_n(rst_n),.clear(clear || !pair_active_q),
                .in_valid(pair_active_q && provider_rsp_valid),.in_ready(pair_fork_ready),
                .in_data({provider_rsp_position,provider_rsp_group,provider_rsp_spike,
                          provider_rsp_winograd_spike,provider_rsp_winograd_component,provider_rsp_lane_valid}),
                .a_valid(pair_a_valid),.a_ready(pair_local_provider_rsp_ready),.a_data(pair_a_packet),
                .b_valid(pair_b_valid),.b_ready(external_activation_rsp_ready),.b_data(pair_b_packet),
                .quiescent(pair_fork_idle));
            assign provider_rsp_ready=pair_active_q ? pair_fork_ready : pair_local_provider_rsp_ready;
            wire pair_merge_start_ready,pair_merge_b_ready,pair_merge_valid;
            wire pair_merge_busy,pair_merge_done,pair_merge_fault,pair_merge_idle;
            wire [POS_W-1:0] pair_merge_position;
            wire [EXTERNAL_OUTPUT_W-1:0] pair_merge_base;
            wire [TILE_TAG_W-1:0] pair_merge_tag;
            wire [PE_COUNT*(BW_ACC+1)-1:0] pair_merge_data;
            wire pair_merge_a_ready;
            wire pair_start_fire=operator_start_valid && operator_start_ready && pair_active_q;
            v8_p24_pair_result_merge #(.DATA_W(PE_COUNT*(BW_ACC+1)),.POS_W(POS_W),
                .BASE_W(EXTERNAL_OUTPUT_W),.TAG_W(TILE_TAG_W)) pair_retirement (
                .clk(clk),.rst_n(rst_n),.clear(clear || !pair_active_q),
                .start_valid(pair_start_fire),.start_ready(pair_merge_start_ready),
                .cfg_positions((POS_W+1)'(cur_positions_q)),
                .cfg_a_base(EXTERNAL_OUTPUT_W'(current_output_base)),.cfg_b_base(EXTERNAL_OUTPUT_W'(current_output_base)+EXTERNAL_OUTPUT_W'(24)),
                .cfg_a_tag(current_tile_tag),.cfg_b_tag(current_tile_tag+1'b1),
                .a_valid(pair_local_operator_result_valid),.a_ready(pair_merge_a_ready),
                .a_position(pair_local_operator_result_position),.a_base(EXTERNAL_OUTPUT_W'(pair_local_operator_result_output_base)),
                .a_tag(pair_local_operator_result_tile_tag),
                .a_data({pair_local_operator_result_pe_mask,pair_local_operator_result_acc}),
                .b_valid(external_result_valid),.b_ready(pair_merge_b_ready),
                .b_position(external_result_position),.b_base(external_result_output_base),
                .b_tag(external_result_tile_tag),.b_data({external_result_pe_mask,external_result_acc}),
                .out_valid(pair_merge_valid),.out_ready(pair_active_q && operator_result_ready),
                .out_position(pair_merge_position),.out_base(pair_merge_base),.out_tag(pair_merge_tag),
                .out_data(pair_merge_data),.out_tail(pair_result_tail),
                .busy(pair_merge_busy),.done(pair_merge_done),.fault(pair_merge_fault),.quiescent(pair_merge_idle));
            assign pair_local_operator_result_ready=pair_active_q ? pair_merge_a_ready : operator_result_ready;
            assign operator_result_valid=pair_active_q ? pair_merge_valid : pair_local_operator_result_valid;
            assign operator_result_position=pair_active_q ? pair_merge_position : pair_local_operator_result_position;
            assign operator_result_output_base=pair_active_q ? OUTPUT_W'(pair_merge_base) : pair_local_operator_result_output_base;
            assign operator_result_tile_tag=pair_active_q ? pair_merge_tag : pair_local_operator_result_tile_tag;
            assign {operator_result_pe_mask,operator_result_acc}=pair_active_q ?
                pair_merge_data : {pair_local_operator_result_pe_mask,pair_local_operator_result_acc};
            logic pair_main_done_seen,pair_borrowed_done_seen,pair_done_reported;
            wire pair_done_pulse=pair_active_q && !pair_done_reported && pair_merge_idle &&
                (pair_main_done_seen || pair_local_operator_done) &&
                (pair_borrowed_done_seen || external_operator_done);
            always_ff @(posedge clk) begin
                if (!rst_n || clear || pair_start_fire || !pair_active_q) begin
                    pair_main_done_seen<=0;pair_borrowed_done_seen<=0;pair_done_reported<=0;
                end else begin
                    if(pair_local_operator_done)pair_main_done_seen<=1;
                    if(external_operator_done)pair_borrowed_done_seen<=1;
                    if(pair_done_pulse)pair_done_reported<=1;
                end
            end
            assign operator_start_ready=pair_local_operator_start_ready &&
                (!pair_active_q || (external_operator_start_ready && pair_merge_start_ready));
            assign operator_busy=pair_local_operator_busy || (pair_active_q &&
                (external_operator_busy || pair_merge_busy));
            assign operator_done=pair_active_q ? pair_done_pulse : pair_local_operator_done;
            assign operator_fault=pair_local_operator_fault || pair_join_fault || pair_merge_fault ||
                (pair_active_q && external_compute_fault);
            assign operator_joined_groups=pair_local_operator_joined_groups +
                (pair_active_q ? external_operator_joined_groups : 64'd0);
`ifdef V5_SIM_ASSERTS
            always @(posedge clk) if(rst_n && !clear && pair_done_pulse &&
                (!pair_join_idle || !pair_fork_idle || provider_rsp_valid || provider_req_valid))
                $fatal(1,"PAIR_COMPLETION_WITH_ACTIVATION_TAIL");
`endif

            wire pair_local_operator_start_ready_raw;
            (* DONT_TOUCH = "TRUE" *) logic c0_op_clk_en_q = 1'b1;
            logic [5:0] c0_op_awake_pipe_q = 6'h3F;
            logic [3:0] c0_op_drain_q = 4'hF;
            logic c0_op_pending_clear_q = 1'b0;
            wire c0_op_awake = c0_op_clk_en_q && c0_op_awake_pipe_q[5];
            wire c0_op_active_c = !rst_n || clear || c0_op_pending_clear_q ||
                ((state_q != M_IDLE) && (state_q != M_FINISHED) && (state_q != M_FAULT)) ||
                operator_start_valid || pair_local_operator_busy ||
                pair_local_operator_done || pair_local_operator_result_valid ||
                pair_local_operator_fault || provider_group_mask_valid;
            always_ff @(posedge clk) begin
                if (!rst_n) begin
                    c0_op_drain_q         <= 4'hF;
                    c0_op_clk_en_q        <= 1'b1;
                    c0_op_awake_pipe_q    <= 6'h3F;
                    c0_op_pending_clear_q <= 1'b0;
                end else begin
                    if (c0_op_active_c) begin
                        c0_op_drain_q  <= 4'd12;
                        c0_op_clk_en_q <= 1'b1;
                    end else if (c0_op_drain_q != 4'd0) begin
                        c0_op_drain_q  <= c0_op_drain_q - 4'd1;
                        c0_op_clk_en_q <= 1'b1;
                    end else begin
                        c0_op_clk_en_q <= 1'b0;
                    end
                    if (!c0_op_clk_en_q || (!c0_op_active_c && c0_op_drain_q == 4'd0))
                        c0_op_awake_pipe_q <= 6'b000000;
                    else
                        c0_op_awake_pipe_q <= {c0_op_awake_pipe_q[4:0], 1'b1};
                    if (clear && !c0_op_awake)
                        c0_op_pending_clear_q <= 1'b1;
                    else if (c0_op_awake)
                        c0_op_pending_clear_q <= 1'b0;
                end
            end
            wire c0_op_clear_to_op = (clear && c0_op_awake) || (c0_op_pending_clear_q && c0_op_awake);
            assign pair_local_operator_start_ready = pair_local_operator_start_ready_raw && c0_op_awake && !c0_op_pending_clear_q;
            wire c0_op_clk;
`ifdef SYNTHESIS
            (* keep = "true", equivalent_register_removal = "no" *)
            logic c0_op_clk_en_neg_q = 1'b1;
            always_ff @(negedge clk) c0_op_clk_en_neg_q <= c0_op_clk_en_q;
            (* DONT_TOUCH = "TRUE" *)
            BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_c0_op (
                .I(clk),
                .CE(c0_op_clk_en_neg_q),
                .O(c0_op_clk)
            );
`else
            assign c0_op_clk = clk;
            always_ff @(posedge clk) if (rst_n && !c0_op_awake) begin
                if (c0_op_clear_to_op || pair_local_operator_busy ||
                    pair_local_operator_done || pair_local_operator_result_valid ||
                    (operator_start_valid && pair_local_operator_start_ready))
                    $fatal(1, "C0_OP_BUFGCE_SLEEP_VIOLATION");
            end
`endif

            v5_p24_local_replay_operator #(
                .ENABLE_DUAL_POSITION(ENABLE_DUAL_POSITION && (ENABLE_PAIRED_CONV_BORROW == 0)),
                .ENABLE_FULL_NATIVE_PRODUCT(ENABLE_FULL_NATIVE_CONV_PRODUCT),
                .NATIVE_PRODUCT_PE_COUNT(CONV_NATIVE_PRODUCT_PE_COUNT),
                .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
                .PE_COUNT(PE_COUNT), .LANES(LANES), .BW_W(BW_W),
                .BW_BIAS(BW_BIAS), .BW_ACC(BW_ACC),
                .DW_TAPS_PER_PE(DW_TAPS_PER_PE),
                .MAX_POSITIONS(MAX_POSITIONS), .MAX_GROUPS(MAX_GROUPS),
                .MAX_OUTPUTS(MAX_OUTPUTS), .TILE_TAG_W(TILE_TAG_W),
                .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
                    ENABLE_ANY_EXACT_GROUP_SKIP),
                .POS_W(POS_W),
                .POSITION_COUNT_W(POSITION_COUNT_W),
                .GROUP_ADDR_W(GROUP_ADDR_W),
                .GROUP_COUNT_W(GROUP_COUNT_W), .OUTPUT_W(OUTPUT_W)
            ) u_local_operator (
                .clk(c0_op_clk), .rst_n(rst_n), .clear(c0_op_clear_to_op),
                .fault_abort_clear(1'b0),
                .start_valid(operator_start_valid && c0_op_awake && !c0_op_pending_clear_q && (!pair_active_q || (external_operator_start_ready && pair_merge_start_ready))),
                .start_ready(pair_local_operator_start_ready_raw),
                .cfg_position_count(cur_positions_q),
                .cfg_group_count(cur_group_count_q),
        .cfg_dual_position((ENABLE_PAIRED_CONV_BORROW == 0) && current_dual_position),
        .cfg_winograd_f23(current_winograd_f23),
                .wino_abl_ctrl(wino_abl_ctrl),
                .cfg_depthwise(cur_depthwise_q),
                .cfg_output_base(current_output_base),
                .cfg_tile_tag(current_tile_tag),
                .cfg_activation_zero_group_skip(operator_skip_enable_cfg),
                .cfg_op05_p24p8_e32(1'b0),
                .busy(pair_local_operator_busy), .done(pair_local_operator_done),
                .fault(pair_local_operator_fault),
                .group_mask_valid(provider_group_mask_valid),
                .group_mask_ready(provider_group_mask_ready),
                .group_mask_position(provider_group_mask_position),
                .group_mask_bits(provider_group_mask_bits),
                .activation_req_valid(pair_local_provider_req_valid),
                .activation_req_ready(pair_active_q ? pair_join_a_ready : provider_req_ready),
                .activation_req_position(pair_local_provider_req_position),
                .activation_req_group(pair_local_provider_req_group),
                .activation_rsp_valid(pair_active_q ? pair_a_valid : provider_rsp_valid),
                .activation_rsp_ready(pair_local_provider_rsp_ready),
                .activation_rsp_position(pair_active_q ? pair_a_position : provider_rsp_position),
                .activation_rsp_group(pair_active_q ? pair_a_group : provider_rsp_group),
                .activation_rsp_spike(pair_active_q ? pair_a_spike : provider_rsp_spike),
        .activation_rsp_winograd_spike(pair_active_q ? pair_a_winograd_spike : provider_rsp_winograd_spike),
        .activation_rsp_winograd_component(pair_active_q ? pair_a_winograd_component : provider_rsp_winograd_component),
                .activation_rsp_lane_valid(pair_active_q ? pair_a_lane_valid : provider_rsp_lane_valid),
                .activation_rsp_dw_spike(provider_rsp_dw_spike),
                .activation_rsp_pe_lane_valid(
                    provider_rsp_pe_lane_valid),
                .weight_replay_req_valid(weight_replay_req_valid),
                .weight_replay_req_ready(weight_replay_req_ready),
                .weight_replay_req_group(weight_replay_req_group),
                .weight_replay_rsp_valid(weight_replay_rsp_valid),
                .weight_replay_rsp_ready(weight_replay_rsp_ready),
                .weight_replay_rsp_weight(weight_replay_rsp_weight),
                .weight_replay_rsp_bias(weight_replay_rsp_bias),
                .weight_replay_rsp_pe_mask(weight_replay_rsp_pe_mask),
                .weight_replay_rsp_group(weight_replay_rsp_group),
                .weight_replay_rsp_last_group(
                    weight_replay_rsp_last_group),
                .weight_replay_rsp_tile_tag(weight_replay_rsp_tile_tag),
                // The optional P8 tail provider is disabled for this
                // production Conv operator.  Its payload is nevertheless
                // tied explicitly so macro-ON/OFF elaboration is X-free.
                .tail_weight_replay_req_valid(),
                .tail_weight_replay_req_ready(1'b0),
                .tail_weight_replay_req_group(),
                .tail_weight_replay_rsp_valid(1'b0),
                .tail_weight_replay_rsp_ready(),
                .tail_weight_replay_rsp_weight('0),
                .tail_weight_replay_rsp_bias('0),
                .tail_weight_replay_rsp_pe_mask('0),
                .tail_weight_replay_rsp_group('0),
                .tail_weight_replay_rsp_last_group(1'b0),
                .tail_weight_replay_rsp_tile_tag('0),
                .result_valid(pair_local_operator_result_valid),
                .result_ready(pair_local_operator_result_ready),
                .result_position(pair_local_operator_result_position),
                .result_output_base(pair_local_operator_result_output_base),
                .result_tile_tag(pair_local_operator_result_tile_tag),
                .result_pe_mask(pair_local_operator_result_pe_mask),
                .result_acc(pair_local_operator_result_acc),
                .run_cycles(), .activation_requests(),
                .weight_replay_requests(),
                .joined_replay_groups(pair_local_operator_joined_groups),
                .scalar_equivalent_groups(), .result_batches(),
                .source_join_wait_cycles(),
                .result_backpressure_cycles()
            );

            assign external_operator_start_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_active_q && operator_start_valid && pair_local_operator_start_ready && pair_merge_start_ready) : '0;
            assign external_operator_cfg_position_count = (ENABLE_PAIRED_CONV_BORROW != 0) ? (cur_positions_q) : '0;
            assign external_operator_cfg_group_count = (ENABLE_PAIRED_CONV_BORROW != 0) ? (current_group_count_q) : '0;
            assign external_operator_cfg_depthwise = (ENABLE_PAIRED_CONV_BORROW != 0) ? (1'b0) : '0;
            assign external_operator_cfg_dual_position = 1'b0;
            assign external_operator_cfg_winograd_f23 = (ENABLE_PAIRED_CONV_BORROW != 0) ? (current_winograd_f23) : '0;
            assign external_operator_cfg_activation_zero_group_skip = (ENABLE_PAIRED_CONV_BORROW != 0) ? (1'b0) : '0;
            assign external_operator_cfg_output_base = (ENABLE_PAIRED_CONV_BORROW != 0) ? (current_output_base + OUTPUT_W'(24)) : '0;
            assign external_operator_cfg_tile_tag = (ENABLE_PAIRED_CONV_BORROW != 0) ? (current_tile_tag + 1'b1) : '0;
            assign external_group_mask_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (1'b0) : '0;
            assign external_group_mask_position = (ENABLE_PAIRED_CONV_BORROW != 0) ? ('0) : '0;
            assign external_group_mask_bits = (ENABLE_PAIRED_CONV_BORROW != 0) ? ('0) : '0;
            assign external_activation_req_ready = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_active_q && pair_join_b_ready) : '0;
            assign external_activation_rsp_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_active_q && pair_b_valid) : '0;
            assign external_activation_rsp_position = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_b_position) : '0;
            assign external_activation_rsp_group = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_b_group) : '0;
            assign external_activation_rsp_spike = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_b_spike) : '0;
            assign external_activation_rsp_winograd_spike = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_b_winograd_spike) : '0;
            assign external_activation_rsp_winograd_component = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_b_winograd_component) : '0;
            assign external_activation_rsp_lane_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_b_lane_valid) : '0;
            assign external_activation_rsp_dw_spike = (ENABLE_PAIRED_CONV_BORROW != 0) ? ('0) : '0;
            assign external_activation_rsp_pe_lane_valid = (ENABLE_PAIRED_CONV_BORROW != 0) ? ({PE_COUNT{pair_b_lane_valid}}) : '0;
            assign external_result_ready = (ENABLE_PAIRED_CONV_BORROW != 0) ? (pair_active_q && pair_merge_b_ready) : '0;
        end else begin : g_external_operator
            assign operator_start_ready = external_operator_start_ready;
            assign operator_busy = external_operator_busy;
            assign operator_done = external_operator_done;
            assign operator_fault = external_compute_fault;
            assign operator_joined_groups =
                external_operator_joined_groups;

            assign provider_req_valid = external_activation_req_valid;
            assign provider_req_position =
                external_activation_req_position;
            assign provider_req_group = external_activation_req_group;
            assign provider_rsp_ready = external_activation_rsp_ready;
            assign provider_group_mask_ready = external_group_mask_ready;

            assign operator_result_valid = external_result_valid;
            assign operator_result_position = external_result_position;
            assign operator_result_output_base =
                OUTPUT_W'(external_result_output_base);
            assign operator_result_tile_tag = external_result_tile_tag;
            assign operator_result_pe_mask = external_result_pe_mask;
            assign operator_result_acc = external_result_acc;

            assign external_operator_start_valid = operator_start_valid;
            assign external_operator_cfg_position_count =
                current_frame_position_count_q;
            assign external_operator_cfg_group_count =
                current_group_count_q;
            assign external_operator_cfg_depthwise =
                current_depthwise_q;
            assign external_operator_cfg_dual_position =
                current_dual_position;
            assign external_operator_cfg_winograd_f23 = current_winograd_f23;
            // This is transaction state, not a property that the shared
            // fabric may reconstruct from global feature parameters.
            // Versioned G4 generations deliberately run dense until their
            // exact-support metadata has been co-versioned and published.
            assign external_operator_cfg_activation_zero_group_skip =
                operator_skip_enable_cfg;
            assign external_operator_cfg_output_base =
                EXTERNAL_OUTPUT_W'(current_output_base);
            assign external_operator_cfg_tile_tag = current_tile_tag;
            assign external_group_mask_valid = provider_group_mask_valid;
            assign external_group_mask_position =
                provider_group_mask_position;
            assign external_group_mask_bits = provider_group_mask_bits;
            assign external_activation_req_ready = provider_req_ready;
            assign external_activation_rsp_valid = provider_rsp_valid;
            assign external_activation_rsp_position =
                provider_rsp_position;
            assign external_activation_rsp_group = provider_rsp_group;
            assign external_activation_rsp_spike = provider_rsp_spike;
            assign external_activation_rsp_winograd_spike = provider_rsp_winograd_spike;
            assign external_activation_rsp_winograd_component = provider_rsp_winograd_component;
            assign external_activation_rsp_lane_valid =
                provider_rsp_lane_valid;
            assign external_activation_rsp_dw_spike =
                provider_rsp_dw_spike;
            assign external_activation_rsp_pe_lane_valid =
                provider_rsp_pe_lane_valid;
            assign external_result_ready = operator_result_ready;
        end
    endgenerate

    generate
        if (EXTERNAL_OUTPUT_W > OUTPUT_W) begin : g_external_base_guard
            assign external_output_base_overflow =
                (USE_EXTERNAL_COMPUTE != 0) && external_result_valid &&
                (|external_result_output_base[
                    EXTERNAL_OUTPUT_W-1:OUTPUT_W]);
        end else begin : g_external_base_no_guard
            assign external_output_base_overflow = 1'b0;
        end
    endgenerate

    generate
        if ((USE_EXTERNAL_COMPUTE != 0) || (ENABLE_PAIRED_CONV_BORROW != 0)) begin : g_external_quiescent_guard
            assign external_resource_quiescent =
                !external_stage_active && !external_copy_active &&
                !external_operator_busy && !external_result_valid;
        end else begin : g_internal_quiescent_guard
            // Default/internal mode must not depend on omitted external ports.
            assign external_resource_quiescent = 1'b1;
        end
    endgenerate

    logic pp_out_valid;
    logic pp_out_ready;
    logic [PE_COUNT*32-1:0] pp_out_value;
    logic [PE_COUNT*3-1:0] pp_out_spike;
    logic [PE_COUNT-1:0] pp_out_mask;
    logic [POS_W-1:0] pp_out_position;
    logic [OUTPUT_W-1:0] pp_out_base;
    logic [3:0] pp_out_tile;
    logic [TILE_TAG_W-1:0] pp_out_tag;
    // Two owned dispatch slots keep sink-ready out of wide payload CEs.
    // Packet and save-identity routing bit advance together. Registered
    // admission credit preserves II=1 except the existing ring's conservative
    // one-cycle admission bubble when a completely full queue drains.
    localparam integer DISPATCH_PAYLOAD_W = PE_COUNT*36 + POS_W +
        OUTPUT_W + 4 + TILE_TAG_W + 1;
    wire dispatch_ingress_ready;
    wire [DISPATCH_PAYLOAD_W-1:0] dispatch_payload;
    logic dispatch_valid_q;
    logic dispatch_downstream_ready;
    logic [PE_COUNT*32-1:0] dispatch_value_q;
    logic [PE_COUNT*3-1:0] dispatch_spike_q;
    logic [PE_COUNT-1:0] dispatch_mask_q;
    logic [POS_W-1:0] dispatch_position_q;
    logic [OUTPUT_W-1:0] dispatch_base_q;
    logic [3:0] dispatch_tile_q;
    logic [TILE_TAG_W-1:0] dispatch_tag_q;
    (* max_fanout = 32 *) logic dispatch_save_identity_q;
    logic result_identity_join_fault;
    logic result_identity_join_quiescent;
    logic dispatch_is_op05_tail;
    logic dispatch_is_op05_main;
    logic operator_postprocess_fire;
    logic op05_tail_spool_write_fire;
    logic op05_tail_spool_ready;
    (* ram_style = "block" *)
    logic [23:0] op05_tail_spike_memory [0:3135];
    logic [POS_W-1:0] op05_tail_spool_count_q;
    logic [POS_W-1:0] op05_tail_drain_issue_q;
    logic op05_tail_drain_valid_q;
    logic [POS_W-1:0] op05_tail_drain_position_q;
    logic [23:0] op05_tail_drain_spike_q;
    logic op05_tail_drain_fire;

    // Dynamic Conv identity storage.  External preload owns it only while the
    // main core remains idle.  During execution the result/identity join owns
    // reads, and a save-identity descriptor atomically mirrors every accepted
    // postprocessed result batch back into the selected physical storage.
    wire non_stem_identity_shape_match = phase_temp_identity_op ?
        phase_temp_complete : identity_shape_match;
    assign identity_frame_begin_valid_i =
        ((state_q == M_IDLE) && !identity_preload_open_q &&
         identity_preload_begin_valid) ||
        ((state_q == M_IDENTITY_BEGIN) &&
         current_save_identity_q && !phase_temp_save_op &&
         (!current_residual_add_q || non_stem_identity_shape_match));
    assign identity_frame_positions_i = (state_q == M_IDLE) ?
        identity_preload_position_count : current_frame_position_count_q;
    assign identity_frame_channels_i = (state_q == M_IDLE) ?
        identity_preload_channel_count : current_frame_channel_count_q;
    assign identity_frame_records_i = (state_q == M_IDLE) ?
        identity_preload_record_count : current_frame_record_count_q;
    assign identity_preload_begin_ready = (state_q == M_IDLE) &&
        !identity_preload_open_q && identity_frame_begin_ready_i;

    // Payload mux uses only identity_preload_open_q (never true in M_OPERATOR_RUN
    // because input_prepare_ready requires !identity_preload_open_q). Keeping
    // state_q and dispatch_save_identity_q out of the 384-bit wr_q6 and geometry
    // buses removes a 1.05 ns FSM fanout prefix before write_range_ok.
    always_comb begin : identity_write_mux
        integer identity_pe;
        identity_store_wr_valid = 1'b0;
        if ((state_q == M_IDLE) && identity_preload_open_q) begin
            identity_store_wr_valid = identity_preload_wr_valid;
        end else if ((state_q == M_OPERATOR_RUN) &&
                     dispatch_save_identity_q) begin
            identity_store_wr_valid = dispatch_valid_q && result_ready &&
                                       frame_write_ready_i &&
                                       g4_generation_sink_ready &&
                                       !phase_temp_save_op;
        end
        if (identity_preload_open_q) begin
            identity_store_wr_position = identity_preload_wr_position;
            identity_store_wr_tile = identity_preload_wr_tile;
            identity_store_wr_valid_lanes =
                identity_preload_wr_valid_lanes;
            identity_store_wr_q6 = identity_preload_wr_q6;
        end else begin
            identity_store_wr_position = dispatch_position_q;
            identity_store_wr_tile = dispatch_tile_q[1:0];
            if (dispatch_mask_q == {PE_COUNT{1'b1}})
                identity_store_wr_valid_lanes = 5'd24;
            else if (dispatch_mask_q == low_mask(16))
                identity_store_wr_valid_lanes = 5'd16;
            else
                identity_store_wr_valid_lanes = 5'd8;
            for (identity_pe = 0; identity_pe < PE_COUNT;
                 identity_pe = identity_pe + 1)
                identity_store_wr_q6[identity_pe*16 +: 16] =
                    dispatch_value_q[identity_pe*32 +: 16];
        end
    end
    assign identity_dispatch_wr_ready = phase_temp_save_op ?
        phase_temp_wr_ready : identity_store_wr_ready;
    assign phase_temp_wr_valid = phase_temp_save_op &&
        (state_q == M_OPERATOR_RUN) && dispatch_save_identity_q &&
        dispatch_valid_q && result_ready && frame_write_ready_i &&
        g4_generation_sink_ready;
    assign phase_temp_wr_position = dispatch_position_q;
    assign phase_temp_wr_q6 = identity_store_wr_q6[255:0];
    assign identity_preload_wr_ready = (state_q == M_IDLE) &&
        identity_preload_open_q && identity_store_wr_ready;
    assign identity_preload_complete = identity_preloaded_q;

    generate
        if (USE_SIGNED12_IDENTITY == 0) begin : g_identity_store_signed16
`ifdef V5_SIM_ASSERTS
            initial $display(
                "V5_P24_CONV_IDENTITY_STORE_ELAB kind=signed16 path=%m");
`endif
            v5_p24_conv_q6_identity_store #(
                .PE_COUNT(PE_COUNT), .Q6_W(16),
                .MAX_POSITIONS(MAX_POSITIONS),
                .MAX_CHANNELS(MAX_OUTPUTS),
                .MAX_RECORDS(MAX_IDENTITY_RECORDS),
                .POS_W(POS_W), .POSITION_COUNT_W(POSITION_COUNT_W),
                .CHANNEL_W(OUTPUT_W), .TILE_W(2),
                .RECORD_ADDR_W($clog2(MAX_IDENTITY_RECORDS)),
                .RECORD_COUNT_W(RECORD_COUNT_W),
                .FRAME_BEGIN_NO_CONCURRENT_WR(1'b1)
            ) u_identity_store (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .frame_begin_valid(identity_frame_begin_valid_i),
                .frame_begin_ready(identity_frame_begin_ready_i),
                .frame_position_count(identity_frame_positions_i),
                .frame_channel_count(identity_frame_channels_i),
                .frame_record_count(identity_frame_records_i),
                .wr_valid(identity_store_wr_valid),
                .wr_ready(identity_store_wr_ready),
                .wr_position(identity_store_wr_position),
                .wr_tile(identity_store_wr_tile),
                .wr_valid_lanes(identity_store_wr_valid_lanes),
                .wr_q6(identity_store_wr_q6),
                .wr_idle(identity_store_wr_idle),
                .wr_cmd_idle(identity_store_wr_cmd_idle_i),
                .wr_commit(identity_store_wr_commit),
                .rd_req_valid(normal_identity_rd_req_valid &&
                              !identity_join_rd_req_tile[2]),
                .rd_req_ready(normal_identity_rd_req_ready),
                .rd_req_position(identity_store_rd_req_position),
                .rd_req_tile(identity_store_rd_req_tile),
                .rd_rsp_valid(normal_identity_rd_rsp_valid),
                .rd_rsp_ready(normal_identity_rd_rsp_ready),
                .rd_rsp_position(normal_identity_rd_rsp_position),
                .rd_rsp_tile(normal_identity_rd_rsp_tile),
                .rd_rsp_q6(normal_identity_rd_rsp_q6),
                .configured(identity_store_configured),
                .frame_complete(identity_store_frame_complete),
                .fault(identity_store_fault),
                .active_position_count(identity_active_positions),
                .active_channel_count(identity_active_channels),
                .active_record_count(identity_active_records),
                .accepted_writes(), .accepted_reads()
            );
            assign phase_identity_raw_wr_ready = 1'b0;
            assign phase_identity_raw_wr_commit = 1'b0;
            assign phase_identity_raw_wr_idle = 1'b1;
            assign phase_identity_raw_rd_req_ready = 1'b0;
            assign phase_identity_raw_rd_rsp_valid = 1'b0;
            assign phase_identity_raw_rd_rsp_tag = '0;
            assign phase_identity_raw_rd_rsp_data = '0;
            assign phase_identity_raw_rd_idle = 1'b1;
            assign normal_identity_rd_req_ready_no_phase_arb = normal_identity_rd_req_ready;
        end else begin : g_identity_store_signed12
`ifdef V5_SIM_ASSERTS
            initial $display(
                "V5_P24_CONV_IDENTITY_STORE_ELAB kind=signed12 path=%m");
`endif
            v5_p24_conv_q6_identity_store_signed12 #(
                .PE_COUNT(PE_COUNT), .Q6_W(16),
                .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
                .MAX_POSITIONS(MAX_POSITIONS),
                .MAX_CHANNELS(MAX_OUTPUTS),
                .MAX_RECORDS(MAX_IDENTITY_RECORDS),
                .POS_W(POS_W), .POSITION_COUNT_W(POSITION_COUNT_W),
                .CHANNEL_W(OUTPUT_W), .TILE_W(2),
                .RECORD_ADDR_W($clog2(MAX_IDENTITY_RECORDS)),
                .RECORD_COUNT_W(RECORD_COUNT_W),
                .USE_DEDICATED_ID_CLEAR(USE_DEDICATED_ID_CLEAR),
                .FRAME_BEGIN_NO_CONCURRENT_WR(1'b1)
            ) u_identity_store (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .clear_id_dedicated(clear_id_dedicated),
                .frame_begin_valid(identity_frame_begin_valid_i),
                .frame_begin_ready(identity_frame_begin_ready_i),
                .frame_position_count(identity_frame_positions_i),
                .frame_channel_count(identity_frame_channels_i),
                .frame_record_count(identity_frame_records_i),
                .wr_valid(identity_store_wr_valid),
                .wr_ready(identity_store_wr_ready),
                .wr_position(identity_store_wr_position),
                .wr_tile(identity_store_wr_tile),
                .wr_valid_lanes(identity_store_wr_valid_lanes),
                .wr_q6(identity_store_wr_q6),
                .wr_idle(identity_store_wr_idle),
                .wr_cmd_idle(identity_store_wr_cmd_idle_i),
                .wr_commit(identity_store_wr_commit),
                .rd_req_valid(normal_identity_rd_req_valid &&
                              !identity_join_rd_req_tile[2]),
                .rd_req_ready(normal_identity_rd_req_ready),
                .rd_req_position(identity_store_rd_req_position),
                .rd_req_tile(identity_store_rd_req_tile),
                .rd_rsp_valid(normal_identity_rd_rsp_valid),
                .rd_rsp_ready(normal_identity_rd_rsp_ready),
                .rd_rsp_position(normal_identity_rd_rsp_position),
                .rd_rsp_tile(normal_identity_rd_rsp_tile),
                .rd_rsp_q6(normal_identity_rd_rsp_q6),
                .configured(identity_store_configured),
                .frame_complete(identity_store_frame_complete),
                .fault(identity_store_fault),
                .active_position_count(identity_active_positions),
                .active_channel_count(identity_active_channels),
                .active_record_count(identity_active_records),
                .rd_req_ready_no_phase_arb(
                    normal_identity_rd_req_ready_no_phase_arb),
                .accepted_writes(), .accepted_reads(),
                .range_rejections(),
                .phase_raw_lease_active(phase_morph_active_i),
                .phase_raw_wr_valid(phase_identity_raw_wr_valid),
                .phase_raw_wr_ready(phase_identity_raw_wr_ready),
                .phase_raw_wr_addr(phase_identity_raw_wr_addr),
                .phase_raw_wr_data(phase_identity_raw_wr_data),
                .phase_raw_wr_commit(phase_identity_raw_wr_commit),
                .phase_raw_wr_idle(phase_identity_raw_wr_idle),
                .phase_raw_rd_req_valid(
                    phase_identity_raw_rd_req_valid),
                .phase_raw_rd_req_ready(
                    phase_identity_raw_rd_req_ready),
                .phase_raw_rd_req_addr(phase_identity_raw_rd_req_addr),
                .phase_raw_rd_req_tag(phase_identity_raw_rd_req_tag),
                .phase_raw_rd_rsp_valid(
                    phase_identity_raw_rd_rsp_valid),
                .phase_raw_rd_rsp_ready(
                    phase_identity_raw_rd_rsp_ready),
                .phase_raw_rd_rsp_tag(phase_identity_raw_rd_rsp_tag),
                .phase_raw_rd_rsp_data(phase_identity_raw_rd_rsp_data),
                .phase_raw_rd_idle(phase_identity_raw_rd_idle)
            );
        end
    endgenerate

    // Identity read-role mux.  The ordered join retains its frozen signed16
    // ABI.  Only its storage endpoint changes during the five-op stripe:
    //   slot2 -> full-frame main144 + stripe-local spill16
    //   slot4 -> stripe-local 16x signed16 temporary residual.
    // Pre-add the operator-constant phase identity offsets at enqueue into a
    // 4-entry shift queue mirroring u_result_identity_join so slot-0 head Q
    // drives BRAM/range checks directly without a post-flop CARRY8 cascade.
    localparam integer PHASE_ID_REQ_CNT_W =
        (RESULT_JOIN_INPUT_FIFO_DEPTH <= 1) ? 1 :
        $clog2(RESULT_JOIN_INPUT_FIFO_DEPTH + 1);
    (* ram_style = "registers", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [POS_W:0] phase_spill_req_pos_mem_q [0:RESULT_JOIN_INPUT_FIFO_DEPTH-1];
    (* ram_style = "registers", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [POS_W:0] phase_temp_req_pos_mem_q [0:RESULT_JOIN_INPUT_FIFO_DEPTH-1];
    (* ram_style = "registers", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [POS_W:0] phase_global_req_pos_mem_q [0:RESULT_JOIN_INPUT_FIFO_DEPTH-1];
    logic [PHASE_ID_REQ_CNT_W-1:0] phase_id_req_cnt_q;

    assign phase_spill_req_position_ext = phase_spill_req_pos_mem_q[0];
    assign phase_temp_req_position_ext = phase_temp_req_pos_mem_q[0];
    assign phase_temp_rsp_position_ext =
        {1'b0, phase_temp_rd_rsp_position};
    assign phase_temp_logical_rsp_position =
        (phase_temp_rsp_position_ext >= phase_temp_identity_offset_q) ?
        POS_W'(phase_temp_rsp_position_ext - phase_temp_identity_offset_q) :
        '0;

    assign phase_global_identity_position = phase_global_req_pos_mem_q[0];
    assign phase_identity_raw_rd_req_addr =
        phase_global_identity_position[POS_W:1];
    assign phase_identity_raw_rd_req_tag =
        14'(identity_store_rd_req_position);
    assign phase_stem_req_ready = phase_identity_raw_rd_req_ready &&
                                  phase_spill_rd_req_ready;
    assign phase_identity_raw_rd_req_valid =
        identity_store_rd_req_valid && phase_stem_identity_op &&
        phase_spill_rd_req_ready;
    assign phase_spill_rd_req_valid = identity_store_rd_req_valid &&
        phase_stem_identity_op && phase_identity_raw_rd_req_ready;
    assign phase_spill_rd_req_position =
        POS_W'(phase_spill_req_position_ext);
    assign phase_temp_rd_req_valid = identity_store_rd_req_valid &&
                                     phase_temp_identity_op;
    assign phase_temp_rd_req_position =
        POS_W'(phase_temp_req_position_ext);
    assign normal_identity_rd_req_valid = identity_store_rd_req_valid &&
        !phase_stem_identity_op && !phase_temp_identity_op;

    assign identity_store_rd_req_ready = phase_stem_identity_op ?
        phase_stem_req_ready :
        (phase_temp_identity_op ? phase_temp_rd_req_ready :
         normal_identity_rd_req_ready_no_phase_arb);

    assign phase_stem_rsp_valid = phase_identity_raw_rd_rsp_valid &&
                                  phase_spill_rd_rsp_valid;
    assign phase_stem_rsp_ready = identity_store_rd_rsp_ready;
    assign phase_identity_raw_rd_rsp_ready = phase_stem_identity_op &&
        phase_spill_rd_rsp_valid && phase_stem_rsp_ready;
    assign phase_spill_rd_rsp_ready = phase_stem_identity_op &&
        phase_identity_raw_rd_rsp_valid && phase_stem_rsp_ready;
    assign phase_temp_rsp_hold_ready = !phase_temp_rsp_hold_valid_q ||
        (phase_temp_identity_op && identity_store_rd_rsp_ready);
    assign phase_temp_rd_rsp_ready = rst_n && !clear &&
        phase_temp_identity_op && phase_temp_rsp_hold_ready;
    assign phase_temp_rsp_accept = phase_temp_rd_rsp_valid &&
                                   phase_temp_rd_rsp_ready;
    assign normal_identity_rd_rsp_ready =
        !phase_stem_identity_op && !phase_temp_identity_op &&
        identity_store_rd_rsp_ready;

    assign phase_global_identity_rsp_position =
        phase_global_stem_offset_q +
        (POS_W+1)'(phase_identity_raw_rd_rsp_tag);
    assign phase_selected_main144 =
        phase_global_identity_rsp_position[0] ?
        phase_identity_raw_rd_rsp_data[287:144] :
        phase_identity_raw_rd_rsp_data[143:0];
    assign phase_reconstructed_q10 = {
        phase_spill_rd_rsp_data[63:48], phase_selected_main144};
    always_comb begin : phase_stem_identity_expand
        integer phase_lane;
        phase_stem_rsp_q6 = '0;
        for (phase_lane = 0; phase_lane < 16;
             phase_lane = phase_lane + 1)
            phase_stem_rsp_q6[phase_lane*16 +: 16] =
                {{6{phase_reconstructed_q10[phase_lane*10 + 9]}},
                 phase_reconstructed_q10[phase_lane*10 +: 10]};
    end
    assign phase_stem_rsp_position =
        POS_W'(phase_identity_raw_rd_rsp_tag);
    assign phase_identity_response_tag_fault = phase_stem_rsp_valid &&
        (((phase_stem_identity_offset_q +
           (POS_W+1)'(phase_identity_raw_rd_rsp_tag)) !=
          {1'b0, phase_spill_rd_rsp_position}) ||
         (phase_spill_rd_rsp_data[67:65] != 3'b111));
    assign phase_identity_address_fault =
        (phase_stem_identity_op && identity_store_rd_req_valid &&
         ((phase_global_identity_position >= MAX_POSITIONS) ||
          (phase_spill_req_position_ext >=
           phase_stem_position_limit_q))) ||
        (phase_temp_identity_op && identity_store_rd_req_valid &&
         ((!phase_temp_base_valid_q) ||
          (phase_temp_req_position_ext >= phase_temp_position_limit_q)));
    assign phase_temp_response_tag_fault =
        phase_temp_identity_op && phase_temp_rd_rsp_valid &&
        ((phase_temp_rsp_position_ext < phase_temp_identity_offset_q) ||
         ((phase_temp_rsp_position_ext - phase_temp_identity_offset_q) >=
          phase_current_position_limit_q));

    assign identity_store_rd_rsp_valid = phase_stem_identity_op ?
        phase_stem_rsp_valid :
        (phase_temp_identity_op ? phase_temp_rsp_hold_valid_q :
         normal_identity_rd_rsp_valid);
    assign identity_store_rd_rsp_position = phase_stem_identity_op ?
        phase_stem_rsp_position :
        (phase_temp_identity_op ? phase_temp_rsp_hold_position_q :
         normal_identity_rd_rsp_position);
    // Preserve the response handshake so the ordered join retires its
    // outstanding-read credit, but poison malformed phase-temp metadata.
    // Slot four is fixed to a single C16 identity tile, so tile three can
    // never match its legal request.  The join therefore consumes and drops
    // the bad response without admitting its payload to postprocess.  Simply
    // suppressing VALID here would strand an outstanding credit across clear.
    assign identity_store_rd_rsp_tile = phase_stem_identity_op ? 2'd0 :
        (phase_temp_identity_op ?
         (phase_temp_rsp_hold_bad_q ? 2'd3 : 2'd0) :
         normal_identity_rd_rsp_tile);
    assign identity_store_rd_rsp_q6 = phase_stem_identity_op ?
        phase_stem_rsp_q6 :
        (phase_temp_identity_op ? {128'd0, phase_temp_rsp_hold_q6_q} :
         normal_identity_rd_rsp_q6);

    // 2026-09-16: exact 2x2 output ordering, before the identity join.
    logic [POS_W-1:0] w2d_next_position_q;
    logic [15:0] w2d_next_column_q;
    wire [POS_W-1:0] physical_operator_position = current_winograd_2d ?
        ((operator_result_position==0) ? POS_W'(0) : w2d_next_position_q) : operator_result_position;
    wire [15:0] physical_operator_column = (operator_result_position==0) ? 16'd0 : w2d_next_column_q;
    always_ff @(posedge clk) begin
        if(!rst_n || clear) begin w2d_next_position_q<=0;w2d_next_column_q<=0;end
        else if(operator_result_valid && operator_result_ready && current_winograd_2d &&
                (!pair_active_q || pair_result_tail)) begin
            case(operator_result_position[1:0])
                0,2:begin w2d_next_position_q<=physical_operator_position+1'b1;
                          w2d_next_column_q<=physical_operator_column+1'b1;end
                1:begin w2d_next_position_q<=physical_operator_position+POS_W'(cur_output_w_q)-1'b1;
                        w2d_next_column_q<=physical_operator_column-1'b1;end
                3:begin
                    if(physical_operator_column==cur_output_w_q-1'b1) begin
                        w2d_next_position_q<=physical_operator_position+1'b1;w2d_next_column_q<=0;
                    end else begin
                        w2d_next_position_q<=physical_operator_position-POS_W'(cur_output_w_q)+1'b1;
                        w2d_next_column_q<=physical_operator_column+1'b1;
                    end
                end
            endcase
        end
    end
    wire phase_id_req_push = operator_result_valid && operator_result_ready &&
                             current_residual_add_q;
    wire phase_id_req_pop = identity_store_rd_req_valid &&
                            identity_store_rd_req_ready &&
                            !identity_join_rd_req_tile[2];
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            phase_id_req_cnt_q <= '0;
        end else begin
            if (phase_id_req_pop) begin
                for (int s_i = 0;
                     s_i < RESULT_JOIN_INPUT_FIFO_DEPTH - 1;
                     s_i = s_i + 1) begin
                    phase_spill_req_pos_mem_q[s_i] <=
                        phase_spill_req_pos_mem_q[s_i + 1];
                    phase_temp_req_pos_mem_q[s_i] <=
                        phase_temp_req_pos_mem_q[s_i + 1];
                    phase_global_req_pos_mem_q[s_i] <=
                        phase_global_req_pos_mem_q[s_i + 1];
                end
            end
            if (phase_id_req_push) begin
                if (phase_id_req_pop) begin
                    phase_spill_req_pos_mem_q[phase_id_req_cnt_q - 1'b1] <=
                        phase_stem_identity_offset_q +
                        {1'b0, physical_operator_position};
                    phase_temp_req_pos_mem_q[phase_id_req_cnt_q - 1'b1] <=
                        phase_temp_identity_offset_q +
                        {1'b0, physical_operator_position};
                    phase_global_req_pos_mem_q[phase_id_req_cnt_q - 1'b1] <=
                        phase_global_stem_offset_q +
                        {1'b0, physical_operator_position};
                end else begin
                    phase_spill_req_pos_mem_q[phase_id_req_cnt_q] <=
                        phase_stem_identity_offset_q +
                        {1'b0, physical_operator_position};
                    phase_temp_req_pos_mem_q[phase_id_req_cnt_q] <=
                        phase_temp_identity_offset_q +
                        {1'b0, physical_operator_position};
                    phase_global_req_pos_mem_q[phase_id_req_cnt_q] <=
                        phase_global_stem_offset_q +
                        {1'b0, physical_operator_position};
                end
            end
            unique case ({phase_id_req_push, phase_id_req_pop})
                2'b10: phase_id_req_cnt_q <= phase_id_req_cnt_q + 1'b1;
                2'b01: phase_id_req_cnt_q <= phase_id_req_cnt_q - 1'b1;
                default: phase_id_req_cnt_q <= phase_id_req_cnt_q;
            endcase
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (state_is_preload_ctrl_q !== (state_q == M_PRELOAD))
            $fatal(1, "CONV_PRELOAD_CTRL_FLAG_DRIFT");
        if (state_is_promote_ctrl_q !== (state_q == M_PROMOTE))
            $fatal(1, "CONV_PROMOTE_CTRL_FLAG_DRIFT");
        if (!phase_stem_identity_op && !phase_temp_identity_op &&
            (normal_identity_rd_req_ready_no_phase_arb !==
             normal_identity_rd_req_ready))
            $fatal(1, "CONV_NORMAL_ID_NO_PHASE_ARB_DRIFT");
        if (identity_frame_begin_valid_i !==
            (((state_q == M_IDLE) && !identity_preload_open_q &&
              identity_preload_begin_valid) ||
             ((state_q == M_IDENTITY_BEGIN) &&
              current_save_identity_q && !phase_temp_save_op &&
              (!current_residual_add_q || selected_identity_shape_match))))
            $fatal(1, "CONV_ID_BEGIN_NON_STEM_DRIFT");
    end
    always_ff @(posedge clk) if (rst_n && !clear && identity_store_rd_req_valid) begin
        if (phase_spill_req_position_ext !==
            (phase_stem_identity_offset_q + {1'b0, identity_store_rd_req_position}))
            $fatal(1, "CONV_PHASE_SPILL_POS_QUEUE_DRIFT");
        if (phase_temp_req_position_ext !==
            (phase_temp_identity_offset_q + {1'b0, identity_store_rd_req_position}))
            $fatal(1, "CONV_PHASE_TEMP_POS_QUEUE_DRIFT");
        if (phase_global_identity_position !==
            (phase_global_stem_offset_q + {1'b0, identity_store_rd_req_position}))
            $fatal(1, "CONV_PHASE_GLOBAL_POS_QUEUE_DRIFT");
    end
    // synthesis translate_on
`endif
    v5_p24_result_identity_join #(
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .PE_COUNT(PE_COUNT), .BW_ACC(BW_ACC),
        .MAX_POSITIONS(MAX_POSITIONS), .MAX_OUTPUTS(MAX_OUTPUTS),
        // The shared ordered join has a frozen eight-tile interface.  Conv
        // descriptors currently use only tiles 0..2 (up to 64 channels), so
        // its three-bit identity tile is safely narrowed at the local store.
        .TILE_TAG_W(TILE_TAG_W), .IDENTITY_TILES(8),
        .INPUT_FIFO_DEPTH(RESULT_JOIN_INPUT_FIFO_DEPTH),
        .POS_W(POS_W), .OUTPUT_W(OUTPUT_W),
        .USE_DEDICATED_JOIN_CLEAR(USE_DEDICATED_ID_CLEAR)
    ) u_result_identity_join (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .clear_join_dedicated(clear_join_dedicated),
        .result_valid(operator_result_valid),
        .result_ready(operator_result_ready),
        .result_position(physical_operator_position),
        .result_output_base(operator_result_output_base),
        .result_output_tile(operator_result_tile_tag[3:0]),
        .result_tile_tag(operator_result_tile_tag),
        .result_pe_mask(operator_result_pe_mask),
        .result_acc(operator_result_acc),
        .cfg_output_shift(current_output_shift_q),
        .cfg_residual_add(current_residual_add_q),
        .identity_rd_req_valid(identity_store_rd_req_valid),
        .identity_rd_req_ready(identity_store_rd_req_ready &&
                               !identity_join_rd_req_tile[2]),
        .identity_rd_req_position(identity_store_rd_req_position),
        .identity_rd_req_tile(identity_join_rd_req_tile),
        .identity_rd_rsp_valid(identity_store_rd_rsp_valid),
        .identity_rd_rsp_ready(identity_store_rd_rsp_ready),
        .identity_rd_rsp_position(identity_store_rd_rsp_position),
        .identity_rd_rsp_tile({1'b0, identity_store_rd_rsp_tile}),
        .identity_rd_rsp_q6(identity_store_rd_rsp_q6),
        .out_valid(pp_out_valid), .out_ready(pp_out_ready),
        .out_value_q6(pp_out_value), .out_spike_q0(pp_out_spike),
        .out_pe_mask(pp_out_mask), .out_position(pp_out_position),
        .out_output_base(pp_out_base), .out_output_tile(pp_out_tile),
        .out_tile_tag(pp_out_tag), .fault(result_identity_join_fault),
        .quiescent(result_identity_join_quiescent), .run_cycles(),
        .input_batches(), .identity_requests(identity_read_batches),
        .identity_responses(),
        .bypass_batches(identity_bypass_batches), .joined_batches(),
        .output_batches(), .join_wait_cycles(),
        .downstream_backpressure_cycles(),
        .dropped_identity_responses()
    );

    assign dispatch_is_op05_tail = op05_p24p8_active_q &&
        (dispatch_tag_q == TILE_TAG_W'(16'h0501));
    assign dispatch_is_op05_main = op05_p24p8_active_q &&
        (dispatch_tag_q == TILE_TAG_W'(16'h0500));
    assign op05_tail_spool_ready =
        (op05_tail_spool_count_q < POS_W'(3136));
    assign dispatch_downstream_ready = (state_q == M_OPERATOR_RUN) &&
        (dispatch_is_op05_tail ?
            op05_tail_spool_ready :
            (result_ready && frame_write_ready_i &&
             g4_generation_sink_ready &&
             (!dispatch_save_identity_q ||
              identity_dispatch_wr_ready)));
    assign pp_out_ready = (state_q == M_OPERATOR_RUN) &&
        dispatch_ingress_ready;
    assign operator_postprocess_fire =
        (state_q == M_OPERATOR_RUN) &&
        dispatch_valid_q && dispatch_downstream_ready;
    assign op05_tail_spool_write_fire =
        operator_postprocess_fire && dispatch_is_op05_tail;

    assign {dispatch_value_q, dispatch_spike_q, dispatch_mask_q,
            dispatch_position_q, dispatch_base_q, dispatch_tile_q,
            dispatch_tag_q, dispatch_save_identity_q} = dispatch_payload;

    v5_p24_result_ready_ring2 #(.PAYLOAD_W(DISPATCH_PAYLOAD_W))
    u_dispatch_ring (
        .clk(clk), .rst_n(rst_n),
        .clear(clear || (state_q != M_OPERATOR_RUN)),
        .s_valid(pp_out_valid && (state_q == M_OPERATOR_RUN)),
        .s_ready(dispatch_ingress_ready),
        .s_payload({pp_out_value, pp_out_spike, pp_out_mask,
                    pp_out_position, pp_out_base, pp_out_tile,
                    pp_out_tag, current_save_identity_q}),
        .m_valid(dispatch_valid_q),
        .m_ready(dispatch_downstream_ready),
        .m_payload(dispatch_payload)
    );

    // The tail has already passed the same residual/shift/threshold path as
    // the main tile.  Only its eight 3-bit spikes are retained, reducing the
    // tile-major reorder store from 1.204 Mbit of signed48 accumulators to
    // 75,264 bits (about three RAMB36 payloads, four after packing/control).
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            op05_tail_spool_count_q <= '0;
            op05_tail_drain_issue_q <= '0;
            op05_tail_drain_valid_q <= 1'b0;
            op05_tail_drain_position_q <= '0;
            op05_tail_drain_spike_q <= '0;
        end else begin
            if ((state_q == M_FRAME_BEGIN) && frame_begin_fire) begin
                op05_tail_spool_count_q <= '0;
                op05_tail_drain_issue_q <= '0;
                op05_tail_drain_valid_q <= 1'b0;
            end

            if (op05_tail_spool_write_fire) begin
                op05_tail_spike_memory[dispatch_position_q] <=
                    dispatch_spike_q[23:0];
                op05_tail_spool_count_q <=
                    op05_tail_spool_count_q + 1'b1;
            end

            if (state_q != M_E32_TAIL_DRAIN) begin
                op05_tail_drain_valid_q <= 1'b0;
            end else if (!op05_tail_drain_valid_q ||
                         op05_tail_drain_fire) begin
                if (op05_tail_drain_issue_q < POS_W'(3136)) begin
                    op05_tail_drain_spike_q <=
                        op05_tail_spike_memory[
                            op05_tail_drain_issue_q];
                    op05_tail_drain_position_q <=
                        op05_tail_drain_issue_q;
                    op05_tail_drain_issue_q <=
                        op05_tail_drain_issue_q + 1'b1;
                    op05_tail_drain_valid_q <= 1'b1;
                end else begin
                    op05_tail_drain_valid_q <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // Compact output frame and layer-local promotion
    // ------------------------------------------------------------------
    assign frame_begin_valid_i = (state_q == M_FRAME_BEGIN) &&
        (!p94_build_start_g4 ||
         (provider_support_build_cfg_ready &&
          provider_generation_write_idle));
    assign result_valid =
        (state_q == M_E32_TAIL_DRAIN) ?
            (op05_tail_drain_valid_q && frame_write_ready_i &&
             g4_generation_sink_ready) :
            (dispatch_valid_q &&
             (state_q == M_OPERATOR_RUN) &&
             !dispatch_is_op05_tail &&
             frame_write_ready_i &&
             g4_generation_sink_ready &&
             (!dispatch_save_identity_q ||
              identity_dispatch_wr_ready));
    assign result_op = (state_q == M_E32_TAIL_DRAIN) ?
        current_op_q : OP_W'(dispatch_tag_q[15:8]);
    assign result_position = (state_q == M_E32_TAIL_DRAIN) ?
        op05_tail_drain_position_q : dispatch_position_q;
    assign result_output_base = (state_q == M_E32_TAIL_DRAIN) ?
        OUTPUT_W'(24) : dispatch_base_q;
    assign result_pe_mask = (state_q == M_E32_TAIL_DRAIN) ?
        low_mask(8) : dispatch_mask_q;
    assign result_value_q6 = (state_q == M_E32_TAIL_DRAIN) ?
        '0 : dispatch_value_q;
    assign result_spike_q0 = (state_q == M_E32_TAIL_DRAIN) ?
        {{(PE_COUNT*3-24){1'b0}}, op05_tail_drain_spike_q} :
        dispatch_spike_q;
    // Static-disabled E32 cannot enter this state. Keep its ready cone
    // out of the production state-register enable, without a timing exception.
    assign op05_tail_drain_fire =
        (ENABLE_OP05_P24P8_E32 != 0) &&
        (state_q == M_E32_TAIL_DRAIN) &&
        op05_tail_drain_valid_q && result_ready &&
        frame_write_ready_i && g4_generation_sink_ready;

    // Present the same result token to the inactive circular generation only
    // when all pre-existing sinks are ready.  Conversely, the gates above add
    // generation READY to those sinks, making frame/result/identity/provider
    // acceptance one atomic transaction.
    assign provider_generation_write_valid = g4_direct_transition_q &&
        (((state_q == M_OPERATOR_RUN) && dispatch_valid_q &&
          !dispatch_is_op05_tail && result_ready && frame_write_ready_i &&
          (!dispatch_save_identity_q || identity_dispatch_wr_ready)) ||
         ((state_q == M_E32_TAIL_DRAIN) &&
          op05_tail_drain_valid_q && result_ready && frame_write_ready_i));
    assign provider_generation_write_fire =
        provider_generation_write_valid &&
        provider_generation_write_ready_run_mode;
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && !clear &&
        ((state_q == M_OPERATOR_RUN) || (state_q == M_E32_TAIL_DRAIN))) begin
        if (provider_generation_write_ready_run_mode !== provider_generation_write_ready)
            $fatal(1, "CONV_GEN_WRITE_READY_RUN_MODE_MISMATCH");
    end
`endif
    assign g4_write_protocol_fault = provider_generation_write_fire &&
        ((result_position != g4_expected_position_q) ||
         (result_output_base != g4_expected_output_base_q) ||
         (g4_write_records_q >= g4_expected_records_q) ||
         (g4_write_row_q < cur_output_row_base_q) ||
         (g4_write_row_q >= cur_output_row_end_q) ||
         (g4_write_column_q >= cur_output_w_q));

    assign frame_external_read_window = (state_q == M_FINISHED) ||
        ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
         output_frame_commit_certificate_valid &&
         ((state_q == M_OPERATOR_RUN) ||
          (state_q == M_FRAME_DRAIN)));
    assign frame_read_req_valid_i = (state_q == M_PROMOTE) ?
        (promote_issue_q < current_promote_record_count_q) :
        (frame_external_read_window && output_read_req_valid);
    assign frame_read_req_addr_i = (state_q == M_PROMOTE) ?
        RECORD_ADDR_W'(promote_issue_q) : output_read_req_addr;
    assign output_read_req_ready = frame_external_read_window &&
                                   frame_read_req_ready_ext_i;
    assign frame_read_rsp_ready_i = (state_q == M_PROMOTE) ?
                                    provider_load_ready :
                                    (frame_external_read_window ?
                                     output_read_rsp_ready : 1'b0);
    assign output_read_rsp_valid = frame_external_read_window &&
                                   frame_read_rsp_valid_i;
    assign output_read_rsp_addr = frame_read_rsp_addr_i;
    assign output_read_rsp_data = frame_read_rsp_data_i;

    v5_p24_conv_frame_store #(
        .PE_COUNT(PE_COUNT), .MAX_POSITIONS(MAX_POSITIONS),
        .MAX_CHANNELS(MAX_CHANNELS), .MAX_RECORDS(MAX_FRAME_RECORDS),
        .TILE_TAG_W(TILE_TAG_W), .POS_W(POS_W),
        .POSITION_COUNT_W(POSITION_COUNT_W), .CHANNEL_W(CHANNEL_W),
        .RECORD_ADDR_W(RECORD_ADDR_W),
        .RECORD_COUNT_W(RECORD_COUNT_W)
    ) u_output_frame (
        .clk(clk), .rst_n(rst_n),
        .clear(USE_DEDICATED_ID_CLEAR ? clear_frame_dedicated : clear),
        .frame_begin_valid(frame_begin_valid_i),
        .frame_begin_ready(frame_begin_ready_i),
        .frame_position_count(current_frame_position_count_q),
        .frame_channel_count(current_frame_channel_count_q),
        .frame_record_count(current_frame_record_count_q),
        .write_valid(
            ((state_q == M_OPERATOR_RUN) &&
             dispatch_valid_q && !dispatch_is_op05_tail &&
             result_ready &&
             g4_generation_sink_ready &&
             (!dispatch_save_identity_q ||
              identity_dispatch_wr_ready)) ||
            ((state_q == M_E32_TAIL_DRAIN) &&
             op05_tail_drain_valid_q && result_ready &&
             g4_generation_sink_ready)),
        .write_ready(frame_write_ready_i),
        .write_position((state_q == M_E32_TAIL_DRAIN) ?
            op05_tail_drain_position_q : dispatch_position_q),
        .write_tile_tag((state_q == M_E32_TAIL_DRAIN) ?
            TILE_TAG_W'(16'h0501) : dispatch_tag_q),
        .write_pe_mask((state_q == M_E32_TAIL_DRAIN) ?
            low_mask(8) : dispatch_mask_q),
        .write_spike((state_q == M_E32_TAIL_DRAIN) ?
            {{(PE_COUNT*3-24){1'b0}},
             op05_tail_drain_spike_q} :
            dispatch_spike_q),
        .read_req_valid(frame_read_req_valid_i),
        .read_req_ready(frame_read_req_ready_i),
        .read_req_addr(frame_read_req_addr_i),
        .read_rsp_valid(frame_read_rsp_valid_i),
        .read_rsp_ready(frame_read_rsp_ready_i),
        .read_rsp_addr(frame_read_rsp_addr_i),
        .read_rsp_data(frame_read_rsp_data_i),
        .ext_read_rsp_ready(output_read_rsp_ready),
        .read_req_ready_ext_rsp(frame_read_req_ready_ext_i),
        .frame_commit_valid(output_frame_commit_valid),
        .frame_commit_position(output_frame_commit_position),
        .frame_commit_tile_tag(output_frame_commit_tile_tag),
        .frame_committed_positions(output_frame_committed_positions),
        .frame_commit_certificate_valid(
            output_frame_commit_certificate_valid),
        .configured(), .frame_complete(output_frame_complete),
        .fault(frame_fault_i), .accepted_writes(), .accepted_reads()
    );

    assign output_frame_records = current_frame_record_count_q;
    assign activation_ddr_requests = provider_ddr_requests;
    assign p94_w2_payload_accepts = (ENABLE_P94_COVERSION != 0) ?
        provider_support_payload_commits_accepted : 64'd0;
    assign p94_w2_payload_rejects = (ENABLE_P94_COVERSION != 0) ?
        provider_support_payload_commits_rejected : 64'd0;
    assign p94_support_physical_commits =
        (ENABLE_P94_COVERSION != 0) ?
        provider_support_physical_commits : 64'd0;
    assign p94_builds_completed = (ENABLE_P94_COVERSION != 0) ?
        provider_support_generations_completed : 64'd0;
    assign p94_payload_seals = (ENABLE_P94_COVERSION != 0) ?
        provider_support_payload_seals_accepted : 64'd0;
    assign p94_support_seals = (ENABLE_P94_COVERSION != 0) ?
        provider_support_generations_completed : 64'd0;
    assign p94_publications = (ENABLE_P94_COVERSION != 0) ?
        provider_support_publications_accepted : 64'd0;
    assign p94_publish_rejects = (ENABLE_P94_COVERSION != 0) ?
        provider_support_publications_rejected : 64'd0;
    assign p94_active_support_switches = (ENABLE_P94_COVERSION != 0) ?
        provider_support_publications_accepted : 64'd0;
    assign p94_masks_emitted = (ENABLE_P94_COVERSION != 0) ?
        (provider_support_exact_masks + provider_support_fallback_masks) :
        64'd0;
    assign p94_exact_masks = (ENABLE_P94_COVERSION != 0) ?
        provider_support_exact_masks : 64'd0;
    assign p94_dense_fallback_masks = (ENABLE_P94_COVERSION != 0) ?
        provider_support_fallback_masks : 64'd0;
    assign p94_dropped_w2_commits = (ENABLE_P94_COVERSION != 0) ?
        provider_support_dropped_w2_commits : 64'd0;
    assign p94_poisoned_builds = (ENABLE_P94_COVERSION != 0) ?
        provider_support_poisoned_builds : 64'd0;
    assign busy = (state_q != M_IDLE) && (state_q != M_READY) &&
                  (state_q != M_FINISHED) && (state_q != M_FAULT);
    assign external_compute_quiescent =
        ((state_q == M_IDLE) || (state_q == M_READY) ||
         (state_q == M_FINISHED) || (state_q == M_FAULT)) &&
        (weight_state_q == W_IDLE) &&
        !external_stage_weight_valid && !external_stage_bias_valid &&
        !weight_activate_valid && !operator_start_valid &&
        !provider_busy && !provider_group_mask_valid &&
        !phase_temp_rsp_hold_valid_q &&
        result_identity_join_quiescent && external_resource_quiescent;
    // Unlike command-level quiescence, a lending checkpoint is legal while
    // the Conv command remains live.  The certificate covers every state in
    // which Conv can be parked before issuing shared-P24 work.  provider_busy
    // deliberately is not a common qualifier: the provider includes its
    // harmless configured_q residency in busy, so M_READY/M_WAIT_WEIGHT/E32
    // would otherwise never become returnable.  At those states the FSM has
    // not started a provider read; the generation write pipeline and all
    // outbound local issue tails below must still be empty.
    assign loan_stop_common =
        !weight_request_committed_q &&
        !((ENABLE_PAIRED_CONV_BORROW != 0) && weight_stage_begin_valid) &&
        !external_stage_weight_valid && !external_stage_bias_valid &&
        !weight_activate_valid && !operator_start_valid &&
        !provider_group_mask_valid &&
        !phase_temp_rsp_hold_valid_q &&
        result_identity_join_quiescent;
    assign loan_stop_idle =
        (state_q == M_IDLE) && (weight_state_q == W_IDLE) &&
        !provider_busy && provider_generation_write_idle;
    assign loan_stop_ready =
        ((state_q == M_READY) || (state_q == M_FINISHED)) &&
        (weight_state_q == W_IDLE) &&
        provider_generation_write_idle;
    assign loan_stop_boundary =
        ((state_q == M_TILE_RECONFIG) || (state_q == M_NEXT_CFG)) &&
        ((weight_state_q == W_IDLE) ||
         (loan_prefetch_enabled &&
          (weight_state_q == W_REQUEST) && !weight_request_committed_q)) &&
        !provider_busy && provider_generation_write_idle;
    assign loan_stop_parked_request =
        ((state_q == M_WAIT_WEIGHT) ||
         (state_q == M_E32_TAIL_WAIT)) &&
        (weight_state_q == W_REQUEST) &&
        provider_generation_write_idle;
    assign external_compute_checkpoint = (ENABLE_PAIRED_CONV_BORROW != 0) ?
        (external_compute_pause && !pair_active_q && !pair_stage_external_q &&
         !external_stage_active && !external_copy_active &&
         !external_operator_busy && !external_result_valid) :
        external_compute_pause &&
        loan_stop_common &&
        (loan_stop_idle || loan_stop_ready || loan_stop_boundary ||
         loan_stop_parked_request);
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (external_compute_quiescent && weight_stage_begin_valid)
            $fatal(1, "CONV_EXT_QUIESCENT_STAGE_BEGIN_INVARIANT");
        if ((ENABLE_PAIRED_CONV_BORROW == 0) &&
            external_compute_checkpoint && weight_stage_begin_valid)
            $fatal(1, "CONV_EXT_CHECKPOINT_STAGE_BEGIN_INVARIANT");
    end
    // synthesis translate_on
`endif

    // Demand is independent of the shared endpoint READY.  When Transformer
    // owns P24, stage_begin_ready is low by construction; using the public
    // request VALID would therefore hide the exact demand that must trigger a
    // loan.  Registering this certificate keeps Conv state/tail logic out of
    // the owner-control combinational cone.  The parked W_REQUEST is stable,
    // so the one-cycle observation delay cannot lose a pulse.
    assign loan_demand_now = (ENABLE_PAIRED_CONV_BORROW != 0) ?
        (busy && pair_eligible && !fault_q) :
        external_compute_interleave &&
        ((state_q == M_WAIT_WEIGHT) ||
         (state_q == M_E32_TAIL_WAIT)) &&
        (weight_state_q == W_REQUEST) &&
        !weight_request_committed_q &&
        provider_generation_write_idle &&
        !provider_group_mask_valid &&
        !phase_temp_rsp_hold_valid_q &&
        result_identity_join_quiescent && !fault_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_q)
            external_compute_loan_demand_q <= 1'b0;
        else
            external_compute_loan_demand_q <= loan_demand_now;
    end
    assign external_compute_loan_demand =
        external_compute_loan_demand_q &&
        (external_compute_interleave || (ENABLE_PAIRED_CONV_BORROW != 0)) &&
        !fault_q;
    // Export only the registered sticky fault state across the shared-compute
    // ownership boundary.  Every local source below is sampled into fault_q
    // on the same edge that moves this core to M_FAULT.  A transaction already
    // handshaken on that detection edge is only a bounded abort tail: it can
    // never commit inference completion and is discarded by fault-qualified
    // clear.  Feeding the raw diagnostic OR into the fabric's READY
    // suppression created a long combinational feedback path from result
    // post-processing through the shared fabric and back into the activation
    // provider.  The fabric retains its immediate blocking semantics once the
    // registered endpoint indication is visible.
    assign external_endpoint_fault = fault_q;
    // Keep the public completion pulse behind the registered temporary-
    // response diagnostic.  If a malformed terminal response is sampled on
    // the edge that would otherwise raise done_q, the two registers update
    // together and the bad command never exposes done.
    assign done = done_q && !phase_temp_response_tag_fault_q &&
                  !phase_identity_address_fault_q &&
                  !identity_tile_bridge_fault_q && !fault_q;
    // The provider diagnostic is sticky and already terminates at the local
    // provider_fault_cut_q register used by the state machine below.  Reusing
    // that cut here prevents the raw provider/exact-support cone from feeding
    // the global READY/CE network; the bounded one-cycle abort tail cannot
    // publish done or a committed result and is discarded by clear.
    assign fault = fault_q || provider_fault_cut_q || weight_buffer_fault ||
                   operator_fault || frame_fault_i || identity_store_fault ||
                   result_identity_join_fault || identity_tile_bridge_fault_q ||
                   phase_identity_response_tag_fault_q ||
                   phase_identity_address_fault_q ||
                   phase_temp_response_tag_fault_q ||
                   external_output_base_overflow;
    always_comb begin
        unique case (state_q)
            M_IDLE:                  core_state = 5'd0;
            M_PREP_CFG:              core_state = 5'd1;
            M_PRELOAD:               core_state = 5'd2;
            M_READY:                 core_state = 5'd3;
            M_IDENTITY_BEGIN:        core_state = 5'd4;
            M_FRAME_BEGIN:           core_state = 5'd5;
            M_WAIT_WEIGHT:           core_state = 5'd6;
            M_WEIGHT_COPY:           core_state = 5'd7;
            M_OPERATOR_START:        core_state = 5'd8;
            M_OPERATOR_RUN:          core_state = 5'd9;
            M_TILE_RECONFIG:         core_state = 5'd10;
            M_NEXT_CFG:              core_state = 5'd11;
            M_PROMOTE:               core_state = 5'd12;
            M_FINISHED:              core_state = 5'd13;
            M_FRAME_DRAIN:           core_state = 5'd14;
            M_E32_TAIL_WAIT:         core_state = 5'd15;
            M_E32_TAIL_COPY:         core_state = 5'd16;
            M_E32_TAIL_DRAIN:        core_state = 5'd17;
            M_SUPPORT_SEAL:          core_state = 5'd18;
            M_SUPPORT_PUBLISH:       core_state = 5'd19;
            M_BUILD_CONFIRM_PRELOAD: core_state = 5'd20;
            M_BUILD_CONFIRM_G4:      core_state = 5'd21;
            M_BUILD_CONFIRM_PROMOTE: core_state = 5'd22;
            M_PAIR_WEIGHT_WAIT:      core_state = 5'd23;
            M_PAIR_WEIGHT_COPY:      core_state = 5'd24;
            default:                 core_state = 5'd31;
        endcase
    end
    assign desc_wr_ready = (state_q == M_IDLE);
    assign input_prepare_ready = (state_q == M_IDLE) &&
                                 !external_compute_pause && !fault &&
                                 !identity_preload_open_q &&
                                 !identity_preload_begin_valid &&
                                 !desc_wr_valid &&
                                 descriptor_validation_idle;
    assign start_ready = (state_q == M_READY) &&
                         !external_compute_pause && prepared_q &&
                         descriptor_validation_idle && !fault;

    wire provider_load_fire = provider_load_valid && provider_load_ready;
    assign preload_records_after_fire =
        {1'b0, preload_records_q} +
        {{RECORD_COUNT_W{1'b0}}, provider_load_account_q};
    wire frame_read_req_fire = frame_read_req_valid_i &&
                               frame_read_req_ready_i;
    wire promote_retire_fire = (state_q == M_PROMOTE) &&
                               frame_read_rsp_valid_i &&
                               provider_load_ready;
    wire result_fire = result_valid && result_ready && frame_write_ready_i;
    wire activate_fire = weight_activate_valid && weight_activate_ready;
    wire operator_start_fire = operator_start_valid && operator_start_ready;
    always_ff @(posedge clk) if(operator_start_fire)
        last_batch_index_q <= expected_tile_result_batches - 64'd1;
`ifdef V5_SIM_ASSERTS
    always @(posedge clk) if(rst_n && !clear && state_q==M_OPERATOR_RUN)begin
        if(last_batch_index_q+64'd1 !== expected_tile_result_batches)
            $fatal(1,"CONV_LAST_BATCH_DESCRIPTOR_DRIFT");
        if((tile_result_batches_q==last_batch_index_q) !==
           (tile_result_batches_q+64'd1==expected_tile_result_batches))
            $fatal(1,"CONV_LAST_BATCH_COMPARISON_MISMATCH");
    end
`endif
    wire provider_group_mask_start_event =
        provider_group_mask_enable && operator_start_fire;
    wire provider_cfg_fire = provider_cfg_valid && provider_cfg_ready;

    // The replay operator cannot issue a sparse activation request before its
    // first mask is loaded, so delaying only this accepted-event pulse keeps
    // ordering exact while removing the same-cycle provider READY feedback.
    always_ff @(posedge clk) begin
        if (!rst_n || clear)
            provider_group_mask_start_q <= 1'b0;
        else
            provider_group_mask_start_q <=
                provider_group_mask_start_event;
    end
    always_ff @(posedge clk) begin
        if (!rst_n || clear)
            provider_load_account_q <= 1'b0;
        else
            provider_load_account_q <=
                (state_q == M_PRELOAD) && provider_load_fire;
    end
    assign provider_support_payload_seal_valid =
        (ENABLE_P94_COVERSION != 0) && p94_support_session_q &&
        (state_q == M_SUPPORT_SEAL) && !p94_payload_seal_sent_q &&
        provider_generation_write_idle && provider_support_sealed &&
        p94_support_count_match &&
        ((p94_build_context_q != P94_BUILD_G4) ||
         g4_transition_counts_match);
    assign provider_support_publish_valid =
        (ENABLE_P94_COVERSION != 0) && p94_support_session_q &&
        (state_q == M_SUPPORT_PUBLISH) && !p94_publish_sent_q &&
        provider_support_build_publishable &&
        provider_support_publish_ready;
    assign frame_begin_fire = frame_begin_valid_i && frame_begin_ready_i;
    wire identity_frame_begin_fire = identity_frame_begin_valid_i &&
                                     identity_frame_begin_ready_i;
    wire identity_external_begin_fire = identity_frame_begin_fire &&
                                        (state_q == M_IDLE);
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if ((state_q == M_IDLE) && !identity_preload_open_q &&
            identity_store_wr_valid)
            $fatal(1, "CONV_IDLE_UNOPENED_WR_VALID_DRIFT");
        if ((state_q == M_IDENTITY_BEGIN) && identity_store_wr_valid)
            $fatal(1, "CONV_IDENTITY_BEGIN_WR_VALID_DRIFT");
        if ((state_q == M_IDLE) && identity_preload_open_q &&
            ((identity_store_wr_cmd_idle_i && !identity_preload_wr_valid) !==
             identity_store_wr_idle))
            $fatal(1, "CONV_IDLE_PRELOAD_WR_IDLE_DRIFT");
        if ((state_q == M_OPERATOR_RUN) && identity_preload_open_q)
            $fatal(1, "CONV_RUN_PRELOAD_OPEN_DRIFT");
        if ((frame_external_read_window && frame_read_req_ready_i) !==
            output_read_req_ready)
            $fatal(1, "CONV_EXT_READ_REQ_READY_DRIFT");
        if (((state_q == M_OPERATOR_RUN) || (state_q == M_E32_TAIL_DRAIN) ||
             ((p94_build_context_q == P94_BUILD_G4) &&
              ((state_q == M_SUPPORT_SEAL) || (state_q == M_SUPPORT_PUBLISH)))) &&
            ((g4_next_base_q !== g4_next_base) ||
             (g4_direct_transition_q !== g4_direct_transition)))
            $fatal(1, "CONV_G4_FRAME_BEGIN_CACHE_DRIFT");
    end
    // synthesis translate_on
`endif
    wire identity_store_wr_fire =
        (identity_store_wr_valid && identity_store_wr_ready) ||
        (phase_temp_wr_valid && phase_temp_wr_ready);


    // Pre-sample slot 0 and (current_op_q + 1) outside the main control cone.
    always_ff @(posedge clk) begin
        next_op_logical_op_q <= logical_op_mem[current_op_q + 1'b1];
        next_op_input_h_q <= input_h_mem[current_op_q + 1'b1];
        next_op_input_w_q <= input_w_mem[current_op_q + 1'b1];
        next_op_stored_row_base_q <= stored_row_base_mem[current_op_q + 1'b1];
        next_op_stored_row_count_q <= stored_row_count_mem[current_op_q + 1'b1];
        next_op_input_records_q <= input_records_mem[current_op_q + 1'b1];
        next_op_output_row_base_q <= output_row_base_mem[current_op_q + 1'b1];
        next_op_output_h_q <= output_h_mem[current_op_q + 1'b1];
        next_op_output_row_end_q <= output_row_end_mem[current_op_q + 1'b1];
        next_op_output_w_q <= output_w_mem[current_op_q + 1'b1];
        next_op_generation_geometry_q <= generation_geometry_mem[current_op_q + 1'b1];
        next_op_positions_q <= positions_mem[current_op_q + 1'b1];
        next_op_input_channels_q <= input_channels_mem[current_op_q + 1'b1];
        next_op_g4_normal_input_span_q <= g4_normal_input_span_mem[current_op_q + 1'b1];
        next_op_g4_normal_output_span_q <= g4_normal_output_span_mem[current_op_q + 1'b1];
        next_op_g4_phase_input_span_q <= g4_phase_input_span_mem[current_op_q + 1'b1];
        next_op_g4_phase_output_span_q <= g4_phase_output_span_mem[current_op_q + 1'b1];
        next_op_g4_normal_fit_q <= g4_normal_fit_mem[current_op_q + 1'b1];
        next_op_g4_phase_fit_q <= g4_phase_fit_mem[current_op_q + 1'b1];
        next_op_group_count_q <= group_count_mem[current_op_q + 1'b1];
        next_op_kernel_size_q <= kernel_size_mem[current_op_q + 1'b1];
        next_op_stride_q <= stride_mem[current_op_q + 1'b1];
        next_op_padding_q <= padding_mem[current_op_q + 1'b1];
        next_op_depthwise_q <= depthwise_mem[current_op_q + 1'b1];
        next_op_output_channels_q <= output_channels_mem[current_op_q + 1'b1];
        next_op_output_records_q <= output_records_mem[current_op_q + 1'b1];
        next_op_output_shift_q <= output_shift_mem[current_op_q + 1'b1];
        next_op_residual_add_q <= residual_add_mem[current_op_q + 1'b1];
        next_op_save_identity_q <= save_identity_mem[current_op_q + 1'b1];
        if (!rst_n) begin
            op0_generation_geometry_q <= 1'b0;
        end else if (descriptor_v0_valid_q && (descriptor_v0_q.index == OP_W'(0))) begin
            op0_logical_op_q <= descriptor_v0_q.logical_op;
            op0_input_h_q <= descriptor_v0_q.input_h;
            op0_input_w_q <= descriptor_v0_q.input_w;
            op0_stored_row_base_q <= descriptor_v0_q.stored_row_base;
            op0_stored_row_count_q <= descriptor_v0_q.stored_row_count;
            op0_input_records_q <= descriptor_v0_q.input_records;
            op0_output_row_base_q <= descriptor_v0_q.output_row_base;
            op0_output_h_q <= descriptor_v0_q.output_h;
            op0_output_row_end_q <= descriptor_v0_q.output_row_base + descriptor_v0_q.output_h;
            op0_output_w_q <= descriptor_v0_q.output_w;
            op0_generation_geometry_q <= generation_geometry_profile_supported(descriptor_v0_q.output_w, CHANNEL_W'(descriptor_v0_q.output_channels));
            op0_positions_q <= descriptor_v0_q.positions;
            op0_input_channels_q <= descriptor_v0_q.input_channels;
            op0_group_count_q <= descriptor_v0_q.group_count;
            op0_kernel_size_q <= descriptor_v0_q.kernel_size;
            op0_stride_q <= descriptor_v0_q.stride;
            op0_padding_q <= descriptor_v0_q.padding;
            op0_depthwise_q <= descriptor_v0_q.depthwise;
            op0_output_channels_q <= descriptor_v0_q.output_channels;
            op0_output_records_q <= descriptor_v0_q.output_records;
            op0_output_shift_q <= descriptor_v0_q.output_shift;
            op0_residual_add_q <= descriptor_v0_q.residual_add;
            op0_save_identity_q <= descriptor_v0_q.save_identity;
        end
        if (descriptor_v1_valid_q && (descriptor_v1_raw_q.index == OP_W'(0))) begin
            op0_g4_normal_input_span_q <= descriptor_v1_normal_input_span_q;
            op0_g4_normal_output_span_q <= descriptor_v1_normal_output_span_q;
            op0_g4_phase_input_span_q <= descriptor_v1_phase_input_span_q;
            op0_g4_phase_output_span_q <= descriptor_v1_phase_output_span_q;
            op0_g4_normal_fit_q <= (descriptor_v1_normal_input_span_q != 0) &&
                (descriptor_v1_normal_output_span_q != 0) &&
                (descriptor_combined_normal_span <= PROVIDER_BANK_DEPTH);
            op0_g4_phase_fit_q <= (descriptor_v1_phase_input_span_q != 0) &&
                (descriptor_v1_phase_output_span_q != 0) &&
                (descriptor_v1_phase_input_span_q <= 632) &&
                (descriptor_v1_phase_output_span_q <= 632);
        end
        if (descriptor_v0_valid_q && (descriptor_v0_q.index == OP_W'(2))) begin
            op2_output_row_base_q <= descriptor_v0_q.output_row_base;
            op2_positions_q <= descriptor_v0_q.positions;
        end
    end
    task automatic shadow_load_op0();
        begin
            cur_logical_op_q <= op0_logical_op_q;
            cur_input_h_q <= op0_input_h_q;
            cur_input_w_q <= op0_input_w_q;
            cur_stored_row_base_q <= op0_stored_row_base_q;
            cur_stored_row_count_q <= op0_stored_row_count_q;
            cur_input_records_q <= op0_input_records_q;
            cur_output_row_base_q <= op0_output_row_base_q;
            cur_output_h_q <= op0_output_h_q;
            cur_output_row_end_q <= op0_output_row_end_q;
            cur_output_w_q <= op0_output_w_q;
            cur_generation_geometry_q <= op0_generation_geometry_q;
            cur_positions_q <= op0_positions_q;
            cur_input_channels_q <= op0_input_channels_q;
            cur_group_count_q <= op0_group_count_q;
            cur_kernel_size_q <= op0_kernel_size_q;
            cur_stride_q <= op0_stride_q;
            cur_padding_q <= op0_padding_q;
            cur_depthwise_q <= op0_depthwise_q;
            cur_output_channels_q <= op0_output_channels_q;
            cur_output_records_q <= op0_output_records_q;
            cur_output_shift_q <= op0_output_shift_q;
            cur_residual_add_q <= op0_residual_add_q;
            cur_save_identity_q <= op0_save_identity_q;
        end
    endtask
    task automatic shadow_load_next_op();
        begin
            cur_logical_op_q <= next_op_logical_op_q;
            cur_input_h_q <= next_op_input_h_q;
            cur_input_w_q <= next_op_input_w_q;
            cur_stored_row_base_q <= next_op_stored_row_base_q;
            cur_stored_row_count_q <= next_op_stored_row_count_q;
            cur_input_records_q <= next_op_input_records_q;
            cur_output_row_base_q <= next_op_output_row_base_q;
            cur_output_h_q <= next_op_output_h_q;
            cur_output_row_end_q <= next_op_output_row_end_q;
            cur_output_w_q <= next_op_output_w_q;
            cur_generation_geometry_q <= next_op_generation_geometry_q;
            cur_positions_q <= next_op_positions_q;
            cur_input_channels_q <= next_op_input_channels_q;
            cur_group_count_q <= next_op_group_count_q;
            cur_kernel_size_q <= next_op_kernel_size_q;
            cur_stride_q <= next_op_stride_q;
            cur_padding_q <= next_op_padding_q;
            cur_depthwise_q <= next_op_depthwise_q;
            cur_output_channels_q <= next_op_output_channels_q;
            cur_output_records_q <= next_op_output_records_q;
            cur_output_shift_q <= next_op_output_shift_q;
            cur_residual_add_q <= next_op_residual_add_q;
            cur_save_identity_q <= next_op_save_identity_q;
        end
    endtask

    // Dedicated fault-isolated shadow register bank update (no runtime_fault_any in CE).
    wire shadow_reload_op0_en =
        ((state_q == M_IDLE) && input_prepare_valid && input_prepare_ready) ||
        ((state_q == M_READY) && start_valid && start_ready);
    wire shadow_advance_op_run_en =
        (state_q == M_OPERATOR_RUN) &&
        operator_postprocess_fire &&
        (tile_result_batches_q == last_batch_index_q) &&
        (operator_done_seen_q || operator_done) &&
        !op05_p24p8_active_q &&
        !(current_tile_q + (pair_active_q ? 5'd2 : 5'd1) < current_tile_count) &&
        cur_has_next_op_q &&
        cur_descriptor_pair_ok_q &&
        !(g4_direct_transition_q && (ENABLE_P94_COVERSION != 0) &&
          p94_support_session_q && !p94_build_failed_q);
    wire shadow_advance_e32_en =
        (state_q == M_E32_TAIL_DRAIN) &&
        op05_tail_drain_fire &&
        (op05_tail_drain_position_q == POS_W'(3135)) &&
        cur_has_next_op_q &&
        cur_descriptor_pair_ok_q &&
        !(g4_direct_transition_q && (ENABLE_P94_COVERSION != 0) &&
          p94_support_session_q && !p94_build_failed_q);
    wire shadow_advance_seal_en =
        (state_q == M_SUPPORT_SEAL) &&
        (p94_build_failed_q || !p94_support_session_q) &&
        (p94_build_context_q == P94_BUILD_G4);
    wire shadow_advance_publish_en =
        (state_q == M_SUPPORT_PUBLISH) &&
        ((p94_build_failed_q || !p94_support_session_q) ||
         provider_support_publish_accepted_barrier) &&
        (p94_build_context_q == P94_BUILD_G4);
    wire shadow_advance_next_op_en =
        shadow_advance_op_run_en || shadow_advance_e32_en ||
        shadow_advance_seal_en || shadow_advance_publish_en;

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            shadow_load_op0();
        end else begin
            if (descriptor_v0_valid_q && (descriptor_v0_q.index == current_op_q)) begin
                cur_logical_op_q <= descriptor_v0_q.logical_op;
                cur_input_h_q <= descriptor_v0_q.input_h;
                cur_input_w_q <= descriptor_v0_q.input_w;
                cur_stored_row_base_q <= descriptor_v0_q.stored_row_base;
                cur_stored_row_count_q <= descriptor_v0_q.stored_row_count;
                cur_input_records_q <= descriptor_v0_q.input_records;
                cur_output_row_base_q <= descriptor_v0_q.output_row_base;
                cur_output_h_q <= descriptor_v0_q.output_h;
                cur_output_row_end_q <= descriptor_v0_q.output_row_base + descriptor_v0_q.output_h;
                cur_output_w_q <= descriptor_v0_q.output_w;
                cur_generation_geometry_q <= generation_geometry_profile_supported(
                    descriptor_v0_q.output_w, CHANNEL_W'(descriptor_v0_q.output_channels));
                cur_positions_q <= descriptor_v0_q.positions;
                cur_input_channels_q <= descriptor_v0_q.input_channels;
                cur_group_count_q <= descriptor_v0_q.group_count;
                cur_kernel_size_q <= descriptor_v0_q.kernel_size;
                cur_stride_q <= descriptor_v0_q.stride;
                cur_padding_q <= descriptor_v0_q.padding;
                cur_depthwise_q <= descriptor_v0_q.depthwise;
                cur_output_channels_q <= descriptor_v0_q.output_channels;
                cur_output_records_q <= descriptor_v0_q.output_records;
                cur_output_shift_q <= descriptor_v0_q.output_shift;
                cur_residual_add_q <= descriptor_v0_q.residual_add;
                cur_save_identity_q <= descriptor_v0_q.save_identity;
            end
            if (shadow_reload_op0_en) begin
                shadow_load_op0();
            end else if (shadow_advance_next_op_en) begin
                shadow_load_next_op();
            end
        end
    end

    // Factor cur_g4_*_q into a 6-input single-LUT6 D-mux so the late
    // shadow_advance_next_op_en arrives through exactly 1 LUT level, while
    // G4 span/fit arithmetic completes in V1 from registered V0 spans.
    wire desc_v1_hits_cur_op_c =
        descriptor_v1_valid_q && (descriptor_v1_raw_q.index == current_op_q);
    wire desc_v1_g4_normal_fit_c = (descriptor_v1_normal_input_span_q != 0) &&
        (descriptor_v1_normal_output_span_q != 0) &&
        (descriptor_combined_normal_span <= PROVIDER_BANK_DEPTH);
    wire desc_v1_g4_phase_fit_c = (descriptor_v1_phase_input_span_q != 0) &&
        (descriptor_v1_phase_output_span_q != 0) &&
        (descriptor_v1_phase_input_span_q <= 632) &&
        (descriptor_v1_phase_output_span_q <= 632);
    wire [PROVIDER_BANK_ADDR_W:0] non_adv_g4_normal_in_c = shadow_reload_op0_en ?
        op0_g4_normal_input_span_q :
        (desc_v1_hits_cur_op_c ? descriptor_v1_normal_input_span_q : cur_g4_normal_input_span_q);
    wire [PROVIDER_BANK_ADDR_W:0] non_adv_g4_normal_out_c = shadow_reload_op0_en ?
        op0_g4_normal_output_span_q :
        (desc_v1_hits_cur_op_c ? descriptor_v1_normal_output_span_q : cur_g4_normal_output_span_q);
    wire [PROVIDER_BANK_ADDR_W:0] non_adv_g4_phase_in_c = shadow_reload_op0_en ?
        op0_g4_phase_input_span_q :
        (desc_v1_hits_cur_op_c ? descriptor_v1_phase_input_span_q : cur_g4_phase_input_span_q);
    wire [PROVIDER_BANK_ADDR_W:0] non_adv_g4_phase_out_c = shadow_reload_op0_en ?
        op0_g4_phase_output_span_q :
        (desc_v1_hits_cur_op_c ? descriptor_v1_phase_output_span_q : cur_g4_phase_output_span_q);
    wire non_adv_g4_normal_fit_c = shadow_reload_op0_en ?
        op0_g4_normal_fit_q :
        (desc_v1_hits_cur_op_c ? desc_v1_g4_normal_fit_c : cur_g4_normal_fit_q);
    wire non_adv_g4_phase_fit_c = shadow_reload_op0_en ?
        op0_g4_phase_fit_q :
        (desc_v1_hits_cur_op_c ? desc_v1_g4_phase_fit_c : cur_g4_phase_fit_q);
    always_ff @(posedge clk) begin
        cur_g4_normal_input_span_q <= (!rst_n || clear) ? op0_g4_normal_input_span_q :
            ((shadow_advance_next_op_en && !shadow_reload_op0_en) ?
             next_op_g4_normal_input_span_q : non_adv_g4_normal_in_c);
        cur_g4_normal_output_span_q <= (!rst_n || clear) ? op0_g4_normal_output_span_q :
            ((shadow_advance_next_op_en && !shadow_reload_op0_en) ?
             next_op_g4_normal_output_span_q : non_adv_g4_normal_out_c);
        cur_g4_phase_input_span_q <= (!rst_n || clear) ? op0_g4_phase_input_span_q :
            ((shadow_advance_next_op_en && !shadow_reload_op0_en) ?
             next_op_g4_phase_input_span_q : non_adv_g4_phase_in_c);
        cur_g4_phase_output_span_q <= (!rst_n || clear) ? op0_g4_phase_output_span_q :
            ((shadow_advance_next_op_en && !shadow_reload_op0_en) ?
             next_op_g4_phase_output_span_q : non_adv_g4_phase_out_c);
        cur_g4_normal_fit_q <= (!rst_n || clear) ? op0_g4_normal_fit_q :
            ((shadow_advance_next_op_en && !shadow_reload_op0_en) ?
             next_op_g4_normal_fit_q : non_adv_g4_normal_fit_c);
        cur_g4_phase_fit_q <= (!rst_n || clear) ? op0_g4_phase_fit_q :
            ((shadow_advance_next_op_en && !shadow_reload_op0_en) ?
             next_op_g4_phase_fit_q : non_adv_g4_phase_fit_c);
    end

    always_ff @(posedge clk) begin
        done_q <= 1'b0;
        input_prepare_done <= 1'b0;
        identity_preload_begin_done <= 1'b0;

        if (!rst_n || clear) begin
            state_q <= M_IDLE;
            weight_state_q <= W_IDLE;
            weight_request_committed_q <= 1'b0;
            prepared_q <= 1'b0;
            fault_q <= 1'b0;
            provider_fault_cut_q <= 1'b0;
            op_count_q <= '0;
            current_op_q <= '0;
            cur_op_plus1_q <= '0;
            cur_has_next_op_q <= 1'b0;
            cur_descriptor_pair_ok_q <= 1'b0;
            current_tile_q <= '0;
            prefetch_tile_q <= '0;
            prefetch_next_op_q <= 1'b0;
            current_output_shift_q <= '0;
            current_residual_add_q <= 1'b0;
            current_save_identity_q <= 1'b0;
            phase_stem_identity_offset_q <= '0;
            phase_global_stem_offset_q <= '0;
            phase_temp_identity_offset_q <= '0;
            phase_stem_position_limit_q <= '0;
            phase_temp_position_limit_q <= '0;
            phase_current_position_limit_q <= '0;
            phase_temp_base_valid_q <= 1'b0;
            phase_identity_response_tag_fault_q <= 1'b0;
            phase_identity_address_fault_q <= 1'b0;
            identity_tile_bridge_fault_q <= 1'b0;
            phase_temp_response_tag_fault_q <= 1'b0;
            phase_temp_rsp_hold_valid_q <= 1'b0;
            phase_temp_rsp_hold_position_q <= '0;
            phase_temp_rsp_hold_q6_q <= '0;
            phase_temp_rsp_hold_bad_q <= 1'b0;
            preload_records_q <= '0;
            tile_result_batches_q <= '0;
            operator_done_seen_q <= 1'b0;
            pair_active_q <= 1'b0;
            pair_stage_external_q <= 1'b0;
            pair_g4_tail_q <= 1'b0;
            op05_p24p8_active_q <= 1'b0;
            identity_preload_open_q <= 1'b0;
            identity_preloaded_q <= 1'b0;
            promote_issue_q <= '0;
            promote_retire_q <= '0;
            promote_row_q <= '0;
            promote_column_q <= '0;
            promote_tile_q <= '0;
            g4_write_row_q <= '0;
            g4_write_column_q <= '0;
            g4_expected_position_q <= '0;
                g4_quad_phase_q <= 2'd0;
            g4_expected_output_base_q <= '0;
            g4_expected_records_q <= '0;
            g4_write_records_q <= '0;
            g4_commit_records_q <= '0;
            g4_write_count_match_q <= 1'b1;
            g4_commit_count_match_q <= 1'b1;
            g4_resident_base_q <= '0;
            g4_versioned_input_q <= 1'b0;
            g4_previous_transition_direct_q <= 1'b0;
            g4_next_base_q <= '0;
            g4_direct_transition_q <= 1'b0;
            p94_build_context_q <= P94_BUILD_NONE;
            p94_support_session_q <= (ENABLE_P94_COVERSION != 0);
            p94_build_failed_q <= 1'b0;
            p94_build_accepted_q <= 1'b0;
            p94_payload_seal_sent_q <= 1'b0;
            p94_publish_sent_q <= 1'b0;
            p94_build_accept_base_q <= '0;
            p94_drop_base_q <= '0;
            support_epoch_q <= '0;
            support_generation_q <= '0;
            support_slot_q <= 1'b0;
            support_sequence_q <= '0;
            p94_build_target_epoch_q <= '0;
            p94_build_target_generation_q <= '0;
            p94_build_target_slot_q <= 1'b0;
            p94_build_target_sequence_q <= '0;
            p94_builds_started <= '0;
            p94_ordinary_generations <= '0;
            p94_g4_generations <= '0;
            p94_ordinary_w2_payload_commits <= '0;
            p94_g4_w2_payload_commits <= '0;
            p94_active_payload_switches <= '0;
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
            p94_atomic_publish_check_q <= 1'b0;
            p94_atomic_expected_epoch_q <= '0;
            p94_atomic_expected_generation_q <= '0;
            p94_atomic_expected_slot_q <= 1'b0;
            p94_atomic_expected_sequence_q <= '0;
            p94_transaction_skip_enable_q <= 1'b0;
            p94_transaction_tag_exact_q <= 1'b0;
            p94_transaction_epoch_q <= '0;
            p94_transaction_generation_q <= '0;
            p94_transaction_slot_q <= 1'b0;
            p94_transaction_sequence_q <= '0;
            p94_transaction_g4_versioned_input_q <= 1'b0;
            total_cycles <= '0;
            completed_ops <= '0;
            completed_tiles <= '0;
            result_batches <= '0;
            local_replay_groups <= '0;
            local_promote_records <= '0;
            weight_compute_overlap_cycles <= '0;
            identity_write_batches <= '0;
        end else begin
            // READY may stall after the request has become externally
            // visible.  Preserve VALID until the atomic request/stage-begin
            // handshake completes; otherwise a loan recall could retract a
            // live transaction.  A request not yet exposed is suppressed as
            // soon as pause is sampled, avoiding a new tile on an expired
            // Attention window without adding a cycle to the normal path.
            if (weight_state_q != W_REQUEST)
                weight_request_committed_q <= 1'b0;
            else if (weight_tile_request_valid && weight_tile_request_ready)
                weight_request_committed_q <= 1'b0;
            else if (weight_tile_request_valid)
                weight_request_committed_q <= 1'b1;

            provider_fault_cut_q <= provider_fault;
            if (phase_temp_rsp_hold_ready) begin
                phase_temp_rsp_hold_valid_q <= phase_temp_rsp_accept;
                if (phase_temp_rsp_accept) begin
                    phase_temp_rsp_hold_position_q <=
                        phase_temp_logical_rsp_position;
                    phase_temp_rsp_hold_q6_q <= phase_temp_rd_rsp_q6;
                    phase_temp_rsp_hold_bad_q <=
                        phase_temp_response_tag_fault;
                end
            end
            // The raw-tag comparison includes a distributed FIFO read and two
            // position add/compare chains.  Terminate that diagnostic cone at
            // a local register before it enters the global state/fault mux.
            // A mismatch remains visible as a fault one clock later; no valid
            // response can be silently accepted because the registered fault
            // output blocks the core before the following state transition.
            phase_identity_response_tag_fault_q <=
                phase_identity_response_tag_fault;
            phase_identity_address_fault_q <=
                phase_identity_address_fault;
            identity_tile_bridge_fault_q <=
                identity_tile_bridge_fault_q || identity_tile_bridge_fault;
            // Temporary-residual response range checking crosses the shared
            // provider and phase-position rebasing logic.  Register only the
            // diagnostic before it enters the global state/fault controls;
            // malformed metadata is poisoned locally at the join boundary.
            phase_temp_response_tag_fault_q <= phase_temp_rsp_accept &&
                phase_temp_response_tag_fault;
            // Commit descriptor payload from the local V0 register.  This
            // isolates every distributed descriptor RAM address/data input
            // from the high-fanout loader handshake without changing the
            // externally accepted descriptor order.
            if (descriptor_v1_valid_q) begin
                g4_normal_input_span_mem[descriptor_v1_raw_q.index] <=
                    descriptor_v1_normal_input_span_q;
                g4_normal_output_span_mem[descriptor_v1_raw_q.index] <=
                    descriptor_v1_normal_output_span_q;
                g4_phase_input_span_mem[descriptor_v1_raw_q.index] <=
                    descriptor_v1_phase_input_span_q;
                g4_phase_output_span_mem[descriptor_v1_raw_q.index] <=
                    descriptor_v1_phase_output_span_q;
                g4_normal_fit_mem[descriptor_v1_raw_q.index] <=
                    desc_v1_g4_normal_fit_c;
                g4_phase_fit_mem[descriptor_v1_raw_q.index] <=
                    desc_v1_g4_phase_fit_c;
            end
            if (descriptor_v0_valid_q) begin
                logical_op_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.logical_op;
                input_h_mem[descriptor_v0_q.index] <= descriptor_v0_q.input_h;
                input_w_mem[descriptor_v0_q.index] <= descriptor_v0_q.input_w;
                stored_row_base_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.stored_row_base;
                stored_row_count_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.stored_row_count;
                input_records_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.input_records;
                output_row_base_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_row_base;
                output_h_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_h;
                output_row_end_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_row_base + descriptor_v0_q.output_h;
                // GEN_GEOMETRY_METADATA_COMMIT_BEGIN
                generation_geometry_mem[descriptor_v0_q.index] <=
                    generation_geometry_profile_supported(
                        descriptor_v0_q.output_w,
                        CHANNEL_W'(descriptor_v0_q.output_channels));
                // GEN_GEOMETRY_METADATA_COMMIT_END
                output_w_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_w;
                positions_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.positions;
                input_channels_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.input_channels;
                group_count_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.group_count;
                kernel_size_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.kernel_size;
                stride_mem[descriptor_v0_q.index] <= descriptor_v0_q.stride;
                padding_mem[descriptor_v0_q.index] <= descriptor_v0_q.padding;
                depthwise_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.depthwise;
                output_channels_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_channels;
                output_records_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_records;
                output_shift_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.output_shift;
                residual_add_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.residual_add;
                save_identity_mem[descriptor_v0_q.index] <=
                    descriptor_v0_q.save_identity;
            end

            if (p94_build_handshake) begin
                p94_build_accepted_q <= 1'b0;
                p94_build_target_epoch_q <= p94_build_target_epoch_i;
                p94_build_target_generation_q <=
                    p94_build_target_generation_i;
                p94_build_target_slot_q <= p94_build_target_slot_i;
                p94_build_target_sequence_q <= p94_build_target_sequence_i;
                p94_build_accept_base_q <=
                    provider_support_payload_commits_accepted;
                p94_drop_base_q <= provider_support_dropped_w2_commits;
                p94_payload_seal_sent_q <= 1'b0;
                p94_publish_sent_q <= 1'b0;
                p94_build_failed_q <= 1'b0;
                p94_builds_started <= p94_builds_started + 1'b1;
                if (p94_build_start_g4) begin
                    p94_build_context_q <= P94_BUILD_G4;
                    p94_g4_generations <= p94_g4_generations + 1'b1;
                end else begin
                    p94_build_context_q <= p94_build_start_preload ?
                        P94_BUILD_PRELOAD : P94_BUILD_PROMOTE;
                    p94_ordinary_generations <=
                        p94_ordinary_generations + 1'b1;
                end
            end
            if (provider_support_build_cfg_accepted)
                p94_build_accepted_q <= 1'b1;
            if (provider_support_build_cfg_rejected)
                p94_build_accepted_q <= 1'b0;
            if (provider_support_ordinary_w2_commit)
                p94_ordinary_w2_payload_commits <=
                    p94_ordinary_w2_payload_commits + 1'b1;
            if (provider_support_g4_w2_commit)
                p94_g4_w2_payload_commits <=
                    p94_g4_w2_payload_commits + 1'b1;
            if (provider_support_payload_seal_valid)
                p94_payload_seal_sent_q <= 1'b1;
            if (provider_support_publish_accepted_barrier)
                p94_publish_sent_q <= 1'b1;
            p94_atomic_publish_check_q <=
                provider_support_publish_accepted_barrier;
            if (provider_support_publish_accepted_barrier) begin
                p94_atomic_expected_epoch_q <=
                    p94_build_target_epoch_q;
                p94_atomic_expected_generation_q <=
                    p94_build_target_generation_q;
                p94_atomic_expected_slot_q <= p94_build_target_slot_q;
                p94_atomic_expected_sequence_q <=
                    p94_build_target_sequence_q;
            end
            if (p94_support_failure) begin
                p94_support_session_q <= 1'b0;
                p94_build_failed_q <= 1'b1;
                p94_session_disable_events <=
                    p94_session_disable_events + 1'b1;
            end
            if ((ENABLE_P94_COVERSION != 0) && operator_start_fire &&
                (ENABLE_ANY_EXACT_GROUP_SKIP != 0)) begin
                if (!p94_exact_skip_profile_eligible)
                    p94_policy_ineligible_starts <=
                        p94_policy_ineligible_starts + 1'b1;
                else if (!provider_support_cfg_active_match)
                    p94_policy_dense_bypasses <=
                        p94_policy_dense_bypasses + 1'b1;
            end
            if (operator_start_fire) begin
                p94_transaction_skip_enable_q <=
                    provider_group_mask_enable;
                p94_transaction_tag_exact_q <=
                    provider_support_cfg_active_match;
                p94_transaction_epoch_q <= support_epoch_q;
                p94_transaction_generation_q <= support_generation_q;
                p94_transaction_slot_q <= support_slot_q;
                p94_transaction_sequence_q <= support_sequence_q;
                p94_transaction_g4_versioned_input_q <=
                    g4_versioned_input_q;
            end
            if (operator_done)
                p94_transaction_skip_enable_q <= 1'b0;
            if ((ENABLE_P94_COVERSION != 0) && p94_mask_fire) begin
                if (provider_support_group_mask_exact) begin
                    if (p94_transaction_skip_enable_q &&
                        p94_transaction_tag_exact_q &&
                        p94_transaction_active_tag_match) begin
                        p94_exact_tag_match_masks <=
                            p94_exact_tag_match_masks + 1'b1;
                        p94_exact_skips_tag_exact <=
                            p94_exact_skips_tag_exact +
                            p94_mask_skipped_groups;
                        if (p94_transaction_g4_versioned_input_q) begin
                            p94_recovered_skips <= p94_recovered_skips +
                                p94_mask_skipped_groups;
                            p94_recovered_skips_tag_exact <=
                                p94_recovered_skips_tag_exact +
                                p94_mask_skipped_groups;
                        end
                    end else begin
                        p94_tag_mismatch_exact_masks <=
                            p94_tag_mismatch_exact_masks + 1'b1;
                        p94_query_before_publish_faults <=
                            p94_query_before_publish_faults + 1'b1;
                    end
                end else begin
                    // Dense fallback is a valid fail-open response, not an
                    // exact/tag fault and never a recovered skip.
                    p94_fallback_skips <= p94_fallback_skips +
                        p94_mask_skipped_groups;
                end
            end
            if (p94_atomic_publish_check_q &&
                !p94_atomic_post_commit_match)
                p94_atomic_publish_mismatches <=
                    p94_atomic_publish_mismatches + 1'b1;

            if (state_q != M_IDLE && state_q != M_READY &&
                state_q != M_FINISHED && state_q != M_FAULT)
                total_cycles <= total_cycles + 64'd1;
            if ((state_q == M_OPERATOR_RUN) &&
                ((weight_state_q == W_REQUEST) ||
                 (weight_state_q == W_STREAM)))
                weight_compute_overlap_cycles <=
                    weight_compute_overlap_cycles + 64'd1;

            if (weight_state_q == W_REQUEST &&
                weight_stage_begin_valid) begin
                weight_state_q <= W_STREAM;
            end else if (weight_state_q == W_STREAM && weight_stage_done) begin
                weight_state_q <= W_READY;
            end
            if (activate_fire) begin
                weight_state_q <= W_IDLE;
                prefetch_next_op_q <= 1'b0;
            end

            if (operator_done)
                operator_done_seen_q <= 1'b1;
            if (operator_postprocess_fire) begin
                tile_result_batches_q <= tile_result_batches_q + 64'd1;
            end
            if (result_fire) begin
                result_batches <= result_batches + 64'd1;
            end
            if (provider_generation_write_commit) begin
                g4_commit_records_q <= g4_commit_records_q + 1'b1;
                g4_commit_count_match_q <=
                    (RECORD_COUNT_W'(g4_commit_records_q + 1'b1) ==
                     g4_expected_records_q);
            end
            if (provider_generation_write_fire) begin
                g4_write_records_q <= g4_write_records_q + 1'b1;
                g4_write_count_match_q <=
                    (RECORD_COUNT_W'(g4_write_records_q + 1'b1) ==
                     g4_expected_records_q);
                if (pair_active_q && !pair_g4_tail_q) begin
                    pair_g4_tail_q <= 1'b1;
                    g4_expected_output_base_q <= g4_expected_output_base_q + OUTPUT_W'(24);
                end else begin
                if (pair_active_q) pair_g4_tail_q <= 1'b0;
                if (g4_expected_position_q + 1'b1 <
                    cur_positions_q) begin
                    if (pair_active_q) g4_expected_output_base_q <= g4_expected_output_base_q - OUTPUT_W'(24);
                    if(current_winograd_2d) begin
                        g4_quad_phase_q<=g4_quad_phase_q+1'b1;
                        case(g4_quad_phase_q)
                            0,2:begin g4_expected_position_q<=g4_expected_position_q+1'b1;
                                      g4_write_column_q<=g4_write_column_q+1'b1;end
                            1:begin g4_expected_position_q<=g4_expected_position_q+POS_W'(cur_output_w_q)-1'b1;
                                    g4_write_column_q<=g4_write_column_q-1'b1;g4_write_row_q<=g4_write_row_q+1'b1;end
                            3:begin
                                if(g4_write_column_q==cur_output_w_q-1'b1) begin
                                    g4_expected_position_q<=g4_expected_position_q+1'b1;
                                    g4_write_column_q<=0;g4_write_row_q<=g4_write_row_q+1'b1;
                                end else begin
                                    g4_expected_position_q<=g4_expected_position_q-POS_W'(cur_output_w_q)+1'b1;
                                    g4_write_column_q<=g4_write_column_q+1'b1;g4_write_row_q<=g4_write_row_q-1'b1;
                                end
                            end
                        endcase
                    end else begin
                    g4_expected_position_q <=
                        g4_expected_position_q + 1'b1;
                    if (g4_write_column_q + 1'b1 <
                        cur_output_w_q) begin
                        g4_write_column_q <= g4_write_column_q + 1'b1;
                    end else begin
                        g4_write_column_q <= '0;
                        g4_write_row_q <= g4_write_row_q + 1'b1;
                    end
                    end
                end else begin
                    g4_expected_position_q <= '0;
                g4_quad_phase_q <= 2'd0;
                    g4_expected_output_base_q <=
                        g4_expected_output_base_q + OUTPUT_W'(24);
                    g4_write_row_q <= cur_output_row_base_q;
                    g4_write_column_q <= '0;
                end
                end // paired MAIN holds the cursor until TAIL commits
            end
            if (identity_store_wr_fire &&
                (state_q == M_OPERATOR_RUN) &&
                dispatch_save_identity_q)
                identity_write_batches <= identity_write_batches + 64'd1;

            if (provider_fault_cut_q || weight_buffer_fault || operator_fault ||
                frame_fault_i || identity_store_fault ||
                result_identity_join_fault || identity_tile_bridge_fault_q ||
                phase_identity_response_tag_fault_q ||
                phase_identity_address_fault_q ||
                 phase_temp_response_tag_fault_q ||
                 external_output_base_overflow ||
                 g4_write_protocol_fault) begin
                fault_q <= 1'b1;
                state_q <= M_FAULT;
            end else begin
                unique case (state_q)
                    M_IDLE: begin
                        prepared_q <= 1'b0;
                        if (identity_external_begin_fire) begin
                            identity_preload_open_q <= 1'b1;
                            identity_preloaded_q <= 1'b0;
                            identity_preload_begin_done <= 1'b1;
                        end
                        if (identity_preload_open_q &&
                            identity_preload_commit) begin
                            if (identity_store_frame_complete &&
                                identity_store_wr_cmd_idle_i &&
                                !identity_preload_wr_valid) begin
                                identity_preload_open_q <= 1'b0;
                                identity_preloaded_q <= 1'b1;
                            end else begin
                                fault_q <= 1'b1;
                                state_q <= M_FAULT;
                            end
                        end
                        if (input_prepare_valid && input_prepare_ready) begin
                            current_op_q <= '0;
                            current_tile_q <= '0;
                            prefetch_next_op_q <= 1'b0;
                            preload_records_q <= '0;
                            g4_resident_base_q <= '0;
                            g4_versioned_input_q <= 1'b0;
                            g4_previous_transition_direct_q <= 1'b0;
                            if (!current_descriptor_ok) begin
                                fault_q <= 1'b1;
                                state_q <= M_FAULT;
                            end else begin
                                state_q <= M_PREP_CFG;
                            end
                        end
                    end

                    M_PREP_CFG: begin
                        if (provider_cfg_fire) begin
                            current_output_shift_q <=
                                cur_output_shift_q;
                            current_residual_add_q <=
                                cur_residual_add_q;
                            current_save_identity_q <=
                                cur_save_identity_q;
                            current_frame_position_count_q <=
                                cur_positions_q;
                            current_frame_channel_count_q <= CHANNEL_W'(
                                cur_output_channels_q);
                            current_frame_record_count_q <=
                                cur_output_records_q;
                            current_promote_record_count_q <=
                                cur_input_records_q;
                            current_promote_channel_count_q <= CHANNEL_W'(
                                cur_input_channels_q);
                            current_promote_width_q <=
                                cur_input_w_q;
                            current_group_count_q <=
                                cur_group_count_q;
                            current_depthwise_q <=
                                cur_depthwise_q;
                            phase_stem_identity_offset_q <=
                                phase_rshr_active_i ?
                                phase_row_base112(
                                    cur_output_row_base_q) : '0;
                            phase_global_stem_offset_q <=
                                {1'b0, phase_morph_global_position_base} +
                                (phase_rshr_active_i ?
                                 phase_row_base112(cur_output_row_base_q) :
                                 (POS_W+1)'(0));
                            phase_temp_identity_offset_q <=
                                phase_rshr_active_i &&
                                (cur_output_row_base_q >=
                                 op2_output_row_base_q) ?
                                phase_row_base112(
                                    cur_output_row_base_q -
                                    op2_output_row_base_q) : '0;
                            phase_stem_position_limit_q <=
                                phase_row_base112(cur_input_h_q);
                            phase_temp_position_limit_q <=
                                {1'b0, op2_positions_q};
                            phase_current_position_limit_q <=
                                {1'b0, cur_positions_q};
                            phase_temp_base_valid_q <=
                                !phase_rshr_active_i ||
                                (cur_output_row_base_q >=
                                 op2_output_row_base_q);
                            if ((ENABLE_P94_COVERSION != 0) &&
                                p94_support_session_q)
                                state_q <= M_BUILD_CONFIRM_PRELOAD;
                            else begin
                                state_q <= M_PRELOAD;
                                input_prepare_done <= 1'b1;
                            end
                        end
                    end

                    M_BUILD_CONFIRM_PRELOAD: begin
                        if (provider_support_build_cfg_accepted) begin
                            input_prepare_done <= 1'b1;
                            state_q <= M_PRELOAD;
                        end else if (provider_support_build_cfg_rejected) begin
                            // Payload has not started; enter the ordinary
                            // preload only after the failed support candidate
                            // has been quarantined for this inference.
                            p94_support_session_q <= 1'b0;
                            p94_build_failed_q <= 1'b1;
                            input_prepare_done <= 1'b1;
                            state_q <= M_PRELOAD;
                        end
                    end

                    M_PRELOAD: begin
                        if (provider_load_account_q) begin
                            // Every accepted descriptor is bounded by
                            // MAX_FRAME_RECORDS.  Saturate-by-fault instead of
                            // allowing the narrow counter to wrap back onto a
                            // legal commit count under a malformed producer.
                            if (preload_records_after_fire >
                                (RECORD_COUNT_W+1)'(
                                    MAX_FRAME_RECORDS)) begin
                                fault_q <= 1'b1;
                                state_q <= M_FAULT;
                            end else begin
                                preload_records_q <=
                                    preload_records_after_fire[
                                        RECORD_COUNT_W-1:0];
                            end
                        end
                        if (input_load_commit) begin
                            if (preload_records_after_fire !=
                                {1'b0, op0_input_records_q}) begin
                                fault_q <= 1'b1;
                                state_q <= M_FAULT;
                            end else begin
                                if ((ENABLE_P94_COVERSION != 0) &&
                                    p94_support_session_q &&
                                    !p94_build_failed_q) begin
                                    state_q <= M_SUPPORT_SEAL;
                                end else begin
                                    if ((ENABLE_P94_COVERSION != 0) &&
                                        (p94_build_context_q ==
                                         P94_BUILD_PRELOAD))
                                        p94_failopen_transitions <=
                                            p94_failopen_transitions + 1'b1;
                                    prepared_q <= 1'b1;
                                    state_q <= M_READY;
                                end
                            end
                        end
                    end

                    M_READY: begin
                        if (start_valid && start_ready) begin
                            if ((cfg_op_count == 0) ||
                                (cfg_op_count > MAX_OPS) ||
                                !current_descriptor_ok) begin
                                fault_q <= 1'b1;
                                state_q <= M_FAULT;
                            end else begin
                                op_count_q <= cfg_op_count;
                                current_op_q <= '0;
                                current_tile_q <= '0;
                                prefetch_next_op_q <= 1'b0;
                                total_cycles <= '0;
                                completed_ops <= '0;
                                completed_tiles <= '0;
                                result_batches <= '0;
                                local_replay_groups <= '0;
                                local_promote_records <= '0;
                                weight_compute_overlap_cycles <= '0;
                                identity_write_batches <= '0;
                                g4_resident_base_q <= '0;
                                g4_versioned_input_q <= 1'b0;
                                g4_previous_transition_direct_q <= 1'b0;
                                state_q <= M_IDENTITY_BEGIN;
                            end
                        end
                    end

                    M_IDENTITY_BEGIN: begin
                        if (!current_descriptor_ok) begin
                            fault_q <= 1'b1;
                            state_q <= M_FAULT;
                        end else if (current_residual_add_q &&
                                     !selected_identity_shape_match) begin
                            fault_q <= 1'b1;
                            state_q <= M_FAULT;
                        end else if (current_save_identity_q) begin
                            if (phase_temp_save_op ||
                                identity_frame_begin_fire)
                                state_q <= M_FRAME_BEGIN;
                        end else begin
                            state_q <= M_FRAME_BEGIN;
                        end
                    end

                    M_FRAME_BEGIN: begin
                        if (!current_descriptor_ok) begin
                            fault_q <= 1'b1;
                            state_q <= M_FAULT;
                        end else if (frame_begin_fire) begin
                            current_tile_q <= '0;
                            g4_write_row_q <=
                                cur_output_row_base_q;
                            g4_write_column_q <= '0;
                            g4_expected_position_q <= '0;
                g4_quad_phase_q <= 2'd0;
                            g4_expected_output_base_q <= '0;
                            g4_expected_records_q <=
                                cur_output_records_q;
                            g4_write_records_q <= '0;
                            g4_commit_records_q <= '0;
                            // This frame-begin branch has the same final
                            // assignment priority as the three count loads.
                            g4_write_count_match_q <=
                                (cur_output_records_q == 0);
                            g4_commit_count_match_q <=
                                (cur_output_records_q == 0);
                            g4_next_base_q <= g4_next_base;
                            g4_direct_transition_q <= g4_direct_transition;
                            cur_op_plus1_q <= current_op_q + 1'b1;
                            cur_has_next_op_q <=
                                (current_op_q + 1'b1 < op_count_q);
                            cur_descriptor_pair_ok_q <=
                                current_descriptor_pair_ok;
                            op05_p24p8_active_q <=
                                op05_p24p8_candidate;
                            if (weight_state_q == W_IDLE) begin
                                prefetch_next_op_q <= 1'b0;
                                prefetch_tile_q <= '0;
                                weight_state_q <= W_REQUEST;
                            end
                            state_q <= ((ENABLE_P94_COVERSION != 0) &&
                                        p94_support_session_q &&
                                        g4_direct_transition) ?
                                M_BUILD_CONFIRM_G4 : M_WAIT_WEIGHT;
                        end
                    end

                    M_BUILD_CONFIRM_G4: begin
                        if (provider_support_build_cfg_accepted)
                            state_q <= M_WAIT_WEIGHT;
                        else if (provider_support_build_cfg_rejected) begin
                            p94_support_session_q <= 1'b0;
                            p94_build_failed_q <= 1'b1;
                            state_q <= M_WAIT_WEIGHT;
                        end
                    end

                    M_WAIT_WEIGHT: begin
                        if (activate_fire)
                            state_q <= M_WEIGHT_COPY;
                    end

                    M_WEIGHT_COPY: begin
                        if (weight_copy_done) begin
                            if (op05_p24p8_active_q) begin
                                // Preserve the just-activated P24 main tile.
                                // Reuse the same staging BRAM for base24/P8,
                                // then copy it into the sidecar before start.
                                prefetch_next_op_q <= 1'b0;
                                prefetch_tile_q <= 5'd1;
                                weight_state_q <= W_REQUEST;
                                state_q <= M_E32_TAIL_WAIT;
                            end else if (pair_eligible &&
                                         external_stage_begin_ready &&
                                         !external_compute_pause) begin
                                pair_active_q <= 1'b1;
                                pair_stage_external_q <= 1'b1;
                                prefetch_next_op_q <= 1'b0;
                                prefetch_tile_q <= current_tile_q + 1'b1;
                                weight_state_q <= W_REQUEST;
                                state_q <= M_PAIR_WEIGHT_WAIT;
                            end else begin
                                tile_result_batches_q <= '0;
                                operator_done_seen_q <= 1'b0;
                                if ((current_tile_q + 1'b1 <
                                     current_tile_count) &&
                                    (!external_compute_interleave ||
                                     (loan_prefetch_enabled && !external_compute_pause))) begin
                                    prefetch_next_op_q <= 1'b0;
                                    prefetch_tile_q <=
                                        current_tile_q + 1'b1;
                                    weight_state_q <= W_REQUEST;
                                end else if (!(current_tile_q + 1'b1 <
                                               current_tile_count) &&
                                             cur_has_next_op_q &&
                                             cur_descriptor_pair_ok_q &&
                                             g4_direct_transition_q &&
                                             !((ENABLE_P94_COVERSION != 0) &&
                                               p94_support_session_q &&
                                               !p94_build_failed_q) &&
                                             (!external_compute_interleave ||
                                              (loan_prefetch_enabled &&
                                               !external_compute_pause))) begin
                                    prefetch_next_op_q <= 1'b1;
                                    prefetch_tile_q <= 5'd0;
                                    weight_state_q <= W_REQUEST;
                                end
                                state_q <= M_OPERATOR_START;
                            end
                        end
                    end

                    M_E32_TAIL_WAIT: begin
                        if (activate_fire)
                            state_q <= M_E32_TAIL_COPY;
                    end

                    M_E32_TAIL_COPY: begin
                        if (weight_copy_done) begin
                            tile_result_batches_q <= '0;
                            operator_done_seen_q <= 1'b0;
                            current_tile_q <= '0;
                            state_q <= M_OPERATOR_START;
                        end
                    end

                    M_PAIR_WEIGHT_WAIT: begin
                        if (activate_fire) state_q <= M_PAIR_WEIGHT_COPY;
                    end
                    M_PAIR_WEIGHT_COPY: begin
                        if (weight_copy_done) begin
                            pair_stage_external_q <= 1'b0;
                            tile_result_batches_q <= '0;
                            operator_done_seen_q <= 1'b0;
                            if (current_tile_q + 5'd2 < current_tile_count) begin
                                prefetch_next_op_q <= 1'b0;
                                prefetch_tile_q <= current_tile_q + 5'd2;
                                weight_state_q <= W_REQUEST;
                            end
                            state_q <= M_OPERATOR_START;
                        end
                    end
                    M_OPERATOR_START: begin
                        if (operator_start_fire)
                            state_q <= M_OPERATOR_RUN;
                    end

                    M_OPERATOR_RUN: begin
                        if (operator_postprocess_fire &&
                            (tile_result_batches_q == last_batch_index_q) &&
                            (operator_done_seen_q || operator_done)) begin
                            local_replay_groups <= local_replay_groups +
                                                   operator_joined_groups;
                            if (op05_p24p8_active_q) begin
                                if ((op05_tail_spool_count_q +
                                     (op05_tail_spool_write_fire ?
                                      1'b1 : 1'b0)) !=
                                    POS_W'(3136)) begin
                                    fault_q <= 1'b1;
                                    state_q <= M_FAULT;
                                end else begin
                                    state_q <= M_E32_TAIL_DRAIN;
                                end
                            end else begin
                                pair_active_q <= 1'b0;
                                completed_tiles <= completed_tiles +
                                    (pair_active_q ? 64'd2 : 64'd1);
                                if (current_tile_q + (pair_active_q ? 5'd2 : 5'd1) <
                                    current_tile_count) begin
                                    current_tile_q <= current_tile_q +
                                        (pair_active_q ? 5'd2 : 5'd1);
                                    state_q <= M_TILE_RECONFIG;
                                end else begin
                                    completed_ops <=
                                        completed_ops + 64'd1;
                                    if (cur_has_next_op_q) begin
                                        if (!cur_descriptor_pair_ok_q) begin
                                            fault_q <= 1'b1;
                                            state_q <= M_FAULT;
                                        end else begin
                                            if (g4_direct_transition_q &&
                                                (ENABLE_P94_COVERSION != 0) &&
                                                p94_support_session_q &&
                                                !p94_build_failed_q) begin
                                                // Do not expose the successor
                                                // payload until both seals can
                                                // cross the atomic barrier.
                                                state_q <= M_SUPPORT_SEAL;
                                            end else begin
                                                if (g4_direct_transition_q) begin
                                                    g4_resident_base_q <=
                                                        g4_next_base_q;
                                                    g4_versioned_input_q <= 1'b1;
                                                    g4_previous_transition_direct_q <=
                                                        1'b1;
                                                    if ((ENABLE_P94_COVERSION != 0) &&
                                                        (p94_build_context_q ==
                                                         P94_BUILD_G4)) begin
                                                        support_epoch_q <=
                                                            p94_build_target_epoch_q;
                                                        support_generation_q <=
                                                            p94_build_target_generation_q;
                                                        support_slot_q <=
                                                            p94_build_target_slot_q;
                                                        support_sequence_q <=
                                                            p94_build_target_sequence_q;
                                                        p94_failopen_transitions <=
                                                            p94_failopen_transitions + 1'b1;
                                                    end
                                                end else begin
                                                    g4_resident_base_q <= '0;
                                                    g4_versioned_input_q <= 1'b0;
                                                    g4_previous_transition_direct_q <=
                                                        1'b0;
                                                end
                                                current_op_q <= current_op_q + 1'b1;
                                                current_tile_q <= '0;
                                                prefetch_next_op_q <= 1'b0;
                                                state_q <= M_NEXT_CFG;
                                            end
                                        end
                                    end else begin
                                        state_q <= M_FRAME_DRAIN;
                                    end
                                end
                            end
                        end
                    end

                    M_E32_TAIL_DRAIN: begin
                        if (op05_tail_drain_fire &&
                            (op05_tail_drain_position_q ==
                             POS_W'(3135))) begin
                            completed_tiles <= completed_tiles + 64'd2;
                            completed_ops <= completed_ops + 64'd1;
                            op05_p24p8_active_q <= 1'b0;
                            if (cur_has_next_op_q) begin
                                if (!cur_descriptor_pair_ok_q) begin
                                    fault_q <= 1'b1;
                                    state_q <= M_FAULT;
                                end else begin
                                    if (g4_direct_transition_q &&
                                        (ENABLE_P94_COVERSION != 0) &&
                                        p94_support_session_q &&
                                        !p94_build_failed_q) begin
                                        state_q <= M_SUPPORT_SEAL;
                                    end else begin
                                        if (g4_direct_transition_q) begin
                                            g4_resident_base_q <= g4_next_base_q;
                                            g4_versioned_input_q <= 1'b1;
                                            g4_previous_transition_direct_q <=
                                                1'b1;
                                            if ((ENABLE_P94_COVERSION != 0) &&
                                                (p94_build_context_q ==
                                                 P94_BUILD_G4)) begin
                                                support_epoch_q <=
                                                    p94_build_target_epoch_q;
                                                support_generation_q <=
                                                    p94_build_target_generation_q;
                                                support_slot_q <=
                                                    p94_build_target_slot_q;
                                                support_sequence_q <=
                                                    p94_build_target_sequence_q;
                                                p94_failopen_transitions <=
                                                    p94_failopen_transitions +
                                                    1'b1;
                                            end
                                        end else begin
                                            g4_resident_base_q <= '0;
                                            g4_versioned_input_q <= 1'b0;
                                            g4_previous_transition_direct_q <=
                                                1'b0;
                                        end
                                        current_op_q <= current_op_q + 1'b1;
                                        current_tile_q <= '0;
                                        prefetch_next_op_q <= 1'b0;
                                        state_q <= M_NEXT_CFG;
                                    end
                                end
                            end else begin
                                state_q <= M_FRAME_DRAIN;
                            end
                        end
                    end

                    M_TILE_RECONFIG: begin
                        if (provider_cfg_fire) begin
                            // Lending suppresses speculative next-tile refill.
                            // Rebase to the already-advanced tile and refill
                            // only after this loan is resumed.
                            if (weight_state_q == W_IDLE) begin
                                prefetch_next_op_q <= 1'b0;
                                prefetch_tile_q <= current_tile_q;
                                weight_state_q <= W_REQUEST;
                            end
                            state_q <= M_WAIT_WEIGHT;
                        end
                    end

                    M_NEXT_CFG: begin
                        if (!current_descriptor_ok) begin
                            fault_q <= 1'b1;
                            state_q <= M_FAULT;
                        end else if (g4_previous_transition_direct_q &&
                                     provider_cfg_ready &&
                                     !g4_transition_counts_match) begin
                            // The generation writer is drained, so the counts
                            // can no longer converge.  Reject publication
                            // before cfg_fire instead of accepting then
                            // discovering a broken seal on the same edge.
                            fault_q <= 1'b1;
                            state_q <= M_FAULT;
                        end else if (provider_cfg_fire) begin
                            current_output_shift_q <=
                                cur_output_shift_q;
                            current_residual_add_q <=
                                cur_residual_add_q;
                            current_save_identity_q <=
                                cur_save_identity_q;
                            current_frame_position_count_q <=
                                cur_positions_q;
                            current_frame_channel_count_q <= CHANNEL_W'(
                                cur_output_channels_q);
                            current_frame_record_count_q <=
                                cur_output_records_q;
                            current_promote_record_count_q <=
                                cur_input_records_q;
                            current_promote_channel_count_q <= CHANNEL_W'(
                                cur_input_channels_q);
                            current_promote_width_q <=
                                cur_input_w_q;
                            current_group_count_q <=
                                cur_group_count_q;
                            current_depthwise_q <=
                                cur_depthwise_q;
                            phase_stem_identity_offset_q <=
                                phase_rshr_active_i ?
                                phase_row_base112(
                                    cur_output_row_base_q) : '0;
                            phase_global_stem_offset_q <=
                                {1'b0, phase_morph_global_position_base} +
                                (phase_rshr_active_i ?
                                 phase_row_base112(cur_output_row_base_q) :
                                 (POS_W+1)'(0));
                            phase_temp_identity_offset_q <=
                                phase_rshr_active_i &&
                                (cur_output_row_base_q >=
                                 op2_output_row_base_q) ?
                                phase_row_base112(
                                    cur_output_row_base_q -
                                    op2_output_row_base_q) : '0;
                            phase_stem_position_limit_q <=
                                phase_row_base112(cur_input_h_q);
                            phase_temp_position_limit_q <=
                                {1'b0, op2_positions_q};
                            phase_current_position_limit_q <=
                                {1'b0, cur_positions_q};
                            phase_temp_base_valid_q <=
                                !phase_rshr_active_i ||
                                (cur_output_row_base_q >=
                                 op2_output_row_base_q);
                            promote_issue_q <= '0;
                            promote_retire_q <= '0;
                            promote_row_q <=
                                cur_stored_row_base_q;
                            promote_column_q <= '0;
                            promote_tile_q <= '0;
                            if (g4_previous_transition_direct_q) begin
                                state_q <= M_IDENTITY_BEGIN;
                            end else begin
                                state_q <= ((ENABLE_P94_COVERSION != 0) &&
                                            p94_support_session_q) ?
                                    M_BUILD_CONFIRM_PROMOTE : M_PROMOTE;
                            end
                        end
                    end

                    M_BUILD_CONFIRM_PROMOTE: begin
                        if (provider_support_build_cfg_accepted)
                            state_q <= M_PROMOTE;
                        else if (provider_support_build_cfg_rejected) begin
                            p94_support_session_q <= 1'b0;
                            p94_build_failed_q <= 1'b1;
                            state_q <= M_PROMOTE;
                        end
                    end

                    M_PROMOTE: begin
                        if (frame_read_req_fire) begin
                            promote_issue_q <= promote_issue_q + 1'b1;
                        end
                        if (promote_retire_fire) begin
                            // The frame store may have multiple reads in
                            // flight.  Advance the provider address only when
                            // the matching response retires, so backpressure
                            // and the response FIFO cannot overwrite metadata
                            // for an older record.
                            if (promote_tile_q + 1'b1 <
                                records_for_channels24(
                                    current_promote_channel_count_q)) begin
                                promote_tile_q <= promote_tile_q + 1'b1;
                            end else begin
                                promote_tile_q <= '0;
                                if (promote_column_q + 1'b1 <
                                    current_promote_width_q) begin
                                    promote_column_q <=
                                        promote_column_q + 1'b1;
                                end else begin
                                    promote_column_q <= '0;
                                    promote_row_q <= promote_row_q + 1'b1;
                                end
                            end
                            promote_retire_q <= promote_retire_q + 1'b1;
                            local_promote_records <=
                                local_promote_records + 64'd1;
                            if (promote_retire_q + 1'b1 ==
                                current_promote_record_count_q) begin
                                if ((ENABLE_P94_COVERSION != 0) &&
                                    p94_support_session_q &&
                                    !p94_build_failed_q)
                                    state_q <= M_SUPPORT_SEAL;
                                else begin
                                    if ((ENABLE_P94_COVERSION != 0) &&
                                        (p94_build_context_q ==
                                         P94_BUILD_PROMOTE)) begin
                                        support_epoch_q <=
                                            p94_build_target_epoch_q;
                                        support_generation_q <=
                                            p94_build_target_generation_q;
                                        support_slot_q <=
                                            p94_build_target_slot_q;
                                        support_sequence_q <=
                                            p94_build_target_sequence_q;
                                        p94_failopen_transitions <=
                                            p94_failopen_transitions + 1'b1;
                                    end
                                    state_q <= M_IDENTITY_BEGIN;
                                end
                            end
                        end
                    end

                    M_SUPPORT_SEAL: begin
                        // W2 is the payload RAM retirement edge.  The payload
                        // seal is legal only after that writer is empty, all
                        // W2 tokens were accepted under the target tag, and
                        // the support store has independently sealed.
                        if (p94_build_failed_q ||
                            !p94_support_session_q) begin
                            p94_failopen_transitions <=
                                p94_failopen_transitions + 1'b1;
                            if (p94_build_context_q == P94_BUILD_PRELOAD) begin
                                prepared_q <= 1'b1;
                                state_q <= M_READY;
                            end else if (p94_build_context_q ==
                                         P94_BUILD_G4) begin
                                g4_resident_base_q <= g4_next_base_q;
                                g4_versioned_input_q <= 1'b1;
                                g4_previous_transition_direct_q <= 1'b1;
                                support_epoch_q <= p94_build_target_epoch_q;
                                support_generation_q <=
                                    p94_build_target_generation_q;
                                support_slot_q <= p94_build_target_slot_q;
                                support_sequence_q <=
                                    p94_build_target_sequence_q;
                                current_op_q <= current_op_q + 1'b1;
                                current_tile_q <= '0;
                                prefetch_next_op_q <= 1'b0;
                                state_q <= M_NEXT_CFG;
                            end else begin
                                g4_resident_base_q <= '0;
                                g4_versioned_input_q <= 1'b0;
                                g4_previous_transition_direct_q <= 1'b0;
                                support_epoch_q <= p94_build_target_epoch_q;
                                support_generation_q <=
                                    p94_build_target_generation_q;
                                support_slot_q <= p94_build_target_slot_q;
                                support_sequence_q <=
                                    p94_build_target_sequence_q;
                                state_q <= M_IDENTITY_BEGIN;
                            end
                            p94_build_context_q <= P94_BUILD_NONE;
                        end else if (provider_generation_write_idle) begin
                            if ((p94_build_context_q == P94_BUILD_G4) &&
                                !g4_transition_counts_match) begin
                                // This is a payload-generation failure, not a
                                // support optimization failure.
                                p94_expected_count_faults <=
                                    p94_expected_count_faults + 1'b1;
                                fault_q <= 1'b1;
                                state_q <= M_FAULT;
                            end else if (!p94_support_count_match) begin
                                // No W2 token remains in flight, so this
                                // support generation cannot converge.  Keep
                                // payload execution live and disable exact
                                // queries for the rest of the inference.
                                p94_expected_count_faults <=
                                    p94_expected_count_faults + 1'b1;
                                p94_support_session_q <= 1'b0;
                                p94_build_failed_q <= 1'b1;
                                p94_session_disable_events <=
                                    p94_session_disable_events + 1'b1;
                            end else if (provider_support_payload_seal_accepted) begin
                                state_q <= M_SUPPORT_PUBLISH;
                                p94_publish_sent_q <= 1'b0;
                            end
                        end
                    end

                    M_SUPPORT_PUBLISH: begin
                        if (p94_build_failed_q ||
                            !p94_support_session_q) begin
                            p94_failopen_transitions <=
                                p94_failopen_transitions + 1'b1;
                            if (p94_build_context_q == P94_BUILD_PRELOAD) begin
                                prepared_q <= 1'b1;
                                state_q <= M_READY;
                            end else if (p94_build_context_q ==
                                         P94_BUILD_G4) begin
                                g4_resident_base_q <= g4_next_base_q;
                                g4_versioned_input_q <= 1'b1;
                                g4_previous_transition_direct_q <= 1'b1;
                                support_epoch_q <= p94_build_target_epoch_q;
                                support_generation_q <=
                                    p94_build_target_generation_q;
                                support_slot_q <= p94_build_target_slot_q;
                                support_sequence_q <=
                                    p94_build_target_sequence_q;
                                current_op_q <= current_op_q + 1'b1;
                                current_tile_q <= '0;
                                prefetch_next_op_q <= 1'b0;
                                state_q <= M_NEXT_CFG;
                            end else begin
                                g4_resident_base_q <= '0;
                                g4_versioned_input_q <= 1'b0;
                                g4_previous_transition_direct_q <= 1'b0;
                                support_epoch_q <= p94_build_target_epoch_q;
                                support_generation_q <=
                                    p94_build_target_generation_q;
                                support_slot_q <= p94_build_target_slot_q;
                                support_sequence_q <=
                                    p94_build_target_sequence_q;
                                state_q <= M_IDENTITY_BEGIN;
                            end
                            p94_build_context_q <= P94_BUILD_NONE;
                        end else if (provider_support_publish_accepted_barrier) begin
                            // publish_accepted barrier: P91 changes the active
                            // support slot on this edge, while the core changes
                            // the payload base and complete tag on this edge.
                            support_epoch_q <= p94_build_target_epoch_q;
                            support_generation_q <=
                                p94_build_target_generation_q;
                            support_slot_q <= p94_build_target_slot_q;
                            support_sequence_q <=
                                p94_build_target_sequence_q;
                            p94_active_payload_switches <=
                                p94_active_payload_switches + 1'b1;
                            if (p94_build_context_q == P94_BUILD_PRELOAD) begin
                                prepared_q <= 1'b1;
                                state_q <= M_READY;
                            end else if (p94_build_context_q ==
                                         P94_BUILD_G4) begin
                                g4_resident_base_q <= g4_next_base_q;
                                g4_versioned_input_q <= 1'b1;
                                g4_previous_transition_direct_q <= 1'b1;
                                current_op_q <= current_op_q + 1'b1;
                                current_tile_q <= '0;
                                prefetch_next_op_q <= 1'b0;
                                state_q <= M_NEXT_CFG;
                            end else begin
                                g4_resident_base_q <= '0;
                                g4_versioned_input_q <= 1'b0;
                                g4_previous_transition_direct_q <= 1'b0;
                                state_q <= M_IDENTITY_BEGIN;
                            end
                            p94_build_context_q <= P94_BUILD_NONE;
                        end
                    end

                    M_FRAME_DRAIN: begin
                        // The output-frame store now has a registered write
                        // command.  Keep the core busy until the final local
                        // BRAM write has committed before pulsing done.
                        if (output_frame_complete) begin
                            done_q <= 1'b1;
                            state_q <= M_FINISHED;
                        end
                    end

                    M_FINISHED: begin
                        // Final frame remains resident until clear/reset.
                    end
                    M_FAULT: begin
                        fault_q <= 1'b1;
                    end
                    default: begin
                        fault_q <= 1'b1;
                        state_q <= M_FAULT;
                    end
                endcase
            end
        end
    end

    wire core_ctrl_fault_trigger =
        provider_fault_cut_q || weight_buffer_fault || operator_fault ||
        frame_fault_i || identity_store_fault ||
        result_identity_join_fault || identity_tile_bridge_fault_q ||
        phase_identity_response_tag_fault_q ||
        phase_identity_address_fault_q ||
        phase_temp_response_tag_fault_q ||
        external_output_base_overflow ||
        g4_write_protocol_fault;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || core_ctrl_fault_trigger) begin
            state_is_preload_ctrl_q <= 1'b0;
            state_is_promote_ctrl_q <= 1'b0;
        end else begin
            state_is_preload_ctrl_q <= state_is_preload_ctrl_q ?
                (!input_load_commit &&
                 !(provider_load_account_q &&
                   (preload_records_after_fire >
                    (RECORD_COUNT_W+1)'(MAX_FRAME_RECORDS)))) :
                (((state_q == M_PREP_CFG) && provider_cfg_fire &&
                  !((ENABLE_P94_COVERSION != 0) && p94_support_session_q)) ||
                 ((state_q == M_BUILD_CONFIRM_PRELOAD) &&
                  (provider_support_build_cfg_accepted ||
                   provider_support_build_cfg_rejected)));
            state_is_promote_ctrl_q <= state_is_promote_ctrl_q ?
                !(promote_retire_fire &&
                  (promote_retire_q + 1'b1 == current_promote_record_count_q)) :
                (((state_q == M_NEXT_CFG) && current_descriptor_ok &&
                  provider_cfg_fire && !g4_previous_transition_direct_q &&
                  !((ENABLE_P94_COVERSION != 0) && p94_support_session_q)) ||
                 ((state_q == M_BUILD_CONFIRM_PROMOTE) &&
                  (provider_support_build_cfg_accepted ||
                   provider_support_build_cfg_rejected)));
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear && (state_q != M_IDLE) && (state_q != M_FAULT) && !fault_q && descriptor_validation_idle && current_descriptor_ok) begin
        if (cur_logical_op_q !== logical_op_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_logical_op");
        if (cur_input_h_q !== input_h_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_input_h");
        if (cur_input_w_q !== input_w_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_input_w");
        if (cur_stored_row_base_q !== stored_row_base_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_stored_row_base");
        if (cur_stored_row_count_q !== stored_row_count_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_stored_row_count");
        if (cur_input_records_q !== input_records_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_input_records");
        if (cur_output_row_base_q !== output_row_base_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_row_base");
        if (cur_output_h_q !== output_h_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_h");
        if (cur_output_row_end_q !== output_row_end_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_row_end");
        if (cur_output_w_q !== output_w_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_w");
        if (cur_generation_geometry_q !== generation_geometry_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_generation_geometry");
        if (cur_positions_q !== positions_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_positions");
        if (cur_input_channels_q !== input_channels_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_input_channels");
        if (cur_g4_normal_input_span_q !== g4_normal_input_span_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_g4_normal_input_span");
        if (cur_g4_normal_output_span_q !== g4_normal_output_span_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_g4_normal_output_span");
        if (cur_g4_phase_input_span_q !== g4_phase_input_span_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_g4_phase_input_span");
        if (cur_g4_phase_output_span_q !== g4_phase_output_span_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_g4_phase_output_span");
        if (cur_g4_normal_fit_q !== g4_normal_fit_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_g4_normal_fit");
        if (cur_g4_phase_fit_q !== g4_phase_fit_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_g4_phase_fit");
        if (cur_group_count_q !== group_count_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_group_count");
        if (cur_kernel_size_q !== kernel_size_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_kernel_size");
        if (cur_stride_q !== stride_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_stride");
        if (cur_padding_q !== padding_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_padding");
        if (cur_depthwise_q !== depthwise_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_depthwise");
        if (cur_output_channels_q !== output_channels_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_channels");
        if (cur_output_records_q !== output_records_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_records");
        if (cur_output_shift_q !== output_shift_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_output_shift");
        if (cur_residual_add_q !== residual_add_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_residual_add");
        if (cur_save_identity_q !== save_identity_mem[current_op_q]) $fatal(1, "CONV_SHADOW_MEM_DRIFT_save_identity");
    end
    logic sim_frame_geometry_loaded_q;
    logic [POSITION_COUNT_W-1:0] sim_frame_position_count_q;
    logic [CHANNEL_W-1:0] sim_frame_channel_count_q;
    logic [RECORD_COUNT_W-1:0] sim_frame_record_count_q;
    logic sim_provider_group_mask_start_expected_q;
    logic sim_provider_load_account_expected_q;
    logic sim_phase_temp_response_tag_fault_expected_q;

    initial begin
        if ((USE_EXTERNAL_COMPUTE != 0) &&
            (USE_EXTERNAL_COMPUTE != 1))
            $fatal(1, "P24_CONV_EXTERNAL_COMPUTE_PARAMETER");
        if ((USE_SIGNED12_IDENTITY != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "P24_CONV_SIGNED12_IDENTITY_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24_CONV_PHASE_MORPH_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $fatal(1, "P24_CONV_RSHR_RECEPTIVE_FIELD_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_PHASE_MORPH_STEM == 0))
            $fatal(1, "P24_CONV_RSHR_REQUIRES_PHASE_MORPH");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 1))
            $fatal(1, "P24_CONV_ROW_STREAMING_PARAMETER");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            ((ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION == 0)))
            $fatal(1, "P24_CONV_ROW_STREAMING_REQUIRES_PHASE_RSHR");
        if ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24_CONV_G2_EXACT_SUPPORT_PARAMETER");
        if ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
            (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1))
            $fatal(1, "P24_CONV_G3_LIFETIME_PARAMETER");
        if ((ENABLE_LOCAL_BPC_REPLAY != 0) &&
            ((ENABLE_LOCAL_BPC_REPLAY != 1) || (USE_EXTERNAL_COMPUTE != 0) ||
             (MAX_GROUPS != 128) || (PE_COUNT != 24) || (LANES != 32)))
            $fatal(1,"LOCAL_CONV_BPC_REPLAY_GEOMETRY");
        if ((ENABLE_LOAN_WEIGHT_PREFETCH != 0) &&
            (ENABLE_LOAN_WEIGHT_PREFETCH != 1))
            $fatal(1, "P24_CONV_LOAN_PREFETCH_PARAMETER");
        if ((ENABLE_PHASE_G4_DUAL_BUFFER != 0) &&
            ((ENABLE_PHASE_G4_DUAL_BUFFER != 1) ||
             (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION == 0) ||
             (ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0)))
            $fatal(1, "P24_CONV_PHASE_G4_PARAMETER_CONTRACT");
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1))
            $fatal(1, "P24_CONV_G4_VERSIONED_PARAMETER");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "P24_CONV_G2_G4_COVERSION_PARAMETER");
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (PROVIDER_BANK_DEPTH != ((ENABLE_PHASE_G4_DUAL_BUFFER != 0) ? 2048 : 1280)))
            $fatal(1, "P24_CONV_G4_FIXED_BANK_DEPTH");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (ENABLE_OP05_P24P8_E32 != 1))
            $fatal(1, "P24_CONV_OP05_P24P8_PARAMETER");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (USE_EXTERNAL_COMPUTE == 0))
            $fatal(1, "P24_CONV_OP05_REQUIRES_SHARED_COMPUTE");
        if ((RESULT_JOIN_INPUT_FIFO_DEPTH != 2) &&
            (RESULT_JOIN_INPUT_FIFO_DEPTH != 4))
            $fatal(1, "P24_CONV_RESULT_JOIN_DEPTH_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "P24_CONV_PHASE_REQUIRES_SIGNED12");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            ((PE_COUNT != 24) || (POS_W != 14) ||
             (MAX_POSITIONS != 12544) ||
             (MAX_IDENTITY_RECORDS != 6272) ||
             (PROVIDER_BANK_DEPTH != ((ENABLE_PHASE_G4_DUAL_BUFFER != 0) ? 2048 : 1280))))
            $fatal(1, "P24_CONV_PHASE_FIXED_GEOMETRY");
        if (EXTERNAL_OUTPUT_W < OUTPUT_W)
            $fatal(1, "P24_CONV_EXTERNAL_OUTPUT_ABI_NARROW");
        if ((DW_TAPS_PER_PE != 2) && (DW_TAPS_PER_PE != 4) &&
            (DW_TAPS_PER_PE != 8) && (DW_TAPS_PER_PE != 16) && (DW_TAPS_PER_PE != 25))
            $fatal(1, "P24_CONV_DW_TAPS_PARAMETER");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            sim_frame_geometry_loaded_q <= 1'b0;
            sim_frame_position_count_q <= '0;
            sim_frame_channel_count_q <= '0;
            sim_frame_record_count_q <= '0;
            sim_provider_group_mask_start_expected_q <= 1'b0;
            sim_provider_load_account_expected_q <= 1'b0;
            sim_phase_temp_response_tag_fault_expected_q <= 1'b0;
        end else begin
            if (provider_group_mask_start_q !==
                sim_provider_group_mask_start_expected_q)
                $fatal(1, "P24_CONV_GROUP_MASK_START_DELAY_CONTRACT");
            if (provider_load_account_q !==
                sim_provider_load_account_expected_q)
                $fatal(1, "P24_CONV_PRELOAD_ACCOUNT_DELAY_CONTRACT");
            if (input_load_commit && provider_load_fire)
                $fatal(1, "P24_CONV_COMMIT_OVERLAPPED_ACCEPTED_LOAD");
            if (provider_group_mask_start_q &&
                !p94_transaction_skip_enable_q)
                $fatal(1,
                    "P24_CONV_GROUP_MASK_START_WITHOUT_TRANSACTION");
            sim_provider_group_mask_start_expected_q <=
                provider_group_mask_start_event;
            sim_provider_load_account_expected_q <=
                (state_q == M_PRELOAD) && provider_load_fire;
            if (phase_temp_response_tag_fault_q !==
                sim_phase_temp_response_tag_fault_expected_q)
                $fatal(1,
                    "P24_CONV_PHASE_TEMP_RESPONSE_FAULT_CUT_LATENCY");
            sim_phase_temp_response_tag_fault_expected_q <=
                phase_temp_rsp_accept && phase_temp_response_tag_fault;

            if (provider_cfg_fire &&
                ((state_q == M_PREP_CFG) ||
                 (state_q == M_NEXT_CFG))) begin
                sim_frame_geometry_loaded_q <= 1'b1;
                sim_frame_position_count_q <=
                    positions_mem[current_op_q];
                sim_frame_channel_count_q <= CHANNEL_W'(
                    output_channels_mem[current_op_q]);
                sim_frame_record_count_q <=
                    output_records_mem[current_op_q];
            end else if (sim_frame_geometry_loaded_q &&
                         ((current_frame_position_count_q !==
                           sim_frame_position_count_q) ||
                          (current_frame_channel_count_q !==
                           sim_frame_channel_count_q) ||
                          (current_frame_record_count_q !==
                           sim_frame_record_count_q))) begin
                $fatal(1, "P24_CONV_FRAME_GEOMETRY_CHANGED_WITHOUT_CFG");
            end

            if (frame_begin_valid_i &&
                (!sim_frame_geometry_loaded_q ||
                 (current_frame_position_count_q !==
                  positions_mem[current_op_q]) ||
                 (current_frame_channel_count_q !== CHANNEL_W'(
                      output_channels_mem[current_op_q])) ||
                 (current_frame_record_count_q !==
                  output_records_mem[current_op_q]))) begin
                $fatal(1, "P24_CONV_FRAME_GEOMETRY_NOT_CURRENT_OP");
            end
        end

        if (rst_n && !clear && desc_wr_valid && !desc_wr_ready)
            $fatal(1, "P24_CONV_DESCRIPTOR_WRITE_WHILE_ACTIVE");
        if (rst_n && !clear && input_load_valid &&
            (state_q != M_PRELOAD))
            $fatal(1, "P24_CONV_INPUT_LOAD_OUTSIDE_PRELOAD");
        if (rst_n && !clear && external_compute_pause &&
            (state_q == M_IDLE) && input_prepare_ready)
            $fatal(1, "P24_CONV_PAUSED_IDLE_ACCEPTED_PREPARE");
        if (rst_n && !clear && external_compute_pause &&
            (state_q == M_READY) && start_ready)
            $fatal(1, "P24_CONV_PAUSED_READY_ACCEPTED_START");
        if (rst_n && !clear && (ENABLE_PAIRED_CONV_BORROW == 0) && external_compute_checkpoint &&
            (!external_compute_pause || weight_request_committed_q ||
             weight_stage_begin_valid || external_stage_weight_valid ||
             external_stage_bias_valid || weight_activate_valid ||
             operator_start_valid || provider_group_mask_valid ||
             phase_temp_rsp_hold_valid_q ||
             !result_identity_join_quiescent))
            $fatal(1, "P24_CONV_CHECKPOINT_WITH_LOCAL_ISSUE_TAIL");
        if (rst_n && !clear && (ENABLE_PAIRED_CONV_BORROW != 0) &&
            external_compute_checkpoint &&
            (pair_active_q || pair_stage_external_q || external_stage_begin_valid ||
             external_stage_weight_valid || external_stage_bias_valid ||
             external_activate_valid || external_operator_start_valid ||
             external_stage_active || external_copy_active || external_operator_busy ||
             external_result_valid))
            $fatal(1,"PAIR_LOAN_CERTIFICATE_WITH_SECONDARY_TAIL");
        if (rst_n && !clear && pair_active_q &&
            ((ENABLE_PAIRED_CONV_BORROW == 0) || current_depthwise_q ||
             operator_skip_enable_cfg || op05_p24p8_active_q))
            $fatal(1,"PAIR_ADMITTED_INELIGIBLE_PROFILE");
        if (rst_n && !clear && external_compute_loan_demand &&
            ((!external_compute_interleave && (ENABLE_PAIRED_CONV_BORROW == 0)) || fault_q))
            $fatal(1, "P24_CONV_LOAN_DEMAND_WITHOUT_INTERLEAVE_QUALIFICATION");
        if (rst_n && !clear && phase_stem_identity_op &&
            (identity_store_rd_req_valid || phase_identity_raw_rd_rsp_valid) &&
            (phase_global_stem_offset_q !==
             ({1'b0, phase_morph_global_position_base} + phase_stem_identity_offset_q)))
            $fatal(1, "P24_CONV_GLOBAL_STEM_OFFSET_CERTIFICATE");
        if (rst_n && !clear && result_valid && result_ready &&
            (result_op != current_op_q))
            $fatal(1, "P24_CONV_RESULT_OP_TAG");
        if (rst_n && !clear && phase_temp_rsp_hold_valid_q &&
            phase_temp_rsp_hold_bad_q &&
            (identity_store_rd_rsp_tile != 2'd3))
            $fatal(1,
                "P24_CONV_BAD_PHASE_TEMP_RESPONSE_NOT_POISONED");
        if (rst_n && !clear && phase_temp_rsp_hold_valid_q &&
            !phase_temp_identity_op)
            $fatal(1, "P24_CONV_PHASE_TEMP_RESPONSE_ROLE_CHANGED");
        if (rst_n && !clear && phase_temp_response_tag_fault_q && done)
            $fatal(1, "P24_CONV_BAD_PHASE_TEMP_RESPONSE_PUBLISHED_DONE");
        if (rst_n && !clear && op05_tail_spool_write_fire &&
            ((dispatch_position_q != op05_tail_spool_count_q) ||
             (dispatch_base_q != OUTPUT_W'(24)) ||
             (dispatch_tile_q != 4'd1) ||
             (dispatch_tag_q != TILE_TAG_W'(16'h0501)) ||
             (dispatch_mask_q != low_mask(8))))
            $fatal(1, "P24_CONV_OP05_TAIL_SPOOL_CONTRACT");
        if (rst_n && !clear && operator_postprocess_fire &&
            op05_p24p8_active_q && !dispatch_is_op05_tail &&
            ((dispatch_position_q >= POS_W'(3136)) ||
             (dispatch_base_q != OUTPUT_W'(0)) ||
             (dispatch_tile_q != 4'd0) ||
             (dispatch_tag_q != TILE_TAG_W'(16'h0500)) ||
             (dispatch_mask_q != {PE_COUNT{1'b1}})))
            $fatal(1, "P24_CONV_OP05_MAIN_RESULT_CONTRACT");
        if (rst_n && !clear &&
            (state_q == M_E32_TAIL_DRAIN) &&
            op05_tail_drain_valid_q &&
            (op05_tail_drain_position_q >= POS_W'(3136)))
            $fatal(1, "P24_CONV_OP05_TAIL_DRAIN_RANGE");
        if (rst_n && !clear && activation_ddr_requests != 0)
            $fatal(1, "P24_CONV_ACTIVATION_DDR_NONZERO");
        if (rst_n && !clear && provider_rsp_valid &&
            (provider_rsp_depthwise != depthwise_mem[current_op_q]))
            $fatal(1, "P24_CONV_PROVIDER_MODE_MISMATCH");
        if (rst_n && !clear && (ENABLE_P94_COVERSION != 0) &&
            p94_support_session_q && provider_load_fire &&
            !p94_build_accepted_q)
            $fatal(1, "P94_W0_BEFORE_BUILD_ACCEPT");
        if (rst_n && !clear && (ENABLE_P94_COVERSION != 0) &&
            p94_support_session_q && provider_generation_write_fire &&
            !p94_build_accepted_q)
            $fatal(1, "P94_G4_W0_BEFORE_BUILD_ACCEPT");
        if (rst_n && !clear && provider_support_payload_seal_valid &&
            (!provider_generation_write_idle ||
             !p94_build_accepted_q || !p94_support_count_match))
            $fatal(1, "P94_PAYLOAD_SEAL_BEFORE_LAST_W2");
        if (rst_n && !clear &&
            provider_support_publish_accepted_barrier &&
            !provider_support_build_publishable)
            $fatal(1, "P94_PUBLISH_WITHOUT_DUAL_SEAL");
        if (rst_n && !clear && (ENABLE_P94_COVERSION != 0) &&
            p94_mask_fire && provider_support_group_mask_exact &&
            (!p94_transaction_skip_enable_q ||
             !p94_transaction_tag_exact_q ||
             !p94_transaction_active_tag_match))
            $fatal(1, "P94_EXACT_MASK_WITHOUT_CURRENT_TAG_QUALIFIER");
        if (rst_n && !clear && identity_preload_wr_valid &&
            ((state_q != M_IDLE) || !identity_preload_open_q))
            $fatal(1, "P24_CONV_IDENTITY_PRELOAD_WRITE_OUTSIDE_FRAME");
        if (rst_n && !clear && (state_q == M_OPERATOR_RUN) &&
            current_residual_add_q && !selected_identity_shape_match)
            $fatal(1, "P24_CONV_RESIDUAL_IDENTITY_GEOMETRY_CHANGED");
        if (rst_n && !clear &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            phase_stem_identity_op && (state_q == M_OPERATOR_RUN) &&
            !phase_capture_rows_ready)
            $fatal(1, "P24_CONV_PHASE_IDENTITY_ROW_CERTIFICATE_MISSING");
        if (rst_n && !clear && phase_morph_active_i &&
            (state_q == M_OPERATOR_RUN) &&
            (current_op_q == OP_W'(2)) &&
            (!current_residual_add_q || !current_save_identity_q ||
             (output_channels_mem[current_op_q] != OUTPUT_W'(16))))
            $fatal(1, "P24_CONV_PHASE_OP19_ROLE_CHANGED");
        if (rst_n && !clear && phase_morph_active_i &&
            (state_q == M_OPERATOR_RUN) &&
            (current_op_q == OP_W'(4)) &&
            (!current_residual_add_q || current_save_identity_q ||
             (output_channels_mem[current_op_q] != OUTPUT_W'(16))))
            $fatal(1, "P24_CONV_PHASE_OP21_ROLE_CHANGED");
    end
    // synthesis translate_on
`endif

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk)
        if (rst_n && !clear && (ENABLE_OP05_P24P8_E32 == 0) &&
            (state_q == M_E32_TAIL_DRAIN))
            $fatal(1, "DISABLED_E32_STATE_REACHED");
    // synthesis translate_on
`endif
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if(rst_n && !clear) begin
        if(g4_write_count_match_q !==
           (g4_write_records_q == g4_expected_records_q))
            $fatal(1,"G4_WRITE_COUNT_CERTIFICATE");
        if(g4_commit_count_match_q !==
           (g4_commit_records_q == g4_expected_records_q))
            $fatal(1,"G4_COMMIT_COUNT_CERTIFICATE");
    end
    // synthesis translate_on
`endif

endmodule

// Standalone transport and retirement research is appended to keep the
// production file list stable; it is compiled out unless explicitly enabled.
`timescale 1ns/1ps
// Research transport for borrowing a second P24 engine. Not integrated into
// the production accelerator. Both FIFOs use registered occupancy credit;
// READY never depends on the peer's VALID or either downstream READY.
module v8_p24_lockstep_request_join #(
 parameter integer DATA_W=21, DEPTH=4,
 parameter integer PTR_W=$clog2(DEPTH),COUNT_W=$clog2(DEPTH+1)
)(input logic clk,rst_n,clear,
 input logic a_valid,output wire a_ready,input logic[DATA_W-1:0] a_data,
 input logic b_valid,output wire b_ready,input logic[DATA_W-1:0] b_data,
 output wire out_valid,input logic out_ready,output wire[DATA_W-1:0] out_data,
 output logic fault,output wire quiescent);
 (* ram_style="distributed" *) logic[DATA_W-1:0] amem[0:DEPTH-1],bmem[0:DEPTH-1];
 logic[PTR_W-1:0] aw,ar,bw,br;
 logic[COUNT_W-1:0] ac,bc;
 wire live=rst_n&&!clear&&!fault;
 wire both=(ac!=0)&&(bc!=0);
 wire match=(amem[ar]==bmem[br]);
 assign a_ready=live&&(ac<DEPTH);
 assign b_ready=live&&(bc<DEPTH);
 assign out_valid=live&&both&&match;
 assign out_data=amem[ar];
 assign quiescent=(ac==0)&&(bc==0)&&!fault;
 wire ap=a_valid&&a_ready,bp=b_valid&&b_ready,pop=out_valid&&out_ready;
 always_ff @(posedge clk)begin
  if(ap)amem[aw]<=a_data;
  if(bp)bmem[bw]<=b_data;
  if(!rst_n||clear)begin aw<=0;ar<=0;bw<=0;br<=0;ac<=0;bc<=0;fault<=0;end
  else begin
   if(live&&both&&!match)fault<=1;
   if(ap)aw<=aw+1'b1;if(bp)bw<=bw+1'b1;
   if(pop)begin ar<=ar+1'b1;br<=br+1'b1;end
   case({ap,pop})2'b10:ac<=ac+1'b1;2'b01:ac<=ac-1'b1;default:;endcase
   case({bp,pop})2'b10:bc<=bc+1'b1;2'b01:bc<=bc-1'b1;default:;endcase
  end
 end
 initial if(DEPTH<2 || (DEPTH&(DEPTH-1))!=0)$fatal(1,"JOIN_DEPTH_POWER_OF_TWO");
endmodule

// One payload store with independent retirement cursors. A slot is reused
// only after BOTH consumers have retired it, so a stalled consumer retains
// its original data even when the other consumer runs ahead.
module v8_p24_broadcast_fifo #(
 parameter integer DATA_W=346,DEPTH=4,
 parameter integer PTR_W=$clog2(DEPTH),COUNT_W=$clog2(DEPTH+1)
)(input logic clk,rst_n,clear,
 input logic in_valid,output wire in_ready,input logic[DATA_W-1:0] in_data,
 output wire a_valid,input logic a_ready,output wire[DATA_W-1:0] a_data,
 output wire b_valid,input logic b_ready,output wire[DATA_W-1:0] b_data,
 output wire quiescent);
 (* ram_style="distributed" *) logic[DATA_W-1:0] payload[0:DEPTH-1];
 logic[PTR_W-1:0] wp,ar,br;
 logic[COUNT_W-1:0] ac,bc;
 wire live=rst_n&&!clear;
 assign in_ready=live&&(ac<DEPTH)&&(bc<DEPTH);
 assign a_valid=live&&(ac!=0);assign b_valid=live&&(bc!=0);
 assign a_data=payload[ar];assign b_data=payload[br];
 assign quiescent=(ac==0)&&(bc==0);
 wire push=in_valid&&in_ready,ap=a_valid&&a_ready,bp=b_valid&&b_ready;
 always_ff @(posedge clk)begin
  if(push)payload[wp]<=in_data;
  if(!rst_n||clear)begin wp<=0;ar<=0;br<=0;ac<=0;bc<=0;end
  else begin
   if(push)wp<=wp+1'b1;if(ap)ar<=ar+1'b1;if(bp)br<=br+1'b1;
   case({push,ap})2'b10:ac<=ac+1'b1;2'b01:ac<=ac-1'b1;default:;endcase
   case({push,bp})2'b10:bc<=bc+1'b1;2'b01:bc<=bc-1'b1;default:;endcase
  end
 end
 initial if(DEPTH<2 || (DEPTH&(DEPTH-1))!=0)$fatal(1,"FORK_DEPTH_POWER_OF_TWO");
endmodule

`timescale 1ns/1ps
// Research-only: lossless adjacent-channel P24 retirement without a frame spool.
// Existing per-operator result FIFOs retain the unselected stream. Every
// accepted pair retires MAIN(position), TAIL(position), then advances position.
// Clear is an explicit transaction abort; no payload register needs reset.
module v8_p24_pair_result_merge #(
 parameter integer DATA_W=1206, POS_W=14, BASE_W=10, TAG_W=16
)(input logic clk,rst_n,clear,
 input logic start_valid, output wire start_ready,
 input logic[POS_W:0] cfg_positions,
 input logic[BASE_W-1:0] cfg_a_base,cfg_b_base,
 input logic[TAG_W-1:0] cfg_a_tag,cfg_b_tag,
 input logic a_valid, output wire a_ready,
 input logic[POS_W-1:0] a_position,
 input logic[BASE_W-1:0] a_base,input logic[TAG_W-1:0] a_tag,
 input logic[DATA_W-1:0] a_data,
 input logic b_valid, output wire b_ready,
 input logic[POS_W-1:0] b_position,
 input logic[BASE_W-1:0] b_base,input logic[TAG_W-1:0] b_tag,
 input logic[DATA_W-1:0] b_data,
 output wire out_valid,input logic out_ready,
 output logic[POS_W-1:0] out_position,
 output logic[BASE_W-1:0] out_base,output logic[TAG_W-1:0] out_tag,
 output logic[DATA_W-1:0] out_data,output logic out_tail,
 output logic busy,done,fault,output wire quiescent);
 logic selected_tail,accepted_all,output_valid_q,last_q;
 logic[POS_W-1:0] position_q,last_position_q;
 logic[BASE_W-1:0] a_base_q,b_base_q;
 logic[TAG_W-1:0] a_tag_q,b_tag_q;
 wire live=rst_n&&!clear;
 wire space=!output_valid_q||out_ready;
 wire selected_valid=selected_tail?b_valid:a_valid;
 wire metadata_ok=selected_tail ?
   ((b_position==position_q)&&(b_base==b_base_q)&&(b_tag==b_tag_q)) :
   ((a_position==position_q)&&(a_base==a_base_q)&&(a_tag==a_tag_q));
 wire accepting=live&&busy&&!fault&&!accepted_all;
 assign a_ready=accepting&&!selected_tail&&space&&metadata_ok;
 assign b_ready=accepting&& selected_tail&&space&&metadata_ok;
 wire take=(a_valid&&a_ready)||(b_valid&&b_ready);
 assign out_valid=live&&output_valid_q;
 assign start_ready=live&&!busy&&!output_valid_q&&!fault;
 assign quiescent=!busy&&!output_valid_q&&!fault;
 always_ff @(posedge clk)begin
  if(!rst_n||clear)begin
   busy<=0;done<=0;fault<=0;selected_tail<=0;accepted_all<=0;
   output_valid_q<=0;position_q<=0;last_position_q<=0;last_q<=0;
  end else begin
   done<=0;
   if(out_valid&&out_ready)begin
    output_valid_q<=0;
    if(last_q)begin busy<=0;done<=1;end
   end
   if(start_valid&&start_ready)begin
    if(cfg_positions==0 || cfg_positions>(2**POS_W) ||
       cfg_a_base==cfg_b_base || cfg_a_tag==cfg_b_tag)fault<=1;
    else begin
     busy<=1;selected_tail<=0;accepted_all<=0;position_q<=0;
     last_position_q<=POS_W'(cfg_positions-1'b1);
     a_base_q<=cfg_a_base;b_base_q<=cfg_b_base;
     a_tag_q<=cfg_a_tag;b_tag_q<=cfg_b_tag;
    end
   end
   if(accepting&&selected_valid&&!metadata_ok)fault<=1;
   if(take)begin
    output_valid_q<=1;out_position<=position_q;out_tail<=selected_tail;
    out_base<=selected_tail?b_base:a_base;
    out_tag<=selected_tail?b_tag:a_tag;
    out_data<=selected_tail?b_data:a_data;
    last_q<=selected_tail&&(position_q==last_position_q);
    selected_tail<=!selected_tail;
    if(selected_tail)begin
     if(position_q==last_position_q)accepted_all<=1;
     else position_q<=position_q+1'b1;
    end
   end
  end
 end
endmodule
