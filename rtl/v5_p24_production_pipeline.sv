`timescale 1ns/1ps

// Standalone P24 board production data-plane.
//
// A single physical 64-bit HP0 read channel is shared by three phase-static
// logical readers:
//
//   level 0: Stem record512 adapter <-> Conv compact-weight service
//   level 1: level-0 output          <-> Transformer compact-weight reader
//
// The enclosing phase machine changes either owner request only after the
// retiring source is quiescent.  The owner muxes additionally lock accepted
// AXI transactions through the matching accepted RLAST, so an owner request
// can never redirect an in-flight response.
//
// This is intentionally a new board boundary.  It does not alter the legacy
// production baseline and it does not insert activation DDR traffic between
// the Conv and Transformer cores.
//
// Current board-control limits are explicit: there is no autonomous DDR/core
// watchdog in this module, so the host must impose a timeout and hard-reset a
// stalled run.  A failed cold Stem-parameter preload also requires hard reset
// before retry because the resident Stem weight cursor is hard-reset-only.
module v5_p24_production_pipeline #(
    parameter integer ATTENTION_LANES = 8,
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer AXI_ADDR_W = 32,
    parameter integer PE_COUNT = 24,
    parameter integer SHARE_COMPUTE_FABRIC = 1,
    // The fixed Stage1/2 descriptor graph proves every saved residual identity
    // remains inside signed12.  This production default releases forty BRAM36
    // tiles while retaining the signed16 external transaction ABI.
    parameter integer USE_SIGNED12_IDENTITY = 1,
    // Canonical production path uses the routed/board-retained
    // geometry-adaptive DW8 payload.  Values 2/4 remain available only for
    // explicit ablation builds with their matching payload manifests.
    parameter integer CONV_DW_TAPS_PER_PE = 8,
    // The residual identity path has a four-cycle round trip.  Four elastic
    // input slots keep the producer at II=1 without changing arithmetic.
    parameter integer CONV_RESULT_JOIN_INPUT_FIFO_DEPTH = 4,
    // Production enables one 112-row Stem execution and leases the existing
    // provider/identity/stripe BRAMs across all seven Stage1 stripes.  Set to
    // zero for the strict historical seven-Stem ablation build.
    parameter integer ENABLE_PHASE_MORPH_STEM = 1,
    // Exact receptive-field contraction is default-off at every reusable RTL
    // boundary. The production build selects it explicitly after
    // its arithmetic-equivalent full-chain ablation has passed.
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    // Default-off row-commit overlap option. It changes scheduling only;
    // all MultiSpike0..4 arithmetic and resident layouts remain unchanged.
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 0,
    // Stem arithmetic issue width is retained at one tap by default until
    // the explicit four-tap implementation passes routed/JTAG acceptance.
    parameter integer STEM_TAPS_PER_CYCLE = 1,
    parameter integer STEM_NATIVE_INPUT_DSP = 0,
    parameter integer ENABLE_DEDICATED_CONV_REPLAY = 0,
    parameter integer ENABLE_PAIRED_CONV_BORROW = 0,
    // Compile Transformer direct arithmetic only; Conv retains exact F23.
    // Existing runtime algorithm hints remain gated by compile capabilities.
    parameter integer ENABLE_DEDICATED_TF_DIRECT_ONLY = 0,
    // Exact registered product mapping; no extra arithmetic pipeline stage.
    parameter integer ENABLE_FULL_NATIVE_CONV_PRODUCT = 1,
    // -1 preserves the selected legacy half/full mapping.
    parameter integer CONV_NATIVE_PRODUCT_PE_COUNT = -1,
    parameter integer TF_PRIVATE_SPATIAL_LANES = 2,
    parameter bit ENABLE_TF_RESULT_LOOKAHEAD = 1'b1,
    // Exact activation-group masks are generated inside the resident Conv
    // provider and consumed before payload/weight/PE issue.
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    // Production attention features. Both remain independently
    // selectable so routed ablation bitstreams use the same module chain.
    parameter integer ENABLE_JOINT_SUPPORT_SKIP = 0,
    parameter integer ENABLE_CONTEXT_TILE_FUSION = 1,
    // Exact certificate capture and output-slot retirement can each share the
    // edge with the following request.  Defaults are the full-chain winners.
    parameter integer ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 1,
    parameter integer ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 1,
    // Global ablation controls.  G2 reuses exact event support captured when
    // Transformer activations become resident; G3 overlaps lifetime-local
    // operand retirement with the following resident compute group.
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 1,
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 1,
    parameter integer ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 0,
    // Separate raw Stem lease and two resident stripe generations.
    parameter integer ENABLE_PHASE_G4_DUAL_BUFFER = 0,
    parameter integer ENABLE_LOAN_WEIGHT_PREFETCH = 0,
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    // Allow the continuous scheduler to prestart the next private Conv/Stem
    // child at the earliest certified Q/K/V boundary.  Default-off keeps the
    // signed release profile and frozen P82 two-image contract unchanged.
    parameter integer ENABLE_EARLY_CONV_PRESTART = 1,
    parameter integer ENABLE_INTER_IMAGE_PIPELINE = 1,
    parameter integer STATIC_SHARED_ARRAY = 1,
    parameter integer ENABLE_WINOGRAD_F23 = 1,
    parameter integer ENABLE_CONV_DUAL_POSITION = 1,
    // Continuous campaigns arbitrate HP0 at accepted-burst boundaries instead
    // of reserving the whole port for one compute phase.  Telemetry remains a
    // separate synthesis knob because its five 64-bit incrementers are not on
    // the functional path and are expensive in the 200 MHz profile.
    parameter integer ENABLE_HP0_TELEMETRY = 1,
    // Two ordered requests with the fixed production AXI ID hide HP0 command
    // and DDR first-beat latency without buffering or reordering payload data.
    // Reusable leaf modules retain a release-compatible default of one.
    parameter integer HP0_MAX_OUTSTANDING_BURSTS = 2,

    parameter logic [63:0] STEM_WEIGHT_BASE_ADDR =
        64'h0000_0000_1f04_0000,
    parameter logic [63:0] STEM_BIAS_BASE_ADDR =
        64'h0000_0000_1f04_1000,
    parameter logic [63:0] CONV_WEIGHT_BASE_ADDR =
        64'h0000_0000_2000_0000,
    parameter logic [63:0] CONV_BIAS_BASE_ADDR =
        64'h0000_0000_201f_c000,
    parameter logic [63:0] TRANSFORMER_WEIGHT_BASE_ADDR =
        64'h0000_0000_2020_0000,
    parameter logic [63:0] TRANSFORMER_BIAS_BASE_ADDR =
        64'h0000_0000_2080_0000,

    // Production defaults are fixed.  Smaller values are exposed only so a
    // short board-boundary smoke can exercise the resident preload plumbing.
    parameter integer IMAGE_RECORDS = 3136,
    parameter integer STEM_WEIGHT_RECORDS = 49,
    parameter integer STEM_BIAS_RECORDS = 2,
    parameter integer MAX_CAMPAIGN_IMAGES = 16,
    parameter integer STREAM_MAX_CAMPAIGN_IMAGES = 65534,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter integer ENABLE_R7_POSTPROCESS_HOLD = 0,
    parameter integer ENABLE_R9_DSP_PAIR = 1,
    parameter integer ENABLE_R8_ZERO_HOLD = 1
)(
    input  logic clk,
    input  logic rst_n,

    input  logic clear,
    output logic clear_ready,
    input  logic start_valid,
    output logic start_ready,
    input  logic [31:0] start_nonce,
    input  logic [63:0] image_base_addr,

    // Fixed two-image production batch.  Both image bases and the generation
    // are sampled atomically with start_nonce on the accepted start edge.
    input  logic [63:0] image_base_addr1,
    input  logic [7:0] batch_generation,

    // Reset-default-off V8 direct-pipeline campaign controls.  When disabled,
    // the inherited two explicit image bases and P82 cycle contract are used.
    // When enabled, every accepted LOAD consumes the next registered address
    // in the base-plus-stride recurrence; context never selects an address.
    input  logic continuous_mode,
    input  logic stream_ring_mode = 1'b0,
    input  logic [31:0] stream_write_seq = 32'd0,
    input  tri1 [5:0] winograd_layer_enable,
    input  tri0 [3:0] wino_abl_ctrl,    // [2:0] convolution ablation, [3] Transformer weights on the shared port
    input  tri1 tf_support_full_positions,
    input  logic [15:0] campaign_image_count,
    input  logic [63:0] image_stride,
    input  logic [63:0] campaign_last_image_base,
    output logic [31:0] stream_starve_cycles,
    output logic [15:0] stream_next_load_index,

    output logic [31:0] run_nonce,
    output logic [31:0] done_nonce,
    output logic busy,
    output logic done,
    output logic fault,
    output logic [3:0] phase,
    output logic [3:0] core_state,
    output logic [15:0] fault_code,
    output logic [31:0] status,

    output logic result_valid,
    input  logic result_ready,
    output logic top1_valid,
    output logic [9:0] top1_index,
    output logic signed [31:0] top1_logit_q6,
    output logic top5_valid,
    output logic [49:0] top5_indices,
    output logic signed [159:0] top5_logits,

    // In batch mode result_valid emits two ordered Top5 tokens.  The identity
    // tuple is held with the payload under backpressure.  Legacy mode drives
    // the new identity fields to zero and retains its original result ABI.
    output logic result_context_ordinal,
    output logic [7:0] result_generation,
    output logic [3:0] result_tag,
    output logic [15:0] result_image_index,
    output logic result_physical_context,

    // Fixed dual-image scheduler/accounting evidence.
    output logic [8:0] logical_retires,
    output logic [3:0] physical_load_launches,
    output logic [3:0] physical_load_completions,
    output logic [3:0] physical_command_launches,
    output logic [3:0] physical_command_completions,
    output logic [2:0] p4_launches,
    output logic [2:0] p4_completions,
    output logic [1:0] batch_results_emitted,
    output logic [63:0] scheduler_cycles,
    output logic pipeline_quiescent,
    output logic pipeline_idle_quiescent,

    // Native-width V8 evidence.  The inherited narrow outputs above remain
    // low-bit compatibility views for the frozen board ABI.
    output logic campaign_continuous_mode,
    output logic campaign_compute_done,
    output logic [15:0] campaign_active_image_count,
    output logic [1:0] campaign_result_fifo_level,
    output logic [15:0] logical_retires_full,
    output logic [15:0] physical_load_launches_full,
    output logic [15:0] physical_load_completions_full,
    output logic [7:0] physical_command_launches_full,
    output logic [7:0] physical_command_completions_full,
    output logic [7:0] p4_launches_full,
    output logic [7:0] p4_completions_full,
    output logic [15:0] batch_results_emitted_full,

    // Board-visible cycle accounting.  total_cycles stops on entry to
    // RESULT, so host/JTAG backpressure is reported separately.
    output logic [63:0] total_cycles,
    output logic [63:0] preload_phase_cycles,
    output logic [63:0] owner_phase_cycles,
    output logic [63:0] fullchain_phase_cycles,
    output logic [63:0] result_wait_cycles,
    output logic [63:0] conv_segment_cycles,
    output logic [63:0] handoff_segment_cycles,
    output logic [63:0] transformer_segment_cycles,
    output logic [63:0] conv_reported_cycles,
    output logic [63:0] stem_cycles,
    output logic [63:0] conv_replay_cycles,
    output logic [63:0] crop_cycles,
    output logic [63:0] repacker_cycles,
    output logic [63:0] transformer_reported_cycles,

    // Independent read-only diagnostic bank; the legacy phase outputs retain
    // their historical per-command semantics for existing collectors.
    output wire [511:0] campaign_diag_words,
    output wire [31:0] campaign_diag_status,

    // DDR/residency evidence.
    output logic stem_static_loaded,
    output logic [63:0] stem_ddr_commands,
    output logic [63:0] stem_ddr_responses,
    output logic [63:0] stem_image_records_loaded,
    output logic [63:0] stem_weight_records_loaded,
    output logic [63:0] stem_bias_records_loaded,
    output logic [63:0] conv_weight_tiles,
    output logic [63:0] conv_weight_axi_bursts,
    output logic [63:0] conv_weight_axi_beats,
    output logic [63:0] conv_activation_ddr_requests,
    output logic [63:0] transformer_activation_ddr_requests,
    output logic [63:0] transformer_legacy_ddr_requests,

    // Physical HP0 read-channel observability.
    output logic hp_owner_conv,
    output logic hp_owner_transformer,
    output logic hp_transaction_outstanding,
    output logic [63:0] hp_owner_switches,
    output logic [63:0] hp_owner_wait_cycles,
    output logic [63:0] hp_ar_transactions,
    output logic [63:0] hp_r_beats,
    output logic [63:0] hp_response_errors,
    // Read-only scheduler telemetry.  This is the actual shared-compute loan
    // grant, not merely a speculative opportunity or Conv demand request.
    // The board shell edge-counts it without feeding anything back into the
    // data plane.
    output logic inter_image_attention_loan_active,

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

    // Second read port (HP1): Transformer weights
    output logic [AXI_ADDR_W-1:0] m_axi_tf_araddr,
    output logic [7:0] m_axi_tf_arlen,
    output logic [2:0] m_axi_tf_arsize,
    output logic [1:0] m_axi_tf_arburst,
    output logic m_axi_tf_arvalid,
    input  logic m_axi_tf_arready,
    input  logic [63:0] m_axi_tf_rdata,
    input  logic [1:0] m_axi_tf_rresp,
    input  logic m_axi_tf_rvalid,
    input  logic m_axi_tf_rlast,
    output logic m_axi_tf_rready
);
    typedef enum logic [3:0] {
        P_IDLE                       = 4'd0,
        P_CLEAR                      = 4'd1,
        P_PRELOAD_START              = 4'd2,
        P_PRELOAD_RUN                = 4'd3,
        P_CONV_OWNER_ACQUIRE         = 4'd4,
        P_FULLCHAIN_START            = 4'd5,
        P_FULLCHAIN_RUN              = 4'd6,
        P_TRANSFORMER_OWNER_RELEASE  = 4'd7,
        P_CONV_OWNER_RELEASE         = 4'd8,
        P_RESULT                     = 4'd9,
        P_BATCH_START                = 4'd10,
        P_BATCH_DISPATCH             = 4'd11,
        P_BATCH_LOAD_RETURN          = 4'd12,
        P_BATCH_COMMAND_RETURN       = 4'd13,
        P_FAULT                      = 4'd15
    } phase_t;

    // Batch image loading is an orthogonal engine.  Keeping it out of the
    // compute phase FSM allows LOAD(i+1) to drain while Q/K/V(i) execute.
    typedef enum logic [1:0] {
        BL_IDLE   = 2'd0,
        BL_START  = 2'd1,
        BL_RUN    = 2'd2,
        BL_RETURN = 2'd3
    } batch_loader_state_t;

    localparam integer CONCURRENT_CONV_HP0 = (ENABLE_DEDICATED_CONV_REPLAY != 0) || (STATIC_SHARED_ARRAY != 0);
    localparam logic [2:0] BATCH_KIND_FRONT   = 3'd0;
    localparam logic [2:0] BATCH_KIND_P4      = 3'd1;
    localparam logic [2:0] BATCH_KIND_SUFFIX  = 3'd2;
    localparam logic [2:0] BATCH_KIND_RESTORE = 3'd3;
    localparam logic [63:0] IMAGE_BYTE_COUNT = IMAGE_RECORDS * 64;
    localparam logic [63:0] IMAGE_BASE_MIN =
        64'h0000_0000_1000_0000;
    localparam logic [63:0] IMAGE_BASE_MAX =
        64'h0000_0000_1f00_0000;

    localparam int B_PP_IDLE                      = 0;
    localparam int B_PP_CLEAR                     = 1;
    localparam int B_PP_PRELOAD_START             = 2;
    localparam int B_PP_PRELOAD_RUN               = 3;
    localparam int B_PP_CONV_OWNER_ACQUIRE        = 4;
    localparam int B_PP_FULLCHAIN_START           = 5;
    localparam int B_PP_FULLCHAIN_RUN             = 6;
    localparam int B_PP_TRANSFORMER_OWNER_RELEASE = 7;
    localparam int B_PP_CONV_OWNER_RELEASE        = 8;
    localparam int B_PP_RESULT                    = 9;
    localparam int B_PP_BATCH_START               = 10;
    localparam int B_PP_BATCH_DISPATCH            = 11;
    localparam int B_PP_BATCH_LOAD_RETURN         = 12;
    localparam int B_PP_BATCH_COMMAND_RETURN      = 13;
    localparam int B_PP_FAULT                     = 14;
    localparam logic [14:0] OH_PP_IDLE = 15'h0001;

    localparam int B_BL_IDLE   = 0;
    localparam int B_BL_START  = 1;
    localparam int B_BL_RUN    = 2;
    localparam int B_BL_RETURN = 3;
    localparam logic [3:0] OH_BL_IDLE = 4'b0001;

    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 24 *)
    logic [14:0] phase_oh_q;
    logic [14:0] phase_oh_d;
    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [3:0] bl_state_oh_q;
    logic [3:0] bl_state_oh_d;
    phase_t phase_q;
    batch_loader_state_t batch_loader_state_q;
    logic local_fault_q;
    logic [15:0] fault_code_q;
    logic [31:0] run_nonce_q;
    logic [31:0] done_nonce_q;

    logic batch_mode_q;
    logic [7:0] batch_generation_q;
    logic [63:0] image_base_addr0_q;
    logic [63:0] image_base_addr1_q;
    logic continuous_mode_q;
    logic stream_ring_mode_q;
    logic [15:0] campaign_image_count_q;
    logic [63:0] image_stride_q;
    logic [63:0] campaign_last_image_base_q;
    logic [15:0] next_load_image_index_q;
    logic [63:0] next_load_image_base_q;
    logic [64:0] next_load_base_plus_stride_q;
    logic next_load_misaligned_q;
    logic next_load_ne_last_base_q;
    logic next_load_stride_oob_q;
    logic next_load_ring_oob_q;
    logic stream_load_credit_ok_q;
    logic [31:0] stream_starve_cycles_q;
    logic next_load_advance_q;
    logic [63:0] active_load_image_base_addr_q;
    logic [15:0] expected_logical_retires_q;
    logic [7:0] expected_commands_q;
    logic [7:0] expected_p4_q;
    logic batch_done_seen_q;
    logic [7:0] active_load_generation_q;
    logic [3:0] active_load_tag_q;
    logic [15:0] active_load_image_index_q;
    logic active_load_context_q;
    logic [2:0] active_command_kind_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic active_command_is_front_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic active_command_is_front_l0_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic active_command_is_transformer_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic active_command_is_restore_q;
    (* extract_enable = "no", keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic phase_l0_batch_win_q;
    (* extract_enable = "no", keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic phase_l0_legacy_win_q;
    logic [15:0] active_command_image_index_q;
    logic active_command_has_next_image_q;
    logic active_command_context_q;
    logic [1:0] active_command_context_mask_q;
    logic [3:0] active_command_tag_q;
    logic [7:0] active_command_generation_q;
    logic [6:0] active_command_first_program_q;
    logic [6:0] active_command_last_program_q;
    logic [7:0] active_command_logical_count_q;
    logic [1:0] active_command_p3_source_q;
    logic active_command_expect_result_q;
    logic active_command_pair_q;
    logic active_command_prestart_next_q;
    logic active_command_prestart_carried_q;
    logic active_command_next_context_q;
    logic active_command_adopt_prestarted_q;

    // A prestarted Conv child is local state, so retain its complete semantic
    // identity beside the one-bit core pending indication.  Adoption is legal
    // only when the later FRONT descriptor matches this certificate exactly.
    logic prestart_cert_valid_q;
    logic [7:0] prestart_cert_generation_q;
    logic [15:0] prestart_cert_image_index_q;
    logic prestart_cert_context_q;
    logic [3:0] prestart_cert_front_tag_q;
    // Identity of the actual Conv child resident in the fullchain.  Unlike the
    // adoption certificate above, this survives FRONT adoption so a late Stem
    // release can still authorize loading the following image into the bank
    // the child has finished reading.
    logic conv_child_cert_valid_q;
    logic [7:0] conv_child_generation_q;
    logic [15:0] conv_child_image_index_q;
    logic conv_child_context_q;
    logic conv_child_was_prestarted_q;
    logic conv_child_release_valid_q;
    logic batch_result_public_q;
    // The host-facing result handshake is committed locally first.  Only this
    // one-bit registered token may pop the scheduler's wide result FIFO on the
    // following cycle, keeping raw physical-fault/READY reductions out of all
    // scheduler result-bank clock enables.
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no" *)
    logic batch_result_commit_q;

    // Same-bitstream batch supervisor channels.
    logic batch_clear_ready;
    logic batch_start_valid;
    logic batch_start_ready;
    logic batch_busy;
    logic batch_compute_done;
    logic batch_done;
    logic [7:0] batch_active_generation;
    logic [15:0] batch_active_image_count;
    logic [15:0] batch_active_image_index;
    logic batch_active_context;
    logic batch_load_valid;
    logic batch_load_ready;
    logic [7:0] batch_load_generation;
    logic [3:0] batch_load_tag;
    logic [15:0] batch_load_image_index;
    logic batch_load_context;
    logic batch_load_done_valid;
    logic batch_load_done_ready;
    logic batch_command_valid;
    logic batch_command_ready;
    logic [7:0] batch_command_generation;
    logic [3:0] batch_command_tag;
    logic [2:0] batch_command_kind;
    logic [15:0] batch_command_image_index;
    logic batch_command_context;
    logic [1:0] batch_command_context_mask;
    logic [6:0] batch_command_first_program;
    logic [6:0] batch_command_last_program;
    logic [7:0] batch_command_logical_count;
    logic [1:0] batch_command_p3_source;
    logic batch_command_expect_result;
    logic batch_command_pair;
    logic batch_command_prestart_next;
    logic batch_command_next_context;
    logic batch_command_adopt_prestarted;
    logic batch_command_done_valid;
    logic batch_command_done_ready;
    logic batch_result_valid;
    logic batch_result_ready;
    logic [7:0] batch_result_generation;
    logic [3:0] batch_result_tag;
    logic [15:0] batch_result_image_index;
    logic batch_result_context;
    logic [49:0] batch_result_top5_classes;
    logic signed [159:0] batch_result_top5_scores;
    logic batch_protocol_fault;
    logic [7:0] batch_fault_code;
    logic [2:0] batch_scheduler_state;
    logic [2:0] batch_active_step;
    logic [15:0] batch_logical_retires;
    logic [15:0] batch_physical_load_launches;
    logic [15:0] batch_physical_load_completions;
    logic [7:0] batch_physical_command_launches;
    logic [7:0] batch_physical_command_completions;
    logic [7:0] batch_p4_launches;
    logic [7:0] batch_p4_completions;
    logic [15:0] batch_results_emitted_i;
    logic [31:0] batch_early_prestart_commands;
    logic [31:0] batch_suffix_prestart_commands;
    logic [1:0] batch_result_fifo_level;
    logic [63:0] batch_scheduler_cycles;
    logic [31:0] unused_batch_rejected_starts;
    logic [31:0] unused_batch_rejected_loads;
    logic [31:0] unused_batch_rejected_commands;

    // START crosses two explicit non-bypass boundaries.  The AXI-Lite shell
    // owns the first held-valid slot; this local slot captures that tuple and
    // commits it one cycle later from registered fault/control state.  This
    // prevents the live child-fault reduction from flowing through
    // start_ready/start_fire into the complete pipeline control bank.
    logic start_capture_fire;
    logic start_fire;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic start_stage_valid_q;
    logic [31:0] start_stage_nonce_q;
    logic [63:0] start_stage_image_base_addr_q;
    logic [63:0] start_stage_image_base_addr1_q;
    logic [7:0] start_stage_batch_generation_q;
    logic start_stage_continuous_mode_q;
    logic start_stage_stream_ring_mode_q;
    logic [15:0] start_stage_effective_campaign_count_q;
    logic [63:0] start_stage_image_stride_q;
    logic [63:0] start_stage_campaign_last_image_base_q;
    logic start_stage_config_valid_q;
    logic clear_fire;
    logic phase_clear_fire;
    logic internal_clear;
    (* keep = "true", max_fanout = 32 *) logic internal_clear_q;
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic internal_clear_preloader_q;
    logic internal_clear_guard_q;
    logic internal_clear_complete;
    logic all_clear_ready;
    logic host_terminal_phase;
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic host_quiescent_cert_q;
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic counter_reset_pending_q;
    logic count_total;
    logic count_preload;
    logic count_owner;
    logic count_fullchain;

    // Stem preloader logical record interface.
    logic preloader_clear_ready;
    logic preloader_start_valid;
    logic preloader_start_ready;
    logic preloader_busy;
    logic preloader_done;
    logic preloader_fault;
    logic preloader_cold_load;
    logic preloader_rd_cmd_valid;
    logic preloader_rd_cmd_ready;
    logic preloader_rd_cmd_ready_raw;
    logic preloader_adapter_cmd_valid;
    logic preloader_record_pause_q;
    logic preloader_record_grandfather_q;
    logic preloader_record_issue_enable;
    logic [63:0] preloader_rd_cmd_addr;
    logic [15:0] preloader_rd_cmd_bytes;
    logic preloader_rd_rsp_valid;
    logic [511:0] preloader_rd_rsp_data;
    logic preloader_rd_rsp_error;
    logic preloader_rd_outstanding;
    logic [63:0] unused_preloader_cycles;
    logic [63:0] unused_image_words;
    logic [63:0] unused_stem_weight_words;
    logic [63:0] unused_stem_bias_values;

    logic stem_image_wr_valid;
    logic stem_image_wr_ready;
    logic [15:0] stem_image_wr_addr;
    logic [29:0] stem_image_wr_data;
    logic stem_weight_wr_valid;
    logic stem_weight_wr_ready;
    logic [9:0] stem_weight_wr_addr;
    logic [29:0] stem_weight_wr_data;
    logic stem_bias_wr_valid;
    logic stem_bias_wr_ready;
    logic [3:0] stem_bias_wr_addr;
    logic signed [47:0] stem_bias_wr_data;

    // Stem record512 adapter AXI64 endpoint.
    logic stem_adapter_fault;
    logic [AXI_ADDR_W-1:0] stem_axi_araddr;
    logic [7:0] stem_axi_arlen;
    logic [2:0] stem_axi_arsize;
    logic [1:0] stem_axi_arburst;
    logic stem_axi_arvalid;
    logic stem_axi_arready;
    logic [63:0] stem_axi_rdata;
    logic [1:0] stem_axi_rresp;
    logic stem_axi_rvalid;
    logic stem_axi_rlast;
    logic stem_axi_rready;

    // Conv compact weight service and endpoint.
    logic core_conv_request_valid;
    logic core_conv_request_ready;
    logic [4:0] core_conv_request_op;
    logic [4:0] core_conv_request_tile;
    logic [8:0] core_conv_request_output_base;
    logic [4:0] core_conv_request_output_count;
    logic [7:0] core_conv_request_group_count;
    logic [15:0] core_conv_request_tag;
    logic conv_service_request_valid;
    logic conv_service_request_ready;
    logic conv_weight_data_valid;
    logic conv_weight_data_ready;
    logic [63:0] conv_weight_data;
    logic conv_weight_data_last;
    logic conv_bias_data_valid;
    logic conv_bias_data_ready;
    logic [63:0] conv_bias_data;
    logic conv_bias_data_last;
    logic conv_service_busy;
    logic conv_service_done;
    logic conv_service_fault;
    logic [15:0] conv_service_active_tag;
    logic [63:0] conv_service_accepted_tiles;
    logic [63:0] conv_service_completed_tiles;
    logic [63:0] conv_service_weight_beats;
    logic [63:0] conv_service_bias_beats;
    logic [63:0] conv_service_axi_commands;
    logic [63:0] conv_service_axi_bursts;
    logic [63:0] conv_service_axi_beats;
    logic [63:0] conv_service_backpressure;
    logic [63:0] conv_service_plan_cycles;
    logic [AXI_ADDR_W-1:0] conv_axi_araddr;
    logic [7:0] conv_axi_arlen;
    logic [2:0] conv_axi_arsize;
    logic [1:0] conv_axi_arburst;
    logic conv_axi_arvalid;
    logic conv_axi_arready;
    logic [63:0] conv_axi_rdata;
    logic [1:0] conv_axi_rresp;
    logic conv_axi_rvalid;
    logic conv_axi_rlast;
    logic conv_axi_rready;

    // Fullchain and Transformer AXI endpoint.
    logic core_clear_ready;
    logic core_start_valid;
    logic core_start_ready;
    logic core_conv_prestart_valid;
    logic core_conv_prestart_ready;
    logic core_conv_prestart_pending;
    logic core_conv_stem_input_released;
    logic core_conv_compute_loan_active;
    logic core_conv_parallel_weight_active;
    wire core_conv_weight_access_active = core_conv_compute_loan_active ||
                                          core_conv_parallel_weight_active;

    logic core_transformer_private_linear_active;
    // Phase-owner arbitration consumes a one-cycle certificate rather than
    // the raw fullchain loan decode.  The raw signal still gates every Conv
    // payload/AXI handshake below, so this register cannot authorize work; it
    // only breaks the shared-owner -> loan -> owner-request feedback cone.
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no" *)
    logic core_conv_compute_loan_control_q;
    logic core_prestart_required;
    logic core_prestart_satisfied;
    logic batch_adopt_prestarted_ready;
    logic core_result_valid;
    logic core_result_ready;
    logic [9:0] core_top1_index;
    logic signed [31:0] core_top1_logit;
    logic core_top5_valid;
    logic core_top5_ready;
    logic [49:0] core_top5_indices;
    logic signed [159:0] core_top5_logits;
    logic core_busy;
    logic core_done;
    logic core_done_ready;
    logic [2:0] core_done_kind;
    logic core_done_context;
    logic [3:0] core_done_tag;
    logic [7:0] core_done_generation;
    logic [7:0] core_done_logical_count;
    logic core_fault;
    logic [3:0] core_inference_state;
    logic [63:0] core_total_cycles;
    logic [63:0] unused_restore_segment_cycles;
    logic [AXI_ADDR_W-1:0] transformer_axi_araddr;
    logic [7:0] transformer_axi_arlen;
    logic [2:0] transformer_axi_arsize;
    logic [1:0] transformer_axi_arburst;
    logic transformer_axi_arvalid;
    logic transformer_axi_arready;
    logic [63:0] transformer_axi_rdata;
    logic [1:0] transformer_axi_rresp;
    logic transformer_axi_rvalid;
    logic transformer_axi_rlast;
    logic transformer_axi_rready;

    logic top1_captured_q;
    logic top5_captured_q;
    logic core_done_seen_q;
    logic [9:0] top1_index_q;
    logic signed [31:0] top1_logit_q;
    logic [49:0] top5_indices_q;
    logic signed [159:0] top5_logits_q;
    logic core_top1_fire;
    logic core_top5_fire;
    logic core_completion_return;

    // Level-0 owner mux: Stem record adapter versus Conv compact service.
    logic level0_compact_owner_req;
    logic level0_legacy_release_safe;
    logic level0_compact_release_safe;
    logic level0_owner_compact;
    logic level0_compact_grant;
    logic level0_switch_pending;
    logic level0_transaction_outstanding;
    logic level0_fault;
    logic level0_clear_ready;
    logic [63:0] level0_owner_switches;
    logic [63:0] level0_owner_wait_cycles;
    logic [63:0] level0_ar_transactions;
    logic [63:0] level0_r_beats;
    logic [63:0] level0_response_errors;
    logic [AXI_ADDR_W-1:0] level0_axi_araddr;
    logic [7:0] level0_axi_arlen;
    logic [2:0] level0_axi_arsize;
    logic [1:0] level0_axi_arburst;
    logic level0_axi_arvalid;
    logic level0_axi_arready;
    logic [63:0] level0_axi_rdata;
    logic [1:0] level0_axi_rresp;
    logic level0_axi_rvalid;
    logic level0_axi_rlast;
    logic level0_axi_rready;

    // Level-1 owner mux: level-0 output versus Transformer direct reader.
    logic level1_compact_owner_req;
    logic level1_legacy_release_safe;
    logic level1_compact_release_safe;
    logic level1_owner_compact;
    logic level1_compact_grant;
    logic level1_switch_pending;
    logic level1_transaction_outstanding;
    logic level1_fault;
    logic level1_clear_ready;
    wire tf_shared_port = wino_abl_ctrl[3];            // latched per batch by the AXI-Lite shell
    logic sh_tf_arready, sh_tf_rlast, sh_tf_rvalid, sh_clear_ready, sh_fault;
    logic [63:0] sh_tf_rdata; logic [1:0] sh_tf_rresp;
    logic own_tf_arready, own_tf_rlast, own_tf_rvalid, own_clear_ready, own_fault, own_issue_pending, own_outstanding;
    logic [63:0] own_tf_rdata; logic [1:0] own_tf_rresp;
    wire tf_port_busy = own_issue_pending || own_outstanding || m_axi_tf_arvalid || m_axi_tf_rvalid;
    logic [63:0] level1_owner_switches;
    logic [63:0] level1_owner_wait_cycles;
    logic [63:0] level1_ar_transactions;
    logic [63:0] level1_r_beats;
    logic [63:0] level1_response_errors;
    logic level0_arb_issue_pending;
    logic level0_arb_issue_owner_loader;
    logic [7:0] level0_arb_issue_tag;
    logic level0_arb_transaction_outstanding;
    logic level0_arb_transaction_owner_loader;
    logic [7:0] level0_arb_transaction_tag;
    logic [8:0] level0_arb_beats_remaining;
    logic [7:0] level0_arb_loader_age;
    logic [7:0] level0_arb_fault_code;
    logic level0_arb_weight_done_valid;
    logic [7:0] level0_arb_weight_done_tag;
    logic level0_arb_weight_done_error;
    logic level0_arb_weight_done_canceled;
    logic level0_arb_loader_done_valid;
    logic [7:0] level0_arb_loader_done_tag;
    logic level0_arb_loader_done_error;
    logic level0_arb_loader_done_canceled;
    logic level0_arb_last_owner_loader_q;
    logic level0_arb_owner_seen_q;

    logic level1_arb_issue_pending;
    logic level1_arb_issue_owner_loader;
    logic [7:0] level1_arb_issue_tag;
    logic level1_arb_transaction_outstanding;
    logic level1_arb_transaction_owner_loader;
    logic [7:0] level1_arb_transaction_tag;
    logic [8:0] level1_arb_beats_remaining;
    logic [7:0] level1_arb_loader_age;
    logic [7:0] level1_arb_fault_code;
    logic level1_arb_weight_done_valid;
    logic [7:0] level1_arb_weight_done_tag;
    logic level1_arb_weight_done_error;
    logic level1_arb_weight_done_canceled;
    logic level1_arb_loader_done_valid;
    logic [7:0] level1_arb_loader_done_tag;
    logic level1_arb_loader_done_error;
    logic level1_arb_loader_done_canceled;
    logic level1_arb_last_owner_loader_q;
    logic level1_arb_owner_seen_q;

    logic raw_child_fault_event;
    logic child_fault_event;
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic child_fault_event_q;
    logic phase_protocol_fault;
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic phase_protocol_fault_event_q;
    logic [15:0] phase_protocol_fault_code_q;
    logic control_fault_active;
    logic fail_stop_fault;
    logic phase_start_owner_fault;
    logic phase_conv_owner_fault;
    logic phase_transformer_accept_fault;
    logic phase_cross_owner_fault;
    logic phase_late_preload_fault;
    logic phase_activation_ddr_fault;
    logic batch_completion_identity_fault;
    logic batch_completion_tuple_fault;
    logic batch_completion_certificate_fault;
    logic active_command_tuple_valid;
    logic [1:0] active_command_context_onehot;
    logic active_fault_event;
    logic [15:0] selected_fault_code;
    logic [15:0] phase_protocol_fault_code;
    logic active_command_is_front;
    logic active_command_is_transformer;
    logic active_command_is_restore;
    logic batch_core_owner_ready;
    logic core_done_fire;
    logic core_start_fire;
    logic core_prestart_fire;

    logic diag_campaign_active_q;
    logic [63:0] diag_total_snapshot_q;
    wire diag_finish = diag_campaign_active_q && !count_total &&
                       !counter_reset_pending_q;
    wire diag_abort = clear_fire || phase_oh_q[B_PP_FAULT];
    wire [319:0] diag_owner_words;
    wire [159:0] diag_command_words;
    wire diag_owner_ready, diag_owner_overflow, diag_owner_invalid;
    wire diag_command_ready, diag_command_overflow;
    wire diag_ready = diag_owner_ready && diag_command_ready;
    wire diag_total_mismatch = diag_ready &&
        ({32'd0, diag_owner_words[31:0]} != diag_total_snapshot_q);

    // Match the exact total_cycles accounting edges, including its preset=1
    // edge. The observers register flags/tokens before counting; their data
    // becomes final one clock after the finish token and is never a control
    // dependency. Internal P_CLEAR must not erase the campaign prefix.
    always_ff @(posedge clk) begin
        if (!rst_n || diag_abort) begin
            diag_campaign_active_q <= 1'b0;
            diag_total_snapshot_q <= '0;
        end else if (counter_reset_pending_q) begin
            diag_campaign_active_q <= 1'b1;
            diag_total_snapshot_q <= '0;
        end else if (diag_finish) begin
            diag_campaign_active_q <= 1'b0;
            diag_total_snapshot_q <= total_cycles;
        end
    end
    v8_campaign_command_diag u_campaign_command_diag (
        .clk(clk), .rst_n(rst_n),
        .sample_begin(counter_reset_pending_q),
        .sample_finish(diag_finish), .sample_abort(diag_abort),
        .command_fire(core_done_fire),
        .command_cycles({unused_restore_segment_cycles,
                         transformer_segment_cycles,
                         handoff_segment_cycles, conv_segment_cycles}),
        .words(diag_command_words), .ready(diag_command_ready),
        .overflow(diag_command_overflow)
    );
    assign campaign_diag_words = {diag_total_snapshot_q[31:0],
                                  diag_command_words, diag_owner_words};
    // bit0=frozen, bit1=overflow, bit2=total mismatch, bit3=invalid owner,
    // bit4=aborted. The collector rejects every bit other than frozen.
    assign campaign_diag_status = {27'd0, diag_abort,
        diag_owner_invalid, diag_total_mismatch,
        (diag_owner_overflow || diag_command_overflow ||
         (|diag_total_snapshot_q[63:32])), diag_ready};
    logic batch_load_return_fire;
    logic batch_load_fire;
    logic batch_command_return_fire;
    logic batch_result_fire;
    logic batch_result_host_commit;
    logic batch_final_accounting;
    logic batch_result_quiescent;
    logic batch_result_publish_window;
    logic batch_adopt_request;
    logic batch_adopt_certificate_match;
    logic batch_prestart_continuation_match;
    logic batch_prestart_continuation_ready;
    logic batch_prestart_certificate_fault;
    logic start_stage_config_fault;
    logic batch_load_descriptor_fault;
    logic batch_load_foreground_window;
    logic batch_load_lookahead_window;
    logic batch_load_visibility_window;
    logic batch_load_lookahead_identity_match;
    logic batch_loader_lookahead_q;
    logic [63:0] active_load_image_base_addr;
    logic campaign_config_valid;
    logic [64:0] campaign_last_image_end_ext;
    logic [64:0] next_load_image_base_ext;
    logic batch_load_is_last;
    logic batch_load_address_fault;
    logic [15:0] effective_campaign_count;
    logic batch_transformer_overlap_ready;

    always_comb begin
        phase_q = P_FAULT;
        case (1'b1)
            phase_oh_q[B_PP_IDLE]:                      phase_q = P_IDLE;
            phase_oh_q[B_PP_CLEAR]:                     phase_q = P_CLEAR;
            phase_oh_q[B_PP_PRELOAD_START]:             phase_q = P_PRELOAD_START;
            phase_oh_q[B_PP_PRELOAD_RUN]:               phase_q = P_PRELOAD_RUN;
            phase_oh_q[B_PP_CONV_OWNER_ACQUIRE]:        phase_q = P_CONV_OWNER_ACQUIRE;
            phase_oh_q[B_PP_FULLCHAIN_START]:           phase_q = P_FULLCHAIN_START;
            phase_oh_q[B_PP_FULLCHAIN_RUN]:             phase_q = P_FULLCHAIN_RUN;
            phase_oh_q[B_PP_TRANSFORMER_OWNER_RELEASE]: phase_q = P_TRANSFORMER_OWNER_RELEASE;
            phase_oh_q[B_PP_CONV_OWNER_RELEASE]:        phase_q = P_CONV_OWNER_RELEASE;
            phase_oh_q[B_PP_RESULT]:                    phase_q = P_RESULT;
            phase_oh_q[B_PP_BATCH_START]:               phase_q = P_BATCH_START;
            phase_oh_q[B_PP_BATCH_DISPATCH]:            phase_q = P_BATCH_DISPATCH;
            phase_oh_q[B_PP_BATCH_LOAD_RETURN]:         phase_q = P_BATCH_LOAD_RETURN;
            phase_oh_q[B_PP_BATCH_COMMAND_RETURN]:      phase_q = P_BATCH_COMMAND_RETURN;
            phase_oh_q[B_PP_FAULT]:                     phase_q = P_FAULT;
            default:                                    phase_q = P_FAULT;
        endcase
    end

    always_comb begin
        batch_loader_state_q = BL_IDLE;
        case (1'b1)
            bl_state_oh_q[B_BL_IDLE]:   batch_loader_state_q = BL_IDLE;
            bl_state_oh_q[B_BL_START]:  batch_loader_state_q = BL_START;
            bl_state_oh_q[B_BL_RUN]:    batch_loader_state_q = BL_RUN;
            bl_state_oh_q[B_BL_RETURN]: batch_loader_state_q = BL_RETURN;
            default:                    batch_loader_state_q = BL_IDLE;
        endcase
    end

    assign phase = phase_q;
    assign core_state = core_inference_state;
    assign run_nonce = run_nonce_q;
    assign done_nonce = done_nonce_q;
    assign fault_code = fault_code_q;
    assign busy = !phase_oh_q[B_PP_IDLE] && !phase_oh_q[B_PP_RESULT] &&
                  !phase_oh_q[B_PP_FAULT];
    // Publish only from the registered physical-quiescence certificate.  The
    // former live-quiescence bypass let the Conv service / nested HP0 owner
    // reduction reach the host-visible result in one cycle.  One registered
    // publication cycle per image is negligible beside inference latency.
    assign batch_result_publish_window = batch_result_public_q;
    assign result_valid = batch_mode_q ?
                          (batch_result_valid &&
                           batch_result_publish_window &&
                           !fail_stop_fault) :
                          (phase_oh_q[B_PP_RESULT] && !fail_stop_fault);
    assign done = batch_mode_q ?
                                 (phase_oh_q[B_PP_RESULT] &&
                                  !fail_stop_fault) :
                                 result_valid;
    assign top1_valid = result_valid;
    assign top5_valid = result_valid;
    // In campaign mode Top1 is rank zero of the scheduler-buffered Top5
    // token.  It must not depend on the transient core capture registers once
    // the next image is allowed to execute.
    assign top1_index = batch_mode_q ? batch_result_top5_classes[9:0] :
                                      top1_index_q;
    assign top1_logit_q6 = batch_mode_q ?
        $signed(batch_result_top5_scores[31:0]) : top1_logit_q;
    assign top5_indices = batch_mode_q ? batch_result_top5_classes :
                                        top5_indices_q;
    assign top5_logits = batch_mode_q ? batch_result_top5_scores :
                                       top5_logits_q;
    assign result_context_ordinal = batch_mode_q ?
        batch_result_image_index[0] : 1'b0;
    assign result_generation = batch_mode_q ? batch_result_generation : 8'd0;
    assign result_tag = batch_mode_q ? batch_result_tag : 4'd0;
    assign result_image_index = batch_mode_q ? batch_result_image_index : 16'd0;
    assign result_physical_context = batch_mode_q ? batch_result_context : 1'b0;

    assign logical_retires = batch_mode_q ? batch_logical_retires[8:0] :
                                            9'd0;
    assign physical_load_launches = batch_mode_q ?
        batch_physical_load_launches[3:0] : 4'd0;
    assign physical_load_completions = batch_mode_q ?
        batch_physical_load_completions[3:0] : 4'd0;
    assign physical_command_launches = batch_mode_q ?
        batch_physical_command_launches[3:0] : 4'd0;
    assign physical_command_completions = batch_mode_q ?
        batch_physical_command_completions[3:0] : 4'd0;
    assign p4_launches = batch_mode_q ? batch_p4_launches[2:0] : 3'd0;
    assign p4_completions = batch_mode_q ? batch_p4_completions[2:0] :
                                           3'd0;
    assign batch_results_emitted = batch_mode_q ?
        batch_results_emitted_i[1:0] : 2'd0;
    assign scheduler_cycles = batch_mode_q ? batch_scheduler_cycles : 64'd0;
    assign campaign_continuous_mode = batch_mode_q && continuous_mode_q;
    assign campaign_compute_done = batch_mode_q && batch_compute_done;
    assign campaign_active_image_count = batch_mode_q ?
        batch_active_image_count : 16'd0;
    assign campaign_result_fifo_level = batch_mode_q ?
        batch_result_fifo_level : 2'd0;
    assign logical_retires_full = batch_mode_q ? batch_logical_retires : 16'd0;
    assign physical_load_launches_full = batch_mode_q ?
        batch_physical_load_launches : 16'd0;
    assign physical_load_completions_full = batch_mode_q ?
        batch_physical_load_completions : 16'd0;
    assign physical_command_launches_full = batch_mode_q ?
        batch_physical_command_launches : 8'd0;
    assign physical_command_completions_full = batch_mode_q ?
        batch_physical_command_completions : 8'd0;
    assign p4_launches_full = batch_mode_q ? batch_p4_launches : 8'd0;
    assign p4_completions_full = batch_mode_q ? batch_p4_completions : 8'd0;
    assign batch_results_emitted_full = batch_mode_q ?
        batch_results_emitted_i : 16'd0;
    assign stream_starve_cycles = stream_starve_cycles_q;
    assign stream_next_load_index = next_load_image_index_q;

    assign hp_owner_conv = level0_owner_compact;
    assign hp_owner_transformer = level1_owner_compact;
    assign hp_transaction_outstanding = level0_transaction_outstanding ||
                                        level1_transaction_outstanding;
    assign hp_owner_switches = level0_owner_switches +
                               level1_owner_switches;
    assign hp_owner_wait_cycles = level0_owner_wait_cycles +
                                  level1_owner_wait_cycles;
    assign hp_ar_transactions = level1_ar_transactions;
    assign hp_r_beats = level1_r_beats;
    assign hp_response_errors = level1_response_errors;
    assign inter_image_attention_loan_active =
        core_conv_compute_loan_active;
    assign conv_weight_tiles = conv_service_completed_tiles;
    assign conv_weight_axi_bursts = conv_service_axi_bursts;
    assign conv_weight_axi_beats = conv_service_axi_beats;

    // Report the physical response owner while a burst is active.  Only when
    // the R channel is idle may the prefetched issue-slot owner become
    // visible.  This ordering matters now that the next request can be
    // selected before the current RLAST: OR-combining both owners would expose
    // a queued Transformer while a loader response was still in flight.
    assign level1_owner_compact = level1_arb_transaction_outstanding ?
        !level1_arb_transaction_owner_loader :
        (level1_arb_issue_pending && !level1_arb_issue_owner_loader);
    assign level1_compact_grant = level1_compact_owner_req &&
        transformer_axi_arready && !level1_fault;
    assign level1_switch_pending = level1_arb_issue_pending;
    assign level1_transaction_outstanding =
        level1_arb_issue_pending || level1_arb_transaction_outstanding;
    // An intermediate batch result is externally stable once every physical
    // engine, owner and AXI channel is idle.  A pending next-image Conv child
    // is deliberately excluded: it contains only local prestart state and is
    // the state that FRONT1 must adopt after result 0 retires.  Requiring the
    // stronger pipeline_quiescent condition here creates a circular wait
    // between result-0 retirement and FRONT1 dispatch.
    wire batch_result_quiescent_local = !preloader_busy && !conv_service_busy &&
        !core_busy && !preloader_rd_outstanding &&
        !level0_owner_compact &&
        !preloader_rd_cmd_valid && !stem_axi_arvalid && !conv_axi_arvalid &&
        !transformer_axi_arvalid && !m_axi_arvalid && !m_axi_rvalid && !tf_port_busy;
    wire batch_result_quiescent_no_l0_req = batch_result_quiescent_local &&
        !level0_transaction_outstanding &&
        !level1_arb_issue_pending && !level1_arb_transaction_outstanding;
    assign batch_result_quiescent = batch_result_quiescent_no_l0_req &&
                                    !level0_switch_pending;
    assign pipeline_quiescent = batch_result_quiescent &&
                                !core_conv_prestart_pending;
    wire idle_l0_req_c = (CONCURRENT_CONV_HP0 != 0) &&
                         batch_mode_q && core_conv_compute_loan_control_q &&
                         !control_fault_active;
    wire pipeline_idle_quiescent_local = !busy && batch_result_quiescent_local &&
                                         !idle_l0_req_c &&
                                         !core_conv_prestart_pending;
    assign pipeline_idle_quiescent = pipeline_idle_quiescent_local &&
                                     !level0_transaction_outstanding &&
                                     !level1_arb_issue_pending &&
                                     !level1_arb_transaction_outstanding;

    // The disabled controls are true don't-cares for the frozen N=2 ABI.
    assign effective_campaign_count = continuous_mode ?
        campaign_image_count : 16'd2;
    assign campaign_last_image_end_ext =
        {1'b0, campaign_last_image_base} + {1'b0, IMAGE_BYTE_COUNT};
    assign campaign_config_valid = !continuous_mode ||
        ((campaign_image_count != 16'd0) &&
         (campaign_image_count <=
          (stream_ring_mode ? STREAM_MAX_CAMPAIGN_IMAGES[15:0] :
                              MAX_CAMPAIGN_IMAGES[15:0])) &&
         (image_base_addr[5:0] == 6'd0) &&
         (campaign_last_image_base[5:0] == 6'd0) &&
         (image_base_addr >= IMAGE_BASE_MIN) &&
         (image_base_addr <= IMAGE_BASE_MAX) &&
         (campaign_last_image_base <= IMAGE_BASE_MAX) &&
         (((campaign_image_count == 16'd1) && !stream_ring_mode &&
           (image_stride == 64'd0) &&
           (campaign_last_image_base == image_base_addr)) ||
          (((campaign_image_count > 16'd1) || stream_ring_mode) &&
           (image_stride[5:0] == 6'd0) &&
           (image_stride >= IMAGE_BYTE_COUNT) &&
           (campaign_last_image_base > image_base_addr))) &&
         (campaign_last_image_end_ext <=
          {1'b0, STEM_WEIGHT_BASE_ADDR}) &&
         (campaign_last_image_end_ext <= (65'd1 << AXI_ADDR_W)));

    assign host_terminal_phase =
        phase_oh_q[B_PP_IDLE] ||
        phase_oh_q[B_PP_RESULT] ||
        phase_oh_q[B_PP_FAULT];

    // Host admission consumes a registered terminal-quiescence certificate.
    // Internal P_CLEAR launch/retirement deliberately remains on the live
    // all_clear_ready reduction below, otherwise consuming this certificate
    // on start_fire would deadlock the mandatory nested clear transaction.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            host_quiescent_cert_q <= 1'b0;
        end else if (!host_terminal_phase || internal_clear_q ||
                     start_fire || clear_fire ||
                     (!phase_oh_q[B_PP_FAULT] && active_fault_event)) begin
            host_quiescent_cert_q <= 1'b0;
        end else begin
            host_quiescent_cert_q <= all_clear_ready;
        end
    end

    // Compress the accepted-start control cone into one local token before
    // it reaches the five 64-bit telemetry banks.  The token is consumed on
    // the first P_CLEAR cycle; presetting total/preload to one preserves the
    // historical accounting that used to clear on start_fire and increment
    // those two counters on the following edge.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire)
            counter_reset_pending_q <= 1'b0;
        else
            counter_reset_pending_q <= start_fire;
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            total_cycles <= 64'd0;
            preload_phase_cycles <= 64'd0;
            owner_phase_cycles <= 64'd0;
            fullchain_phase_cycles <= 64'd0;
            result_wait_cycles <= 64'd0;
        end else if (counter_reset_pending_q) begin
            total_cycles <= 64'd1;
            preload_phase_cycles <= 64'd1;
            owner_phase_cycles <= 64'd0;
            fullchain_phase_cycles <= 64'd0;
            result_wait_cycles <= 64'd0;
        end else begin
            if (count_total)
                total_cycles <= total_cycles + 64'd1;
            if (count_preload)
                preload_phase_cycles <= preload_phase_cycles + 64'd1;
            if (count_owner)
                owner_phase_cycles <= owner_phase_cycles + 64'd1;
            if (count_fullchain)
                fullchain_phase_cycles <= fullchain_phase_cycles + 64'd1;
            if ((!batch_mode_q && phase_oh_q[B_PP_RESULT] && !result_ready) ||
                (batch_mode_q && result_valid && !result_ready))
                result_wait_cycles <= result_wait_cycles + 64'd1;
        end
    end

    // Optional physical-port telemetry is deliberately isolated from the
    // arbitration/control state.  Disabling it leaves all counters tied low
    // and removes their carry chains from the 200 MHz implementation profile.
    generate
        if (ENABLE_HP0_TELEMETRY != 0) begin : g_level1_telemetry
            always_ff @(posedge clk) begin
                if (!rst_n || internal_clear) begin
                    level1_owner_switches <= 64'd0;
                    level1_owner_wait_cycles <= 64'd0;
                    level1_ar_transactions <= 64'd0;
                    level1_r_beats <= 64'd0;
                    level1_response_errors <= 64'd0;
                    level1_arb_last_owner_loader_q <= 1'b1;
                    level1_arb_owner_seen_q <= 1'b0;
                end else begin
                    if ((level0_axi_arvalid && !level0_axi_arready) ||
                        (transformer_axi_arvalid &&
                         !transformer_axi_arready))
                        level1_owner_wait_cycles <=
                            level1_owner_wait_cycles + 64'd1;
                    if (m_axi_arvalid && m_axi_arready) begin
                        level1_ar_transactions <=
                            level1_ar_transactions + 64'd1;
                        if (level1_arb_owner_seen_q &&
                            (level1_arb_issue_owner_loader !=
                             level1_arb_last_owner_loader_q))
                            level1_owner_switches <=
                                level1_owner_switches + 64'd1;
                        level1_arb_last_owner_loader_q <=
                            level1_arb_issue_owner_loader;
                        level1_arb_owner_seen_q <= 1'b1;
                    end
                    if (m_axi_rvalid && m_axi_rready) begin
                        level1_r_beats <= level1_r_beats + 64'd1;
                        if (m_axi_rresp != 2'b00)
                            level1_response_errors <=
                                level1_response_errors + 64'd1;
                    end
                end
            end
        end else begin : g_no_level1_telemetry
            always_comb begin
                level1_owner_switches = 64'd0;
                level1_owner_wait_cycles = 64'd0;
                level1_ar_transactions = 64'd0;
                level1_r_beats = 64'd0;
                level1_response_errors = 64'd0;
                level1_arb_last_owner_loader_q = 1'b1;
                level1_arb_owner_seen_q = 1'b0;
            end
        end
    endgenerate

    // READY means that the local registered entrance slot can accept the
    // shell token.  Raw fault is intentionally not in this combinational
    // certificate: every child fault is sticky, is sampled below, and has
    // priority over capture.  Therefore a coincident fault drops only this
    // private token while the raw public fail-stop mask remains immediate.
    assign start_ready = rst_n && !clear && !internal_clear_q &&
                         !start_stage_valid_q && phase_oh_q[B_PP_IDLE] &&
                         host_quiescent_cert_q;
    assign start_capture_fire = start_valid && start_ready;
    assign start_fire = start_stage_valid_q && phase_oh_q[B_PP_IDLE] &&
                        !clear && !internal_clear_q &&
                        host_quiescent_cert_q &&
                        start_stage_config_valid_q &&
                        !control_fault_active;
    assign clear_ready = rst_n && !internal_clear_q &&
                         !start_stage_valid_q && host_terminal_phase &&
                         host_quiescent_cert_q;
    assign clear_fire = clear && clear_ready;
    assign phase_clear_fire = phase_oh_q[B_PP_CLEAR] &&
                              !internal_clear_q && all_clear_ready;
    assign internal_clear = internal_clear_q;
    assign internal_clear_complete = internal_clear_q &&
        internal_clear_guard_q && all_clear_ready;

    // Non-bypass START tuple relay.  Payload previews the stable shell tuple
    // while the slot is empty, then freezes behind VALID.  A raw sticky child
    // or local protocol fault can only cancel this one-bit slot; it no longer
    // selects the phase, nonce, certificate and status register banks.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            start_stage_valid_q <= 1'b0;
            start_stage_nonce_q <= 32'd0;
            start_stage_image_base_addr_q <= 64'd0;
            start_stage_image_base_addr1_q <= 64'd0;
            start_stage_batch_generation_q <= 8'd0;
            start_stage_continuous_mode_q <= 1'b0;
            start_stage_stream_ring_mode_q <= 1'b0;
            start_stage_effective_campaign_count_q <= 16'd0;
            start_stage_image_stride_q <= 64'd0;
            start_stage_campaign_last_image_base_q <= 64'd0;
            start_stage_config_valid_q <= 1'b0;
        end else begin
            if (raw_child_fault_event || phase_protocol_fault ||
                control_fault_active)
                start_stage_valid_q <= 1'b0;
            else if (start_fire)
                start_stage_valid_q <= 1'b0;
            else if (start_capture_fire)
                start_stage_valid_q <= 1'b1;

            if (!start_stage_valid_q) begin
                start_stage_nonce_q <= start_nonce;
                start_stage_image_base_addr_q <= image_base_addr;
                start_stage_image_base_addr1_q <= image_base_addr1;
                start_stage_batch_generation_q <= batch_generation;
                start_stage_continuous_mode_q <= continuous_mode;
                start_stage_stream_ring_mode_q <= continuous_mode && stream_ring_mode;
                start_stage_effective_campaign_count_q <=
                    effective_campaign_count;
                start_stage_image_stride_q <= image_stride;
                start_stage_campaign_last_image_base_q <=
                    campaign_last_image_base;
                start_stage_config_valid_q <= campaign_config_valid;
            end
        end
    end

    // Clear readiness is a combinational reduction over all children.  Feed
    // its accepted result through one register before broadcasting clear.
    // The guard forces one complete asserted cycle before readiness may retire
    // the transaction; this gives nested registered clear endpoints time to
    // lower ready and deliver their own commit pulses before a later ready-high
    // is treated as completion.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            internal_clear_q <= 1'b0;
            internal_clear_preloader_q <= 1'b0;
            internal_clear_guard_q <= 1'b0;
        end else if (!internal_clear_q) begin
            internal_clear_q <= clear_fire || phase_clear_fire;
            internal_clear_preloader_q <= clear_fire || phase_clear_fire;
            internal_clear_guard_q <= 1'b0;
        end else if (!internal_clear_guard_q) begin
            internal_clear_q <= 1'b1;
            internal_clear_preloader_q <= 1'b1;
            internal_clear_guard_q <= 1'b1;
        end else if (all_clear_ready) begin
            internal_clear_q <= 1'b0;
            internal_clear_preloader_q <= 1'b0;
            internal_clear_guard_q <= 1'b0;
        end
    end

    // Once armed, this certificate keeps VALID asserted while later image work
    // makes physical quiescence fluctuate.  The scheduler FIFO retains the
    // payload itself until the registered commit token retires it.
    always_ff @(posedge clk) begin
        // Public result VALID is already suppressed by the immediate fault
        // path.  Clear retained certificates from the local sticky fault on
        // the following edge so the wide shared fault reduction does not
        // drive every certificate reset pin.
        if (!rst_n || internal_clear || local_fault_q) begin
            batch_result_public_q <= 1'b0;
            prestart_cert_valid_q <= 1'b0;
            prestart_cert_generation_q <= 8'd0;
            prestart_cert_image_index_q <= 16'd0;
            prestart_cert_context_q <= 1'b0;
            prestart_cert_front_tag_q <= 4'd0;
            conv_child_cert_valid_q <= 1'b0;
            conv_child_generation_q <= 8'd0;
            conv_child_image_index_q <= 16'd0;
            conv_child_context_q <= 1'b0;
            conv_child_was_prestarted_q <= 1'b0;
            conv_child_release_valid_q <= 1'b0;
        end else begin
            if (start_fire)
                batch_result_public_q <= 1'b0;
            else if (batch_result_host_commit)
                batch_result_public_q <= 1'b0;
            else if (batch_result_commit_q || batch_result_fire)
                // The scheduler still presents the just-accepted head during
                // the relay/pop cycle.  It must not be mistaken for a newly
                // certified result and re-arm the public latch.
                batch_result_public_q <= 1'b0;
            else if (batch_mode_q && batch_result_valid &&
                     (((STATIC_SHARED_ARRAY != 0) && core_conv_prestart_pending) ? static_tf_only_quiescent : batch_result_quiescent))
                batch_result_public_q <= 1'b1;

            if (start_fire) begin
                prestart_cert_valid_q <= 1'b0;
                prestart_cert_generation_q <= 8'd0;
                prestart_cert_image_index_q <= 16'd0;
                prestart_cert_context_q <= 1'b0;
                prestart_cert_front_tag_q <= 4'd0;
                conv_child_cert_valid_q <= 1'b0;
                conv_child_generation_q <= 8'd0;
                conv_child_image_index_q <= 16'd0;
                conv_child_context_q <= 1'b0;
                conv_child_was_prestarted_q <= 1'b0;
                conv_child_release_valid_q <= 1'b0;
            end else if (core_prestart_fire) begin
                prestart_cert_valid_q <= 1'b1;
                prestart_cert_generation_q <= active_command_generation_q;
                prestart_cert_image_index_q <=
                    active_command_image_index_q + 16'd1;
                prestart_cert_context_q <= active_command_next_context_q;
                prestart_cert_front_tag_q <=
                    active_command_next_context_q ? 4'd7 : 4'd1;
                conv_child_cert_valid_q <= 1'b1;
                conv_child_generation_q <= active_command_generation_q;
                conv_child_image_index_q <=
                    active_command_image_index_q + 16'd1;
                conv_child_context_q <= active_command_next_context_q;
                conv_child_was_prestarted_q <= 1'b1;
                conv_child_release_valid_q <= 1'b0;
            end else if (core_start_fire &&
                         active_command_adopt_prestarted_q) begin
                prestart_cert_valid_q <= 1'b0;
            end

            // A non-adopted FRONT creates the initial ordinary child.  Its
            // release is retained for diagnostics but is intentionally not a
            // lookahead authorization: doing FRONT0 lookahead would require a
            // dynamic demand-driven level-0 owner policy.  Prestarted children
            // use the conservative suffix-only path implemented below.
            if (!start_fire && !core_prestart_fire && core_start_fire &&
                active_command_is_front &&
                !active_command_adopt_prestarted_q) begin
                conv_child_cert_valid_q <= 1'b1;
                conv_child_generation_q <= active_command_generation_q;
                conv_child_image_index_q <= active_command_image_index_q;
                conv_child_context_q <= active_command_context_q;
                conv_child_was_prestarted_q <= 1'b0;
                conv_child_release_valid_q <= 1'b0;
            end else if (!start_fire && !core_prestart_fire &&
                         core_conv_stem_input_released &&
                         conv_child_cert_valid_q) begin
                conv_child_release_valid_q <= 1'b1;
            end
        end
    end

    // Separate the public host handshake from the scheduler FIFO retirement.
    // The payload remains in the scheduler for this one-cycle relay interval,
    // while clearing batch_result_public_q prevents a duplicate host transfer.
    // A fault may suppress a not-yet-accepted result, but it is not allowed to
    // cancel a token the host has already accepted.
    always_ff @(posedge clk) begin
        if (!rst_n || internal_clear || local_fault_q)
            batch_result_commit_q <= 1'b0;
        else if (batch_result_fire)
            batch_result_commit_q <= 1'b0;
        else if (batch_result_host_commit)
            batch_result_commit_q <= 1'b1;
    end

    assign batch_start_valid = batch_mode_q && phase_oh_q[B_PP_BATCH_START] &&
                               !control_fault_active;
    assign batch_load_foreground_window = batch_mode_q &&
        phase_oh_q[B_PP_BATCH_DISPATCH];
    // A prestarted child releases its RGB bank while the current Transformer
    // suffix is still executing.  Only a warm, image-only preload may enter
    // this window; static Stem weights/biases retain the idle-only contract.
    assign batch_load_lookahead_window = batch_mode_q && continuous_mode_q &&
        phase_oh_q[B_PP_FULLCHAIN_RUN] && stem_static_loaded &&
        conv_child_cert_valid_q && conv_child_was_prestarted_q &&
        conv_child_release_valid_q;
    assign batch_load_lookahead_identity_match =
        (batch_load_generation == conv_child_generation_q) &&
        (batch_load_image_index == (conv_child_image_index_q + 16'd1)) &&
        (batch_load_context == ~conv_child_context_q);
    assign batch_load_visibility_window = batch_load_foreground_window ||
                                          batch_load_lookahead_window;
    assign batch_load_ready = bl_state_oh_q[B_BL_IDLE] &&
        !control_fault_active &&
        !batch_load_descriptor_fault &&
        stream_load_credit_ok_q &&
        ((batch_load_foreground_window && pipeline_quiescent) ||
         (batch_load_lookahead_window &&
          batch_load_lookahead_identity_match));
    assign batch_load_fire = batch_load_valid && batch_load_ready;
    assign batch_adopt_request = batch_command_valid &&
        batch_command_adopt_prestarted;
    assign batch_adopt_certificate_match = batch_command_adopt_prestarted &&
        prestart_cert_valid_q && core_conv_prestart_pending &&
        (batch_command_kind == BATCH_KIND_FRONT) &&
        (batch_command_generation == prestart_cert_generation_q) &&
        (batch_command_image_index == prestart_cert_image_index_q) &&
        (batch_command_context == prestart_cert_context_q) &&
        (batch_command_tag == prestart_cert_front_tag_q);
    wire static_tf_only_quiescent = !preloader_busy && !core_busy &&
        !preloader_rd_outstanding && !transformer_axi_arvalid && !tf_port_busy &&
        !(level1_arb_transaction_outstanding && !level1_arb_transaction_owner_loader) &&
        !(level1_arb_issue_pending && !level1_arb_issue_owner_loader);
    assign batch_adopt_prestarted_ready =
        batch_adopt_certificate_match &&
        ((STATIC_SHARED_ARRAY != 0) ? static_tf_only_quiescent :
        (!preloader_busy && !core_busy &&
        !preloader_rd_outstanding && !level0_transaction_outstanding &&
        !level1_transaction_outstanding && !level0_switch_pending &&
        !level1_switch_pending && !level0_owner_compact &&
        !level1_owner_compact));
    // An early Q/K/V prestart deliberately parks one private Conv child while
    // the remaining Transformer commands of the same source image retire.
    // Match the complete source/next-context identity before allowing that
    // certificate to cross a command boundary.  Any mismatch remains a
    // fail-closed protocol fault below.
    assign batch_prestart_continuation_match =
        (ENABLE_EARLY_CONV_PRESTART != 0) && continuous_mode_q &&
        prestart_cert_valid_q &&
        core_conv_prestart_pending &&
        !batch_command_adopt_prestarted &&
        !batch_command_prestart_next && !batch_command_pair &&
        ((batch_command_kind == BATCH_KIND_P4) ||
         (batch_command_kind == BATCH_KIND_SUFFIX)) &&
        (batch_command_generation == prestart_cert_generation_q) &&
        ((batch_command_image_index + 16'd1) ==
         prestart_cert_image_index_q) &&
        (batch_command_context == ~prestart_cert_context_q) &&
        (batch_command_context_mask ==
         (batch_command_context ? 2'b10 : 2'b01)) &&
        (batch_command_next_context == prestart_cert_context_q) &&
        (prestart_cert_front_tag_q ==
         (prestart_cert_context_q ? 4'd7 : 4'd1));
    assign batch_prestart_continuation_ready =
        batch_prestart_continuation_match &&
        ((STATIC_SHARED_ARRAY != 0) ? static_tf_only_quiescent : batch_result_quiescent);
    // An adoption request may never fall back to the ordinary quiescent path:
    // doing so would silently restart Conv if its prestart identity were lost.
    assign batch_transformer_overlap_ready =
        (batch_command_kind == BATCH_KIND_P4) &&
        !bl_state_oh_q[B_BL_IDLE] &&
        !core_busy && !conv_service_busy && !core_conv_prestart_pending &&
        !level0_owner_compact && !level0_switch_pending;
    assign batch_command_ready = batch_mode_q &&
        phase_oh_q[B_PP_BATCH_DISPATCH] && !control_fault_active &&
        (batch_command_adopt_prestarted ?
         batch_adopt_prestarted_ready :
         (pipeline_quiescent || batch_transformer_overlap_ready ||
          batch_prestart_continuation_ready));
    assign batch_load_done_valid = batch_mode_q &&
                                   bl_state_oh_q[B_BL_RETURN] &&
                                   !control_fault_active;
    assign batch_load_return_fire = batch_load_done_valid &&
                                    batch_load_done_ready;
    assign batch_command_done_valid = batch_mode_q &&
                                      phase_oh_q[B_PP_BATCH_COMMAND_RETURN] &&
                                      core_done_seen_q &&
                                      !control_fault_active;
    assign batch_command_return_fire = batch_command_done_valid &&
                                       batch_command_done_ready;
    assign batch_result_host_commit = batch_mode_q && result_valid &&
                                      result_ready && !fail_stop_fault;
    assign batch_result_ready = batch_result_commit_q;
    assign batch_result_fire = batch_result_valid && batch_result_ready;

    assign active_command_is_front = active_command_is_front_q;
    assign active_command_is_transformer = active_command_is_transformer_q;
    assign active_command_is_restore = active_command_is_restore_q;

    assign batch_core_owner_ready =
        (active_command_is_front && level0_compact_grant &&
         !level1_owner_compact) ||
        (active_command_is_transformer && level1_compact_grant) ||
        (active_command_is_restore && !level0_owner_compact &&
         !level1_owner_compact && !level0_switch_pending &&
         !level1_switch_pending && !hp_transaction_outstanding);

    assign preloader_start_valid = !control_fault_active &&
        (batch_mode_q ? bl_state_oh_q[B_BL_START] :
                        phase_oh_q[B_PP_PRELOAD_START]);
    assign core_prestart_required = batch_mode_q &&
                                    active_command_prestart_next_q;
    // A private Conv prestart may be accepted before the Transformer owner
    // grant reaches this shell.  In that case READY correctly drops because
    // the fullchain now owns a pending child, but the later formal command
    // start must consume the registered pending/certificate state instead of
    // waiting for READY to rise again.  This keeps the owner -> prestart path
    // cut without turning the accepted prestart into a P_FULLCHAIN_START
    // deadlock.
    wire core_prestart_nonready_sat =
        !core_prestart_required ||
        (core_conv_prestart_pending && prestart_cert_valid_q);
    wire core_conv_prestart_offer_c =
        phase_oh_q[B_PP_FULLCHAIN_START] && !control_fault_active &&
        core_prestart_required && core_start_ready;
    wire core_start_offer_env_c =
        phase_oh_q[B_PP_FULLCHAIN_START] && !control_fault_active &&
        (batch_mode_q ? batch_core_owner_ready :
         (level0_compact_grant && !level1_owner_compact));
    wire core_start_offer_ready_c =
        core_start_offer_env_c && core_start_ready;
    assign core_prestart_satisfied = core_prestart_nonready_sat ||
                                     core_conv_prestart_ready;
    assign core_conv_prestart_valid = core_conv_prestart_offer_c;
    assign core_start_valid = core_start_offer_env_c &&
                              core_prestart_satisfied;
    assign core_start_fire = core_start_offer_ready_c &&
        (core_prestart_nonready_sat || core_conv_prestart_ready);
    assign core_prestart_fire = core_conv_prestart_offer_c &&
                                core_conv_prestart_ready;

    // Remember whether the active loader was admitted through the suffix
    // lookahead window.  This certificate permits a record-boundary pause for
    // a prestarted Conv child's compact-weight loan without changing the cold
    // preload or ordinary foreground-load contracts.
    always_ff @(posedge clk) begin
        if (!rst_n || internal_clear || !batch_mode_q) begin
            batch_loader_lookahead_q <= 1'b0;
        end else if (batch_load_fire) begin
            batch_loader_lookahead_q <= batch_load_lookahead_window;
        end else if (batch_load_return_fire) begin
            batch_loader_lookahead_q <= 1'b0;
        end
    end

    // Delay only the physical HP0 owner request.  On a rising loan the Conv
    // request remains backpressured until the registered owner grant arrives.
    // On a falling loan the raw data-path gates close immediately while this
    // certificate holds ownership for one extra drain-safe cycle.
    always_ff @(posedge clk) begin
        if (!rst_n || internal_clear || !batch_mode_q || !continuous_mode_q)
            core_conv_compute_loan_control_q <= 1'b0;
        else
            core_conv_compute_loan_control_q <=
                core_conv_weight_access_active;
    end

    // Stop presenting new 64-byte loader records while the prestarted Conv
    // child needs level-0.  A command already held under backpressure is
    // grandfathered until its handshake, preserving VALID stability; at most
    // one additional record can pass after the registered pause request.
    always_ff @(posedge clk) begin
        // Burst-token mode admits loader records independently; fairness and
        // response ownership are enforced by the ordered physical ledger.
        if (!rst_n || internal_clear || !batch_loader_lookahead_q ||
            (CONCURRENT_CONV_HP0 != 0)) begin
            preloader_record_pause_q <= 1'b0;
            preloader_record_grandfather_q <= 1'b0;
        end else begin
            preloader_record_pause_q <= core_conv_weight_access_active;
            if (!core_conv_weight_access_active) begin
                preloader_record_grandfather_q <= 1'b0;
            end else if (!preloader_record_pause_q) begin
                preloader_record_grandfather_q <=
                    preloader_rd_cmd_valid && !preloader_rd_cmd_ready_raw;
            end else if (preloader_record_grandfather_q &&
                         preloader_rd_cmd_valid &&
                         preloader_rd_cmd_ready_raw) begin
                preloader_record_grandfather_q <= 1'b0;
            end
        end
    end
    assign preloader_record_issue_enable = !preloader_record_pause_q ||
                                            preloader_record_grandfather_q;
    assign preloader_adapter_cmd_valid = preloader_rd_cmd_valid &&
                                          preloader_record_issue_enable;
    assign preloader_rd_cmd_ready = preloader_rd_cmd_ready_raw &&
                                    preloader_record_issue_enable;

    // Keep Conv ownership from the end of PRELOAD until the outer mux has
    // returned from Transformer.  Only then is the Stem owner restored.
    // A dedicated Conv child can outlive the Transformer command that
    // prestarted it. Keep its physical weight owner through dispatch/release
    // until the child's done certificate, then drain the original AXI ledger.
    // Shared-loan mode keeps its original command-scoped ownership contract.
    wire dedicated_conv_owner_hold = (CONCURRENT_CONV_HP0 != 0) &&
        core_conv_compute_loan_control_q && !control_fault_active;
    assign level0_compact_owner_req = batch_mode_q ?
        (dedicated_conv_owner_hold ||
        ((active_command_is_front_l0_q || core_conv_compute_loan_control_q) &&
         phase_l0_batch_win_q)) :
        phase_l0_legacy_win_q;

    // Handoff is local and long enough to pre-acquire the Transformer read
    // phase.  The request stays asserted across the one-cycle core done
    // pulse even after the internal inference state returns to IDLE.
    assign level1_compact_owner_req = batch_mode_q ?
        ((active_command_is_transformer &&
          (!core_conv_compute_loan_control_q || core_transformer_private_linear_active ||
           (CONCURRENT_CONV_HP0 != 0)) &&
          (phase_oh_q[B_PP_FULLCHAIN_START] ||
           phase_oh_q[B_PP_FULLCHAIN_RUN] ||
           phase_oh_q[B_PP_BATCH_COMMAND_RETURN])) ||
         (active_command_is_front &&
          (phase_oh_q[B_PP_FULLCHAIN_RUN] ||
           phase_oh_q[B_PP_BATCH_COMMAND_RETURN]) &&
          (((core_inference_state >= 4'd3) &&
            (core_inference_state <= 4'd8)) ||
           core_done_seen_q || top1_captured_q ||
           level1_owner_compact))) :
        (phase_oh_q[B_PP_FULLCHAIN_RUN] &&
         (((core_inference_state >= 4'd3) &&
           (core_inference_state <= 4'd8)) ||
          core_done_seen_q || top1_captured_q));

    assign level0_legacy_release_safe =
        (!preloader_busy || batch_loader_lookahead_q) &&
        !preloader_rd_outstanding && !preloader_adapter_cmd_valid &&
        !stem_axi_arvalid;
    assign level0_compact_release_safe = !conv_service_busy &&
        !core_conv_request_valid && !conv_axi_arvalid;
    assign level1_legacy_release_safe = !preloader_busy &&
        !preloader_rd_outstanding && !conv_service_busy &&
        !level0_transaction_outstanding && !level0_switch_pending &&
        !level0_axi_arvalid;
    assign level1_compact_release_safe =
        (!core_busy || core_conv_weight_access_active) &&
        !transformer_axi_arvalid;

    assign all_clear_ready = preloader_clear_ready && core_clear_ready &&
        batch_clear_ready && level0_clear_ready && level1_clear_ready &&
        bl_state_oh_q[B_BL_IDLE] &&
        !preloader_busy && !conv_service_busy && !core_busy &&
        !preloader_rd_outstanding && !level0_transaction_outstanding &&
        !level1_transaction_outstanding && !stem_axi_arvalid &&
        !conv_axi_arvalid && !transformer_axi_arvalid && !m_axi_rvalid && !tf_port_busy;

    // A Conv tile is accepted only while both physical owner levels expose
    // the Conv service.  Its weight and bias streams remain connected while
    // the service drains the accepted tile.
    assign conv_service_request_valid = core_conv_request_valid &&
        (phase_oh_q[B_PP_FULLCHAIN_RUN] || core_conv_parallel_weight_active) &&
        level0_compact_grant &&
        ((CONCURRENT_CONV_HP0 != 0) || !level1_owner_compact) &&
        !control_fault_active &&
        (!batch_mode_q || active_command_is_front ||
         core_conv_weight_access_active);
    assign core_conv_request_ready = conv_service_request_ready &&
        (phase_oh_q[B_PP_FULLCHAIN_RUN] || core_conv_parallel_weight_active) &&
        level0_compact_grant &&
        ((CONCURRENT_CONV_HP0 != 0) || !level1_owner_compact) &&
        !control_fault_active &&
        (!batch_mode_q || active_command_is_front ||
         core_conv_weight_access_active);

    // These are internal retirement sinks, not work-launch gates.  Leave them
    // ready during the one-cycle sampled-fault handoff so a raw child fault
    // does not fan through the wide Top1/Top5 capture enables.  The raw fault
    // still blocks every external/start handshake immediately, and any value
    // captured on a fault cycle is unreachable once phase enters P_FAULT.
    assign core_result_ready = phase_oh_q[B_PP_FULLCHAIN_RUN] &&
                               !top1_captured_q;
    assign core_top5_ready = phase_oh_q[B_PP_FULLCHAIN_RUN] &&
                             !top5_captured_q;
    assign core_top1_fire = core_result_valid && core_result_ready;
    assign core_top5_fire = core_top5_valid && core_top5_ready;
    assign core_done_ready = phase_oh_q[B_PP_FULLCHAIN_RUN] &&
        (!batch_mode_q || !active_command_expect_result_q ||
         ((top1_captured_q || core_top1_fire) &&
          (top5_captured_q || core_top5_fire)));
    assign core_done_fire = core_done && core_done_ready;
    assign core_completion_return = core_done_seen_q || core_done ||
                                    top1_captured_q;

    // The fullchain completion is an execution certificate, not merely a
    // pulse.  Its returned identity must name the exact command accepted from
    // the batch supervisor.  The descriptor retained beside that command is
    // also checked here so a malformed Q/K/V pair/single launch cannot be
    // counted as a valid retirement even when generation/tag happen to match.
    assign active_command_context_onehot = active_command_context_q ?
                                           2'b10 : 2'b01;

    always_comb begin
        active_command_tuple_valid = 1'b0;
        unique case (active_command_kind_q)
            BATCH_KIND_FRONT: begin
                active_command_tuple_valid =
                    !active_command_pair_q &&
                    (active_command_context_mask_q ==
                     active_command_context_onehot) &&
                    (active_command_first_program_q == 7'd0) &&
                    (active_command_last_program_q == 7'd3) &&
                    (active_command_logical_count_q == 8'd4) &&
                    (active_command_p3_source_q == 2'b00) &&
                    !active_command_expect_result_q &&
                    !active_command_prestart_next_q &&
                    !active_command_prestart_carried_q &&
                    (active_command_next_context_q ==
                     ~active_command_context_q) &&
                    (active_command_adopt_prestarted_q ==
                     ((ENABLE_INTER_IMAGE_PIPELINE != 0) && (active_command_image_index_q != 16'd0)));
            end

            BATCH_KIND_P4: begin
                active_command_tuple_valid =
                    (active_command_first_program_q >= 7'd4) &&
                    (active_command_first_program_q <= 7'd6) &&
                    (active_command_last_program_q ==
                     active_command_first_program_q) &&
                    ((active_command_pair_q &&
                      !active_command_context_q &&
                      (active_command_context_mask_q == 2'b11) &&
                      (active_command_logical_count_q == 8'd2) &&
                      (active_command_p3_source_q == 2'b11)) ||
                     (!active_command_pair_q &&
                      (active_command_context_mask_q ==
                       active_command_context_onehot) &&
                      (active_command_logical_count_q == 8'd1) &&
                      (active_command_p3_source_q ==
                        active_command_context_onehot))) &&
                    !active_command_expect_result_q &&
                    !(active_command_prestart_next_q &&
                      active_command_prestart_carried_q) &&
                    (!active_command_prestart_next_q ||
                     ((ENABLE_EARLY_CONV_PRESTART != 0) &&
                      continuous_mode_q && !active_command_pair_q &&
                      active_command_has_next_image_q &&
                      (active_command_next_context_q ==
                       ~active_command_context_q))) &&
                    (!active_command_prestart_carried_q ||
                     ((ENABLE_EARLY_CONV_PRESTART != 0) &&
                      continuous_mode_q && !active_command_pair_q &&
                      !active_command_prestart_next_q &&
                      active_command_has_next_image_q &&
                      (active_command_next_context_q ==
                       ~active_command_context_q))) &&
                    !active_command_adopt_prestarted_q;
            end

            BATCH_KIND_SUFFIX: begin
                active_command_tuple_valid =
                    !active_command_pair_q &&
                    (active_command_context_mask_q ==
                     active_command_context_onehot) &&
                    ((active_command_first_program_q == 7'd5) ||
                     (active_command_first_program_q == 7'd7)) &&
                    (active_command_last_program_q == 7'd83) &&
                    (active_command_logical_count_q ==
                     ((active_command_first_program_q == 7'd5) ?
                      8'd79 : 8'd77)) &&
                    (active_command_p3_source_q == 2'b00) &&
                    active_command_expect_result_q &&
                    !active_command_adopt_prestarted_q &&
                    (active_command_next_context_q ==
                     ~active_command_context_q) &&
                    !(active_command_prestart_next_q &&
                      active_command_prestart_carried_q) &&
                    ((active_command_prestart_next_q ||
                      active_command_prestart_carried_q) ==
                     ((ENABLE_INTER_IMAGE_PIPELINE != 0) && active_command_has_next_image_q)) &&
                    (!active_command_prestart_carried_q ||
                     ((ENABLE_EARLY_CONV_PRESTART != 0) &&
                      continuous_mode_q));
            end

            BATCH_KIND_RESTORE: begin
                active_command_tuple_valid =
                    !active_command_pair_q && active_command_context_q &&
                    (active_command_context_mask_q == 2'b10) &&
                    (active_command_first_program_q == 7'd7) &&
                    (active_command_last_program_q == 7'd83) &&
                    (active_command_logical_count_q == 8'd0) &&
                    (active_command_p3_source_q == 2'b10) &&
                    !active_command_expect_result_q &&
                    !active_command_prestart_next_q &&
                    !active_command_prestart_carried_q;
            end

            default: active_command_tuple_valid = 1'b0;
        endcase
    end

    assign batch_completion_identity_fault = batch_mode_q && core_done_fire &&
        ((core_done_kind != active_command_kind_q) ||
         (core_done_context != active_command_context_q) ||
         (core_done_tag != active_command_tag_q) ||
         (core_done_generation != active_command_generation_q) ||
         (core_done_logical_count != active_command_logical_count_q));
    assign batch_completion_tuple_fault = batch_mode_q && core_done_fire &&
        !active_command_tuple_valid;
    assign batch_completion_certificate_fault =
        batch_completion_identity_fault || batch_completion_tuple_fault;

    assign next_load_image_base_ext = next_load_base_plus_stride_q;
    assign batch_load_is_last =
        ({1'b0, batch_load_image_index} + 17'd1) ==
        {1'b0, campaign_image_count_q};
    assign batch_load_address_fault = batch_mode_q && continuous_mode_q &&
        batch_load_visibility_window && batch_load_valid &&
        ((batch_load_image_index != next_load_image_index_q) ||
         next_load_misaligned_q ||
         (stream_ring_mode_q ?
          next_load_ring_oob_q :
          (batch_load_is_last ?
           next_load_ne_last_base_q :
           next_load_stride_oob_q)));
    assign active_load_image_base_addr = continuous_mode_q ?
        active_load_image_base_addr_q :
        (active_load_image_index_q == 16'd0) ? image_base_addr0_q :
        (active_load_image_index_q == 16'd1) ? image_base_addr1_q : 64'd0;
    assign batch_load_descriptor_fault = batch_mode_q &&
        batch_load_visibility_window && batch_load_valid &&
        ((batch_load_image_index >= campaign_image_count_q) ||
          (batch_load_context != batch_load_image_index[0]) ||
          (batch_load_lookahead_window &&
           !batch_load_lookahead_identity_match) ||
          batch_load_address_fault);
    assign batch_prestart_certificate_fault = batch_mode_q &&
        phase_oh_q[B_PP_BATCH_DISPATCH] && batch_command_valid &&
        ((batch_command_adopt_prestarted &&
          !batch_adopt_certificate_match) ||
         (!batch_command_adopt_prestarted &&
          (prestart_cert_valid_q || core_conv_prestart_pending) &&
          !batch_prestart_continuation_match));
    // Validation is sampled atomically with the non-bypass START tuple.  This
    // keeps the 65-bit address/range compare out of READY while preserving a
    // fail-closed response for a direct client that bypasses the AXI shell's
    // programming checks.
    assign start_stage_config_fault = start_stage_valid_q &&
        phase_oh_q[B_PP_IDLE] && !start_stage_config_valid_q;

    assign batch_final_accounting = batch_done_seen_q &&
        pipeline_quiescent && !batch_busy &&
        (batch_result_fifo_level == 2'd0) &&
        (batch_logical_retires == expected_logical_retires_q) &&
        (batch_results_emitted_i == campaign_image_count_q) &&
        (batch_physical_load_launches == campaign_image_count_q) &&
        (batch_physical_load_completions == campaign_image_count_q) &&
        (batch_physical_command_launches == expected_commands_q) &&
        (batch_physical_command_completions == expected_commands_q) &&
        (batch_p4_launches == expected_p4_q) &&
        (batch_p4_completions == expected_p4_q);

    assign raw_child_fault_event = preloader_fault || stem_adapter_fault ||
        conv_service_fault || level0_fault || level1_fault || core_fault ||
        (batch_mode_q && batch_protocol_fault);
    assign child_fault_event = child_fault_event_q;
    assign phase_start_owner_fault =
        !batch_mode_q && phase_oh_q[B_PP_FULLCHAIN_START] &&
        (!level0_compact_grant || level1_owner_compact);
    assign phase_conv_owner_fault =
        phase_oh_q[B_PP_FULLCHAIN_RUN] &&
        (!batch_mode_q || active_command_is_front) &&
        (core_inference_state <= 4'd2) && level1_owner_compact &&
        !core_completion_return;

    // G3 may retire the resident handoff before Conv completes.  The
    // inference supervisor can consequently jump directly from its Conv-run
    // state to Transformer-start, without spending cycles in the historical
    // handoff-start/run states that used to hide the level-1 owner switch.
    // A missing grant and a held Transformer ARVALID are therefore legal
    // ready/valid backpressure while u_level1_compute_owner warms up.  The mux
    // guarantees compact_arready=0 until owner_compact_q is set.  Treat only
    // an actually accepted request without the grant as a protocol fault;
    // faulting on the merely asserted ARVALID made the timing-clean P69 image
    // fail deterministically at the Conv-to-Transformer boundary.
    assign phase_transformer_accept_fault =
        phase_oh_q[B_PP_FULLCHAIN_RUN] && transformer_axi_arvalid &&
        transformer_axi_arready && !level1_compact_grant;
    assign phase_cross_owner_fault =
        phase_oh_q[B_PP_FULLCHAIN_RUN] && level1_owner_compact &&
        (!batch_mode_q || active_command_is_front) &&
        (conv_service_busy || conv_axi_arvalid);
    assign phase_late_preload_fault = preloader_rd_cmd_valid &&
        (batch_mode_q ? bl_state_oh_q[B_BL_IDLE] :
         (!phase_oh_q[B_PP_PRELOAD_START] &&
          !phase_oh_q[B_PP_PRELOAD_RUN]));
    assign phase_activation_ddr_fault =
        (conv_activation_ddr_requests != 0) ||
        (transformer_activation_ddr_requests != 0);
    assign phase_protocol_fault =
        phase_start_owner_fault || phase_conv_owner_fault ||
        phase_transformer_accept_fault || phase_cross_owner_fault ||
        phase_late_preload_fault || phase_activation_ddr_fault ||
        batch_completion_certificate_fault || batch_load_descriptor_fault ||
        batch_prestart_certificate_fault || start_stage_config_fault;
    assign active_fault_event = !internal_clear &&
                                (child_fault_event ||
                                 phase_protocol_fault_event_q);
    always_comb begin
        phase_protocol_fault_code = 16'h0500;
        if (phase_start_owner_fault)
            phase_protocol_fault_code = 16'h0501;
        else if (phase_conv_owner_fault)
            phase_protocol_fault_code = 16'h0502;
        else if (phase_transformer_accept_fault)
            phase_protocol_fault_code = 16'h0503;
        else if (phase_cross_owner_fault)
            phase_protocol_fault_code = 16'h0504;
        else if (phase_late_preload_fault)
            phase_protocol_fault_code = 16'h0505;
        else if (phase_activation_ddr_fault)
            phase_protocol_fault_code = 16'h0506;
        else if (batch_completion_certificate_fault)
            phase_protocol_fault_code = 16'h0507;
        else if (batch_load_descriptor_fault)
            phase_protocol_fault_code = 16'h0508;
        else if (batch_prestart_certificate_fault)
            phase_protocol_fault_code = 16'h0509;
        else if (start_stage_config_fault)
            phase_protocol_fault_code = 16'h050a;
    end

    always_comb begin
        selected_fault_code = 16'h0000;
        if (stem_adapter_fault)
            selected_fault_code = 16'h0101;
        else if (preloader_fault)
            selected_fault_code = 16'h0102;
        else if (level0_fault)
            selected_fault_code = 16'h0201;
        else if (conv_service_fault)
            selected_fault_code = 16'h0301;
        else if (level1_fault)
            selected_fault_code = 16'h0202;
        else if (core_fault)
            selected_fault_code = 16'h0401;
        else if (batch_mode_q && batch_protocol_fault)
            selected_fault_code = {8'h06, batch_fault_code};
        else if (phase_protocol_fault_event_q)
            selected_fault_code = phase_protocol_fault_code_q;
    end

    // Every child fault source is already sticky until clear.  Preserve raw
    // child and local-protocol predicates only as immediate fail-stop terms,
    // while sampled copies drive the global phase transition and detailed
    // fault-code bank.  This prevents shared owner/AXI READY cones from
    // crossing the complete pipeline state bank in one cycle.  The protocol
    // code is captured atomically with its event because several predicates
    // are legal one-cycle pulses.
    always_ff @(posedge clk) begin
        if (!rst_n || internal_clear) begin
            child_fault_event_q <= 1'b0;
            phase_protocol_fault_event_q <= 1'b0;
            phase_protocol_fault_code_q <= 16'd0;
        end else begin
            child_fault_event_q <= raw_child_fault_event;
            phase_protocol_fault_event_q <= phase_protocol_fault;
            if (phase_protocol_fault)
                phase_protocol_fault_code_q <= phase_protocol_fault_code;
        end
    end

    // Local fail-stop remains immediate: a raw child/protocol event suppresses
    // result/done and all internal handshakes in the cycle in which it is
    // observed.  Publish the fault to the AXI-Lite shell only from the sampled
    // event roots, however.  Otherwise a child READY/FSM cone crosses every
    // nested owner and fault reducer before reaching the shell's sticky fault
    // bank.  The child has already closed its own ingress in that raw cycle,
    // and result_valid above is masked by fail_stop_fault, so this one-cycle
    // reporting relay cannot admit a completion or an external transaction.
    assign fail_stop_fault = local_fault_q || raw_child_fault_event ||
                             child_fault_event_q || phase_protocol_fault ||
                             phase_protocol_fault_event_q ||
                             phase_oh_q[B_PP_FAULT];
    assign control_fault_active = local_fault_q || child_fault_event_q ||
                                  phase_protocol_fault_event_q ||
                                  phase_oh_q[B_PP_FAULT];
    assign fault = control_fault_active;
    assign count_total = !phase_oh_q[B_PP_IDLE] &&
                         !phase_oh_q[B_PP_RESULT] &&
                         !phase_oh_q[B_PP_FAULT];
    assign count_preload = phase_oh_q[B_PP_CLEAR] ||
                           phase_oh_q[B_PP_PRELOAD_START] ||
                           phase_oh_q[B_PP_PRELOAD_RUN] ||
                           (batch_mode_q &&
                            !bl_state_oh_q[B_BL_IDLE]);
    assign count_owner = phase_oh_q[B_PP_CONV_OWNER_ACQUIRE] ||
                         phase_oh_q[B_PP_TRANSFORMER_OWNER_RELEASE] ||
                         phase_oh_q[B_PP_CONV_OWNER_RELEASE];
    assign count_fullchain = phase_oh_q[B_PP_FULLCHAIN_START] ||
                             phase_oh_q[B_PP_FULLCHAIN_RUN] ||
                             phase_oh_q[B_PP_BATCH_COMMAND_RETURN];

    always_comb begin
        status = 32'd0;
        status[0] = start_ready;
        status[1] = busy;
        status[2] = done;
        // Keep the local diagnostic surface fail-stop in the raw detection
        // cycle even though the external fault pin is a registered report.
        status[3] = fail_stop_fault;
        status[4] = result_valid;
        status[5] = top1_captured_q;
        status[6] = top5_captured_q;
        status[7] = stem_static_loaded;
        status[11:8] = phase_q;
        status[15:12] = core_inference_state;
        status[16] = level0_owner_compact;
        status[17] = level1_owner_compact;
        status[18] = level0_transaction_outstanding;
        status[19] = level1_transaction_outstanding;
        status[20] = level0_switch_pending;
        status[21] = level1_switch_pending;
        status[22] = core_busy;
        status[23] = preloader_busy;
        status[24] = conv_service_busy;
        status[25] = preloader_cold_load;
        status[26] = (SHARE_COMPUTE_FABRIC != 0);
        status[27] = (USE_SIGNED12_IDENTITY != 0);
        status[28] = (PE_COUNT == 24);
        status[29] = hp_transaction_outstanding;
        status[30] = m_axi_arvalid;
        status[31] = m_axi_rready;
    end

    // Continuous-campaign address generation is deliberately isolated from
    // the main phase/control register bank.  Preview the host configuration
    // throughout P_IDLE, where the shell contract holds it stable, so neither
    // start_fire nor its global fault/READY cone selects the 65-bit adder.
    // Once a load has been accepted, BL_START and the already sampled active
    // descriptor form a local registered certificate.  Advancing from that
    // certificate keeps batch_load_fire/fault out of the recurrence carry
    // chain and preserves the original externally visible load timing.
    wire next_load_ring_wrap_c = stream_ring_mode_q &&
        (!next_load_ne_last_base_q || next_load_stride_oob_q);
    wire [63:0] next_load_adv_base_c = next_load_ring_wrap_c ?
        image_base_addr0_q : next_load_base_plus_stride_q[63:0];

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            next_load_image_index_q <= 16'd0;
            next_load_image_base_q <= 64'd0;
            next_load_base_plus_stride_q <= 65'd0;
            next_load_advance_q <= 1'b0;
            active_load_image_base_addr_q <= 64'd0;
        end else if (phase_oh_q[B_PP_IDLE] && start_stage_valid_q) begin
            next_load_image_index_q <= 16'd0;
            next_load_image_base_q <= start_stage_image_base_addr_q;
            next_load_base_plus_stride_q <=
                {1'b0, start_stage_image_base_addr_q} +
                {1'b0, start_stage_image_stride_q};
            next_load_advance_q <= 1'b0;
            active_load_image_base_addr_q <=
                start_stage_image_base_addr_q;
        end else if (phase_oh_q[B_PP_IDLE]) begin
            next_load_image_index_q <= 16'd0;
            next_load_image_base_q <= image_base_addr;
            next_load_base_plus_stride_q <=
                {1'b0, image_base_addr} + {1'b0, image_stride};
            next_load_advance_q <= 1'b0;
            active_load_image_base_addr_q <= image_base_addr;
        end else begin
            // Previewing while the loader slot is empty removes the complete
            // quiescent/fault READY cone from this 64-bit payload register.
            // The value freezes as soon as BL_START is entered.
            if (batch_mode_q && continuous_mode_q &&
                bl_state_oh_q[B_BL_IDLE])
                active_load_image_base_addr_q <= next_load_image_base_q;
            if (bl_state_oh_q[B_BL_IDLE]) begin
                next_load_advance_q <= 1'b0;
            end else if (bl_state_oh_q[B_BL_START] &&
                         !next_load_advance_q) begin
                // BL_START may wait for preloader READY for more than one
                // cycle, so retain a one-bit guard and advance exactly once.
                next_load_advance_q <= 1'b1;
                if (continuous_mode_q &&
                    ((active_load_image_index_q + 16'd1) !=
                     campaign_image_count_q)) begin
                    next_load_image_index_q <=
                        next_load_image_index_q + 16'd1;
                    next_load_image_base_q <= next_load_adv_base_c;
                    next_load_base_plus_stride_q <=
                        {1'b0, next_load_adv_base_c} +
                        {1'b0, image_stride_q};
                end
            end
        end
    end

    // Pre-register the 64/65-bit campaign load address bounds checks & streaming credit.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            next_load_misaligned_q <= 1'b0;
            next_load_ne_last_base_q <= 1'b0;
            next_load_stride_oob_q <= 1'b0;
            next_load_ring_oob_q <= 1'b0;
            stream_load_credit_ok_q <= 1'b1;
            stream_starve_cycles_q <= 32'd0;
        end else begin
            next_load_misaligned_q <= (next_load_image_base_q[5:0] != 6'd0);
            next_load_ne_last_base_q <=
                (next_load_image_base_q != campaign_last_image_base_q);
            next_load_stride_oob_q <=
                (next_load_base_plus_stride_q >
                 {1'b0, campaign_last_image_base_q}) ||
                (next_load_base_plus_stride_q > (65'd1 << AXI_ADDR_W));
            next_load_ring_oob_q <=
                (|next_load_image_base_q[63:32]) ||
                (|image_base_addr0_q[63:32]) ||
                (|campaign_last_image_base_q[63:32]) ||
                (next_load_image_base_q[31:0] < image_base_addr0_q[31:0]) ||
                (next_load_image_base_q[31:0] > campaign_last_image_base_q[31:0]);
            if (phase_oh_q[B_PP_IDLE]) begin
                stream_load_credit_ok_q <=
                    !(start_stage_valid_q ? start_stage_stream_ring_mode_q :
                                            (continuous_mode && stream_ring_mode)) ||
                    (stream_write_seq != 32'd0);
                if (start_fire)
                    stream_starve_cycles_q <= 32'd0;
            end else begin
                stream_load_credit_ok_q <= !stream_ring_mode_q ||
                    (stream_write_seq > {16'd0, next_load_image_index_q});
                if (batch_mode_q && continuous_mode_q && stream_ring_mode_q &&
                    batch_load_valid && bl_state_oh_q[B_BL_IDLE] &&
                    batch_load_visibility_window && !stream_load_credit_ok_q &&
                    !control_fault_active) begin
                    stream_starve_cycles_q <= stream_starve_cycles_q + 32'd1;
                end
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear_fire) begin
        if (batch_load_address_fault !== (
            batch_mode_q && continuous_mode_q &&
            batch_load_visibility_window && batch_load_valid &&
            ((batch_load_image_index != next_load_image_index_q) ||
             (next_load_image_base_q[5:0] != 6'd0) ||
             (stream_ring_mode_q ?
              ((next_load_image_base_q < image_base_addr0_q) ||
               (next_load_image_base_q > campaign_last_image_base_q)) :
              (batch_load_is_last ?
               (next_load_image_base_q != campaign_last_image_base_q) :
               ((next_load_image_base_ext >
                 {1'b0, campaign_last_image_base_q}) ||
                (next_load_image_base_ext > (65'd1 << AXI_ADDR_W))))))))
            $fatal(1, "V5_P24_PRODUCTION_LOAD_ADDRESS_FAULT_CUT_DRIFT");
    end
    // synthesis translate_on
`endif

    wire bl_force_idle = clear_fire || internal_clear ||
        (!active_fault_event && phase_oh_q[B_PP_IDLE] && start_fire);
    wire bl_run_en = !bl_force_idle && !batch_load_fire && batch_mode_q;
    wire bl_oh_zero = ~|bl_state_oh_q;

    always_comb begin
        bl_state_oh_d[B_BL_IDLE] = bl_force_idle ||
            (!batch_load_fire &&
             (!batch_mode_q || bl_state_oh_q[B_BL_IDLE] ||
              (bl_state_oh_q[B_BL_RETURN] && batch_load_return_fire) ||
              bl_oh_zero));
        bl_state_oh_d[B_BL_START] = !bl_force_idle &&
            (batch_load_fire ||
             (batch_mode_q && bl_state_oh_q[B_BL_START] &&
              !(preloader_start_valid && preloader_start_ready)));
        bl_state_oh_d[B_BL_RUN] = bl_run_en &&
            ((bl_state_oh_q[B_BL_START] &&
              preloader_start_valid && preloader_start_ready) ||
             (bl_state_oh_q[B_BL_RUN] && !preloader_done));
        bl_state_oh_d[B_BL_RETURN] = bl_run_en &&
            ((bl_state_oh_q[B_BL_RUN] && preloader_done) ||
             (bl_state_oh_q[B_BL_RETURN] && !batch_load_return_fire));
    end

    wire pp_step_en = !clear_fire && !active_fault_event;
    wire pp_oh_zero = ~|phase_oh_q;
    wire pp_batch_start_done = batch_start_valid && batch_start_ready;
    wire pp_cmd_fire = batch_command_valid && batch_command_ready;
    wire pp_preload_start_done = preloader_start_valid && preloader_start_ready;
    wire pp_conv_acq_done = (STATIC_SHARED_ARRAY != 0) ?
        (level0_compact_grant && !level1_owner_compact) :
        (level0_compact_grant && !level0_switch_pending &&
         !level0_transaction_outstanding && !level1_owner_compact);
    wire pp_fc_start_done = core_start_valid && core_start_ready;
    wire pp_fc_run_legacy_done = (core_done_seen_q || core_done) &&
        (top1_captured_q || core_top1_fire) &&
        (top5_captured_q || core_top5_fire);
    wire pp_fc_run_done = batch_mode_q ? core_done_fire : pp_fc_run_legacy_done;
    wire pp_tf_rel_done = ((STATIC_SHARED_ARRAY != 0) && core_conv_prestart_pending) ?
        (!transformer_axi_arvalid && !tf_port_busy &&
         !(level1_arb_transaction_outstanding && !level1_arb_transaction_owner_loader) &&
         !(level1_arb_issue_pending && !level1_arb_issue_owner_loader)) :
        (!level1_owner_compact && !level1_switch_pending && !level1_transaction_outstanding && !tf_port_busy);
    wire pp_conv_rel_done = ((STATIC_SHARED_ARRAY != 0) && core_conv_prestart_pending) ? 1'b1 :
        (!level0_owner_compact && !level0_switch_pending && !level0_transaction_outstanding);
    wire pp_result_done = !batch_mode_q && result_valid && result_ready;

    always_comb begin
        phase_oh_d[B_PP_IDLE] = clear_fire ||
            (pp_step_en &&
             ((phase_oh_q[B_PP_IDLE] && !start_fire) ||
              (phase_oh_q[B_PP_RESULT] && pp_result_done)));
        phase_oh_d[B_PP_CLEAR] = pp_step_en &&
            ((phase_oh_q[B_PP_IDLE] && start_fire) ||
             (phase_oh_q[B_PP_CLEAR] && !internal_clear_complete));
        phase_oh_d[B_PP_PRELOAD_START] = pp_step_en &&
            ((phase_oh_q[B_PP_CLEAR] && internal_clear_complete && !batch_mode_q) ||
             (phase_oh_q[B_PP_PRELOAD_START] && !pp_preload_start_done));
        phase_oh_d[B_PP_PRELOAD_RUN] = pp_step_en &&
            ((phase_oh_q[B_PP_PRELOAD_START] && pp_preload_start_done) ||
             (phase_oh_q[B_PP_PRELOAD_RUN] && !preloader_done));
        phase_oh_d[B_PP_CONV_OWNER_ACQUIRE] = pp_step_en &&
            ((phase_oh_q[B_PP_BATCH_DISPATCH] && !batch_final_accounting &&
              pp_cmd_fire && (batch_command_kind == BATCH_KIND_FRONT)) ||
             (phase_oh_q[B_PP_PRELOAD_RUN] && preloader_done) ||
             (phase_oh_q[B_PP_CONV_OWNER_ACQUIRE] && !pp_conv_acq_done));
        phase_oh_d[B_PP_FULLCHAIN_START] = pp_step_en &&
            ((phase_oh_q[B_PP_BATCH_DISPATCH] && !batch_final_accounting &&
              pp_cmd_fire && (batch_command_kind != BATCH_KIND_FRONT)) ||
             (phase_oh_q[B_PP_CONV_OWNER_ACQUIRE] && pp_conv_acq_done) ||
             (phase_oh_q[B_PP_FULLCHAIN_START] && !pp_fc_start_done));
        phase_oh_d[B_PP_FULLCHAIN_RUN] = pp_step_en &&
            ((phase_oh_q[B_PP_FULLCHAIN_START] && pp_fc_start_done) ||
             (phase_oh_q[B_PP_FULLCHAIN_RUN] && !pp_fc_run_done));
        phase_oh_d[B_PP_TRANSFORMER_OWNER_RELEASE] = pp_step_en &&
            ((phase_oh_q[B_PP_FULLCHAIN_RUN] && !batch_mode_q && pp_fc_run_legacy_done) ||
             (phase_oh_q[B_PP_BATCH_COMMAND_RETURN] && batch_command_return_fire) ||
             (phase_oh_q[B_PP_TRANSFORMER_OWNER_RELEASE] && !pp_tf_rel_done));
        phase_oh_d[B_PP_CONV_OWNER_RELEASE] = pp_step_en &&
            ((phase_oh_q[B_PP_TRANSFORMER_OWNER_RELEASE] && pp_tf_rel_done) ||
             (phase_oh_q[B_PP_CONV_OWNER_RELEASE] && !pp_conv_rel_done));
        phase_oh_d[B_PP_RESULT] = pp_step_en &&
            ((phase_oh_q[B_PP_BATCH_DISPATCH] && batch_final_accounting) ||
             (phase_oh_q[B_PP_CONV_OWNER_RELEASE] && pp_conv_rel_done &&
              (!batch_mode_q || batch_final_accounting)) ||
             (phase_oh_q[B_PP_RESULT] && !pp_result_done));
        phase_oh_d[B_PP_BATCH_START] = pp_step_en &&
            ((phase_oh_q[B_PP_CLEAR] && internal_clear_complete && batch_mode_q) ||
             (phase_oh_q[B_PP_BATCH_START] && !pp_batch_start_done));
        phase_oh_d[B_PP_BATCH_DISPATCH] = pp_step_en &&
            ((phase_oh_q[B_PP_BATCH_START] && pp_batch_start_done) ||
             (phase_oh_q[B_PP_BATCH_DISPATCH] && !batch_final_accounting && !pp_cmd_fire) ||
             phase_oh_q[B_PP_BATCH_LOAD_RETURN] ||
             (phase_oh_q[B_PP_CONV_OWNER_RELEASE] && pp_conv_rel_done &&
              batch_mode_q && !batch_final_accounting));
        phase_oh_d[B_PP_BATCH_LOAD_RETURN] = 1'b0;
        phase_oh_d[B_PP_BATCH_COMMAND_RETURN] = pp_step_en &&
            ((phase_oh_q[B_PP_FULLCHAIN_RUN] && batch_mode_q && core_done_fire) ||
             (phase_oh_q[B_PP_BATCH_COMMAND_RETURN] && !batch_command_return_fire));
        phase_oh_d[B_PP_FAULT] = !clear_fire &&
            (active_fault_event || phase_oh_q[B_PP_FAULT] || pp_oh_zero);
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic [3:0] bl_state_oh_d_ref;
    logic [14:0] phase_oh_d_ref;
    always_comb begin
        bl_state_oh_d_ref = bl_state_oh_q;
        if (clear_fire || internal_clear)
            bl_state_oh_d_ref = OH_BL_IDLE;
        else if (!active_fault_event && phase_oh_q[B_PP_IDLE] && start_fire)
            bl_state_oh_d_ref = OH_BL_IDLE;
        else if (batch_load_fire)
            bl_state_oh_d_ref = 4'b0010;
        else if (batch_mode_q) begin
            case (1'b1)
                bl_state_oh_q[B_BL_IDLE]: bl_state_oh_d_ref = OH_BL_IDLE;
                bl_state_oh_q[B_BL_START]:
                    if (preloader_start_valid && preloader_start_ready)
                        bl_state_oh_d_ref = 4'b0100;
                bl_state_oh_q[B_BL_RUN]:
                    if (preloader_done)
                        bl_state_oh_d_ref = 4'b1000;
                bl_state_oh_q[B_BL_RETURN]:
                    if (batch_load_return_fire)
                        bl_state_oh_d_ref = OH_BL_IDLE;
                default: bl_state_oh_d_ref = OH_BL_IDLE;
            endcase
        end else begin
            bl_state_oh_d_ref = OH_BL_IDLE;
        end

        phase_oh_d_ref = phase_oh_q;
        if (clear_fire)
            phase_oh_d_ref = OH_PP_IDLE;
        else if (active_fault_event)
            phase_oh_d_ref = 15'b1 << B_PP_FAULT;
        else begin
            case (1'b1)
                phase_oh_q[B_PP_IDLE]: if (start_fire) phase_oh_d_ref = 15'b1 << B_PP_CLEAR;
                phase_oh_q[B_PP_CLEAR]: if (internal_clear_complete) phase_oh_d_ref = batch_mode_q ? (15'b1 << B_PP_BATCH_START) : (15'b1 << B_PP_PRELOAD_START);
                phase_oh_q[B_PP_BATCH_START]: if (batch_start_valid && batch_start_ready) phase_oh_d_ref = 15'b1 << B_PP_BATCH_DISPATCH;
                phase_oh_q[B_PP_BATCH_DISPATCH]: if (batch_final_accounting) phase_oh_d_ref = 15'b1 << B_PP_RESULT; else if (batch_command_valid && batch_command_ready) phase_oh_d_ref = (batch_command_kind == BATCH_KIND_FRONT) ? (15'b1 << B_PP_CONV_OWNER_ACQUIRE) : (15'b1 << B_PP_FULLCHAIN_START);
                phase_oh_q[B_PP_PRELOAD_START]: if (preloader_start_valid && preloader_start_ready) phase_oh_d_ref = 15'b1 << B_PP_PRELOAD_RUN;
                phase_oh_q[B_PP_PRELOAD_RUN]: if (preloader_done) phase_oh_d_ref = 15'b1 << B_PP_CONV_OWNER_ACQUIRE;
                phase_oh_q[B_PP_BATCH_LOAD_RETURN]: phase_oh_d_ref = 15'b1 << B_PP_BATCH_DISPATCH;
                phase_oh_q[B_PP_CONV_OWNER_ACQUIRE]: if (pp_conv_acq_done) phase_oh_d_ref = 15'b1 << B_PP_FULLCHAIN_START;
                phase_oh_q[B_PP_FULLCHAIN_START]: if (pp_fc_start_done) phase_oh_d_ref = 15'b1 << B_PP_FULLCHAIN_RUN;
                phase_oh_q[B_PP_FULLCHAIN_RUN]: if (batch_mode_q) begin if (core_done_fire) phase_oh_d_ref = 15'b1 << B_PP_BATCH_COMMAND_RETURN; end else if (pp_fc_run_legacy_done) phase_oh_d_ref = 15'b1 << B_PP_TRANSFORMER_OWNER_RELEASE;
                phase_oh_q[B_PP_BATCH_COMMAND_RETURN]: if (batch_command_return_fire) phase_oh_d_ref = 15'b1 << B_PP_TRANSFORMER_OWNER_RELEASE;
                phase_oh_q[B_PP_TRANSFORMER_OWNER_RELEASE]: if (pp_tf_rel_done) phase_oh_d_ref = 15'b1 << B_PP_CONV_OWNER_RELEASE;
                phase_oh_q[B_PP_CONV_OWNER_RELEASE]: if (pp_conv_rel_done) phase_oh_d_ref = batch_mode_q ? (batch_final_accounting ? (15'b1 << B_PP_RESULT) : (15'b1 << B_PP_BATCH_DISPATCH)) : (15'b1 << B_PP_RESULT);
                phase_oh_q[B_PP_RESULT]: if (pp_result_done) phase_oh_d_ref = OH_PP_IDLE;
                phase_oh_q[B_PP_FAULT]: phase_oh_d_ref = 15'b1 << B_PP_FAULT;
                default: phase_oh_d_ref = 15'b1 << B_PP_FAULT;
            endcase
        end
    end
    always_ff @(posedge clk) if (rst_n && $onehot0(phase_oh_q) && $onehot0(bl_state_oh_q)) begin
        if (bl_state_oh_d !== bl_state_oh_d_ref)
            $fatal(1, "V5_PP_BL_OH_EQ_DRIFT got=%b exp=%b", bl_state_oh_d, bl_state_oh_d_ref);
        if (phase_oh_d !== phase_oh_d_ref)
            $fatal(1, "V5_PP_PHASE_OH_EQ_DRIFT got=%b exp=%b", phase_oh_d, phase_oh_d_ref);
    end
    // synthesis translate_on
`endif

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            phase_oh_q <= OH_PP_IDLE;
            bl_state_oh_q <= OH_BL_IDLE;
            phase_l0_legacy_win_q <= 1'b0;
            phase_l0_batch_win_q <= 1'b0;
        end else begin
            phase_oh_q <= phase_oh_d;
            bl_state_oh_q <= bl_state_oh_d;
            phase_l0_legacy_win_q <=
                phase_oh_d[B_PP_CONV_OWNER_ACQUIRE] ||
                phase_oh_d[B_PP_FULLCHAIN_START] ||
                phase_oh_d[B_PP_FULLCHAIN_RUN] ||
                phase_oh_d[B_PP_TRANSFORMER_OWNER_RELEASE];
            phase_l0_batch_win_q <=
                phase_oh_d[B_PP_CONV_OWNER_ACQUIRE] ||
                phase_oh_d[B_PP_FULLCHAIN_START] ||
                phase_oh_d[B_PP_FULLCHAIN_RUN] ||
                phase_oh_d[B_PP_BATCH_COMMAND_RETURN] ||
                phase_oh_d[B_PP_TRANSFORMER_OWNER_RELEASE];
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            local_fault_q <= 1'b0;
            fault_code_q <= 16'd0;
            run_nonce_q <= 32'd0;
            done_nonce_q <= 32'd0;
            batch_mode_q <= 1'b0;
            batch_generation_q <= 8'd0;
            image_base_addr0_q <= 64'd0;
            image_base_addr1_q <= 64'd0;
            continuous_mode_q <= 1'b0;
            stream_ring_mode_q <= 1'b0;
            campaign_image_count_q <= 16'd0;
            image_stride_q <= 64'd0;
            campaign_last_image_base_q <= 64'd0;
            expected_logical_retires_q <= 16'd0;
            expected_commands_q <= 8'd0;
            expected_p4_q <= 8'd0;
            batch_done_seen_q <= 1'b0;
            active_load_generation_q <= 8'd0;
            active_load_tag_q <= 4'd0;
            active_load_image_index_q <= 16'd0;
            active_load_context_q <= 1'b0;
            active_command_kind_q <= BATCH_KIND_FRONT;
            active_command_is_front_q <= 1'b1;
            active_command_is_front_l0_q <= 1'b1;
            active_command_is_transformer_q <= 1'b0;
            active_command_is_restore_q <= 1'b0;
            active_command_image_index_q <= 16'd0;
            active_command_has_next_image_q <= 1'b0;
            active_command_context_q <= 1'b0;
            active_command_context_mask_q <= 2'b01;
            active_command_tag_q <= 4'd0;
            active_command_generation_q <= 8'd0;
            active_command_first_program_q <= 7'd0;
            active_command_last_program_q <= 7'd0;
            active_command_logical_count_q <= 8'd0;
            active_command_p3_source_q <= 2'b00;
            active_command_expect_result_q <= 1'b0;
            active_command_pair_q <= 1'b0;
            active_command_prestart_next_q <= 1'b0;
            active_command_prestart_carried_q <= 1'b0;
            active_command_next_context_q <= 1'b1;
            active_command_adopt_prestarted_q <= 1'b0;
            top1_captured_q <= 1'b0;
            top5_captured_q <= 1'b0;
            core_done_seen_q <= 1'b0;
            top1_index_q <= 10'd0;
            top1_logit_q <= 32'sd0;
            top5_indices_q <= 50'd0;
            top5_logits_q <= 160'sd0;
        end else if (clear_fire) begin
            local_fault_q <= 1'b0;
            fault_code_q <= 16'd0;
            run_nonce_q <= 32'd0;
            done_nonce_q <= 32'd0;
            batch_mode_q <= 1'b0;
            batch_generation_q <= 8'd0;
            image_base_addr0_q <= 64'd0;
            image_base_addr1_q <= 64'd0;
            continuous_mode_q <= 1'b0;
            stream_ring_mode_q <= 1'b0;
            campaign_image_count_q <= 16'd0;
            image_stride_q <= 64'd0;
            campaign_last_image_base_q <= 64'd0;
            expected_logical_retires_q <= 16'd0;
            expected_commands_q <= 8'd0;
            expected_p4_q <= 8'd0;
            batch_done_seen_q <= 1'b0;
            active_load_generation_q <= 8'd0;
            active_load_tag_q <= 4'd0;
            active_load_image_index_q <= 16'd0;
            active_load_context_q <= 1'b0;
            active_command_kind_q <= BATCH_KIND_FRONT;
            active_command_is_front_q <= 1'b1;
            active_command_is_front_l0_q <= 1'b1;
            active_command_is_transformer_q <= 1'b0;
            active_command_is_restore_q <= 1'b0;
            active_command_image_index_q <= 16'd0;
            active_command_has_next_image_q <= 1'b0;
            active_command_context_q <= 1'b0;
            active_command_context_mask_q <= 2'b01;
            active_command_tag_q <= 4'd0;
            active_command_generation_q <= 8'd0;
            active_command_first_program_q <= 7'd0;
            active_command_last_program_q <= 7'd0;
            active_command_logical_count_q <= 8'd0;
            active_command_p3_source_q <= 2'b00;
            active_command_expect_result_q <= 1'b0;
            active_command_pair_q <= 1'b0;
            active_command_prestart_next_q <= 1'b0;
            active_command_prestart_carried_q <= 1'b0;
            active_command_next_context_q <= 1'b1;
            active_command_adopt_prestarted_q <= 1'b0;
            top1_captured_q <= 1'b0;
            top5_captured_q <= 1'b0;
            core_done_seen_q <= 1'b0;
            top1_index_q <= 10'd0;
            top1_logit_q <= 32'sd0;
            top5_indices_q <= 50'd0;
            top5_logits_q <= 160'sd0;
        end else begin
            if (batch_mode_q && batch_done)
                batch_done_seen_q <= 1'b1;

            // Configuration inputs are stable while IDLE.  Preview the wide
            // payloads throughout that window and let start_fire commit only
            // the narrow operational state.  This keeps the global start
            // READY/fault cone out of the CE pins of the configuration bank;
            // the values freeze on the same edge that leaves P_IDLE.
            if (phase_oh_q[B_PP_IDLE]) begin
                automatic logic [15:0] idle_eff_cnt_c = start_stage_valid_q ?
                    start_stage_effective_campaign_count_q :
                    effective_campaign_count;
                batch_generation_q <= start_stage_valid_q ?
                    start_stage_batch_generation_q : batch_generation;
                image_base_addr0_q <= start_stage_valid_q ?
                    start_stage_image_base_addr_q : image_base_addr;
                image_base_addr1_q <= start_stage_valid_q ?
                    start_stage_image_base_addr1_q : image_base_addr1;
                continuous_mode_q <= start_stage_valid_q ?
                    start_stage_continuous_mode_q : continuous_mode;
                stream_ring_mode_q <= start_stage_valid_q ?
                    start_stage_stream_ring_mode_q :
                    (continuous_mode && stream_ring_mode);
                campaign_image_count_q <= idle_eff_cnt_c;
                image_stride_q <= start_stage_valid_q ?
                    start_stage_image_stride_q : image_stride;
                campaign_last_image_base_q <= start_stage_valid_q ?
                    start_stage_campaign_last_image_base_q :
                    campaign_last_image_base;
                expected_logical_retires_q <=
                    (idle_eff_cnt_c << 6) +
                    (idle_eff_cnt_c << 4) +
                    (idle_eff_cnt_c << 2);
                expected_commands_q <=
                    (idle_eff_cnt_c[7:0] << 2) +
                    idle_eff_cnt_c[7:0];
                expected_p4_q <=
                    (idle_eff_cnt_c[7:0] << 1) +
                    idle_eff_cnt_c[7:0];
            end

            // The fullchain holds each result payload stable with VALID.
            // Preview each wide bus only until its handshake is captured,
            // then freeze it while fullchain done and scheduler commit catch
            // up.  The local sticky certificate remains the payload CE, so a
            // shared-compute fault reduction is not fanned into 242 flops.
            if (phase_oh_q[B_PP_FULLCHAIN_RUN] && !top1_captured_q) begin
                top1_index_q <= core_top1_index;
                top1_logit_q <= core_top1_logit;
            end
            if (phase_oh_q[B_PP_FULLCHAIN_RUN] && !top5_captured_q) begin
                top5_indices_q <= core_top5_indices;
                top5_logits_q <= core_top5_logits;
            end
            if (core_top1_fire) begin
                top1_captured_q <= 1'b1;
            end
            if (core_top5_fire) begin
                top5_captured_q <= 1'b1;
            end
            if (core_done_fire)
                core_done_seen_q <= 1'b1;

            // Descriptor payloads are sampled throughout their stable source
            // windows and frozen once the corresponding state leaves idle.
            // Acceptance still occurs only on the original ready/valid fire;
            // this changes no scheduling decision while preventing that deep
            // READY cone from becoming every payload register's clock enable.
            if (batch_mode_q && bl_state_oh_q[B_BL_IDLE]) begin
                active_load_generation_q <= batch_load_generation;
                active_load_tag_q <= batch_load_tag;
                active_load_image_index_q <= batch_load_image_index;
                active_load_context_q <= batch_load_context;
            end
            if (phase_oh_q[B_PP_BATCH_DISPATCH]) begin
                active_command_kind_q <= batch_command_kind;
                active_command_is_front_q <=
                    (batch_command_kind == BATCH_KIND_FRONT);
                active_command_is_front_l0_q <=
                    (batch_command_kind == BATCH_KIND_FRONT);
                active_command_is_transformer_q <=
                    (batch_command_kind == BATCH_KIND_P4) ||
                    (batch_command_kind == BATCH_KIND_SUFFIX);
                active_command_is_restore_q <=
                    (batch_command_kind == BATCH_KIND_RESTORE);
                active_command_image_index_q <= batch_command_image_index;
                active_command_has_next_image_q <=
                    (({1'b0, batch_command_image_index} + 17'd1) <
                     {1'b0, batch_active_image_count});
                active_command_context_q <= batch_command_context;
                active_command_context_mask_q <=
                    batch_command_context_mask;
                active_command_tag_q <= batch_command_tag;
                active_command_generation_q <= batch_command_generation;
                active_command_first_program_q <=
                    batch_command_first_program;
                active_command_last_program_q <=
                    batch_command_last_program;
                active_command_logical_count_q <=
                    batch_command_logical_count;
                active_command_p3_source_q <= batch_command_p3_source;
                active_command_expect_result_q <=
                    batch_command_expect_result;
                active_command_pair_q <= batch_command_pair;
                active_command_prestart_next_q <=
                    batch_command_prestart_next;
                active_command_prestart_carried_q <=
                    batch_command_valid && batch_prestart_continuation_match;
                active_command_next_context_q <=
                    batch_command_next_context;
                active_command_adopt_prestarted_q <=
                    batch_command_adopt_prestarted;
            end

            if (active_fault_event) begin
                local_fault_q <= 1'b1;
                if (!local_fault_q)
                    fault_code_q <= selected_fault_code;
            end else begin
                case (1'b1)
                    phase_oh_q[B_PP_IDLE]: begin
                        if (start_fire) begin
                            local_fault_q <= 1'b0;
                            fault_code_q <= 16'd0;
                            run_nonce_q <= start_stage_nonce_q;
                            done_nonce_q <= 32'd0;
                            batch_mode_q <= 1'b1;
                            batch_done_seen_q <= 1'b0;
                            top1_captured_q <= 1'b0;
                            top5_captured_q <= 1'b0;
                            core_done_seen_q <= 1'b0;
                        end
                    end

                    phase_oh_q[B_PP_BATCH_DISPATCH]: begin
                        if (batch_final_accounting) begin
                            done_nonce_q <= run_nonce_q;
                        end else if (batch_command_valid &&
                                     batch_command_ready) begin
                            top1_captured_q <= 1'b0;
                            top5_captured_q <= 1'b0;
                            core_done_seen_q <= 1'b0;
                        end
                    end

                    phase_oh_q[B_PP_CONV_OWNER_RELEASE]: begin
                        if (pp_conv_rel_done) begin
                            if (batch_mode_q) begin
                                if (batch_final_accounting)
                                    done_nonce_q <= run_nonce_q;
                            end else begin
                                done_nonce_q <= run_nonce_q;
                            end
                        end
                    end

                    default: begin
                        if (!(|phase_oh_q)) begin
                            local_fault_q <= 1'b1;
                            fault_code_q <= 16'h05ff;
                        end
                    end
                endcase
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n) begin
            if (!$onehot(phase_oh_q) || !$onehot(bl_state_oh_q))
                $fatal(1, "PP_PHASE_OR_BL_STATE_NOT_ONEHOT");
            if (active_command_is_front_q !== (active_command_kind_q == BATCH_KIND_FRONT))
                $fatal(1, "PP_ACTIVE_CMD_FRONT_SHADOW_MISMATCH");
            if (active_command_is_front_l0_q !== (active_command_kind_q == BATCH_KIND_FRONT))
                $fatal(1, "PP_ACTIVE_CMD_FRONT_L0_SHADOW_MISMATCH");
            if (active_command_is_transformer_q !==
                ((active_command_kind_q == BATCH_KIND_P4) ||
                 (active_command_kind_q == BATCH_KIND_SUFFIX)))
                $fatal(1, "PP_ACTIVE_CMD_TF_SHADOW_MISMATCH");
            if (active_command_is_restore_q !== (active_command_kind_q == BATCH_KIND_RESTORE))
                $fatal(1, "PP_ACTIVE_CMD_RESTORE_SHADOW_MISMATCH");
            if (phase_l0_legacy_win_q !==
                ((phase_q == P_CONV_OWNER_ACQUIRE) ||
                 (phase_q == P_FULLCHAIN_START) ||
                 (phase_q == P_FULLCHAIN_RUN) ||
                 (phase_q == P_TRANSFORMER_OWNER_RELEASE)))
                $fatal(1, "PP_PHASE_L0_LEGACY_WIN_SHADOW_MISMATCH");
            if (phase_l0_batch_win_q !==
                ((phase_q == P_CONV_OWNER_ACQUIRE) ||
                 (phase_q == P_FULLCHAIN_START) ||
                 (phase_q == P_FULLCHAIN_RUN) ||
                 (phase_q == P_BATCH_COMMAND_RETURN) ||
                 (phase_q == P_TRANSFORMER_OWNER_RELEASE)))
                $fatal(1, "PP_PHASE_L0_BATCH_WIN_SHADOW_MISMATCH");
            if (pipeline_idle_quiescent !== (!busy && pipeline_quiescent))
                $fatal(1, "PP_PIPELINE_IDLE_QUIESCENT_MISMATCH");
        end
    end
    // synthesis translate_on
`endif

    v8_p24_continuous_batch_supervisor #(
        .GENERATION_W(8),
        .IMAGE_INDEX_W(16),
        .MAX_IMAGES(STREAM_MAX_CAMPAIGN_IMAGES),
        .TOP5_CLASS_W(10),
        .TOP5_SCORE_W(32),
        .ENABLE_EARLY_LOAD_OVERLAP(ENABLE_INTER_IMAGE_PIPELINE),
        .ENABLE_EARLY_CONV_PRESTART(ENABLE_INTER_IMAGE_PIPELINE ? ENABLE_EARLY_CONV_PRESTART : 0),
        .P82_N2_COMPAT(ENABLE_INTER_IMAGE_PIPELINE),
        .ENABLE_INTER_IMAGE_PIPELINE(ENABLE_INTER_IMAGE_PIPELINE)
    ) u_batch_supervisor (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .clear_ready(batch_clear_ready),
        .campaign_start_valid(batch_start_valid),
        .campaign_start_ready(batch_start_ready),
        .campaign_start_generation(batch_generation_q),
        .campaign_start_image_count(campaign_image_count_q),
        .campaign_busy(batch_busy),
        .campaign_compute_done(batch_compute_done),
        .campaign_done(batch_done),
        .active_generation(batch_active_generation),
        .active_image_count(batch_active_image_count),
        .active_image_index(batch_active_image_index),
        .active_context(batch_active_context),
        .prestarted_stem_release_valid(
            conv_child_release_valid_q && conv_child_was_prestarted_q),
        .prestarted_stem_release_generation(conv_child_generation_q),
        .prestarted_stem_release_image_index(conv_child_image_index_q),
        .prestarted_stem_release_context(conv_child_context_q),
        .load_valid(batch_load_valid), .load_ready(batch_load_ready),
        .load_generation(batch_load_generation),
        .load_tag(batch_load_tag),
        .load_image_index(batch_load_image_index),
        .load_context(batch_load_context),
        .load_done_valid(batch_load_done_valid),
        .load_done_ready(batch_load_done_ready),
        .load_done_generation(active_load_generation_q),
        .load_done_tag(active_load_tag_q),
        .load_done_image_index(active_load_image_index_q),
        .load_done_context(active_load_context_q),
        .load_done_fault(1'b0),
        .command_valid(batch_command_valid),
        .command_ready(batch_command_ready),
        .command_generation(batch_command_generation),
        .command_tag(batch_command_tag),
        .command_kind(batch_command_kind),
        .command_image_index(batch_command_image_index),
        .command_context(batch_command_context),
        .command_context_mask(batch_command_context_mask),
        .command_first_program(batch_command_first_program),
        .command_last_program(batch_command_last_program),
        .command_logical_count(batch_command_logical_count),
        .command_p3_source(batch_command_p3_source),
        .command_expect_result(batch_command_expect_result),
        .command_pair(batch_command_pair),
        .command_prestart_next(batch_command_prestart_next),
        .command_next_context(batch_command_next_context),
        .command_adopt_prestarted(batch_command_adopt_prestarted),
        .command_done_valid(batch_command_done_valid),
        .command_done_ready(batch_command_done_ready),
        .command_done_generation(core_done_generation),
        .command_done_tag(core_done_tag),
        .command_done_image_index(active_command_image_index_q),
        .command_done_context(core_done_context),
        .command_done_logical_count(core_done_logical_count),
        .command_done_result_valid(active_command_expect_result_q),
        .command_done_result_context(core_done_context),
        .command_done_top5_classes(top5_indices_q),
        .command_done_top5_scores(top5_logits_q),
        .command_done_fault(1'b0),
        .result_valid(batch_result_valid),
        .result_ready(batch_result_ready),
        .result_generation(batch_result_generation),
        .result_tag(batch_result_tag),
        .result_image_index(batch_result_image_index),
        .result_context(batch_result_context),
        .result_top5_classes(batch_result_top5_classes),
        .result_top5_scores(batch_result_top5_scores),
        .protocol_fault(batch_protocol_fault),
        .fault_code(batch_fault_code),
        .state(batch_scheduler_state),
        .active_phase(batch_active_step),
        .logical_retires(batch_logical_retires),
        .physical_load_launches(batch_physical_load_launches),
        .physical_load_completions(batch_physical_load_completions),
        .physical_command_launches(batch_physical_command_launches),
        .physical_command_completions(
            batch_physical_command_completions),
        .p4_launches(batch_p4_launches),
        .p4_completions(batch_p4_completions),
        .results_emitted(batch_results_emitted_i),
        .result_fifo_level(batch_result_fifo_level),
        .rejected_campaign_starts(unused_batch_rejected_starts),
        .rejected_load_completions(unused_batch_rejected_loads),
        .rejected_command_completions(unused_batch_rejected_commands),
        .early_prestart_commands(batch_early_prestart_commands),
        .suffix_prestart_commands(batch_suffix_prestart_commands),
        .scheduler_cycles(batch_scheduler_cycles)
    );

    v5_p24_stem_ddr_preloader #(
        .STEM_WEIGHT_BASE_ADDR(STEM_WEIGHT_BASE_ADDR),
        .STEM_BIAS_BASE_ADDR(STEM_BIAS_BASE_ADDR),
        .IMAGE_RECORDS(IMAGE_RECORDS),
        .STEM_WEIGHT_RECORDS(STEM_WEIGHT_RECORDS),
        .STEM_BIAS_RECORDS(STEM_BIAS_RECORDS),
        .ENABLE_IMAGE_BURST(1)
    ) u_stem_preloader (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear_preloader_q),
        .clear_ready(preloader_clear_ready),
        .start_valid(preloader_start_valid),
        .start_ready(preloader_start_ready),
        .image_base_addr(batch_mode_q ? active_load_image_base_addr :
                                        image_base_addr0_q),
        .busy(preloader_busy), .done(preloader_done),
        .fault(preloader_fault),
        .static_loaded(stem_static_loaded),
        .cold_load_active(preloader_cold_load),
        .rd_cmd_valid(preloader_rd_cmd_valid),
        .rd_cmd_ready(preloader_rd_cmd_ready),
        .rd_cmd_addr(preloader_rd_cmd_addr),
        .rd_cmd_bytes(preloader_rd_cmd_bytes),
        .rd_rsp_valid(preloader_rd_rsp_valid),
        .rd_rsp_data(preloader_rd_rsp_data),
        .rd_rsp_error(preloader_rd_rsp_error),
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
        .preload_cycles(unused_preloader_cycles),
        .ddr_commands(stem_ddr_commands),
        .ddr_responses(stem_ddr_responses),
        .image_records_loaded(stem_image_records_loaded),
        .stem_weight_records_loaded(stem_weight_records_loaded),
        .stem_bias_records_loaded(stem_bias_records_loaded),
        .image_words_written(unused_image_words),
        .stem_weight_words_written(unused_stem_weight_words),
        .stem_bias_values_written(unused_stem_bias_values),
        .rd_outstanding(preloader_rd_outstanding)
    );

    v5_axi_read_record512_adapter #(
        .AXI_DATA_W(64), .AXI_ADDR_W(AXI_ADDR_W)
    ) u_stem_record_adapter (
        .clk(clk), .rst_n(rst_n),
        .rd_cmd_valid(preloader_adapter_cmd_valid),
        .rd_cmd_ready(preloader_rd_cmd_ready_raw),
        .rd_cmd_addr(preloader_rd_cmd_addr),
        .rd_cmd_bytes(preloader_rd_cmd_bytes),
        .rd_rsp_valid(preloader_rd_rsp_valid),
        .rd_rsp_data(preloader_rd_rsp_data),
        .rd_rsp_error(preloader_rd_rsp_error),
        .fault(stem_adapter_fault),
        .m_axi_araddr(stem_axi_araddr), .m_axi_arlen(stem_axi_arlen),
        .m_axi_arsize(stem_axi_arsize),
        .m_axi_arburst(stem_axi_arburst),
        .m_axi_arvalid(stem_axi_arvalid),
        .m_axi_arready(stem_axi_arready),
        .m_axi_rdata(stem_axi_rdata), .m_axi_rresp(stem_axi_rresp),
        .m_axi_rvalid(stem_axi_rvalid), .m_axi_rlast(stem_axi_rlast),
        .m_axi_rready(stem_axi_rready)
    );

    v5_p24_conv_compact_weight_axi_service #(
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_WINOGRAD_F23),
        .AXI_ADDR_W(AXI_ADDR_W), .MAX_BURST_BEATS(16),
        .MAX_OUTSTANDING_BURSTS(HP0_MAX_OUTSTANDING_BURSTS),
        .DW_TAPS_PER_PE(CONV_DW_TAPS_PER_PE)
    ) u_conv_weight_service (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .winograd_layer_enable(winograd_layer_enable[4:0]),
        .weight_payload_base(CONV_WEIGHT_BASE_ADDR),
        .bias_payload_base(CONV_BIAS_BASE_ADDR),
        .tile_request_valid(conv_service_request_valid),
        .tile_request_ready(conv_service_request_ready),
        .tile_request_op(core_conv_request_op),
        .tile_request_output_base(core_conv_request_output_base),
        .tile_request_output_count(core_conv_request_output_count),
        .tile_request_group_count(core_conv_request_group_count),
        .tile_request_tag(core_conv_request_tag),
        .weight_data_valid(conv_weight_data_valid),
        .weight_data_ready(conv_weight_data_ready),
        .weight_data(conv_weight_data),
        .weight_data_last(conv_weight_data_last),
        .bias_data_valid(conv_bias_data_valid),
        .bias_data_ready(conv_bias_data_ready),
        .bias_data(conv_bias_data), .bias_data_last(conv_bias_data_last),
        .busy(conv_service_busy), .done(conv_service_done),
        .fault(conv_service_fault), .active_tag(conv_service_active_tag),
        .accepted_tiles(conv_service_accepted_tiles),
        .completed_tiles(conv_service_completed_tiles),
        .compact_weight_beats(conv_service_weight_beats),
        .compact_bias_beats(conv_service_bias_beats),
        .axi_commands(conv_service_axi_commands),
        .axi_bursts(conv_service_axi_bursts),
        .axi_beats(conv_service_axi_beats),
        .stream_backpressure_cycles(conv_service_backpressure),
        .descriptor_plan_cycles(conv_service_plan_cycles),
        .m_axi_araddr(conv_axi_araddr), .m_axi_arlen(conv_axi_arlen),
        .m_axi_arsize(conv_axi_arsize),
        .m_axi_arburst(conv_axi_arburst),
        .m_axi_arvalid(conv_axi_arvalid),
        .m_axi_arready(conv_axi_arready),
        .m_axi_rdata(conv_axi_rdata), .m_axi_rresp(conv_axi_rresp),
        .m_axi_rvalid(conv_axi_rvalid), .m_axi_rlast(conv_axi_rlast),
        .m_axi_rready(conv_axi_rready)
    );

    v5_p24_dual_core_fullchain #(
        .ENABLE_R9_DSP_PAIR(ENABLE_R9_DSP_PAIR),
                .ENABLE_R8_ZERO_HOLD(ENABLE_R8_ZERO_HOLD),
        .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
        .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD != 0),
        .ENABLE_TF_PRIVATE_LINEAR(1),
        .ATTENTION_LANES(ATTENTION_LANES),
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_WINOGRAD_F23),
        .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
        .ENABLE_CONV_DUAL_POSITION(ENABLE_CONV_DUAL_POSITION),
        .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_OUTSTANDING_BURSTS(HP0_MAX_OUTSTANDING_BURSTS),
        .SHARE_COMPUTE_FABRIC(SHARE_COMPUTE_FABRIC),
        .USE_SIGNED12_IDENTITY(USE_SIGNED12_IDENTITY),
        .CONV_DW_TAPS_PER_PE(CONV_DW_TAPS_PER_PE),
        .CONV_RESULT_JOIN_INPUT_FIFO_DEPTH(
            CONV_RESULT_JOIN_INPUT_FIFO_DEPTH),
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(
            ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION),
        .ENABLE_STEM_STAGE1_ROW_STREAMING(
            ENABLE_STEM_STAGE1_ROW_STREAMING),
        .STEM_TAPS_PER_CYCLE(STEM_TAPS_PER_CYCLE),
        .STEM_NATIVE_INPUT_DSP(STEM_NATIVE_INPUT_DSP),
        .ENABLE_DEDICATED_CONV_REPLAY(ENABLE_DEDICATED_CONV_REPLAY),
        .ENABLE_PAIRED_CONV_BORROW(ENABLE_PAIRED_CONV_BORROW),
        .ENABLE_DEDICATED_TF_DIRECT_ONLY(ENABLE_DEDICATED_TF_DIRECT_ONLY),
        .ENABLE_FULL_NATIVE_CONV_PRODUCT(ENABLE_FULL_NATIVE_CONV_PRODUCT),
        .CONV_NATIVE_PRODUCT_PE_COUNT(CONV_NATIVE_PRODUCT_PE_COUNT),
        .TF_PRIVATE_SPATIAL_LANES(TF_PRIVATE_SPATIAL_LANES),
        .ENABLE_TF_RESULT_LOOKAHEAD(ENABLE_TF_RESULT_LOOKAHEAD),
        .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
            ENABLE_ACTIVATION_ZERO_GROUP_SKIP),
        .TRANSFORMER_ENABLE_JOINT_SUPPORT_SKIP(
            ENABLE_JOINT_SUPPORT_SKIP),
        .TRANSFORMER_ENABLE_CONTEXT_TILE_FUSION(
            ENABLE_CONTEXT_TILE_FUSION),
        .TRANSFORMER_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS(
            ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS),
        .TRANSFORMER_ENABLE_QCTX_SLOT_RECYCLE_COISSUE(
            ENABLE_QCTX_SLOT_RECYCLE_COISSUE),
        .ENABLE_G2_EXACT_EVENT_SUPPORT(
            ENABLE_G2_EXACT_EVENT_SUPPORT),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .ENABLE_G4_VERSIONED_RESIDENT_TRANSITION(
            ENABLE_G4_VERSIONED_RESIDENT_TRANSITION),
        .ENABLE_PHASE_G4_DUAL_BUFFER(ENABLE_PHASE_G4_DUAL_BUFFER),
        .ENABLE_LOAN_WEIGHT_PREFETCH((ENABLE_INTER_IMAGE_PIPELINE && (STATIC_SHARED_ARRAY == 0)) ? ENABLE_LOAN_WEIGHT_PREFETCH : 0),
        .ENABLE_G2_G4_COVERSIONED_SUPPORT(
            ENABLE_G2_G4_COVERSIONED_SUPPORT),
        .ENABLE_OP05_P24P8_E32(ENABLE_OP05_P24P8_E32)
    ) u_fullchain (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .winograd_layer_enable(winograd_layer_enable),
        .wino_abl_ctrl(wino_abl_ctrl[2:0]),
        .tf_support_full_positions(tf_support_full_positions),
        .diag_campaign_begin(counter_reset_pending_q),
        .diag_campaign_tick(counter_reset_pending_q || count_total),
        .diag_campaign_finish(diag_finish),
        .diag_campaign_abort(diag_abort),
        .diag_owner_words(diag_owner_words),
        .diag_owner_ready(diag_owner_ready),
        .diag_owner_overflow(diag_owner_overflow),
        .diag_owner_invalid(diag_owner_invalid),
        .clear_ready(core_clear_ready),
        .start_valid(core_start_valid), .start_ready(core_start_ready),
        .conv_prestart_valid((ENABLE_INTER_IMAGE_PIPELINE != 0) ? core_conv_prestart_valid : 1'b0),
        .conv_prestart_ready(core_conv_prestart_ready),
        .conv_prestart_pending(core_conv_prestart_pending),
        .conv_stem_input_released(core_conv_stem_input_released),
        .inter_image_attention_loan_enable(((ENABLE_INTER_IMAGE_PIPELINE != 0) && (STATIC_SHARED_ARRAY == 0)) ? continuous_mode_q : 1'b0),
        .conv_compute_loan_active(core_conv_compute_loan_active),
        .conv_parallel_weight_active(core_conv_parallel_weight_active),
        .transformer_private_linear_active(core_transformer_private_linear_active),
        .command_enable(batch_mode_q),
        .command_kind(active_command_kind_q),
        .command_context(active_command_context_q),
        .command_tag(active_command_tag_q),
        .command_generation(active_command_generation_q),
        .command_first_program(active_command_first_program_q),
        .command_last_program(active_command_last_program_q),
        .command_logical_count(active_command_logical_count_q),
        .command_p3_source(active_command_p3_source_q),
        .command_expect_result(active_command_expect_result_q),
        .command_pair(active_command_pair_q),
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
        .conv_weight_request_valid(core_conv_request_valid),
        .conv_weight_request_ready(core_conv_request_ready),
        .conv_weight_request_op(core_conv_request_op),
        .conv_weight_request_tile(core_conv_request_tile),
        .conv_weight_request_output_base(core_conv_request_output_base),
        .conv_weight_request_output_count(core_conv_request_output_count),
        .conv_weight_request_group_count(core_conv_request_group_count),
        .conv_weight_request_tag(core_conv_request_tag),
        .conv_weight_data_valid(conv_weight_data_valid),
        .conv_weight_data_ready(conv_weight_data_ready),
        .conv_weight_data(conv_weight_data),
        .conv_weight_data_last(conv_weight_data_last),
        .conv_bias_data_valid(conv_bias_data_valid),
        .conv_bias_data_ready(conv_bias_data_ready),
        .conv_bias_data(conv_bias_data),
        .conv_bias_data_last(conv_bias_data_last),
        .transformer_weight_payload_base(
            TRANSFORMER_WEIGHT_BASE_ADDR),
        .transformer_bias_payload_base(TRANSFORMER_BIAS_BASE_ADDR),
        .m_axi_araddr(transformer_axi_araddr),
        .m_axi_arlen(transformer_axi_arlen),
        .m_axi_arsize(transformer_axi_arsize),
        .m_axi_arburst(transformer_axi_arburst),
        .m_axi_arvalid(transformer_axi_arvalid),
        .m_axi_arready(transformer_axi_arready),
        .m_axi_rdata(transformer_axi_rdata),
        .m_axi_rresp(transformer_axi_rresp),
        .m_axi_rvalid(transformer_axi_rvalid),
        .m_axi_rlast(transformer_axi_rlast),
        .m_axi_rready(transformer_axi_rready),
        .result_valid(core_result_valid),
        .result_ready(core_result_ready),
        .top1_index(core_top1_index),
        .top1_logit_q6(core_top1_logit),
        .top5_valid(core_top5_valid), .top5_ready(core_top5_ready),
        .top5_indices(core_top5_indices),
        .top5_logits(core_top5_logits),
        .busy(core_busy), .done(core_done), .done_ready(core_done_ready),
        .done_kind(core_done_kind),
        .done_context(core_done_context),
        .done_tag(core_done_tag),
        .done_generation(core_done_generation),
        .done_logical_count(core_done_logical_count),
        .fault(core_fault),
        .inference_state(core_inference_state),
        .total_cycles(core_total_cycles),
        .conv_segment_cycles(conv_segment_cycles),
        .handoff_segment_cycles(handoff_segment_cycles),
        .transformer_segment_cycles(transformer_segment_cycles),
        .restore_segment_cycles(unused_restore_segment_cycles),
        .conv_reported_cycles(conv_reported_cycles),
        .stem_cycles(stem_cycles),
        .conv_replay_cycles(conv_replay_cycles),
        .crop_cycles(crop_cycles), .repacker_cycles(repacker_cycles),
        .transformer_reported_cycles(transformer_reported_cycles),
        .conv_activation_ddr_requests(conv_activation_ddr_requests),
        .transformer_activation_ddr_requests(
            transformer_activation_ddr_requests),
        .transformer_legacy_ddr_requests(
            transformer_legacy_ddr_requests),
        // P94 research ledgers are consumed by the fullchain verification
        // top.  The board pipeline deliberately leaves them unexported, but
        // connects every output explicitly to keep the production ABI free of
        // unconnected-port warnings when the default-off hierarchy elaborates.
        .p94_builds_started(),
        .p94_ordinary_generations(),
        .p94_g4_generations(),
        .p94_ordinary_w2_payload_commits(),
        .p94_g4_w2_payload_commits(),
        .p94_w2_payload_accepts(),
        .p94_w2_payload_rejects(),
        .p94_support_physical_commits(),
        .p94_builds_completed(),
        .p94_payload_seals(),
        .p94_support_seals(),
        .p94_publications(),
        .p94_publish_rejects(),
        .p94_active_payload_switches(),
        .p94_active_support_switches(),
        .p94_masks_emitted(),
        .p94_exact_masks(),
        .p94_dense_fallback_masks(),
        .p94_dropped_w2_commits(),
        .p94_poisoned_builds(),
        .p94_failopen_transitions(),
        .p94_session_disable_events(),
        .p94_policy_dense_bypasses(),
        .p94_policy_ineligible_starts(),
        .p94_exact_tag_match_masks(),
        .p94_tag_mismatch_exact_masks(),
        .p94_exact_skips_tag_exact(),
        .p94_recovered_skips(),
        .p94_recovered_skips_tag_exact(),
        .p94_fallback_skips(),
        .p94_expected_count_faults(),
        .p94_atomic_publish_mismatches(),
        .p94_query_before_publish_faults()
    );

    generate
    if (CONCURRENT_CONV_HP0 != 0) begin : g_level0_burst
        assign level0_owner_compact = level0_arb_transaction_outstanding ?
            !level0_arb_transaction_owner_loader :
            (level0_arb_issue_pending && !level0_arb_issue_owner_loader);
        // Tile admission is a logical permission. Physical requests and
        // responses remain governed by the two independent skids and ledger.
        assign level0_compact_grant = level0_compact_owner_req &&
            rst_n && !internal_clear && !level0_fault;
        assign level0_switch_pending = level0_arb_issue_pending;
        assign level0_transaction_outstanding = level0_arb_issue_pending ||
            level0_arb_transaction_outstanding;
    v8_p24_hp0_burst_token_arbiter_proto #(
        .AXI_ADDR_W(AXI_ADDR_W), .AXI_DATA_W(64), .TAG_W(8),
        .LOADER_AGE_W(8), .LOADER_AGE_LIMIT(16),
        .MAX_OUTSTANDING(HP0_MAX_OUTSTANDING_BURSTS)
    ) u_level0_stem_conv_tokens (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .clear_ready(level0_clear_ready), .draining(),
        .weight_araddr(conv_axi_araddr),
        .weight_arlen(conv_axi_arlen),
        .weight_arsize(conv_axi_arsize),
        .weight_arburst(conv_axi_arburst),
        .weight_artag(8'hc0),
        .weight_arvalid(conv_axi_arvalid),
        .weight_arready(conv_axi_arready),
        .weight_rdata(conv_axi_rdata),
        .weight_rresp(conv_axi_rresp),
        .weight_rlast(conv_axi_rlast),
        .weight_rvalid(conv_axi_rvalid),
        .weight_rready(conv_axi_rready),
        .weight_done_valid(level0_arb_weight_done_valid),
        .weight_done_ready(1'b1),
        .weight_done_tag(level0_arb_weight_done_tag),
        .weight_done_error(level0_arb_weight_done_error),
        .weight_done_canceled(level0_arb_weight_done_canceled),
        .loader_araddr(stem_axi_araddr),
        .loader_arlen(stem_axi_arlen),
        .loader_arsize(stem_axi_arsize),
        .loader_arburst(stem_axi_arburst),
        .loader_artag(8'h50),
        .loader_arvalid(stem_axi_arvalid),
        .loader_arready(stem_axi_arready),
        .loader_rdata(stem_axi_rdata),
        .loader_rresp(stem_axi_rresp),
        .loader_rlast(stem_axi_rlast),
        .loader_rvalid(stem_axi_rvalid),
        .loader_rready(stem_axi_rready),
        .loader_done_valid(level0_arb_loader_done_valid),
        .loader_done_ready(1'b1),
        .loader_done_tag(level0_arb_loader_done_tag),
        .loader_done_error(level0_arb_loader_done_error),
        .loader_done_canceled(level0_arb_loader_done_canceled),
        .m_axi_araddr(level0_axi_araddr), .m_axi_arlen(level0_axi_arlen),
        .m_axi_arsize(level0_axi_arsize), .m_axi_arburst(level0_axi_arburst),
        .m_axi_arvalid(level0_axi_arvalid), .m_axi_arready(level0_axi_arready),
        .m_axi_rdata(level0_axi_rdata), .m_axi_rresp(level0_axi_rresp),
        .m_axi_rlast(level0_axi_rlast), .m_axi_rvalid(level0_axi_rvalid),
        .m_axi_rready(level0_axi_rready),
        .issue_pending(level0_arb_issue_pending),
        .issue_owner_loader(level0_arb_issue_owner_loader),
        .issue_tag(level0_arb_issue_tag),
        .transaction_outstanding(level0_arb_transaction_outstanding),
        .transaction_owner_loader(level0_arb_transaction_owner_loader),
        .transaction_tag(level0_arb_transaction_tag),
        .transaction_beats_remaining(level0_arb_beats_remaining),
        .loader_age(level0_arb_loader_age),
        .fault(level0_fault), .fault_code(level0_arb_fault_code)
    );
        if (ENABLE_HP0_TELEMETRY != 0) begin : g_level0_telemetry
            always_ff @(posedge clk) begin
                if (!rst_n || internal_clear) begin
                    level0_owner_switches <= 64'd0;
                    level0_owner_wait_cycles <= 64'd0;
                    level0_ar_transactions <= 64'd0;
                    level0_r_beats <= 64'd0;
                    level0_response_errors <= 64'd0;
                    level0_arb_last_owner_loader_q <= 1'b1;
                    level0_arb_owner_seen_q <= 1'b0;
                end else begin
                    if ((stem_axi_arvalid && !stem_axi_arready) ||
                        (conv_axi_arvalid &&
                         !conv_axi_arready))
                        level0_owner_wait_cycles <=
                            level0_owner_wait_cycles + 64'd1;
                    if (level0_axi_arvalid && level0_axi_arready) begin
                        level0_ar_transactions <=
                            level0_ar_transactions + 64'd1;
                        if (level0_arb_owner_seen_q &&
                            (level0_arb_issue_owner_loader !=
                             level0_arb_last_owner_loader_q))
                            level0_owner_switches <=
                                level0_owner_switches + 64'd1;
                        level0_arb_last_owner_loader_q <=
                            level0_arb_issue_owner_loader;
                        level0_arb_owner_seen_q <= 1'b1;
                    end
                    if (level0_axi_rvalid && level0_axi_rready) begin
                        level0_r_beats <= level0_r_beats + 64'd1;
                        if (level0_axi_rresp != 2'b00)
                            level0_response_errors <=
                                level0_response_errors + 64'd1;
                    end
                end
            end
        end else begin : g_no_level0_telemetry
            always_comb begin
                level0_owner_switches = 64'd0;
                level0_owner_wait_cycles = 64'd0;
                level0_ar_transactions = 64'd0;
                level0_r_beats = 64'd0;
                level0_response_errors = 64'd0;
                level0_arb_last_owner_loader_q = 1'b1;
                level0_arb_owner_seen_q = 1'b0;
            end
        end
    end else begin : g_level0_phase
    v5_axi64_read_phase_owner_mux #(
        .AXI_ADDR_W(AXI_ADDR_W),
        .ENABLE_TELEMETRY(ENABLE_HP0_TELEMETRY),
        .ENABLE_ZERO_LATENCY_RESPONSE(0),
        .MAX_OUTSTANDING(HP0_MAX_OUTSTANDING_BURSTS)
    ) u_level0_stem_conv_owner (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .clear_ready(level0_clear_ready),
        .compact_owner_req(level0_compact_owner_req),
        .legacy_release_safe(level0_legacy_release_safe),
        .compact_release_safe(level0_compact_release_safe),
        .owner_compact(level0_owner_compact),
        .compact_owner_grant(level0_compact_grant),
        .switch_pending(level0_switch_pending),
        .transaction_outstanding(level0_transaction_outstanding),
        .fault(level0_fault), .owner_switches(level0_owner_switches),
        .owner_wait_cycles(level0_owner_wait_cycles),
        .ar_transactions(level0_ar_transactions),
        .r_beats(level0_r_beats),
        .response_errors(level0_response_errors),
        .legacy_araddr(stem_axi_araddr), .legacy_arlen(stem_axi_arlen),
        .legacy_arsize(stem_axi_arsize),
        .legacy_arburst(stem_axi_arburst),
        .legacy_arvalid(stem_axi_arvalid),
        .legacy_arready(stem_axi_arready),
        .legacy_rdata(stem_axi_rdata), .legacy_rresp(stem_axi_rresp),
        .legacy_rvalid(stem_axi_rvalid), .legacy_rlast(stem_axi_rlast),
        .legacy_rready(stem_axi_rready),
        .compact_araddr(conv_axi_araddr),
        .compact_arlen(conv_axi_arlen),
        .compact_arsize(conv_axi_arsize),
        .compact_arburst(conv_axi_arburst),
        .compact_arvalid(conv_axi_arvalid),
        .compact_arready(conv_axi_arready),
        .compact_rdata(conv_axi_rdata), .compact_rresp(conv_axi_rresp),
        .compact_rvalid(conv_axi_rvalid),
        .compact_rlast(conv_axi_rlast),
        .compact_rready(conv_axi_rready),
        .m_axi_araddr(level0_axi_araddr),
        .m_axi_arlen(level0_axi_arlen),
        .m_axi_arsize(level0_axi_arsize),
        .m_axi_arburst(level0_axi_arburst),
        .m_axi_arvalid(level0_axi_arvalid),
        .m_axi_arready(level0_axi_arready),
        .m_axi_rdata(level0_axi_rdata),
        .m_axi_rresp(level0_axi_rresp),
        .m_axi_rvalid(level0_axi_rvalid),
        .m_axi_rlast(level0_axi_rlast),
        .m_axi_rready(level0_axi_rready)
    );

        assign level0_arb_transaction_outstanding = 1'b0;
    end
    endgenerate

    // The same proven burst ledger serves the second port with its loader side idle: registered request
    // skid, ordered-response accounting, clear/drain handshake and fault detection are unchanged.
    logic own_rvalid, own_rready; logic [66:0] own_rdata;
    v10_axi_r_slice u_tf_port_r_slice (
        .clk(clk), .rst_n(rst_n),
        .s_valid(m_axi_tf_rvalid), .s_ready(m_axi_tf_rready), .s_data({m_axi_tf_rlast, m_axi_tf_rresp, m_axi_tf_rdata}),
        .m_valid(own_rvalid), .m_ready(own_rready), .m_data(own_rdata));
    v8_p24_hp0_burst_token_arbiter_proto #(
        .AXI_ADDR_W(AXI_ADDR_W), .AXI_DATA_W(64), .TAG_W(8),
        .LOADER_AGE_W(8), .LOADER_AGE_LIMIT(16),
        .MAX_OUTSTANDING(HP0_MAX_OUTSTANDING_BURSTS)
    ) u_tf_port_ledger (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .clear_ready(own_clear_ready), .draining(),
        .weight_araddr(transformer_axi_araddr), .weight_arlen(transformer_axi_arlen),
        .weight_arsize(transformer_axi_arsize), .weight_arburst(transformer_axi_arburst),
        .weight_artag(8'hd0),
        .weight_arvalid(transformer_axi_arvalid && !tf_shared_port), .weight_arready(own_tf_arready),
        .weight_rdata(own_tf_rdata), .weight_rresp(own_tf_rresp), .weight_rlast(own_tf_rlast),
        .weight_rvalid(own_tf_rvalid), .weight_rready(transformer_axi_rready && !tf_shared_port),
        .weight_done_valid(), .weight_done_ready(1'b1), .weight_done_tag(), .weight_done_error(), .weight_done_canceled(),
        .loader_araddr('0), .loader_arlen(8'd0), .loader_arsize(3'd3), .loader_arburst(2'b01), .loader_artag(8'd0),
        .loader_arvalid(1'b0), .loader_arready(), .loader_rdata(), .loader_rresp(), .loader_rlast(), .loader_rvalid(),
        .loader_rready(1'b1), .loader_done_valid(), .loader_done_ready(1'b1), .loader_done_tag(), .loader_done_error(),
        .loader_done_canceled(),
        .m_axi_araddr(m_axi_tf_araddr), .m_axi_arlen(m_axi_tf_arlen), .m_axi_arsize(m_axi_tf_arsize),
        .m_axi_arburst(m_axi_tf_arburst), .m_axi_arvalid(m_axi_tf_arvalid), .m_axi_arready(m_axi_tf_arready),
        .m_axi_rdata(own_rdata[63:0]), .m_axi_rresp(own_rdata[65:64]), .m_axi_rlast(own_rdata[66]),
        .m_axi_rvalid(own_rvalid), .m_axi_rready(own_rready),
        .issue_pending(own_issue_pending), .issue_owner_loader(), .issue_tag(),
        .transaction_outstanding(own_outstanding), .transaction_owner_loader(), .transaction_tag(),
        .transaction_beats_remaining(), .loader_age(), .fault(own_fault), .fault_code());
    assign transformer_axi_arready = tf_shared_port ? sh_tf_arready : own_tf_arready;
    assign transformer_axi_rvalid  = tf_shared_port ? sh_tf_rvalid  : own_tf_rvalid;
    assign transformer_axi_rlast   = tf_shared_port ? sh_tf_rlast   : own_tf_rlast;
    assign transformer_axi_rresp   = tf_shared_port ? sh_tf_rresp   : own_tf_rresp;
    assign transformer_axi_rdata   = tf_shared_port ? sh_tf_rdata   : own_tf_rdata;
    assign level1_clear_ready = sh_clear_ready && own_clear_ready;
    assign level1_fault = sh_fault || own_fault;

    v8_p24_hp0_burst_token_arbiter_proto #(
        .AXI_ADDR_W(AXI_ADDR_W), .AXI_DATA_W(64), .TAG_W(8),
        .LOADER_AGE_W(8), .LOADER_AGE_LIMIT(16),
        .MAX_OUTSTANDING(HP0_MAX_OUTSTANDING_BURSTS)
    ) u_level1_compute_owner (
        .clk(clk), .rst_n(rst_n), .clear(internal_clear),
        .clear_ready(sh_clear_ready), .draining(),
        .weight_araddr(transformer_axi_araddr),
        .weight_arlen(transformer_axi_arlen),
        .weight_arsize(transformer_axi_arsize),
        .weight_arburst(transformer_axi_arburst),
        .weight_artag(8'hc1),
        .weight_arvalid(transformer_axi_arvalid && tf_shared_port),
        .weight_arready(sh_tf_arready),
        .weight_rdata(sh_tf_rdata),
        .weight_rresp(sh_tf_rresp),
        .weight_rlast(sh_tf_rlast),
        .weight_rvalid(sh_tf_rvalid),
        .weight_rready(transformer_axi_rready && tf_shared_port),
        .weight_done_valid(level1_arb_weight_done_valid),
        .weight_done_ready(1'b1),
        .weight_done_tag(level1_arb_weight_done_tag),
        .weight_done_error(level1_arb_weight_done_error),
        .weight_done_canceled(level1_arb_weight_done_canceled),
        .loader_araddr(level0_axi_araddr),
        .loader_arlen(level0_axi_arlen),
        .loader_arsize(level0_axi_arsize),
        .loader_arburst(level0_axi_arburst),
        .loader_artag(8'h10),
        .loader_arvalid(level0_axi_arvalid),
        .loader_arready(level0_axi_arready),
        .loader_rdata(level0_axi_rdata),
        .loader_rresp(level0_axi_rresp),
        .loader_rlast(level0_axi_rlast),
        .loader_rvalid(level0_axi_rvalid),
        .loader_rready(level0_axi_rready),
        .loader_done_valid(level1_arb_loader_done_valid),
        .loader_done_ready(1'b1),
        .loader_done_tag(level1_arb_loader_done_tag),
        .loader_done_error(level1_arb_loader_done_error),
        .loader_done_canceled(level1_arb_loader_done_canceled),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid),
        .m_axi_rready(m_axi_rready),
        .issue_pending(level1_arb_issue_pending),
        .issue_owner_loader(level1_arb_issue_owner_loader),
        .issue_tag(level1_arb_issue_tag),
        .transaction_outstanding(level1_arb_transaction_outstanding),
        .transaction_owner_loader(level1_arb_transaction_owner_loader),
        .transaction_tag(level1_arb_transaction_tag),
        .transaction_beats_remaining(level1_arb_beats_remaining),
        .loader_age(level1_arb_loader_age),
        .fault(sh_fault), .fault_code(level1_arb_fault_code)
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if (AXI_ADDR_W != 32)
            $fatal(1, "V5_P24_PRODUCTION_AXI_ADDR_WIDTH");
        if (PE_COUNT != 24)
            $fatal(1, "V5_P24_PRODUCTION_PE_COUNT_MUST_BE_24");
        if (SHARE_COMPUTE_FABRIC != 1)
            $fatal(1, "V5_P24_PRODUCTION_SHARED_FABRIC_REQUIRED");
        if ((MAX_CAMPAIGN_IMAGES < 2) || (MAX_CAMPAIGN_IMAGES > 16))
            $fatal(1, "V8_P24_PRODUCTION_MAX_CAMPAIGN_IMAGES");
        if ((USE_SIGNED12_IDENTITY != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "V5_P24_PRODUCTION_SIGNED12_IDENTITY_PARAMETER");
        if ((CONV_DW_TAPS_PER_PE != 2) &&
            (CONV_DW_TAPS_PER_PE != 4) &&
            (CONV_DW_TAPS_PER_PE != 8) && (CONV_DW_TAPS_PER_PE != 16) && (CONV_DW_TAPS_PER_PE != 25))
            $fatal(1, "V5_P24_PRODUCTION_DW_TAPS_PARAMETER");
        if ((CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 2) &&
            (CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 4))
            $fatal(1, "V5_P24_PRODUCTION_RESULT_JOIN_DEPTH_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "V5_P24_PRODUCTION_PHASE_MORPH_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $fatal(1, "V5_P24_PRODUCTION_RSHR_RECEPTIVE_FIELD_PARAMETER");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_PHASE_MORPH_STEM == 0))
            $fatal(1, "V5_P24_PRODUCTION_RSHR_REQUIRES_PHASE_MORPH");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 1))
            $fatal(1, "V5_P24_PRODUCTION_ROW_STREAMING_PARAMETER");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            ((ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION == 0)))
            $fatal(1, "V5_P24_PRODUCTION_ROW_STREAMING_REQUIRES_PHASE_RSHR");
        if ((STEM_TAPS_PER_CYCLE != 1) &&
            (STEM_TAPS_PER_CYCLE != 4))
            $fatal(1, "V5_P24_PRODUCTION_STEM_TAPS_PARAMETER");
        if ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) &&
            (ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 1))
            $fatal(1, "V5_P24_PRODUCTION_ZERO_GROUP_SKIP_PARAMETER");
        if ((ENABLE_JOINT_SUPPORT_SKIP != 0) &&
            (ENABLE_JOINT_SUPPORT_SKIP != 1))
            $fatal(1, "V5_P24_PRODUCTION_JOINT_SUPPORT_PARAMETER");
        if ((ENABLE_CONTEXT_TILE_FUSION != 0) &&
            (ENABLE_CONTEXT_TILE_FUSION != 1))
            $fatal(1, "V5_P24_PRODUCTION_CONTEXT_TILE_PARAMETER");
        if ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
            (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 1))
            $fatal(1, "V5_P24_PRODUCTION_KTV_FIRST_ISSUE_PARAMETER");
        if ((ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) &&
            (ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 1))
            $fatal(1, "V5_P24_PRODUCTION_QCTX_RECYCLE_PARAMETER");
        if ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
            (ENABLE_JOINT_SUPPORT_SKIP == 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT == 0))
            $fatal(1, "V5_P24_PRODUCTION_KTV_REQUIRES_EXACT_SUPPORT");
        if ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "V5_P24_PRODUCTION_G2_EXACT_EVENT_SUPPORT_PARAMETER");
        if ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
            (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1))
            $fatal(1, "V5_P24_PRODUCTION_G3_LIFETIME_RESIDENT_PARAMETER");
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1))
            $fatal(1, "V5_P24_PRODUCTION_G4_VERSIONED_RESIDENT_PARAMETER");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "V5_P24_PRODUCTION_COVERSIONED_SUPPORT_PARAMETER");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (ENABLE_OP05_P24P8_E32 != 1))
            $fatal(1, "V5_P24_PRODUCTION_OP05_P24P8_PARAMETER");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (SHARE_COMPUTE_FABRIC == 0))
            $fatal(1, "V5_P24_PRODUCTION_OP05_REQUIRES_SHARED_COMPUTE");
        if ((ENABLE_EARLY_CONV_PRESTART != 0) &&
            (ENABLE_EARLY_CONV_PRESTART != 1))
            $fatal(1,
                "V8_P24_PRODUCTION_EARLY_PRESTART_PARAMETER");
        if ((ENABLE_PHASE_MORPH_STEM == 1) &&
            (USE_SIGNED12_IDENTITY == 0))
            $fatal(1, "V5_P24_PRODUCTION_PHASE_MORPH_REQUIRES_SIGNED12");
        if ((STEM_WEIGHT_BASE_ADDR != 64'h0000_0000_1f04_0000) ||
            (STEM_BIAS_BASE_ADDR != 64'h0000_0000_1f04_1000) ||
            (CONV_WEIGHT_BASE_ADDR != 64'h0000_0000_2000_0000) ||
            (CONV_BIAS_BASE_ADDR != 64'h0000_0000_201f_c000) ||
            (TRANSFORMER_WEIGHT_BASE_ADDR !=
             64'h0000_0000_2020_0000) ||
            (TRANSFORMER_BIAS_BASE_ADDR !=
             64'h0000_0000_2080_0000))
            $fatal(1, "V5_P24_PRODUCTION_FIXED_DDR_MAP");
    end
    always_ff @(posedge clk) if (rst_n && start_valid) begin
        if ((image_base_addr[5:0] != 6'd0) ||
            (image_base_addr < 64'h0000_0000_1000_0000) ||
            (image_base_addr > 64'h0000_0000_1f00_0000))
            $fatal(1, "V5_P24_PRODUCTION_IMAGE_BASE_RANGE");
    end

    logic [1:0] owner_prev_q;
    logic [1:0] outstanding_prev_q;
    logic level1_head_pop_prev_q;
    logic level0_head_pop_prev_q;
    logic internal_clear_prev_q;
    logic internal_clear_guard_prev_q;
    logic internal_clear_complete_prev_q;
    logic [3:0] phase_prev_q;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            internal_clear_prev_q <= 1'b0;
            internal_clear_guard_prev_q <= 1'b0;
            internal_clear_complete_prev_q <= 1'b0;
            phase_prev_q <= P_IDLE;
        end else begin
            if (internal_clear_preloader_q !== internal_clear_q)
                $fatal(1,
                    "V5_P24_PRODUCTION_PRELOADER_CLEAR_DRIFT");
            if (internal_clear_prev_q &&
                !internal_clear_guard_prev_q && !internal_clear_q)
                $fatal(1,
                    "V5_P24_PRODUCTION_CLEAR_RETIRED_BEFORE_GUARD");
            if (internal_clear_q &&
                (preloader_start_valid || core_start_valid))
                $fatal(1,
                    "V5_P24_PRODUCTION_START_DURING_INTERNAL_CLEAR");
            if ((phase_prev_q == P_CLEAR) &&
                ((phase_q == P_PRELOAD_START) ||
                 (phase_q == P_BATCH_START)) &&
                !internal_clear_complete_prev_q)
                $fatal(1,
                    "V5_P24_PRODUCTION_CLEAR_PHASE_EARLY_EXIT");
            internal_clear_prev_q <= internal_clear_q;
            internal_clear_guard_prev_q <= internal_clear_guard_q;
            internal_clear_complete_prev_q <= internal_clear_complete;
            phase_prev_q <= phase_q;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || internal_clear) begin
            owner_prev_q <= 2'b00;
            outstanding_prev_q <= 2'b00;
            level1_head_pop_prev_q <= 1'b0;
            level0_head_pop_prev_q <= 1'b0;
        end else begin
            if (clear && start_ready)
                $fatal(1, "V5_P24_PRODUCTION_START_READY_DURING_CLEAR");
            // Phase mode forbids any owner switch with aggregate work.
            // Burst mode permits a switch exactly at accepted RLAST, as at
            // level 1; it still forbids response-owner changes mid-burst.
            if ((level0_owner_compact != owner_prev_q[0]) &&
                ((CONCURRENT_CONV_HP0 != 0) ?
                 (level0_arb_transaction_outstanding && !level0_head_pop_prev_q) :
                 outstanding_prev_q[0]))
                $fatal(1, "V5_P24_PRODUCTION_LEVEL0_SWITCH_IN_FLIGHT");
            // The next issue owner may legitimately become visible at RLAST
            // while the aggregate issue-or-transaction occupancy stays high.
            // A change is illegal only during an active physical response.
            if ((level1_owner_compact != owner_prev_q[1]) &&
                level1_arb_transaction_outstanding &&
                !level1_head_pop_prev_q)
                $fatal(1, "V5_P24_PRODUCTION_LEVEL1_SWITCH_IN_FLIGHT");
            // Burst-token arbitration intentionally keeps both ingress skids
            // independently ready.  Only response routing is exclusive from
            // accepted AR through accepted RLAST.
            if (stem_axi_rvalid && conv_axi_rvalid)
                $fatal(1,"DEDICATED_LEVEL0_DUAL_RESPONSE_OWNER");
            if (level0_axi_rvalid && transformer_axi_rvalid)
                $fatal(1, "V8_P24_PRODUCTION_DUAL_HP0_RESPONSE_OWNER");
            if (!batch_mode_q && result_valid &&
                (!top1_captured_q || !top5_captured_q ||
                 hp_transaction_outstanding || level0_owner_compact ||
                 level1_owner_compact))
                $fatal(1, "V5_P24_PRODUCTION_UNQUIESCENT_RESULT");
            if (batch_mode_q && result_valid &&
                (!batch_result_valid ||
                 (top1_index != batch_result_top5_classes[9:0]) ||
                 (top1_logit_q6 !=
                  $signed(batch_result_top5_scores[31:0]))))
                $fatal(1, "V8_P24_PRODUCTION_BUFFERED_RESULT_IDENTITY");
            if (batch_mode_q && result_valid &&
                ((batch_result_image_index >= campaign_image_count_q) ||
                 (batch_result_context != batch_result_image_index[0])))
                $fatal(1, "V8_P24_PRODUCTION_RESULT_IMAGE_CONTEXT");
            if (batch_mode_q && !continuous_mode_q &&
                ((batch_logical_retires[15:9] != 7'd0) ||
                 (batch_physical_load_launches[15:4] != 12'd0) ||
                 (batch_physical_load_completions[15:4] != 12'd0) ||
                 (batch_physical_command_launches[7:4] != 4'd0) ||
                 (batch_physical_command_completions[7:4] != 4'd0) ||
                 (batch_p4_launches[7:3] != 5'd0) ||
                 (batch_p4_completions[7:3] != 5'd0) ||
                 (batch_results_emitted_i[15:2] != 14'd0)))
                $fatal(1, "V8_P24_PRODUCTION_LEGACY_ABI_COUNTER_OVERFLOW");
            if (core_conv_parallel_weight_active &&
                ((CONCURRENT_CONV_HP0 == 0) || !batch_mode_q ||
                 !continuous_mode_q || !core_conv_prestart_pending ||
                 (core_conv_compute_loan_active &&
                  (ENABLE_PAIRED_CONV_BORROW == 0))))
                $fatal(1,"DEDICATED_CONV_DDR_WINDOW_CONTRACT");
            // Paired mode may borrow P24 while its dedicated Conv DDR
            // service remains live. Shared arithmetic still requires C0 grant;
            // all existing batch/context and burst-owner checks remain active.
            if ((ENABLE_PAIRED_CONV_BORROW != 0) &&
                u_fullchain.u_conv_core.u_p24_core.pair_active_q &&
                !u_fullchain.c0_grant)
                $fatal(1,"PAIRED_CONV_COMPUTE_WITHOUT_C0_GRANT");
            if (core_conv_compute_loan_active &&
                (!batch_mode_q || !continuous_mode_q ||
                 !active_command_is_transformer ||
                 !core_conv_prestart_pending))
                $fatal(1, "V8_P24_PRODUCTION_ILLEGAL_ATTENTION_LOAN");
            if (!continuous_mode_q && core_conv_compute_loan_active)
                $fatal(1, "V8_P24_PRODUCTION_LEGACY_LOAN_ACTIVITY");
            if (core_prestart_fire &&
                (!batch_mode_q || !continuous_mode_q ||
                 (phase_q != P_FULLCHAIN_START) ||
                 !active_command_is_transformer ||
                 !active_command_prestart_next_q ||
                 !core_start_ready))
                $fatal(1, "V8_P24_PRODUCTION_ILLEGAL_PRIVATE_PRESTART");
            if (core_start_fire && batch_mode_q &&
                !batch_core_owner_ready)
                $fatal(1,
                    "V8_P24_PRODUCTION_CORE_START_WITHOUT_OWNER");
            if (core_conv_prestart_pending &&
                active_command_is_transformer &&
                !core_conv_weight_access_active &&
                conv_axi_arvalid && conv_axi_arready)
                $fatal(1,
                    "V8_P24_PRODUCTION_PRESTART_COMPACT_AXI_ESCAPE");
            if (core_prestart_fire && prestart_cert_valid_q)
                $fatal(1, "V8_P24_PRODUCTION_DUPLICATE_PRESTART_CERT");
            if (core_prestart_fire &&
                active_command_prestart_carried_q)
                $fatal(1,
                    "V8_P24_PRODUCTION_CONTINUATION_REPRESTART");
            if (batch_mode_q && active_command_prestart_carried_q &&
                ((phase_q == P_FULLCHAIN_START) ||
                 (phase_q == P_FULLCHAIN_RUN) ||
                 (phase_q == P_BATCH_COMMAND_RETURN)) &&
                (!continuous_mode_q || !prestart_cert_valid_q ||
                 !core_conv_prestart_pending ||
                 (active_command_generation_q !=
                  prestart_cert_generation_q) ||
                 ((active_command_image_index_q + 16'd1) !=
                  prestart_cert_image_index_q) ||
                 (active_command_context_q !=
                  ~prestart_cert_context_q) ||
                 (active_command_next_context_q !=
                  prestart_cert_context_q)))
                $fatal(1,
                    "V8_P24_PRODUCTION_CONTINUATION_CERT_MISMATCH");
            if (core_start_fire && active_command_adopt_prestarted_q &&
                (!prestart_cert_valid_q || !core_conv_prestart_pending ||
                 (active_command_generation_q !=
                  prestart_cert_generation_q) ||
                 (active_command_image_index_q !=
                  prestart_cert_image_index_q) ||
                 (active_command_context_q != prestart_cert_context_q) ||
                 (active_command_tag_q != prestart_cert_front_tag_q)))
                $fatal(1, "V8_P24_PRODUCTION_ADOPT_CERT_MISMATCH");
            if (batch_load_fire && (phase_q == P_FULLCHAIN_RUN) &&
                (!batch_load_lookahead_window ||
                 !batch_load_lookahead_identity_match ||
                 !conv_child_cert_valid_q ||
                 !conv_child_was_prestarted_q ||
                 !conv_child_release_valid_q || !stem_static_loaded))
                $fatal(1,
                    "V8_P24_PRODUCTION_UNCERTIFIED_SUFFIX_LOOKAHEAD");
            if (batch_loader_lookahead_q &&
                (!batch_mode_q || !continuous_mode_q))
                $fatal(1,
                    "V8_P24_PRODUCTION_LOOKAHEAD_OUTSIDE_CONTINUOUS_BATCH");
            if (batch_loader_lookahead_q && core_conv_weight_access_active &&
                preloader_record_pause_q &&
                !preloader_record_grandfather_q &&
                preloader_adapter_cmd_valid)
                $fatal(1,
                    "V8_P24_PRODUCTION_LOOKAHEAD_RECORD_ESCAPED_PAUSE");
            owner_prev_q <= {level1_owner_compact,
                             level0_owner_compact};
            outstanding_prev_q <= {level1_transaction_outstanding,
                                    level0_transaction_outstanding};
            level1_head_pop_prev_q <=
                m_axi_rvalid && m_axi_rready && m_axi_rlast;
            level0_head_pop_prev_q <=
                level0_axi_rvalid && level0_axi_rready && level0_axi_rlast;
        end
    end

    property v8_batch_result_stable_while_stalled_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        batch_mode_q && result_valid && !result_ready |=>
            result_valid &&
            $stable({result_generation, result_tag,
                     result_image_index, result_physical_context,
                     result_context_ordinal, top1_index, top1_logit_q6,
                     top5_indices, top5_logits});
    endproperty
    assert property (v8_batch_result_stable_while_stalled_p)
        else $fatal(1, "V8_P24_PRODUCTION_RESULT_STALL_UNSTABLE");

    property v8_top1_capture_samples_payload_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        core_top1_fire |=>
            top1_captured_q &&
            ({top1_index_q, top1_logit_q} ==
             $past({core_top1_index, core_top1_logit}));
    endproperty
    assert property (v8_top1_capture_samples_payload_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_TOP1_CAPTURE_PAYLOAD_MISMATCH");

    property v8_top5_capture_samples_payload_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        core_top5_fire |=>
            top5_captured_q &&
            ({top5_indices_q, top5_logits_q} ==
             $past({core_top5_indices, core_top5_logits}));
    endproperty
    assert property (v8_top5_capture_samples_payload_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_TOP5_CAPTURE_PAYLOAD_MISMATCH");

    property v8_top1_payload_freezes_after_capture_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        top1_captured_q |=> $stable({top1_index_q, top1_logit_q});
    endproperty
    assert property (v8_top1_payload_freezes_after_capture_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_TOP1_CHANGED_AFTER_CAPTURE");

    property v8_top5_payload_freezes_after_capture_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        top5_captured_q |=> $stable({top5_indices_q, top5_logits_q});
    endproperty
    assert property (v8_top5_payload_freezes_after_capture_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_TOP5_CHANGED_AFTER_CAPTURE");

    property v8_batch_result_requires_public_certificate_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        batch_mode_q && result_valid |-> batch_result_public_q;
    endproperty
    assert property (v8_batch_result_requires_public_certificate_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RESULT_BYPASSED_PUBLIC_CERTIFICATE");

    property v8_batch_result_public_certificate_arms_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        batch_mode_q && batch_result_valid && batch_result_quiescent &&
        !batch_result_public_q && !batch_result_commit_q &&
        !batch_result_fire |=> batch_result_public_q;
    endproperty
    assert property (v8_batch_result_public_certificate_arms_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RESULT_PUBLIC_CERTIFICATE_NOT_ARMED");

    property v8_batch_result_commit_relay_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        batch_result_host_commit |=>
            batch_result_commit_q && batch_result_fire &&
            !batch_result_public_q;
    endproperty
    assert property (v8_batch_result_commit_relay_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RESULT_COMMIT_RELAY_CONTRACT");

    property v8_batch_result_pop_requires_registered_commit_p;
        @(posedge clk) disable iff (!rst_n || internal_clear)
        batch_result_fire |-> batch_result_commit_q;
    endproperty
    assert property (v8_batch_result_pop_requires_registered_commit_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RESULT_POP_WITHOUT_REGISTERED_COMMIT");

    property v8_batch_result_commit_cannot_rearm_public_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        batch_result_commit_q |=> !batch_result_public_q;
    endproperty
    assert property (v8_batch_result_commit_cannot_rearm_public_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RESULT_COMMIT_REARMED_PUBLIC");

    property v8_host_cert_admission_safe_p;
        @(posedge clk) disable iff (!rst_n)
        (start_fire || clear_fire) |-> all_clear_ready;
    endproperty
    assert property (v8_host_cert_admission_safe_p)
        else $fatal(1, "V8_P24_PRODUCTION_STALE_HOST_QUIESCENCE_CERT");

    property v8_host_cert_invalidates_p;
        @(posedge clk) disable iff (!rst_n)
        (!host_terminal_phase || internal_clear_q ||
         start_fire || clear_fire ||
         ((phase_q != P_FAULT) && active_fault_event))
        |=> !host_quiescent_cert_q;
    endproperty
    assert property (v8_host_cert_invalidates_p)
        else $fatal(1, "V8_P24_PRODUCTION_HOST_CERT_NOT_INVALIDATED");

    property v8_host_cert_rearms_p;
        @(posedge clk) disable iff (!rst_n)
        host_terminal_phase && !internal_clear_q && all_clear_ready &&
        !start_fire && !clear_fire &&
        !((phase_q != P_FAULT) && active_fault_event)
        |=> host_quiescent_cert_q;
    endproperty
    assert property (v8_host_cert_rearms_p)
        else $fatal(1, "V8_P24_PRODUCTION_HOST_CERT_NOT_REARMED");

    property v8_prestart_valid_held_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        core_conv_prestart_valid && !core_conv_prestart_ready &&
        !core_start_fire
        |=> core_conv_prestart_valid;
    endproperty
    assert property (v8_prestart_valid_held_p)
        else $fatal(1, "V8_P24_PRODUCTION_PRESTART_VALID_DROPPED");

    property v8_prestart_pending_certificate_matches_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        (phase_q == P_FULLCHAIN_START) && core_prestart_required &&
        core_conv_prestart_pending
        |-> prestart_cert_valid_q &&
            (prestart_cert_generation_q == active_command_generation_q) &&
            (prestart_cert_image_index_q ==
             (active_command_image_index_q + 16'd1)) &&
            (prestart_cert_context_q == active_command_next_context_q) &&
            (prestart_cert_front_tag_q ==
             (active_command_next_context_q ? 4'd7 : 4'd1));
    endproperty
    assert property (v8_prestart_pending_certificate_matches_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_PRESTART_PENDING_CERT_MISMATCH");

    property v8_prestart_pending_unblocks_start_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        (phase_q == P_FULLCHAIN_START) && core_prestart_required &&
        core_conv_prestart_pending && prestart_cert_valid_q &&
        batch_core_owner_ready && core_start_ready
        |-> core_start_valid;
    endproperty
    assert property (v8_prestart_pending_unblocks_start_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_ACCEPTED_PRESTART_BLOCKED_CORE_START");

    property v8_loan_owner_control_is_registered_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || !batch_mode_q || !continuous_mode_q)
        core_conv_compute_loan_control_q ==
            $past(core_conv_weight_access_active);
    endproperty
    assert property (v8_loan_owner_control_is_registered_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_LOAN_OWNER_CONTROL_NOT_REGISTERED");

    property v8_loan_owner_transition_cannot_fire_payload_p;
        @(posedge clk) disable iff
            (!rst_n || internal_clear || fail_stop_fault)
        batch_mode_q && continuous_mode_q && active_command_is_transformer &&
        (core_conv_compute_loan_control_q !=
         core_conv_weight_access_active)
        |-> !(conv_service_request_valid && conv_service_request_ready);
    endproperty
    assert property (v8_loan_owner_transition_cannot_fire_payload_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_LOAN_OWNER_TRANSITION_FIRED_PAYLOAD");

    property v8_raw_fault_reports_from_registered_root_p;
        @(posedge clk) disable iff (!rst_n || internal_clear)
        (raw_child_fault_event || phase_protocol_fault) |=> fault;
    endproperty
    assert property (v8_raw_fault_reports_from_registered_root_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RAW_FAULT_REPORT_RELAY_LOST");

    property v8_raw_fault_blocks_success_before_report_p;
        @(posedge clk) disable iff (!rst_n || internal_clear)
        fail_stop_fault |->
            (!result_valid && !done && !batch_result_host_commit);
    endproperty
    assert property (v8_raw_fault_blocks_success_before_report_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_RAW_FAULT_EXPOSED_SUCCESS");

    property v8_reported_fault_has_fail_stop_root_p;
        @(posedge clk) disable iff (!rst_n || internal_clear)
        fault |-> fail_stop_fault;
    endproperty
    assert property (v8_reported_fault_has_fail_stop_root_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_FAULT_REPORT_WITHOUT_FAIL_STOP");

    property v8_start_config_certificate_atomic_p;
        @(posedge clk) disable iff (!rst_n || clear_fire)
        start_capture_fire && !raw_child_fault_event &&
        !phase_protocol_fault && !control_fault_active |=>
            start_stage_valid_q &&
            (start_stage_config_valid_q == $past(campaign_config_valid));
    endproperty
    assert property (v8_start_config_certificate_atomic_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_START_CONFIG_CERTIFICATE_NOT_ATOMIC");

    property v8_start_commit_requires_config_certificate_p;
        @(posedge clk) disable iff (!rst_n || internal_clear)
        start_fire |-> start_stage_config_valid_q;
    endproperty
    assert property (v8_start_commit_requires_config_certificate_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_START_WITHOUT_CONFIG_CERTIFICATE");

    property v8_invalid_start_reports_fault_p;
        @(posedge clk) disable iff (!rst_n || internal_clear)
        start_stage_config_fault |=> fault;
    endproperty
    assert property (v8_invalid_start_reports_fault_p)
        else $fatal(1,
            "V8_P24_PRODUCTION_INVALID_START_NOT_FAULTED");

    wire batch_result_quiescent_no_l0_req_ref = !preloader_busy && !conv_service_busy &&
        !core_busy && !preloader_rd_outstanding &&
        !level0_transaction_outstanding && !level1_transaction_outstanding &&
        !level1_switch_pending &&
        !level0_owner_compact && !level1_owner_compact &&
        !preloader_rd_cmd_valid && !stem_axi_arvalid && !conv_axi_arvalid &&
        !transformer_axi_arvalid && !m_axi_arvalid && !m_axi_rvalid;
    wire pipeline_idle_quiescent_ref = !busy && batch_result_quiescent_no_l0_req_ref &&
        !idle_l0_req_c && !core_conv_prestart_pending;
    always_ff @(posedge clk) if (rst_n) begin
        if ((batch_result_quiescent_no_l0_req !== batch_result_quiescent_no_l0_req_ref) ||
            (pipeline_idle_quiescent !== pipeline_idle_quiescent_ref))
            $fatal(1, "V8_P24_PIPELINE_QUIESCENT_FACTOR_MISMATCH");
        if (batch_mode_q && core_done_fire &&
            (active_command_has_next_image_q !==
             (({1'b0, active_command_image_index_q} + 17'd1) <
              {1'b0, batch_active_image_count})))
            $fatal(1, "V8_P24_PIPELINE_HAS_NEXT_IMAGE_Q_MISMATCH");
    end
    // synthesis translate_on
`endif

    // Keep review-visible evidence signals from becoming accidental implicit
    // nets while allowing synthesis to remove unused counter fanout.
    logic unused_evidence;
    assign unused_evidence = ^{
        core_conv_request_tile, conv_service_done,
        conv_service_active_tag, conv_service_accepted_tiles,
        conv_service_weight_beats, conv_service_bias_beats,
        conv_service_axi_commands, conv_service_backpressure,
        conv_service_plan_cycles, level0_ar_transactions,
        level0_r_beats, level0_response_errors, core_total_cycles,
        unused_preloader_cycles, unused_image_words,
        unused_stem_weight_words, unused_stem_bias_values,
        batch_compute_done, batch_active_generation,
        batch_active_image_index, batch_active_context,
        batch_result_context};
endmodule
