`timescale 1ns/1ps

// Complete P24 Transformer weighted-layer local datapath.
//
// The layer owns exactly one resident activation store (inside
// v5_p24_activation_replay_shell), two context-selected ordered identity
// stores and one compact double-buffered weight tile streamer.  A layer command is captured once,
// expanded into ordered P24/P16/P8 output-tile descriptors, and executed with
// no activation or demand-weight DDR interface.  While the active tile is
// replayed from local memories, the independent descriptor generator allows
// the streamer's staging bank to refill the next tile through AXI64.
//
// Tile ordering is deliberately strict:
//   resident tile -> router descriptor -> replay shell -> identity join ->
//   result router drain -> tile release.
// Only after the final tile has drained and released is the inactive
// activation epoch published with one atomic swap.
//
// Address units are fixed by the compact payload format:
//   weight_addr = weight_payload_base +
//       (weight_legacy_base + output_base * group_count) * 40
//   bias_addr = bias_payload_base + (bias_base_row + output_base) * 4
// weight_legacy_base is therefore measured in 40-byte weight records and
// bias_base_row in 4-byte bias rows.  output_base is output_tile * 24.
module v5_p24_transformer_weighted_layer #(
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_TF_PRIVATE_LINEAR = 0,
    parameter integer PRIVATE_SPATIAL_LANES = 2,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 48,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_CHANNELS = 768,
    parameter integer MAX_GROUPS = (ENABLE_WINOGRAD_F23 ? 48 : 36),
    // The resident activation path is still limited to 768 channels, but the
    // external head route must enumerate 1000 logits (42 P24 tiles).  Raising
    // this descriptor/result width does not enlarge the resident store.
    parameter integer MAX_OUTPUTS = 1000,
    parameter integer IDENTITY_TILES = 8,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer MAX_OUTSTANDING_BURSTS = 1,
    parameter integer TILE_TAG_W = 16,
    parameter integer USE_EXTERNAL_COMPUTE = 0,
    parameter integer EXTERNAL_GROUP_W = 7,
    parameter integer ENABLE_EXACT_EVENT_SUPPORT = 0,
    parameter integer MIN_EVENT_SUPPORT_GROUPS = 2,
    parameter integer MIN_PRIVATE_EVENT_SUPPORT_GROUPS = 2,
    parameter integer MAX_EVENT_SUPPORT_GROUPS = MAX_GROUPS,
    parameter integer EVENT_SUPPORT_POSITIONS = MAX_POSITIONS,
    // G3: once the result path proves that the active weight tile has no
    // remaining consumers, return its ownership in the same cycle as that
    // drain certificate.  The ready/valid handshake remains fail-safe: if the
    // streamer cannot accept the early release, L_RELEASE retains the token.
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    // G3 sub-mechanism: once the exact active-tile metadata is resident,
    // co-issue the consumer launch with the otherwise control-only WAIT and
    // ROUTER_DESC states.  Keeping this separately overridable makes the
    // drain-release and resident-launch contributions independently ablatable;
    // production G3 enables both by default.
    parameter integer ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH =
        ENABLE_G3_LIFETIME_RESIDENT_COSCHED,
    // Paired resident-consumer replay gate. When enabled, an externally supplied
    // activation/result descriptor runs two independent consumers against
    // each resident weight tile before ownership is returned.  The default
    // remains the production one-consumer contract.  Internal activation,
    // identity and residual routes are deliberately rejected until their
    // context banks are integrated at the Transformer-core boundary.
    parameter integer ENABLE_PAIRED_RESIDENT_CONSUMER_REPLAY = 0,
    // Runtime paired-replay capability. When enabled (and the static
    // paired parameter above is zero), layer_resident_consumer_count is
    // sampled atomically with layer_start.  The captured value, never the
    // live input, owns the complete tile/refcount/release lifetime.
    parameter integer ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT = 0,
    parameter integer TILE_CHANNELS = 24,
    parameter integer STORE_TILES =
        (MAX_CHANNELS + TILE_CHANNELS - 1) / TILE_CHANNELS,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter integer STORE_TILE_W =
        (STORE_TILES <= 1) ? 1 : $clog2(STORE_TILES),
    parameter integer OUTPUT_TILE_COUNT =
        (MAX_OUTPUTS + PE_COUNT - 1) / PE_COUNT,
    parameter integer OUTPUT_TILE_W =
        (OUTPUT_TILE_COUNT <= 1) ? 1 : $clog2(OUTPUT_TILE_COUNT),
    parameter integer IDENTITY_TILE_W =
        (IDENTITY_TILES <= 1) ? 1 : $clog2(IDENTITY_TILES),
    parameter integer OUTPUT_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1),
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter bit ENABLE_R7_POSTPROCESS_HOLD = 1'b0,
    parameter integer STATIC_SHARED_ARRAY = 0
)(
    input wire att_share_valid,
    input wire [863:0] att_share_a,
    input wire [95:0] att_share_b,
    output wire [895:0] att_share_p,
    input  logic clk,
    input  logic rst_n,
    input  tri1 winograd_layer_enable,
    input  tri1 tf_support_full_positions,

    // Transaction-boundary clear.  The caller holds clear until clear_ready
    // and deasserts it after the handshake.  Resident memory contents survive.
    input  logic clear,
    output logic clear_ready,

    // Initial/host activation preload into the inactive epoch.  These ports
    // are available only while no layer command is active.
    input  logic preload_activation_wr_valid,
    output logic preload_activation_wr_ready,
    input  logic [POS_W-1:0] preload_activation_wr_position,
    input  logic [STORE_TILE_W-1:0] preload_activation_wr_tile,
    input  logic [4:0] preload_activation_wr_valid_lanes,
    input  logic [TILE_CHANNELS*3-1:0] preload_activation_wr_data,
    input  logic preload_activation_swap_valid,
    output logic preload_activation_swap_ready,
    output logic preload_activation_swap_done,
    output logic activation_active_valid,
    output logic activation_active_epoch,
    output logic activation_write_epoch,

    // Optional local activation provider.  This ingress is used when the
    // source geometry cannot fit the 14x14 resident store (notably idx0
    // 28x28x64 -> 14x14 K3/s2/p1).  It is still a local replay interface and
    // therefore adds no activation DDR demand-fetch path.
    input  logic external_activation_source_ready,
    output logic external_activation_cfg_valid,
    // Descriptor-captured image context presented with the provider-config
    // handshake.  A paired run substitutes its resident-consumer ordinal;
    // a serial run retains layer_context_slot.  External providers must latch
    // this value on cfg_valid/cfg_ready rather than sampling a live FSM bit on
    // a later activation response.
    output logic external_activation_cfg_context_slot,
    input  logic external_activation_cfg_ready,
    output logic external_activation_req_valid,
    input  logic external_activation_req_ready,
    output logic [POS_W-1:0] external_activation_req_position,
    output logic [GROUP_ADDR_W-1:0] external_activation_req_group,
    input  logic external_activation_rsp_valid,
    output logic external_activation_rsp_ready,
    input  logic [POS_W-1:0] external_activation_rsp_position,
    input  logic [GROUP_ADDR_W-1:0] external_activation_rsp_group,
    input  logic [LANES*3-1:0] external_activation_rsp_spike,
    input  logic [LANES-1:0] external_activation_rsp_lane_valid,
    input  logic [PE_COUNT*2*3-1:0] external_activation_rsp_dw_spike,
    input  logic [PE_COUNT*LANES-1:0]
        external_activation_rsp_pe_lane_valid,
    input  logic external_activation_rsp_depthwise,

    // Shared replay-compute endpoint.  Only the narrow AXI64 staging stream,
    // activation transactions and completed result batches cross this layer
    // boundary; the 7680-bit active weight row remains inside the fabric.
    output logic external_compute_stage_begin_valid,
    input  logic external_compute_stage_begin_ready,
    output logic [EXTERNAL_GROUP_W-1:0]
        external_compute_stage_begin_group_count,
    output logic [OUTPUT_COUNT_W-1:0]
        external_compute_stage_begin_output_count,
    output logic [TILE_TAG_W-1:0]
        external_compute_stage_begin_tile_tag,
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
    output logic [POSITION_COUNT_W-1:0]
        external_compute_cfg_position_count,
    output logic [EXTERNAL_GROUP_W-1:0]
        external_compute_cfg_group_count,
    output logic external_compute_cfg_depthwise,
    output logic external_compute_cfg_dual_position,
    output logic external_compute_cfg_winograd_f23,
    output logic [OUTPUT_W-1:0] external_compute_cfg_output_base,
    output logic [TILE_TAG_W-1:0] external_compute_cfg_tile_tag,
    output logic external_compute_group_mask_valid,
    input  logic external_compute_group_mask_ready,
    output logic [POS_W-1:0] external_compute_group_mask_position,
    output logic [MAX_GROUPS-1:0] external_compute_group_mask_bits,
    input  logic external_compute_busy,
    input  logic external_compute_done,
    input  logic external_compute_fault,
    input  logic external_compute_activation_req_valid,
    output logic external_compute_activation_req_ready,
    input  logic [POS_W-1:0] external_compute_activation_req_position,
    input  logic [EXTERNAL_GROUP_W-1:0]
        external_compute_activation_req_group,
    output logic external_compute_activation_rsp_valid,
    input  logic external_compute_activation_rsp_ready,
    output logic [POS_W-1:0]
        external_compute_activation_rsp_position,
    output logic [EXTERNAL_GROUP_W-1:0]
        external_compute_activation_rsp_group,
    output logic [LANES*3-1:0]
        external_compute_activation_rsp_spike,
    output logic [LANES*6-1:0] external_compute_activation_rsp_winograd_spike,
    output logic [4:0] external_compute_activation_rsp_winograd_component,
    output logic [LANES-1:0]
        external_compute_activation_rsp_lane_valid,
    output logic [PE_COUNT*TF_DW_TAPS_PER_PE*3-1:0]
        external_compute_activation_rsp_dw_spike,
    output logic [PE_COUNT*LANES-1:0]
        external_compute_activation_rsp_pe_lane_valid,
    input  logic external_compute_result_valid,
    output logic external_compute_result_ready,
    input  logic [POS_W-1:0] external_compute_result_position,
    input  logic [OUTPUT_W-1:0] external_compute_result_output_base,
    input  logic [TILE_TAG_W-1:0] external_compute_result_tile_tag,
    input  logic [PE_COUNT-1:0] external_compute_result_pe_mask,
    input  logic [PE_COUNT*BW_ACC-1:0] external_compute_result_acc,
    output logic compute_quiescent,
    output logic private_linear_active,

    // One atomic layer descriptor.  output_tile_base, rather than a raw
    // output channel base, makes the result-store 24-channel alignment an
    // interface invariant.  output_channels must be a non-zero multiple of 8.
    input  logic layer_start_valid,
    output logic layer_start_ready,
    input  logic [POSITION_COUNT_W-1:0] layer_position_count,
    input  logic [15:0] layer_in_h,
    input  logic [15:0] layer_in_w,
    input  logic [15:0] layer_out_h,
    input  logic [15:0] layer_out_w,
    input  logic [15:0] layer_in_channels,
    input  logic [5:0] layer_in_channel_shift,
    input  logic [GROUP_COUNT_W-1:0] layer_group_count,
    input  logic [1:0] layer_kernel_size,
    input  logic [1:0] layer_stride,
    input  logic [1:0] layer_padding,
    input  logic layer_linear_mode,
    input  logic layer_depthwise,
    input  logic [OUTPUT_TILE_W-1:0] layer_output_tile_base,
    input  logic [OUTPUT_W-1:0] layer_output_channels,
    input  logic [63:0] layer_weight_payload_base,
    input  logic [63:0] layer_bias_payload_base,
    input  logic [63:0] layer_weight_legacy_base,
    input  logic [63:0] layer_bias_base_row,
    input  logic [5:0] layer_output_shift,
    input  logic layer_residual_add,
    input  logic layer_save_identity,
    input  logic layer_external_route,
    input  logic layer_external_activation_source,
    // Program identity is captured atomically with the descriptor.  It is not
    // sampled live by the post-result observer below.
    input  logic [6:0] layer_program_index,
    input  logic layer_context_slot,
    input  tri0 [7:0] layer_generation,
    // Legal values are one (matched serial/B0) and two (paired reuse/B1).
    // The input is ignored unless ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT=1.
    input  logic [1:0] layer_resident_consumer_count,
    input  logic [TILE_TAG_W-1:0] layer_tile_tag_base,

    output logic layer_busy,
    output logic layer_done,
    output logic layer_fault,
    output logic local_endpoint_fault,
    output logic [3:0] layer_state,
    output logic [OUTPUT_TILE_W-1:0] active_output_tile,
    output logic [OUTPUT_W-1:0] active_output_base,
    output logic [TILE_TAG_W-1:0] active_tile_tag,
    output logic [63:0] active_weight_addr,
    output logic [63:0] active_bias_addr,
    output logic active_resident_consumer,
    output logic [1:0] resident_consumers_remaining,

    // Two single-epoch identity stores are selected exclusively by the
    // descriptor-captured context slot.  A bit is cleared before a fresh
    // non-residual identity build and published only after the final tile has
    // fully drained, so a residual descriptor can fail closed on stale data.
    output logic [1:0] identity_context_valid,
    output logic [15:0] identity_context_generation,

    // Observational P3 post-result activation-write tap.  fire is exactly the
    // internal activation-store write handshake; these outputs do not feed
    // any producer ready path.  The producer's frozen schedule is tile-major,
    // position-minor, with valid_lanes carrying the final P3 tail of eight.
    output logic p3_activation_write_fire,
    output logic p3_activation_write_context,
    output logic [POS_W-1:0] p3_activation_write_position,
    output logic [STORE_TILE_W-1:0] p3_activation_write_tile,
    output logic [4:0] p3_activation_write_valid_lanes,
    output logic [TILE_CHANNELS*3-1:0] p3_activation_write_data,

    // Preserve-source route used by Q/K/V producers.  These batches are the
    // exact postprocess/join output and obey ordinary stable ready/valid
    // semantics under arbitrary downstream backpressure.
    output logic external_batch_valid,
    input  logic external_batch_ready,
    output logic [POS_W-1:0] external_batch_position,
    output logic [OUTPUT_W-1:0] external_batch_output_base,
    output logic [TILE_TAG_W-1:0] external_batch_tile_tag,
    // Context travels with the accepted batch.  Downstream elastic cuts must
    // retain this sideband with the arithmetic payload; sampling the live
    // active context after acceptance is not safe across pair advancement.
    output logic external_batch_resident_consumer,
    output logic [PE_COUNT-1:0] external_batch_pe_mask,
    output logic [PE_COUNT*32-1:0] external_batch_value_q6,
    output logic [PE_COUNT*3-1:0] external_batch_spike_q0,

    // Layer-local accounting.  All counters reset on an accepted layer_start.
    output logic [63:0] layer_cycles,
    output logic [63:0] tile_descriptors_issued,
    output logic [63:0] tiles_completed,
    output logic [63:0] result_batches,
    output logic [63:0] activation_batches_written,
    output logic [63:0] identity_batches_read,
    output logic [63:0] identity_batches_written,
    output logic [63:0] local_replay_groups,
    output logic [63:0] refill_compute_overlap_cycles,
    output logic [63:0] axi_read_commands,
    output logic [63:0] axi_read_beats,
    output logic [63:0] external_batches,
    output logic [63:0] resident_consumer_runs_completed,
    output logic [63:0] resident_refcount_loads,
    output logic [63:0] resident_refcount_decrements,
    output logic [63:0] resident_final_release_certificates,
    // Architectural proof point: this integrated layer has no legacy or
    // demand-fetch weight port.  The counter is tied to zero by construction.
    output logic [63:0] legacy_demand_ddr_requests,

    // Compact-weight AXI4 read master, 64-bit data path.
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
    output logic m_axi_rready
`ifdef V5_SIM_ASSERTS

    // Simulation-only deterministic backpressure injection.  The tri0 default
    // keeps every existing testbench compatible; this port is absent from
    // production synthesis where V5_SIM_ASSERTS is not defined.
    , input tri0 sim_router_descriptor_ready_block
`endif
);

    // Captured layer route owns all staging and replay handshakes.
    logic private_mode_q;
    wire shell_private_req_ready;
    logic  endpoint_stage_begin_valid;
    logic  endpoint_stage_begin_ready;
    wire  private_stage_begin_ready;
    logic [EXTERNAL_GROUP_W-1:0] endpoint_stage_begin_group_count;
    logic [OUTPUT_COUNT_W-1:0] endpoint_stage_begin_output_count;
    logic [TILE_TAG_W-1:0] endpoint_stage_begin_tile_tag;
    logic  endpoint_stage_weight_valid;
    logic  endpoint_stage_weight_ready;
    wire  private_stage_weight_ready;
    logic [63:0] endpoint_stage_weight_data;
    logic  endpoint_stage_weight_last;
    logic  endpoint_stage_bias_valid;
    logic  endpoint_stage_bias_ready;
    wire  private_stage_bias_ready;
    logic [63:0] endpoint_stage_bias_data;
    logic  endpoint_stage_bias_last;
    logic  endpoint_stage_done;
    wire  private_stage_done;
    logic  endpoint_stage_active;
    wire  private_stage_active;
    logic  endpoint_staged_ready;
    wire  private_staged_ready;
    logic  endpoint_activate_valid;
    logic  endpoint_activate_unowned_valid;
    logic  endpoint_activate_ready;
    wire  private_activate_ready;
    logic  endpoint_copy_active;
    wire  private_copy_active;
    logic  endpoint_copy_done;
    wire  private_copy_done;
    logic  endpoint_start_valid;
    logic  endpoint_start_ready;
    wire  private_start_ready;
    wire  private_group_mask_ready;
    logic [POSITION_COUNT_W-1:0] endpoint_cfg_position_count;
    logic [EXTERNAL_GROUP_W-1:0] endpoint_cfg_group_count;
    logic  endpoint_cfg_depthwise;
    logic  endpoint_cfg_dual_position;
    logic  endpoint_cfg_winograd_f23;
    logic [OUTPUT_W-1:0] endpoint_cfg_output_base;
    logic [TILE_TAG_W-1:0] endpoint_cfg_tile_tag;
    logic  endpoint_group_mask_valid;
    logic  endpoint_group_mask_ready;
    logic [POS_W-1:0] endpoint_group_mask_position;
    logic [MAX_GROUPS-1:0] endpoint_group_mask_bits;
    logic  endpoint_busy;
    wire  private_busy;
    logic  endpoint_done;
    wire  private_done;
    logic  endpoint_fault;
    wire  private_fault;
    logic  endpoint_activation_req_valid;
    wire  private_activation_req_valid;
    logic  endpoint_activation_req_ready;
    logic [POS_W-1:0] endpoint_activation_req_position;
    wire [POS_W-1:0] private_activation_req_position;
    logic [EXTERNAL_GROUP_W-1:0] endpoint_activation_req_group;
    wire [EXTERNAL_GROUP_W-1:0] private_activation_req_group;
    logic  endpoint_activation_rsp_valid;
    logic  endpoint_activation_rsp_ready;
    wire  private_activation_rsp_ready;
    logic [POS_W-1:0] endpoint_activation_rsp_position;
    logic [EXTERNAL_GROUP_W-1:0] endpoint_activation_rsp_group;
    logic [LANES*3-1:0] endpoint_activation_rsp_spike;
    logic [LANES*6-1:0] endpoint_activation_rsp_winograd_spike;
    logic [4:0] endpoint_activation_rsp_winograd_component;
    logic [LANES-1:0] endpoint_activation_rsp_lane_valid;
    logic [PE_COUNT*TF_DW_TAPS_PER_PE*3-1:0] endpoint_activation_rsp_dw_spike;
    logic [PE_COUNT*LANES-1:0] endpoint_activation_rsp_pe_lane_valid;
    logic  endpoint_result_valid;
    wire  private_result_valid;
    logic  endpoint_result_ready;
    logic [POS_W-1:0] endpoint_result_position;
    wire [POS_W-1:0] private_result_position;
    logic [OUTPUT_W-1:0] endpoint_result_output_base;
    wire [OUTPUT_W-1:0] private_result_output_base;
    logic [TILE_TAG_W-1:0] endpoint_result_tile_tag;
    wire [TILE_TAG_W-1:0] private_result_tile_tag;
    logic [PE_COUNT-1:0] endpoint_result_pe_mask;
    wire [PE_COUNT-1:0] private_result_pe_mask;
    logic [PE_COUNT*BW_ACC-1:0] endpoint_result_acc;
    wire [PE_COUNT*BW_ACC-1:0] private_result_acc;

    typedef enum logic [3:0] {
        L_IDLE          = 4'd0,
        L_DESC_CHECK    = 4'd1,
        L_DESC_DECIDE   = 4'd2,
        L_ADDRESS_SEED  = 4'd3,
        L_WAIT_TILE     = 4'd4,
        L_ROUTER_DESC   = 4'd5,
        L_SHELL_START   = 4'd6,
        L_COMPUTE       = 4'd7,
        L_DRAIN         = 4'd8,
        L_RELEASE       = 4'd9,
        L_EPOCH_SWAP    = 4'd10,
        L_FAULT         = 4'd15
    } layer_state_t;

    (* fsm_encoding = "one_hot" *) layer_state_t state_q;
    logic fault_q;
    logic endpoint_fault_q;
    logic child_fault_any;
    logic child_fault_event_q;
    logic local_child_fault_any;
    logic local_child_fault_event_q;
    logic clear_fire;
    logic start_fire;
    logic descriptor_ok_comb;
    logic descriptor_check_q;

    // Atomically captured layer descriptor.
    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic [15:0] in_h_q;
    logic [15:0] in_w_q;
    logic [15:0] out_h_q;
    logic [15:0] out_w_q;
    logic [15:0] in_channels_q;
    logic [5:0] in_channel_shift_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    logic [1:0] kernel_size_q;
    logic [1:0] stride_q;
    logic [1:0] padding_q;
    logic linear_mode_q;
    logic depthwise_q;
    logic [OUTPUT_TILE_W-1:0] output_tile_base_q;
    logic [OUTPUT_W-1:0] output_channels_q;
    logic [63:0] weight_payload_base_q;
    logic [63:0] bias_payload_base_q;
    logic [63:0] weight_legacy_base_q;
    logic [63:0] bias_base_row_q;
    logic [5:0] output_shift_q;
    logic residual_add_q;
    logic save_identity_q;
    logic external_route_q;
    logic external_activation_source_q;
    logic [6:0] program_index_q;
    // Pre-registered on start_fire alongside program_index_q so geometry
    // validation never decodes program_index_q before the *12/*9 mux.
    logic winograd_f23_q;
    wire local_active_ok = rst_n && !clear;
    logic context_slot_q;
    logic [7:0] generation_q;
    logic [TILE_TAG_W-1:0] tile_tag_base_q;

    // Five-cycle shift/add seed for output_base * group_count.  Subsequent
    // descriptors use fixed address strides and require no variable multiply.
    logic [2:0] address_seed_step_q;
    logic [23:0] address_product_q; logic [63:0] weight_seed_base_q;
    logic [23:0] address_multiplicand_q;
    logic [OUTPUT_TILE_W-1:0] address_multiplier_q;
    logic [23:0] address_product_next;
    logic [23:0] address_seed_multiplicand;
    logic [63:0] weight_tile_stride_q;

    // Descriptor producer runs independently from the tile execution FSM.
    logic descriptor_pending_q;
    logic [OUTPUT_W-1:0] descriptor_remaining_q;
    logic [OUTPUT_TILE_W-1:0] descriptor_tile_q;
    logic [TILE_TAG_W-1:0] descriptor_tag_q;
    logic [63:0] descriptor_weight_addr_q;
    logic [63:0] descriptor_bias_addr_q;
    logic [OUTPUT_COUNT_W-1:0] descriptor_output_count;
    logic streamer_descriptor_valid;
    logic streamer_descriptor_ready;
    logic descriptor_fire;

    // Current tile execution cursor.
    logic [OUTPUT_W-1:0] compute_remaining_q;
    logic [OUTPUT_TILE_W-1:0] compute_tile_q;
    logic [TILE_TAG_W-1:0] compute_tag_q;
    logic [63:0] compute_weight_addr_q;
    logic [63:0] compute_bias_addr_q;
    logic [PE_COUNT-1:0] compute_expected_mask;
    logic compute_last_tile;
    logic shell_done_seen_q;
    logic router_done_seen_q;
    logic [31:0] external_tile_batches_q;
    logic active_resident_consumer_q;
    logic [1:0] resident_consumer_count_q;
    logic [1:0] resident_consumers_remaining_q;
    logic [1:0] requested_resident_consumer_count_c;
    logic requested_resident_consumer_count_valid_c;
    logic pair_consumer_advance;
    logic resident_consumer_last;

    // Activation shell wiring.
    logic shell_clear_ready;
    logic shell_clear_state_safe;
    logic shell_clear_admit_c;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no" *)
    logic shell_clear_admit_q;
    logic shell_activation_wr_valid;
    logic shell_activation_wr_ready;
    logic [POS_W-1:0] shell_activation_wr_position;
    logic [STORE_TILE_W-1:0] shell_activation_wr_tile;
    logic [4:0] shell_activation_wr_valid_lanes;
    logic [TILE_CHANNELS*3-1:0] shell_activation_wr_data;
    logic shell_activation_swap_valid;
    logic shell_activation_swap_ready;
    logic shell_activation_swap_done;
    // Accept an external preload swap at a narrow local request wall before
    // presenting it to the activation store.  Without this pending bit, the
    // Transformer supervisor state can propagate through swap priority, P3
    // response validity and the attention/operand backpressure network in one
    // cycle.  The swap is rare and gains one fixed request cycle; throughput
    // of activation records is unchanged.
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic preload_swap_pending_q;
    logic preload_swap_inflight_q;
    // Entering L_EPOCH_SWAP is possible only after the final resident-weight
    // release handshake.  Retain that release as a local certificate so the
    // streamer's wide combinational busy cone cannot drive activation-store
    // swap VALID and, through swap priority, the whole upstream ready chain.
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic epoch_swap_release_cert_q;
    logic internal_swap_valid;
    logic shell_start_valid;
    logic shell_start_ready;
    logic shell_busy;
    logic shell_done;
    logic shell_fault;
    logic shell_local_endpoint_fault;
    logic shell_weight_req_valid;
    logic shell_weight_req_ready;
    logic [GROUP_ADDR_W-1:0] shell_weight_req_group;
    logic shell_weight_rsp_valid;
    logic shell_weight_rsp_ready;
    logic [PE_COUNT*LANES*BW_W-1:0] shell_weight_rsp_weight;
    logic [PE_COUNT*BW_BIAS-1:0] shell_weight_rsp_bias;
    logic [PE_COUNT-1:0] shell_weight_rsp_pe_mask;
    logic [GROUP_ADDR_W-1:0] shell_weight_rsp_group;
    logic shell_weight_rsp_last_group;
    logic [TILE_TAG_W-1:0] shell_weight_rsp_tile_tag;
    logic shell_result_valid;
    logic shell_result_ready;
    logic [POS_W-1:0] shell_result_position;
    logic [OUTPUT_W-1:0] shell_result_output_base;
    logic [TILE_TAG_W-1:0] shell_result_tile_tag;
    logic [PE_COUNT-1:0] shell_result_pe_mask;
    logic [PE_COUNT*BW_ACC-1:0] shell_result_acc;

    // Streamer status and observability.
    logic [1:0] streamer_descriptor_occupancy;
    logic streamer_release_valid;
    logic streamer_release_ready;
    logic streamer_release_fire;
    logic streamer_release_activate_opportunity;
    logic streamer_release_activate_commit;
    logic tile_drain_complete;
    logic tile_resident_cert;
    logic g3_wait_tile_colaunch;
    logic streamer_active_valid;
    logic [PE_COUNT-1:0] streamer_active_pe_mask;
    logic [GROUP_COUNT_W-1:0] streamer_active_group_count;
    logic [TILE_TAG_W-1:0] streamer_active_tile_tag;
    logic streamer_publish_valid;
    logic [PE_COUNT-1:0] streamer_publish_pe_mask;
    logic [GROUP_COUNT_W-1:0] streamer_publish_group_count;
    logic [TILE_TAG_W-1:0] streamer_publish_tile_tag;
    logic tile_active_cert;
    logic tile_publish_cert;
    logic tile_visible_valid;
    logic streamer_tile_activated;
    logic streamer_refill_active;
    logic streamer_staged_ready;
    logic streamer_copy_active;
    logic streamer_busy;

    localparam integer DDR_DRAIN_COUNT_W =
        (MAX_OUTSTANDING_BURSTS <= 1) ? 1 : $clog2(MAX_OUTSTANDING_BURSTS+1);
    logic streamer_fault_reset_q,ddr_fault_drain_q;
    logic streamer_fault_reset_tail_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic streamer_reset_active_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic streamer_reset_active_rst_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic clear_cancel_busy_q;
    wire streamer_reset_active = streamer_reset_active_q;
    // Reset remains active for a second edge so child VALID/state has already
    // cleared before release. New work cannot enter during this cleanup tail.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            streamer_fault_reset_tail_q <= 1'b0;
            streamer_reset_active_q <= 1'b0;
            streamer_reset_active_rst_q <= 1'b0;
            clear_cancel_busy_q <= 1'b1;
        end else begin
            streamer_fault_reset_tail_q <= streamer_fault_reset_q;
            streamer_reset_active_q <= (clear_fire && (state_q == L_FAULT)) || streamer_fault_reset_q;
            streamer_reset_active_rst_q <= (clear_fire && (state_q == L_FAULT)) || streamer_fault_reset_q;
            clear_cancel_busy_q <= clear_fire || streamer_fault_reset_q;
        end
    end
    logic [DDR_DRAIN_COUNT_W-1:0] physical_bursts_pending_q;
    logic ar_slot_valid_q;
    logic [AXI_ADDR_W-1:0] ar_slot_addr_q;
    logic [7:0] ar_slot_len_q;
    logic [2:0] ar_slot_size_q;
    logic [1:0] ar_slot_burst_q;
    wire [AXI_ADDR_W-1:0] streamer_axi_araddr;
    wire [7:0] streamer_axi_arlen;
    wire [2:0] streamer_axi_arsize;
    wire [1:0] streamer_axi_arburst;
    wire streamer_axi_arvalid,streamer_axi_arready;
    wire streamer_axi_rvalid,streamer_axi_rready;
    // At cancellation, preserve a response already offered to the internal
    // reader. Physical DDR draining is owned by the outer AR/pending ledger.
    logic canceled_rsp_valid_q;
    logic [63:0] canceled_rsp_data_q;
    logic [1:0] canceled_rsp_resp_q;
    logic canceled_rsp_last_q;
    wire [63:0] streamer_axi_rdata;
    wire [1:0] streamer_axi_rresp;
    wire streamer_axi_rlast;
    wire physical_ar_fire=m_axi_arvalid&&m_axi_arready;
    wire physical_burst_retire=m_axi_rvalid&&m_axi_rready&&m_axi_rlast;
    wire streamer_ar_fire=streamer_axi_arvalid&&streamer_axi_arready;
    wire physical_ddr_drained=ddr_fault_drain_q&&
        physical_bursts_pending_q==0&&!ar_slot_valid_q;

    logic streamer_rst_n;
    logic streamer_clear;
    logic streamer_fault;
    logic streamer_local_endpoint_fault;
    logic streamer_reader_fault;
    logic streamer_buffer_fault;
    logic streamer_protocol_fault;
    logic [EXTERNAL_GROUP_W-1:0]
        external_streamer_active_group_count;
    logic [EXTERNAL_GROUP_W-1:0]
        external_streamer_publish_group_count;

    // Result/identity join wiring.
    logic join_identity_req_valid;
    logic join_identity_req_ready;
    logic [POS_W-1:0] join_identity_req_position;
    logic [IDENTITY_TILE_W-1:0] join_identity_req_tile;
    logic join_identity_rsp_valid;
    logic join_identity_rsp_ready;
    logic [POS_W-1:0] join_identity_rsp_position;
    logic [IDENTITY_TILE_W-1:0] join_identity_rsp_tile;
    logic [PE_COUNT*16-1:0] join_identity_rsp_q6;
    logic join_out_valid;
    logic join_out_ready;
    logic router_in_ready;
    logic result_path_enable;
    logic [PE_COUNT*32-1:0] join_out_value_q6;
    logic [PE_COUNT*3-1:0] join_out_spike_q0;
    logic [PE_COUNT-1:0] join_out_pe_mask;
    logic [POS_W-1:0] join_out_position;
    logic [OUTPUT_W-1:0] join_out_output_base;
    logic [OUTPUT_TILE_W-1:0] join_out_output_tile;
    logic [TILE_TAG_W-1:0] join_out_tile_tag;
    logic join_fault;
    logic join_quiescent;

    // Result-store router wiring.
    logic router_descriptor_valid;
    logic router_descriptor_valid_to_router;
    logic router_descriptor_ready;
    logic router_descriptor_ready_raw;
    logic router_descriptor_fire;
    logic router_descriptor_busy;
    logic router_descriptor_done;
    logic router_quiescent;
    logic router_activation_wr_valid;
    logic router_activation_wr_valid_no_clear;
    logic router_activation_wr_ready;
    logic [POS_W-1:0] router_activation_wr_position;
    logic [STORE_TILE_W-1:0] router_activation_wr_tile;
    logic [4:0] router_activation_wr_valid_lanes;
    logic [PE_COUNT*3-1:0] router_activation_wr_spike;
    logic router_identity_wr_valid;
    logic router_identity_wr_ready;
    logic [POS_W-1:0] router_identity_wr_position;
    logic [IDENTITY_TILE_W-1:0] router_identity_wr_tile;
    logic [4:0] router_identity_wr_valid_lanes;
    logic [PE_COUNT*16-1:0] router_identity_wr_q6;
    logic identity_write_idle;
    logic identity_write_commit;
    logic identity_context_publish_event;
    logic [1:0] identity_context_valid_q;
    logic [7:0] identity_context_generation_q [0:1];
    logic requested_context_slot_valid_c;
    logic requested_identity_context_valid_c;
    logic identity_context0_selected_c;
    logic identity_context1_selected_c;
    logic identity0_wr_valid;
    logic identity0_wr_ready;
    logic identity0_wr_idle;
    logic identity0_wr_commit;
    logic identity0_rd_req_valid;
    logic identity0_rd_req_ready;
    logic identity0_rd_rsp_valid;
    logic identity0_rd_rsp_ready;
    logic [POS_W-1:0] identity0_rd_rsp_position;
    logic [IDENTITY_TILE_W-1:0] identity0_rd_rsp_tile;
    logic [PE_COUNT*16-1:0] identity0_rd_rsp_q6;
    logic identity1_wr_valid;
    logic identity1_wr_ready;
    logic identity1_wr_idle;
    logic identity1_wr_commit;
    logic identity1_rd_req_valid;
    logic identity1_rd_req_ready;
    logic identity1_rd_rsp_valid;
    logic identity1_rd_rsp_ready;
    logic [POS_W-1:0] identity1_rd_rsp_position;
    logic [IDENTITY_TILE_W-1:0] identity1_rd_rsp_tile;
    logic [PE_COUNT*16-1:0] identity1_rd_rsp_q6;
    logic p3_program_captured_c;
    logic p3_program_captured_q;
    logic router_fault;
    logic router_activation_write_drained;
    logic shell_start_fire;

`ifdef V5_SIM_RANDOM_STALLS
    // Verification-only atomic gate between join and router.  Both valid and
    // ready are masked, so neither endpoint can observe a unilateral transfer.
    logic [15:0] result_stall_lfsr_q;
    logic result_stall_injected_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            result_stall_lfsr_q <= 16'h1ace;
            result_stall_injected_q <= 1'b0;
        end else begin
            result_stall_lfsr_q <= {
                result_stall_lfsr_q[14:0],
                result_stall_lfsr_q[15] ^ result_stall_lfsr_q[13] ^
                result_stall_lfsr_q[12] ^ result_stall_lfsr_q[10]
            };
            if (start_fire)
                result_stall_injected_q <= 1'b0;
            else if (join_out_valid && !result_stall_injected_q)
                result_stall_injected_q <= 1'b1;
        end
    end
    assign result_path_enable = result_stall_injected_q &&
        (result_stall_lfsr_q[0] || result_stall_lfsr_q[3]);
`else
    assign result_path_enable = 1'b1;
`endif

    // Unused submodule accounting is intentionally kept local.  This wrapper
    // reports event counters that remain monotonic over every tile in a layer.
    logic [63:0] unused64 [0:49];

    integer expected_groups_comb;
    // 2026-09-17: every kernel element count is nonnegative (at most
    // 12*65535 for the 16-bit channel descriptor). Preserve this fact through
    // ceil-division so synthesis need not build signed rounding correction.
    integer unsigned kernel_elements_comb;
    // 2026-09-16: geometry validation only. The deployed H/W signals
    // specialize to a few small dimensions, but auto mapping retained an
    // unpipelined DSP multiplier followed by a long cross-device comparison.
    // Let LUT logic simplify that product; preserve all 16-bit validation
    // inputs and the exact 32-bit expression, with no extra command cycles.
    (* use_dsp = "no" *) integer output_positions_comb;
    integer output_base_comb;
    integer output_limit_comb;

    function automatic [OUTPUT_W-1:0] tile_to_output_base(
        input logic [OUTPUT_TILE_W-1:0] tile
    );
        logic [OUTPUT_W-1:0] extended_tile;
        begin
            extended_tile = OUTPUT_W'(tile);
            tile_to_output_base = (extended_tile << 4) +
                                  (extended_tile << 3);
        end
    endfunction

    function automatic [PE_COUNT-1:0] mask_for_remaining(
        input logic [OUTPUT_W-1:0] remaining
    );
        begin
            if (remaining >= OUTPUT_W'(24))
                mask_for_remaining = 24'hff_ffff;
            else if (remaining == OUTPUT_W'(16))
                mask_for_remaining = 24'h00_ffff;
            else
                mask_for_remaining = 24'h00_00ff;
        end
    endfunction

    function automatic [OUTPUT_COUNT_W-1:0] count_for_remaining(
        input logic [OUTPUT_W-1:0] remaining
    );
        begin
            if (remaining >= OUTPUT_W'(24))
                count_for_remaining = OUTPUT_COUNT_W'(24);
            else
                count_for_remaining = OUTPUT_COUNT_W'(remaining);
        end
    endfunction

    localparam integer OUT_DIM_W = (MAX_POSITIONS < 256) ? 8 : 16;

    always_comb begin
        kernel_elements_comb = 0;
        expected_groups_comb = 0;
        output_positions_comb = integer'(out_h_q[OUT_DIM_W-1:0]) *
                                integer'(out_w_q[OUT_DIM_W-1:0]);
        output_base_comb = integer'(output_tile_base_q) * PE_COUNT;
        output_limit_comb = output_base_comb +
                            integer'(output_channels_q);
        if (depthwise_q) begin
            // Each supported DW kernel has a compile-time group count. Keep
            // these divisions independent of the shared dense-kernel mux so
            // synthesis does not feed a variable dense reduction into /9.
            if (kernel_size_q == 2'd3) begin
                kernel_elements_comb = 9;
                expected_groups_comb = (9 + TF_DW_TAPS_PER_PE - 1) / TF_DW_TAPS_PER_PE;
            end else if (kernel_size_q == 2'd2) begin
                kernel_elements_comb = 49;
                expected_groups_comb = (49 + TF_DW_TAPS_PER_PE - 1) / TF_DW_TAPS_PER_PE;
            end
        end else begin
            logic [19:0] dense_elems_u;
            dense_elems_u = 20'd0;
            if (linear_mode_q || (kernel_size_q == 2'd1))
                dense_elems_u = {4'd0, in_channels_q};
            else if (kernel_size_q == 2'd3)
                dense_elems_u = winograd_f23_q ?
                    (({4'd0, in_channels_q} << 3) + ({4'd0, in_channels_q} << 2)) :
                    (({4'd0, in_channels_q} << 3) + {4'd0, in_channels_q});
            kernel_elements_comb = integer'(dense_elems_u);
            if (LANES == 32)
                expected_groups_comb = integer'((dense_elems_u + 20'd31) >> 5);
            else
                expected_groups_comb =
                    (kernel_elements_comb + LANES - 1) / LANES;
        end
        descriptor_ok_comb =
            (position_count_q != 0) &&
            (position_count_q <= MAX_POSITIONS) &&
            (output_positions_comb == integer'(position_count_q)) &&
            (in_h_q != 0) && (in_w_q != 0) &&
            (out_h_q != 0) && (out_w_q != 0) &&
            (out_h_q <= 16'(MAX_POSITIONS)) &&
            (out_w_q <= 16'(MAX_POSITIONS)) &&
            (in_channels_q != 0) &&
            (in_channels_q <= MAX_CHANNELS) &&
            (group_count_q != 0) &&
            (group_count_q <= MAX_GROUPS) &&
            (integer'(group_count_q) == expected_groups_comb) &&
            (kernel_elements_comb > 0) &&
            !(linear_mode_q && depthwise_q) &&
            !((TF_DW_TAPS_PER_PE == 9) && depthwise_q && (kernel_size_q != 3)) &&
            (output_channels_q != 0) &&
            (output_channels_q[2:0] == 3'b000) &&
            (output_limit_comb <= MAX_OUTPUTS) &&
            ((output_shift_q == 6'd0) ||
             (output_shift_q == 6'd2)) &&
            (weight_payload_base_q[2:0] == 3'b000) &&
            (bias_payload_base_q[2:0] == 3'b000) &&
            ((bias_base_row_q[0] ^ output_base_comb[0]) == 1'b0) &&
            !(external_route_q && save_identity_q) &&
            ((resident_consumer_count_q == 2'd1) ||
             (external_route_q && external_activation_source_q &&
              !residual_add_q && !save_identity_q)) &&
            (!(residual_add_q || save_identity_q) ||
             (output_limit_comb <= IDENTITY_TILES * PE_COUNT));
    end

    assign requested_resident_consumer_count_c =
        (ENABLE_PAIRED_RESIDENT_CONSUMER_REPLAY != 0) ? 2'd2 :
        ((ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT != 0) ?
             layer_resident_consumer_count : 2'd1);
    // A plain logical equality would propagate X into layer_start_ready.
    // Exact case matching keeps an unknown/illegal software mode fail-closed.
    always_comb begin
        requested_resident_consumer_count_valid_c = 1'b0;
        case (requested_resident_consumer_count_c)
            2'd1, 2'd2:
                requested_resident_consumer_count_valid_c = 1'b1;
            default:
                requested_resident_consumer_count_valid_c = 1'b0;
        endcase
    end

    // Exact case decoding keeps an unknown software context fail-closed and
    // also guarantees that no identity transaction can reach both banks.
    always_comb begin
        requested_context_slot_valid_c = 1'b0;
        requested_identity_context_valid_c = 1'b0;
        case (layer_context_slot)
            1'b0: begin
                requested_context_slot_valid_c = 1'b1;
                requested_identity_context_valid_c =
                    identity_context_valid_q[0] &&
                    (identity_context_generation_q[0] ===
                     layer_generation);
            end
            1'b1: begin
                requested_context_slot_valid_c = 1'b1;
                requested_identity_context_valid_c =
                    identity_context_valid_q[1] &&
                    (identity_context_generation_q[1] ===
                     layer_generation);
            end
            default: begin
                requested_context_slot_valid_c = 1'b0;
                requested_identity_context_valid_c = 1'b0;
            end
        endcase
    end

    always_comb begin
        identity_context0_selected_c = 1'b0;
        identity_context1_selected_c = 1'b0;
        case (context_slot_q)
            1'b0: identity_context0_selected_c = 1'b1;
            1'b1: identity_context1_selected_c = 1'b1;
            default: begin
                identity_context0_selected_c = 1'b0;
                identity_context1_selected_c = 1'b0;
            end
        endcase
    end

    // P3 recognition is pre-registered alongside program_index_q on start_fire.
    assign p3_program_captured_c = p3_program_captured_q;

    // A new private route is accepted only at the existing layer boundary,
    // after the previous streamer/shell/results have completely drained.
    // Keep the route through layer-idle gaps; a later shared command recalls
    // the Conv loan before it can use the shared staging endpoint.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) private_mode_q <= 1'b0;
        else if (start_fire) private_mode_q <=
            (STATIC_SHARED_ARRAY != 0) ? 1'b1 :
            ((ENABLE_TF_PRIVATE_LINEAR != 0) && (USE_EXTERNAL_COMPUTE != 0) &&
            layer_linear_mode && !layer_depthwise &&
            !layer_external_activation_source &&
            ((layer_position_count==196) ||
             (((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3)) && (layer_position_count==1))) &&
            (layer_group_count>=1) && (layer_group_count<=24) &&
            (layer_resident_consumer_count==1));
    end
    wire [383:0] private_parallel_spikes;
    // Certified boundary clear is captured beside the private endpoint.
    // Its cancellation tail lasts one clock, matching provider_clear_q.
    // Local masking below blocks stale payload/fault/done during that tail;
    // no command or repeated clear can be accepted until it has completed.
    (* keep="true",shreg_extract="no",max_fanout=32 *) logic private_clear_q;
    always_ff @(posedge clk) begin
        if (!rst_n) private_clear_q <= 1'b1;
        else private_clear_q <= clear_fire;
    end
    // Cancellation owns both routes until endpoint/transport cleanup commits.
    wire external_route_admitted = !private_mode_q && !clear_cancel_busy_q &&
        !ddr_fault_drain_q;
    assign private_linear_active = private_mode_q;
    assign external_compute_stage_begin_valid = external_route_admitted && endpoint_stage_begin_valid;
    assign endpoint_stage_begin_ready = private_mode_q ? private_stage_begin_ready : external_compute_stage_begin_ready;
    assign external_compute_stage_begin_group_count = endpoint_stage_begin_group_count;
    assign external_compute_stage_begin_output_count = endpoint_stage_begin_output_count;
    assign external_compute_stage_begin_tile_tag = endpoint_stage_begin_tile_tag;
    assign external_compute_stage_weight_valid = external_route_admitted && endpoint_stage_weight_valid;
    assign endpoint_stage_weight_ready = private_mode_q ? private_stage_weight_ready : external_compute_stage_weight_ready;
    assign external_compute_stage_weight_data = endpoint_stage_weight_data;
    assign external_compute_stage_weight_last = endpoint_stage_weight_last;
    assign external_compute_stage_bias_valid = external_route_admitted && endpoint_stage_bias_valid;
    assign endpoint_stage_bias_ready = private_mode_q ? private_stage_bias_ready : external_compute_stage_bias_ready;
    assign external_compute_stage_bias_data = endpoint_stage_bias_data;
    assign external_compute_stage_bias_last = endpoint_stage_bias_last;
    assign endpoint_stage_done = private_mode_q ? private_stage_done : external_compute_stage_done;
    assign endpoint_stage_active = private_mode_q ? private_stage_active : external_compute_stage_active;
    assign endpoint_staged_ready = private_mode_q ? private_staged_ready : external_compute_staged_ready;
    assign external_compute_activate_valid = external_route_admitted && endpoint_activate_valid;
    assign endpoint_activate_ready = private_mode_q ? private_activate_ready : external_compute_activate_ready;
    assign endpoint_copy_active = private_mode_q ? private_copy_active : external_compute_copy_active;
    assign endpoint_copy_done = private_mode_q ? private_copy_done : external_compute_copy_done;
    assign external_compute_start_valid = external_route_admitted && endpoint_start_valid;
    assign endpoint_start_ready = private_mode_q ? private_start_ready : external_compute_start_ready;
    assign external_compute_cfg_position_count = endpoint_cfg_position_count;
    assign external_compute_cfg_group_count = endpoint_cfg_group_count;
    assign external_compute_cfg_depthwise = endpoint_cfg_depthwise;
    assign external_compute_cfg_dual_position = endpoint_cfg_dual_position;
    assign external_compute_cfg_winograd_f23 = endpoint_cfg_winograd_f23;
    assign external_compute_cfg_output_base = endpoint_cfg_output_base;
    assign external_compute_cfg_tile_tag = endpoint_cfg_tile_tag;
    assign external_compute_group_mask_valid = external_route_admitted && endpoint_group_mask_valid;
    assign endpoint_group_mask_ready = private_mode_q ? private_group_mask_ready : external_compute_group_mask_ready;
    assign external_compute_group_mask_position = endpoint_group_mask_position;
    assign external_compute_group_mask_bits = endpoint_group_mask_bits;
    assign endpoint_busy = private_mode_q ? (private_busy || private_clear_q) : external_compute_busy;
    assign endpoint_done = private_mode_q ? (private_done && !private_clear_q) : external_compute_done;
    assign endpoint_fault = external_compute_fault || (private_fault && !private_clear_q);
    assign endpoint_activation_req_valid = private_mode_q ? private_activation_req_valid : external_compute_activation_req_valid;
    assign external_compute_activation_req_ready = external_route_admitted && endpoint_activation_req_ready;
    assign endpoint_activation_req_position = private_mode_q ? private_activation_req_position : external_compute_activation_req_position;
    assign endpoint_activation_req_group = private_mode_q ? private_activation_req_group : external_compute_activation_req_group;
    assign external_compute_activation_rsp_valid = external_route_admitted && endpoint_activation_rsp_valid;
    assign endpoint_activation_rsp_ready = private_mode_q ? private_activation_rsp_ready : external_compute_activation_rsp_ready;
    assign external_compute_activation_rsp_position = endpoint_activation_rsp_position;
    assign external_compute_activation_rsp_group = endpoint_activation_rsp_group;
    assign external_compute_activation_rsp_spike = endpoint_activation_rsp_spike;
    assign external_compute_activation_rsp_winograd_spike = endpoint_activation_rsp_winograd_spike;
    assign external_compute_activation_rsp_winograd_component = endpoint_activation_rsp_winograd_component;
    assign external_compute_activation_rsp_lane_valid = endpoint_activation_rsp_lane_valid;
    assign external_compute_activation_rsp_dw_spike = endpoint_activation_rsp_dw_spike;
    assign external_compute_activation_rsp_pe_lane_valid = endpoint_activation_rsp_pe_lane_valid;
    assign endpoint_result_valid = private_mode_q ? (private_result_valid && !private_clear_q) : external_compute_result_valid;
    assign external_compute_result_ready = external_route_admitted && endpoint_result_ready;
    assign endpoint_result_position = private_mode_q ? private_result_position : external_compute_result_position;
    assign endpoint_result_output_base = private_mode_q ? private_result_output_base : external_compute_result_output_base;
    assign endpoint_result_tile_tag = private_mode_q ? private_result_tile_tag : external_compute_result_tile_tag;
    assign endpoint_result_pe_mask = private_mode_q ? private_result_pe_mask : external_compute_result_pe_mask;
    assign endpoint_result_acc = private_mode_q ? private_result_acc : external_compute_result_acc;
    logic tf_priv_clear_busy;
    generate if (ENABLE_TF_PRIVATE_LINEAR != 0 && USE_EXTERNAL_COMPUTE != 0) begin : g_private_linear
        logic private_stage_begin_ready_raw;
        (* DONT_TOUCH = "TRUE" *) logic tf_priv_clk_en_q = 1'b1;
        (* shreg_extract = "no", max_fanout = 16 *)
        logic [5:0] tf_priv_awake_pipe_q = 6'h3F;
        logic [3:0] tf_priv_drain_q = 4'hF;
        logic tf_priv_pending_clear_q = 1'b0;
        (* keep = "true", shreg_extract = "no", equivalent_register_removal = "no" *)
        logic tf_priv_pending_clear_ctrl_q = 1'b0;
        wire tf_priv_awake = tf_priv_clk_en_q && tf_priv_awake_pipe_q[5];
        assign tf_priv_clear_busy = tf_priv_pending_clear_ctrl_q;
        wire tf_priv_active_c = !rst_n || clear || clear_fire || private_clear_q ||
            tf_priv_pending_clear_q || start_fire ||
            (private_mode_q && (layer_busy || endpoint_stage_begin_valid || endpoint_stage_weight_valid ||
                                endpoint_stage_bias_valid || endpoint_activate_valid ||
                                endpoint_activate_unowned_valid || endpoint_start_valid ||
                                endpoint_group_mask_valid || private_stage_active ||
                                private_copy_active || private_busy || private_done ||
                                private_result_valid || private_fault));
        always_ff @(posedge clk) begin
            if (!rst_n) begin
                tf_priv_drain_q              <= 4'hF;
                tf_priv_clk_en_q             <= 1'b1;
                tf_priv_awake_pipe_q         <= 6'h3F;
                tf_priv_pending_clear_q      <= 1'b0;
                tf_priv_pending_clear_ctrl_q <= 1'b0;
            end else begin
                if (tf_priv_active_c) begin
                    tf_priv_drain_q  <= 4'd12;
                    tf_priv_clk_en_q <= 1'b1;
                end else if (tf_priv_drain_q != 4'd0) begin
                    tf_priv_drain_q  <= tf_priv_drain_q - 4'd1;
                    tf_priv_clk_en_q <= 1'b1;
                end else begin
                    tf_priv_clk_en_q <= 1'b0;
                end
                if (!tf_priv_clk_en_q || (!tf_priv_active_c && tf_priv_drain_q == 4'd0))
                    tf_priv_awake_pipe_q <= 6'b000000;
                else
                    tf_priv_awake_pipe_q <= {tf_priv_awake_pipe_q[4:0], 1'b1};
                if (private_clear_q && !tf_priv_awake) begin
                    tf_priv_pending_clear_q      <= 1'b1;
                    tf_priv_pending_clear_ctrl_q <= 1'b1;
                end else if (tf_priv_awake) begin
                    tf_priv_pending_clear_q      <= 1'b0;
                    tf_priv_pending_clear_ctrl_q <= 1'b0;
                end
            end
        end
        wire tf_priv_clear_to_ep = (private_clear_q || tf_priv_pending_clear_q) && tf_priv_awake;
        wire tf_priv_clk;
`ifdef SYNTHESIS
        (* keep = "true", equivalent_register_removal = "no" *)
        logic tf_priv_clk_en_neg_q = 1'b1;
        always_ff @(negedge clk) tf_priv_clk_en_neg_q <= tf_priv_clk_en_q;
        (* DONT_TOUCH = "TRUE" *)
        BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_tf_priv (
            .I(clk),
            .CE(tf_priv_clk_en_neg_q),
            .O(tf_priv_clk)
        );
`else
        assign tf_priv_clk = clk;
        always_ff @(posedge clk) if (rst_n && !tf_priv_awake) begin
            if (tf_priv_clear_to_ep || private_stage_active || private_copy_active ||
                private_busy || private_done || private_result_valid ||
                (private_mode_q && endpoint_stage_begin_valid && private_stage_begin_ready))
                $fatal(1, "TF_PRIV_BUFGCE_SLEEP_VIOLATION");
        end
`endif
        assign private_stage_begin_ready = private_stage_begin_ready_raw && tf_priv_awake && !tf_priv_pending_clear_q;
        wire [OUTPUT_TILE_W-1:0] stage_tile_idx_c =
            OUTPUT_TILE_W'((endpoint_stage_begin_tile_tag - tile_tag_base_q)) + output_tile_base_q;
        v8_tf_private_linear_endpoint #(
            .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
            .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
            .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
            .SPATIAL_LANES(PRIVATE_SPATIAL_LANES),
            .POS_W(POS_W), .POSITION_COUNT_W(POSITION_COUNT_W),
            .GROUP_W(EXTERNAL_GROUP_W), .OUTPUT_W(OUTPUT_W),
            .TILE_TAG_W(TILE_TAG_W), .ACC_W(BW_ACC)
        ) u_endpoint (
                    .att_share_valid(att_share_valid),.att_share_a(att_share_a),
        .att_share_b(att_share_b),.att_share_p(att_share_p),
.power_root_clk(clk), .clk(tf_priv_clk), .rst_n(rst_n), .clear(tf_priv_clear_to_ep),
            .stage_begin_valid(private_mode_q && endpoint_stage_begin_valid && tf_priv_awake && !tf_priv_pending_clear_q),
            .stage_begin_ready(private_stage_begin_ready_raw),
            .stage_begin_group_count(endpoint_stage_begin_group_count),
            .stage_begin_output_count(endpoint_stage_begin_output_count),
            .stage_begin_tile_tag(endpoint_stage_begin_tile_tag),
            .stage_begin_depthwise(depthwise_q),
            .stage_begin_output_base(tile_to_output_base(stage_tile_idx_c)),
            .stage_weight_valid(private_mode_q && endpoint_stage_weight_valid),
            .stage_weight_ready(private_stage_weight_ready),
            .stage_weight_data(endpoint_stage_weight_data),
            .stage_weight_last(endpoint_stage_weight_last),
            .stage_bias_valid(private_mode_q && endpoint_stage_bias_valid),
            .stage_bias_ready(private_stage_bias_ready),
            .stage_bias_data(endpoint_stage_bias_data),
            .stage_bias_last(endpoint_stage_bias_last),
            .stage_done(private_stage_done),
            .stage_active(private_stage_active),
            .staged_ready(private_staged_ready),
            .activate_valid(private_mode_q && endpoint_activate_valid),
            .use_unowned_activate_block(1'b1),
            .activate_block_start(private_mode_q && endpoint_activate_unowned_valid),
            .activate_ready(private_activate_ready),
            .copy_active(private_copy_active),
            .copy_done(private_copy_done),
            .start_valid(private_mode_q && endpoint_start_valid),
            .start_ready(private_start_ready),
            .cfg_position_count(endpoint_cfg_position_count),
            .cfg_group_count(endpoint_cfg_group_count),
            .cfg_output_base(endpoint_cfg_output_base),
            .cfg_tile_tag(endpoint_cfg_tile_tag),
            .cfg_depthwise(endpoint_cfg_depthwise),
            .cfg_use_group_mask((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
                !endpoint_cfg_depthwise &&
                !((STATIC_SHARED_ARRAY != 0) && external_activation_source_q) &&
                (endpoint_cfg_group_count>=MIN_PRIVATE_EVENT_SUPPORT_GROUPS) &&
                (endpoint_cfg_group_count<=MAX_EVENT_SUPPORT_GROUPS)),
            .group_mask_valid(private_mode_q && endpoint_group_mask_valid),
            .group_mask_ready(private_group_mask_ready),
            .group_mask_position(endpoint_group_mask_position),
            .group_mask_bits(endpoint_group_mask_bits[23:0]),
            .busy(private_busy),
            .done(private_done),
            .fault(private_fault),
            .activation_req_valid(private_activation_req_valid),
            .activation_req_ready(private_mode_q && ((((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4)) ? shell_private_req_ready : endpoint_activation_req_ready)),
            .activation_req_position(private_activation_req_position),
            .activation_req_group(private_activation_req_group),
            .activation_rsp_valid(private_mode_q && endpoint_activation_rsp_valid),
            .activation_rsp_ready(private_activation_rsp_ready),
            .activation_rsp_position(endpoint_activation_rsp_position),
            .activation_rsp_group(endpoint_activation_rsp_group),
            .activation_rsp_parallel_spike(private_parallel_spikes),
            .activation_rsp_spike(endpoint_activation_rsp_spike),
            .activation_rsp_lane_valid(endpoint_activation_rsp_lane_valid),
            .result_valid(private_result_valid),
            .result_ready(private_mode_q && endpoint_result_ready),
            .result_position(private_result_position),
            .result_output_base(private_result_output_base),
            .result_tile_tag(private_result_tile_tag),
            .result_pe_mask(private_result_pe_mask),
            .result_acc(private_result_acc)
        );
    end else begin : g_no_private_linear
        assign tf_priv_clear_busy = 1'b0;
        assign private_group_mask_ready = 1'b0;
        assign private_stage_begin_ready = '0;
        assign private_stage_weight_ready = '0;
        assign private_stage_bias_ready = '0;
        assign private_stage_done = '0;
        assign private_stage_active = '0;
        assign private_staged_ready = '0;
        assign private_activate_ready = '0;
        assign private_copy_active = '0;
        assign private_copy_done = '0;
        assign private_start_ready = '0;
        assign private_busy = '0;
        assign private_done = '0;
        assign private_fault = '0;
        assign private_activation_req_valid = '0;
        assign private_activation_req_position = '0;
        assign private_activation_req_group = '0;
        assign private_activation_rsp_ready = '0;
        assign private_result_valid = '0;
        assign private_result_position = '0;
        assign private_result_output_base = '0;
        assign private_result_tile_tag = '0;
        assign private_result_pe_mask = '0;
        assign private_result_acc = '0;
    end endgenerate


    always_comb begin
        unique case (state_q)
            L_IDLE:         layer_state = 4'd0;
            L_DESC_CHECK:   layer_state = 4'd1;
            L_DESC_DECIDE:  layer_state = 4'd2;
            L_ADDRESS_SEED: layer_state = 4'd3;
            L_WAIT_TILE:    layer_state = 4'd4;
            L_ROUTER_DESC:  layer_state = 4'd5;
            L_SHELL_START:  layer_state = 4'd6;
            L_COMPUTE:      layer_state = 4'd7;
            L_DRAIN:        layer_state = 4'd8;
            L_RELEASE:      layer_state = 4'd9;
            L_EPOCH_SWAP:   layer_state = 4'd10;
            default:        layer_state = 4'd15;
        endcase
    end
    assign layer_busy = (state_q != L_IDLE) && (state_q != L_FAULT);
    assign child_fault_any = (private_fault && !private_clear_q) || shell_fault || (streamer_fault && !streamer_reset_active) ||
                             join_fault || router_fault;
    assign layer_fault = fault_q || child_fault_event_q;
    assign local_child_fault_any = (private_fault && !private_clear_q) || shell_local_endpoint_fault ||
        (streamer_local_endpoint_fault && !streamer_reset_active) || join_fault || router_fault;
    assign local_endpoint_fault = endpoint_fault_q ||
        local_child_fault_event_q || local_child_fault_any;
    assign legacy_demand_ddr_requests = 64'd0;
    assign compute_quiescent = private_mode_q || (!shell_busy &&
                               !streamer_busy && join_quiescent &&
                               router_quiescent);

    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", extract_enable = "no" *)
    logic state_is_idle_or_fault_q;

    assign shell_clear_state_safe = state_is_idle_or_fault_q;
    assign shell_clear_admit_c = shell_clear_ready && !tf_priv_clear_busy &&
        (((state_q == L_IDLE) && !shell_busy && !streamer_busy &&
          !router_descriptor_busy) ||
         // A multi-tile descriptor can leave queued/staged streamer work when
         // its current AXI refill faults.  L_FAULT clear deliberately resets
         // the complete streamer below, so waiting for streamer_busy to drop
         // here would deadlock the recovery handshake.
         ((state_q == L_FAULT) && physical_ddr_drained));
    assign clear_ready = rst_n && !clear_cancel_busy_q && !tf_priv_clear_busy &&
                         shell_clear_state_safe && shell_clear_admit_q;
    assign clear_fire = clear && clear_ready;

    // Clear admission is locally certified one cycle before it fans out to
    // the shell, result join and router memories.  Start and steady compute
    // quiescence continue to observe the live shell signals.
    always_ff @(posedge clk) begin
        if (!rst_n)
            shell_clear_admit_q <= 1'b0;
        else if (clear_fire)
            shell_clear_admit_q <= 1'b0;
        else
            shell_clear_admit_q <= shell_clear_admit_c;
    end

    // Own every externally offered AR descriptor in a registered slot. A
    // fail-stop reader may cancel its private request, but cannot retract an
    // offer already visible to the PS. The slot retires before fault clear.
    assign streamer_axi_arready=rst_n&&!ddr_fault_drain_q&&
        !streamer_reset_active&&!ar_slot_valid_q;
    assign m_axi_arvalid=rst_n&&ar_slot_valid_q;
    assign m_axi_araddr=ar_slot_addr_q;
    assign m_axi_arlen=ar_slot_len_q;
    assign m_axi_arsize=ar_slot_size_q;
    assign m_axi_arburst=ar_slot_burst_q;
    // Discard only canceled physical responses. Internal reader accounting
    // is reset after every external burst has retired, never in mid-burst.
    // A held internal VALID may not disappear when the outer layer takes
    // over physical draining. Keep its payload until acceptance or the
    // existing post-drain internal reset; no new canceled beat is offered.
    assign streamer_axi_rvalid=ddr_fault_drain_q ? canceled_rsp_valid_q : m_axi_rvalid;
    assign streamer_axi_rdata=ddr_fault_drain_q ? canceled_rsp_data_q : m_axi_rdata;
    assign streamer_axi_rresp=ddr_fault_drain_q ? canceled_rsp_resp_q : m_axi_rresp;
    assign streamer_axi_rlast=ddr_fault_drain_q ? canceled_rsp_last_q : m_axi_rlast;
    always_ff @(posedge clk) begin
        if (!rst_n || streamer_reset_active)
            canceled_rsp_valid_q <= 1'b0;
        else if ((state_q == L_FAULT) && !ddr_fault_drain_q) begin
            canceled_rsp_valid_q <= m_axi_rvalid && !streamer_axi_rready;
        end else if (ddr_fault_drain_q && canceled_rsp_valid_q && streamer_axi_rready)
            canceled_rsp_valid_q <= 1'b0;
    end
    // Payload has no reset fanout and is observed only under owned VALID.
    always_ff @(posedge clk) begin
        if ((state_q == L_FAULT) && !ddr_fault_drain_q) begin
            canceled_rsp_data_q <= m_axi_rdata;
            canceled_rsp_resp_q <= m_axi_rresp;
            canceled_rsp_last_q <= m_axi_rlast;
        end
    end
    assign m_axi_rready=rst_n&&(ddr_fault_drain_q?
        (physical_bursts_pending_q!=0||physical_ar_fire):streamer_axi_rready);
    assign streamer_rst_n=rst_n&&!streamer_reset_active_rst_q;
    assign streamer_clear=clear_fire&&(state_q!=L_FAULT);
    always_ff @(posedge clk)begin
        if(!rst_n)begin
            ar_slot_valid_q<=0;physical_bursts_pending_q<=0;
            ddr_fault_drain_q<=0;streamer_fault_reset_q<=0;
        end else begin
            streamer_fault_reset_q<=clear_fire&&(state_q==L_FAULT);
            if(state_q==L_FAULT)ddr_fault_drain_q<=1;
            else if(streamer_fault_reset_q)ddr_fault_drain_q<=0;
            if(physical_ar_fire)ar_slot_valid_q<=0;
            if(streamer_ar_fire)begin
                ar_slot_valid_q<=1;ar_slot_addr_q<=streamer_axi_araddr;
                ar_slot_len_q<=streamer_axi_arlen;ar_slot_size_q<=streamer_axi_arsize;
                ar_slot_burst_q<=streamer_axi_arburst;
            end
            case({physical_ar_fire,physical_burst_retire})
                2'b10:physical_bursts_pending_q<=physical_bursts_pending_q+1'b1;
                2'b01:physical_bursts_pending_q<=physical_bursts_pending_q-1'b1;
                default:;
            endcase
        end
    end
`ifdef V5_SIM_ASSERTS
    assert property(@(posedge clk)disable iff(!rst_n)
        m_axi_arvalid&&!m_axi_arready |=> m_axi_arvalid&&
        $stable({m_axi_araddr,m_axi_arlen,m_axi_arsize,m_axi_arburst}))
        else $fatal(1,"TF_DDR_CANCEL_RETRACTED_AR");
    always_ff @(posedge clk)if(rst_n)begin
        if(physical_burst_retire&&physical_bursts_pending_q==0&&!physical_ar_fire)
            $fatal(1,"TF_DDR_RESPONSE_WITHOUT_OWNED_BURST");
        if(physical_ar_fire&&!physical_burst_retire&&
           physical_bursts_pending_q==DDR_DRAIN_COUNT_W'(MAX_OUTSTANDING_BURSTS))
            $fatal(1,"TF_DDR_OUTSTANDING_OVERFLOW");
        if(clear_fire&&state_q==L_FAULT&&!physical_ddr_drained)
            $fatal(1,"TF_DDR_CLEAR_BEFORE_DRAIN");
        if(streamer_fault_reset_q&&!physical_ddr_drained)
            $fatal(1,"TF_DDR_RESET_BEFORE_DRAIN");
        if(!shell_busy && !shell_clear_ready)
            $fatal(1,"TF_SHELL_IDLE_NOT_CLEAR_READY");
    end
`endif
    assign layer_start_ready = local_active_ok && !layer_fault && !clear_cancel_busy_q &&
        !tf_priv_clear_busy && !ddr_fault_drain_q &&
        requested_resident_consumer_count_valid_c &&
        requested_context_slot_valid_c &&
        (!layer_residual_add || requested_identity_context_valid_c) &&
        (state_q == L_IDLE) && !preload_activation_swap_valid &&
        !preload_swap_pending_q &&
        !preload_swap_inflight_q &&
        (layer_external_activation_source ?
             (external_activation_source_ready &&
              external_activation_cfg_ready) : activation_active_valid) &&
        !shell_busy && !streamer_busy &&
        join_quiescent && router_quiescent;
    assign start_fire = layer_start_valid && layer_start_ready;

    assign address_product_next = address_product_q +
        (address_multiplier_q[0] ? address_multiplicand_q : 24'd0);
    assign address_seed_multiplicand =
        (24'(group_count_q) << 4) + (24'(group_count_q) << 3);
    assign weight_tile_stride_q =
        (64'(group_count_q) << 10) - (64'(group_count_q) << 6);

    assign descriptor_output_count =
        count_for_remaining(descriptor_remaining_q);
    assign streamer_descriptor_valid = descriptor_pending_q &&
        !layer_fault;
    assign descriptor_fire = streamer_descriptor_valid &&
                             streamer_descriptor_ready;

    assign compute_expected_mask = mask_for_remaining(compute_remaining_q);
    assign compute_last_tile = compute_remaining_q <= OUTPUT_W'(24);
    assign active_output_tile = compute_tile_q;
    assign active_output_base = tile_to_output_base(compute_tile_q);
    assign active_tile_tag = compute_tag_q;
    assign active_weight_addr = compute_weight_addr_q;
    assign active_bias_addr = compute_bias_addr_q;
    assign active_resident_consumer = active_resident_consumer_q;
    assign resident_consumers_remaining = resident_consumers_remaining_q;
    // Every paired descriptor starts with consumer zero.  Do not expose the
    // previous descriptor's final active_consumer while back in L_IDLE.
    assign external_activation_cfg_context_slot = (state_q == L_IDLE) ?
        ((requested_resident_consumer_count_c > 2'd1) ?
             1'b0 : layer_context_slot) :
        ((resident_consumer_count_q > 2'd1) ?
             active_resident_consumer_q : context_slot_q);
    assign external_batch_valid = external_route_q && join_out_valid;
    assign external_batch_position = join_out_position;
    assign external_batch_output_base = join_out_output_base;
    assign external_batch_tile_tag = join_out_tile_tag;
    // This sideband is the effective context slot for both matched serial and
    // paired executions.  In paired mode it preserves the original P328/P330
    // consumer meaning; in serial mode it prevents a destination from
    // reconstructing context from testbench time or layer-start order.
    assign external_batch_resident_consumer =
        (resident_consumer_count_q > 2'd1) ?
            active_resident_consumer_q : context_slot_q;
    assign external_batch_pe_mask = join_out_pe_mask;
    assign external_batch_value_q6 = join_out_value_q6;
    assign external_batch_spike_q0 = join_out_spike_q0;

    // Both certificates are stronger than a bare valid: tag, physical PE tail
    // mask and group geometry must all match the current compute cursor.  The
    // publication form is legal only under G3 and only on the cycle where the
    // physical bank commits but registered ownership has not yet propagated.
    assign tile_active_cert = streamer_active_valid &&
        (streamer_active_tile_tag == compute_tag_q) &&
        (streamer_active_pe_mask == compute_expected_mask) &&
        (streamer_active_group_count == group_count_q);
    assign tile_publish_cert = streamer_publish_valid &&
        (streamer_publish_tile_tag == compute_tag_q) &&
        (streamer_publish_pe_mask == compute_expected_mask) &&
        (streamer_publish_group_count == group_count_q);
    assign tile_resident_cert = tile_active_cert ||
        ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
         tile_publish_cert);
    assign tile_visible_valid = streamer_active_valid ||
        ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
         streamer_publish_valid);
    assign g3_wait_tile_colaunch =
        (ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
        (state_q == L_WAIT_TILE) && tile_resident_cert && !layer_fault;

    assign router_descriptor_valid = !external_route_q && !layer_fault &&
        ((state_q == L_ROUTER_DESC) || g3_wait_tile_colaunch);
`ifdef V5_SIM_ASSERTS
    assign router_descriptor_valid_to_router = router_descriptor_valid &&
                                                !sim_router_descriptor_ready_block;
    assign router_descriptor_ready = router_descriptor_ready_raw &&
                                     !sim_router_descriptor_ready_block;
`else
    assign router_descriptor_valid_to_router = router_descriptor_valid;
    assign router_descriptor_ready = router_descriptor_ready_raw;
`endif
    assign router_descriptor_fire = router_descriptor_valid &&
                                    router_descriptor_ready;
    // Internal results may start only in the same cycle as their router
    // descriptor is accepted, or after that acceptance has advanced the FSM
    // into L_SHELL_START.  Thus the result owner is never established late.
    assign shell_start_valid = !layer_fault &&
        ((state_q == L_SHELL_START) ||
         (g3_wait_tile_colaunch && external_route_q) ||
         ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
          !external_route_q && tile_resident_cert &&
          ((state_q == L_WAIT_TILE) || (state_q == L_ROUTER_DESC)) &&
          router_descriptor_fire));
    assign shell_start_fire = shell_start_valid && shell_start_ready;
    // A single certificate is shared by the FSM transition and G3 look-ahead
    // release, so the optimized path cannot weaken the original drain rule.
    assign tile_drain_complete = shell_done_seen_q && join_quiescent &&
        router_quiescent && !shell_busy &&
        (external_route_q ?
            (external_tile_batches_q == 32'(position_count_q)) :
            (router_done_seen_q || router_descriptor_done));
    // The ledger publication edge is later than the last accepted identity
    // write: tile_drain_complete includes router quiescence and the selected
    // store's write-idle certificate.
    assign identity_context_publish_event = save_identity_q &&
        compute_last_tile && (state_q == L_DRAIN) && tile_drain_complete;
    assign resident_consumer_last =
        (resident_consumer_count_q <= 2'd1) ||
        (resident_consumers_remaining_q == 2'd1);
    assign pair_consumer_advance =
        (resident_consumer_count_q > 2'd1) &&
        (state_q == L_DRAIN) && tile_drain_complete &&
        (resident_consumers_remaining_q > 2'd1);
    assign streamer_release_valid = !layer_fault &&
        resident_consumer_last &&
        ((state_q == L_RELEASE) ||
         ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
          (state_q == L_DRAIN) && tile_drain_complete));
    assign streamer_release_fire = streamer_release_valid &&
                                   streamer_release_ready;
    // The release certificate and the FSM enter L_EPOCH_SWAP on the same
    // edge.  It is therefore the registered authorization for this VALID;
    // decoding state_q again only rebuilds a wide state-to-ready path.
    assign internal_swap_valid = epoch_swap_release_cert_q &&
                                 !layer_fault && !clear;

    always_ff @(posedge clk) begin
        if (!rst_n)
            epoch_swap_release_cert_q <= 1'b0;
        else if (clear_fire || shell_activation_swap_done)
            epoch_swap_release_cert_q <= 1'b0;
        else if (streamer_release_fire && compute_last_tile &&
                 !external_route_q)
            epoch_swap_release_cert_q <= 1'b1;
    end

    // External preload and internal result writes share the inactive epoch.
    // An active layer owns the port; preload cannot handshake during compute.
    // A write into the inactive epoch may co-accept with START: both payloads
    // are captured on this edge and the layer owns the port from the next
    // cycle.  Swap still has priority and blocks START, because changing the
    // active epoch and capturing a command must remain an ordered boundary.
    // Keeping write VALID out of START READY also cuts the P3 response/fault
    // to supervisor reverse-ready timing cone without adding a queue/bubble.
    // layer_busy implies !shell_clear_state_safe and therefore !clear_fire;
    // consuming router_activation_wr_valid_no_clear severs the false clear_fire
    // path across u_result_router without changing any cycle or bit.
    assign shell_activation_wr_valid = layer_busy ?
        router_activation_wr_valid_no_clear :
        ((state_q == L_IDLE) && !layer_fault &&
         preload_activation_wr_valid && !preload_activation_swap_valid &&
         !preload_swap_pending_q && !preload_swap_inflight_q &&
         !clear);
    assign shell_activation_wr_position = layer_busy ?
        router_activation_wr_position : preload_activation_wr_position;
    assign shell_activation_wr_tile = layer_busy ?
        STORE_TILE_W'(router_activation_wr_tile) :
        preload_activation_wr_tile;
    assign shell_activation_wr_valid_lanes = layer_busy ?
        router_activation_wr_valid_lanes :
        preload_activation_wr_valid_lanes;
    assign shell_activation_wr_data = layer_busy ?
        router_activation_wr_spike : preload_activation_wr_data;
    // A resident result descriptor owns the inactive epoch exclusively.
    // Preload swaps are legal only in IDLE; internal swaps require router
    // quiescence after full drain. The shell's tied-off resident lease cannot
    // apply write backpressure. Use that ownership certificate here, rather
    // than returning the fault/swap/provider network into the result FIFO.
    // The valid-transfer invariant below checks the actual downstream READY.
    assign router_activation_wr_ready = rst_n && layer_busy;
    assign identity_context_valid = identity_context_valid_q;
    assign identity_context_generation = {
        identity_context_generation_q[1],
        identity_context_generation_q[0]
    };
    assign p3_activation_write_fire = p3_program_captured_c &&
        router_activation_wr_valid_no_clear && router_activation_wr_ready;
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n) begin
            if ((layer_busy && router_activation_wr_valid_no_clear) !==
                (layer_busy && router_activation_wr_valid))
                $fatal(1, "TF_ROUTER_ACT_WR_NO_CLEAR_MISMATCH");
            if (p3_program_captured_q !== (program_index_q === 7'd3))
                $fatal(1, "TF_P3_PROGRAM_CAPTURED_SHADOW_MISMATCH");
            if (streamer_reset_active_q !== (streamer_fault_reset_q || streamer_fault_reset_tail_q))
                $fatal(1, "TF_STREAMER_RESET_ACTIVE_SHADOW_MISMATCH");
            if (clear_cancel_busy_q !== (private_clear_q || streamer_fault_reset_q || streamer_fault_reset_tail_q))
                $fatal(1, "TF_CLEAR_CANCEL_BUSY_SHADOW_MISMATCH");
            if ((shell_start_valid || (private_mode_q && endpoint_start_valid)) &&
                ((private_mode_q && endpoint_activate_unowned_valid) !==
                 (private_mode_q && endpoint_activate_valid)))
                $fatal(1, "TF_PRIVATE_ACTIVATE_BLOCK_START_MISMATCH");
        end
    end
    // synthesis translate_on
`endif
    assign p3_activation_write_context = context_slot_q;
    assign p3_activation_write_position = router_activation_wr_position;
    assign p3_activation_write_tile = router_activation_wr_tile;
    assign p3_activation_write_valid_lanes =
        router_activation_wr_valid_lanes;
    assign p3_activation_write_data = router_activation_wr_spike;
    // Healthy IDLE excludes the internal epoch-swap certificate.  With the
    // external swap tokens below absent, the dedicated single-resident store
    // accepts one write each cycle; its ready adds no further backpressure.
    // Keep raw clear/fault/reset and swap ordering local to this admission.
    assign preload_activation_wr_ready = rst_n &&
        (state_q == L_IDLE) && !layer_fault && !clear &&
        !preload_activation_swap_valid && !preload_swap_pending_q &&
        !preload_swap_inflight_q;

    assign shell_activation_swap_valid = internal_swap_valid ||
        (!layer_fault && !clear && preload_swap_pending_q &&
         !preload_swap_inflight_q);
    assign preload_activation_swap_ready =
        rst_n && (state_q == L_IDLE) && !layer_fault && !clear &&
        !preload_swap_pending_q && !preload_swap_inflight_q;
    assign preload_activation_swap_done = shell_activation_swap_done &&
                                           preload_swap_inflight_q;

    // The router's drain contract samples swap_ready only while no swap is
    // requested, exactly as required by v5_p24_batch_result_store_router.
    assign router_activation_write_drained =
        shell_activation_swap_ready && !shell_activation_swap_valid;

    v5_p24_activation_replay_shell #(
        .ENABLE_DUAL_POSITION(ENABLE_TF_PRIVATE_LINEAR == 0),
        .PRIVATE_SPATIAL_LANES(PRIVATE_SPATIAL_LANES),
        .ENABLE_PRIVATE_READY_CERTIFICATE(((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4)),
        .ENABLE_SHARED_READY_PARTITION(((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4)),
        .ENABLE_SHARED_REQUEST_PARTITION(((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4)),
        .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .PE_COUNT(PE_COUNT), .LANES(LANES),
        .TILE_CHANNELS(TILE_CHANNELS),
        .MAX_POSITIONS(MAX_POSITIONS), .MAX_CHANNELS(MAX_CHANNELS),
        .MAX_GROUPS(MAX_GROUPS), .MAX_OUTPUTS(MAX_OUTPUTS),
        .BW_W(BW_W), .BW_BIAS(BW_BIAS), .BW_ACC(BW_ACC),
        .TILE_TAG_W(TILE_TAG_W),
        .USE_EXTERNAL_COMPUTE(USE_EXTERNAL_COMPUTE),
        .EXTERNAL_GROUP_W(EXTERNAL_GROUP_W),
        // Shared and private endpoints both consume the exact mask stream.
        // The private endpoint skips zero groups before activation requests;
        // its ordered requests remain a valid subset of the provider contract.
        .ENABLE_EXACT_EVENT_SUPPORT(ENABLE_EXACT_EVENT_SUPPORT),
        .MIN_EVENT_SUPPORT_GROUPS(MIN_EVENT_SUPPORT_GROUPS),
        .MIN_PRIVATE_EVENT_SUPPORT_GROUPS(MIN_PRIVATE_EVENT_SUPPORT_GROUPS),
        .MAX_EVENT_SUPPORT_GROUPS(MAX_EVENT_SUPPORT_GROUPS),
        .EVENT_SUPPORT_POSITIONS(EVENT_SUPPORT_POSITIONS)
    ) u_activation_shell (
        .tf_support_full_positions(tf_support_full_positions),
        .clk(clk), .rst_n(rst_n), .clear(clear_fire),
        .clear_ready(shell_clear_ready),
        .activation_wr_valid(shell_activation_wr_valid),
        .activation_wr_ready(shell_activation_wr_ready),
        .activation_wr_position(shell_activation_wr_position),
        .activation_wr_tile(shell_activation_wr_tile),
        .activation_wr_valid_lanes(shell_activation_wr_valid_lanes),
        .activation_wr_data(shell_activation_wr_data),
        .activation_swap_valid(shell_activation_swap_valid),
        .activation_swap_ready(shell_activation_swap_ready),
        .activation_swap_done(shell_activation_swap_done),
        .activation_active_valid(activation_active_valid),
        .activation_active_epoch(activation_active_epoch),
        .activation_write_epoch(activation_write_epoch),
        .start_valid(shell_start_valid), .start_ready(shell_start_ready),
        .cfg_position_count(position_count_q),
        .cfg_in_h(in_h_q), .cfg_in_w(in_w_q),
        .cfg_out_h(out_h_q), .cfg_out_w(out_w_q),
        .cfg_in_channels(in_channels_q),
        .cfg_in_channel_shift(in_channel_shift_q),
        .cfg_group_count(group_count_q),
        .cfg_private_linear(private_mode_q),
        .private_parallel_req_ready(shell_private_req_ready),
        .private_parallel_rsp_ready(private_mode_q && private_activation_rsp_ready),
        .shared_activation_rsp_ready_certificate(external_compute_activation_rsp_ready),
        .shared_activation_req_valid_certificate(!private_mode_q && external_compute_activation_req_valid),
        .shared_activation_req_position_certificate(external_compute_activation_req_position),
        .shared_activation_req_group_certificate(external_compute_activation_req_group[GROUP_ADDR_W-1:0]),
        .private_parallel_spikes(private_parallel_spikes),
        .cfg_kernel_size(kernel_size_q), .cfg_stride(stride_q),
        .cfg_padding(padding_q), .cfg_linear_mode(linear_mode_q),
        .cfg_depthwise(depthwise_q),
        .cfg_winograd_f23(winograd_f23_q),
        .cfg_external_activation_source(external_activation_source_q),
        .cfg_output_channel_base(
            OUTPUT_W'(tile_to_output_base(compute_tile_q))),
        .cfg_pe_mask(compute_expected_mask),
        .cfg_output_base(tile_to_output_base(compute_tile_q)),
        .cfg_tile_tag(compute_tag_q),
        .busy(shell_busy), .done(shell_done), .fault(shell_fault),
        .local_endpoint_fault(shell_local_endpoint_fault),
        .external_activation_source_ready(
            external_activation_source_ready),
        .external_activation_cfg_valid(external_activation_cfg_valid),
        .external_activation_cfg_ready(external_activation_cfg_ready),
        .external_activation_req_valid(external_activation_req_valid),
        .external_activation_req_ready(external_activation_req_ready),
        .external_activation_req_position(external_activation_req_position),
        .external_activation_req_group(external_activation_req_group),
        .external_activation_rsp_valid(external_activation_rsp_valid),
        .external_activation_rsp_ready(external_activation_rsp_ready),
        .external_activation_rsp_position(external_activation_rsp_position),
        .external_activation_rsp_group(external_activation_rsp_group),
        .external_activation_rsp_spike(external_activation_rsp_spike),
        .external_activation_rsp_lane_valid(
            external_activation_rsp_lane_valid),
        .external_activation_rsp_dw_spike(
            external_activation_rsp_dw_spike),
        .external_activation_rsp_pe_lane_valid(
            external_activation_rsp_pe_lane_valid),
        .external_activation_rsp_depthwise(
            external_activation_rsp_depthwise),
        .weight_replay_req_valid(shell_weight_req_valid),
        .weight_replay_req_ready(shell_weight_req_ready),
        .weight_replay_req_group(shell_weight_req_group),
        .weight_replay_rsp_valid(shell_weight_rsp_valid),
        .weight_replay_rsp_ready(shell_weight_rsp_ready),
        .weight_replay_rsp_weight(shell_weight_rsp_weight),
        .weight_replay_rsp_bias(shell_weight_rsp_bias),
        .weight_replay_rsp_pe_mask(shell_weight_rsp_pe_mask),
        .weight_replay_rsp_group(shell_weight_rsp_group),
        .weight_replay_rsp_last_group(shell_weight_rsp_last_group),
        .weight_replay_rsp_tile_tag(shell_weight_rsp_tile_tag),
        .external_compute_start_valid(endpoint_start_valid),
        .external_compute_start_ready(endpoint_start_ready),
        .external_compute_cfg_position_count(
            endpoint_cfg_position_count),
        .external_compute_cfg_group_count(
            endpoint_cfg_group_count),
        .external_compute_cfg_depthwise(endpoint_cfg_depthwise),
        .external_compute_cfg_dual_position(endpoint_cfg_dual_position),
        .external_compute_cfg_winograd_f23(endpoint_cfg_winograd_f23),
        .external_compute_cfg_output_base(
            endpoint_cfg_output_base),
        .external_compute_cfg_tile_tag(endpoint_cfg_tile_tag),
        .external_compute_group_mask_valid(
            endpoint_group_mask_valid),
        .external_compute_group_mask_ready(
            endpoint_group_mask_ready),
        .external_compute_group_mask_position(
            endpoint_group_mask_position),
        .external_compute_group_mask_bits(
            endpoint_group_mask_bits),
        .external_compute_busy(endpoint_busy),
        .external_compute_done(endpoint_done),
        .external_compute_fault(endpoint_fault),
        .external_compute_activation_req_valid(
            endpoint_activation_req_valid),
        .external_compute_activation_req_ready(
            endpoint_activation_req_ready),
        .external_compute_activation_req_position(
            endpoint_activation_req_position),
        .external_compute_activation_req_group(
            endpoint_activation_req_group),
        .external_compute_activation_rsp_valid(
            endpoint_activation_rsp_valid),
        .external_compute_activation_rsp_ready(
            endpoint_activation_rsp_ready),
        .external_compute_activation_rsp_position(
            endpoint_activation_rsp_position),
        .external_compute_activation_rsp_group(
            endpoint_activation_rsp_group),
        .external_compute_activation_rsp_spike(
            endpoint_activation_rsp_spike),
        .external_compute_activation_rsp_winograd_spike(endpoint_activation_rsp_winograd_spike),
        .external_compute_activation_rsp_winograd_component(endpoint_activation_rsp_winograd_component),
        .external_compute_activation_rsp_lane_valid(
            endpoint_activation_rsp_lane_valid),
        .external_compute_activation_rsp_dw_spike(
            endpoint_activation_rsp_dw_spike),
        .external_compute_activation_rsp_pe_lane_valid(
            endpoint_activation_rsp_pe_lane_valid),
        .external_compute_result_valid(endpoint_result_valid),
        .external_compute_result_ready(endpoint_result_ready),
        .external_compute_result_position(endpoint_result_position),
        .external_compute_result_output_base(
            endpoint_result_output_base),
        .external_compute_result_tile_tag(
            endpoint_result_tile_tag),
        .external_compute_result_pe_mask(endpoint_result_pe_mask),
        .external_compute_result_acc(endpoint_result_acc),
        .result_valid(shell_result_valid),
        .result_ready(shell_result_ready),
        .result_position(shell_result_position),
        .result_output_base(shell_result_output_base),
        .result_tile_tag(shell_result_tile_tag),
        .result_pe_mask(shell_result_pe_mask),
        .result_acc(shell_result_acc),
        .activation_write_records(unused64[0]),
        .activation_epoch_swaps(unused64[1]),
        .accepted_descriptors(unused64[2]),
        .provider_config_commits(unused64[3]),
        .operator_start_commits(unused64[4]),
        .provider_accepted_requests(unused64[5]),
        .provider_retired_responses(unused64[6]),
        .provider_physical_reads(unused64[7]),
        .provider_dual_read_cycles(unused64[8]),
        .provider_same_parity_conflicts(unused64[9]),
        .provider_queue_full_stalls(unused64[10]),
        .run_cycles(unused64[11]),
        .activation_requests(unused64[12]),
        .weight_replay_requests(unused64[13]),
        .joined_replay_groups(unused64[14]),
        .scalar_equivalent_groups(unused64[15]),
        .result_batches(unused64[16]),
        .source_join_wait_cycles(unused64[17]),
        .result_backpressure_cycles(unused64[18])
    );

    generate
        if (USE_EXTERNAL_COMPUTE == 0) begin : g_internal_weight_streamer
            v5_p24_compact_tile_streamer #(
                .PE_COUNT(PE_COUNT), .LANES(LANES),
                .BW_W(BW_W), .BW_BIAS(BW_BIAS),
                .MAX_GROUPS(MAX_GROUPS), .AXI_ADDR_W(AXI_ADDR_W),
                .MAX_BURST_BEATS(MAX_BURST_BEATS),
                .TILE_TAG_W(TILE_TAG_W),
                .ENABLE_RELEASE_ACTIVATE_COISSUE(
                    ENABLE_G3_LIFETIME_RESIDENT_COSCHED)
            ) u_weight_streamer (
                .clk(clk), .rst_n(streamer_rst_n), .clear(streamer_clear),
                .descriptor_valid(streamer_descriptor_valid),
                .descriptor_ready(streamer_descriptor_ready),
                .descriptor_weight_addr(descriptor_weight_addr_q),
                .descriptor_bias_addr(descriptor_bias_addr_q),
                .descriptor_group_count(group_count_q),
                .descriptor_output_count(descriptor_output_count),
                .descriptor_tile_tag(descriptor_tag_q),
                .descriptor_occupancy(streamer_descriptor_occupancy),
                .tile_release_valid(streamer_release_valid),
                .tile_release_ready(streamer_release_ready),
                .tile_release_tag(compute_tag_q),
                .release_activate_opportunity(
                    streamer_release_activate_opportunity),
                .release_activate_commit(streamer_release_activate_commit),
                .replay_req_valid(shell_weight_req_valid),
                .replay_req_ready(shell_weight_req_ready),
                .replay_req_group(shell_weight_req_group),
                .replay_rsp_valid(shell_weight_rsp_valid),
                .replay_rsp_ready(shell_weight_rsp_ready),
                .replay_rsp_weight(shell_weight_rsp_weight),
                .replay_rsp_bias(shell_weight_rsp_bias),
                .replay_rsp_pe_mask(shell_weight_rsp_pe_mask),
                .replay_rsp_group(shell_weight_rsp_group),
                .replay_rsp_last_group(shell_weight_rsp_last_group),
                .replay_rsp_tile_tag(shell_weight_rsp_tile_tag),
                .active_valid(streamer_active_valid),
                .active_pe_mask(streamer_active_pe_mask),
                .active_group_count(streamer_active_group_count),
                .active_tile_tag(streamer_active_tile_tag),
                .publish_valid(streamer_publish_valid),
                .publish_pe_mask(streamer_publish_pe_mask),
                .publish_group_count(streamer_publish_group_count),
                .publish_tile_tag(streamer_publish_tile_tag),
                .tile_activated(streamer_tile_activated),
                .refill_active(streamer_refill_active),
                .staged_ready(streamer_staged_ready),
                .copy_active(streamer_copy_active), .busy(streamer_busy),
                .fault(streamer_fault),
                .reader_fault(streamer_reader_fault),
                .buffer_protocol_fault(streamer_buffer_fault),
                .streamer_protocol_fault(streamer_protocol_fault),
                .descriptors_accepted(unused64[19]),
                .descriptors_launched(unused64[20]),
                .tiles_activated(unused64[21]),
                .tiles_released(unused64[22]),
                .refill_replay_overlap_cycles(unused64[23]),
                .refill_replay_overlap_requests(unused64[24]),
                .staged_wait_release_cycles(unused64[25]),
                .descriptor_full_stall_cycles(unused64[26]),
                .refills_completed(unused64[27]),
                .reader_commands_accepted(unused64[28]),
                .reader_bursts_issued(unused64[29]),
                .reader_beats_forwarded(unused64[30]),
                .staged_weight_records(unused64[31]),
                .copied_records(unused64[32]),
                .replay_requests(unused64[33]),
                .m_axi_araddr(streamer_axi_araddr), .m_axi_arlen(streamer_axi_arlen),
                .m_axi_arsize(streamer_axi_arsize),
                .m_axi_arburst(streamer_axi_arburst),
                .m_axi_arvalid(streamer_axi_arvalid),
                .m_axi_arready(streamer_axi_arready),
                .m_axi_rdata(streamer_axi_rdata), .m_axi_rresp(streamer_axi_rresp),
                .m_axi_rvalid(streamer_axi_rvalid), .m_axi_rlast(streamer_axi_rlast),
                .m_axi_rready(streamer_axi_rready)
            );

            assign endpoint_stage_begin_valid = 1'b0;
            assign endpoint_stage_begin_group_count = '0;
            assign endpoint_stage_begin_output_count = '0;
            assign endpoint_stage_begin_tile_tag = '0;
            assign endpoint_stage_weight_valid = 1'b0;
            assign endpoint_stage_weight_data = '0;
            assign endpoint_stage_weight_last = 1'b0;
            assign endpoint_stage_bias_valid = 1'b0;
            assign endpoint_stage_bias_data = '0;
            assign endpoint_stage_bias_last = 1'b0;
            assign endpoint_activate_valid = 1'b0;
            assign endpoint_activate_unowned_valid = 1'b0;
            assign external_streamer_active_group_count = '0;
            assign streamer_local_endpoint_fault = streamer_fault;
        end else begin : g_external_weight_streamer
            v5_p24_transformer_external_weight_streamer #(
                .PE_COUNT(PE_COUNT), .LANES(LANES), .BW_W(BW_W),
                .MAX_GROUPS(ENABLE_WINOGRAD_F23 ? 96 : 72), .AXI_ADDR_W(AXI_ADDR_W),
                .MAX_BURST_BEATS(MAX_BURST_BEATS),
                .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS),
                .TILE_TAG_W(TILE_TAG_W),
                .ENABLE_RELEASE_ACTIVATE_COISSUE(
                    ENABLE_G3_LIFETIME_RESIDENT_COSCHED)
            ) u_weight_streamer (
                .clk(clk), .rst_n(streamer_rst_n), .clear(streamer_clear),
                .descriptor_valid(streamer_descriptor_valid),
                .descriptor_ready(streamer_descriptor_ready),
                .descriptor_weight_addr(descriptor_weight_addr_q),
                .descriptor_bias_addr(descriptor_bias_addr_q),
                .descriptor_group_count(
                    EXTERNAL_GROUP_W'(group_count_q)),
                .descriptor_output_count(descriptor_output_count),
                .descriptor_tile_tag(descriptor_tag_q),
                .descriptor_occupancy(streamer_descriptor_occupancy),
                .tile_release_valid(streamer_release_valid),
                .tile_release_ready(streamer_release_ready),
                .tile_release_tag(compute_tag_q),
                .release_activate_opportunity(
                    streamer_release_activate_opportunity),
                .release_activate_commit(streamer_release_activate_commit),
                .stage_begin_valid(endpoint_stage_begin_valid),
                .stage_begin_ready(endpoint_stage_begin_ready),
                .stage_begin_group_count(
                    endpoint_stage_begin_group_count),
                .stage_begin_output_count(
                    endpoint_stage_begin_output_count),
                .stage_begin_tile_tag(
                    endpoint_stage_begin_tile_tag),
                .stage_weight_valid(endpoint_stage_weight_valid),
                .stage_weight_ready(endpoint_stage_weight_ready),
                .stage_weight_data(endpoint_stage_weight_data),
                .stage_weight_last(endpoint_stage_weight_last),
                .stage_bias_valid(endpoint_stage_bias_valid),
                .stage_bias_ready(endpoint_stage_bias_ready),
                .stage_bias_data(endpoint_stage_bias_data),
                .stage_bias_last(endpoint_stage_bias_last),
                .stage_done(endpoint_stage_done),
                .stage_active(endpoint_stage_active),
                .staged_ready(endpoint_staged_ready),
                .stage_protocol_fault(endpoint_fault),
                .activate_valid(endpoint_activate_valid),
                .activate_unowned_valid(endpoint_activate_unowned_valid),
                .activate_ready(endpoint_activate_ready),
                .copy_active(endpoint_copy_active),
                .copy_done(endpoint_copy_done),
                .active_valid(streamer_active_valid),
                .active_pe_mask(streamer_active_pe_mask),
                .active_group_count(
                    external_streamer_active_group_count),
                .active_tile_tag(streamer_active_tile_tag),
                .publish_valid(streamer_publish_valid),
                .publish_pe_mask(streamer_publish_pe_mask),
                .publish_group_count(
                    external_streamer_publish_group_count),
                .publish_tile_tag(streamer_publish_tile_tag),
                .tile_activated(streamer_tile_activated),
                .refill_active(streamer_refill_active),
                .busy(streamer_busy), .fault(streamer_fault),
                .local_endpoint_fault(streamer_local_endpoint_fault),
                .reader_fault(streamer_reader_fault),
                .streamer_protocol_fault(streamer_protocol_fault),
                .descriptors_accepted(unused64[19]),
                .descriptors_launched(unused64[20]),
                .tiles_activated(unused64[21]),
                .tiles_released(unused64[22]),
                .refill_replay_overlap_cycles(unused64[23]),
                .staged_wait_release_cycles(unused64[25]),
                .descriptor_full_stall_cycles(unused64[26]),
                .refills_completed(unused64[27]),
                .reader_commands_accepted(unused64[28]),
                .reader_bursts_issued(unused64[29]),
                .reader_beats_forwarded(unused64[30]),
                .m_axi_araddr(streamer_axi_araddr), .m_axi_arlen(streamer_axi_arlen),
                .m_axi_arsize(streamer_axi_arsize),
                .m_axi_arburst(streamer_axi_arburst),
                .m_axi_arvalid(streamer_axi_arvalid),
                .m_axi_arready(streamer_axi_arready),
                .m_axi_rdata(streamer_axi_rdata), .m_axi_rresp(streamer_axi_rresp),
                .m_axi_rvalid(streamer_axi_rvalid), .m_axi_rlast(streamer_axi_rlast),
                .m_axi_rready(streamer_axi_rready)
            );

            assign streamer_active_group_count =
                external_streamer_active_group_count[
                    GROUP_COUNT_W-1:0];
            assign streamer_publish_group_count =
                external_streamer_publish_group_count[
                    GROUP_COUNT_W-1:0];
            assign streamer_staged_ready = endpoint_staged_ready;
            assign streamer_copy_active = endpoint_copy_active;
            assign streamer_buffer_fault = 1'b0;

            assign shell_weight_req_ready = 1'b0;
            assign shell_weight_rsp_valid = 1'b0;
            assign shell_weight_rsp_weight = '0;
            assign shell_weight_rsp_bias = '0;
            assign shell_weight_rsp_pe_mask = '0;
            assign shell_weight_rsp_group = '0;
            assign shell_weight_rsp_last_group = 1'b0;
            assign shell_weight_rsp_tile_tag = '0;
        end
    endgenerate

    v5_p24_result_identity_join #(
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .PE_COUNT(PE_COUNT), .BW_ACC(BW_ACC),
        .MAX_POSITIONS(MAX_POSITIONS), .MAX_OUTPUTS(MAX_OUTPUTS),
        .TILE_TAG_W(TILE_TAG_W), .IDENTITY_TILES(IDENTITY_TILES),
        .OUTPUT_TILE_W(OUTPUT_TILE_W)
    ) u_result_join (
        .clk(clk), .rst_n(rst_n), .clear(clear_fire),
        .result_valid(shell_result_valid),
        .result_ready(shell_result_ready),
        .result_position(shell_result_position),
        .result_output_base(shell_result_output_base),
        .result_output_tile(compute_tile_q),
        .result_tile_tag(shell_result_tile_tag),
        .result_pe_mask(shell_result_pe_mask),
        .result_acc(shell_result_acc),
        .cfg_output_shift(output_shift_q),
        .cfg_residual_add(residual_add_q),
        .identity_rd_req_valid(join_identity_req_valid),
        .identity_rd_req_ready(join_identity_req_ready),
        .identity_rd_req_position(join_identity_req_position),
        .identity_rd_req_tile(join_identity_req_tile),
        .identity_rd_rsp_valid(join_identity_rsp_valid),
        .identity_rd_rsp_ready(join_identity_rsp_ready),
        .identity_rd_rsp_position(join_identity_rsp_position),
        .identity_rd_rsp_tile(join_identity_rsp_tile),
        .identity_rd_rsp_q6(join_identity_rsp_q6),
        .out_valid(join_out_valid), .out_ready(join_out_ready),
        .out_value_q6(join_out_value_q6),
        .out_spike_q0(join_out_spike_q0),
        .out_pe_mask(join_out_pe_mask),
        .out_position(join_out_position),
        .out_output_base(join_out_output_base),
        .out_output_tile(join_out_output_tile),
        .out_tile_tag(join_out_tile_tag),
        .fault(join_fault), .quiescent(join_quiescent),
        .run_cycles(unused64[34]), .input_batches(unused64[35]),
        .identity_requests(unused64[36]),
        .identity_responses(unused64[37]),
        .bypass_batches(unused64[38]),
        .joined_batches(unused64[39]),
        .output_batches(unused64[40]),
        .join_wait_cycles(unused64[41]),
        .downstream_backpressure_cycles(unused64[42]),
        .dropped_identity_responses(unused64[43])
    );

    // The captured context owns every identity request and response for the
    // complete layer lifetime.  Unselected response-ready is held low, so an
    // elastic response can never be consumed by the wrong context.
    assign identity0_wr_valid = router_identity_wr_valid &&
        identity_context0_selected_c;
    assign identity1_wr_valid = router_identity_wr_valid &&
        identity_context1_selected_c;
    assign router_identity_wr_ready =
        (identity_context0_selected_c && identity0_wr_ready) ||
        (identity_context1_selected_c && identity1_wr_ready);
    assign identity_write_idle =
        (identity_context0_selected_c && identity0_wr_idle) ||
        (identity_context1_selected_c && identity1_wr_idle);
    assign identity_write_commit =
        (identity_context0_selected_c && identity0_wr_commit) ||
        (identity_context1_selected_c && identity1_wr_commit);

    assign identity0_rd_req_valid = join_identity_req_valid &&
        identity_context0_selected_c;
    assign identity1_rd_req_valid = join_identity_req_valid &&
        identity_context1_selected_c;
    assign join_identity_req_ready =
        (identity_context0_selected_c && identity0_rd_req_ready) ||
        (identity_context1_selected_c && identity1_rd_req_ready);
    assign join_identity_rsp_valid =
        (identity_context0_selected_c && identity0_rd_rsp_valid) ||
        (identity_context1_selected_c && identity1_rd_rsp_valid);
    assign identity0_rd_rsp_ready = join_identity_rsp_ready &&
        identity_context0_selected_c;
    assign identity1_rd_rsp_ready = join_identity_rsp_ready &&
        identity_context1_selected_c;
    assign join_identity_rsp_position = identity_context1_selected_c ?
        identity1_rd_rsp_position : identity0_rd_rsp_position;
    assign join_identity_rsp_tile = identity_context1_selected_c ?
        identity1_rd_rsp_tile : identity0_rd_rsp_tile;
    assign join_identity_rsp_q6 = identity_context1_selected_c ?
        identity1_rd_rsp_q6 : identity0_rd_rsp_q6;

    v5_p24_q6_identity_store #(
        .POSITIONS(MAX_POSITIONS), .TILES(IDENTITY_TILES),
        .LANES(PE_COUNT)
    ) u_identity_store (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(identity0_wr_valid),
        .wr_ready(identity0_wr_ready),
        .wr_position(router_identity_wr_position),
        .wr_tile(router_identity_wr_tile),
        .wr_valid_lanes(router_identity_wr_valid_lanes),
        .wr_q6(router_identity_wr_q6),
        .wr_idle(identity0_wr_idle), .wr_commit(identity0_wr_commit),
        .rd_req_valid(identity0_rd_req_valid),
        .rd_req_ready(identity0_rd_req_ready),
        .rd_req_position(join_identity_req_position),
        .rd_req_tile(join_identity_req_tile),
        .rd_rsp_valid(identity0_rd_rsp_valid),
        .rd_rsp_ready(identity0_rd_rsp_ready),
        .rd_rsp_position(identity0_rd_rsp_position),
        .rd_rsp_tile(identity0_rd_rsp_tile),
        .rd_rsp_q6(identity0_rd_rsp_q6)
    );

    v5_p24_q6_identity_store #(
        .POSITIONS(MAX_POSITIONS), .TILES(IDENTITY_TILES),
        .LANES(PE_COUNT)
    ) u_identity_store_context1 (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(identity1_wr_valid),
        .wr_ready(identity1_wr_ready),
        .wr_position(router_identity_wr_position),
        .wr_tile(router_identity_wr_tile),
        .wr_valid_lanes(router_identity_wr_valid_lanes),
        .wr_q6(router_identity_wr_q6),
        .wr_idle(identity1_wr_idle), .wr_commit(identity1_wr_commit),
        .rd_req_valid(identity1_rd_req_valid),
        .rd_req_ready(identity1_rd_req_ready),
        .rd_req_position(join_identity_req_position),
        .rd_req_tile(join_identity_req_tile),
        .rd_rsp_valid(identity1_rd_rsp_valid),
        .rd_rsp_ready(identity1_rd_rsp_ready),
        .rd_rsp_position(identity1_rd_rsp_position),
        .rd_rsp_tile(identity1_rd_rsp_tile),
        .rd_rsp_q6(identity1_rd_rsp_q6)
    );

    v5_p24_batch_result_store_router #(
        .PE_COUNT(PE_COUNT), .MAX_POSITIONS(MAX_POSITIONS),
        // Only non-external descriptors reach this resident router; their
        // frozen geometry remains 32xP24 / 768 channels.  The 1000-way head
        // bypasses it through external_batch_*.
        .MAX_OUTPUTS(768), .IDENTITY_TILES(IDENTITY_TILES),
        .TILE_TAG_W(TILE_TAG_W)
    ) u_result_router (
        .clk(clk), .rst_n(rst_n), .clear(clear_fire),
        .descriptor_valid(router_descriptor_valid_to_router),
        .descriptor_ready(router_descriptor_ready_raw),
        .descriptor_expected_batches(32'(position_count_q)),
        .descriptor_save_identity(save_identity_q),
        .descriptor_busy(router_descriptor_busy),
        .descriptor_done(router_descriptor_done),
        .quiescent(router_quiescent),
        .in_valid(join_out_valid && !external_route_q &&
                  result_path_enable),
        .in_ready(router_in_ready),
        .in_value_q6(join_out_value_q6),
        .in_spike_q0(join_out_spike_q0),
        .in_pe_mask(join_out_pe_mask),
        .in_position(join_out_position),
        .in_output_base(join_out_output_base),
        .in_output_tile(join_out_output_tile[STORE_TILE_W-1:0]),
        .in_tile_tag(join_out_tile_tag),
        .activation_wr_valid(router_activation_wr_valid),
        .activation_wr_valid_no_clear(router_activation_wr_valid_no_clear),
        .activation_wr_ready(router_activation_wr_ready),
        .activation_wr_position(router_activation_wr_position),
        .activation_wr_tile(router_activation_wr_tile),
        .activation_wr_valid_lanes(router_activation_wr_valid_lanes),
        .activation_wr_spike(router_activation_wr_spike),
        .activation_write_drained(router_activation_write_drained),
        .identity_wr_valid(router_identity_wr_valid),
        .identity_wr_ready(router_identity_wr_ready),
        .identity_wr_position(router_identity_wr_position),
        .identity_wr_tile(router_identity_wr_tile),
        .identity_wr_valid_lanes(router_identity_wr_valid_lanes),
        .identity_wr_q6(router_identity_wr_q6),
        .identity_write_idle(identity_write_idle),
        .fault(router_fault), .run_cycles(unused64[44]),
        .batches_accepted(unused64[45]),
        .batches_completed(unused64[46]),
        .activation_write_transactions(unused64[47]),
        .identity_write_transactions(unused64[48]),
        .activation_wait_cycles(unused64[49]),
        .identity_wait_cycles(), .descriptor_completions(),
        .clear_canceled_batches()
    );

    assign join_out_ready = external_route_q ? external_batch_ready :
                            (router_in_ready && result_path_enable);

    // Atomic layer controller and monotonic per-layer event accounting.
    always_ff @(posedge clk) begin
        layer_done <= 1'b0;
        if (!rst_n) begin
            begin state_q <= L_IDLE; state_is_idle_or_fault_q <= 1'b1; end
            fault_q <= 1'b0;
            endpoint_fault_q <= 1'b0;
            child_fault_event_q <= 1'b0;
            local_child_fault_event_q <= 1'b0;
            descriptor_check_q <= 1'b0;
            preload_swap_pending_q <= 1'b0;
            preload_swap_inflight_q <= 1'b0;
            position_count_q <= '0;
            in_h_q <= '0;
            in_w_q <= '0;
            out_h_q <= '0;
            out_w_q <= '0;
            in_channels_q <= '0;
            in_channel_shift_q <= '0;
            group_count_q <= '0;
            kernel_size_q <= '0;
            stride_q <= '0;
            padding_q <= '0;
            linear_mode_q <= 1'b0;
            depthwise_q <= 1'b0;
            output_tile_base_q <= '0;
            output_channels_q <= '0;
            weight_payload_base_q <= '0;
            bias_payload_base_q <= '0;
            weight_legacy_base_q <= '0;
            bias_base_row_q <= '0;
            output_shift_q <= '0;
            residual_add_q <= 1'b0;
            save_identity_q <= 1'b0;
            external_route_q <= 1'b0;
            external_activation_source_q <= 1'b0;
            program_index_q <= '0;
            p3_program_captured_q <= 1'b0;
            winograd_f23_q <= 1'b0;
            context_slot_q <= 1'b0;
            generation_q <= '0;
            identity_context_valid_q <= 2'b00;
            identity_context_generation_q[0] <= '0;
            identity_context_generation_q[1] <= '0;
            tile_tag_base_q <= '0;
            address_seed_step_q <= '0;
            address_product_q <= '0; weight_seed_base_q <= '0;
            address_multiplicand_q <= '0;
            address_multiplier_q <= '0;
            descriptor_pending_q <= 1'b0;
            descriptor_remaining_q <= '0;
            descriptor_tile_q <= '0;
            descriptor_tag_q <= '0;
            descriptor_weight_addr_q <= '0;
            descriptor_bias_addr_q <= '0;
            compute_remaining_q <= '0;
            compute_tile_q <= '0;
            compute_tag_q <= '0;
            compute_weight_addr_q <= '0;
            compute_bias_addr_q <= '0;
            shell_done_seen_q <= 1'b0;
            router_done_seen_q <= 1'b0;
            external_tile_batches_q <= '0;
            active_resident_consumer_q <= 1'b0;
            resident_consumer_count_q <= 2'd1;
            resident_consumers_remaining_q <= '0;
            layer_done <= 1'b0;
            layer_cycles <= '0;
            tile_descriptors_issued <= '0;
            tiles_completed <= '0;
            result_batches <= '0;
            activation_batches_written <= '0;
            identity_batches_read <= '0;
            identity_batches_written <= '0;
            local_replay_groups <= '0;
            refill_compute_overlap_cycles <= '0;
            axi_read_commands <= '0;
            axi_read_beats <= '0;
            external_batches <= '0;
            resident_consumer_runs_completed <= '0;
            resident_refcount_loads <= '0;
            resident_refcount_decrements <= '0;
            resident_final_release_certificates <= '0;
        end else begin
            child_fault_event_q <= child_fault_any;
            local_child_fault_event_q <= local_child_fault_any;
            if (preload_activation_swap_valid &&
                preload_activation_swap_ready)
                preload_swap_pending_q <= 1'b1;
            if (preload_swap_pending_q && shell_activation_swap_valid &&
                shell_activation_swap_ready) begin
                preload_swap_pending_q <= 1'b0;
                preload_swap_inflight_q <= 1'b1;
            end
            if (preload_activation_swap_done)
                preload_swap_inflight_q <= 1'b0;

            if (clear_fire) begin
                begin state_q <= L_IDLE; state_is_idle_or_fault_q <= 1'b1; end
                fault_q <= 1'b0;
                endpoint_fault_q <= 1'b0;
                child_fault_event_q <= 1'b0;
                local_child_fault_event_q <= 1'b0;
                descriptor_check_q <= 1'b0;
                preload_swap_pending_q <= 1'b0;
                preload_swap_inflight_q <= 1'b0;
                descriptor_pending_q <= 1'b0;
                shell_done_seen_q <= 1'b0;
                router_done_seen_q <= 1'b0;
                external_tile_batches_q <= '0;
                active_resident_consumer_q <= 1'b0;
                resident_consumer_count_q <= 2'd1;
                resident_consumers_remaining_q <= '0;
                resident_consumer_runs_completed <= '0;
                resident_refcount_loads <= '0;
                resident_refcount_decrements <= '0;
                resident_final_release_certificates <= '0;
            end else begin
                // Clear intentionally preserves both resident identity banks
                // and this matching ledger.  Only reset destroys residency;
                // a fresh non-residual save invalidates its selected context
                // until the final drained tile republishes it.
                if (start_fire && layer_save_identity &&
                    !layer_residual_add)
                    identity_context_valid_q[layer_context_slot] <= 1'b0;
                if (identity_context_publish_event)
                    begin
                        identity_context_valid_q[context_slot_q] <= 1'b1;
                        identity_context_generation_q[context_slot_q] <=
                            generation_q;
                    end

                if (layer_busy)
                    layer_cycles <= layer_cycles + 64'd1;
                if (descriptor_fire)
                    tile_descriptors_issued <=
                        tile_descriptors_issued + 64'd1;
                if (join_out_valid && join_out_ready) begin
                    result_batches <= result_batches + 64'd1;
                    if (external_route_q) begin
                        external_batches <= external_batches + 64'd1;
                        external_tile_batches_q <=
                            external_tile_batches_q + 32'd1;
                    end
                end
                if (router_activation_wr_valid_no_clear &&
                    router_activation_wr_ready)
                    activation_batches_written <=
                        activation_batches_written + 64'd1;
                if (join_identity_req_valid && join_identity_req_ready)
                    identity_batches_read <=
                        identity_batches_read + 64'd1;
                if (router_identity_wr_valid && router_identity_wr_ready)
                    identity_batches_written <=
                        identity_batches_written + 64'd1;
                if (shell_weight_req_valid && shell_weight_req_ready)
                    local_replay_groups <= local_replay_groups + 64'd1;
                if (streamer_refill_active && shell_busy)
                    refill_compute_overlap_cycles <=
                        refill_compute_overlap_cycles + 64'd1;
                if (m_axi_arvalid && m_axi_arready)
                    axi_read_commands <= axi_read_commands + 64'd1;
                if (m_axi_rvalid && m_axi_rready)
                    axi_read_beats <= axi_read_beats + 64'd1;

                if (shell_done)
                    shell_done_seen_q <= 1'b1;
                if (router_descriptor_done)
                    router_done_seen_q <= 1'b1;
                if ((state_q == L_DRAIN) && tile_drain_complete)
                    resident_consumer_runs_completed <=
                        resident_consumer_runs_completed + 64'd1;
                if ((resident_consumer_count_q > 2'd1) &&
                    shell_start_fire &&
                    (resident_consumers_remaining_q == 2'd0)) begin
                    // A resident tile is leased to the start-captured
                    // consumer cohort (currently one or two contexts).
                    // Loading the count at the first accepted consumer launch
                    // avoids confusing a prefetched descriptor with the tile
                    // that is actually active in the compute fabric.
                    resident_consumers_remaining_q <=
                        resident_consumer_count_q;
                    resident_refcount_loads <= resident_refcount_loads + 64'd1;
                end
                if ((resident_consumer_count_q > 2'd1) &&
                    pair_consumer_advance) begin
                    // Only the non-final consumer retires its reference at
                    // drain.  The final reference must remain live while a
                    // release is backpressured (or while the legacy release
                    // state is entered), otherwise release_valid would lose
                    // its remaining==1 certificate and deadlock.
                    resident_consumers_remaining_q <=
                        resident_consumers_remaining_q - 2'd1;
                    resident_refcount_decrements <=
                        resident_refcount_decrements + 64'd1;
                end
                if ((resident_consumer_count_q > 2'd1) &&
                    streamer_release_fire) begin
                    resident_consumers_remaining_q <= 2'd0;
                    resident_refcount_decrements <=
                        resident_refcount_decrements + 64'd1;
                    resident_final_release_certificates <=
                        resident_final_release_certificates + 64'd1;
                end

                if (descriptor_fire) begin
                    if (descriptor_remaining_q <= OUTPUT_W'(24)) begin
                        descriptor_pending_q <= 1'b0;
                        descriptor_remaining_q <= '0;
                    end else begin
                        descriptor_remaining_q <=
                            descriptor_remaining_q - OUTPUT_W'(24);
                        descriptor_tile_q <= descriptor_tile_q + 1'b1;
                        descriptor_tag_q <= descriptor_tag_q + 1'b1;
                        descriptor_weight_addr_q <=
                            descriptor_weight_addr_q +
                            weight_tile_stride_q;
                        descriptor_bias_addr_q <=
                            descriptor_bias_addr_q + 64'd96;
                    end
                end

                unique case (state_q)
                    L_IDLE: begin
                        if (start_fire) begin
                            position_count_q <= layer_position_count;
                            in_h_q <= layer_in_h;
                            in_w_q <= layer_in_w;
                            out_h_q <= layer_out_h;
                            out_w_q <= layer_out_w;
                            in_channels_q <= layer_in_channels;
                            in_channel_shift_q <=
                                layer_in_channel_shift;
                            group_count_q <= layer_group_count;
                            kernel_size_q <= layer_kernel_size;
                            stride_q <= layer_stride;
                            padding_q <= layer_padding;
                            linear_mode_q <= layer_linear_mode;
                            depthwise_q <= layer_depthwise;
                            output_tile_base_q <=
                                layer_output_tile_base;
                            output_channels_q <= layer_output_channels;
                            weight_payload_base_q <=
                                layer_weight_payload_base;
                            bias_payload_base_q <=
                                layer_bias_payload_base;
                            weight_legacy_base_q <=
                                layer_weight_legacy_base;
                            bias_base_row_q <= layer_bias_base_row;
                            output_shift_q <= layer_output_shift;
                            residual_add_q <= layer_residual_add;
                            save_identity_q <= layer_save_identity;
                            external_route_q <= layer_external_route;
                            external_activation_source_q <=
                                layer_external_activation_source;
                            program_index_q <= layer_program_index;
                            p3_program_captured_q <= (layer_program_index === 7'd3);
                            winograd_f23_q <= (ENABLE_WINOGRAD_F23 != 0) &&
                                winograd_layer_enable &&
                                (layer_program_index == 7'd61);
                            context_slot_q <= layer_context_slot;
                            generation_q <= layer_generation;
                            tile_tag_base_q <= layer_tile_tag_base;
                            descriptor_pending_q <= 1'b0;
                            compute_remaining_q <= layer_output_channels;
                            compute_tile_q <= layer_output_tile_base;
                            compute_tag_q <= layer_tile_tag_base;
                            compute_weight_addr_q <= '0;
                            compute_bias_addr_q <= '0;
                            shell_done_seen_q <= 1'b0;
                            router_done_seen_q <= 1'b0;
                            external_tile_batches_q <= '0;
                            active_resident_consumer_q <= 1'b0;
                            resident_consumer_count_q <=
                                requested_resident_consumer_count_c;
                            resident_consumers_remaining_q <= '0;
                            layer_cycles <= '0;
                            tile_descriptors_issued <= '0;
                            tiles_completed <= '0;
                            result_batches <= '0;
                            activation_batches_written <= '0;
                            identity_batches_read <= '0;
                            identity_batches_written <= '0;
                            local_replay_groups <= '0;
                            refill_compute_overlap_cycles <= '0;
                            axi_read_commands <= '0;
                            axi_read_beats <= '0;
                            external_batches <= '0;
                            fault_q <= 1'b0;
                            endpoint_fault_q <= 1'b0;
                            descriptor_check_q <= 1'b0;
                            begin state_q <= L_DESC_CHECK; state_is_idle_or_fault_q <= 1'b0; end
                        end
                    end

                    L_DESC_CHECK: begin
                        // All arithmetic and comparisons read only the atomic
                        // descriptor registers captured in L_IDLE.
                        descriptor_check_q <= descriptor_ok_comb;
                        if (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) begin
                            // The descriptor is immutable for the full layer
                            // lifetime.  G3 consumes that certificate on this
                            // edge and starts address seeding immediately,
                            // removing the otherwise control-only DECIDE
                            // bubble without weakening any range check.
                            if (!descriptor_ok_comb) begin
                                fault_q <= 1'b1;
                                endpoint_fault_q <= 1'b1;
                                begin state_q <= L_FAULT; state_is_idle_or_fault_q <= 1'b1; end
                            end else begin
                                // The accepted descriptor certificate also
                                // consumes multiplier bit zero on this edge.
                                // This co-issues the first address-seed step
                                // with DESC_CHECK while retaining the exact
                                // five-bit shift/add result.
                                address_seed_step_q <= 3'd1;
                                address_product_q <= output_tile_base_q[0] ?
                                    address_seed_multiplicand : 24'd0;
                                address_multiplicand_q <=
                                    address_seed_multiplicand << 1;
                                address_multiplier_q <=
                                    output_tile_base_q >> 1;
                                begin state_q <= L_ADDRESS_SEED; state_is_idle_or_fault_q <= 1'b0; end
                            end
                        end else begin
                            begin state_q <= L_DESC_DECIDE; state_is_idle_or_fault_q <= 1'b0; end
                        end
                    end

                    L_DESC_DECIDE: begin
                        if (!descriptor_check_q) begin
                            fault_q <= 1'b1;
                            endpoint_fault_q <= 1'b1;
                            begin state_q <= L_FAULT; state_is_idle_or_fault_q <= 1'b1; end
                        end else begin
                            address_seed_step_q <= '0;
                            address_product_q <= '0;
                            address_multiplicand_q <=
                                address_seed_multiplicand;
                            address_multiplier_q <= output_tile_base_q;
                            begin state_q <= L_ADDRESS_SEED; state_is_idle_or_fault_q <= 1'b0; end
                        end
                    end

                    L_ADDRESS_SEED: begin
                        address_product_q <= address_product_next;
                        weight_seed_base_q <= weight_payload_base_q + (weight_legacy_base_q << 5) + (weight_legacy_base_q << 3);
                        address_multiplicand_q <=
                            address_multiplicand_q << 1;
                        address_multiplier_q <=
                            address_multiplier_q >> 1;
                        if (address_seed_step_q == 3'd4) begin
                            descriptor_weight_addr_q <=
                                weight_seed_base_q + 64'({5'd0, address_product_next, 5'd0} + {7'd0, address_product_next, 3'd0});
                            descriptor_bias_addr_q <= bias_payload_base_q +
                                ((bias_base_row_q +
                                  64'(tile_to_output_base(
                                      output_tile_base_q))) << 2);
                            compute_weight_addr_q <=
                                weight_seed_base_q + 64'({5'd0, address_product_next, 5'd0} + {7'd0, address_product_next, 3'd0});
                            compute_bias_addr_q <= bias_payload_base_q +
                                ((bias_base_row_q +
                                  64'(tile_to_output_base(
                                      output_tile_base_q))) << 2);
                            descriptor_remaining_q <= output_channels_q;
                            descriptor_tile_q <= output_tile_base_q;
                            descriptor_tag_q <= tile_tag_base_q;
                            descriptor_pending_q <= 1'b1;
                            begin state_q <= L_WAIT_TILE; state_is_idle_or_fault_q <= 1'b0; end
                        end else begin
                            address_seed_step_q <=
                                address_seed_step_q + 1'b1;
                        end
                    end

                    L_WAIT_TILE: begin
                        if (tile_visible_valid) begin
                            if (!tile_resident_cert) begin
                                fault_q <= 1'b1;
                                endpoint_fault_q <= 1'b1;
                                begin state_q <= L_FAULT; state_is_idle_or_fault_q <= 1'b1; end
                            end else if
                                (ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH !=
                                 0) begin
                                if (external_route_q) begin
                                    // No resident result router is used by an
                                    // external route.  A ready consumer can
                                    // therefore start directly from WAIT.
                                    if (shell_start_fire) begin
                                        external_tile_batches_q <= '0;
                                        begin state_q <= L_COMPUTE; state_is_idle_or_fault_q <= 1'b0; end
                                    end else begin
                                        // Stable ready/valid fallback through
                                        // the original launch state.
                                        begin state_q <= L_SHELL_START; state_is_idle_or_fault_q <= 1'b0; end
                                    end
                                end else if (router_descriptor_fire) begin
                                    router_done_seen_q <= 1'b0;
                                    shell_done_seen_q <= 1'b0;
                                    if (shell_start_fire) begin
                                        // Router ownership and compute launch
                                        // are committed by the same edge.
                                        external_tile_batches_q <= '0;
                                        begin state_q <= L_COMPUTE; state_is_idle_or_fault_q <= 1'b0; end
                                    end else begin
                                        // Router is committed exactly once;
                                        // retain only the shell token.
                                        begin state_q <= L_SHELL_START; state_is_idle_or_fault_q <= 1'b0; end
                                    end
                                end else begin
                                    // Router backpressure preserves the
                                    // original descriptor state and payload.
                                    begin state_q <= L_ROUTER_DESC; state_is_idle_or_fault_q <= 1'b0; end
                                end
                            end else begin
                                begin state_q <= external_route_q ?
                                           L_SHELL_START : L_ROUTER_DESC; state_is_idle_or_fault_q <= 1'b0; end
                            end
                        end
                    end

                    L_ROUTER_DESC: begin
                        if (router_descriptor_fire) begin
                            router_done_seen_q <= 1'b0;
                            shell_done_seen_q <= 1'b0;
                            if ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH !=
                                 0) && shell_start_fire) begin
                                external_tile_batches_q <= '0;
                                begin state_q <= L_COMPUTE; state_is_idle_or_fault_q <= 1'b0; end
                            end else begin
                                begin state_q <= L_SHELL_START; state_is_idle_or_fault_q <= 1'b0; end
                            end
                        end
                    end

                    L_SHELL_START: begin
                        if (shell_start_fire) begin
                            external_tile_batches_q <= '0;
                            begin state_q <= L_COMPUTE; state_is_idle_or_fault_q <= 1'b0; end
                        end
                    end

                    L_COMPUTE: begin
                        if (shell_done) begin
                            shell_done_seen_q <= 1'b1;
                            begin state_q <= L_DRAIN; state_is_idle_or_fault_q <= 1'b0; end
                        end
                    end

                    L_DRAIN: begin
                        if (tile_drain_complete) begin
                            if (pair_consumer_advance) begin
                                // Keep the exact active tile and its owner.
                                // The first result destination is fully
                                // drained by tile_drain_complete, so the
                                // provider may atomically select context 1
                                // before the second shell launch.
                                active_resident_consumer_q <= 1'b1;
                                shell_done_seen_q <= 1'b0;
                                router_done_seen_q <= 1'b0;
                                external_tile_batches_q <= '0;
                                begin state_q <= L_SHELL_START; state_is_idle_or_fault_q <= 1'b0; end
                            end else if
                               ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
                                streamer_release_fire) begin
                                // G3 co-issues the ownership return with the
                                // exact final-consumer drain certificate.
                                tiles_completed <= tiles_completed + 64'd1;
                                if (compute_last_tile) begin
                                    active_resident_consumer_q <= 1'b0;
                                    if (external_route_q) begin
                                        layer_done <= 1'b1;
                                        begin state_q <= L_IDLE; state_is_idle_or_fault_q <= 1'b1; end
                                    end else begin
                                        begin state_q <= L_EPOCH_SWAP; state_is_idle_or_fault_q <= 1'b0; end
                                    end
                                end else begin
                                    compute_remaining_q <=
                                        compute_remaining_q - OUTPUT_W'(24);
                                    compute_tile_q <= compute_tile_q + 1'b1;
                                    compute_tag_q <= compute_tag_q + 1'b1;
                                    compute_weight_addr_q <=
                                        compute_weight_addr_q +
                                        weight_tile_stride_q;
                                    compute_bias_addr_q <=
                                        compute_bias_addr_q + 64'd96;
                                    active_resident_consumer_q <= 1'b0;
                                    resident_consumers_remaining_q <= '0;
                                    shell_done_seen_q <= 1'b0;
                                    router_done_seen_q <= 1'b0;
                                    begin state_q <= L_WAIT_TILE; state_is_idle_or_fault_q <= 1'b0; end
                                end
                            end else begin
                                // Ready-low is a lossless fallback: retain the
                                // release token in the original FSM state.
                                begin state_q <= L_RELEASE; state_is_idle_or_fault_q <= 1'b0; end
                            end
                        end
                    end

                    L_RELEASE: begin
                        if (streamer_release_fire) begin
                            tiles_completed <= tiles_completed + 64'd1;
                            if (compute_last_tile) begin
                                active_resident_consumer_q <= 1'b0;
                                if (external_route_q) begin
                                    layer_done <= 1'b1;
                                    begin state_q <= L_IDLE; state_is_idle_or_fault_q <= 1'b1; end
                                end else begin
                                    begin state_q <= L_EPOCH_SWAP; state_is_idle_or_fault_q <= 1'b0; end
                                end
                            end else begin
                                compute_remaining_q <=
                                    compute_remaining_q - OUTPUT_W'(24);
                                compute_tile_q <= compute_tile_q + 1'b1;
                                compute_tag_q <= compute_tag_q + 1'b1;
                                compute_weight_addr_q <=
                                    compute_weight_addr_q +
                                    weight_tile_stride_q;
                                compute_bias_addr_q <=
                                    compute_bias_addr_q + 64'd96;
                                active_resident_consumer_q <= 1'b0;
                                resident_consumers_remaining_q <= '0;
                                shell_done_seen_q <= 1'b0;
                                router_done_seen_q <= 1'b0;
                                begin state_q <= L_WAIT_TILE; state_is_idle_or_fault_q <= 1'b0; end
                            end
                        end
                    end

                    L_EPOCH_SWAP: begin
                        if (shell_activation_swap_done) begin
                            layer_done <= 1'b1;
                            begin state_q <= L_IDLE; state_is_idle_or_fault_q <= 1'b1; end
                        end
                    end

                    // A child (including the external shared fabric) may
                    // intentionally park the controller here.  L_FAULT is a
                    // legal sticky state, not an illegal-state local fault.
                    L_FAULT: begin
                        begin state_q <= L_FAULT; state_is_idle_or_fault_q <= 1'b1; end
                    end

                    default: begin
                        fault_q <= 1'b1;
                        endpoint_fault_q <= 1'b1;
                        begin state_q <= L_FAULT; state_is_idle_or_fault_q <= 1'b1; end
                    end
                endcase

                // The raw child cone is intentionally excluded from the
                // broad layer_fault/READY network.  It retains this narrow
                // terminal kill so a child fault coincident with completion
                // cannot expose a one-cycle layer retirement pulse before
                // child_fault_event_q takes global priority next cycle.
                if (child_fault_any)
                    layer_done <= 1'b0;

                // Registered, globally prioritized child-fault transition.
                // child_fault_any never drives state_q directly.
                if (child_fault_event_q) begin
                    fault_q <= 1'b1;
                    if (local_child_fault_event_q)
                        endpoint_fault_q <= 1'b1;
                    descriptor_pending_q <= 1'b0;
                    layer_done <= 1'b0;
                    begin state_q <= L_FAULT; state_is_idle_or_fault_q <= 1'b1; end
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n &&
        (state_is_idle_or_fault_q !== ((state_q == L_IDLE) || (state_q == L_FAULT))))
        $fatal(1, "WLAYER_IDLE_OR_FAULT_FLAG_DRIFT");
    always_ff @(posedge clk) if(rst_n && private_mode_q && private_activation_req_valid && !private_clear_q) begin
        if(((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4) && (shell_private_req_ready !== endpoint_activation_req_ready))
            $fatal(1,"PRIVATE_READY_OWNER_CERTIFICATE");
    end
    always_ff @(posedge clk) if(rst_n && !clear_fire && (STATIC_SHARED_ARRAY != 0)) begin
        if(external_compute_stage_begin_valid || external_compute_start_valid)
            $fatal(1,"STATIC_TF_TOUCHED_SHARED_FABRIC");
    end

    // synthesis translate_off
    logic start_stalled_q;
    logic active_consumer_count_certificate_valid_q;
    logic [1:0] active_consumer_count_certificate_q;
    logic [POSITION_COUNT_W+16*5+6+GROUP_COUNT_W+2+2+2+1+1+
           OUTPUT_TILE_W+OUTPUT_W+64*4+6+1+1+1+1+7+1+2+
           TILE_TAG_W-1:0]
        held_start_q;
    logic external_stalled_q;
    logic [POS_W+OUTPUT_W+TILE_TAG_W+PE_COUNT+
           PE_COUNT*32+PE_COUNT*3+1-1:0] held_external_q;
    logic release_stalled_q;
    logic [TILE_TAG_W-1:0] held_release_tag_q;
    logic [63:0] held_tiles_completed_q;
    logic g3_drain_fallback_q;
    logic router_descriptor_stalled_q;
    logic shell_start_stalled_q;
    logic [TILE_TAG_W-1:0] held_colaunch_tag_q;
    logic [PE_COUNT-1:0] held_colaunch_mask_q;
    logic [POSITION_COUNT_W-1:0] held_colaunch_position_count_q;
    logic [GROUP_COUNT_W-1:0] held_colaunch_group_count_q;
    logic held_colaunch_external_q;
    logic held_colaunch_save_identity_q;
    logic sim_router_issued_q;
    logic sim_shell_issued_q;
    logic publish_launch_pending_q;
    logic [TILE_TAG_W-1:0] held_publish_launch_tag_q;
    logic [PE_COUNT-1:0] held_publish_launch_mask_q;
    logic [GROUP_COUNT_W-1:0] held_publish_launch_groups_q;
    logic p3_tap_sequence_active_q;
    logic [POS_W-1:0] p3_expected_position_q;
    logic [STORE_TILE_W-1:0] p3_expected_tile_q;

    initial begin
        if ((PE_COUNT != 24) || (LANES != 32) || (BW_W != 10) ||
            (BW_BIAS != 32) || (BW_ACC != 48) ||
            (MAX_POSITIONS != 196) || (MAX_CHANNELS != 768) ||
            (MAX_GROUPS > (ENABLE_WINOGRAD_F23 ? 48 : 36)) || (MAX_OUTPUTS != 1000) ||
             (IDENTITY_TILES != 8) || (TILE_CHANNELS != 24) ||
             ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
              (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1)) ||
             ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
              (ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 1)) ||
             ((ENABLE_PAIRED_RESIDENT_CONSUMER_REPLAY != 0) &&
              (ENABLE_PAIRED_RESIDENT_CONSUMER_REPLAY != 1)) ||
             ((ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT != 0) &&
              (ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT != 1)) ||
             ((ENABLE_PAIRED_RESIDENT_CONSUMER_REPLAY != 0) &&
              (ENABLE_RUNTIME_RESIDENT_CONSUMER_COUNT != 0)))
            $fatal(1, "P24_WEIGHTED_LAYER_STATIC_CONTRACT");
    end

    property weighted_clear_is_safe_p;
        @(posedge clk) disable iff (!rst_n)
        clear_fire |-> (shell_clear_state_safe && shell_clear_admit_q);
    endproperty
    assert property (weighted_clear_is_safe_p)
        else $fatal(1, "P24_WEIGHTED_CLEAR_WITHOUT_SAFE_CERTIFICATE");

    property weighted_clear_consumes_certificate_p;
        @(posedge clk) disable iff (!rst_n)
        clear_fire |=> !shell_clear_admit_q;
    endproperty
    assert property (weighted_clear_consumes_certificate_p)
        else $fatal(1, "P24_WEIGHTED_CLEAR_CERTIFICATE_NOT_CONSUMED");

    property weighted_clear_excludes_start_p;
        @(posedge clk) disable iff (!rst_n)
        clear_fire |-> !start_fire;
    endproperty
    assert property (weighted_clear_excludes_start_p)
        else $fatal(1, "P24_WEIGHTED_CLEAR_START_COLLISION");

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            start_stalled_q <= 1'b0;
            held_start_q <= '0;
            active_consumer_count_certificate_valid_q <= 1'b0;
            active_consumer_count_certificate_q <= 2'd1;
            external_stalled_q <= 1'b0;
            held_external_q <= '0;
            release_stalled_q <= 1'b0;
            held_release_tag_q <= '0;
            held_tiles_completed_q <= '0;
            g3_drain_fallback_q <= 1'b0;
            router_descriptor_stalled_q <= 1'b0;
            shell_start_stalled_q <= 1'b0;
            held_colaunch_tag_q <= '0;
            held_colaunch_mask_q <= '0;
            held_colaunch_position_count_q <= '0;
            held_colaunch_group_count_q <= '0;
            held_colaunch_external_q <= 1'b0;
            held_colaunch_save_identity_q <= 1'b0;
            sim_router_issued_q <= 1'b0;
            sim_shell_issued_q <= 1'b0;
            publish_launch_pending_q <= 1'b0;
            held_publish_launch_tag_q <= '0;
            held_publish_launch_mask_q <= '0;
            held_publish_launch_groups_q <= '0;
            p3_tap_sequence_active_q <= 1'b0;
            p3_expected_position_q <= '0;
            p3_expected_tile_q <= '0;
        end else begin
            if (start_fire) begin
                p3_tap_sequence_active_q <=
                    (layer_program_index == 7'd3);
                p3_expected_position_q <= '0;
                p3_expected_tile_q <=
                    STORE_TILE_W'(layer_output_tile_base);
                if (layer_residual_add &&
                    !requested_identity_context_valid_c)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_RESIDUAL_WITHOUT_CONTEXT");
            end
            if ((identity0_wr_valid && identity1_wr_valid) ||
                (identity0_rd_req_valid && identity1_rd_req_valid) ||
                (identity0_rd_rsp_ready && identity1_rd_rsp_ready))
                $fatal(1, "P24_WEIGHTED_LAYER_IDENTITY_DOUBLE_SELECT");
            if (p3_activation_write_fire) begin
                if (!p3_tap_sequence_active_q ||
                    !p3_program_captured_c ||
                    !router_activation_wr_valid ||
                    !router_activation_wr_ready)
                    $fatal(1, "P24_WEIGHTED_LAYER_P3_TAP_NOT_INTERNAL_FIRE");
                if ((p3_activation_write_context !== context_slot_q) ||
                    (p3_activation_write_position !==
                     router_activation_wr_position) ||
                    (p3_activation_write_tile !==
                     router_activation_wr_tile) ||
                    (p3_activation_write_valid_lanes !==
                     router_activation_wr_valid_lanes) ||
                    (p3_activation_write_data !==
                     router_activation_wr_spike))
                    $fatal(1, "P24_WEIGHTED_LAYER_P3_TAP_PAYLOAD");
                if ((p3_activation_write_position !==
                     p3_expected_position_q) ||
                    (p3_activation_write_tile !== p3_expected_tile_q))
                    $fatal(1, "P24_WEIGHTED_LAYER_P3_TAP_NOT_TILE_MAJOR");
                if (p3_expected_position_q ==
                    POS_W'(position_count_q - 1'b1)) begin
                    p3_expected_position_q <= '0;
                    p3_expected_tile_q <= p3_expected_tile_q + 1'b1;
                end else begin
                    p3_expected_position_q <=
                        p3_expected_position_q + 1'b1;
                end
            end
            if (active_consumer_count_certificate_valid_q && layer_busy &&
                (resident_consumer_count_q !==
                 active_consumer_count_certificate_q))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_ACTIVE_CONSUMER_COUNT_MUTATED");
            if (start_fire) begin
                active_consumer_count_certificate_valid_q <= 1'b1;
                active_consumer_count_certificate_q <=
                    requested_resident_consumer_count_c;
            end
            if (publish_launch_pending_q &&
                (!streamer_active_valid ||
                 (streamer_active_tile_tag !=
                  held_publish_launch_tag_q) ||
                 (streamer_active_pe_mask !=
                  held_publish_launch_mask_q) ||
                 (streamer_active_group_count !=
                  held_publish_launch_groups_q)))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_PUBLICATION_LAUNCH_LOST_OWNERSHIP");
            publish_launch_pending_q <= tile_publish_cert &&
                (router_descriptor_fire || shell_start_fire);
            if (tile_publish_cert &&
                (router_descriptor_fire || shell_start_fire)) begin
                held_publish_launch_tag_q <= streamer_publish_tile_tag;
                held_publish_launch_mask_q <= streamer_publish_pe_mask;
                held_publish_launch_groups_q <=
                    streamer_publish_group_count;
            end
            if ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
                tile_publish_cert && (state_q != L_WAIT_TILE))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_PUBLICATION_OUTSIDE_WAIT");
            if (tile_publish_cert && shell_weight_req_valid)
                $fatal(1,
                    "P24_WEIGHTED_LAYER_REPLAY_ON_PUBLICATION_CYCLE");

            if (router_descriptor_stalled_q && !layer_fault &&
                (!router_descriptor_valid ||
                 (compute_tag_q != held_colaunch_tag_q) ||
                 (position_count_q != held_colaunch_position_count_q) ||
                 (save_identity_q != held_colaunch_save_identity_q)))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_ROUTER_DESC_CHANGED_WHILE_STALLED");
            router_descriptor_stalled_q <= router_descriptor_valid &&
                !router_descriptor_ready && !layer_fault;
            if (router_descriptor_valid && !router_descriptor_ready &&
                !layer_fault) begin
                held_colaunch_tag_q <= compute_tag_q;
                held_colaunch_position_count_q <= position_count_q;
                held_colaunch_save_identity_q <= save_identity_q;
            end

            if (shell_start_stalled_q && !layer_fault &&
                (!shell_start_valid ||
                 (compute_tag_q != held_colaunch_tag_q) ||
                 (compute_expected_mask != held_colaunch_mask_q) ||
                 (position_count_q != held_colaunch_position_count_q) ||
                 (group_count_q != held_colaunch_group_count_q) ||
                 (external_route_q != held_colaunch_external_q)))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_SHELL_START_CHANGED_WHILE_STALLED");
            shell_start_stalled_q <= shell_start_valid &&
                !shell_start_ready && !layer_fault;
            if (shell_start_valid && !shell_start_ready && !layer_fault) begin
                held_colaunch_tag_q <= compute_tag_q;
                held_colaunch_mask_q <= compute_expected_mask;
                held_colaunch_position_count_q <= position_count_q;
                held_colaunch_group_count_q <= group_count_q;
                held_colaunch_external_q <= external_route_q;
            end

            if (start_fire) begin
                sim_router_issued_q <= 1'b0;
                sim_shell_issued_q <= 1'b0;
            end
            if (pair_consumer_advance)
                sim_shell_issued_q <= 1'b0;
            if ((resident_consumer_count_q > 2'd1) &&
                (state_q == L_DRAIN) && tile_drain_complete &&
                (resident_consumers_remaining_q == 2'd0))
                $fatal(1,
                    "P24_WEIGHTED_PAIRED_DRAIN_WITHOUT_RESIDENT_LEASE");
            if ((resident_consumer_count_q > 2'd1) &&
                streamer_release_fire &&
                (resident_consumers_remaining_q != 2'd1))
                $fatal(1,
                    "P24_WEIGHTED_PAIRED_RELEASE_BEFORE_FINAL_REFERENCE");
            if (router_descriptor_fire) begin
                if (external_route_q)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_EXTERNAL_ROUTER_DESCRIPTOR");
                if (sim_router_issued_q)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_DUPLICATE_ROUTER_DESCRIPTOR");
                if (((state_q == L_WAIT_TILE) ||
                     (state_q == L_ROUTER_DESC)) &&
                    (ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH != 0) &&
                    !tile_resident_cert)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_EARLY_ROUTER_WITHOUT_CERTIFICATE");
                sim_router_issued_q <= 1'b1;
            end
            if (shell_start_fire) begin
                if (sim_shell_issued_q)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_DUPLICATE_SHELL_START");
                if (!external_route_q &&
                    !(sim_router_issued_q || router_descriptor_fire))
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_SHELL_PRECEDED_ROUTER");
                if (((state_q == L_WAIT_TILE) ||
                     (state_q == L_ROUTER_DESC)) && !tile_resident_cert)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_EARLY_SHELL_WITHOUT_CERTIFICATE");
                sim_shell_issued_q <= 1'b1;
            end
            if ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH == 0) &&
                (state_q == L_WAIT_TILE) && router_descriptor_fire)
                $fatal(1,
                    "P24_WEIGHTED_LAYER_DISABLED_WAIT_ROUTER_HANDSHAKE");
            if ((ENABLE_G3_RESIDENT_VALID_CONSUMER_COLAUNCH == 0) &&
                ((state_q == L_WAIT_TILE) ||
                 (state_q == L_ROUTER_DESC)) && shell_start_fire)
                $fatal(1,
                    "P24_WEIGHTED_LAYER_DISABLED_EARLY_SHELL_HANDSHAKE");
            if (streamer_release_fire) begin
                if (!sim_shell_issued_q)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_RELEASE_WITHOUT_SHELL_START");
                if (!external_route_q && !sim_router_issued_q)
                    $fatal(1,
                        "P24_WEIGHTED_LAYER_RELEASE_WITHOUT_ROUTER_DESCRIPTOR");
                sim_router_issued_q <= 1'b0;
                sim_shell_issued_q <= 1'b0;
            end

            if (release_stalled_q && !layer_fault &&
                (!streamer_release_valid ||
                 (compute_tag_q != held_release_tag_q) ||
                 (tiles_completed != held_tiles_completed_q)))
                $fatal(1, "P24_WEIGHTED_LAYER_RELEASE_CHANGED_WHILE_STALLED");
            release_stalled_q <= streamer_release_valid &&
                                 !streamer_release_ready && !layer_fault;
            if (streamer_release_valid && !streamer_release_ready &&
                !layer_fault) begin
                held_release_tag_q <= compute_tag_q;
                held_tiles_completed_q <= tiles_completed;
            end
            if (g3_drain_fallback_q && !layer_fault &&
                (state_q != L_RELEASE))
                $fatal(1, "P24_WEIGHTED_LAYER_G3_FALLBACK_LOST_TOKEN");
            g3_drain_fallback_q <=
                (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
                (state_q == L_DRAIN) && tile_drain_complete &&
                streamer_release_valid && !streamer_release_ready &&
                !layer_fault;

            if (start_stalled_q &&
                ({layer_position_count, layer_in_h, layer_in_w,
                  layer_out_h, layer_out_w, layer_in_channels,
                  layer_in_channel_shift, layer_group_count,
                  layer_kernel_size, layer_stride, layer_padding,
                  layer_linear_mode, layer_depthwise,
                  layer_output_tile_base, layer_output_channels,
                  layer_weight_payload_base, layer_bias_payload_base,
                  layer_weight_legacy_base,
                  layer_bias_base_row, layer_output_shift,
                  layer_residual_add, layer_save_identity,
                  layer_external_route, layer_external_activation_source,
                  layer_program_index, layer_context_slot,
                  requested_resident_consumer_count_c,
                  layer_tile_tag_base} !== held_start_q))
                $fatal(1, "P24_WEIGHTED_LAYER_START_CHANGED_WHILE_STALLED");
            start_stalled_q <= layer_start_valid && !layer_start_ready;
            if (layer_start_valid && !layer_start_ready)
                held_start_q <= {
                    layer_position_count, layer_in_h, layer_in_w,
                    layer_out_h, layer_out_w, layer_in_channels,
                    layer_in_channel_shift, layer_group_count,
                    layer_kernel_size, layer_stride, layer_padding,
                    layer_linear_mode, layer_depthwise,
                    layer_output_tile_base, layer_output_channels,
                    layer_weight_payload_base, layer_bias_payload_base,
                    layer_weight_legacy_base,
                    layer_bias_base_row, layer_output_shift,
                    layer_residual_add, layer_save_identity,
                    layer_external_route,
                    layer_external_activation_source,
                    layer_program_index, layer_context_slot,
                    requested_resident_consumer_count_c,
                    layer_tile_tag_base
                };

            if (external_stalled_q &&
                ((!external_batch_valid) ||
                 ({external_batch_position, external_batch_output_base,
                   external_batch_tile_tag, external_batch_pe_mask,
                   external_batch_value_q6, external_batch_spike_q0,
                   external_batch_resident_consumer} !==
                  held_external_q)))
                $fatal(1, "P24_WEIGHTED_LAYER_EXTERNAL_CHANGED_WHILE_STALLED");
            external_stalled_q <= external_batch_valid &&
                                  !external_batch_ready;
            if (external_batch_valid && !external_batch_ready)
                held_external_q <= {
                    external_batch_position, external_batch_output_base,
                    external_batch_tile_tag, external_batch_pe_mask,
                    external_batch_value_q6, external_batch_spike_q0,
                    external_batch_resident_consumer
                };

            if (descriptor_fire &&
                !((descriptor_output_count == OUTPUT_COUNT_W'(24)) ||
                  (descriptor_output_count == OUTPUT_COUNT_W'(16)) ||
                  (descriptor_output_count == OUTPUT_COUNT_W'(8))))
                $fatal(1, "P24_WEIGHTED_LAYER_UNSUPPORTED_TAIL");
            if (shell_start_valid && shell_start_ready &&
                !tile_resident_cert)
                $fatal(1, "P24_WEIGHTED_LAYER_START_WITHOUT_LOCAL_WEIGHT");
            if (shell_weight_req_valid &&
                (!streamer_active_valid ||
                 (streamer_active_tile_tag != compute_tag_q)))
                $fatal(1, "P24_WEIGHTED_LAYER_DEMAND_WEIGHT_ESCAPE");
            // In the shared-P24 architecture shell_busy is truthful for the
            // physical resource even while Conv owns it.  Only apply this
            // Transformer-local invariant while this weighted layer is active.
            if (layer_busy && shell_busy && !activation_active_valid &&
                !external_activation_source_q)
                $fatal(1, "P24_WEIGHTED_LAYER_NONRESIDENT_ACTIVATION");
            if (router_activation_wr_valid && router_activation_wr_ready &&
                (!shell_activation_wr_ready || !shell_activation_wr_valid ||
                 shell_activation_swap_valid))
                $fatal(1, "ZCU102_RESIDENT_WRITE_CERTIFICATE_BROKEN");
            if (preload_activation_wr_valid &&
                preload_activation_wr_ready && layer_busy)
                $fatal(1, "P24_WEIGHTED_LAYER_PRELOAD_DURING_COMPUTE");
            if (start_fire && preload_activation_wr_valid &&
                !(preload_activation_wr_ready &&
                  shell_activation_wr_valid &&
                  shell_activation_wr_ready))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_START_PRELOAD_WRITE_DROPPED");
            if (start_fire && preload_activation_swap_valid &&
                preload_activation_swap_ready)
                $fatal(1,
                    "P24_WEIGHTED_LAYER_START_PRELOAD_SWAP_COLLISION");
            if ((state_q == L_IDLE) && !layer_busy &&
                preload_activation_wr_valid &&
                preload_activation_swap_valid &&
                (preload_activation_wr_ready ||
                 shell_activation_wr_valid))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_PRELOAD_SWAP_PRIORITY");
            if (epoch_swap_release_cert_q && !layer_fault &&
                (state_q != L_EPOCH_SWAP))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_EPOCH_SWAP_CERT_STATE");
            if (preload_swap_pending_q && !layer_fault &&
                (state_q != L_IDLE))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_PRELOAD_SWAP_CERT_STATE");
            if (shell_activation_swap_valid &&
                !(epoch_swap_release_cert_q || preload_swap_pending_q))
                $fatal(1,
                    "P24_WEIGHTED_LAYER_SWAP_WITHOUT_CERTIFICATE");
            if (streamer_release_valid && streamer_release_ready &&
                (!join_quiescent || !router_quiescent || shell_busy))
                $fatal(1, "P24_WEIGHTED_LAYER_RELEASE_BEFORE_DRAIN");
            if ((state_q == L_DRAIN) && streamer_release_fire &&
                ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED == 0) ||
                 !tile_drain_complete))
                $fatal(1, "P24_WEIGHTED_LAYER_G3_RELEASE_WITHOUT_CERTIFICATE");
            if (internal_swap_valid &&
                (!join_quiescent || !router_quiescent ||
                 shell_busy || streamer_busy))
                $fatal(1, "P24_WEIGHTED_LAYER_SWAP_BEFORE_FULL_DRAIN");
            if (external_route_q &&
                (save_identity_q || router_descriptor_valid ||
                 router_activation_wr_valid ||
                 router_identity_wr_valid || internal_swap_valid))
                $fatal(1, "P24_WEIGHTED_LAYER_EXTERNAL_ROUTE_SIDE_EFFECT");
            if (layer_done &&
                (layer_fault || layer_busy ||
                 (!external_route_q && !activation_active_valid)))
                $fatal(1, "P24_WEIGHTED_LAYER_INVALID_DONE");
            if (legacy_demand_ddr_requests != 0)
                $fatal(1, "P24_WEIGHTED_LAYER_LEGACY_DDR_NONZERO");
        end
    end
    // synthesis translate_on
`endif
endmodule
