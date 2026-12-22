`timescale 1ns/1ps

// Resident-activation local replay shell.
//
// Data path:
//   external whole-record writes -> epoch-banked activation store
//   activation store -> ordered activation provider -> local replay operator
//   external compact weight replay provider -> local replay operator
//
// The shell deliberately has no AXI or DDR interface.  A single external
// start handshake atomically captures one descriptor.  The shell then commits
// that descriptor to the activation provider before starting the operator, so
// no activation request can observe a partially installed configuration.
module v5_p24_activation_replay_shell #(
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_DUAL_POSITION = 1,
    parameter integer PRIVATE_SPATIAL_LANES = 1,
    parameter integer ENABLE_PRIVATE_READY_CERTIFICATE = 0,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer TILE_CHANNELS = 24,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_CHANNELS = 768,
    parameter integer MAX_GROUPS = 36,
    parameter integer MAX_OUTPUTS = 1000,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 48,
    parameter integer TILE_TAG_W = 16,
    parameter integer PROVIDER_QUEUE_DEPTH = 8,
    parameter integer RESULT_FIFO_DEPTH = 12,
    parameter integer BROADCAST_GROUP_SIZE = 4,
    // When set, the unique replay operator lives outside this shell (the
    // shared Conv/Transformer compute fabric).  The activation store,
    // provider and descriptor FSM remain resident here.
    parameter integer USE_EXTERNAL_COMPUTE = 0,
    parameter integer EXTERNAL_GROUP_W = 7,
    // G2 Exact Event-Support Scheduling.  The resident activation store
    // builds a lossless 32-channel support synopsis at write time.  Linear
    // replay may consume that synopsis to omit only provably-zero groups.
    parameter integer ENABLE_EXACT_EVENT_SUPPORT = 0,
    parameter integer ENABLE_BRAM_EVENT_SUPPORT = 1,
    parameter integer MIN_EVENT_SUPPORT_GROUPS = 2,
    parameter integer MIN_PRIVATE_EVENT_SUPPORT_GROUPS = MIN_EVENT_SUPPORT_GROUPS,
    parameter integer MAX_EVENT_SUPPORT_GROUPS = MAX_GROUPS,
    parameter integer EVENT_SUPPORT_POSITIONS = MAX_POSITIONS,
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
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter integer STORE_TILE_W =
        (STORE_TILES <= 1) ? 1 : $clog2(STORE_TILES),
    parameter integer STORE_ADDR_W =
        (MAX_POSITIONS * STORE_TILES <= 1) ? 1 :
        $clog2(MAX_POSITIONS * STORE_TILES),
    // Opt-in: the owner supplies a separate shared response READY.
    parameter integer ENABLE_SHARED_READY_PARTITION = 0,
    parameter integer ENABLE_SHARED_REQUEST_PARTITION = 0,
    parameter integer STATIC_SHARED_ARRAY = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  tri0 cfg_private_linear,
    output wire [383:0] private_parallel_spikes,
    output wire private_parallel_req_ready,
    input tri0 private_parallel_rsp_ready,
    // Campaign-stable scope selector; unconnected standalone instances keep196.
    input  tri1 tf_support_full_positions,

    // Safe synchronous clear.  clear must be held until clear_ready; resident
    // activation epochs intentionally survive this operation.
    input  logic clear,
    output logic clear_ready,

    // Whole P24 activation-record write into the inactive epoch.
    input  logic activation_wr_valid,
    output logic activation_wr_ready,
    input  logic [POS_W-1:0] activation_wr_position,
    input  logic [STORE_TILE_W-1:0] activation_wr_tile,
    input  logic [4:0] activation_wr_valid_lanes,
    input  logic [TILE_CHANNELS*3-1:0] activation_wr_data,

    // Atomically publish the fully written inactive epoch.
    input  logic activation_swap_valid,
    output logic activation_swap_ready,
    output logic activation_swap_done,
    output logic activation_active_valid,
    output logic activation_active_epoch,
    output logic activation_write_epoch,

    // Atomic descriptor/start command.
    input  logic start_valid,
    output logic start_ready,
    input  logic [POSITION_COUNT_W-1:0] cfg_position_count,
    input  logic [15:0] cfg_in_h,
    input  logic [15:0] cfg_in_w,
    input  logic [15:0] cfg_out_h,
    input  logic [15:0] cfg_out_w,
    input  logic [15:0] cfg_in_channels,
    input  logic [5:0] cfg_in_channel_shift,
    input  logic [GROUP_COUNT_W-1:0] cfg_group_count,
    input  logic [1:0] cfg_kernel_size,
    input  logic [1:0] cfg_stride,
    input  logic [1:0] cfg_padding,
    input  logic cfg_linear_mode,
    input  logic cfg_depthwise,
    input logic cfg_winograd_f23,
    input  logic cfg_external_activation_source,
    input  logic [CHANNEL_W-1:0] cfg_output_channel_base,
    input  logic [PE_COUNT-1:0] cfg_pe_mask,
    input  logic [OUTPUT_W-1:0] cfg_output_base,
    input  logic [TILE_TAG_W-1:0] cfg_tile_tag,

    output logic busy,
    output logic done,
    output logic fault,
    // Fault exported to the shared-fabric endpoint.  In external-compute
    // mode this cone contains only shell/provider/protocol faults and has no
    // dependency on external_compute_fault, preventing fault feedback.
    output logic local_endpoint_fault,

    // Optional ordered activation source.  The source_ready level means that
    // the external provider has already committed the descriptor needed by
    // this replay.  Requests and responses are selected atomically from the
    // captured descriptor; the inactive source never observes a handshake.
    input  logic external_activation_source_ready,
    output logic external_activation_cfg_valid,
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

    // Compact weight replay remains an external local ready/valid interface.
    output logic weight_replay_req_valid,
    input  logic weight_replay_req_ready,
    output logic [GROUP_ADDR_W-1:0] weight_replay_req_group,
    input  logic weight_replay_rsp_valid,
    output logic weight_replay_rsp_ready,
    input  logic [PE_COUNT*LANES*BW_W-1:0] weight_replay_rsp_weight,
    input  logic [PE_COUNT*BW_BIAS-1:0] weight_replay_rsp_bias,
    input  logic [PE_COUNT-1:0] weight_replay_rsp_pe_mask,
    input  logic [GROUP_ADDR_W-1:0] weight_replay_rsp_group,
    input  logic weight_replay_rsp_last_group,
    input  logic [TILE_TAG_W-1:0] weight_replay_rsp_tile_tag,

    // Optional external replay-operator endpoint.  Transformer group fields
    // are zero-extended from the local six-bit ABI to the shared fabric's
    // seven-bit ABI; request groups are range-checked before being narrowed.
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
    output logic [POS_W-1:0] external_compute_activation_rsp_position,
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

    output logic result_valid,
    input  logic result_ready,
    output logic [POS_W-1:0] result_position,
    output logic [OUTPUT_W-1:0] result_output_base,
    output logic [TILE_TAG_W-1:0] result_tile_tag,
    output logic [PE_COUNT-1:0] result_pe_mask,
    output logic [PE_COUNT*BW_ACC-1:0] result_acc,

    // Shell, provider and operator accounting.
    output logic [63:0] activation_write_records,
    output logic [63:0] activation_epoch_swaps,
    output logic [63:0] accepted_descriptors,
    output logic [63:0] provider_config_commits,
    output logic [63:0] operator_start_commits,
    output logic [63:0] provider_accepted_requests,
    output logic [63:0] provider_retired_responses,
    output logic [63:0] provider_physical_reads,
    output logic [63:0] provider_dual_read_cycles,
    output logic [63:0] provider_same_parity_conflicts,
    output logic [63:0] provider_queue_full_stalls,
    output logic [63:0] run_cycles,
    output logic [63:0] activation_requests,
    output logic [63:0] weight_replay_requests,
    output logic [63:0] joined_replay_groups,
    output logic [63:0] scalar_equivalent_groups,
    output logic [63:0] result_batches,
    output logic [63:0] source_join_wait_cycles,
    output logic [63:0] result_backpressure_cycles,
    // Append the optional certificate to preserve existing named/positional ports.
    input tri0 shared_activation_rsp_ready_certificate,
    input tri0 shared_activation_req_valid_certificate,
    input tri0 [POS_W-1:0] shared_activation_req_position_certificate,
    input tri0 [GROUP_ADDR_W-1:0] shared_activation_req_group_certificate
);
    localparam integer PE_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1);
    localparam integer EXPECTED_GROUP_MAX =
        (MAX_CHANNELS * 9 + LANES - 1) / LANES;
    localparam integer EXPECTED_GROUP_W =
        (EXPECTED_GROUP_MAX <= 1) ? 1 : $clog2(EXPECTED_GROUP_MAX + 1);
    localparam integer DESCRIPTOR_CHECK_COUNT = 12;

    typedef enum logic [3:0] {
        S_IDLE,
        S_DESCRIPTOR_ARITH,
        S_DESCRIPTOR_CHECK,
        S_DESCRIPTOR_REDUCE,
        S_DESCRIPTOR_DECIDE,
        S_PROVIDER_CFG,
        S_OPERATOR_START,
        S_RUN,
        S_FAULT
    } shell_state_t;

    (* fsm_encoding = "one_hot" *) shell_state_t state_q;
    logic shell_fault_q;
    logic shell_local_fault_q;
    logic local_child_fault_event;
    logic clear_fire;
    // The provider contains a large amount of local replay/control state.
    // Commit its synchronous clear through a local register so the global
    // fault/clear-ready network cannot drive those reset pins combinationally
    // across the shared P24 fabric.  The shell controller and operator retain
    // the original clear_fire timing; only clear/fault recovery gains a cycle.
    (* keep = "true", shreg_extract = "no", max_fanout = 32 *)
    logic provider_clear_q;
    logic start_fire;
    logic descriptor_ok_q;
    logic [DESCRIPTOR_CHECK_COUNT-1:0] descriptor_checks_q;
    logic [2*POS_W-1:0] descriptor_outputs_comb;
    logic [2*POS_W-1:0] descriptor_outputs_q;
    logic [EXPECTED_GROUP_W-1:0] expected_groups_comb;
    logic [EXPECTED_GROUP_W-1:0] expected_groups_q;
    logic kernel_valid_comb;
    logic kernel_valid_q;
    logic [PE_COUNT_W-1:0] active_pe_count_comb;
    logic [PE_COUNT_W-1:0] active_pe_count_q;
    logic provider_cfg_commit_event_q;
    logic operator_start_commit_event_q;
    logic operator_done_event_q;
    logic provider_fault_event_q;
    logic operator_fault_event_q;
    logic response_metadata_fault_event_q;
    logic response_metadata_fault_live;
    logic selected_provider_cfg_fire;
    logic activation_source_configured_q;
    logic external_activation_cfg_issued_q;
    logic [1:0] descriptor_cfg_commits_q;

    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic [POS_W-1:0] legacy_provider_rsp_position;
    logic [191:0] provider_winograd_spike;
    logic dual_position_mode;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 32 *)
    logic private_parallel_mode;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 8 *)
    logic private_parallel_ctrl_q;
    always_ff @(posedge clk)begin
        if(!rst_n||clear)begin
            private_parallel_mode<=0;
            private_parallel_ctrl_q<=0;
        end else if(start_fire)begin
            private_parallel_mode<=((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4)&&cfg_private_linear;
            private_parallel_ctrl_q<=((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4)&&cfg_private_linear;
        end
    end
    // Localize the depthwise mode at the resident-store request boundary.
    // The original shell-wide depthwise_q fanout reached the BRAM ENBWREN
    // cone through a long mode mux. This one-bit operation register is loaded
    // with the accepted descriptor and is used only by the DW9 store path;
    // it adds no protocol cycle because store requests begin after descriptor
    // validation and provider configuration.
    (* keep = "true", max_fanout = 4 *)
    logic store_dw9_mode_q;
    (* max_fanout = 4 *)
    logic store_winograd_f23_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            store_dw9_mode_q <= 1'b0;
            store_winograd_f23_q <= 1'b0;
        end else if (start_fire) begin
            store_dw9_mode_q <= (TF_DW_TAPS_PER_PE == 9) && cfg_depthwise;
            store_winograd_f23_q <= (ENABLE_WINOGRAD_F23 != 0) && cfg_winograd_f23;
        end
    end
    logic dual_rd0_valid_q,dual_rd1_valid_q;
    logic [STORE_ADDR_W-1:0] dual_rd0_addr_q,dual_rd1_addr_q;
    wire legacy_rd0_ready,legacy_rd1_ready;
    logic store_rd2_req_ready,store_rd2_rsp_valid,store_rd3_req_ready,store_rd3_rsp_valid;
    logic [STORE_ADDR_W-1:0] store_rd2_rsp_addr,store_rd3_rsp_addr;
    logic [71:0] store_rd2_rsp_data,store_rd3_rsp_data;
    logic [95:0] companion_spike;
    logic [191:0] f23_only_spike;
    wire [STORE_ADDR_W-1:0] legacy_physical_addr0;
    wire [STORE_ADDR_W-1:0] legacy_physical_addr1;
    wire [STORE_ADDR_W-1:0] legacy_logical_rsp0;
    wire [STORE_ADDR_W-1:0] legacy_logical_rsp1;
    logic [POS_W-1:0] legacy_compact_rsp_position;

    // The existing transformed-activation payload is idle in linear mode;
    // E1 carries the exact companion spike vector in its low 96 bits.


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
    (* max_fanout = 16 *) logic winograd_f23_q;
    logic [4:0] provider_winograd_component;
    logic external_activation_source_q;
    logic [CHANNEL_W-1:0] output_channel_base_q;
    logic [PE_COUNT-1:0] pe_mask_q;
    logic [OUTPUT_W-1:0] output_base_q;
    logic [TILE_TAG_W-1:0] tile_tag_q;

    logic store_wr_valid;
    logic store_wr_ready;
    logic store_swap_valid;
    logic store_swap_ready;
    logic store_swap_done;

    logic store_rd0_req_valid;
    logic store_rd0_req_ready;
    logic [STORE_ADDR_W-1:0] store_rd0_req_addr;
    logic store_rd0_rsp_valid;
    logic store_rd0_rsp_ready;
    logic [STORE_ADDR_W-1:0] store_rd0_rsp_addr;
    logic [TILE_CHANNELS*3-1:0] store_rd0_rsp_data;
    logic store_rd1_req_valid;
    logic store_rd1_req_ready;
    logic [STORE_ADDR_W-1:0] store_rd1_req_addr;
    logic store_rd1_rsp_valid;
    logic store_rd1_rsp_ready;
    logic [STORE_ADDR_W-1:0] store_rd1_rsp_addr;
    logic [TILE_CHANNELS*3-1:0] store_rd1_rsp_data;
    logic [POS_W-1:0] store_support_query_position;
    logic [MAX_GROUPS-1:0] store_support_query_mask;
    logic store_support_query_valid;

    logic support_mask_stream_active_q;
    logic [POS_W-1:0] support_mask_position_q;
    logic support_mask_eligible;
    logic support_mask_exact_eligible;
    logic support_mask_valid;
    logic support_mask_ready;
    logic support_mask_fire;
    logic [MAX_GROUPS-1:0] support_mask_bits;

    logic provider_cfg_valid;
    logic provider_cfg_ready;
    logic provider_busy;
    logic provider_fault;
    logic provider_req_valid;
    logic provider_req_ready;
    logic [POS_W-1:0] provider_req_position;
    logic [GROUP_ADDR_W-1:0] provider_req_group;
    logic provider_rsp_valid;
    logic provider_rsp_ready;
    logic [POS_W-1:0] provider_rsp_position;
    logic [GROUP_ADDR_W-1:0] provider_rsp_group;
    logic [LANES*3-1:0] provider_shared_spike;
    logic [LANES-1:0] provider_shared_lane_valid;
    logic [PE_COUNT*TF_DW_TAPS_PER_PE*3-1:0] provider_dw_spike;
    logic [PE_COUNT*LANES-1:0] provider_dw_lane_valid;
    logic provider_rsp_depthwise;
    logic [PE_COUNT*TF_DW_TAPS_PER_PE*3-1:0] external_dw_spike_wide,legacy_dw_spike_wide;
    logic [63:0] provider_physical_reads_raw;
    logic [63:0] provider_physical_reads_base_q;

    logic operator_activation_req_valid;
    logic operator_activation_req_ready;
    logic [POS_W-1:0] operator_activation_req_position;
    logic [GROUP_ADDR_W-1:0] operator_activation_req_group;
    logic operator_activation_rsp_valid;
    logic operator_activation_rsp_ready;
    logic [POS_W-1:0] operator_activation_rsp_position;
    logic [GROUP_ADDR_W-1:0] operator_activation_rsp_group;
    logic [LANES*3-1:0] operator_activation_rsp_spike;
    logic [LANES-1:0] operator_activation_rsp_lane_valid;
    logic [PE_COUNT*TF_DW_TAPS_PER_PE*3-1:0] operator_activation_rsp_dw_spike;
    logic [PE_COUNT*LANES-1:0]
        operator_activation_rsp_pe_lane_valid;
    logic external_activation_rsp_fire;
    // Terminate the external activation source's response-valid/fault cone at
    // a local one-entry metadata wall.  Payload is sampled unconditionally so
    // the wide response bus does not acquire a clock-enable mux; check_valid
    // alone qualifies the sample one cycle later.  Consecutive responses are
    // still checked at II=1.
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic external_rsp_check_valid_q;
    logic [POS_W-1:0] external_rsp_check_position_q;
    logic [GROUP_ADDR_W-1:0] external_rsp_check_group_q;
    logic external_rsp_check_depthwise_q;
    logic external_rsp_check_fault_live;
    // These cursors are local protocol state.  Prevent clear/advance from
    // becoming long CE/reset routes across the activation-store floorplan.
    (* extract_reset = "no", extract_enable = "no" *)
    logic [POS_W-1:0] external_rsp_expected_position_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [GROUP_ADDR_W-1:0] external_rsp_expected_group_q;

    logic operator_start_valid;
    logic operator_start_ready;
    logic operator_busy;
    logic operator_done;
    logic operator_fault;

    function automatic logic contiguous_low_mask(
        input logic [PE_COUNT-1:0] mask
    );
        logic zero_seen;
        logic ok;
        integer index;
        begin
            zero_seen = 1'b0;
            ok = (mask != '0);
            for (index = 0; index < PE_COUNT; index = index + 1) begin
                if (!mask[index])
                    zero_seen = 1'b1;
                else if (zero_seen)
                    ok = 1'b0;
            end
            contiguous_low_mask = ok;
        end
    endfunction

    integer arithmetic_index;
    always_comb begin
        // Arithmetic is deliberately isolated from all descriptor comparisons.
        // MAX_POSITIONS bounds each legal dimension, so only POS_W low bits
        // participate in the product; explicit range checks reject truncation.
        descriptor_outputs_comb = out_h_q[POS_W-1:0] *
                                  out_w_q[POS_W-1:0];
        expected_groups_comb = '0;
        kernel_valid_comb = 1'b0;
        if (depthwise_q) begin
            if (kernel_size_q == 2'd3) begin
                expected_groups_comb = EXPECTED_GROUP_W'((TF_DW_TAPS_PER_PE == 9) ? 1 : 5);
                kernel_valid_comb = 1'b1;
            end else if (kernel_size_q == 2'd2) begin
                expected_groups_comb = EXPECTED_GROUP_W'(25);
                kernel_valid_comb = 1'b1;
            end
        end else begin
            if (linear_mode_q || (kernel_size_q == 2'd1)) begin
                expected_groups_comb = EXPECTED_GROUP_W'(
                    (integer'(in_channels_q) + LANES - 1) / LANES);
                kernel_valid_comb = 1'b1;
            end else if (kernel_size_q == 2'd3) begin
                expected_groups_comb = EXPECTED_GROUP_W'(
                    (integer'(in_channels_q) * (winograd_f23_q ? 12 : 9) + LANES - 1) / LANES);
                kernel_valid_comb = 1'b1;
            end
        end

        active_pe_count_comb = '0;
        for (arithmetic_index = 0;
             arithmetic_index < PE_COUNT;
             arithmetic_index = arithmetic_index + 1)
            active_pe_count_comb = active_pe_count_comb +
                PE_COUNT_W'(pe_mask_q[arithmetic_index]);
    end

    assign external_activation_rsp_fire = external_activation_rsp_valid &&
                                                   external_activation_rsp_ready;
    assign external_rsp_check_fault_live = external_rsp_check_valid_q &&
        ((external_rsp_check_position_q !=
          external_rsp_expected_position_q) ||
         (external_rsp_check_group_q != external_rsp_expected_group_q) ||
         (external_rsp_check_depthwise_q != depthwise_q));
    assign response_metadata_fault_live =
        (!external_activation_source_q && provider_rsp_valid &&
         provider_rsp_ready && (provider_rsp_depthwise != depthwise_q)) ||
        external_rsp_check_fault_live ||
        (weight_replay_rsp_valid && weight_replay_rsp_ready &&
         (weight_replay_rsp_pe_mask != pe_mask_q));

    assign fault = shell_fault_q || provider_fault_event_q ||
                   operator_fault_event_q ||
                   response_metadata_fault_event_q ||
                   external_rsp_check_fault_live;
    assign local_child_fault_event = provider_fault_event_q ||
        response_metadata_fault_event_q ||
        external_rsp_check_fault_live ||
        ((USE_EXTERNAL_COMPUTE == 0) && operator_fault_event_q);
    assign local_endpoint_fault = shell_local_fault_q ||
                                  local_child_fault_event;
    assign busy = (state_q != S_IDLE) || provider_busy || operator_busy ||
                  provider_clear_q;
    assign clear_ready = !provider_clear_q &&
        (((state_q == S_IDLE) && !operator_busy) ||
         ((state_q == S_FAULT) &&
          (!operator_busy ||
           ((USE_EXTERNAL_COMPUTE != 0) && operator_fault_event_q))));
    assign clear_fire = clear && clear_ready;

    assign start_ready = rst_n && !clear && !provider_clear_q && !fault &&
        (state_q == S_IDLE) &&
        (cfg_external_activation_source ?
             (external_activation_source_ready &&
              external_activation_cfg_ready) :
                                          (activation_active_valid &&
                                           provider_cfg_ready)) &&
        operator_start_ready &&
        !activation_swap_valid;
    assign start_fire = start_valid && start_ready;

    // A held swap command has ordering priority over later activation writes.
    assign store_wr_valid = activation_wr_valid && !activation_swap_valid;
    assign activation_wr_ready = store_wr_ready && !activation_swap_valid;
    assign store_swap_valid = activation_swap_valid &&
        (state_q == S_IDLE) && !provider_busy && !operator_busy;
    assign activation_swap_ready = store_swap_ready &&
        (state_q == S_IDLE) && !provider_busy && !operator_busy;
    assign activation_swap_done = store_swap_done;

    // The checker intentionally permits the architecture's documented
    // bounded abort tail: READY is not suppressed by the delayed diagnostic.
    // Direct fault priority below nevertheless prevents a terminal malformed
    // response from publishing done before the sticky event register catches
    // up on the following edge.
    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire)
            external_rsp_check_valid_q <= 1'b0;
        else
            external_rsp_check_valid_q <= external_activation_rsp_fire;
        external_rsp_check_position_q <= external_activation_rsp_position;
        external_rsp_check_group_q <= external_activation_rsp_group;
        external_rsp_check_depthwise_q <= external_activation_rsp_depthwise;
    end

    assign provider_cfg_valid = (state_q == S_PROVIDER_CFG) &&
                                !external_activation_source_q;
    assign external_activation_cfg_valid = (state_q == S_PROVIDER_CFG) &&
                                           external_activation_source_q &&
                                           !external_activation_cfg_issued_q;
    assign selected_provider_cfg_fire =
        (provider_cfg_valid && provider_cfg_ready) ||
        (external_activation_cfg_valid && external_activation_cfg_ready);
    assign operator_start_valid = (state_q == S_OPERATOR_START) &&
                                  activation_source_configured_q;

    // The mask transport is required for every non-depthwise multi-group run
    // whenever G2 is enabled because the shared operator latches that mode
    // atomically with its start command.  Only a resident linear descriptor
    // is inside this store's exact-certificate domain.  External activation
    // sources and non-linear geometry therefore emit one explicit all-ones
    // mask per position.  That is the lossless fail-open representation: the
    // operator receives the stream it was configured to consume, but no
    // group is skipped.  Omitting the stream would leave the operator waiting
    // forever before its first activation request.  Depthwise descriptors
    // remain on their dense schedule and do not require a mask stream.
    assign support_mask_eligible =
        (ENABLE_EXACT_EVENT_SUPPORT != 0) &&
        !depthwise_q && !winograd_f23_q && !dual_position_mode &&
        !((STATIC_SHARED_ARRAY != 0) && external_activation_source_q) &&
        (group_count_q >= (private_parallel_ctrl_q ?
                           GROUP_COUNT_W'(MIN_PRIVATE_EVENT_SUPPORT_GROUPS) :
                           GROUP_COUNT_W'(MIN_EVENT_SUPPORT_GROUPS))) &&
        (group_count_q <= GROUP_COUNT_W'(MAX_EVENT_SUPPORT_GROUPS));
    assign support_mask_exact_eligible = support_mask_eligible &&
        !external_activation_source_q && linear_mode_q;
    // The synchronous RAM samples the next position on the very edge that
    // retires the current mask. While idle, pre-read position0 before START.
    // A stalled mask keeps the same read address and data without a bubble.
    assign store_support_query_position =
        ((ENABLE_BRAM_EVENT_SUPPORT != 0) && (ENABLE_EXACT_EVENT_SUPPORT != 0)) ?
        (!support_mask_stream_active_q ? '0 :
         (support_mask_fire ? ((support_mask_position_q == POS_W'(position_count_q-1'b1)) ?
          '0 : support_mask_position_q + 1'b1) : support_mask_position_q)) :
        support_mask_position_q;
    assign support_mask_valid = support_mask_stream_active_q &&
        (!support_mask_exact_eligible || store_support_query_valid);
    // No new register or handshake: TF49 changes only the data bits in the
    // already present mask stream. The caller holds this selector for a run.
    assign support_mask_bits = (support_mask_exact_eligible &&
        (tf_support_full_positions || ($unsigned(support_mask_position_q) < 49))) ?
        store_support_query_mask : {MAX_GROUPS{1'b1}};
    assign support_mask_fire = support_mask_valid && support_mask_ready;

    // The registered descriptor bit is the only source selector.  Neither
    // valid depends on ready, and ready is returned only to the selected
    // endpoint, avoiding a combinational valid/ready feedback loop.
    assign provider_req_valid = operator_activation_req_valid &&
                                !external_activation_source_q;
    assign provider_req_position = operator_activation_req_position;
    assign provider_req_group = operator_activation_req_group;
    // The private quad cannot issue an external-source descriptor. Keep its
    // fault/credit and address mux out of shared-only provider request pins.
    // Selected active providers retain the same request edge and payload.
    localparam integer SHARED_REQUEST_PARTITION =
        (ENABLE_SHARED_REQUEST_PARTITION != 0 && USE_EXTERNAL_COMPUTE != 0 &&
         ((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES == 4));
    wire shared_request_valid = SHARED_REQUEST_PARTITION ?
        shared_activation_req_valid_certificate : operator_activation_req_valid;
    wire [POS_W-1:0] shared_request_position = SHARED_REQUEST_PARTITION ?
        shared_activation_req_position_certificate : operator_activation_req_position;
    wire [GROUP_ADDR_W-1:0] shared_request_group = SHARED_REQUEST_PARTITION ?
        shared_activation_req_group_certificate : operator_activation_req_group;
    wire shared_provider_req_valid = SHARED_REQUEST_PARTITION ?
        (shared_request_valid && !external_activation_source_q && !private_parallel_ctrl_q) :
        provider_req_valid;
    wire ext_pair_mode = (STATIC_SHARED_ARRAY != 0) && private_parallel_ctrl_q && external_activation_source_q;
    logic ext_pair_up_req_valid;
    logic [POS_W-1:0] ext_pair_up_req_pos;
    logic [GROUP_ADDR_W-1:0] ext_pair_up_req_grp;
    logic ext_pair_up_rsp_ready;
    logic ext_pair_ep_req_ready;
    logic ext_pair_ep_rsp_valid;
    logic [POS_W-1:0] ext_pair_ep_rsp_pos;
    logic [GROUP_ADDR_W-1:0] ext_pair_ep_rsp_grp;
    logic [383:0] ext_pair_ep_spikes;
    logic [31:0] ext_pair_ep_lane_valid;
    assign external_activation_req_valid = ext_pair_mode ? ext_pair_up_req_valid :
                                           (shared_request_valid && external_activation_source_q);
    assign external_activation_req_position = ext_pair_mode ? ext_pair_up_req_pos : shared_request_position;
    assign external_activation_req_group = ext_pair_mode ? ext_pair_up_req_grp : shared_request_group;
    assign operator_activation_req_ready = external_activation_source_q ?
        (ext_pair_mode ? ext_pair_ep_req_ready : external_activation_req_ready) : provider_req_ready;

    // Quad responses already use private_parallel_rsp_ready directly.  The
    // shared frontends must not inherit that private fault/READY cone.  The
    // old aggregate remains available for accounting and interface guards.
    // In every shared/external descriptor, the supplied shared READY equals
    // the aggregate READY; private descriptors select only the quad provider.
    wire shared_return_ready =
        (ENABLE_SHARED_READY_PARTITION != 0 &&
         ENABLE_PRIVATE_READY_CERTIFICATE != 0 &&
         ((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES == 4) && USE_EXTERNAL_COMPUTE != 0) ?
        shared_activation_rsp_ready_certificate : operator_activation_rsp_ready;
    assign provider_rsp_ready = shared_return_ready &&
                                !external_activation_source_q;
    assign external_activation_rsp_ready = ext_pair_mode ? ext_pair_up_rsp_ready :
                                           (shared_return_ready && external_activation_source_q);
    assign operator_activation_rsp_valid = external_activation_source_q ?
        (ext_pair_mode ? ext_pair_ep_rsp_valid : external_activation_rsp_valid) : provider_rsp_valid;
    assign operator_activation_rsp_position = external_activation_source_q ?
        (ext_pair_mode ? ext_pair_ep_rsp_pos : external_activation_rsp_position) : provider_rsp_position;
    assign operator_activation_rsp_group = external_activation_source_q ?
        (ext_pair_mode ? ext_pair_ep_rsp_grp : external_activation_rsp_group) : provider_rsp_group;
    assign operator_activation_rsp_spike = external_activation_source_q ?
        (ext_pair_mode ? ext_pair_ep_spikes[95:0] : external_activation_rsp_spike) : provider_shared_spike;
    assign operator_activation_rsp_lane_valid =
        external_activation_source_q ? (ext_pair_mode ? ext_pair_ep_lane_valid : external_activation_rsp_lane_valid) :
                                       provider_shared_lane_valid;
    assign operator_activation_rsp_dw_spike = external_activation_source_q ?
        external_dw_spike_wide : provider_dw_spike;
    assign operator_activation_rsp_pe_lane_valid =
        external_activation_source_q ?
            external_activation_rsp_pe_lane_valid : provider_dw_lane_valid;

    // The provider's physical-read event counter is monotonic across
    // back-to-back configurations.  Present a descriptor-local value at the
    // shell boundary, matching the reset-on-start semantics of the other
    // provider/operator accounting ports.
    assign provider_physical_reads = provider_physical_reads_raw -
                                     provider_physical_reads_base_q;

    wire dw9_mode = (TF_DW_TAPS_PER_PE == 9) && depthwise_q && !((STATIC_SHARED_ARRAY != 0) && private_parallel_ctrl_q);
    logic dw9_cfg_ready,dw9_busy,dw9_fault,dw9_req_ready,dw9_rsp_valid;
    logic [POS_W-1:0] dw9_rsp_position;
    logic [GROUP_ADDR_W-1:0] dw9_rsp_group;
    logic [647:0] dw9_spike;
    logic [767:0] dw9_mask;
    logic [63:0] dw9_accepted,dw9_retired,dw9_reads,dw9_stalls;
    logic dw9_rd_valid,dw9_rd_rsp_ready;
    logic [STORE_ADDR_W-1:0] dw9_rd_addr;
    logic legacy_provider_cfg_ready;
    logic legacy_provider_busy;
    logic legacy_provider_fault;
    logic legacy_provider_req_ready;
    logic legacy_provider_rsp_valid;
    logic [GROUP_ADDR_W-1:0] legacy_provider_rsp_group;
    logic [LANES*3-1:0] legacy_provider_shared_spike;
    logic [LANES-1:0] legacy_provider_shared_lane_valid;
    logic [PE_COUNT*2*3-1:0] legacy_provider_dw_spike;
    logic [PE_COUNT*LANES-1:0] legacy_provider_dw_lane_valid;
    logic legacy_provider_rsp_depthwise;
    logic [63:0] legacy_provider_accepted_requests;
    logic [63:0] legacy_provider_retired_responses;
    logic [63:0] legacy_provider_physical_reads_raw;
    logic [63:0] legacy_provider_dual_read_cycles;
    logic [63:0] legacy_provider_same_parity_conflicts;
    logic [63:0] legacy_provider_queue_full_stalls;
    logic legacy_store_rd0_req_valid;
    logic [STORE_ADDR_W-1:0] legacy_store_rd0_req_addr;
    logic legacy_store_rd0_rsp_ready;
    logic legacy_store_rd1_req_valid;
    logic [STORE_ADDR_W-1:0] legacy_store_rd1_req_addr;
    logic legacy_store_rd1_rsp_ready;
    logic f23_provider_cfg_ready;
    logic f23_provider_busy;
    logic f23_provider_fault;
    logic f23_provider_req_ready;
    logic f23_provider_rsp_valid;
    logic [POS_W-1:0] f23_provider_rsp_position;
    logic [GROUP_ADDR_W-1:0] f23_provider_rsp_group;
    logic [LANES-1:0] f23_provider_shared_lane_valid;
    logic [63:0] f23_provider_accepted_requests;
    logic [63:0] f23_provider_retired_responses;
    logic [63:0] f23_provider_physical_reads_raw;
    logic [63:0] f23_provider_dual_read_cycles;
    logic [63:0] f23_provider_queue_full_stalls;
    logic f23_store_rd0_req_valid;
    logic [STORE_ADDR_W-1:0] f23_store_rd0_req_addr;
    logic f23_store_rd0_rsp_ready;
    logic f23_store_rd1_req_valid;
    logic [STORE_ADDR_W-1:0] f23_store_rd1_req_addr;
    logic f23_store_rd1_rsp_ready;
    generate if(USE_EXTERNAL_COMPUTE!=0 && ENABLE_DUAL_POSITION!=0)begin:g_fourbank
    v8_tf_fourbank_activation_store #(
        .POSITIONS(MAX_POSITIONS),
        .EVENT_SUPPORT_POSITIONS(EVENT_SUPPORT_POSITIONS),
        .MAX_CHANNELS(MAX_CHANNELS),
        .TILE_CHANNELS(TILE_CHANNELS),
        .MAX_SUPPORT_GROUPS(MAX_GROUPS),
        // Shared by every reader/writer, including residual and epoch swaps.
        .ENABLE_SPATIAL_BANK_XOR(1),
        .ENABLE_EXACT_EVENT_SUPPORT(ENABLE_EXACT_EVENT_SUPPORT),
        .ENABLE_BRAM_EVENT_SUPPORT(ENABLE_BRAM_EVENT_SUPPORT)
    ) u_activation_store (
        .clk(clk), .rst_n(rst_n),.paired_mode(dual_position_mode),
        .rd2_req_valid(dual_position_mode&&dual_rd0_valid_q),.rd2_req_ready(store_rd2_req_ready),
        .rd2_req_addr(dual_rd0_addr_q|STORE_ADDR_W'(32)),.rd2_rsp_valid(store_rd2_rsp_valid),
        .rd2_rsp_ready(legacy_store_rd0_rsp_ready),.rd2_rsp_addr(store_rd2_rsp_addr),.rd2_rsp_data(store_rd2_rsp_data),
        .rd3_req_valid(dual_position_mode&&dual_rd1_valid_q),.rd3_req_ready(store_rd3_req_ready),
        .rd3_req_addr(dual_rd1_addr_q|STORE_ADDR_W'(32)),.rd3_rsp_valid(store_rd3_rsp_valid),
        .rd3_rsp_ready(legacy_store_rd1_rsp_ready),.rd3_rsp_addr(store_rd3_rsp_addr),.rd3_rsp_data(store_rd3_rsp_data),
        .wr_valid(store_wr_valid), .wr_ready(store_wr_ready),
        .wr_position(activation_wr_position),
        .wr_tile(activation_wr_tile),
        .wr_valid_lanes(activation_wr_valid_lanes),
        .wr_data(activation_wr_data),
        .swap_valid(store_swap_valid), .swap_ready(store_swap_ready),
        .swap_done(store_swap_done),
        .active_valid(activation_active_valid),
        .active_epoch(activation_active_epoch),
        .write_epoch(activation_write_epoch),
        // The production single-context shell keeps the P331 dual-resident
        // lease extension explicitly disabled.  A later paired supervisor
        // adapter must replace these ties with a captured context lease.
        .resident_select_valid(1'b0),
        .resident_select_ready(),
        .resident_select_epoch(1'b0),
        .resident_release_valid(1'b0),
        .resident_release_ready(),
        .resident_select_active(),
        .resident_selected_epoch(),
        .resident_epoch_valid(),
        .rd0_req_valid(store_rd0_req_valid),
        .rd0_req_ready(store_rd0_req_ready),
        .rd0_req_addr(store_rd0_req_addr),
        .rd0_rsp_valid(store_rd0_rsp_valid),
        .rd0_rsp_ready(store_rd0_rsp_ready),
        .rd0_rsp_addr(store_rd0_rsp_addr),
        .rd0_rsp_data(store_rd0_rsp_data),
        .rd1_req_valid(store_rd1_req_valid),
        .rd1_req_ready(store_rd1_req_ready),
        .rd1_req_addr(store_rd1_req_addr),
        .rd1_rsp_valid(store_rd1_rsp_valid),
        .rd1_rsp_ready(store_rd1_rsp_ready),
        .rd1_rsp_addr(store_rd1_rsp_addr),
        .rd1_rsp_data(store_rd1_rsp_data),
        .support_query_position(store_support_query_position),
        .support_query_mask(store_support_query_mask),
        .support_query_valid(store_support_query_valid)
    );
    end else begin:g_original_store
    v5_p24_tiled_activation_store #(
        .POSITIONS(MAX_POSITIONS),
        .EVENT_SUPPORT_POSITIONS(EVENT_SUPPORT_POSITIONS),
        .MAX_CHANNELS(MAX_CHANNELS),
        .TILE_CHANNELS(TILE_CHANNELS),
        .MAX_SUPPORT_GROUPS(MAX_GROUPS),
        // Shared by every reader/writer, including residual and epoch swaps.
        .ENABLE_SPATIAL_BANK_XOR(1),
        .ENABLE_EXACT_EVENT_SUPPORT(ENABLE_EXACT_EVENT_SUPPORT),
        .ENABLE_BRAM_EVENT_SUPPORT(ENABLE_BRAM_EVENT_SUPPORT)
    ) u_activation_store (
        .clk(clk), .rst_n(rst_n),
        .wr_valid(store_wr_valid), .wr_ready(store_wr_ready),
        .wr_position(activation_wr_position),
        .wr_tile(activation_wr_tile),
        .wr_valid_lanes(activation_wr_valid_lanes),
        .wr_data(activation_wr_data),
        .swap_valid(store_swap_valid), .swap_ready(store_swap_ready),
        .swap_done(store_swap_done),
        .active_valid(activation_active_valid),
        .active_epoch(activation_active_epoch),
        .write_epoch(activation_write_epoch),
        // The production single-context shell keeps the P331 dual-resident
        // lease extension explicitly disabled.  A later paired supervisor
        // adapter must replace these ties with a captured context lease.
        .resident_select_valid(1'b0),
        .resident_select_ready(),
        .resident_select_epoch(1'b0),
        .resident_release_valid(1'b0),
        .resident_release_ready(),
        .resident_select_active(),
        .resident_selected_epoch(),
        .resident_epoch_valid(),
        .rd0_req_valid(store_rd0_req_valid),
        .rd0_req_ready(store_rd0_req_ready),
        .rd0_req_addr(store_rd0_req_addr),
        .rd0_rsp_valid(store_rd0_rsp_valid),
        .rd0_rsp_ready(store_rd0_rsp_ready),
        .rd0_rsp_addr(store_rd0_rsp_addr),
        .rd0_rsp_data(store_rd0_rsp_data),
        .rd1_req_valid(store_rd1_req_valid),
        .rd1_req_ready(store_rd1_req_ready),
        .rd1_req_addr(store_rd1_req_addr),
        .rd1_rsp_valid(store_rd1_rsp_valid),
        .rd1_rsp_ready(store_rd1_rsp_ready),
        .rd1_rsp_addr(store_rd1_rsp_addr),
        .rd1_rsp_data(store_rd1_rsp_data),
        .support_query_position(store_support_query_position),
        .support_query_mask(store_support_query_mask),
        .support_query_valid(store_support_query_valid)
    );

        assign store_rd2_req_ready=0;assign store_rd3_req_ready=0;
        assign store_rd2_rsp_valid=0;assign store_rd3_rsp_valid=0;
        assign store_rd2_rsp_addr=0;assign store_rd3_rsp_addr=0;
        assign store_rd2_rsp_data=0;assign store_rd3_rsp_data=0;
    end endgenerate

    // Decode once with the accepted descriptor. This keeps the descriptor
    // comparators out of every physical read address/BRAM-enable path.
    always_ff @(posedge clk)begin
        if(!rst_n||clear)dual_position_mode<=1'b0;
        else if(start_fire)dual_position_mode<=
            (ENABLE_DUAL_POSITION!=0)&&(USE_EXTERNAL_COMPUTE!=0)&&cfg_linear_mode&&!cfg_depthwise&&
            !(ENABLE_WINOGRAD_F23&&cfg_winograd_f23)&&!cfg_external_activation_source&&
            (cfg_position_count==196)&&(cfg_out_h==14)&&(cfg_out_w==14)&&
            ((cfg_group_count==4)||(cfg_group_count==6)||(cfg_group_count==8)||
             (cfg_group_count==12)||(cfg_group_count==16)||(cfg_group_count==24));
    end
    // Register requests AFTER mode selection for all resident readers.
    // This cuts F23/DW address generation away from bank arbitration and
    // BRAM address muxing. Each port remains II=1 with exact backpressure.
    // Pair expansion stays after the registers, keeping 0/2 and 1/3 atomic.
    wire selected_rd0_valid=store_dw9_mode_q ? dw9_rd_valid : store_winograd_f23_q ?
        f23_store_rd0_req_valid : legacy_store_rd0_req_valid;
    wire selected_rd1_valid=store_dw9_mode_q ? 1'b0 : store_winograd_f23_q ?
        f23_store_rd1_req_valid : legacy_store_rd1_req_valid;
    wire [STORE_ADDR_W-1:0] selected_rd0_addr=store_dw9_mode_q ? dw9_rd_addr :
        store_winograd_f23_q ? f23_store_rd0_req_addr : legacy_physical_addr0;
    wire [STORE_ADDR_W-1:0] selected_rd1_addr=store_dw9_mode_q ? '0 :
        store_winograd_f23_q ? f23_store_rd1_req_addr : legacy_physical_addr1;
    assign legacy_rd0_ready=!dual_rd0_valid_q||store_rd0_req_ready;
    assign legacy_rd1_ready=!dual_rd1_valid_q||store_rd1_req_ready;
    always_ff @(posedge clk)begin
        if(!rst_n||clear||start_fire)begin dual_rd0_valid_q<=0;dual_rd1_valid_q<=0;end
        else begin
            if(legacy_rd0_ready) dual_rd0_valid_q<=selected_rd0_valid;
            if(legacy_rd1_ready) dual_rd1_valid_q<=selected_rd1_valid;
        end
    end
    always_ff @(posedge clk)begin
        if(legacy_rd0_ready) dual_rd0_addr_q<=selected_rd0_addr;
        if(legacy_rd1_ready) dual_rd1_addr_q<=selected_rd1_addr;
    end
    assign legacy_physical_addr0=dual_position_mode?
        ((legacy_store_rd0_req_addr&STORE_ADDR_W'(31))|((legacy_store_rd0_req_addr&~STORE_ADDR_W'(31))<<1)):legacy_store_rd0_req_addr;
    assign legacy_physical_addr1=dual_position_mode?
        ((legacy_store_rd1_req_addr&STORE_ADDR_W'(31))|((legacy_store_rd1_req_addr&~STORE_ADDR_W'(31))<<1)):legacy_store_rd1_req_addr;
    assign legacy_logical_rsp0=dual_position_mode?
        ((store_rd0_rsp_addr&STORE_ADDR_W'(31))|((store_rd0_rsp_addr>>1)&~STORE_ADDR_W'(31))):store_rd0_rsp_addr;
    assign legacy_logical_rsp1=dual_position_mode?
        ((store_rd1_rsp_addr&STORE_ADDR_W'(31))|((store_rd1_rsp_addr>>1)&~STORE_ADDR_W'(31))):store_rd1_rsp_addr;
    assign legacy_provider_rsp_position=dual_position_mode?(legacy_compact_rsp_position<<1):legacy_compact_rsp_position;
    assign provider_winograd_spike=dual_position_mode?{96'd0,companion_spike}:f23_only_spike;
    always_comb begin
        external_dw_spike_wide='0;legacy_dw_spike_wide='0;
        for(integer p=0;p<PE_COUNT;p=p+1) begin
            external_dw_spike_wide[p*TF_DW_TAPS_PER_PE*3+:6]=external_activation_rsp_dw_spike[p*6+:6];
            legacy_dw_spike_wide[p*TF_DW_TAPS_PER_PE*3+:6]=legacy_provider_dw_spike[p*6+:6];
        end
    end
    v5_p24_local_activation_provider #(
        .PE_COUNT(PE_COUNT), .LANES(LANES),
        .TILE_CHANNELS(TILE_CHANNELS), .STORE_TILES(STORE_TILES),
        .MAX_POSITIONS(MAX_POSITIONS), .MAX_CHANNELS(MAX_CHANNELS),
        .MAX_GROUPS(MAX_GROUPS), .QUEUE_DEPTH(PROVIDER_QUEUE_DEPTH),
        .ENABLE_EXACT_EVENT_SUPPORT(ENABLE_EXACT_EVENT_SUPPORT),
        .DUAL_POSITION_PAYLOAD(USE_EXTERNAL_COMPUTE)
    ) u_activation_provider (
        .clk(clk), .rst_n(rst_n), .clear(provider_clear_q),
        .cfg_valid(provider_cfg_valid && !winograd_f23_q && !dw9_mode && !private_parallel_ctrl_q), .cfg_ready(legacy_provider_cfg_ready),
        .cfg_position_count(dual_position_mode?(position_count_q>>1):position_count_q),
        .cfg_in_h(in_h_q), .cfg_in_w(in_w_q),
        .cfg_out_h(dual_position_mode?(out_h_q>>1):out_h_q), .cfg_out_w(out_w_q),
        .cfg_in_channels(in_channels_q),
        .cfg_in_channel_shift(in_channel_shift_q),
        .cfg_group_count(group_count_q),
        .cfg_kernel_size(kernel_size_q), .cfg_stride(stride_q),
        .cfg_padding(padding_q), .cfg_linear_mode(linear_mode_q),
        .cfg_depthwise(depthwise_q),
        .cfg_output_channel_base(output_channel_base_q),
        .cfg_pe_mask(pe_mask_q),
        .busy(legacy_provider_busy), .fault(legacy_provider_fault),
        .req_valid(shared_provider_req_valid && !winograd_f23_q && !dw9_mode), .req_ready(legacy_provider_req_ready),
        .req_position(dual_position_mode?(shared_request_position>>1):shared_request_position),
        .req_group(shared_request_group),
        .rsp_valid(legacy_provider_rsp_valid), .rsp_ready(provider_rsp_ready && !winograd_f23_q && !dw9_mode && !private_parallel_ctrl_q),
        .rsp_position(legacy_compact_rsp_position),.companion_spike(companion_spike),
        .rsp_group(legacy_provider_rsp_group),
        .shared_spike(legacy_provider_shared_spike),
        .shared_lane_valid(legacy_provider_shared_lane_valid),
        .dw_spike(legacy_provider_dw_spike),
        .dw_lane_valid(legacy_provider_dw_lane_valid),
        .activation_rsp_spike(), .activation_rsp_lane_valid(),
        .activation_rsp_dw_spike(),
        .activation_rsp_pe_lane_valid(),
        .rsp_depthwise(legacy_provider_rsp_depthwise),
        .rd0_req_valid(legacy_store_rd0_req_valid),
        .rd0_req_ready(legacy_rd0_ready),
        .rd0_req_addr(legacy_store_rd0_req_addr),
        .rd0_rsp_valid(store_rd0_rsp_valid && !winograd_f23_q && !dw9_mode),
        .rd0_rsp_ready(legacy_store_rd0_rsp_ready),
        .rd0_rsp_addr(legacy_logical_rsp0),
        .rd0_rsp_data((72*(1+USE_EXTERNAL_COMPUTE))'({store_rd2_rsp_data,store_rd0_rsp_data})),
        .rd1_req_valid(legacy_store_rd1_req_valid),
        .rd1_req_ready(legacy_rd1_ready),
        .rd1_req_addr(legacy_store_rd1_req_addr),
        .rd1_rsp_valid(store_rd1_rsp_valid && !winograd_f23_q && !dw9_mode),
        .rd1_rsp_ready(legacy_store_rd1_rsp_ready),
        .rd1_rsp_addr(legacy_logical_rsp1),
        .rd1_rsp_data((72*(1+USE_EXTERNAL_COMPUTE))'({store_rd3_rsp_data,store_rd1_rsp_data})),
        .accepted_requests(legacy_provider_accepted_requests),
        .retired_responses(legacy_provider_retired_responses),
        .physical_reads(legacy_provider_physical_reads_raw),
        .dual_read_cycles(legacy_provider_dual_read_cycles),
        .same_parity_conflicts(legacy_provider_same_parity_conflicts),
        .queue_full_stalls(legacy_provider_queue_full_stalls)
    );

    v8_f23_p61_activation_provider #(
        .POS_W(POS_W), .GROUP_W(GROUP_ADDR_W), .ADDR_W(STORE_ADDR_W)
    ) u_f23_provider (
        .clk(clk), .rst_n(rst_n), .clear(provider_clear_q),
        .cfg_valid(provider_cfg_valid && winograd_f23_q), .cfg_ready(f23_provider_cfg_ready),
        .cfg_position_count(9'(position_count_q)),
        .cfg_in_h(in_h_q), .cfg_in_w(in_w_q), .cfg_out_h(out_h_q), .cfg_out_w(out_w_q),
        .cfg_in_channels(in_channels_q), .cfg_group_count(group_count_q),
        .busy(f23_provider_busy), .fault(f23_provider_fault),
        .req_valid(shared_provider_req_valid && winograd_f23_q), .req_ready(f23_provider_req_ready),
        .req_position(shared_request_position), .req_group(shared_request_group),
        .rsp_valid(f23_provider_rsp_valid), .rsp_ready(provider_rsp_ready && winograd_f23_q),
        .rsp_position(f23_provider_rsp_position), .rsp_group(f23_provider_rsp_group),
        .rsp_spike(f23_only_spike), .rsp_lane_valid(f23_provider_shared_lane_valid),
        .rsp_component(provider_winograd_component),
        .accepted_requests(f23_provider_accepted_requests), .retired_responses(f23_provider_retired_responses),
        .physical_reads(f23_provider_physical_reads_raw), .dual_read_cycles(f23_provider_dual_read_cycles),
        .queue_full_stalls(f23_provider_queue_full_stalls),
        .rd0_req_valid(f23_store_rd0_req_valid),
        .rd0_req_ready(legacy_rd0_ready),
        .rd0_req_addr(f23_store_rd0_req_addr),
        .rd0_rsp_valid(store_rd0_rsp_valid && winograd_f23_q),
        .rd0_rsp_ready(f23_store_rd0_rsp_ready),
        .rd0_rsp_addr(store_rd0_rsp_addr),
        .rd0_rsp_data(store_rd0_rsp_data),
        .rd1_req_valid(f23_store_rd1_req_valid),
        .rd1_req_ready(legacy_rd1_ready),
        .rd1_req_addr(f23_store_rd1_req_addr),
        .rd1_rsp_valid(store_rd1_rsp_valid && winograd_f23_q),
        .rd1_rsp_ready(f23_store_rd1_rsp_ready),
        .rd1_rsp_addr(store_rd1_rsp_addr),
        .rd1_rsp_data(store_rd1_rsp_data)
    );
    generate if(TF_DW_TAPS_PER_PE == 9) begin : g_dw9
        v8_tf_dw9_window_provider #(.POS_W(POS_W),.GROUP_W(GROUP_ADDR_W),.ADDR_W(STORE_ADDR_W)) u_window (
            .clk(clk),.rst_n(rst_n),.clear(provider_clear_q),
            .cfg_valid(provider_cfg_valid && dw9_mode),.cfg_ready(dw9_cfg_ready),
            .cfg_position_count(9'(position_count_q)),.cfg_in_h(in_h_q),.cfg_in_w(in_w_q),
            .cfg_out_h(out_h_q),.cfg_out_w(out_w_q),.cfg_in_channels(in_channels_q),
            .cfg_group_count((GROUP_ADDR_W+1)'(group_count_q)),
            .cfg_output_channel_base(10'(output_channel_base_q)),.cfg_pe_mask(pe_mask_q),
            .busy(dw9_busy),.fault(dw9_fault),
            .req_valid(shared_provider_req_valid && dw9_mode),.req_ready(dw9_req_ready),
            .req_position(shared_request_position),.req_group(shared_request_group),
            .rsp_valid(dw9_rsp_valid),.rsp_ready(provider_rsp_ready && dw9_mode),
            .rsp_position(dw9_rsp_position),.rsp_group(dw9_rsp_group),
            .rsp_dw_spike(dw9_spike),.rsp_dw_lane_valid(dw9_mask),
            .rd_req_valid(dw9_rd_valid),.rd_req_ready(legacy_rd0_ready),.rd_req_addr(dw9_rd_addr),
            .rd_rsp_valid(store_rd0_rsp_valid && dw9_mode),.rd_rsp_ready(dw9_rd_rsp_ready),
            .rd_rsp_addr(store_rd0_rsp_addr),.rd_rsp_data(store_rd0_rsp_data),
            .accepted_requests(dw9_accepted),.retired_responses(dw9_retired),.physical_reads(dw9_reads),.queue_full_stalls(dw9_stalls));
    end else begin : g_no_dw9
        assign dw9_cfg_ready=1'b0;assign dw9_busy=1'b0;assign dw9_fault=1'b0;
        assign dw9_req_ready=1'b0;assign dw9_rsp_valid=1'b0;assign dw9_rsp_position='0;assign dw9_rsp_group='0;
        assign dw9_spike='0;assign dw9_mask='0;assign dw9_rd_valid=1'b0;assign dw9_rd_addr='0;assign dw9_rd_rsp_ready=1'b0;
        assign dw9_accepted='0;assign dw9_retired='0;assign dw9_reads='0;assign dw9_stalls='0;
    end endgenerate
    wire quad_cfg_ready,quad_busy,quad_fault,quad_req_ready,quad_rsp_valid;
    wire [POS_W-1:0] quad_rsp_position;
    wire [GROUP_ADDR_W-1:0] quad_rsp_group;
    wire [383:0] quad_spikes_w;
    wire [31:0] quad_lane_valid;
    wire [63:0] quad_accepted,quad_retired,quad_reads;
    wire [CHANNEL_W-1:0] dw_end_ch_c = output_channel_base_q + CHANNEL_W'(active_pe_count_q) - CHANNEL_W'(1);
    wire [GROUP_ADDR_W-1:0] quad_eff_group_count_c =
        ((STATIC_SHARED_ARRAY != 0) && depthwise_q) ?
        GROUP_ADDR_W'(3) :
        GROUP_ADDR_W'(group_count_q);
    generate if(((PRIVATE_SPATIAL_LANES>=1 && PRIVATE_SPATIAL_LANES<=3) || PRIVATE_SPATIAL_LANES==4) && USE_EXTERNAL_COMPUTE!=0)begin:g_quad_provider
        v8_zcu102_linear_activation_provider #(
            .SPATIAL_LANES(PRIVATE_SPATIAL_LANES),.POS_W(POS_W),.GROUP_W(GROUP_ADDR_W),
            .CHANNEL_W(CHANNEL_W),.STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY)
        ) provider(
            .clk(clk),.rst_n(rst_n),.clear(provider_clear_q),
            .wr_valid(activation_wr_valid&&activation_wr_ready),.write_epoch(activation_write_epoch),
            .active_epoch(activation_active_epoch),.active_valid(activation_active_valid),
            .wr_position(activation_wr_position),.wr_tile(5'(activation_wr_tile)),
            .wr_valid_lanes(activation_wr_valid_lanes),.wr_data(activation_wr_data),
            .cfg_valid(provider_cfg_valid&&private_parallel_ctrl_q),.cfg_channels(CHANNEL_W'(in_channels_q)),
            .cfg_group_count(quad_eff_group_count_c),
            .cfg_single_position(position_count_q==1),
            .cfg_spatial_3x3(!linear_mode_q && !depthwise_q && (kernel_size_q == 2'd3)),
            .cfg_dw_3x3(depthwise_q),
            .cfg_dw_blk0(5'(output_channel_base_q/24)),
            .cfg_ready(quad_cfg_ready),.busy(quad_busy),.fault(quad_fault),
            .req_valid(provider_req_valid&&private_parallel_ctrl_q),.req_ready(quad_req_ready),
            .req_position(provider_req_position),.req_group(provider_req_group),
            .rsp_valid(quad_rsp_valid),.rsp_ready((ENABLE_PRIVATE_READY_CERTIFICATE!=0 ? private_parallel_rsp_ready : provider_rsp_ready)&&private_parallel_ctrl_q&&!external_activation_source_q),
            .rsp_position(quad_rsp_position),.rsp_group(quad_rsp_group),
            .rsp_spikes(quad_spikes_w),.rsp_lane_valid(quad_lane_valid),
            .accepted_requests(quad_accepted),.retired_responses(quad_retired),.physical_reads(quad_reads));
    end else begin:g_no_quad_provider
        assign quad_cfg_ready=0;assign quad_busy=0;assign quad_fault=0;assign quad_req_ready=0;assign quad_rsp_valid=0;
        assign quad_rsp_position='0;assign quad_rsp_group='0;assign quad_spikes_w='0;assign quad_lane_valid='0;
        assign quad_accepted='0;assign quad_retired='0;assign quad_reads='0;
    end endgenerate
    // Strict position-major single-port 96b -> dual-position 192b pair-packing adapter
    // for external sources (P0 stage3_provider, P4/5/6 p3_context_store) under STATIC_SHARED_ARRAY=1.
    // Preserves 100% strict (pos=0,g=0..G-1),(pos=1,g=0..G-1),... order at exact single-port II=2.
    generate if (STATIC_SHARED_ARRAY != 0) begin : g_ext_pair_adapter
        logic ep_active_q, up_req_done_q;
        logic [POS_W-1:0] up_pos_q;
        logic [GROUP_ADDR_W-1:0] up_grp_q, ep_groups_q;
        logic [POS_W-1:0] ep_pos_count_q;
        logic [4:0] ep_req_credits_q;
        logic [1:0] even_bank_reserved_q;
        // A single asynchronous read / synchronous write port suffices.
        // The odd response reads the word written by the matching even one.
        (* ram_style="distributed" *) logic [95:0] even_buf [0:127];
        wire [6:0] even_addr = {external_activation_rsp_position[1],
                                6'(external_activation_rsp_group)};
        logic [POS_W-1:0] pf_pos [0:7];
        logic [GROUP_ADDR_W-1:0] pf_grp [0:7];
        logic [191:0] pf_spike [0:7];
        logic [31:0] pf_mask [0:7];
        logic [2:0] pf_wr_q, pf_rd_q;
        logic [3:0] pf_cnt_q;
        wire ep_rsp_ready_w = (ENABLE_PRIVATE_READY_CERTIFICATE!=0 ? private_parallel_rsp_ready : operator_activation_rsp_ready) && ext_pair_mode;
        wire ep_req_fire_w = ext_pair_mode && operator_activation_req_valid && ext_pair_ep_req_ready;
        wire ep_rsp_fire_w = ext_pair_ep_rsp_valid && ep_rsp_ready_w;
        wire up_bank_sel = up_pos_q[1];
        wire up_req_can_issue = ep_active_q && !up_req_done_q &&
            ((up_pos_q[0] == 1'b0) ? !even_bank_reserved_q[up_bank_sel] : 1'b1);
        assign ext_pair_up_req_valid = ext_pair_mode && up_req_can_issue;
        assign ext_pair_up_req_pos = up_pos_q;
        assign ext_pair_up_req_grp = up_grp_q;
        wire up_req_fire_w = ext_pair_up_req_valid && external_activation_req_ready;
        wire up_rsp_is_odd = external_activation_rsp_position[0];
        assign ext_pair_up_rsp_ready = ext_pair_mode && ep_active_q && (!up_rsp_is_odd || (pf_cnt_q < 4'd8));
        wire up_rsp_fire_w = ext_pair_mode && external_activation_rsp_valid && ext_pair_up_rsp_ready;
        wire pf_push_w = up_rsp_fire_w && up_rsp_is_odd;
        // Payload is invalid until its even beat is accepted. The token
        // state below owns clear/start, avoiding a broadcast write reset.
        always_ff @(posedge clk)
            if (up_rsp_fire_w && !up_rsp_is_odd)
                even_buf[even_addr] <= external_activation_rsp_spike;
`ifdef V5_SIM_ASSERTS
        always_ff @(posedge clk) if (rst_n && !provider_clear_q && up_rsp_fire_w) begin
            if (external_activation_rsp_group >= 36 ||
                (operator_start_valid && operator_start_ready))
                $fatal(1,"PAIR_BANK_RESPONSE_OUT_OF_SEQUENCE");
        end
`endif
        assign ext_pair_ep_req_ready = ext_pair_mode && ep_active_q && (ep_req_credits_q < 5'd16);
        assign ext_pair_ep_rsp_valid = ext_pair_mode && ep_active_q && (pf_cnt_q != 4'd0) && (ep_req_credits_q != 5'd0);
        assign ext_pair_ep_rsp_pos = pf_pos[pf_rd_q];
        assign ext_pair_ep_rsp_grp = pf_grp[pf_rd_q];
        assign ext_pair_ep_spikes = {192'd0, pf_spike[pf_rd_q]};
        assign ext_pair_ep_lane_valid = pf_mask[pf_rd_q];
        always_ff @(posedge clk) begin
            if (!rst_n || provider_clear_q) begin
                ep_active_q <= 1'b0; up_req_done_q <= 1'b0;
                up_pos_q <= '0; up_grp_q <= '0; ep_groups_q <= '0; ep_pos_count_q <= '0;
                ep_req_credits_q <= '0; even_bank_reserved_q <= 2'b00;
                pf_wr_q <= '0; pf_rd_q <= '0; pf_cnt_q <= '0;
            end else if (operator_start_valid && operator_start_ready && ext_pair_mode) begin
                ep_active_q <= 1'b1; up_req_done_q <= 1'b0;
                up_pos_q <= '0; up_grp_q <= '0;
                ep_groups_q <= GROUP_ADDR_W'(group_count_q);
                ep_pos_count_q <= POS_W'(position_count_q);
                ep_req_credits_q <= '0; even_bank_reserved_q <= 2'b00;
                pf_wr_q <= '0; pf_rd_q <= '0; pf_cnt_q <= '0;
            end else if (ep_active_q) begin
                if (up_req_fire_w) begin
                    if (up_grp_q == ep_groups_q - 1'b1) begin
                        up_grp_q <= '0;
                        if (up_pos_q[0] == 1'b0) even_bank_reserved_q[up_bank_sel] <= 1'b1;
                        if (up_pos_q == ep_pos_count_q - 1'b1) up_req_done_q <= 1'b1;
                        else up_pos_q <= up_pos_q + 1'b1;
                    end else begin
                        up_grp_q <= up_grp_q + 1'b1;
                    end
                end
                if (up_rsp_fire_w) begin
                    if (up_rsp_is_odd) begin
                        pf_pos[pf_wr_q] <= {external_activation_rsp_position[POS_W-1:1], 1'b0};
                        pf_grp[pf_wr_q] <= external_activation_rsp_group;
                        pf_spike[pf_wr_q] <= {external_activation_rsp_spike, even_buf[even_addr]};
                        pf_mask[pf_wr_q] <= external_activation_rsp_lane_valid;
                        pf_wr_q <= pf_wr_q + 3'd1;
                        if (external_activation_rsp_group == ep_groups_q - 1'b1)
                            even_bank_reserved_q[external_activation_rsp_position[1]] <= 1'b0;
                    end
                end
                if (ep_rsp_fire_w) begin
                    pf_rd_q <= pf_rd_q + 3'd1;
                    if ((ext_pair_ep_rsp_pos == (ep_pos_count_q - POS_W'(2))) &&
                        (ext_pair_ep_rsp_grp == ep_groups_q - 1'b1))
                        ep_active_q <= 1'b0;
                end
                case ({pf_push_w, ep_rsp_fire_w})
                    2'b10: pf_cnt_q <= pf_cnt_q + 4'd1;
                    2'b01: pf_cnt_q <= pf_cnt_q - 4'd1;
                    default: ;
                endcase
                case ({ep_req_fire_w, ep_rsp_fire_w})
                    2'b10: ep_req_credits_q <= ep_req_credits_q + 5'd1;
                    2'b01: ep_req_credits_q <= ep_req_credits_q - 5'd1;
                    default: ;
                endcase
            end
        end
    end else begin : g_no_ext_pair_adapter
        assign ext_pair_up_req_valid = 1'b0;
        assign ext_pair_up_req_pos = '0;
        assign ext_pair_up_req_grp = '0;
        assign ext_pair_up_rsp_ready = 1'b0;
        assign ext_pair_ep_req_ready = 1'b0;
        assign ext_pair_ep_rsp_valid = 1'b0;
        assign ext_pair_ep_rsp_pos = '0;
        assign ext_pair_ep_rsp_grp = '0;
        assign ext_pair_ep_spikes = '0;
        assign ext_pair_ep_lane_valid = '0;
    end endgenerate
    assign private_parallel_spikes = ext_pair_mode ? ext_pair_ep_spikes : quad_spikes_w;
    // A captured resident-linear owner has a dedicated ready path.
    // Legacy descriptor decode and the shared-fabric request FIFO cannot
    // enter its private outstanding-counter clock enable.
    assign private_parallel_req_ready = private_parallel_ctrl_q && (external_activation_source_q ? ext_pair_ep_req_ready : quad_req_ready);
    assign provider_cfg_ready = private_parallel_ctrl_q ? quad_cfg_ready : dw9_mode ? dw9_cfg_ready : winograd_f23_q ? f23_provider_cfg_ready : legacy_provider_cfg_ready;
    assign provider_busy = private_parallel_ctrl_q ? quad_busy : dw9_mode ? dw9_busy : winograd_f23_q ? f23_provider_busy : legacy_provider_busy;
    assign provider_fault = private_parallel_ctrl_q ? quad_fault : dw9_mode ? dw9_fault : winograd_f23_q ? f23_provider_fault : legacy_provider_fault;
    assign provider_req_ready = private_parallel_ctrl_q ? quad_req_ready : dw9_mode ? dw9_req_ready : winograd_f23_q ? f23_provider_req_ready : legacy_provider_req_ready;
    assign provider_rsp_valid = private_parallel_ctrl_q ? quad_rsp_valid : dw9_mode ? dw9_rsp_valid : winograd_f23_q ? f23_provider_rsp_valid : legacy_provider_rsp_valid;
    assign provider_rsp_position = private_parallel_mode ? quad_rsp_position : dw9_mode ? dw9_rsp_position : winograd_f23_q ? f23_provider_rsp_position : legacy_provider_rsp_position;
    assign provider_rsp_group = private_parallel_mode ? quad_rsp_group : dw9_mode ? dw9_rsp_group : winograd_f23_q ? f23_provider_rsp_group : legacy_provider_rsp_group;
    assign provider_shared_spike = private_parallel_mode ? private_parallel_spikes[95:0] : dw9_mode ? '0 : winograd_f23_q ? '0 : legacy_provider_shared_spike;
    assign provider_shared_lane_valid = private_parallel_mode ? quad_lane_valid : dw9_mode ? '0 : winograd_f23_q ? f23_provider_shared_lane_valid : legacy_provider_shared_lane_valid;
    assign provider_dw_spike = private_parallel_mode ? '0 : dw9_mode ? dw9_spike : winograd_f23_q ? '0 : legacy_dw_spike_wide;
    assign provider_dw_lane_valid = private_parallel_mode ? '0 : dw9_mode ? dw9_mask : winograd_f23_q ? '0 : legacy_provider_dw_lane_valid;
    assign provider_rsp_depthwise = private_parallel_mode ? 1'b0 : dw9_mode ? 1'b1 : winograd_f23_q ? '0 : legacy_provider_rsp_depthwise;
    assign provider_accepted_requests = private_parallel_mode ? quad_accepted : dw9_mode ? dw9_accepted : winograd_f23_q ? f23_provider_accepted_requests : legacy_provider_accepted_requests;
    assign provider_retired_responses = private_parallel_mode ? quad_retired : dw9_mode ? dw9_retired : winograd_f23_q ? f23_provider_retired_responses : legacy_provider_retired_responses;
    assign provider_physical_reads_raw = private_parallel_mode ? quad_reads : dw9_mode ? dw9_reads : winograd_f23_q ? f23_provider_physical_reads_raw : legacy_provider_physical_reads_raw;
    assign provider_dual_read_cycles = private_parallel_mode ? quad_accepted : dw9_mode ? '0 : winograd_f23_q ? f23_provider_dual_read_cycles : legacy_provider_dual_read_cycles;
    assign provider_same_parity_conflicts = private_parallel_mode ? '0 : dw9_mode ? '0 : winograd_f23_q ? '0 : legacy_provider_same_parity_conflicts;
    assign provider_queue_full_stalls = private_parallel_mode ? '0 : dw9_mode ? dw9_stalls : winograd_f23_q ? f23_provider_queue_full_stalls : legacy_provider_queue_full_stalls;
    assign store_rd0_req_valid = dual_rd0_valid_q;
    assign store_rd0_req_addr = dual_rd0_addr_q;
    assign store_rd0_rsp_ready = store_dw9_mode_q ? dw9_rd_rsp_ready : store_winograd_f23_q ? f23_store_rd0_rsp_ready : legacy_store_rd0_rsp_ready;
    assign store_rd1_req_valid = dual_rd1_valid_q;
    assign store_rd1_req_addr = dual_rd1_addr_q;
    assign store_rd1_rsp_ready = store_dw9_mode_q ? 1'b0 : store_winograd_f23_q ? f23_store_rd1_rsp_ready : legacy_store_rd1_rsp_ready;

    generate
        if (USE_EXTERNAL_COMPUTE == 0) begin : g_internal_compute
            v5_p24_local_replay_operator #(
                .DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
                .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
                .PE_COUNT(PE_COUNT), .LANES(LANES), .BW_W(BW_W),
                .BW_BIAS(BW_BIAS), .BW_ACC(BW_ACC),
                .MAX_POSITIONS(MAX_POSITIONS), .MAX_GROUPS(MAX_GROUPS),
                .MAX_OUTPUTS(MAX_OUTPUTS), .TILE_TAG_W(TILE_TAG_W),
                .RESULT_FIFO_DEPTH(RESULT_FIFO_DEPTH),
                .BROADCAST_GROUP_SIZE(BROADCAST_GROUP_SIZE),
                .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
                    ENABLE_EXACT_EVENT_SUPPORT)
            ) u_replay_operator (
                .clk(clk), .rst_n(rst_n), .clear(clear_fire),
                .fault_abort_clear(1'b0),
                .start_valid(operator_start_valid),
                .start_ready(operator_start_ready),
                .cfg_position_count(position_count_q),
                .cfg_group_count(group_count_q),
                .cfg_depthwise(depthwise_q),
                .cfg_winograd_f23(winograd_f23_q),
                .cfg_activation_zero_group_skip(support_mask_eligible),
                .cfg_output_base(output_base_q), .cfg_tile_tag(tile_tag_q),
                .cfg_op05_p24p8_e32(1'b0),
                .busy(operator_busy), .done(operator_done),
                .fault(operator_fault),
                .group_mask_valid(support_mask_valid),
                .group_mask_ready(support_mask_ready),
                .group_mask_position(support_mask_position_q),
                .group_mask_bits(support_mask_bits),
                .activation_req_valid(operator_activation_req_valid),
                .activation_req_ready(operator_activation_req_ready),
                .activation_req_position(operator_activation_req_position),
                .activation_req_group(operator_activation_req_group),
                .activation_rsp_valid(operator_activation_rsp_valid),
                .activation_rsp_ready(operator_activation_rsp_ready),
                .activation_rsp_position(operator_activation_rsp_position),
                .activation_rsp_group(operator_activation_rsp_group),
                .activation_rsp_spike(operator_activation_rsp_spike),
                .activation_rsp_winograd_spike(provider_winograd_spike),
                .activation_rsp_winograd_component(provider_winograd_component),
                .activation_rsp_lane_valid(
                    operator_activation_rsp_lane_valid),
                .activation_rsp_dw_spike(operator_activation_rsp_dw_spike),
                .activation_rsp_pe_lane_valid(
                    operator_activation_rsp_pe_lane_valid),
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
                // This legacy activation shell does not instantiate the
                // optional P8 tail-weight provider.  Bind its payload to a
                // known value so disabled-feature elaboration is warning
                // free and cannot introduce X-dependent behavior.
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
                .result_valid(result_valid), .result_ready(result_ready),
                .result_position(result_position),
                .result_output_base(result_output_base),
                .result_tile_tag(result_tile_tag),
                .result_pe_mask(result_pe_mask), .result_acc(result_acc),
                .run_cycles(run_cycles),
                .activation_requests(activation_requests),
                .weight_replay_requests(weight_replay_requests),
                .joined_replay_groups(joined_replay_groups),
                .scalar_equivalent_groups(scalar_equivalent_groups),
                .result_batches(result_batches),
                .source_join_wait_cycles(source_join_wait_cycles),
                .result_backpressure_cycles(result_backpressure_cycles)
            );

            assign external_compute_start_valid = 1'b0;
            assign external_compute_cfg_position_count = '0;
            assign external_compute_cfg_group_count = '0;
            assign external_compute_cfg_depthwise = 1'b0;
            assign external_compute_cfg_dual_position = 1'b0;
            assign external_compute_cfg_winograd_f23 = 1'b0;
            assign external_compute_cfg_output_base = '0;
            assign external_compute_cfg_tile_tag = '0;
            assign external_compute_group_mask_valid = 1'b0;
            assign external_compute_group_mask_position = '0;
            assign external_compute_group_mask_bits = '0;
            assign external_compute_activation_req_ready = 1'b0;
            assign external_compute_activation_rsp_valid = 1'b0;
            assign external_compute_activation_rsp_position = '0;
            assign external_compute_activation_rsp_group = '0;
            assign external_compute_activation_rsp_spike = '0;
            assign external_compute_activation_rsp_winograd_spike = '0;
            assign external_compute_activation_rsp_winograd_component = '0;
            assign external_compute_activation_rsp_lane_valid = '0;
            assign external_compute_activation_rsp_dw_spike = '0;
            assign external_compute_activation_rsp_pe_lane_valid = '0;
            assign external_compute_result_ready = 1'b0;
        end else begin : g_external_compute
            assign operator_start_ready = external_compute_start_ready;
            assign operator_busy = external_compute_busy;
            assign operator_done = external_compute_done;
            assign operator_fault = external_compute_fault;

            assign external_compute_start_valid = operator_start_valid;
            assign external_compute_cfg_position_count = position_count_q;
            assign external_compute_cfg_group_count =
                EXTERNAL_GROUP_W'(group_count_q);
            assign external_compute_cfg_depthwise = depthwise_q;
            assign external_compute_cfg_dual_position = dual_position_mode;
            assign external_compute_cfg_winograd_f23 = winograd_f23_q;
            assign external_compute_cfg_output_base = output_base_q;
            assign external_compute_cfg_tile_tag = tile_tag_q;
            assign external_compute_group_mask_valid = support_mask_valid;
            assign support_mask_ready = external_compute_group_mask_ready;
            assign external_compute_group_mask_position =
                support_mask_position_q;
            assign external_compute_group_mask_bits =
                support_mask_bits;

            assign operator_activation_req_valid =
                external_compute_activation_req_valid;
            assign external_compute_activation_req_ready =
                operator_activation_req_ready;
            assign operator_activation_req_position =
                external_compute_activation_req_position;
            assign operator_activation_req_group =
                external_compute_activation_req_group[GROUP_ADDR_W-1:0];

            assign external_compute_activation_rsp_valid =
                operator_activation_rsp_valid;
            assign operator_activation_rsp_ready =
                external_compute_activation_rsp_ready;
            assign external_compute_activation_rsp_position =
                operator_activation_rsp_position;
            assign external_compute_activation_rsp_group =
                EXTERNAL_GROUP_W'(operator_activation_rsp_group);
            assign external_compute_activation_rsp_spike =
                operator_activation_rsp_spike;
            assign external_compute_activation_rsp_winograd_spike = provider_winograd_spike;
            assign external_compute_activation_rsp_winograd_component = provider_winograd_component;
            assign external_compute_activation_rsp_lane_valid =
                operator_activation_rsp_lane_valid;
            assign external_compute_activation_rsp_dw_spike =
                operator_activation_rsp_dw_spike;
            assign external_compute_activation_rsp_pe_lane_valid =
                operator_activation_rsp_pe_lane_valid;

            assign result_valid = external_compute_result_valid;
            assign external_compute_result_ready = result_ready;
            assign result_position = external_compute_result_position;
            assign result_output_base =
                external_compute_result_output_base;
            assign result_tile_tag = external_compute_result_tile_tag;
            assign result_pe_mask = external_compute_result_pe_mask;
            assign result_acc = external_compute_result_acc;

            // The shared staged buffer feeds the external operator directly.
            // The legacy shell weight endpoint is therefore deterministic and
            // cannot accidentally request or consume a second weight copy.
            assign weight_replay_req_valid = 1'b0;
            assign weight_replay_req_group = '0;
            assign weight_replay_rsp_ready = 1'b0;

            // Shared-fabric accounting is reported at the fabric boundary.
            // Shell-local provider counters above remain fully active.
            assign run_cycles = 64'd0;
            assign activation_requests = 64'd0;
            assign weight_replay_requests = 64'd0;
            assign joined_replay_groups = 64'd0;
            assign scalar_equivalent_groups = 64'd0;
            assign result_batches = 64'd0;
            assign source_join_wait_cycles = 64'd0;
            assign result_backpressure_cycles = 64'd0;
        end
    endgenerate

    // A clear accepted in cycle N is committed next to the physically local
    // provider in cycle N+1.  It is deliberately not reset by clear_fire:
    // doing so would suppress the pending local flush.
    always_ff @(posedge clk) begin
        if (!rst_n)
            provider_clear_q <= 1'b0;
        else
            provider_clear_q <= clear_fire;
    end

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n) begin
            state_q <= S_IDLE;
            shell_fault_q <= 1'b0;
            shell_local_fault_q <= 1'b0;
            descriptor_ok_q <= 1'b0;
            descriptor_checks_q <= '0;
            descriptor_outputs_q <= '0;
            expected_groups_q <= '0;
            kernel_valid_q <= 1'b0;
            active_pe_count_q <= '0;
            provider_cfg_commit_event_q <= 1'b0;
            operator_start_commit_event_q <= 1'b0;
            operator_done_event_q <= 1'b0;
            provider_fault_event_q <= 1'b0;
            operator_fault_event_q <= 1'b0;
            response_metadata_fault_event_q <= 1'b0;
            activation_source_configured_q <= 1'b0;
            external_activation_cfg_issued_q <= 1'b0;
            descriptor_cfg_commits_q <= '0;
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
            winograd_f23_q <= 1'b0;
            external_activation_source_q <= 1'b0;
            output_channel_base_q <= '0;
            pe_mask_q <= '0;
            output_base_q <= '0;
            tile_tag_q <= '0;
            done <= 1'b0;
            activation_write_records <= '0;
            activation_epoch_swaps <= '0;
            accepted_descriptors <= '0;
            provider_config_commits <= '0;
            operator_start_commits <= '0;
            provider_physical_reads_base_q <= '0;
            external_rsp_expected_position_q <= '0;
            external_rsp_expected_group_q <= '0;
            support_mask_stream_active_q <= 1'b0;
            support_mask_position_q <= '0;
        end else begin
            if (clear_fire) begin
                state_q <= S_IDLE;
                shell_fault_q <= 1'b0;
                shell_local_fault_q <= 1'b0;
                descriptor_ok_q <= 1'b0;
                descriptor_checks_q <= '0;
                descriptor_outputs_q <= '0;
                expected_groups_q <= '0;
                kernel_valid_q <= 1'b0;
                active_pe_count_q <= '0;
                provider_cfg_commit_event_q <= 1'b0;
                operator_start_commit_event_q <= 1'b0;
                operator_done_event_q <= 1'b0;
                provider_fault_event_q <= 1'b0;
                operator_fault_event_q <= 1'b0;
                response_metadata_fault_event_q <= 1'b0;
                activation_source_configured_q <= 1'b0;
                external_activation_cfg_issued_q <= 1'b0;
                descriptor_cfg_commits_q <= '0;
                activation_write_records <= '0;
                activation_epoch_swaps <= '0;
                accepted_descriptors <= '0;
                provider_config_commits <= '0;
                operator_start_commits <= '0;
                provider_physical_reads_base_q <= '0;
                external_rsp_expected_position_q <= '0;
                external_rsp_expected_group_q <= '0;
                support_mask_stream_active_q <= 1'b0;
                support_mask_position_q <= '0;
            end else begin
                if (activation_wr_valid && activation_wr_ready)
                    activation_write_records <=
                        activation_write_records + 64'd1;
                if (activation_swap_valid && activation_swap_ready)
                    activation_epoch_swaps <= activation_epoch_swaps + 64'd1;

                // Convert all child-interface completion and fault conditions
                // into one-cycle registered events.  The shell FSM only
                // consumes the previous cycle's event registers, so no child
                // ready/mask/fault cone directly drives state_q/D.
                provider_cfg_commit_event_q <= selected_provider_cfg_fire;
                operator_start_commit_event_q <=
                    operator_start_valid && operator_start_ready;
                operator_done_event_q <= operator_done;
                provider_fault_event_q <= provider_fault;
                operator_fault_event_q <= operator_fault_event_q ||
                                          operator_fault;
                response_metadata_fault_event_q <=
                    response_metadata_fault_live;

                // Accounting is attached to the physical handshakes, not to
                // the delayed control events that consume them.
                if (selected_provider_cfg_fire) begin
                    if (!external_activation_source_q)
                        provider_physical_reads_base_q <=
                            provider_physical_reads_raw;
                    provider_config_commits <=
                        provider_config_commits + 64'd1;
                    activation_source_configured_q <= 1'b1;
                    if (external_activation_source_q)
                        external_activation_cfg_issued_q <= 1'b1;
                    descriptor_cfg_commits_q <=
                        descriptor_cfg_commits_q + 1'b1;
                end
                if (operator_start_valid && operator_start_ready) begin
                    operator_start_commits <=
                        operator_start_commits + 64'd1;
                    external_rsp_expected_position_q <= '0;
                    external_rsp_expected_group_q <= '0;
                    support_mask_stream_active_q <= support_mask_eligible;
                    support_mask_position_q <= '0;
                end else if (external_rsp_check_valid_q) begin
                    if (external_rsp_expected_group_q ==
                        GROUP_ADDR_W'(group_count_q - 1'b1)) begin
                        external_rsp_expected_group_q <= '0;
                        if (external_rsp_expected_position_q !=
                            POS_W'(position_count_q - 1'b1))
                            external_rsp_expected_position_q <=
                                external_rsp_expected_position_q + 1'b1;
                    end else begin
                        external_rsp_expected_group_q <=
                            external_rsp_expected_group_q + 1'b1;
                    end
                end
                if (support_mask_fire) begin
                    if (support_mask_position_q ==
                        POS_W'(position_count_q - 1'b1)) begin
                        support_mask_stream_active_q <= 1'b0;
                    end else begin
                        support_mask_position_q <=
                            support_mask_position_q + 1'b1;
                    end
                end
                if (operator_done_event_q)
                    support_mask_stream_active_q <= 1'b0;
                if (provider_fault_event_q || operator_fault_event_q ||
                    response_metadata_fault_event_q ||
                    external_rsp_check_fault_live) begin
                    shell_fault_q <= 1'b1;
                    if (local_child_fault_event)
                        shell_local_fault_q <= 1'b1;
                    state_q <= S_FAULT;
                end else begin
                    case (state_q)
                        S_IDLE: begin
                            if (start_fire) begin
                                activation_source_configured_q <= 1'b0;
                                external_activation_cfg_issued_q <= 1'b0;
                                descriptor_cfg_commits_q <= '0;
                                accepted_descriptors <=
                                    accepted_descriptors + 64'd1;
                                position_count_q <= cfg_position_count;
                                in_h_q <= cfg_in_h;
                                in_w_q <= cfg_in_w;
                                out_h_q <= cfg_out_h;
                                out_w_q <= cfg_out_w;
                                in_channels_q <= cfg_in_channels;
                                in_channel_shift_q <= cfg_in_channel_shift;
                                group_count_q <= cfg_group_count;
                                kernel_size_q <= cfg_kernel_size;
                                stride_q <= cfg_stride;
                                padding_q <= cfg_padding;
                                linear_mode_q <= cfg_linear_mode;
                                depthwise_q <= cfg_depthwise;
                                winograd_f23_q <= ENABLE_WINOGRAD_F23 && cfg_winograd_f23;
                                external_activation_source_q <=
                                    cfg_external_activation_source;
                                output_channel_base_q <=
                                    cfg_output_channel_base;
                                pe_mask_q <= cfg_pe_mask;
                                output_base_q <= cfg_output_base;
                                tile_tag_q <= cfg_tile_tag;
                                state_q <= S_DESCRIPTOR_ARITH;
                            end
                        end

                        S_DESCRIPTOR_ARITH: begin
                            descriptor_outputs_q <=
                                descriptor_outputs_comb;
                            expected_groups_q <= expected_groups_comb;
                            kernel_valid_q <= kernel_valid_comb;
                            active_pe_count_q <= active_pe_count_comb;
                            state_q <= S_DESCRIPTOR_CHECK;
                        end

                        S_DESCRIPTOR_CHECK: begin
                            // Each independent contract term lands in its own
                            // register.  No multiplier, popcount or range
                            // comparator shares a cone with the final FSM.
                            descriptor_checks_q[0] <=
                                (position_count_q != 0) &&
                                (position_count_q <= MAX_POSITIONS);
                            descriptor_checks_q[1] <=
                                (in_h_q != 0) && (in_w_q != 0) &&
                                (out_h_q != 0) && (out_w_q != 0);
                            descriptor_checks_q[2] <=
                                (integer'(out_h_q) <= MAX_POSITIONS) &&
                                (integer'(out_w_q) <= MAX_POSITIONS);
                            descriptor_checks_q[3] <=
                                (integer'(descriptor_outputs_q) ==
                                 integer'(position_count_q));
                            descriptor_checks_q[4] <=
                                (in_channels_q != 0) &&
                                (in_channels_q <= MAX_CHANNELS);
                            descriptor_checks_q[5] <=
                                (group_count_q != 0) &&
                                (group_count_q <= MAX_GROUPS);
                            descriptor_checks_q[6] <=
                                (integer'(group_count_q) ==
                                 integer'(expected_groups_q));
                            descriptor_checks_q[7] <= kernel_valid_q;
                            descriptor_checks_q[8] <=
                                !(linear_mode_q && depthwise_q);
                            descriptor_checks_q[9] <=
                                contiguous_low_mask(pe_mask_q) &&
                                (active_pe_count_q != 0);
                            descriptor_checks_q[10] <=
                                (integer'(output_base_q) +
                                 integer'(active_pe_count_q) <= MAX_OUTPUTS);
                            descriptor_checks_q[11] <=
                                !depthwise_q ||
                                (integer'(output_channel_base_q) +
                                 integer'(active_pe_count_q) <= MAX_CHANNELS);
                            state_q <= S_DESCRIPTOR_REDUCE;
                        end

                        S_DESCRIPTOR_REDUCE: begin
                            descriptor_ok_q <= &descriptor_checks_q;
                            state_q <= S_DESCRIPTOR_DECIDE;
                        end

                        S_DESCRIPTOR_DECIDE: begin
                            if (descriptor_ok_q)
                                state_q <= S_PROVIDER_CFG;
                            else begin
                                shell_fault_q <= 1'b1;
                                shell_local_fault_q <= 1'b1;
                                state_q <= S_FAULT;
                            end
                        end

                        S_PROVIDER_CFG: begin
                            if (provider_cfg_commit_event_q)
                                state_q <= S_OPERATOR_START;
                        end

                        S_OPERATOR_START: begin
                            if (operator_start_commit_event_q)
                                state_q <= S_RUN;
                        end

                        S_RUN: begin
                            if (operator_done_event_q) begin
                                done <= 1'b1;
                                state_q <= S_IDLE;
                            end
                        end

                        S_FAULT: state_q <= S_FAULT;

                        default: begin
                            shell_fault_q <= 1'b1;
                            shell_local_fault_q <= 1'b1;
                            state_q <= S_FAULT;
                        end
                    endcase
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic start_stalled_q;
    logic [POSITION_COUNT_W+16*5+6+GROUP_COUNT_W+2+2+2+1+1+1+
           CHANNEL_W+PE_COUNT+OUTPUT_W+TILE_TAG_W-1:0]
        start_hold_q;

    initial begin
        if (((PE_COUNT != 8) && (PE_COUNT != 12) &&
             (PE_COUNT != 16) && (PE_COUNT != 20) &&
             (PE_COUNT != 24)) || (LANES != 32) ||
             (TILE_CHANNELS != 24) || (STORE_TILES != 32) ||
             (MAX_CHANNELS != 768) || (MAX_GROUPS > (ENABLE_WINOGRAD_F23 ? 48 : 36)) ||
             ((USE_EXTERNAL_COMPUTE != 0) &&
              (USE_EXTERNAL_COMPUTE != 1)) ||
             (EXTERNAL_GROUP_W != 7) ||
             (EXTERNAL_GROUP_W <= GROUP_ADDR_W))
            $fatal(1, "P24_ACTIVATION_REPLAY_SHELL_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            start_stalled_q <= 1'b0;
            start_hold_q <= '0;
        end else begin
            if (start_stalled_q &&
                ({cfg_position_count, cfg_in_h, cfg_in_w, cfg_out_h,
                  cfg_out_w, cfg_in_channels, cfg_in_channel_shift,
                  cfg_group_count, cfg_kernel_size, cfg_stride, cfg_padding,
                  cfg_linear_mode, cfg_depthwise,
                  cfg_external_activation_source, cfg_output_channel_base,
                  cfg_pe_mask, cfg_output_base, cfg_tile_tag} !==
                 start_hold_q))
                $fatal(1,
                    "P24 activation replay descriptor changed while stalled");
            start_stalled_q <= start_valid && !start_ready;
            if (start_valid && !start_ready)
                start_hold_q <= {
                    cfg_position_count, cfg_in_h, cfg_in_w, cfg_out_h,
                    cfg_out_w, cfg_in_channels, cfg_in_channel_shift,
                    cfg_group_count, cfg_kernel_size, cfg_stride, cfg_padding,
                    cfg_linear_mode, cfg_depthwise,
                    cfg_external_activation_source,
                    cfg_output_channel_base, cfg_pe_mask,
                    cfg_output_base, cfg_tile_tag
                };
            if (operator_activation_req_valid && (state_q != S_RUN) &&
                !((state_q == S_OPERATOR_START) &&
                  operator_start_commit_event_q))
                $fatal(1,
                    "P24 activation request escaped before atomic start");
            if (activation_swap_valid && activation_swap_ready && busy)
                $fatal(1, "P24 activation epoch swapped while compute busy");
            if (operator_start_valid &&
                ((!activation_source_configured_q) ||
                 (descriptor_cfg_commits_q != 2'd1) ||
                 (!external_activation_source_q && !provider_busy)))
                $fatal(1,
                    "P24 operator start occurred before provider config");
            if (selected_provider_cfg_fire &&
                (descriptor_cfg_commits_q != 0))
                $fatal(1, "P24 activation source configured twice per tile");
            if (provider_req_valid && external_activation_req_valid)
                $fatal(1, "P24 activation request reached both sources");
            if ((USE_EXTERNAL_COMPUTE != 0) &&
                external_compute_activation_req_valid &&
                external_compute_activation_req_ready &&
                ((|external_compute_activation_req_group[
                    EXTERNAL_GROUP_W-1:GROUP_ADDR_W]) ||
                 (external_compute_activation_req_group >=
                    EXTERNAL_GROUP_W'(((STATIC_SHARED_ARRAY != 0) && private_parallel_ctrl_q && depthwise_q) ? quad_eff_group_count_c : group_count_q))))
                $fatal(1,
                    "P24_EXTERNAL_COMPUTE_GROUP_NARROWING_OVERFLOW");
            if (done && (fault || busy))
                $fatal(1, "P24 activation replay invalid done state");
        end
    end
    // synthesis translate_on
`endif
endmodule
