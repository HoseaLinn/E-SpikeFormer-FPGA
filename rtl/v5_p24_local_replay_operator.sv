`timescale 1ns/1ps

// P24 output-channel-parallel local replay operator.
//
// This module deliberately has no DDR/AXI dependency.  It generates an
// ordered position x input-group request stream to two local providers:
//   * one 32-lane MultiSpike activation record (32 x 3 = 96 bits), and
//   * one compact-resident P24 weight replay record (24 x 32 x signed10).
// The two providers may accept a request on different cycles.  Each provider
// remains ordered, and their ready/valid responses are joined by position and
// group metadata before four physically local 6PE cluster issues in the P24
// production configuration.  The four clusters remain one logical P24 and
// retire one complete result tile together.
//
// A compact tile mask may select any non-zero contiguous-low tail of the
// physical PE array.  Therefore one accepted group performs popcount(mask)
// scalar-output replay operations in parallel.  Bias is consumed on the first
// group only by the wrapped PE cluster.  The result interface returns one
// whole output tile per position.
//
// The PE cluster itself cannot be backpressured.  RESULT_FIFO_DEPTH result
// credits are reserved when a last-group weight request is accepted, before
// the fixed provider and cluster pipelines produce the corresponding batch.
// This makes arbitrary result_ready stalls safe without changing the proven
// cluster datapath.
module v5_p24_local_replay_operator #(
    parameter integer PE_COUNT = 24,
    parameter integer ENABLE_DUAL_POSITION = 0,
    parameter integer DUAL_PE_LIMIT = PE_COUNT,
    parameter bit USE_EXT_DUAL_CLK = 1'b0,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 48,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_GROUPS = 36,
    parameter integer MAX_OUTPUTS = 1000,
    parameter integer TILE_TAG_W = 16,
    // A final-result credit is now reserved at the weight-request launch,
    // three clocks before the joined pair reaches the PE clusters.  Twelve
    // credits cover that fixed reservation lead, the seven-cycle PE tree and
    // the registered result boundary.  This preserves II=1 even for the
    // worst-rate one-group layer while keeping arbitrary result stalls safe.
    parameter integer RESULT_FIFO_DEPTH = 12,
    parameter integer BROADCAST_GROUP_SIZE = 4,
    // Compile-time guard for the exact per-position activation-group mask
    // scheduler.  The runtime qualifier below is sampled only when this
    // parameter is one, so every existing instantiation retains the original
    // contiguous position x group request stream by default.
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    // Sparse selector can be narrower than the dense/Winograd group domain.
    parameter integer MAX_SKIP_GROUPS = MAX_GROUPS,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    // 2026-09-15: exact sparse high-bit correction and C16 paired components.
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    // Default-off op05 specialization.  The resident P24 array and an exact
    // signed10 P8 sidecar consume the same accepted activation/G2 event.
    // Results are returned as ordinary legacy P24 fragments in MAIN->TAIL
    // order, so the existing Conv residual/postprocess path remains exact.
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    // P24 is physically partitioned into four 6PE regions.  Smaller matrix
    // verification configurations retain one cluster unless overridden.
    parameter integer LOCAL_CLUSTER_COUNT = (PE_COUNT == 24) ? 4 : 1,
    parameter integer ENABLE_FULL_NATIVE_PRODUCT = 0,
    parameter integer NATIVE_PRODUCT_PE_COUNT = -1,
    // Reusable default preserves the DW2 baseline; production may select DW4
    // for exact adjacent-tap fusion without changing the dense-mode ABI.
    parameter integer DW_TAPS_PER_PE = 2,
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
    parameter integer ENABLE_R9_DSP_PAIR = 0,
    parameter integer ENABLE_R8_ZERO_HOLD = 0
)(
    input  logic clk,
    input  tri0  dual_clk_ext,
    input  tri0  dual_clear_ext,
    input  logic rst_n,
    input  logic clear,
    // Simulation contract qualifier for an explicit parent fault abort.
    // Ordinary transaction-boundary clear keeps this low.
    input  logic fault_abort_clear,

    input  logic start_valid,
    output logic start_ready,
    input  logic [POSITION_COUNT_W-1:0] cfg_position_count,
    input  logic [GROUP_COUNT_W-1:0] cfg_group_count,
    input  logic cfg_depthwise,
    input tri0 cfg_dual_position,
    input  logic cfg_winograd_f23,
    input  tri0 [2:0] wino_abl_ctrl,
    input  logic [OUTPUT_W-1:0] cfg_output_base,
    input  logic [TILE_TAG_W-1:0] cfg_tile_tag,
    input  logic cfg_activation_zero_group_skip,
    input  logic cfg_op05_p24p8_e32,
    output logic busy,
    output logic done,
    output logic fault,

    // Local activation-store request and ordered response.
    output logic activation_req_valid,
    input  logic activation_req_ready,
    output logic [POS_W-1:0] activation_req_position,
    output logic [GROUP_ADDR_W-1:0] activation_req_group,
    input  logic activation_rsp_valid,
    output logic activation_rsp_ready,
    input  logic [POS_W-1:0] activation_rsp_position,
    input  logic [GROUP_ADDR_W-1:0] activation_rsp_group,
    input  logic [LANES*3-1:0] activation_rsp_spike,
    input  logic [LANES*6-1:0] activation_rsp_winograd_spike,
    input  logic [4:0] activation_rsp_winograd_component,
    input  logic [LANES-1:0] activation_rsp_lane_valid,
    // Depthwise mode carries DW_TAPS_PER_PE private taps and a private
    // lane-valid vector for every physical PE.
    input  logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        activation_rsp_dw_spike,
    input  logic [PE_COUNT*LANES-1:0]
        activation_rsp_pe_lane_valid,

    // Exact dense-mode non-zero group mask, one record per output position.
    // Bits outside cfg_group_count are ignored.  The scheduler always adds
    // the original final group so an all-zero position still launches one
    // first+last transaction, applies bias and returns one result batch.
    input  logic group_mask_valid,
    output logic group_mask_ready,
    input  logic [POS_W-1:0] group_mask_position,
    input  logic [MAX_GROUPS-1:0] group_mask_bits,

    // Directly compatible with the compact staged-buffer replay interface.
    output logic weight_replay_req_valid,
    input  logic weight_replay_req_ready,
    output logic [GROUP_ADDR_W-1:0] weight_replay_req_group,
    input  logic weight_replay_rsp_valid,
    output logic weight_replay_rsp_ready,
    input  logic [PE_COUNT*LANES*BW_W-1:0] weight_replay_rsp_weight,
    input  tri0 [PE_COUNT*LANES*2-1:0] weight_replay_rsp_restore,
    input  logic [PE_COUNT*BW_BIAS-1:0] weight_replay_rsp_bias,
    input  logic [PE_COUNT-1:0] weight_replay_rsp_pe_mask,
    input  logic [GROUP_ADDR_W-1:0] weight_replay_rsp_group,
    input  logic weight_replay_rsp_last_group,
    input  logic [TILE_TAG_W-1:0] weight_replay_rsp_tile_tag,

    // Optional P8 sidecar replay.  Its address is intentionally the same
    // ordered group as the main request; the broker below accepts both
    // requests atomically and requires both fixed-latency responses together.
    output logic tail_weight_replay_req_valid,
    input  logic tail_weight_replay_req_ready,
    output logic [GROUP_ADDR_W-1:0] tail_weight_replay_req_group,
    input  logic tail_weight_replay_rsp_valid,
    output logic tail_weight_replay_rsp_ready,
    input  logic [8*LANES*BW_W-1:0] tail_weight_replay_rsp_weight,
    input  logic [8*BW_BIAS-1:0] tail_weight_replay_rsp_bias,
    input  logic [7:0] tail_weight_replay_rsp_pe_mask,
    input  logic [GROUP_ADDR_W-1:0] tail_weight_replay_rsp_group,
    input  logic tail_weight_replay_rsp_last_group,
    input  logic [TILE_TAG_W-1:0] tail_weight_replay_rsp_tile_tag,

    // One ready/valid batch is the complete P24/P16/P8 result for a position.
    output logic result_valid,
    input  logic result_ready,
    output logic [POS_W-1:0] result_position,
    output logic [OUTPUT_W-1:0] result_output_base,
    output logic [TILE_TAG_W-1:0] result_tile_tag,
    output logic [PE_COUNT-1:0] result_pe_mask,
    output logic [PE_COUNT*BW_ACC-1:0] result_acc,

    // Per-run accounting.  scalar_equivalent_groups / joined_replay_groups
    // is exactly 24, 16, or 8 for the supported masks.
    output logic [63:0] run_cycles,
    output logic [63:0] activation_requests,
    output logic [63:0] weight_replay_requests,
    output logic [63:0] joined_replay_groups,
    output logic [63:0] scalar_equivalent_groups,
    output logic [63:0] result_batches,
    output logic [63:0] source_join_wait_cycles,
    output logic [63:0] result_backpressure_cycles
);
    localparam integer SPIKE_W = LANES * 3;
    localparam integer WEIGHT_ROW_W = LANES * BW_W;
    localparam integer FIFO_PTR_W =
        (RESULT_FIFO_DEPTH <= 1) ? 1 : $clog2(RESULT_FIFO_DEPTH);
    localparam integer FIFO_COUNT_W =
        (RESULT_FIFO_DEPTH <= 1) ? 1 : $clog2(RESULT_FIFO_DEPTH + 1);
    localparam integer LOCAL_PE_COUNT = PE_COUNT / LOCAL_CLUSTER_COUNT;
    localparam integer LOCAL_BROADCAST_GROUP_SIZE =
        (LOCAL_CLUSTER_COUNT > 1) ? LOCAL_PE_COUNT : BROADCAST_GROUP_SIZE;
    localparam integer WEIGHT_RESPONSE_LATENCY = 2;
    localparam integer ALIGN_PIPE_STAGES = WEIGHT_RESPONSE_LATENCY + 1;
    localparam integer GROUP_SELECT_CHUNK_W = 8;
    localparam integer GROUP_SELECT_CHUNK_COUNT =
        (MAX_SKIP_GROUPS + GROUP_SELECT_CHUNK_W - 1) /
        GROUP_SELECT_CHUNK_W;
    localparam integer GROUP_SELECT_PAD_W =
        GROUP_SELECT_CHUNK_COUNT * GROUP_SELECT_CHUNK_W;
    // Lane-valid is the only activation sideband replicated into every PE
    // lane.  Sample it one stage before the final activation/weight join so
    // each physical cluster owns a local register root in the final response
    // cycle.  This preserves the fixed response latency and II=1 while
    // removing the global final-stage lane-valid broadcast cone.
    localparam integer LANE_VALID_PREFETCH_STAGE =
        WEIGHT_RESPONSE_LATENCY - 1;
    localparam integer MIN_RESULT_FIFO_DEPTH =
        ALIGN_PIPE_STAGES + $clog2(LANES) + 4;

    logic running_q;
    logic fault_q;
    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic winograd_f23_q;
    (* equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 32 *)
    logic [LOCAL_CLUSTER_COUNT-1:0] cluster_winograd_f23_q;
    logic [POS_W-1:0] input_position_step_q;
    logic [POS_W-1:0] last_input_position_q;
    logic [1:0] win_component_shift_q;
    logic win_split_c16_q;
    logic [1:0] win_extension_kind_q;
    wire requested_winograd = (ENABLE_WINOGRAD_F23 != 0) && cfg_winograd_f23;
    wire requested_w2d = requested_winograd &&
        ((cfg_group_count==8)||(cfg_group_count==16)||(cfg_group_count==32)||(cfg_group_count==64)||(cfg_group_count==128));
    (* max_fanout = 16 *) logic winograd_2d_q;
    logic [4:0] winograd_layer_id_q;
    logic dual_position_q;
    // V10: every Winograd response carries two tiles (eight results per pair).
    wire start_replay = requested_w2d;
    wire [3:0] result_quantum = winograd_2d_q ? 4'd8 : (dual_position_q ? 4'd2 : 4'd1);
    // Completion control is intentionally narrow and independent of the
    // 64-bit performance counter.  A 64-bit increment-plus-compare formerly
    // placed seventeen CARRY4 levels directly on running_q/D.
    logic [POSITION_COUNT_W-1:0] results_remaining_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    // The final group is phase-static.  Register it once at start so request,
    // response and sparse-mask control never recompute group_count_q - 1 on
    // their active-cycle timing paths.
    logic [GROUP_ADDR_W-1:0] last_group_q;
    // Register the complete legal-group prefix once at start.  Sparse-mask
    // sanitization then becomes a local bitwise operation instead of sending
    // last_group_q through a 72-bit boundary decoder on every request.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 8, shreg_extract = "no" *)
    logic [MAX_SKIP_GROUPS-1:0] valid_group_mask_q;
    // The mode is phase-static.  Keep one registered copy beside each local
    // 6PE cluster so it never becomes a 24x32-lane global select net.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 8, shreg_extract = "no" *)
    logic [LOCAL_CLUSTER_COUNT-1:0] cluster_depthwise_q;
    // Verification-only compatible observation point.  Functional data and
    // control use the per-cluster replicas above; synthesis removes this
    // unconsumed alias from production hierarchy.
    logic depthwise_q;
    assign depthwise_q = cluster_depthwise_q[0];
    logic [OUTPUT_W-1:0] output_base_q;
    logic [TILE_TAG_W-1:0] tile_tag_q;
    logic activation_zero_group_skip_q;
    logic op05_p24p8_e32_q;
    logic dual_1grp_gap_q;
    (* equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 32 *)
    logic [LOCAL_CLUSTER_COUNT-1:0] cluster_dual_position_q;
    wire requested_dual=(ENABLE_DUAL_POSITION!=0)&&cfg_dual_position;
    logic run_epoch_q;

    // The activation and weight sources have different fixed/elastic
    // latencies.  Independent ordered cursors let each source fill its own
    // local queue instead of forcing the faster source to wait for the
    // slower source at every request.  Responses remain strictly ordered and
    // are still joined atomically by response_position_q/response_group_q.
    logic [POS_W-1:0] activation_request_position_q;
    logic [GROUP_ADDR_W-1:0] activation_request_group_q;
    logic [POS_W-1:0] weight_request_position_q;
    logic [GROUP_ADDR_W-1:0] weight_request_group_q;
    logic all_activation_requests_issued_q;
    logic all_weight_requests_issued_q;

    logic [POS_W-1:0] response_position_q;
    logic [GROUP_ADDR_W-1:0] response_group_q;
    logic all_responses_joined_q;
    logic mask_seen_q;
    logic [PE_COUNT-1:0] run_pe_mask_q;

    logic start_fire;
    logic activation_req_fire;
    logic weight_req_fire;
    logic weight_launch_base_valid;
    logic group_mask_fire;

    logic group_mask_loaded_q;
    // Next-position certificate is read while the current group stream issues.
    // The active selection never depends combinationally on the sidecar bus.
    logic next_group_mask_valid_q;
    logic [MAX_SKIP_GROUPS-1:0] next_group_mask_q;
    logic [POS_W-1:0] group_mask_receive_position_q;
    logic group_mask_receive_complete_q;
    logic [MAX_SKIP_GROUPS-1:0] pending_group_mask_q;
    logic [MAX_SKIP_GROUPS-1:0] group_mask_load_bits;
    logic [MAX_SKIP_GROUPS-1:0] final_group_onehot;
    logic [MAX_SKIP_GROUPS-1:0] selected_group_mask;
    logic [MAX_SKIP_GROUPS-1:0] selected_group_onehot;
    logic [MAX_SKIP_GROUPS-1:0] selected_group_remaining_mask;
    logic [GROUP_ADDR_W-1:0] selected_group;
    logic selected_group_found;
    logic selected_group_is_last;
    logic group_mask_bypass_valid;
    logic position_has_issued_group_q;
    logic launch_first;

    logic response_metadata_ok;
    logic response_mask_ok;
    logic response_pair_valid;
    logic response_pair_ready;
    logic response_pair_fire;
    logic response_pair_is_last;
    logic result_credit_available;
    logic launch_last;
    logic launch_result_credit;
    logic launch_contract_fault;
    logic activation_launch_metadata_ok;
    logic activation_launch_metadata_fault;

    // Weight replay is launched only after the matching activation response
    // and final-result credit have been reserved.  The compact active-row
    // provider has a fixed two-cycle response latency, so the activation
    // payload advances through this narrow-side alignment pipe while the much
    // wider weight row remains resident beside the four local PE clusters.
    logic [ALIGN_PIPE_STAGES-1:0] activation_align_valid_q;
    logic [POS_W-1:0] activation_align_position_q
        [0:ALIGN_PIPE_STAGES-1];
    logic [GROUP_ADDR_W-1:0] activation_align_group_q
        [0:ALIGN_PIPE_STAGES-1];
    logic [ALIGN_PIPE_STAGES-1:0] activation_align_first_q;
    // 2026-09-20: retain exact 3-cycle latency in FFs to free scarce LUTs.
    (* shreg_extract = "no" *)
    logic [LANES*3-1:0] activation_align_spike_q
        [0:ALIGN_PIPE_STAGES-1];
    // 2026-09-20: retain exact 3-cycle latency in FFs to free scarce LUTs.
    (* shreg_extract = "no" *)
    logic [LANES*6-1:0] activation_align_win_spike_q
        [0:ALIGN_PIPE_STAGES-1];
    logic [4:0] activation_align_component_q [0:ALIGN_PIPE_STAGES-1];
    logic [LANES-1:0] activation_align_lane_valid_q
        [0:ALIGN_PIPE_STAGES-1];
    // This three-cycle alignment is deliberately implemented in FFs.
    // Production is LUT-limited; preserve all three payload registers
    // and the existing unconditional shift instead of consuming one
    // LUT-SRL per private DW tap bit. Validity and latency are unchanged.
    (* shreg_extract = "no" *)
    logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        activation_align_dw_spike_q [0:ALIGN_PIPE_STAGES-1];
    logic [PE_COUNT*LANES-1:0]
        activation_align_pe_lane_valid_q [0:ALIGN_PIPE_STAGES-1];

    // Response metadata checking and scalar-equivalent accounting retire
    // through this always-ready one-entry stage.  The ingress may still
    // accept one ordered response pair every clock; the wide response mask
    // now ends at a 6-bit popcount register and a one-bit diagnostic
    // register instead of feeding fault_q or a 64-bit accumulator directly.
    logic response_audit_valid_q;
    logic response_audit_fault_q;
    logic [5:0] response_audit_scalar_groups_q;
    logic response_audit_fault_fire;

    logic cluster_in_valid;
    logic cluster_in_ready;
    logic [PE_COUNT-1:0] cluster_in_first;
    logic [PE_COUNT-1:0] cluster_in_last;
    logic [PE_COUNT*POS_W-1:0] cluster_in_pos;
    logic [PE_COUNT*BW_ACC-1:0] cluster_in_bias;
`ifdef V5_SIM_ASSERTS
    // Compatibility observation point for the parameter-matrix testbench.
    // Production synthesis never sees this reassembled global bus; cluster
    // inputs consume only their physical local replicas below.
    logic [PE_COUNT*LANES-1:0] cluster_in_lane_valid;
`endif
    logic [PE_COUNT-1:0] cluster_out_valid;
    logic [PE_COUNT*POS_W-1:0] cluster_out_pos;
    logic [PE_COUNT*BW_ACC-1:0] cluster_out_acc;
    logic cluster_result_valid;
    logic [LOCAL_CLUSTER_COUNT-1:0] cluster_in_ready_vec;

    logic [FIFO_PTR_W-1:0] result_wr_ptr_q;
    logic [FIFO_PTR_W-1:0] result_rd_ptr_q;
    // The wide accumulator FIFO is physically banked per PE.  KEEP prevents
    // Vivado from merging the synchronized local address copies back into the
    // high-fanout master pointer that only addresses position/mask metadata.
    (* keep = "true" *)
    logic [FIFO_PTR_W-1:0] result_wr_ptr_pe_q [0:PE_COUNT-1];
    (* keep = "true" *)
    logic [FIFO_PTR_W-1:0] result_rd_ptr_pe_q [0:PE_COUNT-1];
    logic [FIFO_COUNT_W-1:0] result_fifo_count_q;
    logic [FIFO_COUNT_W-1:0] reserved_results_q;
    (* ram_style = "distributed" *)
    logic [POS_W-1:0] result_position_mem [0:RESULT_FIFO_DEPTH-1];
    (* ram_style = "distributed" *)
    logic [PE_COUNT-1:0] result_mask_mem [0:RESULT_FIFO_DEPTH-1];
    logic [PE_COUNT*BW_ACC-1:0] result_acc_bank_rdata;
    logic p24_native_result_valid;
    logic p24_native_result_ready;
    logic [POS_W-1:0] p24_native_result_position;
    logic [PE_COUNT-1:0] p24_native_result_mask;
    logic [PE_COUNT*BW_ACC-1:0] p24_native_result_acc;
    logic p24_native_result_fire;
    logic result_fire;

    logic tail_event_ready;
    logic tail_reserve_result_valid;
    logic tail_reserve_result_ready;
    logic tail_result_valid;
    logic tail_result_ready;
    logic [POS_W-1:0] tail_result_position;
    logic [OUTPUT_W-1:0] tail_result_output_base;
    logic [TILE_TAG_W-1:0] tail_result_tile_tag;
    logic [7:0] tail_result_pe_mask;
    logic [8*BW_ACC-1:0] tail_result_acc;
    logic tail_result_epoch;
    logic tail_array_quiescent;
    logic tail_array_fault;
    logic [8*BW_ACC-1:0] tail_bias_extended;

    logic fragment_valid;
    logic fragment_ready;
    logic [POS_W-1:0] fragment_position;
    logic [OUTPUT_W-1:0] fragment_output_base;
    logic [TILE_TAG_W-1:0] fragment_tile_tag;
    logic [PE_COUNT-1:0] fragment_pe_mask;
    logic [PE_COUNT*BW_ACC-1:0] fragment_acc;
    logic fragment_frame_done;
    logic fragment_quiescent;
    logic fragment_fault;

    integer pack_pe_i;
    integer result_seq_pe_i;
    integer align_seq_i;
    integer payload_align_seq_i;
    integer valid_group_i;

    // Keep each accumulator lane as an independent 1W/asynchronous-read
    // distributed-RAM bank.  A procedural loop writing the full two-
    // dimensional array is prone to flattening into RESULT_FIFO_DEPTH x
    // PE_COUNT x BW_ACC flip-flops.  Static generate indices give Vivado one
    // narrow memory and one local write/read address per PE while preserving
    // the original zero-cycle FIFO read contract.
    generate
        for (genvar result_bank_pe = 0;
             result_bank_pe < PE_COUNT;
             result_bank_pe = result_bank_pe + 1) begin : g_result_acc_lutram
            (* ram_style = "distributed" *)
            logic [BW_ACC-1:0]
                result_acc_bank_mem [0:RESULT_FIFO_DEPTH-1];

            always_ff @(posedge clk) begin
                if (rst_n && !clear &&
                    cluster_out_valid[result_bank_pe])
                    result_acc_bank_mem[
                        result_wr_ptr_pe_q[result_bank_pe]] <=
                        cluster_out_acc[
                            result_bank_pe*BW_ACC +: BW_ACC];
            end

            assign result_acc_bank_rdata[
                result_bank_pe*BW_ACC +: BW_ACC] =
                result_acc_bank_mem[
                    result_rd_ptr_pe_q[result_bank_pe]];
        end
    endgenerate

    // Zero-extra-DSP in-cluster Dual-Position: u_pe_cluster computes (2k, 2k+1)
    // directly inside its existing DSP48E2 array and emits (even, odd) over two
    // consecutive beats into the native result FIFO (result_quantum = 2).

    function automatic logic supported_pe_mask(
        input logic [PE_COUNT-1:0] mask
    );
        logic zero_seen;
        logic contiguous_low;
        integer index;
        begin
            zero_seen = 1'b0;
            contiguous_low = (mask != '0);
            for (index = 0; index < PE_COUNT; index = index + 1) begin
                if (!mask[index])
                    zero_seen = 1'b1;
                else if (zero_seen)
                    contiguous_low = 1'b0;
            end
            supported_pe_mask = contiguous_low;
        end
    endfunction

    function automatic [5:0] pe_mask_popcount(
        input logic [PE_COUNT-1:0] mask
    );
        logic [31:0] padded_mask;
        logic [1:0] pair_sum [0:15];
        logic [2:0] quad_sum [0:7];
        logic [3:0] oct_sum [0:3];
        logic [4:0] half_sum [0:1];
        integer index;
        begin
            // A serial ``count = count + mask[index]`` synthesized into a
            // carry chain on the response-control path.  Pad to a power of
            // two and keep every reduction level explicit so P8..P24 all use
            // a five-level balanced tree.
            padded_mask = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                padded_mask[index] = mask[index];
            for (index = 0; index < 16; index = index + 1)
                pair_sum[index] = padded_mask[2*index] +
                                  padded_mask[2*index + 1];
            for (index = 0; index < 8; index = index + 1)
                quad_sum[index] = pair_sum[2*index] +
                                  pair_sum[2*index + 1];
            for (index = 0; index < 4; index = index + 1)
                oct_sum[index] = quad_sum[2*index] +
                                 quad_sum[2*index + 1];
            half_sum[0] = oct_sum[0] + oct_sum[1];
            half_sum[1] = oct_sum[2] + oct_sum[3];
            pe_mask_popcount = half_sum[0] + half_sum[1];
        end
    endfunction

    function automatic [FIFO_PTR_W-1:0] fifo_next_ptr(
        input logic [FIFO_PTR_W-1:0] ptr
    );
        begin
            if (ptr == FIFO_PTR_W'(RESULT_FIFO_DEPTH - 1))
                fifo_next_ptr = '0;
            else
                fifo_next_ptr = ptr + 1'b1;
        end
    endfunction

    function automatic [7:0] lowest_onehot8(input logic [7:0] bits);
        begin
            casez (bits)
                8'b???????1: lowest_onehot8 = 8'h01;
                8'b??????10: lowest_onehot8 = 8'h02;
                8'b?????100: lowest_onehot8 = 8'h04;
                8'b????1000: lowest_onehot8 = 8'h08;
                8'b???10000: lowest_onehot8 = 8'h10;
                8'b??100000: lowest_onehot8 = 8'h20;
                8'b?1000000: lowest_onehot8 = 8'h40;
                8'b10000000: lowest_onehot8 = 8'h80;
                default: lowest_onehot8 = 8'h00;
            endcase
        end
    endfunction

    function automatic [2:0] onehot8_index(input logic [7:0] onehot);
        begin
            case (onehot)
                8'h02: onehot8_index = 3'd1;
                8'h04: onehot8_index = 3'd2;
                8'h08: onehot8_index = 3'd3;
                8'h10: onehot8_index = 3'd4;
                8'h20: onehot8_index = 3'd5;
                8'h40: onehot8_index = 3'd6;
                8'h80: onehot8_index = 3'd7;
                default: onehot8_index = 3'd0;
            endcase
        end
    endfunction

    // valid_group_mask_q is the phase-static prefix 0..last_group.  Its only
    // 1->0 boundary identifies the final-group sentinel, so sanitization is
    // an entirely local bitwise operation.  All out-of-range bits are removed
    // and an all-zero input still requests the final group exactly once.
    assign final_group_onehot =
        valid_group_mask_q & ~(valid_group_mask_q >> 1);
    assign group_mask_load_bits =
        (group_mask_bits[MAX_SKIP_GROUPS-1:0] & valid_group_mask_q) | final_group_onehot;

    // Consume the position mask into local state before issuing its first
    // activation request.  The former same-cycle bypass connected the shared
    // cut read-pointer/payload mux directly to the request-position CE cone.
    // One control cycle per sparse position keeps the request II unchanged
    // once a mask is loaded and removes that cross-boundary path.
    assign group_mask_bypass_valid = 1'b0;
    assign selected_group_mask = pending_group_mask_q;

    always_comb begin : select_masked_activation_group
        integer chunk_index;
        logic [GROUP_SELECT_PAD_W-1:0] selected_mask_padded;
        logic [GROUP_SELECT_PAD_W-1:0] selected_onehot_padded;
        logic [7:0] chunk_onehot [0:GROUP_SELECT_CHUNK_COUNT-1];
        logic [GROUP_SELECT_CHUNK_COUNT-1:0] chunk_valid;
        logic [15:0] chunk_valid_padded;
        logic [15:0] chunk_select_onehot_padded;
        logic [7:0] low_chunk_onehot;
        logic [7:0] high_chunk_onehot;

        selected_mask_padded = '0;
        selected_mask_padded[MAX_SKIP_GROUPS-1:0] = selected_group_mask;
        selected_onehot_padded = '0;
        chunk_valid = '0;
        for (chunk_index = 0;
             chunk_index < GROUP_SELECT_CHUNK_COUNT;
             chunk_index = chunk_index + 1) begin
            chunk_onehot[chunk_index] = lowest_onehot8(
                selected_mask_padded[
                    chunk_index*GROUP_SELECT_CHUNK_W +:
                    GROUP_SELECT_CHUNK_W]);
            chunk_valid[chunk_index] = |chunk_onehot[chunk_index];
        end

        // Two eight-chunk encoders cover both 72-group direct mode and the
        // 96-group F23 shape without a long per-group priority chain.
        chunk_valid_padded = '0;
        chunk_valid_padded[GROUP_SELECT_CHUNK_COUNT-1:0] = chunk_valid;
        low_chunk_onehot = lowest_onehot8(chunk_valid_padded[7:0]);
        high_chunk_onehot = lowest_onehot8(chunk_valid_padded[15:8]);
        chunk_select_onehot_padded = '0;
        if (|low_chunk_onehot)
            chunk_select_onehot_padded[7:0] = low_chunk_onehot;
        else
            chunk_select_onehot_padded[15:8] = high_chunk_onehot;

        selected_group = '0;
        selected_group_found = |chunk_select_onehot_padded;
        for (chunk_index = 0;
             chunk_index < GROUP_SELECT_CHUNK_COUNT;
             chunk_index = chunk_index + 1) begin
            if (chunk_select_onehot_padded[chunk_index]) begin
                selected_onehot_padded[
                    chunk_index*GROUP_SELECT_CHUNK_W +:
                    GROUP_SELECT_CHUNK_W] = chunk_onehot[chunk_index];
                selected_group = GROUP_ADDR_W'(
                    chunk_index*GROUP_SELECT_CHUNK_W +
                    integer'(onehot8_index(chunk_onehot[chunk_index])));
            end
        end
        selected_group_onehot =
            selected_onehot_padded[MAX_SKIP_GROUPS-1:0];
    end

    // The sanitizer always inserts the final-group sentinel and removes every
    // bit above it.  Therefore the selected lowest group is the final group
    // exactly when clearing its one-hot leaves no pending bit.  Deriving the
    // condition from the already-local mask removes last_group_q from the
    // request/cursor update cone without changing the sparse request order.
    assign selected_group_remaining_mask =
        selected_group_mask & ~selected_group_onehot;
    assign selected_group_is_last = !(|selected_group_remaining_mask);

    localparam integer PE_PTR_RST_GROUPS = (PE_COUNT + 3) / 4;
    logic start_ready_base_c;
    logic [PE_PTR_RST_GROUPS-1:0] pe_ptr_rst_grp_c;

    assign busy = running_q;
    assign fault = fault_q;
    assign start_ready_base_c = !running_q && !fault_q &&
                                !(|activation_align_valid_q) &&
                                !response_audit_valid_q &&
                                (result_fifo_count_q == 0) &&
                                (reserved_results_q == 0) &&
                                tail_array_quiescent && fragment_quiescent;
    assign start_ready = rst_n && !clear && start_ready_base_c;
    assign start_fire = start_valid && start_ready;

    always_comb begin
        for (int g = 0; g < PE_PTR_RST_GROUPS; g++)
            pe_ptr_rst_grp_c[g] = !rst_n || clear ||
                                  (start_valid && start_ready_base_c);
    end

    assign group_mask_ready = running_q && !fault_q &&
                              activation_zero_group_skip_q &&
                              !all_activation_requests_issued_q &&
                              !next_group_mask_valid_q &&
                              !group_mask_receive_complete_q;
    assign group_mask_fire = group_mask_valid && group_mask_ready;

    assign activation_req_valid = running_q && !fault_q &&
                                  !all_activation_requests_issued_q &&
                                  (!activation_zero_group_skip_q ||
                                   (group_mask_loaded_q &&
                                    selected_group_found));
    assign activation_req_position = activation_request_position_q;
    assign activation_req_group = activation_zero_group_skip_q ?
                                  selected_group :
                                  activation_request_group_q;
    assign activation_req_fire = activation_req_valid &&
                                 activation_req_ready;

    assign launch_last = activation_rsp_valid &&
        (activation_rsp_group == last_group_q) && !activation_rsp_winograd_component[4];
    assign launch_first = !position_has_issued_group_q;
    assign launch_result_credit = !launch_last || result_credit_available;
    assign activation_launch_metadata_ok =
        (activation_rsp_position == weight_request_position_q) &&
        (activation_zero_group_skip_q ?
            (activation_rsp_group >= weight_request_group_q) :
            (activation_rsp_group == weight_request_group_q)) &&
        (activation_rsp_group < group_count_q) &&
        (!winograd_f23_q ||
         ((activation_rsp_winograd_component[3:0] ==
          (win_split_c16_q ? (winograd_2d_q ? 4'(activation_rsp_group<<1) : {2'b0,activation_rsp_group[0],1'b0}) :
           (winograd_2d_q ? 4'(activation_rsp_group >> win_component_shift_q) :
            {2'b0,2'(activation_rsp_group >> win_component_shift_q)}))) &&
          (!activation_rsp_winograd_component[4] || winograd_2d_q)));
    assign activation_launch_metadata_fault = running_q && !fault_q &&
        !all_weight_requests_issued_q && activation_rsp_valid &&
        !activation_launch_metadata_ok;
    // A weight request is also the fixed-latency response reservation.  Pop
    // the matching activation only on the same handshake, then hold all
    // downstream capacity for the two-cycle resident-weight response.
    assign weight_launch_base_valid = running_q && !fault_q &&
                                      !all_weight_requests_issued_q &&
                                      !dual_1grp_gap_q &&
                                      activation_rsp_valid &&
                                      activation_launch_metadata_ok &&
                                      launch_result_credit &&
                                      cluster_in_ready;
    // Both resident banks must accept the same group on the same edge.  Each
    // READY is independent of VALID, so these cross-qualifiers cannot form a
    // combinational loop.
    assign weight_replay_req_valid = weight_launch_base_valid &&
        (!op05_p24p8_e32_q ||
         (tail_weight_replay_req_ready &&
          (!launch_last || tail_reserve_result_ready)));
    assign tail_weight_replay_req_valid = weight_launch_base_valid &&
        op05_p24p8_e32_q && weight_replay_req_ready &&
        (!launch_last || tail_reserve_result_ready);
    assign weight_replay_req_group = activation_rsp_group;
    assign tail_weight_replay_req_group = activation_rsp_group;
    assign weight_req_fire = weight_launch_base_valid &&
                             weight_replay_req_ready &&
                             (!op05_p24p8_e32_q ||
                              (tail_weight_replay_req_ready &&
                               (!launch_last ||
                                tail_reserve_result_ready)));
    assign tail_reserve_result_valid =
        op05_p24p8_e32_q && weight_req_fire && launch_last;

    assign response_mask_ok = supported_pe_mask(weight_replay_rsp_pe_mask) &&
                              (integer'(output_base_q) +
                               integer'(pe_mask_popcount(
                                   weight_replay_rsp_pe_mask)) <=
                               MAX_OUTPUTS) &&
                              (!mask_seen_q ||
                               (weight_replay_rsp_pe_mask == run_pe_mask_q));
    assign response_metadata_ok =
        (activation_align_position_q[WEIGHT_RESPONSE_LATENCY] ==
         response_position_q) &&
        (activation_zero_group_skip_q ?
            (activation_align_group_q[WEIGHT_RESPONSE_LATENCY] >=
             response_group_q) :
            (activation_align_group_q[WEIGHT_RESPONSE_LATENCY] ==
             response_group_q)) &&
        (activation_align_group_q[WEIGHT_RESPONSE_LATENCY] <
         group_count_q) &&
        (weight_replay_rsp_group ==
         activation_align_group_q[WEIGHT_RESPONSE_LATENCY]) &&
        (weight_replay_rsp_last_group ==
         (activation_align_group_q[WEIGHT_RESPONSE_LATENCY] ==
          last_group_q)) &&
        (weight_replay_rsp_tile_tag == tile_tag_q) && response_mask_ok &&
        (!op05_p24p8_e32_q ||
         ((tail_weight_replay_rsp_group ==
           activation_align_group_q[WEIGHT_RESPONSE_LATENCY]) &&
          (tail_weight_replay_rsp_last_group ==
           response_pair_is_last) &&
          (tail_weight_replay_rsp_tile_tag ==
           TILE_TAG_W'(16'h0501)) &&
          (tail_weight_replay_rsp_pe_mask == 8'hff)));
    assign response_pair_valid =
                                 activation_align_valid_q[
                                     WEIGHT_RESPONSE_LATENCY] &&
                                 weight_replay_rsp_valid &&
                                 (!op05_p24p8_e32_q ||
                                  tail_weight_replay_rsp_valid);
    assign response_pair_is_last =
        (activation_align_group_q[WEIGHT_RESPONSE_LATENCY] ==
         last_group_q) && !activation_align_component_q[WEIGHT_RESPONSE_LATENCY][4];

    assign p24_native_result_valid = (result_fifo_count_q != 0);
    assign p24_native_result_position =
        result_position_mem[result_rd_ptr_q];
    assign p24_native_result_mask = result_mask_mem[result_rd_ptr_q];
    assign p24_native_result_acc = result_acc_bank_rdata;
    assign p24_native_result_ready = op05_p24p8_e32_q ?
                                     fragment_ready : result_ready;
    assign p24_native_result_fire = p24_native_result_valid &&
                                    p24_native_result_ready;

    assign result_valid = op05_p24p8_e32_q ?
                          fragment_valid : p24_native_result_valid;
    assign result_position = op05_p24p8_e32_q ?
                             fragment_position : p24_native_result_position;
    assign result_pe_mask = op05_p24p8_e32_q ?
                            fragment_pe_mask : p24_native_result_mask;
    assign result_output_base = op05_p24p8_e32_q ?
                                fragment_output_base : output_base_q;
    assign result_tile_tag = op05_p24p8_e32_q ?
                             fragment_tile_tag : tile_tag_q;
    assign result_fire = result_valid && result_ready;
    assign result_acc = op05_p24p8_e32_q ?
                        fragment_acc : p24_native_result_acc;

    // A result consumed on this edge returns its credit in time for a new
    // last-group launch on the same edge.
    assign result_credit_available =
        (reserved_results_q <= RESULT_FIFO_DEPTH-result_quantum) ||
        (p24_native_result_fire && (reserved_results_q <= RESULT_FIFO_DEPTH-result_quantum+1));
    // Result capacity was reserved at launch and the PE clusters are
    // permanently input-ready.  Consequently the registered alignment token,
    // not running/result combinational logic, is the response credit seen by
    // the compact provider.
    assign response_pair_ready = running_q &&
        !all_responses_joined_q &&
        cluster_in_ready &&
        (!op05_p24p8_e32_q || tail_event_ready);
    assign activation_rsp_ready = weight_req_fire;
    // A launched response is always drained, including a response from the
    // already-discarded tail of a fault epoch.  Only the aligned/running case
    // is allowed to enter the PE clusters.
    assign weight_replay_rsp_ready = rst_n && !clear &&
                                     activation_align_valid_q[
                                         WEIGHT_RESPONSE_LATENCY];
    assign tail_weight_replay_rsp_ready = rst_n && !clear &&
        op05_p24p8_e32_q &&
        activation_align_valid_q[WEIGHT_RESPONSE_LATENCY];
    assign response_pair_fire = response_pair_valid && response_pair_ready;
    assign launch_contract_fault = running_q &&
        ((activation_align_valid_q[WEIGHT_RESPONSE_LATENCY] ^
          weight_replay_rsp_valid) ||
         (op05_p24p8_e32_q &&
          (activation_align_valid_q[WEIGHT_RESPONSE_LATENCY] ^
           tail_weight_replay_rsp_valid)) ||
         (op05_p24p8_e32_q &&
          (weight_replay_rsp_valid ^ tail_weight_replay_rsp_valid)));
    assign response_audit_fault_fire = response_audit_valid_q &&
                                       response_audit_fault_q;
    // Metadata is diagnostic, not current-payload flow control.  Once the
    // ordered pair has fired, issue it to the clusters unconditionally and
    // capture a compact audit record.  A malformed record raises fault_q on
    // the following edge.  A faulted run is discarded and cleared by the
    // owning endpoint, so allowing that dead transaction into the fixed-
    // latency cluster is safe.  This removes mask popcount, bounds checks and
    // scoreboard compares from the cluster valid pipeline.
    // V10. The feeder sends both 2x2 tiles of a pair in one response. The left tile rides on the low
    // bits of the depthwise bus, which is idle in Winograd mode, and enters the high DSP field.
    localparam bit PAIR_CAPABLE = ENABLE_WINOGRAD_F23 && ENABLE_R9_DSP_PAIR &&
        ENABLE_DUAL_POSITION && DUAL_PE_LIMIT >= PE_COUNT && LANES == 32 &&
        RESULT_FIFO_DEPTH >= 8 && (NATIVE_PRODUCT_PE_COUNT >= LOCAL_PE_COUNT ||
        (NATIVE_PRODUCT_PE_COUNT < 0 && ENABLE_FULL_NATIVE_PRODUCT));
    logic [LANES*6-1:0] prior_factor_q;
    wire [LANES*6-1:0] left_align_q = activation_align_dw_spike_q[0][LANES*6-1:0];
    logic paired_q;
    always_ff @(posedge clk) begin
        if (activation_align_valid_q[0] && winograd_2d_q) prior_factor_q <= left_align_q;
        paired_q <= PAIR_CAPABLE && winograd_2d_q;
    end
    logic pair_issue_q;
    always_ff @(posedge clk) begin
        pair_issue_q <= paired_q;
    end

    assign cluster_in_valid = response_pair_fire;
    always_comb begin
        cluster_in_first = weight_replay_rsp_pe_mask &
            {PE_COUNT{activation_align_first_q[
                WEIGHT_RESPONSE_LATENCY]}};
        cluster_in_last = weight_replay_rsp_pe_mask &
            {PE_COUNT{response_pair_is_last}};
        cluster_in_pos = '0;
        cluster_in_bias = '0;
        for (pack_pe_i = 0; pack_pe_i < PE_COUNT;
             pack_pe_i = pack_pe_i + 1) begin
            logic signed [BW_BIAS-1:0] compact_bias;
            compact_bias = $signed(weight_replay_rsp_bias[
                pack_pe_i*BW_BIAS +: BW_BIAS]);
            cluster_in_pos[pack_pe_i*POS_W +: POS_W] =
                activation_align_position_q[WEIGHT_RESPONSE_LATENCY];
            cluster_in_bias[pack_pe_i*BW_ACC +: BW_ACC] = {
                {(BW_ACC-BW_BIAS){compact_bias[BW_BIAS-1]}},
                compact_bias
            };
        end
    end

    assign cluster_in_ready = &cluster_in_ready_vec;

    generate
        for (genvar local_cluster = 0;
             local_cluster < LOCAL_CLUSTER_COUNT;
             local_cluster = local_cluster + 1) begin : g_local_pe_cluster
            localparam integer PE_BASE = local_cluster * LOCAL_PE_COUNT;

            // P33 physical cut: the former final-stage dense lane-valid root
            // drove all four clusters (and ultimately every PE lane).  These
            // replicas prefetch the immediately preceding fixed align stage.
            // At the following edge they are therefore cycle-identical to
            // activation_align_*[WEIGHT_RESPONSE_LATENCY], but live beside
            // only one 6PE cluster.  Payload registers shift unconditionally
            // so there is no new CE/control cone and response II remains one.
            (* keep = "true", equivalent_register_removal = "no",
               max_fanout = 8, shreg_extract = "no" *)
            logic [LANES-1:0] dense_lane_valid_local_q;
            (* keep = "true", equivalent_register_removal = "no",
               max_fanout = 2, shreg_extract = "no" *)
            logic [LOCAL_PE_COUNT*LANES-1:0]
                pe_lane_valid_local_q;
            logic [LOCAL_PE_COUNT*LANES-1:0]
                cluster_lane_valid_local;

            // A10: replicate the existing final payload stage at each cluster.
            // Prefetching the previous stage preserves latency and II exactly;
            // no control/valid delay or arithmetic change is introduced.
            (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
            logic [LANES*3-1:0] spike_local_q;
            (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
            logic [LANES*6-1:0] win_spike_local_q;
            // R8: zero flags of the cluster-local payload registers. Same load
            // enables as the payload, so each flag always describes its register.
            (* keep = "true", equivalent_register_removal = "no", max_fanout = 8, shreg_extract = "no" *)
            logic [LANES-1:0] z_spike_local_q = '0, z_odd_local_q = '0, z_win_local_q = '0;
            (* keep = "true", equivalent_register_removal = "no", max_fanout = 64, shreg_extract = "no" *)
            logic [LOCAL_PE_COUNT-1:0] pe_issue_ce_local_q = {LOCAL_PE_COUNT{1'b1}};

            (* max_fanout=12 *) logic [LANES*6-1:0] prior_local_q;
            always_ff @(posedge clk)
                if (activation_align_valid_q[LANE_VALID_PREFETCH_STAGE] && paired_q)
                    prior_local_q <= prior_factor_q;      // the feeder zeroes the unused field in single-tile mode
            always_ff @(posedge clk) begin
                pe_issue_ce_local_q <=
                    {LOCAL_PE_COUNT{activation_align_valid_q[LANE_VALID_PREFETCH_STAGE]}};
                if (activation_align_valid_q[LANE_VALID_PREFETCH_STAGE]) begin
                    if (!cluster_depthwise_q[local_cluster]) spike_local_q <= activation_align_spike_q[LANE_VALID_PREFETCH_STAGE];
                    if (ENABLE_R8_ZERO_HOLD != 0 && !cluster_depthwise_q[local_cluster])
                        for (int zl = 0; zl < LANES; zl++)
                            z_spike_local_q[zl] <= (activation_align_spike_q[LANE_VALID_PREFETCH_STAGE][zl*3+:3] == 3'd0);
                    dense_lane_valid_local_q <=
                        activation_align_lane_valid_q[
                            LANE_VALID_PREFETCH_STAGE];
                end
                if ((winograd_f23_q || cluster_dual_position_q[local_cluster]) &&
                    activation_align_valid_q[LANE_VALID_PREFETCH_STAGE]) begin
                    win_spike_local_q[95:0] <= activation_align_win_spike_q[LANE_VALID_PREFETCH_STAGE][95:0];
                    if (ENABLE_R8_ZERO_HOLD != 0)
                        for (int zl = 0; zl < LANES; zl++)
                            z_odd_local_q[zl] <= (activation_align_win_spike_q[LANE_VALID_PREFETCH_STAGE][zl*3+:3] == 3'd0);
                end
                if (winograd_f23_q && activation_align_valid_q[LANE_VALID_PREFETCH_STAGE]) begin
                    win_spike_local_q[LANES*6-1:96] <= activation_align_win_spike_q[LANE_VALID_PREFETCH_STAGE][LANES*6-1:96];
                    if (ENABLE_R8_ZERO_HOLD != 0)
                        for (int zl = 0; zl < LANES; zl++)
                            z_win_local_q[zl] <= (activation_align_win_spike_q[LANE_VALID_PREFETCH_STAGE][zl*6+:6] == 6'd0);
                end
                if (cluster_depthwise_q[local_cluster] &&
                    activation_align_valid_q[LANE_VALID_PREFETCH_STAGE]) begin
                    pe_lane_valid_local_q <=
                        activation_align_pe_lane_valid_q[
                            LANE_VALID_PREFETCH_STAGE][
                            PE_BASE*LANES +: LOCAL_PE_COUNT*LANES];
                end
            end

            for (genvar local_pe = 0; local_pe < LOCAL_PE_COUNT;
                 local_pe = local_pe + 1) begin : g_lane_valid_select
                assign cluster_lane_valid_local[
                    local_pe*LANES +: LANES] =
                    cluster_depthwise_q[local_cluster] ?
                    pe_lane_valid_local_q[
                        local_pe*LANES +: LANES] :
                    dense_lane_valid_local_q;
            end

`ifdef V5_SIM_ASSERTS
            assign cluster_in_lane_valid[
                PE_BASE*LANES +: LOCAL_PE_COUNT*LANES] =
                cluster_lane_valid_local;
`endif

            // The hierarchy boundary and the cluster-local input registers
            // keep the four 6PE cones physically independent.  Only the
            // 96-bit dense Spike record is fanned to four cluster roots; all
            // weight, bias, mask, metadata and depthwise payloads are sliced.
            (* keep_hierarchy = "soft" *)
            v5_spike_replay_pe_cluster #(
                .PE_COUNT(LOCAL_PE_COUNT),
                .DSP_PRODUCT_PE_COUNT(NATIVE_PRODUCT_PE_COUNT >= 0 ? NATIVE_PRODUCT_PE_COUNT :
                                     (ENABLE_FULL_NATIVE_PRODUCT ? LOCAL_PE_COUNT : LOCAL_PE_COUNT/2)),
                .LANES(LANES),
                .BW_W(BW_W),
                .BW_ACC(BW_ACC),
                // Signed32 bias and <=96 groups bound each F23 partial by
                // 2^32 + 96*2^18 < 2^33. A signed34 accumulator is exact.
                // Other generic configurations retain the original width.
                .INTERNAL_ACC_W(((BW_ACC == 48) && (BW_BIAS == 32) &&
                                 (BW_W == 10) && (LANES == 32) &&
                                 (MAX_GROUPS <= 128)) ? 34 : BW_ACC),
                .POS_W(POS_W),
                .BROADCAST_GROUP_SIZE(LOCAL_BROADCAST_GROUP_SIZE),
                .DW_TAPS_PER_PE(DW_TAPS_PER_PE),
                .ENABLE_DUAL_POSITION((PE_BASE < DUAL_PE_LIMIT) ? ENABLE_DUAL_POSITION : 0),
                .DUAL_PE_COUNT((PE_BASE >= DUAL_PE_LIMIT) ? 0 :
                               ((PE_BASE + LOCAL_PE_COUNT <= DUAL_PE_LIMIT) ? LOCAL_PE_COUNT : (DUAL_PE_LIMIT - PE_BASE))),
                .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
                .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION),
                .ENABLE_SHARED_LANE_MASK(PAIR_CAPABLE),
                .PHYSICAL_PE_BASE(PE_BASE),
                .ENABLE_R9_DSP_PAIR(ENABLE_R9_DSP_PAIR),
                .ENABLE_R8_ZERO_HOLD(ENABLE_R8_ZERO_HOLD)
            ) u_pe_cluster (
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .in_valid(cluster_in_valid),
                .in_tile_pair(pair_issue_q),
                .in_prior_factor(prior_local_q),
                .in_issue_ce(pe_issue_ce_local_q),
                .in_ready(cluster_in_ready_vec[local_cluster]),
                .in_pe_mask(weight_replay_rsp_pe_mask[
                    PE_BASE +: LOCAL_PE_COUNT]),
                .in_first(cluster_in_first[
                    PE_BASE +: LOCAL_PE_COUNT]),
                .in_last(cluster_in_last[
                    PE_BASE +: LOCAL_PE_COUNT]),
                .in_pos(cluster_in_pos[
                    PE_BASE*POS_W +: LOCAL_PE_COUNT*POS_W]),
                .in_bias(cluster_in_bias[
                    PE_BASE*BW_ACC +: LOCAL_PE_COUNT*BW_ACC]),
                .in_lane_valid(cluster_lane_valid_local),
                .in_weight(weight_replay_rsp_weight[
                    PE_BASE*LANES*BW_W +:
                    LOCAL_PE_COUNT*LANES*BW_W]),
                .in_weight_restore(weight_replay_rsp_restore[
                    PE_BASE*LANES*2 +: LOCAL_PE_COUNT*LANES*2]),
                .in_spike(spike_local_q),
                .in_depthwise(cluster_depthwise_q[local_cluster]),
                .in_dual_position(cluster_dual_position_q[local_cluster]),
                .in_winograd_f23(cluster_winograd_f23_q[local_cluster]),
                .in_winograd_split_c16(win_split_c16_q),
                .in_winograd_2d(winograd_2d_q),
                .in_winograd_layer_id(winograd_layer_id_q),
                .in_winograd_extension_kind(win_extension_kind_q),
                .in_output_base(9'(output_base_q)),
                .in_group(7'(activation_align_group_q[WEIGHT_RESPONSE_LATENCY])),
                .in_winograd_spike(win_spike_local_q),
                .in_lane_zero_spike(z_spike_local_q),
                .in_lane_zero_odd(z_odd_local_q),
                .in_lane_zero_win(z_win_local_q),
                .in_winograd_component(activation_align_component_q[
                    WEIGHT_RESPONSE_LATENCY]),
                .in_dw_spike(activation_align_dw_spike_q[
                    WEIGHT_RESPONSE_LATENCY][
                    PE_BASE*DW_TAPS_PER_PE*3 +:
                    LOCAL_PE_COUNT*DW_TAPS_PER_PE*3]),
                .out_valid(cluster_out_valid[
                    PE_BASE +: LOCAL_PE_COUNT]),
                .out_pos(cluster_out_pos[
                    PE_BASE*POS_W +: LOCAL_PE_COUNT*POS_W]),
                .out_acc(cluster_out_acc[
                    PE_BASE*BW_ACC +: LOCAL_PE_COUNT*BW_ACC])
            );

`ifdef V5_SIM_ASSERTS
            // synthesis translate_off
            always_ff @(posedge clk) begin
                if (rst_n && !clear && activation_align_valid_q[WEIGHT_RESPONSE_LATENCY]) begin
                    if ((!cluster_depthwise_q[local_cluster] && spike_local_q !== activation_align_spike_q[WEIGHT_RESPONSE_LATENCY]) ||
                        (winograd_f23_q &&
                         (win_spike_local_q !== activation_align_win_spike_q[WEIGHT_RESPONSE_LATENCY])))
                        $fatal(1, "ZCU_CLUSTER_PAYLOAD_REPLICA_MISMATCH");
                end
            end
            logic lane_valid_prefetch_valid_q;

            always_ff @(posedge clk) begin
                if (!rst_n || clear) begin
                    lane_valid_prefetch_valid_q <= 1'b0;
                end else begin
                    if (lane_valid_prefetch_valid_q !==
                        activation_align_valid_q[
                            WEIGHT_RESPONSE_LATENCY])
                        $fatal(1,
                            "P24_LOCAL_REPLAY_CLUSTER_LANE_VALID_TOKEN_MISALIGN cluster=%0d prefetch=%0b final=%0b",
                            local_cluster,
                            lane_valid_prefetch_valid_q,
                            activation_align_valid_q[
                                WEIGHT_RESPONSE_LATENCY]);
                    if (activation_align_valid_q[
                            WEIGHT_RESPONSE_LATENCY] &&
                        ((dense_lane_valid_local_q !==
                          activation_align_lane_valid_q[
                              WEIGHT_RESPONSE_LATENCY]) ||
                         (cluster_depthwise_q[local_cluster] &&
                          (pe_lane_valid_local_q !==
                           activation_align_pe_lane_valid_q[
                               WEIGHT_RESPONSE_LATENCY][
                               PE_BASE*LANES +:
                                   LOCAL_PE_COUNT*LANES]))))
                        $fatal(1,
                            "P24_LOCAL_REPLAY_CLUSTER_LANE_VALID_PAYLOAD_MISALIGN cluster=%0d",
                            local_cluster);
                    lane_valid_prefetch_valid_q <=
                        activation_align_valid_q[
                            LANE_VALID_PREFETCH_STAGE];
                end
            end
            // synthesis translate_on
`endif
        end
    endgenerate

    always_comb begin : extend_op05_tail_bias
        integer tail_bias_i;
        tail_bias_extended = '0;
        for (tail_bias_i = 0; tail_bias_i < 8;
             tail_bias_i = tail_bias_i + 1) begin
            tail_bias_extended[tail_bias_i*BW_ACC +: BW_ACC] = {
                {(BW_ACC-BW_BIAS){
                    tail_weight_replay_rsp_bias[
                        tail_bias_i*BW_BIAS + BW_BIAS - 1]}},
                tail_weight_replay_rsp_bias[
                    tail_bias_i*BW_BIAS +: BW_BIAS]
            };
        end
    end

    generate
        if (ENABLE_OP05_P24P8_E32 != 0) begin : g_op05_p24p8_e32
            v5_op05_exact_p8_tail_array #(
                .PE_COUNT(8),
                .LANES(LANES),
                .BW_W(BW_W),
                .BW_ACC(BW_ACC),
                .POS_W(POS_W),
                .OUTPUT_W(OUTPUT_W),
                .TILE_TAG_W(TILE_TAG_W),
                .RESULT_FIFO_DEPTH(RESULT_FIFO_DEPTH)
            ) u_tail_array (
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .fault_abort_clear(fault_abort_clear),
                .reserve_result_valid(tail_reserve_result_valid),
                .reserve_result_ready(tail_reserve_result_ready),
                // Consume the common event on the same atomic edge as the
                // P24 clusters.  Using response_pair_valid alone would let
                // the P8 side advance while cluster_in_ready is deasserted.
                .event_valid(response_pair_fire &&
                             op05_p24p8_e32_q),
                .event_ready(tail_event_ready),
                .event_first(activation_align_first_q[
                    WEIGHT_RESPONSE_LATENCY]),
                .event_last(response_pair_is_last),
                .event_position(activation_align_position_q[
                    WEIGHT_RESPONSE_LATENCY]),
                .event_spike(activation_align_spike_q[
                    WEIGHT_RESPONSE_LATENCY]),
                .event_lane_valid(activation_align_lane_valid_q[
                    WEIGHT_RESPONSE_LATENCY]),
                .tail_pe_mask(tail_weight_replay_rsp_pe_mask),
                .tail_weight(tail_weight_replay_rsp_weight),
                .tail_bias(tail_bias_extended),
                .run_epoch(run_epoch_q),
                .result_valid(tail_result_valid),
                .result_ready(tail_result_ready),
                .result_position(tail_result_position),
                .result_output_base(tail_result_output_base),
                .result_tile_tag(tail_result_tile_tag),
                .result_pe_mask(tail_result_pe_mask),
                .result_acc(tail_result_acc),
                .result_epoch(tail_result_epoch),
                .quiescent(tail_array_quiescent),
                .fault(tail_array_fault),
                .accepted_events(),
                .launched_results(),
                .emitted_results(),
                .result_backpressure_cycles()
            );

            v5_op05_p24_p8_legacy_fragment_interleaver #(
                .MAIN_PE_COUNT(PE_COUNT),
                .TAIL_PE_COUNT(8),
                .BW_ACC(BW_ACC),
                .OP05_POSITIONS(3136),
                .POS_W(POS_W),
                .OUTPUT_W(OUTPUT_W),
                .TILE_TAG_W(TILE_TAG_W)
            ) u_fragment_interleaver (
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .fault_abort_clear(fault_abort_clear),
                .main_valid(p24_native_result_valid &&
                            op05_p24p8_e32_q),
                .main_ready(fragment_ready),
                .main_position(p24_native_result_position),
                .main_output_base(output_base_q),
                .main_tile_tag(tile_tag_q),
                .main_pe_mask(p24_native_result_mask),
                .main_acc(p24_native_result_acc),
                .main_epoch(run_epoch_q),
                .tail_valid(tail_result_valid &&
                            op05_p24p8_e32_q),
                .tail_ready(tail_result_ready),
                .tail_position(tail_result_position),
                .tail_output_base(tail_result_output_base),
                .tail_tile_tag(tail_result_tile_tag),
                .tail_pe_mask(tail_result_pe_mask),
                .tail_acc(tail_result_acc),
                .tail_epoch(tail_result_epoch),
                .out_valid(fragment_valid),
                .out_ready(result_ready),
                .out_position(fragment_position),
                .out_output_base(fragment_output_base),
                .out_tile_tag(fragment_tile_tag),
                .out_pe_mask(fragment_pe_mask),
                .out_acc(fragment_acc),
                .frame_done(fragment_frame_done),
                .quiescent(fragment_quiescent),
                .fault(fragment_fault)
            );
        end else begin : g_no_op05_p24p8_e32
            assign tail_event_ready = 1'b1;
            assign tail_reserve_result_ready = 1'b1;
            assign tail_result_valid = 1'b0;
            assign tail_result_position = '0;
            assign tail_result_output_base = '0;
            assign tail_result_tile_tag = '0;
            assign tail_result_pe_mask = '0;
            assign tail_result_acc = '0;
            assign tail_result_epoch = 1'b0;
            assign tail_result_ready = 1'b0;
            assign tail_array_quiescent = 1'b1;
            assign tail_array_fault = 1'b0;
            assign fragment_ready = 1'b0;
            assign fragment_valid = 1'b0;
            assign fragment_position = '0;
            assign fragment_output_base = '0;
            assign fragment_tile_tag = '0;
            assign fragment_pe_mask = '0;
            assign fragment_acc = '0;
            assign fragment_frame_done = 1'b0;
            assign fragment_quiescent = 1'b1;
            assign fragment_fault = 1'b0;
        end
    endgenerate

    assign cluster_result_valid = |cluster_out_valid;

    // Result metadata is payload RAM, not control state.  Its contents are
    // valid only under result_fifo_count_q, so writing solely on the local
    // cluster-valid pulse removes start/cleanup from every distributed-RAM WE.
    always_ff @(posedge clk) begin
        if (cluster_result_valid) begin
            result_position_mem[result_wr_ptr_q] <=
                cluster_out_pos[0 +: POS_W];
            result_mask_mem[result_wr_ptr_q] <= cluster_out_valid;
        end
    end

    // The alignment sideband is payload, not occupancy.  Shift it every
    // clock in a reset-free process; activation_align_valid_q, which remains
    // synchronously reset below, is the sole visibility token.  A reset edge
    // may recapture stale payload, but the cleared valid pipe makes every bit
    // unreachable until a new weight_req_fire launches a complete tuple.
    // In the 25-tap build every dense payload arrives on the depthwise bus ([191:0] left tile,
    // [383:192] right tile or odd position, [479:384] direct spikes) and is aligned in the depthwise registers.
    // The depthwise lane mask is {tap[24:0]} x {pe[23:0]}; only these 49 bits are transported and aligned.
    localparam bit SHARE_BUS = (DW_TAPS_PER_PE == 25) && (LANES == 32) && (PE_COUNT == 24);
    (* shreg_extract = "no" *) logic [LANES*3-1:0] align_spike_r [0:ALIGN_PIPE_STAGES-1];
    (* shreg_extract = "no" *) logic [LANES*6-1:0] align_win_spike_r [0:ALIGN_PIPE_STAGES-1];
    generate if (SHARE_BUS) begin : g_shared_align
        (* shreg_extract = "no", max_fanout = 32 *) logic [48:0] align_mask_q [0:ALIGN_PIPE_STAGES-1];
        wire dw = cluster_depthwise_q[0];
        always_ff @(posedge clk) begin
            if (dw) begin
                activation_align_dw_spike_q[0][PE_COUNT*DW_TAPS_PER_PE*3-1:480] <= activation_rsp_dw_spike[PE_COUNT*DW_TAPS_PER_PE*3-1:480];
                align_mask_q[0] <= activation_rsp_winograd_spike[48:0];
            end
            activation_align_dw_spike_q[0][479:384] <= activation_rsp_dw_spike[479:384];
            if (dw || winograd_f23_q || dual_position_q) activation_align_dw_spike_q[0][383:192] <= activation_rsp_dw_spike[383:192];
            if (dw || winograd_f23_q) activation_align_dw_spike_q[0][191:0] <= activation_rsp_dw_spike[191:0];
            for (int s = 1; s < ALIGN_PIPE_STAGES; s++) if (activation_align_valid_q[s-1]) begin
                if (dw) begin
                    activation_align_dw_spike_q[s][PE_COUNT*DW_TAPS_PER_PE*3-1:480] <= activation_align_dw_spike_q[s-1][PE_COUNT*DW_TAPS_PER_PE*3-1:480];
                    activation_align_dw_spike_q[s][191:0] <= activation_align_dw_spike_q[s-1][191:0];
                    align_mask_q[s] <= align_mask_q[s-1];
                end
                activation_align_dw_spike_q[s][479:384] <= activation_align_dw_spike_q[s-1][479:384];
                if (dw || winograd_f23_q || dual_position_q) activation_align_dw_spike_q[s][383:192] <= activation_align_dw_spike_q[s-1][383:192];
            end
        end
        for (genvar s = 0; s < ALIGN_PIPE_STAGES; s++) begin : g_view
            assign activation_align_spike_q[s] = activation_align_dw_spike_q[s][479:384];
            assign activation_align_win_spike_q[s] = activation_align_dw_spike_q[s][383:192];
            for (genvar p = 0; p < PE_COUNT; p++) begin : g_pe
                assign activation_align_pe_lane_valid_q[s][p*LANES+:LANES] = {7'b0, align_mask_q[s][24:0] & {25{align_mask_q[s][25+p]}}};
            end
        end
    end else begin : g_separate_align
        logic [PE_COUNT*LANES-1:0] align_pe_lane_valid_r [0:ALIGN_PIPE_STAGES-1];
        always_ff @(posedge clk) begin
            if (cluster_depthwise_q[0] || winograd_2d_q) activation_align_dw_spike_q[0] <= activation_rsp_dw_spike;
            if (cluster_depthwise_q[0]) align_pe_lane_valid_r[0] <= activation_rsp_pe_lane_valid;
            for (int s = 1; s < ALIGN_PIPE_STAGES; s++) if (cluster_depthwise_q[0] && activation_align_valid_q[s-1]) begin
                activation_align_dw_spike_q[s] <= activation_align_dw_spike_q[s-1];
                align_pe_lane_valid_r[s] <= align_pe_lane_valid_r[s-1];
            end
        end
        for (genvar s = 0; s < ALIGN_PIPE_STAGES; s++) begin : g_view
            assign activation_align_spike_q[s] = align_spike_r[s];
            assign activation_align_win_spike_q[s] = align_win_spike_r[s];
            assign activation_align_pe_lane_valid_q[s] = align_pe_lane_valid_r[s];
        end
    end endgenerate
    always_ff @(posedge clk) begin : p_activation_align_payload
        activation_align_first_q[0] <= launch_first;
        activation_align_position_q[0] <= activation_rsp_position;
        activation_align_group_q[0] <= activation_rsp_group;
        align_spike_r[0] <= activation_rsp_spike;
        activation_align_component_q[0] <= activation_rsp_winograd_component;
        activation_align_lane_valid_q[0] <=
            activation_rsp_lane_valid;
        if (winograd_f23_q || dual_position_q) begin
            align_win_spike_r[0][95:0] <= activation_rsp_winograd_spike[95:0];
        end
        if (winograd_f23_q) begin
            align_win_spike_r[0][LANES*6-1:96] <=
                activation_rsp_winograd_spike[LANES*6-1:96];
        end
        for (payload_align_seq_i = 1;
             payload_align_seq_i < ALIGN_PIPE_STAGES;
             payload_align_seq_i = payload_align_seq_i + 1) begin
            if (activation_align_valid_q[payload_align_seq_i-1]) begin
                activation_align_first_q[payload_align_seq_i] <=
                    activation_align_first_q[payload_align_seq_i-1];
                activation_align_position_q[payload_align_seq_i] <=
                    activation_align_position_q[payload_align_seq_i-1];
                activation_align_group_q[payload_align_seq_i] <=
                    activation_align_group_q[payload_align_seq_i-1];
                align_spike_r[payload_align_seq_i] <=
                    align_spike_r[payload_align_seq_i-1];
                activation_align_component_q[payload_align_seq_i] <=
                    activation_align_component_q[payload_align_seq_i-1];
                activation_align_lane_valid_q[payload_align_seq_i] <=
                    activation_align_lane_valid_q[payload_align_seq_i-1];
            end
            if ((winograd_f23_q || dual_position_q) &&
                activation_align_valid_q[payload_align_seq_i-1]) begin
                align_win_spike_r[payload_align_seq_i][95:0] <=
                    align_win_spike_r[payload_align_seq_i-1][95:0];
            end
            if (winograd_f23_q && activation_align_valid_q[payload_align_seq_i-1]) begin
                align_win_spike_r[payload_align_seq_i][LANES*6-1:96] <=
                    align_win_spike_r[payload_align_seq_i-1][LANES*6-1:96];
            end
        end
    end

    always_ff @(posedge clk) begin
        for (int pe_i = 0; pe_i < PE_COUNT; pe_i++) begin
            if (pe_ptr_rst_grp_c[pe_i / 4]) begin
                result_wr_ptr_pe_q[pe_i] <= '0;
                result_rd_ptr_pe_q[pe_i] <= '0;
            end else begin
                if (cluster_result_valid)
                    result_wr_ptr_pe_q[pe_i] <=
                        fifo_next_ptr(result_wr_ptr_pe_q[pe_i]);
                if (p24_native_result_fire)
                    result_rd_ptr_pe_q[pe_i] <=
                        fifo_next_ptr(result_rd_ptr_pe_q[pe_i]);
            end
        end
    end

    always_ff @(posedge clk) begin
        done <= 1'b0;

        if (!rst_n || clear) begin
            running_q <= 1'b0;
            winograd_f23_q <= 1'b0;
            cluster_winograd_f23_q <= '0;
            winograd_2d_q <= 1'b0;
            win_split_c16_q <= 1'b0;
            win_extension_kind_q <= 2'd0;
            input_position_step_q <= POS_W'(1);
            last_input_position_q <= '0;
            win_component_shift_q <= '0;
            fault_q <= 1'b0;
            position_count_q <= '0;
            results_remaining_q <= '0;
            group_count_q <= '0;
            last_group_q <= '0;
            valid_group_mask_q <= '0;
            cluster_depthwise_q <= '0;
            output_base_q <= '0;
            tile_tag_q <= '0;
            activation_zero_group_skip_q <= 1'b0;
            op05_p24p8_e32_q <= 1'b0;
            dual_position_q <= 1'b0;
            dual_1grp_gap_q <= 1'b0;
            cluster_dual_position_q <= '0;
            run_epoch_q <= 1'b0;
            activation_request_position_q <= '0;
            activation_request_group_q <= '0;
            weight_request_position_q <= '0;
            weight_request_group_q <= '0;
            all_activation_requests_issued_q <= 1'b0;
            all_weight_requests_issued_q <= 1'b0;
            response_position_q <= '0;
            response_group_q <= '0;
            all_responses_joined_q <= 1'b0;
            group_mask_loaded_q <= 1'b0;
            pending_group_mask_q <= '0;
            next_group_mask_valid_q <= 1'b0;
            next_group_mask_q <= '0;
            group_mask_receive_position_q <= '0;
            group_mask_receive_complete_q <= 1'b0;
            position_has_issued_group_q <= 1'b0;
            mask_seen_q <= 1'b0;
            run_pe_mask_q <= '0;
            activation_align_valid_q <= '0;
            response_audit_valid_q <= 1'b0;
            response_audit_fault_q <= 1'b0;
            response_audit_scalar_groups_q <= '0;
            result_wr_ptr_q <= '0;
            result_rd_ptr_q <= '0;
            result_fifo_count_q <= '0;
            reserved_results_q <= '0;
            done <= 1'b0;
            run_cycles <= '0;
            activation_requests <= '0;
            weight_replay_requests <= '0;
            joined_replay_groups <= '0;
            scalar_equivalent_groups <= '0;
            result_batches <= '0;
            source_join_wait_cycles <= '0;
            result_backpressure_cycles <= '0;
        end else begin
            // Only the validity pipe remains in the control/reset process;
            // the complete sideband shifts in p_activation_align_payload.
            activation_align_valid_q[0] <= weight_req_fire;
            for (align_seq_i = 1; align_seq_i < ALIGN_PIPE_STAGES;
                 align_seq_i = align_seq_i + 1)
                activation_align_valid_q[align_seq_i] <=
                    activation_align_valid_q[align_seq_i-1];

            // The audit consumer is permanently ready.  Replacing its valid
            // bit every cycle therefore implements a one-cycle elastic cut
            // with response II=1 and no additional response backpressure.
            // A pending malformed response commits fault_q/running_q on this
            // edge.  The ready cone deliberately does not look backward at
            // that audit bit, so one already-presented dead-epoch pair may
            // replace it without changing the normal II=1 pipeline.
            response_audit_valid_q <= response_pair_fire;
            if (response_pair_fire) begin
                response_audit_fault_q <= !response_metadata_ok;
                response_audit_scalar_groups_q <=
                    pe_mask_popcount(weight_replay_rsp_pe_mask);
            end

            if (start_fire) begin
                position_count_q <= cfg_position_count;
                winograd_f23_q <= requested_winograd;
                cluster_winograd_f23_q <= {LOCAL_CLUSTER_COUNT{requested_winograd}};
                winograd_2d_q <= requested_w2d;
                winograd_layer_id_q <= (cfg_tile_tag[15:8]==3 && cfg_group_count==8) ? 5'd20 :
                    ((cfg_tile_tag[15:8]==4 && cfg_group_count==32) ? 5'd21 : cfg_tile_tag[12:8]);
                win_split_c16_q <= (ENABLE_F23_EXACT_EXTENSION != 0) &&
                    requested_winograd && ((cfg_group_count == 6) || (cfg_group_count == 8));
                win_extension_kind_q <= 2'd0;
                if ((ENABLE_F23_EXACT_EXTENSION != 0) && requested_winograd) begin
                    if ((cfg_tile_tag[15:8] == 4) && (cfg_group_count == 12))
                        win_extension_kind_q <= 2'd1; // logical Conv4
                    if ((cfg_tile_tag[15:8] == 3) && (cfg_group_count == 6))
                        win_extension_kind_q <= 2'd2; // stripe slot3 = Conv20
                    if ((cfg_tile_tag[15:8] == 4) && (cfg_group_count == 24))
                        win_extension_kind_q <= 2'd3; // stripe slot4 = Conv21
                end
                dual_position_q <= requested_dual;
                dual_1grp_gap_q <= 1'b0;
                cluster_dual_position_q <= {LOCAL_CLUSTER_COUNT{requested_dual}};
                input_position_step_q <= start_replay ? POS_W'(8) : requested_dual ? POS_W'(2) : requested_winograd ? (requested_w2d ? POS_W'(4) : POS_W'(2)) : POS_W'(1);
                last_input_position_q <= POS_W'(cfg_position_count -
                    (requested_dual ? POSITION_COUNT_W'(2) : requested_winograd ? (requested_w2d ? POSITION_COUNT_W'(4) : POSITION_COUNT_W'(2)) : POSITION_COUNT_W'(1)));
                case (cfg_group_count)
                    GROUP_COUNT_W'(24),GROUP_COUNT_W'(32): win_component_shift_q <= 2'd1;
                    GROUP_COUNT_W'(48),GROUP_COUNT_W'(64): win_component_shift_q <= 2'd2;
                    GROUP_COUNT_W'(96),GROUP_COUNT_W'(128): win_component_shift_q <= 2'd3;
                    default: win_component_shift_q <= 2'd0;
                endcase
                results_remaining_q <= cfg_position_count;
                group_count_q <= cfg_group_count;
                last_group_q <= GROUP_ADDR_W'(cfg_group_count - 1'b1);
                for (valid_group_i = 0; valid_group_i < MAX_SKIP_GROUPS;
                     valid_group_i = valid_group_i + 1)
                    valid_group_mask_q[valid_group_i] <=
                        (valid_group_i < integer'(cfg_group_count));
                cluster_depthwise_q <=
                    {LOCAL_CLUSTER_COUNT{cfg_depthwise}};
                output_base_q <= cfg_output_base;
                tile_tag_q <= cfg_tile_tag;
                op05_p24p8_e32_q <=
                    (ENABLE_OP05_P24P8_E32 != 0) &&
                    cfg_op05_p24p8_e32;
                run_epoch_q <= ~run_epoch_q;
                activation_zero_group_skip_q <=
                    (ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) &&
                    (cfg_group_count <= MAX_SKIP_GROUPS) &&
                    cfg_activation_zero_group_skip && !cfg_depthwise && !requested_winograd;
                activation_request_position_q <= start_replay ? POS_W'(4) : '0;
                activation_request_group_q <= '0;
                weight_request_position_q <= start_replay ? POS_W'(4) : '0;
                weight_request_group_q <= '0;
                all_activation_requests_issued_q <= 1'b0;
                all_weight_requests_issued_q <= 1'b0;
                response_position_q <= start_replay ? POS_W'(4) : '0;
                response_group_q <= '0;
                all_responses_joined_q <= 1'b0;
                group_mask_loaded_q <= 1'b0;
                pending_group_mask_q <= '0;
                next_group_mask_valid_q <= 1'b0;
                next_group_mask_q <= '0;
                group_mask_receive_position_q <= '0;
                group_mask_receive_complete_q <= 1'b0;
                position_has_issued_group_q <= 1'b0;
                mask_seen_q <= 1'b0;
                run_pe_mask_q <= '0;
                result_wr_ptr_q <= '0;
                result_rd_ptr_q <= '0;
                result_fifo_count_q <= '0;
                reserved_results_q <= '0;
                run_cycles <= '0;
                activation_requests <= '0;
                weight_replay_requests <= '0;
                joined_replay_groups <= '0;
                scalar_equivalent_groups <= '0;
                result_batches <= '0;
                source_join_wait_cycles <= '0;
                result_backpressure_cycles <= '0;
                if ((requested_dual && (PE_COUNT!=24 || cfg_position_count[0] || cfg_depthwise || requested_winograd ||
                     cfg_activation_zero_group_skip ||
                     ((ENABLE_OP05_P24P8_E32 != 0) && cfg_op05_p24p8_e32))) ||
                    (cfg_position_count == 0) ||
                    (cfg_position_count > MAX_POSITIONS) ||
                    (cfg_group_count == 0) ||
                    (cfg_group_count > MAX_GROUPS) ||
                    (requested_winograd &&
                     (cfg_position_count[0] || (requested_w2d && (cfg_position_count[1:0]!=0)) || cfg_depthwise ||
                      ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) && cfg_activation_zero_group_skip) ||
                      ((ENABLE_OP05_P24P8_E32 != 0) && cfg_op05_p24p8_e32) ||
                      !(((ENABLE_F23_EXACT_EXTENSION != 0) && (cfg_group_count == 6)) ||
                        (cfg_group_count == 12) || (cfg_group_count == 24) ||
                        (cfg_group_count == 48) || (cfg_group_count == 96) || requested_w2d))) ||
                    (cfg_output_base >= MAX_OUTPUTS) ||
                    (((ENABLE_OP05_P24P8_E32 != 0) &&
                      cfg_op05_p24p8_e32) &&
                     ((cfg_position_count !=
                       POSITION_COUNT_W'(3136)) ||
                      (cfg_group_count != GROUP_COUNT_W'(36)) ||
                      cfg_depthwise ||
                      (cfg_output_base != OUTPUT_W'(0)) ||
                      (cfg_tile_tag != TILE_TAG_W'(16'h0500))))) begin
                    running_q <= 1'b0;
                    fault_q <= 1'b1;
                end else begin
                    running_q <= 1'b1;
                    fault_q <= 1'b0;
                end
            end else begin
                dual_1grp_gap_q <= dual_position_q && (last_group_q == '0) && weight_req_fire;
                if (running_q)
                    run_cycles <= run_cycles + 64'd1;

                if (activation_req_fire)
                    activation_requests <= activation_requests + 64'd1;
                if (weight_req_fire)
                    weight_replay_requests <=
                        weight_replay_requests + 64'd1;

                // Retire the prior cycle's accepted response.  The 64-bit
                // carry chain and fault state update are now driven only by
                // narrow local registers, never by the current response
                // payload.  A malformed pair was consumed atomically and
                // becomes externally visible as fault exactly one cycle
                // later.
                if (response_audit_valid_q) begin
                    scalar_equivalent_groups <=
                        scalar_equivalent_groups +
                        response_audit_scalar_groups_q;
                    if (response_audit_fault_q) begin
                        fault_q <= 1'b1;
                        running_q <= 1'b0;
                    end
                end
                if (launch_contract_fault) begin
                    fault_q <= 1'b1;
                    running_q <= 1'b0;
                end
                if (activation_launch_metadata_fault) begin
                    fault_q <= 1'b1;
                    running_q <= 1'b0;
                end
                if (tail_array_fault || fragment_fault) begin
                    fault_q <= 1'b1;
                    running_q <= 1'b0;
                end

                // A certificate arriving with the final current request is
                // held in next_group_mask_q, then promoted on the following
                // edge. No combinational READY/selection bypass is introduced.
                if (!group_mask_loaded_q && next_group_mask_valid_q) begin
                    group_mask_loaded_q <= 1'b1;
                    pending_group_mask_q <= next_group_mask_q;
                    next_group_mask_valid_q <= 1'b0;
                end
                if (group_mask_fire) begin
                    if (group_mask_position != group_mask_receive_position_q) begin
                        fault_q <= 1'b1;
                        running_q <= 1'b0;
                    end else begin
                        group_mask_receive_position_q <=
                            group_mask_receive_position_q + POS_W'(1);
                        if (group_mask_receive_position_q == last_input_position_q)
                            group_mask_receive_complete_q <= 1'b1;
                        if (!group_mask_loaded_q) begin
                            group_mask_loaded_q <= 1'b1;
                            pending_group_mask_q <= group_mask_load_bits;
                        end else begin
                            next_group_mask_valid_q <= 1'b1;
                            next_group_mask_q <= group_mask_load_bits;
                        end
                    end
                end

                if (activation_req_fire) begin
                    if (activation_zero_group_skip_q) begin
                        pending_group_mask_q <= selected_group_remaining_mask;
                        if (selected_group_is_last) begin
                            group_mask_loaded_q <= next_group_mask_valid_q;
                            if (next_group_mask_valid_q) begin
                                pending_group_mask_q <= next_group_mask_q;
                                next_group_mask_valid_q <= 1'b0;
                            end
                            activation_request_group_q <= '0;
                            if (activation_request_position_q == last_input_position_q) begin
                                all_activation_requests_issued_q <= 1'b1;
                            end else begin
                                activation_request_position_q <=
                                    activation_request_position_q + input_position_step_q;
                            end
                        end else begin
                            activation_request_group_q <=
                                selected_group + 1'b1;
                        end
                    end else if ((activation_request_position_q == last_input_position_q) &&
                                (activation_request_group_q ==
                                     last_group_q)) begin
                        all_activation_requests_issued_q <= 1'b1;
                    end else if (activation_request_group_q ==
                                 last_group_q) begin
                        activation_request_group_q <= '0;
                        activation_request_position_q <=
                            activation_request_position_q + input_position_step_q;
                    end else begin
                        activation_request_group_q <=
                            activation_request_group_q + 1'b1;
                    end
                end

                if (weight_req_fire) begin
                    if (launch_last) begin
                        position_has_issued_group_q <= 1'b0;
                        weight_request_group_q <= '0;
                        if (weight_request_position_q == last_input_position_q) begin
                            all_weight_requests_issued_q <= 1'b1;
                        end else begin
                            weight_request_position_q <=
                                weight_request_position_q + input_position_step_q;
                        end
                    end else begin
                        position_has_issued_group_q <= 1'b1;
                        weight_request_group_q <= activation_rsp_winograd_component[4] ?
                            activation_rsp_group : activation_rsp_group + 1'b1;
                    end
                end

                if (((activation_rsp_valid && !weight_req_fire) ||
                     (activation_align_valid_q[
                          WEIGHT_RESPONSE_LATENCY] ^
                      weight_replay_rsp_valid)) &&
                    !all_responses_joined_q)
                    source_join_wait_cycles <=
                        source_join_wait_cycles + 64'd1;

                if (response_pair_fire) begin
                    // Accounting describes atomic joins.  It must not put
                    // metadata validation/popcount in the CE cone of these
                    // counters; a malformed join is still counted once and
                    // independently terminates the run through the audit
                    // stage and fault_q one cycle later.
                    joined_replay_groups <=
                        joined_replay_groups + 64'd1;
                    // Capture the first mask on the atomic join itself.  A
                    // malformed first response enters the audit stage and is
                    // discarded when that stage faults on the following
                    // edge, so qualifying this capture with the diagnostic
                    // popcount/bounds cone is unnecessary and would put that
                    // 13-level cone on all 24 mask-register clock enables.
                    if (!mask_seen_q) begin
                        mask_seen_q <= 1'b1;
                        run_pe_mask_q <= weight_replay_rsp_pe_mask;
                    end
                    // The ordered slot is retired regardless of whether its
                    // diagnostic metadata is valid.  A bad response faults
                    // through response_audit_* on the following edge, so
                    // advancing the now-dead scoreboard is harmless; keeping
                    // metadata/popcount out of these CE paths is essential
                    // for 5 ns timing.
                    // Group retirement depends only on the registered LAST
                    // bit.  Keep the 14-bit final-position comparison out of
                    // response_group_q/D so the two counters can be placed
                    // locally without a cross-device reset/select route.
                    if (response_pair_is_last)
                        response_group_q <= '0;
                    else
                        response_group_q <= activation_align_component_q[WEIGHT_RESPONSE_LATENCY][4] ?
                            activation_align_group_q[WEIGHT_RESPONSE_LATENCY] :
                            activation_align_group_q[WEIGHT_RESPONSE_LATENCY] + 1'b1;

                    if (response_pair_is_last) begin
                        if (response_position_q == last_input_position_q)
                            all_responses_joined_q <= 1'b1;
                        else
                            response_position_q <=
                                response_position_q + input_position_step_q;
                    end
                end

                unique case ({
                    weight_req_fire && launch_last,
                    p24_native_result_fire
                })
                    2'b10: reserved_results_q <=
                        reserved_results_q + FIFO_COUNT_W'(result_quantum);
                    2'b01: reserved_results_q <=
                        reserved_results_q - 1'b1;
                    2'b11: reserved_results_q <=
                        reserved_results_q + FIFO_COUNT_W'(result_quantum-1'b1);
                    default: reserved_results_q <= reserved_results_q;
                endcase

                if (cluster_result_valid) begin
                    result_wr_ptr_q <= fifo_next_ptr(result_wr_ptr_q);
                end
                if (p24_native_result_fire) begin
                    result_rd_ptr_q <= fifo_next_ptr(result_rd_ptr_q);
                end
                unique case ({
                    cluster_result_valid,
                    p24_native_result_fire
                })
                    2'b10: result_fifo_count_q <=
                        result_fifo_count_q + 1'b1;
                    2'b01: result_fifo_count_q <=
                        result_fifo_count_q - 1'b1;
                    default: result_fifo_count_q <= result_fifo_count_q;
                endcase

                if (result_valid && !result_ready)
                    result_backpressure_cycles <=
                        result_backpressure_cycles + 64'd1;
                if (result_fire) begin
                    result_batches <= result_batches + 64'd1;
                end
                if (p24_native_result_fire) begin
                    if (results_remaining_q != 0)
                        results_remaining_q <= results_remaining_q - 1'b1;
                    if (!op05_p24p8_e32_q &&
                        (results_remaining_q == 1) &&
                        !fault_q && !response_audit_fault_fire) begin
                        running_q <= 1'b0;
                        done <= 1'b1;
                    end
                end
                if (op05_p24p8_e32_q && fragment_frame_done &&
                    !fault_q && !response_audit_fault_fire) begin
                    running_q <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic result_stalled_q;
    logic [POS_W-1:0] held_result_position_q;
    logic [PE_COUNT-1:0] held_result_mask_q;
    logic [PE_COUNT*BW_ACC-1:0] held_result_acc_q;
    logic [63:0] accepted_scalar_shadow_q;
    logic [63:0] response_audit_retired_shadow_q;
    logic [POS_W-1:0] audit_expected_position_q;
    logic [GROUP_ADDR_W-1:0] audit_expected_group_q;
    logic [POS_W-1:0] audit_actual_position_q;
    logic [GROUP_ADDR_W-1:0] audit_actual_activation_group_q;
    logic [GROUP_ADDR_W-1:0] audit_actual_weight_group_q;
    logic [TILE_TAG_W-1:0] audit_actual_tile_tag_q;
    logic [PE_COUNT-1:0] audit_actual_mask_q;
    logic audit_fault_commit_q;
    logic response_last_fire_shadow_q;
    integer assert_pe_i;
    integer assert_group_i;

    initial begin
        if (((PE_COUNT != 8) && (PE_COUNT != 12) &&
             (PE_COUNT != 16) && (PE_COUNT != 20) &&
             (PE_COUNT != 24)) ||
            (LANES != 32) || (BW_W != 10) ||
            (BW_BIAS != 32) || (BW_ACC < BW_BIAS) ||
            ((ENABLE_FULL_NATIVE_PRODUCT != 0) &&
             (ENABLE_FULL_NATIVE_PRODUCT != 1)) ||
            (NATIVE_PRODUCT_PE_COUNT < -1) ||
            (NATIVE_PRODUCT_PE_COUNT > LOCAL_PE_COUNT) ||
            (LOCAL_CLUSTER_COUNT < 1) ||
            ((PE_COUNT % LOCAL_CLUSTER_COUNT) != 0) ||
            ((PE_COUNT == 24) && (LOCAL_CLUSTER_COUNT != 4)) ||
            (WEIGHT_RESPONSE_LATENCY < 1) ||
            (LANE_VALID_PREFETCH_STAGE + 1 !=
             WEIGHT_RESPONSE_LATENCY) ||
            (WEIGHT_RESPONSE_LATENCY >= ALIGN_PIPE_STAGES) ||
            (RESULT_FIFO_DEPTH < MIN_RESULT_FIFO_DEPTH) ||
            (MAX_POSITIONS < 1) ||
            // Transformer tops instantiate at most 36 groups.  The same
            // proven ordered replay datapath is also used by the Conv Core,
            // whose C256 dense K3 reduction requires 72 groups.  All group
             // state is parameter-width clean, so the shared contract permits
             // the Stage2 maximum without changing Transformer instances.
             (MAX_GROUPS < 1) || (MAX_GROUPS > ((ENABLE_WINOGRAD_F23 != 0) ? 128 : 72)) ||
             ((ENABLE_WINOGRAD_F23 != 0) && (ENABLE_WINOGRAD_F23 != 1)) ||
             ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) &&
              (ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 1)) ||
             ((ENABLE_OP05_P24P8_E32 != 0) &&
              (ENABLE_OP05_P24P8_E32 != 1)))
            $fatal(1, "P24_LOCAL_REPLAY_STATIC_CONTRACT_MISMATCH");
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            result_stalled_q <= 1'b0;
            held_result_position_q <= '0;
            held_result_mask_q <= '0;
            held_result_acc_q <= '0;
            accepted_scalar_shadow_q <= '0;
            response_audit_retired_shadow_q <= '0;
            audit_expected_position_q <= '0;
            audit_expected_group_q <= '0;
            audit_actual_position_q <= '0;
            audit_actual_activation_group_q <= '0;
            audit_actual_weight_group_q <= '0;
            audit_actual_tile_tag_q <= '0;
            audit_actual_mask_q <= '0;
            audit_fault_commit_q <= 1'b0;
            response_last_fire_shadow_q <= 1'b0;
        end else if (clear) begin
            if (!fault_abort_clear &&
                (running_q || result_fifo_count_q != 0 ||
                  reserved_results_q != 0 ||
                  (|activation_align_valid_q) || group_mask_loaded_q || next_group_mask_valid_q))
                $fatal(1, "P24_LOCAL_REPLAY_CLEAR_WHILE_ACTIVE");
            result_stalled_q <= 1'b0;
            held_result_position_q <= '0;
            held_result_mask_q <= '0;
            held_result_acc_q <= '0;
            accepted_scalar_shadow_q <= '0;
            response_audit_retired_shadow_q <= '0;
            audit_expected_position_q <= '0;
            audit_expected_group_q <= '0;
            audit_actual_position_q <= '0;
            audit_actual_activation_group_q <= '0;
            audit_actual_weight_group_q <= '0;
            audit_actual_tile_tag_q <= '0;
            audit_actual_mask_q <= '0;
            audit_fault_commit_q <= 1'b0;
            response_last_fire_shadow_q <= 1'b0;
        end else begin
            audit_fault_commit_q <= response_audit_fault_fire;
            if (response_last_fire_shadow_q && (response_group_q != '0))
                $fatal(1,
                    "P24_LOCAL_REPLAY_LAST_DID_NOT_CLEAR_RESPONSE_GROUP");
            response_last_fire_shadow_q <=
                response_pair_fire && response_pair_is_last;
            if (fault_abort_clear)
                $fatal(1, "P24_LOCAL_REPLAY_FAULT_ABORT_WITHOUT_CLEAR");
            if (start_fire &&
                ((cfg_position_count == 0) ||
                 (cfg_position_count > MAX_POSITIONS) ||
                 (cfg_group_count == 0) ||
                 (cfg_group_count > MAX_GROUPS) ||
                 (cfg_output_base >= MAX_OUTPUTS)))
                $fatal(1, "P24_LOCAL_REPLAY_BAD_DESCRIPTOR");
            if (start_fire && $isunknown(cfg_group_count))
                $fatal(1,
                    "P24_LOCAL_REPLAY_UNKNOWN_GROUP_COUNT_AT_START");
            if (running_q &&
                $isunknown({group_count_q, last_group_q,
                            valid_group_mask_q}))
                $fatal(1,
                    "P24_LOCAL_REPLAY_UNKNOWN_PHASE_GROUP_PROFILE");
            if (running_q &&
                !$isunknown({group_count_q, last_group_q,
                             valid_group_mask_q}) &&
                (group_count_q != 0) && (group_count_q <= MAX_SKIP_GROUPS)) begin
                if (!$onehot(final_group_onehot) ||
                    !final_group_onehot[integer'(last_group_q)])
                    $fatal(1,
                        "P24_LOCAL_REPLAY_FINAL_GROUP_ONEHOT_MISMATCH count=%0d last=%0d onehot=%h",
                        group_count_q, last_group_q, final_group_onehot);
                for (assert_group_i = 0;
                     assert_group_i < MAX_SKIP_GROUPS;
                     assert_group_i = assert_group_i + 1)
                    if (valid_group_mask_q[assert_group_i] !==
                        (assert_group_i < integer'(group_count_q)))
                        $fatal(1,
                            "P24_LOCAL_REPLAY_VALID_GROUP_MASK_MISMATCH bit=%0d count=%0d mask=%h",
                            assert_group_i, group_count_q,
                            valid_group_mask_q);
            end
            if (group_mask_fire &&
                $isunknown(group_mask_bits[MAX_SKIP_GROUPS-1:0] & valid_group_mask_q))
                $fatal(1,
                    "P24_LOCAL_REPLAY_UNKNOWN_LEGAL_GROUP_MASK_BITS mask=%h valid=%h",
                    group_mask_bits, valid_group_mask_q);
            if (response_audit_fault_fire)
                $fatal(1,
                    "P24_LOCAL_REPLAY_RESPONSE_METADATA_MISMATCH exp_pos=%0d exp_group=%0d act_pos=%0d act_group=%0d weight_group=%0d tag=%0d/%0d mask=%h",
                    audit_expected_position_q, audit_expected_group_q,
                    audit_actual_position_q,
                    audit_actual_activation_group_q,
                    audit_actual_weight_group_q,
                    audit_actual_tile_tag_q, tile_tag_q,
                    audit_actual_mask_q);
            if (launch_contract_fault)
                $fatal(1,
                    "P24_LOCAL_REPLAY_FIXED_RESPONSE_LATENCY_MISMATCH align=%0b weight=%0b",
                    activation_align_valid_q[WEIGHT_RESPONSE_LATENCY],
                    weight_replay_rsp_valid);
            if (activation_launch_metadata_fault)
                $fatal(1,
                    "P24_LOCAL_REPLAY_ACTIVATION_METADATA_MISMATCH exp_pos=%0d min_group=%0d got=%0d/%0d",
                    weight_request_position_q, weight_request_group_q,
                    activation_rsp_position, activation_rsp_group);
            if (weight_req_fire &&
                ((activation_rsp_position !== weight_request_position_q) ||
                 (activation_zero_group_skip_q ?
                    (activation_rsp_group < weight_request_group_q) :
                    (activation_rsp_group != weight_request_group_q)) ||
                 (activation_rsp_group >= group_count_q)))
                $fatal(1,
                    "P24_LOCAL_REPLAY_LAUNCH_METADATA_MISMATCH exp_pos=%0d min_group=%0d got=%0d/%0d",
                    weight_request_position_q, weight_request_group_q,
                    activation_rsp_position, activation_rsp_group);
            if (weight_req_fire &&
                (weight_replay_req_group !== activation_rsp_group))
                $fatal(1,
                    "P24_LOCAL_REPLAY_WEIGHT_GROUP_NOT_ACTIVATION_GROUP");
            if (group_mask_fire &&
                (group_mask_position !== group_mask_receive_position_q))
                $fatal(1,
                    "P24_LOCAL_REPLAY_GROUP_MASK_POSITION_MISMATCH exp=%0d got=%0d",
                    group_mask_receive_position_q, group_mask_position);
            if (activation_zero_group_skip_q && activation_req_fire &&
                (!(group_mask_loaded_q || group_mask_bypass_valid) ||
                 !selected_group_found ||
                 !selected_group_mask[activation_req_group] ||
                 (activation_req_group < activation_request_group_q) ||
                 (activation_req_group >= group_count_q)))
                $fatal(1,
                    "P24_LOCAL_REPLAY_MASKED_REQUEST_NOT_STRICTLY_ORDERED pos=%0d group=%0d min=%0d",
                    activation_req_position, activation_req_group,
                    activation_request_group_q);
            if (activation_zero_group_skip_q && activation_req_fire &&
                ($isunknown({selected_group, selected_group_onehot}) ||
                 !$onehot(selected_group_onehot) ||
                 (selected_group_onehot[integer'(selected_group)] !== 1'b1)))
                $fatal(1,
                    "P24_LOCAL_REPLAY_SELECTED_GROUP_ONEHOT_MISMATCH group=%0d onehot=%h",
                    selected_group, selected_group_onehot);
            if (activation_zero_group_skip_q && activation_req_fire &&
                (selected_group_is_last !==
                 (selected_group == last_group_q)))
                $fatal(1,
                    "P24_LOCAL_REPLAY_FINAL_SENTINEL_EQUIVALENCE_FAILED selected=%0d last=%0d remaining=%h",
                    selected_group, last_group_q,
                    selected_group_remaining_mask);
            if (group_mask_loaded_q && (group_count_q != 0) &&
                !pending_group_mask_q[integer'(last_group_q)])
                $fatal(1,
                    "P24_LOCAL_REPLAY_MASK_LOST_FINAL_SENTINEL");
            if (weight_replay_rsp_valid && !weight_replay_rsp_ready)
                $fatal(1,
                    "P24_LOCAL_REPLAY_RESERVED_WEIGHT_RESPONSE_STALLED");
            // The audit stage is one clock behind response ingress.  Its
            // fault-commit edge may coincide with exactly one additional
            // ready/valid pair; that pair is dead epoch state and is removed
            // by global fault clear.  Sticky fault must stop every later
            // pair, and the registered commit must synchronously terminate
            // running_q.
            if (fault_q && response_pair_fire)
                $fatal(1,
                    "P24_LOCAL_REPLAY_RESPONSE_AFTER_STICKY_FAULT");
            if (audit_fault_commit_q && response_pair_fire)
                $fatal(1,
                    "P24_LOCAL_REPLAY_MORE_THAN_ONE_DEAD_PAIR_AFTER_AUDIT_FAULT");
            if (audit_fault_commit_q && (!fault_q || running_q))
                $fatal(1,
                    "P24_LOCAL_REPLAY_AUDIT_FAULT_DID_NOT_TERMINATE_EPOCH");
            if (joined_replay_groups !==
                (response_audit_retired_shadow_q +
                 (response_audit_valid_q ? 64'd1 : 64'd0)))
                $fatal(1,
                    "P24_LOCAL_REPLAY_AUDIT_VALID_LOST joined=%0d retired=%0d pending=%0b",
                    joined_replay_groups,
                    response_audit_retired_shadow_q,
                    response_audit_valid_q);
            if ((scalar_equivalent_groups +
                 (response_audit_valid_q ?
                    response_audit_scalar_groups_q : 6'd0)) !==
                accepted_scalar_shadow_q)
                $fatal(1,
                    "P24_LOCAL_REPLAY_SCALAR_AUDIT_MISMATCH counted=%0d pending=%0d accepted=%0d",
                    scalar_equivalent_groups,
                    response_audit_valid_q ?
                        response_audit_scalar_groups_q : 6'd0,
                    accepted_scalar_shadow_q);
            if (done &&
                (response_audit_valid_q || (|activation_align_valid_q) ||
                 group_mask_loaded_q || (pending_group_mask_q != '0)))
                $fatal(1,
                    "P24_LOCAL_REPLAY_DONE_WITH_PENDING_PIPELINE");
            if (cluster_result_valid &&
                (result_fifo_count_q == RESULT_FIFO_DEPTH) &&
                !p24_native_result_fire)
                $fatal(1, "P24_LOCAL_REPLAY_RESULT_FIFO_OVERFLOW");
            if (start_fire && cluster_result_valid)
                $fatal(1,
                    "P24_LOCAL_REPLAY_START_OVERLAPS_CLUSTER_RESULT");
            if (cluster_result_valid &&
                (cluster_out_valid !== run_pe_mask_q))
                $fatal(1,
                    "P24_LOCAL_REPLAY_CLUSTER_MASK_MISMATCH got=%h expected=%h",
                    cluster_out_valid, run_pe_mask_q);
            if (cluster_result_valid) begin
                for (assert_pe_i = 0; assert_pe_i < PE_COUNT;
                     assert_pe_i = assert_pe_i + 1) begin
                    if (cluster_out_valid[assert_pe_i] &&
                        (cluster_out_pos[assert_pe_i*POS_W +: POS_W] !=
                         cluster_out_pos[0 +: POS_W]))
                        $fatal(1,
                            "P24_LOCAL_REPLAY_CLUSTER_POSITION_MISMATCH pe=%0d",
                            assert_pe_i);
                end
            end
            if (reserved_results_q > RESULT_FIFO_DEPTH)
                $fatal(1, "P24_LOCAL_REPLAY_RESULT_CREDIT_OVERFLOW");
            if (reserved_results_q < result_fifo_count_q)
                $fatal(1,
                    "P24_LOCAL_REPLAY_RESULT_CREDIT_BELOW_FIFO reserved=%0d fifo=%0d",
                    reserved_results_q, result_fifo_count_q);
            if (!op05_p24p8_e32_q && result_fire &&
                (results_remaining_q == 0))
                $fatal(1, "P24_LOCAL_REPLAY_RESULT_AFTER_COMPLETION");
            if (p24_native_result_fire &&
                (reserved_results_q == 0))
                $fatal(1, "P24_LOCAL_REPLAY_RESULT_WITHOUT_CREDIT");
            for (assert_pe_i = 0; assert_pe_i < PE_COUNT;
                 assert_pe_i = assert_pe_i + 1) begin
                if ((result_wr_ptr_pe_q[assert_pe_i] !== result_wr_ptr_q) ||
                    (result_rd_ptr_pe_q[assert_pe_i] !== result_rd_ptr_q))
                    $fatal(1,
                        "P24_LOCAL_REPLAY_BANK_POINTER_DIVERGENCE pe=%0d wr=%0d/%0d rd=%0d/%0d",
                        assert_pe_i,
                        result_wr_ptr_pe_q[assert_pe_i], result_wr_ptr_q,
                        result_rd_ptr_pe_q[assert_pe_i], result_rd_ptr_q);
            end
            if (result_stalled_q &&
                ((!result_valid) ||
                 (result_position !== held_result_position_q) ||
                 (result_pe_mask !== held_result_mask_q) ||
                 (result_acc !== held_result_acc_q)))
                $fatal(1, "P24_LOCAL_REPLAY_RESULT_CHANGED_WHILE_STALLED");
            result_stalled_q <= result_valid && !result_ready;
            if (result_valid && !result_ready) begin
                held_result_position_q <= result_position;
                held_result_mask_q <= result_pe_mask;
                held_result_acc_q <= result_acc;
            end

            if (start_fire) begin
                accepted_scalar_shadow_q <= '0;
                response_audit_retired_shadow_q <= '0;
            end else begin
                if (response_pair_fire)
                    accepted_scalar_shadow_q <=
                        accepted_scalar_shadow_q +
                        pe_mask_popcount(weight_replay_rsp_pe_mask);
                if (response_audit_valid_q)
                    response_audit_retired_shadow_q <=
                        response_audit_retired_shadow_q + 64'd1;
            end
            if (response_pair_fire) begin
                audit_expected_position_q <= response_position_q;
                audit_expected_group_q <= response_group_q;
                audit_actual_position_q <=
                    activation_align_position_q[WEIGHT_RESPONSE_LATENCY];
                audit_actual_activation_group_q <=
                    activation_align_group_q[WEIGHT_RESPONSE_LATENCY];
                audit_actual_weight_group_q <= weight_replay_rsp_group;
                audit_actual_tile_tag_q <= weight_replay_rsp_tile_tag;
                audit_actual_mask_q <= weight_replay_rsp_pe_mask;
            end
        end
    end
    // synthesis translate_on
`endif

endmodule
