`timescale 1ns/1ps

// Timing-hardened ordered P24 activation provider.
//
// Upstream requests are position-major/group-minor.  By default every group is
// strictly contiguous, which lets the provider advance tap, channel-tile,
// output-coordinate, and padded-origin state with add/compare/case logic.
// ENABLE_EXACT_EVENT_SUPPORT optionally lets linear-mode callers omit empty
// groups while retaining strict position order and the original final-group
// sentinel.  That mode derives the linear geometry directly from req_group so
// skipped groups never desynchronize a hidden cursor.  Every accepted request is
// converted immediately into a planned queue record containing:
//   * zero, one, or two physical P24 store addresses;
//   * one of four constant shared-spike assembly patterns;
//   * already-resolved shared and depthwise lane-valid masks.
// The response path therefore contains only fixed slices/muxes and masking.
//
// Store address: position * 32 + channel_tile24.
// Dense/linear canonical32 records use offsets 0/8/16 in a pair of adjacent
// P24 records.  Dense K3/C16 uses a split16 pattern across two kernel taps.
// Depthwise K3/K7 maps group g to two private taps (2*g,2*g+1) for 24 PEs.
module v5_p24_local_activation_provider #(
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer TILE_CHANNELS = 24,
    parameter integer STORE_TILES = 32,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_CHANNELS = 768,
    parameter integer MAX_GROUPS = 72,
    parameter integer QUEUE_DEPTH = 8,
    parameter integer ENABLE_EXACT_EVENT_SUPPORT = 0,
    // E1: one planner carries both position payloads; control remains II=1.
    parameter integer DUAL_POSITION_PAYLOAD = 0,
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
    parameter integer STORE_ADDR_W =
        (MAX_POSITIONS * STORE_TILES <= 1) ? 1 :
        $clog2(MAX_POSITIONS * STORE_TILES)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic cfg_valid,
    output logic cfg_ready,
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
    input  logic [CHANNEL_W-1:0] cfg_output_channel_base,
    input  logic [PE_COUNT-1:0] cfg_pe_mask,

    output logic busy,
    output logic fault,

    input  logic req_valid,
    output logic req_ready,
    input  logic [POS_W-1:0] req_position,
    input  logic [GROUP_ADDR_W-1:0] req_group,

    output logic rsp_valid,
    input  logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_ADDR_W-1:0] rsp_group,
    output logic [LANES*3-1:0] shared_spike,
    output logic [LANES-1:0] shared_lane_valid,
    output logic [PE_COUNT*2*3-1:0] dw_spike,
    output logic [PE_COUNT*LANES-1:0] dw_lane_valid,
    output logic [LANES*3-1:0] activation_rsp_spike,
    output logic [LANES-1:0] activation_rsp_lane_valid,
    output logic [PE_COUNT*2*3-1:0] activation_rsp_dw_spike,
    output logic [PE_COUNT*LANES-1:0] activation_rsp_pe_lane_valid,
    output logic rsp_depthwise,
    output logic [LANES*3-1:0] companion_spike,

    output logic rd0_req_valid,
    input  logic rd0_req_ready,
    output logic [STORE_ADDR_W-1:0] rd0_req_addr,
    input  logic rd0_rsp_valid,
    output logic rd0_rsp_ready,
    input  logic [STORE_ADDR_W-1:0] rd0_rsp_addr,
    input  logic [TILE_CHANNELS*3*(1+DUAL_POSITION_PAYLOAD)-1:0] rd0_rsp_data,

    output logic rd1_req_valid,
    input  logic rd1_req_ready,
    output logic [STORE_ADDR_W-1:0] rd1_req_addr,
    input  logic rd1_rsp_valid,
    output logic rd1_rsp_ready,
    input  logic [STORE_ADDR_W-1:0] rd1_rsp_addr,
    input  logic [TILE_CHANNELS*3*(1+DUAL_POSITION_PAYLOAD)-1:0] rd1_rsp_data,

    output logic [63:0] accepted_requests,
    output logic [63:0] retired_responses,
    output logic [63:0] physical_reads,
    output logic [63:0] dual_read_cycles,
    output logic [63:0] same_parity_conflicts,
    output logic [63:0] queue_full_stalls
);
    localparam integer RECORD_W = TILE_CHANNELS * 3 * (1+DUAL_POSITION_PAYLOAD);
    localparam integer QPTR_W =
        (QUEUE_DEPTH <= 1) ? 1 : $clog2(QUEUE_DEPTH);
    localparam integer QCOUNT_W =
        (QUEUE_DEPTH <= 1) ? 1 : $clog2(QUEUE_DEPTH + 1);
    localparam logic [1:0] PATTERN_OFF0 = 2'd0;
    localparam logic [1:0] PATTERN_OFF8 = 2'd1;
    localparam logic [1:0] PATTERN_OFF16 = 2'd2;
    localparam logic [1:0] PATTERN_SPLIT16 = 2'd3;

    logic cfg_active_q;
    logic fault_q;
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
    logic [4:0] output_tile_q;
    logic [CHANNEL_W-1:0] output_channel_base_q;
    logic [PE_COUNT-1:0] pe_mask_q;

    // Ordered request/planner recurrence state.
    logic [POS_W-1:0] expected_position_q;
    logic [GROUP_ADDR_W-1:0] expected_group_q;
    logic [15:0] plan_oh_q;
    logic [15:0] plan_ow_q;
    logic signed [16:0] plan_origin_h_q;
    logic signed [16:0] plan_origin_w_q;
    logic signed [31:0] plan_origin_record_q;
    logic signed [31:0] row_wrap_delta_q;
    logic [15:0] plan_channel_base_q;
    logic [4:0] plan_tile_q;
    logic [1:0] plan_pattern_q;
    logic [5:0] plan_tap_q;
    logic [2:0] plan_tap_kh_q;
    logic [2:0] plan_tap_kw_q;
    logic all_requests_accepted_q;

    logic exact_linear_mode;
    logic request_order_ok;
    logic [15:0] req_linear_channel_base;
    logic [4:0] req_linear_tile;
    logic [1:0] req_linear_pattern;

    // One elastic planning cut. Stage A registers coordinate/record adds;
    // Stage B performs only bounds checks, mask generation, and queue write.
    logic plan_pipe_valid_q;
    logic [POS_W-1:0] plan_pipe_position_q;
    logic [GROUP_ADDR_W-1:0] plan_pipe_group_q;
    logic plan_pipe_linear_q;
    logic plan_pipe_depthwise_q;
    logic plan_pipe_split16_q;
    logic [1:0] plan_pipe_pattern_q;
    logic [15:0] plan_pipe_channel_base_q;
    logic [4:0] plan_pipe_tile_q;
    logic signed [17:0] plan_pipe_tap0_h_q;
    logic signed [17:0] plan_pipe_tap0_w_q;
    logic signed [17:0] plan_pipe_tap1_h_q;
    logic signed [17:0] plan_pipe_tap1_w_q;
    logic signed [31:0] plan_pipe_tap0_record_q;
    logic signed [31:0] plan_pipe_tap1_record_q;
    logic plan_pipe_tap0_kernel_valid_q;
    logic plan_pipe_tap1_kernel_valid_q;
    logic plan_commit;

    // Planned descriptor queue.
    logic q_valid [0:QUEUE_DEPTH-1];
    logic [POS_W-1:0] q_position [0:QUEUE_DEPTH-1];
    logic [GROUP_ADDR_W-1:0] q_group [0:QUEUE_DEPTH-1];
    logic q_depthwise [0:QUEUE_DEPTH-1];
    logic [1:0] q_pattern [0:QUEUE_DEPTH-1];
    logic [LANES-1:0] q_shared_mask [0:QUEUE_DEPTH-1];
    logic [PE_COUNT-1:0] q_dw_mask0 [0:QUEUE_DEPTH-1];
    logic [PE_COUNT-1:0] q_dw_mask1 [0:QUEUE_DEPTH-1];
    logic q_need0 [0:QUEUE_DEPTH-1];
    logic q_need1 [0:QUEUE_DEPTH-1];
    logic q_issued0 [0:QUEUE_DEPTH-1];
    logic q_issued1 [0:QUEUE_DEPTH-1];
    logic q_got0 [0:QUEUE_DEPTH-1];
    logic q_got1 [0:QUEUE_DEPTH-1];
    logic [STORE_ADDR_W-1:0] q_addr0 [0:QUEUE_DEPTH-1];
    logic [STORE_ADDR_W-1:0] q_addr1 [0:QUEUE_DEPTH-1];
    (* ram_style="distributed" *) logic [RECORD_W-1:0] q_data0 [0:QUEUE_DEPTH-1];
    (* ram_style="distributed" *) logic [RECORD_W-1:0] q_data1 [0:QUEUE_DEPTH-1];
    logic [QPTR_W-1:0] q_wr_ptr_q;
    logic [QPTR_W-1:0] q_rd_ptr_q;
    logic [QCOUNT_W-1:0] q_count_q;

    logic [QPTR_W-1:0] tag0_mem [0:QUEUE_DEPTH-1];
    logic [QPTR_W-1:0] tag1_mem [0:QUEUE_DEPTH-1];
    logic [QPTR_W-1:0] tag0_wr_ptr_q;
    logic [QPTR_W-1:0] tag0_rd_ptr_q;
    logic [QPTR_W-1:0] tag1_wr_ptr_q;
    logic [QPTR_W-1:0] tag1_rd_ptr_q;
    logic [QCOUNT_W-1:0] tag0_count_q;
    logic [QCOUNT_W-1:0] tag1_count_q;
    // Runtime queue occupancy must terminate locally.  These two status
    // registers are the only provider-idle signals allowed to leave this
    // module; otherwise tag0_count fans through shell/weighted-layer cleanup
    // and into hundreds of supervisor/top-level CE pins.
    (* keep = "true", max_fanout = 16 *) logic busy_status_q;
    (* keep = "true", max_fanout = 16 *) logic cfg_idle_status_q;
    logic busy_internal;
    logic idle_internal;

    logic desc_need0;
    logic desc_need1;
    logic [STORE_ADDR_W-1:0] desc_addr0;
    logic [STORE_ADDR_W-1:0] desc_addr1;
    logic [1:0] desc_pattern;
    logic [LANES-1:0] desc_shared_mask;
    logic [PE_COUNT-1:0] desc_dw_mask0;
    logic [PE_COUNT-1:0] desc_dw_mask1;

    logic signed [17:0] tap0_h;
    logic signed [17:0] tap0_w;
    logic signed [17:0] tap1_h;
    logic signed [17:0] tap1_w;
    logic signed [31:0] tap0_record;
    logic signed [31:0] tap1_record;
    logic pipe_tap0_spatial_valid;
    logic pipe_tap1_spatial_valid;
    logic tap0_kernel_valid;
    logic tap1_kernel_valid;
    logic [2:0] tap1_kh;
    logic [2:0] tap1_kw;
    logic [5:0] valid_shared_lanes;
    logic shared_spans_second;

    logic rd0_candidate_valid;
    logic rd1_candidate_valid;
    logic [QPTR_W-1:0] rd0_candidate_slot;
    logic [QPTR_W-1:0] rd1_candidate_slot;
    logic [STORE_ADDR_W-1:0] rd0_candidate_addr;
    logic [STORE_ADDR_W-1:0] rd1_candidate_addr;
    logic rd1_starved_q;
    // Two-entry registered request slices remove the queue-search mux from
    // the store boundary while preserving steady-state II=1.
    logic [1:0] rd0_fifo_count_q;
    logic [1:0] rd1_fifo_count_q;
    logic [STORE_ADDR_W-1:0] rd0_fifo_addr0_q;
    logic [STORE_ADDR_W-1:0] rd0_fifo_addr1_q;
    logic [STORE_ADDR_W-1:0] rd1_fifo_addr0_q;
    logic [STORE_ADDR_W-1:0] rd1_fifo_addr1_q;
    logic [QPTR_W-1:0] rd0_fifo_slot0_q;
    logic [QPTR_W-1:0] rd0_fifo_slot1_q;
    logic [QPTR_W-1:0] rd1_fifo_slot0_q;
    logic [QPTR_W-1:0] rd1_fifo_slot1_q;
    logic rd0_fifo_push;
    logic rd1_fifo_push;

    logic req_fire;
    logic cfg_fire;
    logic head_complete;
    logic head_dequeue;
    logic rd0_req_fire;
    logic rd1_req_fire;
    logic rd0_rsp_fire;
    logic rd1_rsp_fire;
    logic rsp_fire;

    logic out_valid_q;
    logic [POS_W-1:0] out_position_q;
    logic [GROUP_ADDR_W-1:0] out_group_q;
    logic [LANES*3-1:0] out_shared_spike_q;
    logic [LANES-1:0] out_shared_lane_valid_q;
    logic [PE_COUNT*2*3-1:0] out_dw_spike_q;
    logic [PE_COUNT*LANES-1:0] out_dw_lane_valid_q;
    logic out_depthwise_q;

    logic [2*RECORD_W-1:0] head_pair;
    logic [LANES*3-1:0] head_shared_raw;
    logic [LANES*3-1:0] head_shared_masked;
    logic [PE_COUNT*2*3-1:0] head_dw_spike;
    logic [PE_COUNT*LANES-1:0] head_dw_lane_valid;

    integer scan_offset;
    integer scan_index;
    integer reset_index;
    integer plan_lane_index;
    integer assemble_lane_index;
    integer pe_index;

    function automatic [QPTR_W-1:0] qptr_add(
        input [QPTR_W-1:0] base,
        input integer offset
    );
        qptr_add = QPTR_W'(base + offset);
    endfunction

    function automatic [4:0] p24_tile_from_base(
        input logic [CHANNEL_W-1:0] channel_base
    );
        begin
            unique case (channel_base)
                CHANNEL_W'(0):   p24_tile_from_base = 5'd0;
                CHANNEL_W'(24):  p24_tile_from_base = 5'd1;
                CHANNEL_W'(48):  p24_tile_from_base = 5'd2;
                CHANNEL_W'(72):  p24_tile_from_base = 5'd3;
                CHANNEL_W'(96):  p24_tile_from_base = 5'd4;
                CHANNEL_W'(120): p24_tile_from_base = 5'd5;
                CHANNEL_W'(144): p24_tile_from_base = 5'd6;
                CHANNEL_W'(168): p24_tile_from_base = 5'd7;
                CHANNEL_W'(192): p24_tile_from_base = 5'd8;
                CHANNEL_W'(216): p24_tile_from_base = 5'd9;
                CHANNEL_W'(240): p24_tile_from_base = 5'd10;
                CHANNEL_W'(264): p24_tile_from_base = 5'd11;
                CHANNEL_W'(288): p24_tile_from_base = 5'd12;
                CHANNEL_W'(312): p24_tile_from_base = 5'd13;
                CHANNEL_W'(336): p24_tile_from_base = 5'd14;
                CHANNEL_W'(360): p24_tile_from_base = 5'd15;
                CHANNEL_W'(384): p24_tile_from_base = 5'd16;
                CHANNEL_W'(408): p24_tile_from_base = 5'd17;
                CHANNEL_W'(432): p24_tile_from_base = 5'd18;
                CHANNEL_W'(456): p24_tile_from_base = 5'd19;
                CHANNEL_W'(480): p24_tile_from_base = 5'd20;
                CHANNEL_W'(504): p24_tile_from_base = 5'd21;
                CHANNEL_W'(528): p24_tile_from_base = 5'd22;
                CHANNEL_W'(552): p24_tile_from_base = 5'd23;
                CHANNEL_W'(576): p24_tile_from_base = 5'd24;
                CHANNEL_W'(600): p24_tile_from_base = 5'd25;
                CHANNEL_W'(624): p24_tile_from_base = 5'd26;
                CHANNEL_W'(648): p24_tile_from_base = 5'd27;
                CHANNEL_W'(672): p24_tile_from_base = 5'd28;
                CHANNEL_W'(696): p24_tile_from_base = 5'd29;
                CHANNEL_W'(720): p24_tile_from_base = 5'd30;
                CHANNEL_W'(744): p24_tile_from_base = 5'd31;
                default: p24_tile_from_base = 5'd0;
            endcase
        end
    endfunction

    function automatic signed [31:0] kernel_row_offset(
        input logic [2:0] kh,
        input logic [15:0] width
    );
        logic signed [31:0] w;
        begin
            w = $signed({1'b0, width});
            unique case (kh)
                3'd0: kernel_row_offset = 32'sd0;
                3'd1: kernel_row_offset = w;
                3'd2: kernel_row_offset = w <<< 1;
                3'd3: kernel_row_offset = (w <<< 1) + w;
                3'd4: kernel_row_offset = w <<< 2;
                3'd5: kernel_row_offset = (w <<< 2) + w;
                3'd6: kernel_row_offset = (w <<< 2) + (w <<< 1);
                default: kernel_row_offset = 32'sd0;
            endcase
        end
    endfunction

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

    // Exact-event linear geometry.  A canonical 32-channel group advances
    // through resident P24 records as 0/8/16, then starts four tiles later:
    //   channel_base = 32*g, tile = floor(4*g/3), pattern = g mod 3.
    function automatic [15:0] linear_channel_base_from_group(
        input logic [GROUP_ADDR_W-1:0] group_index
    );
        linear_channel_base_from_group = 16'($unsigned(group_index) << 5);
    endfunction

    function automatic [4:0] linear_tile_from_group(
        input logic [GROUP_ADDR_W-1:0] group_index
    );
        linear_tile_from_group = 5'((4 * $unsigned(group_index)) / 3);
    endfunction

    function automatic [1:0] linear_pattern_from_group(
        input logic [GROUP_ADDR_W-1:0] group_index
    );
        begin
            unique case ($unsigned(group_index) % 3)
                0: linear_pattern_from_group = PATTERN_OFF0;
                1: linear_pattern_from_group = PATTERN_OFF8;
                default: linear_pattern_from_group = PATTERN_OFF16;
            endcase
        end
    endfunction

    assign fault = fault_q;
    assign busy_internal = cfg_active_q || plan_pipe_valid_q ||
        (q_count_q != 0) || out_valid_q ||
        (tag0_count_q != 0) || (tag1_count_q != 0) ||
        (rd0_fifo_count_q != 0) || (rd1_fifo_count_q != 0);
    assign idle_internal = !cfg_active_q && !plan_pipe_valid_q &&
        (q_count_q == 0) && !out_valid_q &&
        (tag0_count_q == 0) && (tag1_count_q == 0) &&
        (rd0_fifo_count_q == 0) && (rd1_fifo_count_q == 0);
    assign busy = busy_status_q;
    assign cfg_ready = rst_n && !clear && !fault_q &&
                       cfg_idle_status_q;
    assign cfg_fire = cfg_valid && cfg_ready;
    assign exact_linear_mode = (ENABLE_EXACT_EVENT_SUPPORT != 0) &&
                               linear_mode_q;
    assign req_linear_channel_base =
        linear_channel_base_from_group(req_group);
    assign req_linear_tile = linear_tile_from_group(req_group);
    assign req_linear_pattern = linear_pattern_from_group(req_group);
    assign request_order_ok = (req_position == expected_position_q) &&
        (exact_linear_mode ?
            ((req_group >= expected_group_q) &&
             ({1'b0, req_group} < group_count_q)) :
            (req_group == expected_group_q));
    assign req_ready = rst_n && !clear && cfg_active_q && !fault_q &&
                       !all_requests_accepted_q &&
                       (!plan_pipe_valid_q ||
                        (q_count_q < QUEUE_DEPTH)) &&
                       request_order_ok;
    assign req_fire = req_valid && req_ready;
    assign plan_commit = plan_pipe_valid_q &&
                         (q_count_q < QUEUE_DEPTH);

    assign rsp_valid = out_valid_q;
    assign rsp_position = out_position_q;
    assign rsp_group = out_group_q;
    assign shared_spike = out_shared_spike_q;
    assign shared_lane_valid = out_shared_lane_valid_q;
    assign dw_spike = out_dw_spike_q;
    assign dw_lane_valid = out_dw_lane_valid_q;
    assign activation_rsp_spike = out_shared_spike_q;
    assign activation_rsp_lane_valid = out_shared_lane_valid_q;
    assign activation_rsp_dw_spike = out_dw_spike_q;
    assign activation_rsp_pe_lane_valid = out_dw_lane_valid_q;
    assign rsp_depthwise = out_depthwise_q;
    assign rsp_fire = rsp_valid && rsp_ready;

    // The second tap coordinate is only +1 in row-major K3/K7 order.
    always_comb begin
        tap1_kh = plan_tap_kh_q;
        tap1_kw = plan_tap_kw_q + 3'd1;
        if (((kernel_size_q == 2'd2) && (plan_tap_kw_q == 3'd6)) ||
            ((kernel_size_q != 2'd2) && (plan_tap_kw_q == 3'd2))) begin
            tap1_kh = plan_tap_kh_q + 3'd1;
            tap1_kw = 3'd0;
        end
    end

    always_comb begin : plan_descriptor
        tap0_h = plan_origin_h_q + $signed({15'd0, plan_tap_kh_q});
        tap0_w = plan_origin_w_q + $signed({15'd0, plan_tap_kw_q});
        tap1_h = plan_origin_h_q + $signed({15'd0, tap1_kh});
        tap1_w = plan_origin_w_q + $signed({15'd0, tap1_kw});
        tap0_record = plan_origin_record_q +
                      kernel_row_offset(plan_tap_kh_q, in_w_q) +
                      $signed({29'd0, plan_tap_kw_q});
        tap1_record = plan_origin_record_q +
                      kernel_row_offset(tap1_kh, in_w_q) +
                      $signed({29'd0, tap1_kw});
        pipe_tap0_spatial_valid = (plan_pipe_tap0_h_q >= 0) &&
            (plan_pipe_tap0_h_q < $signed({1'b0, in_h_q})) &&
            (plan_pipe_tap0_w_q >= 0) &&
            (plan_pipe_tap0_w_q < $signed({1'b0, in_w_q}));
        pipe_tap1_spatial_valid = (plan_pipe_tap1_h_q >= 0) &&
            (plan_pipe_tap1_h_q < $signed({1'b0, in_h_q})) &&
            (plan_pipe_tap1_w_q >= 0) &&
            (plan_pipe_tap1_w_q < $signed({1'b0, in_w_q}));
        tap0_kernel_valid = plan_tap_q <
            ((kernel_size_q == 2'd2) ? 6'd49 : 6'd9);
        tap1_kernel_valid = (plan_tap_q + 6'd1) <
            ((kernel_size_q == 2'd2) ? 6'd49 : 6'd9);

        desc_need0 = 1'b0;
        desc_need1 = 1'b0;
        desc_addr0 = '0;
        desc_addr1 = '0;
        desc_pattern = plan_pipe_pattern_q;
        desc_shared_mask = '0;
        desc_dw_mask0 = '0;
        desc_dw_mask1 = '0;
        valid_shared_lanes = 6'd0;
        shared_spans_second = 1'b0;

        if (plan_pipe_depthwise_q) begin
            desc_pattern = PATTERN_OFF0;
            desc_need0 = plan_pipe_tap0_kernel_valid_q &&
                         pipe_tap0_spatial_valid;
            desc_need1 = plan_pipe_tap1_kernel_valid_q &&
                         pipe_tap1_spatial_valid;
            desc_addr0 = STORE_ADDR_W'(
                (plan_pipe_tap0_record_q <<< 5) +
                $signed({27'd0, output_tile_q}));
            desc_addr1 = STORE_ADDR_W'(
                (plan_pipe_tap1_record_q <<< 5) +
                $signed({27'd0, output_tile_q}));
            for (plan_lane_index = 0; plan_lane_index < PE_COUNT;
                 plan_lane_index = plan_lane_index + 1) begin
                desc_dw_mask0[plan_lane_index] = desc_need0 &&
                    pe_mask_q[plan_lane_index] &&
                    ((output_channel_base_q + plan_lane_index) <
                     in_channels_q);
                desc_dw_mask1[plan_lane_index] = desc_need1 &&
                    pe_mask_q[plan_lane_index] &&
                    ((output_channel_base_q + plan_lane_index) <
                     in_channels_q);
            end
        end else if (plan_pipe_split16_q) begin
            desc_pattern = PATTERN_SPLIT16;
            desc_need0 = plan_pipe_tap0_kernel_valid_q &&
                         pipe_tap0_spatial_valid;
            desc_need1 = plan_pipe_tap1_kernel_valid_q &&
                         pipe_tap1_spatial_valid;
            desc_addr0 = STORE_ADDR_W'(
                plan_pipe_tap0_record_q <<< 5);
            desc_addr1 = STORE_ADDR_W'(
                plan_pipe_tap1_record_q <<< 5);
            desc_shared_mask[15:0] = {16{desc_need0}};
            desc_shared_mask[31:16] = {16{desc_need1}};
        end else begin
            if (plan_pipe_linear_q) begin
                if (plan_pipe_channel_base_q < in_channels_q) begin
                    if ((plan_pipe_channel_base_q + LANES) <= in_channels_q)
                        valid_shared_lanes = LANES;
                    else
                        valid_shared_lanes = 6'(
                            in_channels_q - plan_pipe_channel_base_q);
                end
                desc_need0 = (valid_shared_lanes != 0);
                desc_addr0 = STORE_ADDR_W'(
                    (STORE_ADDR_W'(plan_pipe_position_q) << 5) +
                    plan_pipe_tile_q);
            end else begin
                valid_shared_lanes = LANES;
                desc_need0 = pipe_tap0_spatial_valid;
                desc_addr0 = STORE_ADDR_W'(
                    (plan_pipe_tap0_record_q <<< 5) +
                    $signed({27'd0, plan_pipe_tile_q}));
            end
            unique case (plan_pipe_pattern_q)
                PATTERN_OFF0:
                    shared_spans_second = valid_shared_lanes > 6'd24;
                PATTERN_OFF8:
                    shared_spans_second = valid_shared_lanes > 6'd16;
                default:
                    shared_spans_second = valid_shared_lanes > 6'd8;
            endcase
            desc_need1 = desc_need0 && shared_spans_second;
            desc_addr1 = desc_addr0 + STORE_ADDR_W'(1);
            for (plan_lane_index = 0; plan_lane_index < LANES;
                 plan_lane_index = plan_lane_index + 1)
                desc_shared_mask[plan_lane_index] = desc_need0 &&
                    (plan_lane_index < valid_shared_lanes);
        end
    end

    always_comb begin : schedule_reads
        logic found0;
        logic found1;
        found0 = 1'b0;
        found1 = 1'b0;
        rd0_candidate_valid = 1'b0;
        rd1_candidate_valid = 1'b0;
        rd0_candidate_slot = '0;
        rd1_candidate_slot = '0;
        rd0_candidate_addr = '0;
        rd1_candidate_addr = '0;
        for (scan_offset = 0; scan_offset < QUEUE_DEPTH;
             scan_offset = scan_offset + 1) begin
            scan_index = qptr_add(q_rd_ptr_q, scan_offset);
            if (!found0 && q_valid[scan_index] && q_need0[scan_index] &&
                !q_issued0[scan_index] && (tag0_count_q < QUEUE_DEPTH)) begin
                found0 = 1'b1;
                rd0_candidate_valid = 1'b1;
                rd0_candidate_slot = QPTR_W'(scan_index);
                rd0_candidate_addr = q_addr0[scan_index];
            end
            if (!found1 && q_valid[scan_index] && q_need1[scan_index] &&
                !q_issued1[scan_index] && (tag1_count_q < QUEUE_DEPTH)) begin
                found1 = 1'b1;
                rd1_candidate_valid = 1'b1;
                rd1_candidate_slot = QPTR_W'(scan_index);
                rd1_candidate_addr = q_addr1[scan_index];
            end
        end
    end

    // Fairness uses observed handshakes only and is independent of the
    // activation store's current or future bank hash.
    assign rd0_fifo_push = rd0_candidate_valid &&
                           (rd0_fifo_count_q != 2'd2);
    assign rd1_fifo_push = rd1_candidate_valid &&
                           (rd1_fifo_count_q != 2'd2);
    assign rd0_req_valid = (rd0_fifo_count_q != 0) &&
                           (tag0_count_q < QUEUE_DEPTH) &&
                           !(rd1_starved_q && (rd1_fifo_count_q != 0));
    assign rd0_req_addr = rd0_fifo_addr0_q;
    assign rd1_req_valid = (rd1_fifo_count_q != 0) &&
                           (tag1_count_q < QUEUE_DEPTH);
    assign rd1_req_addr = rd1_fifo_addr0_q;
    assign rd0_req_fire = rd0_req_valid && rd0_req_ready;
    assign rd1_req_fire = rd1_req_valid && rd1_req_ready;
    assign rd0_rsp_ready = (tag0_count_q != 0);
    assign rd1_rsp_ready = (tag1_count_q != 0);
    assign rd0_rsp_fire = rd0_rsp_valid && rd0_rsp_ready;
    assign rd1_rsp_fire = rd1_rsp_valid && rd1_rsp_ready;

    assign head_complete = (q_count_q != 0) && q_valid[q_rd_ptr_q] &&
                           (!q_need0[q_rd_ptr_q] || q_got0[q_rd_ptr_q]) &&
                           (!q_need1[q_rd_ptr_q] || q_got1[q_rd_ptr_q]);
    assign head_dequeue = head_complete && (!out_valid_q || rsp_ready);

    // 2026-09-23 E6: valid-tagged payload RAM. Each port has one write
    // address (the returned tag); allocation updates only metadata. A record
    // that needs no read is logically zero, exactly as the old allocation
    // clear. A needed record cannot retire until its matching response arrives.
    wire [RECORD_W-1:0] head_data0 = q_need0[q_rd_ptr_q] ? q_data0[q_rd_ptr_q] : '0;
    wire [RECORD_W-1:0] head_data1 = q_need1[q_rd_ptr_q] ? q_data1[q_rd_ptr_q] : '0;
    always_ff @(posedge clk)if(rst_n&&!clear)begin
        if(rd0_rsp_fire)q_data0[tag0_mem[tag0_rd_ptr_q]]<=rd0_rsp_data;
        if(rd1_rsp_fire)q_data1[tag1_mem[tag1_rd_ptr_q]]<=rd1_rsp_data;
    end

    always_comb begin : assemble_head
        head_pair = {head_data1[71:0], head_data0[71:0]};
        unique case (q_pattern[q_rd_ptr_q])
            PATTERN_OFF0: head_shared_raw = head_pair[95:0];
            PATTERN_OFF8: head_shared_raw = head_pair[119:24];
            PATTERN_OFF16: head_shared_raw = head_pair[143:48];
            default: head_shared_raw = {
                head_data1[47:0],
                head_data0[47:0]
            };
        endcase
        head_shared_masked = '0;
        for (assemble_lane_index = 0; assemble_lane_index < LANES;
             assemble_lane_index = assemble_lane_index + 1)
            if (q_shared_mask[q_rd_ptr_q][assemble_lane_index])
                head_shared_masked[assemble_lane_index*3 +: 3] =
                    head_shared_raw[assemble_lane_index*3 +: 3];

        head_dw_spike = '0;
        head_dw_lane_valid = '0;
        for (pe_index = 0; pe_index < PE_COUNT; pe_index = pe_index + 1) begin
            if (q_dw_mask0[q_rd_ptr_q][pe_index]) begin
                head_dw_spike[(pe_index*2)*3 +: 3] =
                    head_data0[pe_index*3 +: 3];
                head_dw_lane_valid[pe_index*LANES] = 1'b1;
            end
            if (q_dw_mask1[q_rd_ptr_q][pe_index]) begin
                head_dw_spike[(pe_index*2+1)*3 +: 3] =
                    head_data1[pe_index*3 +: 3];
                head_dw_lane_valid[pe_index*LANES+1] = 1'b1;
            end
        end
    end

    generate if(DUAL_POSITION_PAYLOAD != 0)begin:g_companion
        logic [143:0] pair_data;
        logic [95:0] raw_data;
        always_comb begin
            pair_data={head_data1[143:72],head_data0[143:72]};
            case(q_pattern[q_rd_ptr_q])
                PATTERN_OFF0:raw_data=pair_data[95:0];
                PATTERN_OFF8:raw_data=pair_data[119:24];
                PATTERN_OFF16:raw_data=pair_data[143:48];
                default:raw_data=0;
            endcase
        end
        always_ff @(posedge clk)if(head_dequeue)begin
            for(integer l=0;l<32;l++)companion_spike[l*3+:3]<=q_shared_mask[q_rd_ptr_q][l]?raw_data[l*3+:3]:3'd0;
        end
    end else begin:g_single_position
        assign companion_spike='0;
    end endgenerate

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            cfg_active_q <= 1'b0;
            fault_q <= 1'b0;
            busy_status_q <= 1'b0;
            cfg_idle_status_q <= 1'b0;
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
            output_tile_q <= '0;
            output_channel_base_q <= '0;
            pe_mask_q <= '0;
            expected_position_q <= '0;
            expected_group_q <= '0;
            plan_oh_q <= '0;
            plan_ow_q <= '0;
            plan_origin_h_q <= '0;
            plan_origin_w_q <= '0;
            plan_origin_record_q <= '0;
            row_wrap_delta_q <= '0;
            plan_channel_base_q <= '0;
            plan_tile_q <= '0;
            plan_pattern_q <= PATTERN_OFF0;
            plan_tap_q <= '0;
            plan_tap_kh_q <= '0;
            plan_tap_kw_q <= '0;
            all_requests_accepted_q <= 1'b0;
            plan_pipe_valid_q <= 1'b0;
            plan_pipe_position_q <= '0;
            plan_pipe_group_q <= '0;
            plan_pipe_linear_q <= 1'b0;
            plan_pipe_depthwise_q <= 1'b0;
            plan_pipe_split16_q <= 1'b0;
            plan_pipe_pattern_q <= PATTERN_OFF0;
            plan_pipe_channel_base_q <= '0;
            plan_pipe_tile_q <= '0;
            plan_pipe_tap0_h_q <= '0;
            plan_pipe_tap0_w_q <= '0;
            plan_pipe_tap1_h_q <= '0;
            plan_pipe_tap1_w_q <= '0;
            plan_pipe_tap0_record_q <= '0;
            plan_pipe_tap1_record_q <= '0;
            plan_pipe_tap0_kernel_valid_q <= 1'b0;
            plan_pipe_tap1_kernel_valid_q <= 1'b0;
            q_wr_ptr_q <= '0;
            q_rd_ptr_q <= '0;
            q_count_q <= '0;
            tag0_wr_ptr_q <= '0;
            tag0_rd_ptr_q <= '0;
            tag1_wr_ptr_q <= '0;
            tag1_rd_ptr_q <= '0;
            tag0_count_q <= '0;
            tag1_count_q <= '0;
            rd1_starved_q <= 1'b0;
            rd0_fifo_count_q <= '0;
            rd1_fifo_count_q <= '0;
            rd0_fifo_addr0_q <= '0;
            rd0_fifo_addr1_q <= '0;
            rd1_fifo_addr0_q <= '0;
            rd1_fifo_addr1_q <= '0;
            rd0_fifo_slot0_q <= '0;
            rd0_fifo_slot1_q <= '0;
            rd1_fifo_slot0_q <= '0;
            rd1_fifo_slot1_q <= '0;
            out_valid_q <= 1'b0;
            out_position_q <= '0;
            out_group_q <= '0;
            out_shared_spike_q <= '0;
            out_shared_lane_valid_q <= '0;
            out_dw_spike_q <= '0;
            out_dw_lane_valid_q <= '0;
            out_depthwise_q <= 1'b0;
            accepted_requests <= '0;
            retired_responses <= '0;
            physical_reads <= '0;
            dual_read_cycles <= '0;
            same_parity_conflicts <= '0;
            queue_full_stalls <= '0;
            for (reset_index = 0; reset_index < QUEUE_DEPTH;
                 reset_index = reset_index + 1) begin
                q_valid[reset_index] <= 1'b0;
                q_need0[reset_index] <= 1'b0;
                q_need1[reset_index] <= 1'b0;
                q_issued0[reset_index] <= 1'b0;
                q_issued1[reset_index] <= 1'b0;
                q_got0[reset_index] <= 1'b0;
                q_got1[reset_index] <= 1'b0;
            end
        end else begin
            // Look ahead on config acceptance so busy is already asserted in
            // the cycle immediately following the handshake.  Retirement is
            // deliberately conservative by one cycle; no parent may observe
            // idle before all local queue/tag state has drained.
            busy_status_q <= busy_internal || cfg_fire;
            cfg_idle_status_q <= idle_internal && !cfg_fire;

            if (cfg_fire) begin
                cfg_active_q <= 1'b1;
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
                output_tile_q <= p24_tile_from_base(cfg_output_channel_base);
                output_channel_base_q <= cfg_output_channel_base;
                pe_mask_q <= cfg_pe_mask;
                expected_position_q <= '0;
                expected_group_q <= '0;
                plan_oh_q <= '0;
                plan_ow_q <= '0;
                plan_origin_h_q <= -$signed({1'b0, cfg_padding});
                plan_origin_w_q <= -$signed({1'b0, cfg_padding});
                unique case (cfg_padding)
                    2'd0: plan_origin_record_q <= 32'sd0;
                    2'd1: plan_origin_record_q <=
                        -($signed({1'b0, cfg_in_w}) + 32'sd1);
                    2'd2: plan_origin_record_q <=
                        -(($signed({1'b0, cfg_in_w}) + 32'sd1) <<< 1);
                    default: plan_origin_record_q <=
                        -(($signed({1'b0, cfg_in_w}) + 32'sd1) +
                          (($signed({1'b0, cfg_in_w}) + 32'sd1) <<< 1));
                endcase
                if (cfg_stride == 2'd2)
                    row_wrap_delta_q <=
                        ($signed({1'b0, cfg_in_w}) <<< 1) -
                        ($signed({1'b0, cfg_out_w - 1'b1}) <<< 1);
                else
                    row_wrap_delta_q <=
                        $signed({1'b0, cfg_in_w}) -
                        $signed({1'b0, cfg_out_w - 1'b1});
                plan_channel_base_q <= '0;
                plan_tile_q <= '0;
                plan_pattern_q <= PATTERN_OFF0;
                plan_tap_q <= '0;
                plan_tap_kh_q <= '0;
                plan_tap_kw_q <= '0;
                all_requests_accepted_q <= 1'b0;
                plan_pipe_valid_q <= 1'b0;
                accepted_requests <= '0;
                retired_responses <= '0;
                physical_reads <= '0;
                dual_read_cycles <= '0;
                same_parity_conflicts <= '0;
                queue_full_stalls <= '0;
            end

            if (req_valid && cfg_active_q && !fault_q &&
                plan_pipe_valid_q && (q_count_q == QUEUE_DEPTH))
                queue_full_stalls <= queue_full_stalls + 64'd1;

            if (plan_commit) begin
                q_valid[q_wr_ptr_q] <= 1'b1;
                q_position[q_wr_ptr_q] <= plan_pipe_position_q;
                q_group[q_wr_ptr_q] <= plan_pipe_group_q;
                q_depthwise[q_wr_ptr_q] <= plan_pipe_depthwise_q;
                q_pattern[q_wr_ptr_q] <= desc_pattern;
                q_shared_mask[q_wr_ptr_q] <= desc_shared_mask;
                q_dw_mask0[q_wr_ptr_q] <= desc_dw_mask0;
                q_dw_mask1[q_wr_ptr_q] <= desc_dw_mask1;
                q_need0[q_wr_ptr_q] <= desc_need0;
                q_need1[q_wr_ptr_q] <= desc_need1;
                q_issued0[q_wr_ptr_q] <= !desc_need0;
                q_issued1[q_wr_ptr_q] <= !desc_need1;
                q_got0[q_wr_ptr_q] <= !desc_need0;
                q_got1[q_wr_ptr_q] <= !desc_need1;
                q_addr0[q_wr_ptr_q] <= desc_addr0;
                q_addr1[q_wr_ptr_q] <= desc_addr1;
                q_wr_ptr_q <= q_wr_ptr_q + 1'b1;
                plan_pipe_valid_q <= 1'b0;
            end

            if (req_fire) begin
                plan_pipe_valid_q <= 1'b1;
                plan_pipe_position_q <= req_position;
                plan_pipe_group_q <= req_group;
                plan_pipe_linear_q <= linear_mode_q;
                plan_pipe_depthwise_q <= depthwise_q;
                plan_pipe_split16_q <= !linear_mode_q &&
                    !depthwise_q && (kernel_size_q == 2'd3) &&
                    (in_channels_q == 16);
                if (exact_linear_mode) begin
                    plan_pipe_pattern_q <= req_linear_pattern;
                    plan_pipe_channel_base_q <= req_linear_channel_base;
                    plan_pipe_tile_q <= req_linear_tile;
                end else begin
                    plan_pipe_pattern_q <= plan_pattern_q;
                    plan_pipe_channel_base_q <= plan_channel_base_q;
                    plan_pipe_tile_q <= plan_tile_q;
                end
                plan_pipe_tap0_h_q <= tap0_h;
                plan_pipe_tap0_w_q <= tap0_w;
                plan_pipe_tap1_h_q <= tap1_h;
                plan_pipe_tap1_w_q <= tap1_w;
                plan_pipe_tap0_record_q <= tap0_record;
                plan_pipe_tap1_record_q <= tap1_record;
                plan_pipe_tap0_kernel_valid_q <= tap0_kernel_valid;
                plan_pipe_tap1_kernel_valid_q <= tap1_kernel_valid;
                accepted_requests <= accepted_requests + 64'd1;

                if (req_group == GROUP_ADDR_W'(group_count_q - 1'b1)) begin
                    expected_group_q <= '0;
                    plan_channel_base_q <= '0;
                    plan_tile_q <= '0;
                    plan_pattern_q <= PATTERN_OFF0;
                    plan_tap_q <= '0;
                    plan_tap_kh_q <= '0;
                    plan_tap_kw_q <= '0;
                    if (req_position == POS_W'(position_count_q - 1'b1)) begin
                        all_requests_accepted_q <= 1'b1;
                    end else begin
                        expected_position_q <= expected_position_q + 1'b1;
                        if (plan_ow_q == out_w_q - 1'b1) begin
                            plan_ow_q <= '0;
                            plan_oh_q <= plan_oh_q + 16'd1;
                            plan_origin_h_q <= plan_origin_h_q +
                                $signed({15'd0, stride_q});
                            plan_origin_w_q <= -$signed({1'b0, padding_q});
                            plan_origin_record_q <= plan_origin_record_q +
                                                   row_wrap_delta_q;
                        end else begin
                            plan_ow_q <= plan_ow_q + 16'd1;
                            plan_origin_w_q <= plan_origin_w_q +
                                $signed({15'd0, stride_q});
                            plan_origin_record_q <= plan_origin_record_q +
                                $signed({30'd0, stride_q});
                        end
                    end
                end else begin
                    if (exact_linear_mode) begin
                        expected_group_q <= req_group + 1'b1;
                        plan_channel_base_q <=
                            linear_channel_base_from_group(
                                GROUP_ADDR_W'(req_group + 1'b1));
                        plan_tile_q <=
                            linear_tile_from_group(
                                GROUP_ADDR_W'(req_group + 1'b1));
                        plan_pattern_q <=
                            linear_pattern_from_group(
                                GROUP_ADDR_W'(req_group + 1'b1));
                    end else begin
                        expected_group_q <= expected_group_q + 1'b1;
                        if (depthwise_q ||
                            (!linear_mode_q && (kernel_size_q == 2'd3) &&
                             (in_channels_q == 16))) begin
                            plan_tap_q <= plan_tap_q + 6'd2;
                            if (kernel_size_q == 2'd2) begin
                                if (plan_tap_kw_q <= 3'd4)
                                    plan_tap_kw_q <= plan_tap_kw_q + 3'd2;
                                else if (plan_tap_kw_q == 3'd5) begin
                                    plan_tap_kh_q <= plan_tap_kh_q + 3'd1;
                                    plan_tap_kw_q <= 3'd0;
                                end else begin
                                    plan_tap_kh_q <= plan_tap_kh_q + 3'd1;
                                    plan_tap_kw_q <= 3'd1;
                                end
                            end else begin
                                if (plan_tap_kw_q == 3'd0)
                                    plan_tap_kw_q <= 3'd2;
                                else if (plan_tap_kw_q == 3'd1) begin
                                    plan_tap_kh_q <= plan_tap_kh_q + 3'd1;
                                    plan_tap_kw_q <= 3'd0;
                                end else begin
                                    plan_tap_kh_q <= plan_tap_kh_q + 3'd1;
                                    plan_tap_kw_q <= 3'd1;
                                end
                            end
                        end else if (!linear_mode_q &&
                                     ((plan_channel_base_q + 16'd32) >=
                                      in_channels_q)) begin
                            plan_channel_base_q <= '0;
                            plan_tile_q <= '0;
                            plan_pattern_q <= PATTERN_OFF0;
                            if (kernel_size_q == 2'd3) begin
                                plan_tap_q <= plan_tap_q + 6'd1;
                                if (plan_tap_kw_q == 3'd2) begin
                                    plan_tap_kh_q <= plan_tap_kh_q + 3'd1;
                                    plan_tap_kw_q <= 3'd0;
                                end else begin
                                    plan_tap_kw_q <= plan_tap_kw_q + 3'd1;
                                end
                            end
                        end else begin
                            plan_channel_base_q <= plan_channel_base_q + 16'd32;
                            unique case (plan_pattern_q)
                                PATTERN_OFF0: begin
                                    plan_pattern_q <= PATTERN_OFF8;
                                    plan_tile_q <= plan_tile_q + 5'd1;
                                end
                                PATTERN_OFF8: begin
                                    plan_pattern_q <= PATTERN_OFF16;
                                    plan_tile_q <= plan_tile_q + 5'd1;
                                end
                                default: begin
                                    plan_pattern_q <= PATTERN_OFF0;
                                    plan_tile_q <= plan_tile_q + 5'd2;
                                end
                            endcase
                        end
                    end
                end
            end

            if (head_dequeue) begin
                q_valid[q_rd_ptr_q] <= 1'b0;
                q_rd_ptr_q <= q_rd_ptr_q + 1'b1;
            end
            unique case ({plan_commit, head_dequeue})
                2'b10: q_count_q <= q_count_q + 1'b1;
                2'b01: q_count_q <= q_count_q - 1'b1;
                default: q_count_q <= q_count_q;
            endcase

            if (rd0_fifo_push)
                q_issued0[rd0_candidate_slot] <= 1'b1;
            if (rd1_fifo_push)
                q_issued1[rd1_candidate_slot] <= 1'b1;

            unique case ({rd0_fifo_push, rd0_req_fire})
                2'b10: begin
                    if (rd0_fifo_count_q == 0) begin
                        rd0_fifo_addr0_q <= rd0_candidate_addr;
                        rd0_fifo_slot0_q <= rd0_candidate_slot;
                    end else begin
                        rd0_fifo_addr1_q <= rd0_candidate_addr;
                        rd0_fifo_slot1_q <= rd0_candidate_slot;
                    end
                    rd0_fifo_count_q <= rd0_fifo_count_q + 2'd1;
                end
                2'b01: begin
                    if (rd0_fifo_count_q == 2) begin
                        rd0_fifo_addr0_q <= rd0_fifo_addr1_q;
                        rd0_fifo_slot0_q <= rd0_fifo_slot1_q;
                    end
                    rd0_fifo_count_q <= rd0_fifo_count_q - 2'd1;
                end
                2'b11: begin
                    if (rd0_fifo_count_q == 1) begin
                        rd0_fifo_addr0_q <= rd0_candidate_addr;
                        rd0_fifo_slot0_q <= rd0_candidate_slot;
                    end else begin
                        rd0_fifo_addr0_q <= rd0_fifo_addr1_q;
                        rd0_fifo_slot0_q <= rd0_fifo_slot1_q;
                        rd0_fifo_addr1_q <= rd0_candidate_addr;
                        rd0_fifo_slot1_q <= rd0_candidate_slot;
                    end
                end
                default: rd0_fifo_count_q <= rd0_fifo_count_q;
            endcase
            unique case ({rd1_fifo_push, rd1_req_fire})
                2'b10: begin
                    if (rd1_fifo_count_q == 0) begin
                        rd1_fifo_addr0_q <= rd1_candidate_addr;
                        rd1_fifo_slot0_q <= rd1_candidate_slot;
                    end else begin
                        rd1_fifo_addr1_q <= rd1_candidate_addr;
                        rd1_fifo_slot1_q <= rd1_candidate_slot;
                    end
                    rd1_fifo_count_q <= rd1_fifo_count_q + 2'd1;
                end
                2'b01: begin
                    if (rd1_fifo_count_q == 2) begin
                        rd1_fifo_addr0_q <= rd1_fifo_addr1_q;
                        rd1_fifo_slot0_q <= rd1_fifo_slot1_q;
                    end
                    rd1_fifo_count_q <= rd1_fifo_count_q - 2'd1;
                end
                2'b11: begin
                    if (rd1_fifo_count_q == 1) begin
                        rd1_fifo_addr0_q <= rd1_candidate_addr;
                        rd1_fifo_slot0_q <= rd1_candidate_slot;
                    end else begin
                        rd1_fifo_addr0_q <= rd1_fifo_addr1_q;
                        rd1_fifo_slot0_q <= rd1_fifo_slot1_q;
                        rd1_fifo_addr1_q <= rd1_candidate_addr;
                        rd1_fifo_slot1_q <= rd1_candidate_slot;
                    end
                end
                default: rd1_fifo_count_q <= rd1_fifo_count_q;
            endcase

            if (rd0_req_fire) begin
                tag0_mem[tag0_wr_ptr_q] <= rd0_fifo_slot0_q;
                tag0_wr_ptr_q <= tag0_wr_ptr_q + 1'b1;
            end
            if (rd1_req_fire) begin
                tag1_mem[tag1_wr_ptr_q] <= rd1_fifo_slot0_q;
                tag1_wr_ptr_q <= tag1_wr_ptr_q + 1'b1;
            end
            unique case ({rd0_req_fire, rd1_req_fire})
                2'b10, 2'b01:
                    physical_reads <= physical_reads + 64'd1;
                2'b11: begin
                    physical_reads <= physical_reads + 64'd2;
                    dual_read_cycles <= dual_read_cycles + 64'd1;
                end
                default: physical_reads <= physical_reads;
            endcase
            if (rd0_req_fire && rd1_req_valid && !rd1_req_ready) begin
                rd1_starved_q <= 1'b1;
                same_parity_conflicts <= same_parity_conflicts + 64'd1;
            end else if (rd1_req_fire) begin
                rd1_starved_q <= 1'b0;
            end

            if (rd0_rsp_fire) begin
                q_got0[tag0_mem[tag0_rd_ptr_q]] <= 1'b1;
                if (rd0_rsp_addr != q_addr0[tag0_mem[tag0_rd_ptr_q]])
                    fault_q <= 1'b1;
                tag0_rd_ptr_q <= tag0_rd_ptr_q + 1'b1;
            end
            if (rd1_rsp_fire) begin
                q_got1[tag1_mem[tag1_rd_ptr_q]] <= 1'b1;
                if (rd1_rsp_addr != q_addr1[tag1_mem[tag1_rd_ptr_q]])
                    fault_q <= 1'b1;
                tag1_rd_ptr_q <= tag1_rd_ptr_q + 1'b1;
            end
            unique case ({rd0_req_fire, rd0_rsp_fire})
                2'b10: tag0_count_q <= tag0_count_q + 1'b1;
                2'b01: tag0_count_q <= tag0_count_q - 1'b1;
                default: tag0_count_q <= tag0_count_q;
            endcase
            unique case ({rd1_req_fire, rd1_rsp_fire})
                2'b10: tag1_count_q <= tag1_count_q + 1'b1;
                2'b01: tag1_count_q <= tag1_count_q - 1'b1;
                default: tag1_count_q <= tag1_count_q;
            endcase

            if (!out_valid_q || rsp_ready) begin
                if (head_complete) begin
                    out_valid_q <= 1'b1;
                    out_position_q <= q_position[q_rd_ptr_q];
                    out_group_q <= q_group[q_rd_ptr_q];
                    out_shared_spike_q <= head_shared_masked;
                    out_shared_lane_valid_q <= q_shared_mask[q_rd_ptr_q];
                    out_dw_spike_q <= head_dw_spike;
                    out_dw_lane_valid_q <= head_dw_lane_valid;
                    out_depthwise_q <= q_depthwise[q_rd_ptr_q];
                end else begin
                    out_valid_q <= 1'b0;
                end
            end
            if (rsp_fire) begin
                retired_responses <= retired_responses + 64'd1;
                if ((rsp_position == POS_W'(position_count_q - 1'b1)) &&
                    (rsp_group == GROUP_ADDR_W'(group_count_q - 1'b1)))
                    cfg_active_q <= 1'b0;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic rsp_stalled_q;
    logic [POS_W+GROUP_ADDR_W+LANES*3+LANES+
           PE_COUNT*2*3+PE_COUNT*LANES+1:0] rsp_hold_q;
    initial begin
        if ((PE_COUNT != 24) || (LANES != 32) ||
            (TILE_CHANNELS != 24) || (STORE_TILES != 32))
            $fatal(1, "P24 activation provider geometry is frozen");
        if ((QUEUE_DEPTH < 2) ||
            ((QUEUE_DEPTH & (QUEUE_DEPTH - 1)) != 0))
            $fatal(1, "P24 activation provider queue must be power-of-two >=2");
        if ((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24 activation provider exact-event parameter must be 0/1");
    end

    property p_ready_obeys_selected_order;
        @(posedge clk) disable iff (!rst_n || clear)
        req_ready |-> request_order_ok;
    endproperty
    assert property (p_ready_obeys_selected_order)
        else $fatal(1, "P24 activation provider ready violated request order");

    property p_exact_accept_is_forward_and_in_range;
        @(posedge clk) disable iff (!rst_n || clear)
        (req_fire && exact_linear_mode) |->
            ((req_position == expected_position_q) &&
             (req_group >= expected_group_q) &&
             ({1'b0, req_group} < group_count_q));
    endproperty
    assert property (p_exact_accept_is_forward_and_in_range)
        else $fatal(1, "P24 exact-event request was not forward/in-range");

    property p_exact_direct_group_geometry;
        @(posedge clk) disable iff (!rst_n || clear)
        (req_fire && exact_linear_mode) |=>
            (plan_pipe_valid_q &&
             (plan_pipe_position_q == $past(req_position)) &&
             (plan_pipe_group_q == $past(req_group)) &&
             (plan_pipe_channel_base_q ==
                linear_channel_base_from_group($past(req_group))) &&
             (plan_pipe_tile_q ==
                linear_tile_from_group($past(req_group))) &&
             (plan_pipe_pattern_q ==
                linear_pattern_from_group($past(req_group))));
    endproperty
    assert property (p_exact_direct_group_geometry)
        else $fatal(1, "P24 exact-event direct geometry mismatch");

    property p_exact_rejects_cross_position;
        @(posedge clk) disable iff (!rst_n || clear)
        (cfg_active_q && exact_linear_mode &&
         (req_position != expected_position_q)) |-> !req_ready;
    endproperty
    assert property (p_exact_rejects_cross_position)
        else $fatal(1, "P24 exact-event accepted cross-position request");

    property p_exact_rejects_backward_or_oob_group;
        @(posedge clk) disable iff (!rst_n || clear)
        (cfg_active_q && exact_linear_mode &&
         (req_position == expected_position_q) &&
         ((req_group < expected_group_q) ||
          ({1'b0, req_group} >= group_count_q))) |-> !req_ready;
    endproperty
    assert property (p_exact_rejects_backward_or_oob_group)
        else $fatal(1, "P24 exact-event accepted backward/out-of-range group");

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            rsp_stalled_q <= 1'b0;
            rsp_hold_q <= '0;
        end else begin
            if (cfg_valid && cfg_ready) begin
                if ((cfg_position_count == 0) ||
                    (cfg_position_count > MAX_POSITIONS) ||
                    (cfg_group_count == 0) ||
                    (cfg_group_count > MAX_GROUPS) ||
                    (cfg_in_channels == 0) ||
                    (cfg_in_channels > MAX_CHANNELS) ||
                    (cfg_position_count != cfg_out_h * cfg_out_w))
                    $fatal(1, "P24 activation provider invalid dimensions");
                if (cfg_linear_mode &&
                    (cfg_group_count !=
                     ((cfg_in_channels + LANES - 1) / LANES)))
                    $fatal(1, "P24 activation provider linear group mismatch");
                if (!cfg_linear_mode && !cfg_depthwise &&
                    ((cfg_in_channels < 16) ||
                     (cfg_in_channels != (16'd1 << cfg_in_channel_shift)) ||
                     ((cfg_kernel_size != 2'd1) &&
                      (cfg_kernel_size != 2'd3))))
                    $fatal(1, "P24 activation provider dense descriptor invalid");
                if (cfg_depthwise &&
                    !(((cfg_kernel_size == 2'd3) &&
                       (cfg_group_count == 5)) ||
                      ((cfg_kernel_size == 2'd2) &&
                       (cfg_group_count == 25))))
                    $fatal(1, "P24 activation provider DW descriptor invalid");
                if (cfg_depthwise &&
                    ((cfg_output_channel_base % TILE_CHANNELS) != 0))
                    $fatal(1, "P24 activation provider DW base not P24 aligned");
                if (!contiguous_low_mask(cfg_pe_mask))
                    $fatal(1, "P24 activation provider PE mask not contiguous-low");
            end
            if (req_valid && cfg_active_q && !fault_q &&
                !request_order_ok)
                $fatal(1, "P24 activation provider unordered request");
            if (rd0_rsp_valid && (tag0_count_q == 0))
                $fatal(1, "P24 activation provider unexpected rd0 response");
            if (rd1_rsp_valid && (tag1_count_q == 0))
                $fatal(1, "P24 activation provider unexpected rd1 response");
            if (rsp_stalled_q &&
                ({rsp_valid, rsp_position, rsp_group, shared_spike,
                  shared_lane_valid, dw_spike, dw_lane_valid,
                  rsp_depthwise} != rsp_hold_q))
                $fatal(1, "P24 activation provider response changed while stalled");
            rsp_stalled_q <= rsp_valid && !rsp_ready;
            if (rsp_valid && !rsp_ready)
                rsp_hold_q <= {rsp_valid, rsp_position, rsp_group,
                    shared_spike, shared_lane_valid, dw_spike,
                    dw_lane_valid, rsp_depthwise};
        end
    end
    // synthesis translate_on
`endif
endmodule

`timescale 1ns/1ps
// Exact K3 depthwise raster reuse. Each P24 input record is fetched once per
// output tile. Two short line buffers and six horizontal delays assemble all
// nine taps. Only the store-fetch queue advances ahead of a stalled consumer;
// the line buffers and output window advance atomically.
module v8_tf_dw9_window_provider #(
    parameter integer POS_W=8,
    parameter integer GROUP_W=6,
    parameter integer ADDR_W=13,
    parameter integer QUEUE_DEPTH=16
)(
    input logic clk, rst_n, clear,
    input logic cfg_valid,
    output logic cfg_ready,
    input logic [8:0] cfg_position_count,
    input logic [15:0] cfg_in_h,cfg_in_w,cfg_out_h,cfg_out_w,
    input logic [15:0] cfg_in_channels,
    input logic [GROUP_W:0] cfg_group_count,
    input logic [9:0] cfg_output_channel_base,
    input logic [23:0] cfg_pe_mask,
    output logic busy,fault,
    input logic req_valid,
    output logic req_ready,
    input logic [POS_W-1:0] req_position,
    input logic [GROUP_W-1:0] req_group,
    output logic rsp_valid,
    input logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_W-1:0] rsp_group,
    output logic [24*9*3-1:0] rsp_dw_spike,
    output logic [24*32-1:0] rsp_dw_lane_valid,
    output logic rd_req_valid,
    input logic rd_req_ready,
    output logic [ADDR_W-1:0] rd_req_addr,
    input logic rd_rsp_valid,
    output logic rd_rsp_ready,
    input logic [ADDR_W-1:0] rd_rsp_addr,
    input logic [71:0] rd_rsp_data,
    output logic [63:0] accepted_requests,retired_responses,physical_reads,
    output logic [63:0] queue_full_stalls
);
    localparam integer PW=$clog2(QUEUE_DEPTH);
    localparam integer CW=$clog2(QUEUE_DEPTH+1);
    logic active_q,go_q,fault_q,fetch_done_q;
    (* keep="true",max_fanout=16 *) logic busy_q;
    logic [3:0] width_q;
    logic [8:0] positions_q,requested_q,produced_q,retired_q;
    // Keep wide position arithmetic off the request/ready path. These tokens
    // track the same accepted requests and retired responses without latency.
    logic [3:0] request_pending_q;
    logic request_remaining_q;
    logic [4:0] tile_q;
    logic [23:0] mask_q;
    logic [4:0] fetch_row_q,fetch_col_q;
    logic [POS_W-1:0] fetch_pixel_q;
    logic [PW-1:0] wr_q,head_q,tag_wr_q,tag_rd_q;
    logic [CW-1:0] count_q,tag_count_q;
    // Decode output eligibility at enqueue, off the response-control path.
    // This bit is read only when its queue entry is occupied.
    logic emit_mem[0:QUEUE_DEPTH-1];
    logic [4:0] col_mem[0:QUEUE_DEPTH-1];
    logic [ADDR_W-1:0] addr_mem[0:QUEUE_DEPTH-1];
    logic [QUEUE_DEPTH-1:0] got_q,zero_q;
    (* ram_style="distributed" *) logic [71:0] data_mem[0:QUEUE_DEPTH-1];
    logic [PW-1:0] tag_mem[0:QUEUE_DEPTH-1];
    (* ram_style="distributed" *) logic [71:0] line1[0:15],line2[0:15];
    logic [71:0] top0_q,top1_q,mid0_q,mid1_q,bot0_q,bot1_q;
    wire [71:0] sample_data=zero_q[head_q] ? 72'd0 : data_mem[head_q];
    wire [71:0] middle_data=line1[col_mem[head_q][3:0]];
    wire [71:0] top_data=line2[col_mem[head_q][3:0]];
    wire padded=(fetch_row_q==0)||(fetch_col_q==0)||
        (fetch_row_q=={1'b0,width_q}+1)||(fetch_col_q=={1'b0,width_q}+1);
    wire emit_head=emit_mem[head_q];
    wire push=go_q&&!fault_q&&!fetch_done_q&&(count_q<QUEUE_DEPTH)&&
        (padded||rd_req_ready);
    wire pop=(count_q!=0)&&got_q[head_q]&&!fault_q&&
        (!emit_head||((!rsp_valid||rsp_ready)&&(produced_q<requested_q)));
    wire read_fire=rd_req_valid&&rd_req_ready;
    wire read_return=rd_rsp_valid&&rd_rsp_ready;
    wire req_fire=req_valid&&req_ready;
    wire rsp_fire=rsp_valid&&rsp_ready;
    logic cfg_base_div24_ok;
    logic [4:0] cfg_base_div24_tile;
    always_comb begin
        cfg_base_div24_ok = 1'b0;
        cfg_base_div24_tile = 5'd0;
        unique case (cfg_output_channel_base)
            10'd0:   begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd0;  end
            10'd24:  begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd1;  end
            10'd48:  begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd2;  end
            10'd72:  begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd3;  end
            10'd96:  begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd4;  end
            10'd120: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd5;  end
            10'd144: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd6;  end
            10'd168: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd7;  end
            10'd192: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd8;  end
            10'd216: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd9;  end
            10'd240: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd10; end
            10'd264: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd11; end
            10'd288: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd12; end
            10'd312: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd13; end
            10'd336: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd14; end
            10'd360: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd15; end
            10'd384: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd16; end
            10'd408: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd17; end
            10'd432: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd18; end
            10'd456: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd19; end
            10'd480: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd20; end
            10'd504: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd21; end
            10'd528: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd22; end
            10'd552: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd23; end
            10'd576: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd24; end
            10'd600: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd25; end
            10'd624: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd26; end
            10'd648: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd27; end
            10'd672: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd28; end
            10'd696: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd29; end
            10'd720: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd30; end
            10'd744: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd31; end
            10'd768: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd0;  end
            10'd792: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd1;  end
            10'd816: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd2;  end
            10'd840: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd3;  end
            10'd864: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd4;  end
            10'd888: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd5;  end
            10'd912: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd6;  end
            10'd936: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd7;  end
            10'd960: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd8;  end
            10'd984: begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd9;  end
            10'd1008:begin cfg_base_div24_ok = 1'b1; cfg_base_div24_tile = 5'd10; end
            default: begin cfg_base_div24_ok = 1'b0; cfg_base_div24_tile = 5'd0;  end
        endcase
    end
    wire cfg_ok=((cfg_in_w==14)||(cfg_in_w==7))&&
        (cfg_in_h==cfg_in_w)&&(cfg_out_h==cfg_in_h)&&(cfg_out_w==cfg_in_w)&&
        (cfg_position_count==((cfg_in_w==14)?196:49))&&
        ((cfg_in_channels==256)||(cfg_in_channels==384))&&
        (cfg_group_count==1)&&(cfg_output_channel_base<cfg_in_channels)&&
        cfg_base_div24_ok&&(cfg_pe_mask!=0);
    assign busy=busy_q;
    assign fault=fault_q;
    assign cfg_ready=rst_n&&!clear&&!active_q&&!busy_q&&(count_q==0)&&(tag_count_q==0)&&!rsp_valid&&!fault_q;
    assign req_ready=active_q&&!fault_q&&!clear&&request_remaining_q&&
        (request_pending_q<4'd8);
    assign rd_req_valid=go_q&&!clear&&!fault_q&&!fetch_done_q&&
        (count_q<QUEUE_DEPTH)&&!padded;
    (* keep = "true", max_fanout = 8 *) logic response_credit_q;
    wire runtime_fault=(req_fire&&(({1'b0,req_position}!=requested_q)||(req_group!=0)))||
        (read_return&&(rd_rsp_addr!=addr_mem[tag_mem[tag_rd_q]]));
    assign rd_req_addr=(ADDR_W'(fetch_pixel_q)<<5)|ADDR_W'(tile_q);
    assign rd_rsp_ready=!clear&&response_credit_q;
    assign rsp_group='0;
    always_ff @(posedge clk) begin
        if(!rst_n||clear) begin
            active_q<=0;go_q<=0;fault_q<=0;busy_q<=0;fetch_done_q<=0;response_credit_q<=0;
            width_q<=0;positions_q<=0;requested_q<=0;produced_q<=0;retired_q<=0;
            request_pending_q<=0;request_remaining_q<=0;
            tile_q<=0;mask_q<=0;fetch_row_q<=0;fetch_col_q<=0;fetch_pixel_q<=0;
            wr_q<=0;head_q<=0;tag_wr_q<=0;tag_rd_q<=0;count_q<=0;tag_count_q<=0;
            got_q<=0;zero_q<=0;rsp_valid<=0;rsp_position<=0;
            rsp_dw_spike<=0;rsp_dw_lane_valid<=0;
            top0_q<=0;top1_q<=0;mid0_q<=0;mid1_q<=0;bot0_q<=0;bot1_q<=0;
            accepted_requests<=0;retired_responses<=0;physical_reads<=0;queue_full_stalls<=0;
        end else begin
            busy_q<=active_q||(count_q!=0)||(tag_count_q!=0)||rsp_valid;
            if(cfg_valid&&cfg_ready) begin
                fault_q<=!cfg_ok;active_q<=cfg_ok;busy_q<=cfg_ok;go_q<=0;fetch_done_q<=0;
                width_q<=cfg_in_w[3:0];positions_q<=cfg_position_count;
                requested_q<=0;produced_q<=0;retired_q<=0;
                request_pending_q<=0;request_remaining_q<=cfg_ok;
                tile_q<=cfg_base_div24_tile;mask_q<=cfg_pe_mask;
                fetch_row_q<=0;fetch_col_q<=0;fetch_pixel_q<=0;
                wr_q<=0;head_q<=0;tag_wr_q<=0;tag_rd_q<=0;count_q<=0;tag_count_q<=0;response_credit_q<=0;
                got_q<=0;zero_q<=0;rsp_valid<=0;
                top0_q<=0;top1_q<=0;mid0_q<=0;mid1_q<=0;bot0_q<=0;bot1_q<=0;
                accepted_requests<=0;retired_responses<=0;queue_full_stalls<=0;
                // Shell snapshots the cumulative read counter at each config.
            end else begin
                if(req_fire) begin
                    if(({1'b0,req_position}!=requested_q)||(req_group!=0)) fault_q<=1;
                    go_q<=1;requested_q<=requested_q+1;
                    if(requested_q==positions_q-1'b1) request_remaining_q<=0;
                    accepted_requests<=accepted_requests+1;
                end
                if(rsp_fire) begin
                    rsp_valid<=0;retired_q<=retired_q+1;
                    if(retired_q==positions_q-1) active_q<=0;
                    retired_responses<=retired_responses+1;
                end
                case({req_fire,rsp_fire})
                    2'b10:request_pending_q<=request_pending_q+1'b1;
                    2'b01:request_pending_q<=request_pending_q-1'b1;
                    default:;
                endcase
                case({push,pop})
                    2'b10:count_q<=count_q+1;
                    2'b01:count_q<=count_q-1;
                    default:;
                endcase
                case({read_fire,read_return})
                    2'b10:tag_count_q<=tag_count_q+1;
                    2'b01:tag_count_q<=tag_count_q-1;
                    default:;
                endcase
                if(fault_q||runtime_fault) response_credit_q<=0;
                else case({read_fire,read_return})
                    2'b10:response_credit_q<=1'b1;
                    2'b01:response_credit_q<=(tag_count_q>1);
                    default:response_credit_q<=(tag_count_q!=0);
                endcase
                if(go_q&&!fetch_done_q&&(count_q==QUEUE_DEPTH))
                    queue_full_stalls<=queue_full_stalls+1;
                if(push) begin
                    emit_mem[wr_q]<=(fetch_row_q>=2)&&(fetch_col_q>=2);
                    col_mem[wr_q]<=fetch_col_q;
                    addr_mem[wr_q]<=rd_req_addr;got_q[wr_q]<=padded;zero_q[wr_q]<=padded;
                    wr_q<=wr_q+1;
                    if(fetch_col_q=={1'b0,width_q}+1) begin
                        fetch_col_q<=0;
                        if(fetch_row_q=={1'b0,width_q}+1) fetch_done_q<=1;
                        else fetch_row_q<=fetch_row_q+1;
                    end else fetch_col_q<=fetch_col_q+1;
                    if(!padded) fetch_pixel_q<=fetch_pixel_q+1;
                end
                if(read_fire) begin
                    tag_mem[tag_wr_q]<=wr_q;tag_wr_q<=tag_wr_q+1;
                    physical_reads<=physical_reads+1;
                end
                if(read_return) begin
                    if(rd_rsp_addr!=addr_mem[tag_mem[tag_rd_q]]) fault_q<=1;
                    data_mem[tag_mem[tag_rd_q]]<=rd_rsp_data;
                    got_q[tag_mem[tag_rd_q]]<=1;tag_rd_q<=tag_rd_q+1;
                end
                if(pop) begin
                    head_q<=head_q+1;
                    line1[col_mem[head_q][3:0]]<=sample_data;
                    line2[col_mem[head_q][3:0]]<=middle_data;
                    top0_q<=top1_q;top1_q<=top_data;
                    mid0_q<=mid1_q;mid1_q<=middle_data;
                    bot0_q<=bot1_q;bot1_q<=sample_data;
                    if(emit_head) begin
                        rsp_valid<=1;rsp_position<=POS_W'(produced_q);produced_q<=produced_q+1;
                        for(integer p=0;p<24;p=p+1) begin
                            rsp_dw_spike[p*27+:27]<=mask_q[p] ?
                                {sample_data[p*3+:3],bot1_q[p*3+:3],bot0_q[p*3+:3],
                                 middle_data[p*3+:3],mid1_q[p*3+:3],mid0_q[p*3+:3],
                                 top_data[p*3+:3],top1_q[p*3+:3],top0_q[p*3+:3]} : 27'd0;
                            rsp_dw_lane_valid[p*32+:32]<=mask_q[p]?32'h1ff:32'd0;
                        end
                    end
                end
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if((QUEUE_DEPTH<4)||((1<<PW)!=QUEUE_DEPTH)) $fatal(1,"DW9 queue geometry");
    end
    logic held_q;
    logic [POS_W+648+768-1:0] held_data_q;
    always_ff @(posedge clk) begin
        if(!rst_n||clear) held_q<=0;
        else begin
            if(held_q&&(!rsp_valid||({rsp_position,rsp_dw_spike,rsp_dw_lane_valid}!==held_data_q)))
                $fatal(1,"DW9 stalled response changed");
            held_q<=rsp_valid&&!rsp_ready;
            held_data_q<={rsp_position,rsp_dw_spike,rsp_dw_lane_valid};
            if(response_credit_q !== (!fault_q && (tag_count_q != 0)))
                $fatal(1,"DW9_RESPONSE_CREDIT_MISMATCH");
            if((cfg_base_div24_ok !== ((cfg_output_channel_base % 24) == 0)) ||
               (cfg_base_div24_ok && (cfg_base_div24_tile !== 5'(cfg_output_channel_base / 24))))
                $fatal(1,"DW9_DIV24_DECODE_MISMATCH");
            if(request_pending_q>8 || 9'(request_pending_q)!=(requested_q-retired_q))
                $fatal(1,"DW9_REQUEST_CREDIT_MISMATCH");
            if(active_q && request_remaining_q !== (requested_q<positions_q))
                $fatal(1,"DW9_REQUEST_LIMIT_MISMATCH");
            if(count_q>QUEUE_DEPTH||tag_count_q>QUEUE_DEPTH) $fatal(1,"DW9 queue overflow");
            if(push&&read_return&&(wr_q==tag_mem[tag_rd_q])) $fatal(1,"DW9 protected slot overwritten");
            if(pop&&emit_head&&produced_q>=positions_q) $fatal(1,"DW9 extra output");
        end
    end
    // synthesis translate_on
`endif
endmodule
