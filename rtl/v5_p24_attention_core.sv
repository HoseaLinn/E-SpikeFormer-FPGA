`timescale 1ns/1ps

// One fixed context bank/slice.  Explicit instances are required here: a
// three-dimensional array with dynamic bank and slice indices is interpreted
// by Vivado as a 221184-bit register file instead of 24 independent BRAMs.
module v5_p24_attention_context_sdp_bank #(
    parameter integer DATA_W = 48,
    parameter integer DEPTH = 192,
    parameter integer ADDR_W = 8
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [DATA_W-1:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [DATA_W-1:0] rd_data
);
    (* ram_style = "block" *) logic [DATA_W-1:0] mem [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        if (rd_en)
            rd_data <= mem[rd_addr];
    end
endmodule

// One transient context-tile bank.  The logical geometry is only 6x48, so a
// BRAM implementation would waste almost all of a RAMB36.  An asynchronous
// LUTRAM read followed by an enabled output register preserves the exact
// one-cycle read contract of the full-context bank without consuming BRAM.
module v5_p24_attention_context_tile_sdp_bank #(
    parameter integer DATA_W = 48,
    parameter integer DEPTH = 6,
    parameter integer ADDR_W = 3
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [DATA_W-1:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [DATA_W-1:0] rd_data
);
    (* ram_style = "distributed" *) logic [DATA_W-1:0] mem [0:DEPTH-1];
    logic [DATA_W-1:0] rd_data_async;

    assign rd_data_async = mem[rd_addr];

    always_ff @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        if (rd_en)
            rd_data <= rd_data_async;
    end
endmodule

// Standalone resident A=4 attention core for the frozen Stage3/Stage4 shapes.
//
// KTV schedule:
//   one aligned four-channel K group + one V group are requested together;
//   four reducers issue every accepted response pair; seven token groups are
//   accumulated by tag/slot without a per-context reducer drain.
//
// Context storage:
//   global V channel modulo four selects a bank.  Six independent dk slices
//   hold four 12-bit values each.  QCTX therefore reads four complete context
//   rows (up to dk=24) in one cycle without a wide replicated context RAM.
//
// QCTX schedule/output:
//   four output channels issue per cycle.  Six issues assemble P24 and two
//   issues assemble the Stage3 P8 tail.  Configurable reserved/ready slots hide
//   reducer latency and preserve tile-major/position-inner output order under
//   arbitrary downstream backpressure.  This module has no AXI or DDR port.
module v5_p24_attention_core #(
    parameter integer A = 4,
    // Four result reservations cover the eight-clock reducer for A4 and A8.
    // The two-entry operand/context response FIFO remains independent.
    parameter integer QCTX_SLOTS = 8,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer HEADS = 8,
    parameter integer POSITIONS = 196,
    parameter integer MAX_DK = 24,
    parameter integer MAX_DV = 96,
    parameter integer MAX_GLOBAL_V = 768,
    parameter integer TOKEN_GROUPS = 7,
    parameter integer CONTEXT_W = 12,
    parameter integer QCTX_W = 19,
    parameter integer SUM_W = 20,
    parameter integer TAG_W = 40,
    parameter integer POS_W = 8,
    parameter integer CHANNEL_W = 10,
    // Dense ablation: 0 forces all seven KTV token groups.  Production: 1
    // consumes exact K/V support certificates and requests only groups whose
    // product support can be nonzero.
    parameter integer ENABLE_JOINT_SUPPORT_SKIP = 1,
    // Fine-grained streaming ablation.  The baseline spends a dedicated
    // cycle registering the exact K/V support certificate before issuing a
    // context's first BRAM request.  When enabled, only that first request
    // consumes the sanitized asynchronous certificate; the same certificate
    // is captured on the request edge, so all following groups retain the
    // registered timing boundary and exact issue set.
    parameter integer ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 0,
    // Timing-only request boundary.  Zero retains the original direct cursor
    // to operand-store request path.  One registers the complete K/V request
    // and tag before either external valid is asserted.  The independently
    // addressed support-certificate query remains on the producer side, so
    // the registered request may retire and refill on one edge without
    // changing the accepted request sequence.
    parameter integer ENABLE_KTV_REQUEST_PIPELINE = 0,
    // Elastic boundary ablation.  A ready QCTX output slot may be copied to
    // the held output register and reserved for the next batch on the same
    // edge.  Nonblocking assignments preserve the retiring payload while the
    // slot metadata/accumulators are reinitialized for the new batch.
    parameter integer ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 0,
    // Full-context ablation: 0 retains all 768x24 context scalars in 24 BRAM
    // banks.  Production: 1 retains only the live 24-output tile in shallow
    // distributed RAM, consumes it with QCTX, and then reuses the same banks.
    parameter integer ENABLE_CONTEXT_TILE_FUSION = 1
)(
    output wire att_share_valid,
    output wire [863:0] att_share_a,
    output wire [95:0] att_share_b,
    input wire [895:0] att_share_p,
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    output logic clear_ready,

    input  logic start_valid,
    output logic start_ready,
    input  logic [4:0] cfg_dk,
    input  logic [6:0] cfg_dv,
    input  logic [5:0] cfg_scale_num,
    input  logic operand_q_valid,
    input  logic operand_k_valid,
    input  logic operand_v_valid,
    input  logic operand_fault,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [3:0] state,

    output logic q_req_valid,
    output logic q_read_window,
    input  logic q_req_ready,
    output logic [2:0] q_req_head,
    output logic [POS_W-1:0] q_req_position,
    output logic [4:0] q_req_dk,
    input  logic q_rsp_valid,
    output logic q_rsp_ready,
    input  logic [PE_COUNT*3-1:0] q_rsp_data,
    input  logic [PE_COUNT-1:0] q_rsp_lane_valid,

    output logic k_req_valid,
    input  logic k_req_ready,
    output logic [8:0] k_req_channel_base,
    output logic [2:0] k_req_group,
    input  logic k_rsp_valid,
    output logic k_rsp_ready,
    input  logic [A*LANES*3-1:0] k_rsp_data,

    output logic v_req_valid,
    input  logic v_req_ready,
    output logic [CHANNEL_W-1:0] v_req_channel,
    output logic [2:0] v_req_group,
    input  logic v_rsp_valid,
    output logic v_rsp_ready,
    input  logic [LANES*3-1:0] v_rsp_data,
    output logic [8:0] k_support_channel_base,
    output logic [CHANNEL_W-1:0] v_support_channel,
    input  logic [TOKEN_GROUPS-1:0] k_group_support,
    input  logic [TOKEN_GROUPS-1:0] v_group_support,

    output logic out_valid,
    input  logic out_ready,
    output logic [POS_W-1:0] out_position,
    output logic [CHANNEL_W-1:0] out_output_base,
    output logic [PE_COUNT-1:0] out_pe_mask,
    output logic [PE_COUNT*QCTX_W-1:0] out_qctx,
    output logic [PE_COUNT*QCTX_W-1:0] out_scaled,
    output logic [PE_COUNT*3-1:0] out_spike,

    // One pulse writes/checks four adjacent dk values for one global V row.
    output logic context_valid,
    output logic [CHANNEL_W-1:0] context_global_v,
    output logic [4:0] context_dk_base,
    output logic [A*CONTEXT_W-1:0] context_data,

    output logic [63:0] run_cycles,
    output logic [63:0] ktv_cycles,
    output logic [63:0] qctx_cycles,
    output logic [63:0] ktv_issues,
    output logic [63:0] ktv_dense_equivalent_issues,
    output logic [63:0] ktv_skipped_groups,
    output logic [63:0] ktv_zero_support_contexts,
    output logic [63:0] ktv_support_prep_cycles,
    output logic [63:0] qctx_issues,
    output logic [63:0] reducer_lane_issues,
    output logic [63:0] context_slices_written,
    output logic [63:0] output_batches,
    output logic [63:0] output_scalars,
    output logic [31:0] ktv_max_ii1_streak,
    output logic [31:0] qctx_max_ii1_streak,
    output logic [63:0] slot_wait_cycles,
    output logic [63:0] qctx_issue_bubbles,
    output logic [63:0] legacy_ddr_requests
);
    localparam integer LOG_A = $clog2(A);
    localparam integer QCTX_SLOT_W = $clog2(QCTX_SLOTS);
    localparam integer DK_SLICES = MAX_DK / A;
    localparam integer CONTEXT_BANK_DEPTH = MAX_GLOBAL_V / A;
    localparam integer CONTEXT_TILE_GROUPS = PE_COUNT / A;
    localparam logic [1:0] SLOT_FREE = 2'd0;
    localparam logic [1:0] SLOT_RESERVED = 2'd1;
    localparam logic [1:0] SLOT_READY = 2'd2;

    typedef enum logic [3:0] {
        S_IDLE       = 4'd0,
        S_KTV        = 4'd1,
        S_KTV_DRAIN  = 4'd2,
        S_QCTX_INIT  = 4'd3,
        S_QCTX       = 4'd4,
        S_QCTX_DRAIN = 4'd5,
        S_DONE       = 4'd6,
        S_FAULT      = 4'd15
    } attention_state_t;

    localparam int B_ATTN_IDLE       = 0;
    localparam int B_ATTN_KTV        = 1;
    localparam int B_ATTN_KTV_DRAIN  = 2;
    localparam int B_ATTN_QCTX_INIT  = 3;
    localparam int B_ATTN_QCTX       = 4;
    localparam int B_ATTN_QCTX_DRAIN = 5;
    localparam int B_ATTN_DONE       = 6;
    localparam int B_ATTN_FAULT      = 7;
    localparam logic [7:0] OH_ATTN_IDLE = 8'b0000_0001;

    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [7:0] state_oh_q;
    logic [7:0] state_oh_d;
    attention_state_t state_q;
    (* shreg_extract = "no", max_fanout = 16 *) logic fault_q;
    logic [A-1:0] reduction_range_fault_q;
    wire local_fault_effective = fault_q || (|reduction_range_fault_q);
    logic clear_fire;
    logic start_fire;
    logic legal_cfg;
    logic reduce_rst_n;

    logic [4:0] dk_q;
    logic [6:0] dv_q;
    logic [5:0] scale_num_q;
    logic [CHANNEL_W-1:0] channels_q;
    logic [2:0] dk_slices_q;
    logic [12:0] expected_context_slices_q;

    // KTV request cursor and independent request completion bits.
    logic [2:0] ktv_head_q;
    logic [6:0] ktv_dv_local_q;
    logic [CHANNEL_W-1:0] ktv_global_v_q;
    logic [8:0] ktv_k_head_base_q;
    logic [4:0] ktv_dk_base_q;
    (* extract_enable = "no" *) logic [2:0] ktv_group_q;
    logic ktv_slot_q;
    logic ktv_k_sent_q;
    logic ktv_v_sent_q;
    logic ktv_all_requests_q;
    logic k_req_fire;
    logic v_req_fire;
    logic ktv_request_pair_complete;
    logic ktv_response_pair_fire;
    logic ktv_tag_credit;
    logic ktv_tag_wr_ptr_q;
    logic ktv_tag_rd_ptr_q;
    logic [1:0] ktv_tag_count_q;
    logic ktv_tag_slot_mem [0:1];
    logic [2:0] ktv_tag_group_mem [0:1];
    logic ktv_tag_first_mem [0:1];
    logic ktv_tag_last_mem [0:1];
    logic [CHANNEL_W-1:0] ktv_tag_global_v_mem [0:1];
    logic [4:0] ktv_tag_dk_base_mem [0:1];
    logic ktv_rsp_slot_q;
    logic [2:0] ktv_rsp_group_q;
    logic ktv_rsp_first_q;
    logic ktv_rsp_last_q;
    logic [CHANNEL_W-1:0] ktv_rsp_global_v_q;
    logic [4:0] ktv_rsp_dk_base_q;
    logic [2:0] ktv_rsp_tile_group;
    logic ktv_rsp_tile_context_last;
    logic [CONTEXT_W-1:0] ktv_acc_q [0:1][0:A-1];
    logic [TOKEN_GROUPS-1:0] ktv_raw_support_mask;
    logic [TOKEN_GROUPS-1:0] ktv_sanitized_raw_support_mask;
    logic [TOKEN_GROUPS-1:0] ktv_effective_support_mask;
    logic [TOKEN_GROUPS-1:0] ktv_support_mask_q;
    logic ktv_support_mask_valid_q;
    logic ktv_support_raw_empty_q;
    logic [2:0] ktv_issue_group;
    logic ktv_issue_first;
    logic ktv_issue_last;
    logic ktv_issue_context_last_in_tile;
    logic ktv_issue_run_last;

    // Optional registered K/V request boundary.  All fields needed both by
    // the operand-store request and by the response tag are captured together.
    // k/v_sent continue to track the two independently backpressured halves.
    logic ktv_req_stage_valid_q;
    logic [8:0] ktv_req_k_channel_base_q;
    logic [CHANNEL_W-1:0] ktv_req_v_channel_q;
    logic [2:0] ktv_req_group_q;
    logic ktv_req_slot_q;
    logic ktv_req_first_q;
    logic ktv_req_last_q;
    logic ktv_req_context_last_q;
    logic [CHANNEL_W-1:0] ktv_req_global_v_q;
    logic [4:0] ktv_req_dk_base_q;
    logic [3:0] ktv_req_support_count_q;
    logic ktv_req_support_raw_empty_q;
    logic ktv_req_stage_ready;
    logic ktv_req_stage_load;
    logic ktv_req_candidate_valid;
    logic ktv_cursor_advance;

    // Normalized metadata for the request pair that actually retired.  In the
    // direct ablation these are the live cursor fields; in the pipelined path
    // they are exclusively registered fields.
    logic ktv_commit_slot;
    logic [2:0] ktv_commit_group;
    logic ktv_commit_first;
    logic ktv_commit_last;
    logic ktv_commit_context_last;
    logic [CHANNEL_W-1:0] ktv_commit_global_v;
    logic [4:0] ktv_commit_dk_base;
    logic [3:0] ktv_commit_support_count;
    logic ktv_commit_support_raw_empty;

    // Four V banks x six independent dk-slice memories.  One word contains
    // four adjacent dk context values for one global V channel.
    logic [A*CONTEXT_W-1:0]
        context_rd_q [0:A-1][0:DK_SLICES-1];
    logic context_bank_wr_en [0:A-1][0:DK_SLICES-1];

    // QCTX request/response metadata and batch issue cursor.
    (* extract_enable = "no" *) logic [CHANNEL_W-1:0] qctx_tile_base_q;
    logic [POS_W-1:0] qctx_position_q;
    logic [2:0] qctx_subissue_q;
    logic [QCTX_SLOT_W-1:0] qctx_issue_slot_q;
    logic qctx_all_requests_q;
    logic q_req_fire;
    logic qctx_response_pair_fire;
    logic qctx_context_credit;
    // This one-cycle token selects writes into two 1152-bit context rows.
    // Bound its physical fanout so implementation may replicate the control
    // locally instead of routing one source across the complete queue.
    (* max_fanout = 64 *) logic qctx_capture_pending_q;
    (* max_fanout = 64 *) logic [1:0] qctx_fifo_count_q;
    logic [QCTX_SLOT_W-1:0] qctx_pending_slot_q;
    logic [2:0] qctx_pending_subissue_q;
    logic qctx_pending_batch_last_q;
    logic qctx_pending_global_last_q;
    logic [CHANNEL_W-1:0] qctx_pending_output_base_q;
    logic [POS_W-1:0] qctx_pending_position_q;
    logic [QCTX_SLOT_W-1:0] qctx_rsp_slot_q;
    logic [2:0] qctx_rsp_subissue_q;
    logic qctx_rsp_batch_last_q;
    logic qctx_rsp_global_last_q;
    logic [CHANNEL_W-1:0] qctx_rsp_output_base_q;
    logic [POS_W-1:0] qctx_rsp_position_q;
    logic [QCTX_SLOT_W-1:0] qctx_tail_slot_q;
    logic [2:0] qctx_tail_subissue_q;
    logic qctx_tail_batch_last_q;
    logic qctx_tail_global_last_q;
    logic [CHANNEL_W-1:0] qctx_tail_output_base_q;
    logic [POS_W-1:0] qctx_tail_position_q;
    logic [A*MAX_DK*CONTEXT_W-1:0] qctx_capture_context_comb;
    logic [A*MAX_DK*CONTEXT_W-1:0] qctx_context_head_q;
    logic [A*MAX_DK*CONTEXT_W-1:0] qctx_context_tail_q;
    logic [CHANNEL_W-1:0] qctx_issue_global_base;
    logic [2:0] qctx_last_subissue;
    logic [5:0] qctx_tile_outputs;
    logic qctx_slot_available;
    logic qctx_slot_recycle_coissue;

    logic [1:0] slot_state_q [0:QCTX_SLOTS-1];
    logic [POS_W-1:0] slot_position_q [0:QCTX_SLOTS-1];
    logic [CHANNEL_W-1:0] slot_output_base_q [0:QCTX_SLOTS-1];
    logic [PE_COUNT-1:0] slot_mask_q [0:QCTX_SLOTS-1];
    logic [PE_COUNT*QCTX_W-1:0] slot_qctx_q [0:QCTX_SLOTS-1];
    logic [PE_COUNT*QCTX_W-1:0] slot_scaled_q [0:QCTX_SLOTS-1];
    // Payload is fully initialized on every slot reservation (subissue zero)
    // and is observable only after slot_state_q reaches SLOT_READY.  Leaving
    // it out of reset/clear keeps the global clear tree off all 144 data bits.
    (* extract_reset = "no" *)
    logic [PE_COUNT*3-1:0] slot_spike_q [0:QCTX_SLOTS-1];
    initial begin : init_slot_spike_payload
        for(integer i=0;i<QCTX_SLOTS;i++)slot_spike_q[i]='0;
    end
    logic [QCTX_SLOT_W-1:0] output_slot_q;
    logic output_slot_dequeue;
    // Allocation owns a slot before any operand response/reduction can
    // return. Clear its wide accumulator payload on the next local clock,
    // while metadata and same-clock recycle keep the original protocol.
    (* keep="true",dont_touch="true" *) logic [QCTX_SLOTS-1:0] allocation_clear_q;
    for(genvar s=0;s<QCTX_SLOTS;s++)begin:allocation_cut
        always_ff @(posedge clk)begin
            if(!rst_n||clear_fire)allocation_clear_q[s]<=0;
            else allocation_clear_q[s]<=q_req_fire&&(qctx_subissue_q==0)&&(qctx_issue_slot_q==QCTX_SLOT_W'(s));
        end
`ifdef V5_SIM_ASSERTS
        always_ff @(posedge clk)if(rst_n&&!clear_fire&&allocation_clear_q[s]&&slot_state_q[s]!=SLOT_RESERVED)
            $fatal(1,"ATTENTION_ALLOCATION_CLEAR_OWNERSHIP");
`endif
    end

    logic out_valid_q;
    logic [POS_W-1:0] out_position_q;
    logic [CHANNEL_W-1:0] out_output_base_q;
    logic [PE_COUNT-1:0] out_pe_mask_q;
    logic [PE_COUNT*QCTX_W-1:0] out_qctx_q;
    logic [PE_COUNT*QCTX_W-1:0] out_scaled_q;
    logic [PE_COUNT*3-1:0] out_spike_q;
    logic out_fire;
    logic final_batch_out_fire;

    logic [A-1:0] reduce_in_valid;
    logic [A-1:0] reduce_in_mode_qctx;
    logic [A*LANES-1:0] reduce_in_lane_valid;
    logic [A*LANES*3-1:0] reduce_in_spike_a;
    logic [A*LANES*3-1:0] reduce_in_spike_b;
    logic [A*LANES*CONTEXT_W-1:0] reduce_in_context_b;
    logic [A*TAG_W-1:0] reduce_in_tag;
    logic [A-1:0] reduce_out_valid;
    logic [A-1:0] reduce_out_mode_qctx;
    logic [A*SUM_W-1:0] reduce_out_sum;
    logic [A*TAG_W-1:0] reduce_out_tag;
    logic reduce_out_all_valid;
    logic reduce_out_any_valid;
    logic [TAG_W-1:0] reduce_tag0;
    logic reduce_out_is_qctx;
    logic ktv_result_fire;
    logic qctx_result_fire;
    logic [A*CONTEXT_W-1:0] ktv_final_word;
    logic [QCTX_W-1:0] qctx_scaled_value [0:A-1];
    logic [2:0] qctx_spike_value [0:A-1];

    logic [31:0] ktv_ii1_streak_q;
    logic [31:0] qctx_ii1_streak_q;

    integer bank_i;
    integer slice_i;
    integer lane_i;
    integer accel_i;
    integer slot_i;

    function automatic logic [PE_COUNT-1:0] low_mask24(
        input logic [5:0] count
    );
        integer index;
        begin
            low_mask24 = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                low_mask24[index] = index < count;
        end
    endfunction

    function automatic logic [2:0] head_for_global_v(
        input logic [CHANNEL_W-1:0] channel,
        input logic [6:0] dv
    );
        begin
            if (dv == 7'd64) begin
                head_for_global_v = channel[8:6];
            end else if (channel < 10'd96) begin
                head_for_global_v = 3'd0;
            end else if (channel < 10'd192) begin
                head_for_global_v = 3'd1;
            end else if (channel < 10'd288) begin
                head_for_global_v = 3'd2;
            end else if (channel < 10'd384) begin
                head_for_global_v = 3'd3;
            end else if (channel < 10'd480) begin
                head_for_global_v = 3'd4;
            end else if (channel < 10'd576) begin
                head_for_global_v = 3'd5;
            end else if (channel < 10'd672) begin
                head_for_global_v = 3'd6;
            end else begin
                head_for_global_v = 3'd7;
            end
        end
    endfunction

    function automatic logic [2:0] first_supported_group(
        input logic [TOKEN_GROUPS-1:0] mask
    );
        integer group_index;
        logic found;
        begin
            first_supported_group = '0;
            found = 1'b0;
            for (group_index = 0; group_index < TOKEN_GROUPS;
                 group_index = group_index + 1)
                if (!found && mask[group_index]) begin
                    first_supported_group = 3'(group_index);
                    found = 1'b1;
                end
        end
    endfunction

    function automatic logic [2:0] next_supported_group(
        input logic [TOKEN_GROUPS-1:0] mask,
        input logic [2:0] current
    );
        integer group_index;
        logic found;
        begin
            next_supported_group = current;
            found = 1'b0;
            for (group_index = 0; group_index < TOKEN_GROUPS;
                 group_index = group_index + 1)
                if (!found && (group_index > current) && mask[group_index]) begin
                    next_supported_group = 3'(group_index);
                    found = 1'b1;
                end
        end
    endfunction

    function automatic logic supported_group_is_last(
        input logic [TOKEN_GROUPS-1:0] mask,
        input logic [2:0] current
    );
        integer group_index;
        begin
            supported_group_is_last = 1'b1;
            for (group_index = 0; group_index < TOKEN_GROUPS;
                 group_index = group_index + 1)
                if ((group_index > current) && mask[group_index])
                    supported_group_is_last = 1'b0;
        end
    endfunction

    function automatic logic [3:0] support_popcount(
        input logic [TOKEN_GROUPS-1:0] mask
    );
        integer group_index;
        begin
            support_popcount = '0;
            for (group_index = 0; group_index < TOKEN_GROUPS;
                 group_index = group_index + 1)
                support_popcount = support_popcount + mask[group_index];
        end
    endfunction

    function automatic logic [QCTX_W-1:0] scale_qctx(
        input logic [SUM_W-1:0] value,
        input logic [5:0] scale_num
    );
        logic [SUM_W+5:0] scaled;
        begin
            if (scale_num == 6'd32) begin
                scaled = value + {{SUM_W{1'b0}}, 1'b1};
                scale_qctx = scaled >> 1;
            end else begin
                scaled = (value << 4) + (value << 3) +
                         (value << 1) + 32;
                scale_qctx = scaled >> 6;
            end
        end
    endfunction

    function automatic logic [2:0] multispike_q6(
        input logic [QCTX_W-1:0] value
    );
        logic [QCTX_W:0] rounded;
        begin
            if (value >= QCTX_W'(256)) begin
                multispike_q6 = 3'd4;
            end else begin
                rounded = value + QCTX_W'(32);
                multispike_q6 = rounded >> 6;
            end
        end
    endfunction

    // K/V request metadata is queued until its independently backpressured
    // BRAM response is consumed.
    assign ktv_rsp_slot_q = ktv_tag_slot_mem[ktv_tag_rd_ptr_q];
    assign ktv_rsp_group_q = ktv_tag_group_mem[ktv_tag_rd_ptr_q];
    assign ktv_rsp_first_q = ktv_tag_first_mem[ktv_tag_rd_ptr_q];
    assign ktv_rsp_last_q = ktv_tag_last_mem[ktv_tag_rd_ptr_q];
    assign ktv_rsp_global_v_q =
        ktv_tag_global_v_mem[ktv_tag_rd_ptr_q];
    assign ktv_rsp_dk_base_q =
        ktv_tag_dk_base_mem[ktv_tag_rd_ptr_q];

    always_comb begin
        if (ENABLE_JOINT_SUPPORT_SKIP == 0) begin
            ktv_raw_support_mask = {TOKEN_GROUPS{1'b1}};
            ktv_sanitized_raw_support_mask = {TOKEN_GROUPS{1'b1}};
            ktv_effective_support_mask = {TOKEN_GROUPS{1'b1}};
        end else begin
            ktv_raw_support_mask = k_group_support & v_group_support;
            ktv_sanitized_raw_support_mask =
                (ktv_raw_support_mask == '0) ?
                {{(TOKEN_GROUPS-1){1'b0}}, 1'b1} :
                ktv_raw_support_mask;
            // In the streaming candidate, the first issue shares the
            // certificate-capture cycle.  Subsequent groups use only the
            // registered copy, bounding the new combinational path to one
            // seven-bit lookup/priority decision per context.
            if ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
                !ktv_support_mask_valid_q)
                ktv_effective_support_mask =
                    ktv_sanitized_raw_support_mask;
            else
                ktv_effective_support_mask = ktv_support_mask_q;
        end
        ktv_issue_group = ktv_effective_support_mask[ktv_group_q] ?
                          ktv_group_q :
                          first_supported_group(ktv_effective_support_mask);
        ktv_issue_first =
            (ktv_issue_group ==
             first_supported_group(ktv_effective_support_mask));
        ktv_issue_last = supported_group_is_last(
            ktv_effective_support_mask, ktv_issue_group);

        legal_cfg = ((cfg_dk == 5'd16) && (cfg_dv == 7'd64) &&
                     (cfg_scale_num == 6'd32)) ||
                    ((cfg_dk == 5'd24) && (cfg_dv == 7'd96) &&
                     (cfg_scale_num == 6'd26));

        state_q = S_FAULT;
        case (1'b1)
            state_oh_q[B_ATTN_IDLE]:       state_q = S_IDLE;
            state_oh_q[B_ATTN_KTV]:        state_q = S_KTV;
            state_oh_q[B_ATTN_KTV_DRAIN]:  state_q = S_KTV_DRAIN;
            state_oh_q[B_ATTN_QCTX_INIT]:  state_q = S_QCTX_INIT;
            state_oh_q[B_ATTN_QCTX]:       state_q = S_QCTX;
            state_oh_q[B_ATTN_QCTX_DRAIN]: state_q = S_QCTX_DRAIN;
            state_oh_q[B_ATTN_DONE]:       state_q = S_DONE;
            state_oh_q[B_ATTN_FAULT]:      state_q = S_FAULT;
            default:                       state_q = S_FAULT;
        endcase
        state = state_q;
        fault = local_fault_effective || operand_fault;
        busy = !state_oh_q[B_ATTN_IDLE] && !state_oh_q[B_ATTN_FAULT];
        clear_ready = state_oh_q[B_ATTN_IDLE] || state_oh_q[B_ATTN_FAULT] ||
                      (|reduction_range_fault_q);
        clear_fire = clear && clear_ready;
        start_ready = rst_n && !clear && !fault && legal_cfg &&
                      state_oh_q[B_ATTN_IDLE] && operand_q_valid &&
                      operand_k_valid && operand_v_valid;
        start_fire = start_valid && start_ready;
        legacy_ddr_requests = 64'd0;
        reduce_rst_n = rst_n && !clear_fire;

        k_rsp_ready = (state_oh_q[B_ATTN_KTV] ||
                       state_oh_q[B_ATTN_KTV_DRAIN]) &&
                      !local_fault_effective && (ktv_tag_count_q != 0) && v_rsp_valid;
        v_rsp_ready = (state_oh_q[B_ATTN_KTV] ||
                       state_oh_q[B_ATTN_KTV_DRAIN]) &&
                      !local_fault_effective && (ktv_tag_count_q != 0) && k_rsp_valid;
        ktv_response_pair_fire = k_rsp_valid && k_rsp_ready &&
                                 v_rsp_valid && v_rsp_ready;
        ktv_tag_credit = (ktv_tag_count_q < 2) ||
                         ktv_response_pair_fire;

        // Certificate lookup always follows the producer cursor.  In the
        // pipelined implementation these signals address only the shallow
        // support LUTRAMs; the K/V BRAM request address comes exclusively from
        // the registered request below.
        k_support_channel_base = ktv_k_head_base_q + ktv_dk_base_q;
        v_support_channel = ktv_global_v_q;
        ktv_req_candidate_valid = state_oh_q[B_ATTN_KTV] && !local_fault_effective &&
            !ktv_all_requests_q &&
            ((ENABLE_JOINT_SUPPORT_SKIP == 0) ||
             ktv_support_mask_valid_q ||
             (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0));
        if (ENABLE_KTV_REQUEST_PIPELINE != 0) begin
            k_req_valid = state_oh_q[B_ATTN_KTV] && !local_fault_effective &&
                          ktv_req_stage_valid_q && !ktv_k_sent_q &&
                          ktv_tag_credit;
            v_req_valid = state_oh_q[B_ATTN_KTV] && !local_fault_effective &&
                          ktv_req_stage_valid_q && !ktv_v_sent_q &&
                          ktv_tag_credit;
            k_req_channel_base = ktv_req_k_channel_base_q;
            k_req_group = ktv_req_group_q;
            v_req_channel = ktv_req_v_channel_q;
            v_req_group = ktv_req_group_q;
        end else begin
            k_req_valid = ktv_req_candidate_valid && !ktv_k_sent_q &&
                          ktv_tag_credit;
            v_req_valid = ktv_req_candidate_valid && !ktv_v_sent_q &&
                          ktv_tag_credit;
            k_req_channel_base = k_support_channel_base;
            k_req_group = ktv_issue_group;
            v_req_channel = v_support_channel;
            v_req_group = ktv_issue_group;
        end
        k_req_fire = k_req_valid && k_req_ready;
        v_req_fire = v_req_valid && v_req_ready;
        ktv_request_pair_complete =
            ((ENABLE_KTV_REQUEST_PIPELINE == 0) ||
             ktv_req_stage_valid_q) &&
            (ktv_k_sent_q || k_req_fire) &&
            (ktv_v_sent_q || v_req_fire);
        ktv_req_stage_ready = !ktv_req_stage_valid_q ||
                              ktv_request_pair_complete;
        ktv_req_stage_load = (ENABLE_KTV_REQUEST_PIPELINE != 0) &&
                             ktv_req_candidate_valid &&
                             ktv_req_stage_ready;
        ktv_cursor_advance = (ENABLE_KTV_REQUEST_PIPELINE != 0) ?
                             ktv_req_stage_load :
                             ktv_request_pair_complete;

        qctx_issue_global_base = qctx_tile_base_q +
                                 (CHANNEL_W'(qctx_subissue_q) << LOG_A);
        if ({1'b0, qctx_tile_base_q} + 11'd24 <=
            {1'b0, channels_q}) begin
            qctx_tile_outputs = 6'd24;
            qctx_last_subissue = 3'(PE_COUNT/A-1);
        end else begin
            qctx_tile_outputs = 6'd8;
            qctx_last_subissue = 3'(8/A-1);
        end
        ktv_issue_context_last_in_tile = ktv_issue_last &&
            ((ktv_dk_base_q + 5'(A)) >= dk_q) &&
            (({1'b0, ktv_global_v_q} + 11'd1) ==
             ({1'b0, qctx_tile_base_q} + qctx_tile_outputs));
        ktv_issue_run_last = (ENABLE_CONTEXT_TILE_FUSION != 0) ?
            ktv_issue_context_last_in_tile :
            (ktv_issue_last && ((ktv_dk_base_q + 5'(A)) >= dk_q) &&
             (ktv_dv_local_q == (dv_q - 1'b1)) &&
             (ktv_head_q == HEADS - 1));

        if (ENABLE_KTV_REQUEST_PIPELINE != 0) begin
            ktv_commit_slot = ktv_req_slot_q;
            ktv_commit_group = ktv_req_group_q;
            ktv_commit_first = ktv_req_first_q;
            ktv_commit_last = ktv_req_last_q;
            ktv_commit_context_last = ktv_req_context_last_q;
            ktv_commit_global_v = ktv_req_global_v_q;
            ktv_commit_dk_base = ktv_req_dk_base_q;
            ktv_commit_support_count = ktv_req_support_count_q;
            ktv_commit_support_raw_empty =
                ktv_req_support_raw_empty_q;
        end else begin
            ktv_commit_slot = ktv_slot_q;
            ktv_commit_group = ktv_issue_group;
            ktv_commit_first = ktv_issue_first;
            ktv_commit_last = ktv_issue_last;
            ktv_commit_context_last = ktv_issue_run_last;
            ktv_commit_global_v = ktv_global_v_q;
            ktv_commit_dk_base = ktv_dk_base_q;
            ktv_commit_support_count =
                support_popcount(ktv_effective_support_mask);
            ktv_commit_support_raw_empty = ktv_support_mask_valid_q ?
                ktv_support_raw_empty_q :
                ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
                 (ktv_raw_support_mask == '0));
        end
        ktv_rsp_tile_group = 3'(
            ({1'b0, ktv_rsp_global_v_q} -
             {1'b0, qctx_tile_base_q}) >> LOG_A);
        ktv_rsp_tile_context_last = ktv_rsp_last_q &&
            ((ktv_rsp_dk_base_q + 5'(A)) >= dk_q) &&
            (({1'b0, ktv_rsp_global_v_q} + 11'd1) ==
             ({1'b0, qctx_tile_base_q} + qctx_tile_outputs));
        qctx_slot_recycle_coissue =
            (ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) &&
            (qctx_subissue_q == 0) &&
            (!out_valid_q || out_ready) &&
            (slot_state_q[output_slot_q] == SLOT_READY) &&
            (qctx_issue_slot_q == output_slot_q);
        qctx_slot_available =
            ((qctx_subissue_q == 0) &&
             ((slot_state_q[qctx_issue_slot_q] == SLOT_FREE) ||
              qctx_slot_recycle_coissue)) ||
            ((qctx_subissue_q != 0) &&
             (slot_state_q[qctx_issue_slot_q] == SLOT_RESERVED));

        q_rsp_ready = (state_oh_q[B_ATTN_QCTX] ||
                       state_oh_q[B_ATTN_QCTX_DRAIN]) &&
                      !local_fault_effective && (qctx_fifo_count_q != 0);
        qctx_response_pair_fire = q_rsp_valid && q_rsp_ready;
        qctx_context_credit =
            (({1'b0, qctx_fifo_count_q} +
              {2'b0, qctx_capture_pending_q}) < 3'd2) ||
            qctx_response_pair_fire;

        // A BRAM read is safe before slot arbitration. The valid token
        // still uses the original credit, fault and slot checks.
        q_read_window = state_oh_q[B_ATTN_QCTX] && !qctx_all_requests_q;
        q_req_valid = state_oh_q[B_ATTN_QCTX] && !local_fault_effective &&
                      !qctx_all_requests_q && qctx_slot_available &&
                      qctx_context_credit;
        q_req_head = head_for_global_v(qctx_issue_global_base, dv_q);
        q_req_position = qctx_position_q;
        q_req_dk = dk_q;
        q_req_fire = q_req_valid && q_req_ready;

        out_valid = out_valid_q;
        out_position = out_position_q;
        out_output_base = out_output_base_q;
        out_pe_mask = out_pe_mask_q;
        out_qctx = out_qctx_q;
        out_scaled = out_scaled_q;
        out_spike = out_spike_q;
        out_fire = out_valid && out_ready;
        output_slot_dequeue =
            (!out_valid_q || out_ready) &&
            (slot_state_q[output_slot_q] == SLOT_READY);
        final_batch_out_fire = out_fire &&
            (out_position == POS_W'(POSITIONS - 1)) &&
            (({1'b0, out_output_base} +
              ((out_pe_mask == {PE_COUNT{1'b1}}) ? 11'd24 : 11'd8)) ==
             {1'b0, channels_q});

        // Data selection uses the registered phase only. The matching
        // handshake gates the short valid pipe and the DSP clock enables.
        reduce_in_valid = {A{ktv_response_pair_fire || qctx_response_pair_fire}};
        reduce_in_mode_qctx = '0;
        reduce_in_lane_valid = '0;
        reduce_in_spike_a = '0;
        reduce_in_spike_b = '0;
        reduce_in_context_b = '0;
        reduce_in_tag = '0;
        qctx_capture_context_comb = '0;
        for (accel_i = 0; accel_i < A; accel_i = accel_i + 1)
            for (lane_i = 0; lane_i < MAX_DK; lane_i = lane_i + 1)
                qctx_capture_context_comb[
                    (accel_i*MAX_DK+lane_i)*CONTEXT_W +:
                    CONTEXT_W] = context_rd_q[accel_i][lane_i/A][
                        (lane_i%A)*CONTEXT_W +: CONTEXT_W];

        if (state_oh_q[B_ATTN_KTV] || state_oh_q[B_ATTN_KTV_DRAIN]) begin
            for (accel_i = 0; accel_i < A; accel_i = accel_i + 1) begin
                reduce_in_mode_qctx[accel_i] = 1'b0;
                reduce_in_spike_a[
                    accel_i*LANES*3 +: LANES*3] =
                    k_rsp_data[accel_i*LANES*3 +: LANES*3];
                reduce_in_spike_b[
                    accel_i*LANES*3 +: LANES*3] = v_rsp_data;
                reduce_in_tag[accel_i*TAG_W +: TAG_W] = {
                    15'd0, ktv_rsp_tile_context_last,
                    ktv_rsp_tile_group,
                    ktv_rsp_first_q, ktv_rsp_last_q,
                    ktv_rsp_dk_base_q, ktv_rsp_global_v_q,
                    ktv_rsp_group_q, ktv_rsp_slot_q
                };
                for (lane_i = 0; lane_i < LANES; lane_i = lane_i + 1)
                    reduce_in_lane_valid[accel_i*LANES+lane_i] =
                        (ktv_rsp_group_q != 3'd6) || (lane_i < 4);
            end
        end else begin
            for (accel_i = 0; accel_i < A; accel_i = accel_i + 1) begin
                reduce_in_mode_qctx[accel_i] = 1'b1;
                reduce_in_tag[accel_i*TAG_W +: TAG_W] = {
                    (17-QCTX_SLOT_W)'(0), qctx_rsp_position_q,
                    qctx_rsp_output_base_q, qctx_rsp_global_last_q,
                    qctx_rsp_batch_last_q, qctx_rsp_subissue_q,
                    qctx_rsp_slot_q
                };
                for (lane_i = 0; lane_i < LANES; lane_i = lane_i + 1) begin
                    if (lane_i < PE_COUNT) begin
                        reduce_in_lane_valid[
                            accel_i*LANES+lane_i] =
                            q_rsp_lane_valid[lane_i];
                        reduce_in_spike_a[
                            (accel_i*LANES+lane_i)*3 +: 3] =
                            q_rsp_data[lane_i*3 +: 3];
                        reduce_in_context_b[
                            (accel_i*LANES+lane_i)*CONTEXT_W +:
                            CONTEXT_W] = qctx_context_head_q[
                                (accel_i*MAX_DK+lane_i)*CONTEXT_W +:
                                CONTEXT_W];
                    end else begin
                        reduce_in_lane_valid[
                            accel_i*LANES+lane_i] = 1'b0;
                    end
                end
            end
        end

        reduce_out_any_valid = |reduce_out_valid;
        reduce_out_all_valid = &reduce_out_valid;
        reduce_tag0 = reduce_out_tag[0 +: TAG_W];
        reduce_out_is_qctx = reduce_out_mode_qctx[0];
        ktv_result_fire = reduce_out_all_valid && !reduce_out_is_qctx;
        qctx_result_fire = reduce_out_all_valid && reduce_out_is_qctx;

        ktv_final_word = '0;
        for (accel_i = 0; accel_i < A; accel_i = accel_i + 1)
            if (reduce_tag0[20])
                ktv_final_word[accel_i*CONTEXT_W +: CONTEXT_W] =
                    reduce_out_sum[accel_i*SUM_W +: SUM_W];
            else
                ktv_final_word[accel_i*CONTEXT_W +: CONTEXT_W] =
                    ktv_acc_q[reduce_tag0[0]][accel_i] +
                    reduce_out_sum[accel_i*SUM_W +: SUM_W];

        for (accel_i = 0; accel_i < A; accel_i = accel_i + 1) begin
            qctx_scaled_value[accel_i] = scale_qctx(
                reduce_out_sum[accel_i*SUM_W +: SUM_W], scale_num_q);
            qctx_spike_value[accel_i] =
                multispike_q6(qctx_scaled_value[accel_i]);
        end
    end

    v5_p24_attention_reduce32x4 #(
        .A(A), .LANES(LANES), .CONTEXT_W(CONTEXT_W),
        .SUM_W(SUM_W), .TAG_W(TAG_W)
    ) u_reduce32x4 (
                .att_share_valid(att_share_valid),.att_share_a(att_share_a),
        .att_share_b(att_share_b),.att_share_p(att_share_p),
.clk(clk), .rst_n(reduce_rst_n),
        .in_valid(reduce_in_valid),
        .in_mode_qctx(reduce_in_mode_qctx),
        .in_lane_valid(reduce_in_lane_valid),
        .in_spike_a(reduce_in_spike_a),
        .in_spike_b(reduce_in_spike_b),
        .in_context_b(reduce_in_context_b),
        .in_tag(reduce_in_tag),
        .out_valid(reduce_out_valid),
        .out_mode_qctx(reduce_out_mode_qctx),
        .out_sum(reduce_out_sum),
        .out_tag(reduce_out_tag)
    );

    for (genvar r = 0; r < A; r++) begin : reduction_range_certificate
        wire [SUM_W-1:0] lane_sum = reduce_out_sum[r*SUM_W +: SUM_W];
        wire [SUM_W-1:0] context_acc = ktv_acc_q[reduce_tag0[0]][r];
        // Exact unsigned full-width overflow test: high operand bits OR the
        // carry from the low CONTEXT_W bits. No guard is removed or relaxed.
        (* use_dsp="no" *) wire [CONTEXT_W:0] low_context_sum =
            {1'b0,context_acc[CONTEXT_W-1:0]} +
            {1'b0,lane_sum[CONTEXT_W-1:0]};
        logic range_event;
        always_comb begin
            range_event = 1'b0;
            if (ktv_result_fire && reduce_tag0[19]) begin
                if (reduce_tag0[20])
                    range_event = |lane_sum[SUM_W-1:CONTEXT_W];
                else
                    range_event = (|context_acc[SUM_W-1:CONTEXT_W]) ||
                        (|lane_sum[SUM_W-1:CONTEXT_W]) ||
                        low_context_sum[CONTEXT_W];
            end
            if (qctx_result_fire)
                range_event = |(lane_sum >> QCTX_W);
        end
        always_ff @(posedge clk) begin
            if (!rst_n || clear_fire)
                reduction_range_fault_q[r] <= 1'b0;
            else if (range_event)
                reduction_range_fault_q[r] <= 1'b1;
        end
    end

    // Both ablations expose the same registered read contract.  The baseline
    // uses twenty-four 48x192 BRAM banks.  Tile fusion uses the same logical
    // banking at depth six (one address per four-output subissue), explicitly
    // mapped to distributed RAM.  Tile bases are multiples of 24, so global-V
    // modulo four remains the bank selector even for a cross-head Stage3 tile.
    genvar context_bank_g;
    genvar context_slice_g;
    generate
        for (context_bank_g = 0; context_bank_g < A;
             context_bank_g = context_bank_g + 1) begin : g_context_bank
            for (context_slice_g = 0; context_slice_g < DK_SLICES;
                 context_slice_g = context_slice_g + 1) begin : g_context_slice
                assign context_bank_wr_en[context_bank_g][context_slice_g] =
                    ktv_result_fire && reduce_tag0[19] &&
                    (reduce_tag0[4+:LOG_A] == LOG_A'(context_bank_g)) &&
                    (3'(reduce_tag0[18:14] >> LOG_A) == 3'(context_slice_g));
                if (ENABLE_CONTEXT_TILE_FUSION != 0) begin : g_tile
                    v5_p24_attention_context_tile_sdp_bank #(
                        .DATA_W(A*CONTEXT_W),
                        .DEPTH(CONTEXT_TILE_GROUPS),
                        .ADDR_W(3)
                    ) u_context_bank (
                        .clk(clk),
                        .wr_en(context_bank_wr_en[
                            context_bank_g][context_slice_g]),
                        .wr_addr(reduce_tag0[23:21]),
                        .wr_data(ktv_final_word),
                        // Context capture consumes only the preceding request's
                        // read result; speculative idle reads have no valid token.
                        .rd_en(!state_oh_q[B_ATTN_IDLE]),
                        .rd_addr(qctx_subissue_q),
                        .rd_data(context_rd_q[
                            context_bank_g][context_slice_g])
                    );
                end else begin : g_full
                    v5_p24_attention_context_sdp_bank #(
                        .DATA_W(A*CONTEXT_W),
                        .DEPTH(CONTEXT_BANK_DEPTH),
                        .ADDR_W(POS_W)
                    ) u_context_bank (
                        .clk(clk),
                        .wr_en(context_bank_wr_en[
                            context_bank_g][context_slice_g]),
                        .wr_addr(POS_W'(reduce_tag0[13:4] >> LOG_A)),
                        .wr_data(ktv_final_word),
                        .rd_en(q_req_fire),
                        .rd_addr(POS_W'(qctx_issue_global_base >> LOG_A)),
                        .rd_data(context_rd_q[
                            context_bank_g][context_slice_g])
                    );
                end
            end
        end
    endgenerate

    // Payload is owned by the separately reset FIFO count and metadata.
    // It must not reset or depend on the global clear certificate: after
    // reset/clear the queue is empty, and every visible head is initialized
    // by an accepted capture or a previously initialized tail. A coincident
    // abandoned write has no visibility token and is overwritten on reuse.
    // Two credits cover both stored entries and the capture in flight.
    // The range fault is sticky until clear, which also flushes the FIFO.
    // A faulted speculative pop can never be published to the reducer.
    // All metadata and reducer valids still use qctx_response_pair_fire.
    wire payload_pop = q_rsp_valid &&
        (state_oh_q[B_ATTN_QCTX] || state_oh_q[B_ATTN_QCTX_DRAIN]) &&
        (qctx_fifo_count_q != 0);
    always_ff @(posedge clk) begin : p_qctx_payload
        if (qctx_capture_pending_q && (qctx_fifo_count_q == 0 || payload_pop))
            qctx_context_head_q <= qctx_capture_context_comb;
        else if (payload_pop && qctx_fifo_count_q == 2)
            qctx_context_head_q <= qctx_context_tail_q;
        if (qctx_capture_pending_q && qctx_fifo_count_q == 1 && !payload_pop)
            qctx_context_tail_q <= qctx_capture_context_comb;
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n && !clear_fire) begin
        assert ({1'b0,qctx_fifo_count_q} + {2'b0,qctx_capture_pending_q} <= 3'd2)
            else $fatal(1,"Q-context capture exceeded two credits");
        assert (local_fault_effective || payload_pop == qctx_response_pair_fire);
    end
`endif

    always_comb begin : p_state_next
        state_oh_d = state_oh_q;
        if (clear_fire) begin
            state_oh_d = OH_ATTN_IDLE;
        end else begin
            if (operand_fault)
                state_oh_d = 8'b1 << B_ATTN_FAULT;
            if (state_oh_q[B_ATTN_IDLE] && start_valid && !legal_cfg)
                state_oh_d = 8'b1 << B_ATTN_FAULT;
            if (ktv_request_pair_complete && ktv_commit_context_last)
                state_oh_d = 8'b1 << B_ATTN_KTV_DRAIN;
            if (reduce_out_any_valid && !reduce_out_all_valid)
                state_oh_d = 8'b1 << B_ATTN_FAULT;
            if (ktv_result_fire && reduce_tag0[19] &&
                (((ENABLE_CONTEXT_TILE_FUSION != 0) && reduce_tag0[24]) ||
                 ((ENABLE_CONTEXT_TILE_FUSION == 0) &&
                  ((context_slices_written + 64'd1) ==
                   expected_context_slices_q))))
                state_oh_d = 8'b1 << B_ATTN_QCTX_INIT;
            if (qctx_response_pair_fire && qctx_rsp_batch_last_q &&
                (qctx_rsp_position_q == POS_W'(POSITIONS - 1))) begin
                if (qctx_rsp_global_last_q)
                    state_oh_d = 8'b1 << B_ATTN_QCTX_DRAIN;
                else if (ENABLE_CONTEXT_TILE_FUSION != 0)
                    state_oh_d = 8'b1 << B_ATTN_KTV;
            end
            case (1'b1)
                state_oh_q[B_ATTN_IDLE]: begin
                    if (start_fire)
                        state_oh_d = 8'b1 << B_ATTN_KTV;
                end
                state_oh_q[B_ATTN_QCTX_INIT]: begin
                    state_oh_d = 8'b1 << B_ATTN_QCTX;
                end
                state_oh_q[B_ATTN_QCTX_DRAIN]: begin
                    if (final_batch_out_fire)
                        state_oh_d = 8'b1 << B_ATTN_DONE;
                end
                state_oh_q[B_ATTN_DONE]: begin
                    state_oh_d = OH_ATTN_IDLE;
                end
                state_oh_q[B_ATTN_FAULT]: begin
                    state_oh_d = 8'b1 << B_ATTN_FAULT;
                end
                default: begin end
            endcase
            if (|reduction_range_fault_q)
                state_oh_d = 8'b1 << B_ATTN_FAULT;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n)
            state_oh_q <= OH_ATTN_IDLE;
        else
            state_oh_q <= state_oh_d;
    end

    always_ff @(posedge clk) begin : p_control
        integer accel;
        integer lane;
        integer slot;
        logic [5:0] slot_scalar_count;

        done <= 1'b0;
        context_valid <= 1'b0;

        if (!rst_n) begin
            fault_q <= 1'b0;
            dk_q <= '0;
            dv_q <= '0;
            scale_num_q <= '0;
            channels_q <= '0;
            dk_slices_q <= '0;
            expected_context_slices_q <= '0;
            ktv_head_q <= '0;
            ktv_dv_local_q <= '0;
            ktv_global_v_q <= '0;
            ktv_k_head_base_q <= '0;
            ktv_dk_base_q <= '0;
            ktv_group_q <= '0;
            ktv_slot_q <= 1'b0;
            ktv_k_sent_q <= 1'b0;
            ktv_v_sent_q <= 1'b0;
            ktv_all_requests_q <= 1'b0;
            ktv_req_stage_valid_q <= 1'b0;
            ktv_req_k_channel_base_q <= '0;
            ktv_req_v_channel_q <= '0;
            ktv_req_group_q <= '0;
            ktv_req_slot_q <= 1'b0;
            ktv_req_first_q <= 1'b0;
            ktv_req_last_q <= 1'b0;
            ktv_req_context_last_q <= 1'b0;
            ktv_req_global_v_q <= '0;
            ktv_req_dk_base_q <= '0;
            ktv_req_support_count_q <= '0;
            ktv_req_support_raw_empty_q <= 1'b0;
            ktv_tag_wr_ptr_q <= 1'b0;
            ktv_tag_rd_ptr_q <= 1'b0;
            ktv_tag_count_q <= '0;
            ktv_support_mask_q <= {TOKEN_GROUPS{1'b1}};
            ktv_support_mask_valid_q <= 1'b0;
            ktv_support_raw_empty_q <= 1'b0;
            qctx_tile_base_q <= '0;
            qctx_position_q <= '0;
            qctx_subissue_q <= '0;
            qctx_issue_slot_q <= '0;
            qctx_all_requests_q <= 1'b0;
            qctx_capture_pending_q <= 1'b0;
            qctx_fifo_count_q <= '0;
            qctx_pending_slot_q <= '0;
            qctx_pending_subissue_q <= '0;
            qctx_pending_batch_last_q <= 1'b0;
            qctx_pending_global_last_q <= 1'b0;
            qctx_pending_output_base_q <= '0;
            qctx_pending_position_q <= '0;
            qctx_rsp_slot_q <= '0;
            qctx_rsp_subissue_q <= '0;
            qctx_rsp_batch_last_q <= 1'b0;
            qctx_rsp_global_last_q <= 1'b0;
            qctx_rsp_output_base_q <= '0;
            qctx_rsp_position_q <= '0;
            qctx_tail_slot_q <= '0;
            qctx_tail_subissue_q <= '0;
            qctx_tail_batch_last_q <= 1'b0;
            qctx_tail_global_last_q <= 1'b0;
            qctx_tail_output_base_q <= '0;
            qctx_tail_position_q <= '0;
            output_slot_q <= '0;
            out_valid_q <= 1'b0;
            out_position_q <= '0;
            out_output_base_q <= '0;
            out_pe_mask_q <= '0;
            out_qctx_q <= '0;
            out_scaled_q <= '0;
            out_spike_q <= '0;
            context_global_v <= '0;
            context_dk_base <= '0;
            context_data <= '0;
            run_cycles <= '0;
            ktv_cycles <= '0;
            qctx_cycles <= '0;
            ktv_issues <= '0;
            ktv_dense_equivalent_issues <= '0;
            ktv_skipped_groups <= '0;
            ktv_zero_support_contexts <= '0;
            ktv_support_prep_cycles <= '0;
            qctx_issues <= '0;
            reducer_lane_issues <= '0;
            context_slices_written <= '0;
            output_batches <= '0;
            output_scalars <= '0;
            ktv_ii1_streak_q <= '0;
            qctx_ii1_streak_q <= '0;
            ktv_max_ii1_streak <= '0;
            qctx_max_ii1_streak <= '0;
            slot_wait_cycles <= '0;
            qctx_issue_bubbles <= '0;
            for (slot = 0; slot < 2; slot = slot + 1) begin
                ktv_tag_first_mem[slot] <= 1'b0;
                ktv_tag_last_mem[slot] <= 1'b0;
                for (accel = 0; accel < A; accel = accel + 1)
                    ktv_acc_q[slot][accel] <= '0;
            end
            for (slot = 0; slot < QCTX_SLOTS; slot = slot + 1) begin
                slot_state_q[slot] <= SLOT_FREE;
                slot_position_q[slot] <= '0;
                slot_output_base_q[slot] <= '0;
                slot_mask_q[slot] <= '0;
                slot_qctx_q[slot] <= '0;
                slot_scaled_q[slot] <= '0;
            end
        end else if (clear_fire) begin
            fault_q <= 1'b0;
            ktv_k_sent_q <= 1'b0;
            ktv_v_sent_q <= 1'b0;
            ktv_all_requests_q <= 1'b0;
            ktv_req_stage_valid_q <= 1'b0;
            ktv_tag_wr_ptr_q <= 1'b0;
            ktv_tag_rd_ptr_q <= 1'b0;
            ktv_tag_count_q <= '0;
            ktv_support_mask_valid_q <= 1'b0;
            ktv_support_raw_empty_q <= 1'b0;
            qctx_all_requests_q <= 1'b0;
            qctx_capture_pending_q <= 1'b0;
            qctx_fifo_count_q <= '0;
            output_slot_q <= '0;
            out_valid_q <= 1'b0;
            for (slot = 0; slot < QCTX_SLOTS; slot = slot + 1)
                slot_state_q[slot] <= SLOT_FREE;
        end else begin
            if (busy)
                run_cycles <= run_cycles + 64'd1;
            if (state_oh_q[B_ATTN_KTV] || state_oh_q[B_ATTN_KTV_DRAIN])
                ktv_cycles <= ktv_cycles + 64'd1;
            if (state_oh_q[B_ATTN_QCTX] || state_oh_q[B_ATTN_QCTX_DRAIN])
                qctx_cycles <= qctx_cycles + 64'd1;
            if (state_oh_q[B_ATTN_QCTX] && !qctx_all_requests_q &&
                (qctx_subissue_q == 0) && !qctx_slot_available)
                slot_wait_cycles <= slot_wait_cycles + 64'd1;
            if (state_oh_q[B_ATTN_QCTX] && !qctx_all_requests_q &&
                !qctx_response_pair_fire)
                qctx_issue_bubbles <= qctx_issue_bubbles + 64'd1;

            // The certificate is always captured once per context.  Baseline
            // mode dedicates this cycle to preparation; streaming mode
            // co-issues the first request and therefore does not count it as a
            // preparation bubble.
            if ((ENABLE_JOINT_SUPPORT_SKIP != 0) &&
                state_oh_q[B_ATTN_KTV] && !ktv_all_requests_q &&
                !ktv_support_mask_valid_q) begin
                ktv_support_mask_q <= ktv_sanitized_raw_support_mask;
                ktv_support_raw_empty_q <=
                    (ktv_raw_support_mask == '0);
                ktv_support_mask_valid_q <= 1'b1;
                if (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS == 0)
                    ktv_support_prep_cycles <=
                        ktv_support_prep_cycles + 64'd1;
            end

            if (ktv_response_pair_fire) begin
                ktv_issues <= ktv_issues + 64'd1;
                reducer_lane_issues <= reducer_lane_issues + 64'(A);
                ktv_ii1_streak_q <= ktv_ii1_streak_q + 32'd1;
                if ((ktv_ii1_streak_q + 32'd1) > ktv_max_ii1_streak)
                    ktv_max_ii1_streak <= ktv_ii1_streak_q + 32'd1;
            end else begin
                ktv_ii1_streak_q <= '0;
            end
            if (qctx_response_pair_fire) begin
                qctx_issues <= qctx_issues + 64'd1;
                reducer_lane_issues <= reducer_lane_issues + 64'(A);
                qctx_ii1_streak_q <= qctx_ii1_streak_q + 32'd1;
                if ((qctx_ii1_streak_q + 32'd1) > qctx_max_ii1_streak)
                    qctx_max_ii1_streak <= qctx_ii1_streak_q + 32'd1;
            end else begin
                qctx_ii1_streak_q <= '0;
            end

            if (operand_fault)
                fault_q <= 1'b1;
            if (state_oh_q[B_ATTN_IDLE] && start_valid && !legal_cfg)
                fault_q <= 1'b1;

            if (k_req_fire)
                ktv_k_sent_q <= 1'b1;
            if (v_req_fire)
                ktv_v_sent_q <= 1'b1;

            // A retiring request may be replaced on the same edge.  Because
            // every externally visible field comes from this register, neither
            // independently stalled half can observe the producer cursor move.
            if (ENABLE_KTV_REQUEST_PIPELINE != 0) begin
                if (ktv_req_stage_load) begin
                    ktv_req_stage_valid_q <= 1'b1;
                    ktv_req_k_channel_base_q <=
                        ktv_k_head_base_q + ktv_dk_base_q;
                    ktv_req_v_channel_q <= ktv_global_v_q;
                    ktv_req_group_q <= ktv_issue_group;
                    ktv_req_slot_q <= ktv_slot_q;
                    ktv_req_first_q <= ktv_issue_first;
                    ktv_req_last_q <= ktv_issue_last;
                    ktv_req_context_last_q <= ktv_issue_run_last;
                    ktv_req_global_v_q <= ktv_global_v_q;
                    ktv_req_dk_base_q <= ktv_dk_base_q;
                    ktv_req_support_count_q <=
                        support_popcount(ktv_effective_support_mask);
                    ktv_req_support_raw_empty_q <=
                        ktv_support_mask_valid_q ?
                        ktv_support_raw_empty_q :
                        ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
                         (ktv_raw_support_mask == '0));
                end else if (ktv_request_pair_complete) begin
                    ktv_req_stage_valid_q <= 1'b0;
                end
            end else begin
                ktv_req_stage_valid_q <= 1'b0;
            end

            if (ktv_request_pair_complete) begin
                ktv_k_sent_q <= 1'b0;
                ktv_v_sent_q <= 1'b0;
                ktv_tag_slot_mem[ktv_tag_wr_ptr_q] <= ktv_commit_slot;
                ktv_tag_group_mem[ktv_tag_wr_ptr_q] <= ktv_commit_group;
                ktv_tag_first_mem[ktv_tag_wr_ptr_q] <= ktv_commit_first;
                ktv_tag_last_mem[ktv_tag_wr_ptr_q] <= ktv_commit_last;
                ktv_tag_global_v_mem[ktv_tag_wr_ptr_q] <=
                    ktv_commit_global_v;
                ktv_tag_dk_base_mem[ktv_tag_wr_ptr_q] <=
                    ktv_commit_dk_base;
                ktv_tag_wr_ptr_q <= ~ktv_tag_wr_ptr_q;
                if (ktv_commit_last) begin
                    ktv_dense_equivalent_issues <=
                        ktv_dense_equivalent_issues + TOKEN_GROUPS;
                    ktv_skipped_groups <= ktv_skipped_groups +
                        (TOKEN_GROUPS - ktv_commit_support_count);
                    if (ktv_commit_support_raw_empty)
                        ktv_zero_support_contexts <=
                            ktv_zero_support_contexts + 64'd1;
                end
            end

            // The producer cursor advances when its complete metadata enters
            // the request register.  The direct ablation aliases this event to
            // the original external request-pair completion.
            if (ktv_cursor_advance) begin
                if (ktv_issue_last) begin
                    ktv_group_q <= '0;
                    ktv_slot_q <= ~ktv_slot_q;
                    if (ENABLE_JOINT_SUPPORT_SKIP != 0)
                        ktv_support_mask_valid_q <= 1'b0;
                    if ((ktv_dk_base_q + 5'(A)) < dk_q) begin
                        ktv_dk_base_q <= ktv_dk_base_q + 5'(A);
                    end else begin
                        ktv_dk_base_q <= '0;
                        ktv_global_v_q <= ktv_global_v_q + 1'b1;
                        if (ktv_dv_local_q == (dv_q - 1'b1)) begin
                            ktv_dv_local_q <= '0;
                            if (ktv_head_q != HEADS - 1) begin
                                ktv_head_q <= ktv_head_q + 1'b1;
                                ktv_k_head_base_q <=
                                    ktv_k_head_base_q + dk_q;
                            end
                        end else begin
                            ktv_dv_local_q <= ktv_dv_local_q + 1'b1;
                        end
                        if (ktv_issue_run_last)
                            ktv_all_requests_q <= 1'b1;
                    end
                end else begin
                    ktv_group_q <= next_supported_group(
                        ktv_effective_support_mask, ktv_issue_group);
                end
            end
            if (ktv_response_pair_fire)
                ktv_tag_rd_ptr_q <= ~ktv_tag_rd_ptr_q;
            unique case ({ktv_request_pair_complete,
                          ktv_response_pair_fire})
                2'b10: ktv_tag_count_q <= ktv_tag_count_q + 1'b1;
                2'b01: ktv_tag_count_q <= ktv_tag_count_q - 1'b1;
                default: begin end
            endcase

            if (reduce_out_any_valid && !reduce_out_all_valid)
                fault_q <= 1'b1;
            if (ktv_result_fire) begin
                if (reduce_tag0[19]) begin
                    context_valid <= 1'b1;
                    context_global_v <= reduce_tag0[13:4];
                    context_dk_base <= reduce_tag0[18:14];
                    context_data <= ktv_final_word;
                    context_slices_written <=
                        context_slices_written + 64'd1;
                end else if (reduce_tag0[20]) begin
                    for (accel = 0; accel < A; accel = accel + 1)
                        ktv_acc_q[reduce_tag0[0]][accel] <=
                            reduce_out_sum[accel*SUM_W +: SUM_W];
                end else begin
                    for (accel = 0; accel < A; accel = accel + 1)
                        ktv_acc_q[reduce_tag0[0]][accel] <=
                            ktv_acc_q[reduce_tag0[0]][accel] +
                            reduce_out_sum[accel*SUM_W +: SUM_W];
                end
            end

            qctx_capture_pending_q <= q_req_fire;
            // Fixed head/tail elastic queue.  Removing the dynamic 2x1152
            // LUTRAM address eliminates the 1578-fanout write pointer and the
            // wide read-pointer mux from the reducer input boundary.
            unique case ({qctx_capture_pending_q,
                          qctx_response_pair_fire})
                2'b10: begin
                    qctx_fifo_count_q <= qctx_fifo_count_q + 1'b1;
                    if (qctx_fifo_count_q == 0) begin
                        qctx_rsp_slot_q <= qctx_pending_slot_q;
                        qctx_rsp_subissue_q <= qctx_pending_subissue_q;
                        qctx_rsp_batch_last_q <=
                            qctx_pending_batch_last_q;
                        qctx_rsp_global_last_q <=
                            qctx_pending_global_last_q;
                        qctx_rsp_output_base_q <=
                            qctx_pending_output_base_q;
                        qctx_rsp_position_q <= qctx_pending_position_q;
                    end else begin
                        qctx_tail_slot_q <= qctx_pending_slot_q;
                        qctx_tail_subissue_q <= qctx_pending_subissue_q;
                        qctx_tail_batch_last_q <=
                            qctx_pending_batch_last_q;
                        qctx_tail_global_last_q <=
                            qctx_pending_global_last_q;
                        qctx_tail_output_base_q <=
                            qctx_pending_output_base_q;
                        qctx_tail_position_q <= qctx_pending_position_q;
                    end
                end
                2'b01: begin
                    qctx_fifo_count_q <= qctx_fifo_count_q - 1'b1;
                    if (qctx_fifo_count_q == 2) begin
                        qctx_rsp_slot_q <= qctx_tail_slot_q;
                        qctx_rsp_subissue_q <= qctx_tail_subissue_q;
                        qctx_rsp_batch_last_q <= qctx_tail_batch_last_q;
                        qctx_rsp_global_last_q <= qctx_tail_global_last_q;
                        qctx_rsp_output_base_q <= qctx_tail_output_base_q;
                        qctx_rsp_position_q <= qctx_tail_position_q;
                    end
                end
                2'b11: begin
                    if (qctx_fifo_count_q == 1) begin
                        qctx_rsp_slot_q <= qctx_pending_slot_q;
                        qctx_rsp_subissue_q <= qctx_pending_subissue_q;
                        qctx_rsp_batch_last_q <=
                            qctx_pending_batch_last_q;
                        qctx_rsp_global_last_q <=
                            qctx_pending_global_last_q;
                        qctx_rsp_output_base_q <=
                            qctx_pending_output_base_q;
                        qctx_rsp_position_q <= qctx_pending_position_q;
                    end else begin
                        qctx_rsp_slot_q <= qctx_tail_slot_q;
                        qctx_rsp_subissue_q <= qctx_tail_subissue_q;
                        qctx_rsp_batch_last_q <= qctx_tail_batch_last_q;
                        qctx_rsp_global_last_q <= qctx_tail_global_last_q;
                        qctx_rsp_output_base_q <= qctx_tail_output_base_q;
                        qctx_rsp_position_q <= qctx_tail_position_q;
                        qctx_tail_slot_q <= qctx_pending_slot_q;
                        qctx_tail_subissue_q <= qctx_pending_subissue_q;
                        qctx_tail_batch_last_q <=
                            qctx_pending_batch_last_q;
                        qctx_tail_global_last_q <=
                            qctx_pending_global_last_q;
                        qctx_tail_output_base_q <=
                            qctx_pending_output_base_q;
                        qctx_tail_position_q <= qctx_pending_position_q;
                    end
                end
                default: begin end
            endcase

            for(integer slot=0;slot<QCTX_SLOTS;slot++)begin
                if(allocation_clear_q[slot])begin
                    slot_qctx_q[slot]<='0;slot_scaled_q[slot]<='0;slot_spike_q[slot]<='0;
                end
            end

            if (q_req_fire) begin
                qctx_pending_slot_q <= qctx_issue_slot_q;
                qctx_pending_subissue_q <= qctx_subissue_q;
                qctx_pending_batch_last_q <=
                    (qctx_subissue_q == qctx_last_subissue);
                qctx_pending_global_last_q <=
                    (qctx_subissue_q == qctx_last_subissue) &&
                    (qctx_position_q == POSITIONS - 1) &&
                    (({1'b0, qctx_tile_base_q} + qctx_tile_outputs) ==
                     {1'b0, channels_q});
                qctx_pending_output_base_q <= qctx_tile_base_q;
                qctx_pending_position_q <= qctx_position_q;

                if (qctx_subissue_q == 0) begin
                    slot_state_q[qctx_issue_slot_q] <= SLOT_RESERVED;
                    slot_position_q[qctx_issue_slot_q] <= qctx_position_q;
                    slot_output_base_q[qctx_issue_slot_q] <=
                        qctx_tile_base_q;
                    slot_mask_q[qctx_issue_slot_q] <=
                        low_mask24(qctx_tile_outputs);

                end

                if (qctx_subissue_q == qctx_last_subissue) begin
                    qctx_subissue_q <= '0;
                    qctx_issue_slot_q <= qctx_issue_slot_q + QCTX_SLOT_W'(1);
                    if (qctx_position_q == POSITIONS - 1) begin
                        qctx_position_q <= '0;
                        if ((ENABLE_CONTEXT_TILE_FUSION != 0) ||
                            (({1'b0, qctx_tile_base_q} +
                              qctx_tile_outputs) ==
                             {1'b0, channels_q})) begin
                            qctx_all_requests_q <= 1'b1;
                        end else begin
                            qctx_tile_base_q <= qctx_tile_base_q + 10'd24;
                        end
                    end else begin
                        qctx_position_q <= qctx_position_q + 1'b1;
                    end
                end else begin
                    qctx_subissue_q <= qctx_subissue_q + 1'b1;
                end
            end

            if (qctx_response_pair_fire && qctx_rsp_batch_last_q &&
                (qctx_rsp_position_q == POS_W'(POSITIONS - 1))) begin
                if (!qctx_rsp_global_last_q &&
                    (ENABLE_CONTEXT_TILE_FUSION != 0)) begin
                    // The final QCTX input has captured every live context
                    // scalar for this tile.  Reducer/output tail data no longer
                    // references the tile RAM, so KTV may immediately reuse it.
                    qctx_tile_base_q <= qctx_tile_base_q + 10'd24;
                    ktv_all_requests_q <= 1'b0;
                    ktv_k_sent_q <= 1'b0;
                    ktv_v_sent_q <= 1'b0;
                    ktv_group_q <= '0;
                    ktv_support_mask_valid_q <= 1'b0;
                    ktv_support_raw_empty_q <= 1'b0;
                end
            end

            if (qctx_result_fire) begin
                // One fixed source lane and destination slice per output.
                // Only the write enable depends on the tag. Preserve the
                // original reservation-clear < result-write priority.
                for (slot = 0; slot < QCTX_SLOTS; slot = slot + 1)
                    for (lane = 0; lane < PE_COUNT; lane = lane + 1)
                        if ((reduce_tag0[QCTX_SLOT_W-1:0] == QCTX_SLOT_W'(slot)) &&
                            (reduce_tag0[QCTX_SLOT_W+:3] == 3'(lane/A))) begin
                            slot_qctx_q[slot][lane*QCTX_W +: QCTX_W] <=
                                reduce_out_sum[(lane%A)*SUM_W +: QCTX_W];
                            slot_scaled_q[slot][lane*QCTX_W +: QCTX_W] <=
                                qctx_scaled_value[lane%A];
                            slot_spike_q[slot][lane*3 +: 3] <=
                                qctx_spike_value[lane%A];
                        end
                if (reduce_tag0[QCTX_SLOT_W+3])
                    slot_state_q[reduce_tag0[QCTX_SLOT_W-1:0]] <= SLOT_READY;
            end

            // One-entry elastic registered boundary.  Slot selection is
            // consumed internally; no high-fanout output_slot mux reaches an
            // OOC/production output port directly.
            if (output_slot_dequeue) begin
                if (!(qctx_slot_recycle_coissue && q_req_fire))
                    slot_state_q[output_slot_q] <= SLOT_FREE;
                output_slot_q <= output_slot_q + QCTX_SLOT_W'(1);
                out_valid_q <= 1'b1;
                out_position_q <= slot_position_q[output_slot_q];
                out_output_base_q <= slot_output_base_q[output_slot_q];
                out_pe_mask_q <= slot_mask_q[output_slot_q];
                out_qctx_q <= slot_qctx_q[output_slot_q];
                out_scaled_q <= slot_scaled_q[output_slot_q];
                out_spike_q <= slot_spike_q[output_slot_q];
            end else if (out_fire) begin
                out_valid_q <= 1'b0;
            end

            if (out_fire) begin
                output_batches <= output_batches + 64'd1;
                slot_scalar_count =
                    (out_pe_mask == {PE_COUNT{1'b1}}) ? 6'd24 : 6'd8;
                output_scalars <= output_scalars + slot_scalar_count;
            end

            case (1'b1)
                state_oh_q[B_ATTN_IDLE]: begin
                    if (start_fire) begin
                        fault_q <= 1'b0;
                        dk_q <= cfg_dk;
                        dv_q <= cfg_dv;
                        scale_num_q <= cfg_scale_num;
                        if (cfg_dv == 7'd64) begin
                            channels_q <= 10'd512;
                            dk_slices_q <= 3'(16/A);
                            expected_context_slices_q <= 13'd2048;
                        end else begin
                            channels_q <= 10'd768;
                            dk_slices_q <= 3'(24/A);
                            expected_context_slices_q <= 13'd4608;
                        end
                        ktv_head_q <= '0;
                        ktv_dv_local_q <= '0;
                        ktv_global_v_q <= '0;
                        ktv_k_head_base_q <= '0;
                        ktv_dk_base_q <= '0;
                        ktv_group_q <= '0;
                        ktv_slot_q <= 1'b0;
                        ktv_k_sent_q <= 1'b0;
                        ktv_v_sent_q <= 1'b0;
                        ktv_all_requests_q <= 1'b0;
                        ktv_tag_wr_ptr_q <= 1'b0;
                        ktv_tag_rd_ptr_q <= 1'b0;
                        ktv_tag_count_q <= '0;
                        ktv_support_mask_q <= {TOKEN_GROUPS{1'b1}};
                        ktv_support_mask_valid_q <= 1'b0;
                        ktv_support_raw_empty_q <= 1'b0;
                        qctx_tile_base_q <= '0;
                        qctx_position_q <= '0;
                        qctx_subissue_q <= '0;
                        qctx_issue_slot_q <= '0;
                        qctx_all_requests_q <= 1'b0;
                        qctx_capture_pending_q <= 1'b0;
                        qctx_fifo_count_q <= '0;
                        run_cycles <= '0;
                        ktv_cycles <= '0;
                        qctx_cycles <= '0;
                        ktv_issues <= '0;
                        ktv_dense_equivalent_issues <= '0;
                        ktv_skipped_groups <= '0;
                        ktv_zero_support_contexts <= '0;
                        ktv_support_prep_cycles <= '0;
                        qctx_issues <= '0;
                        reducer_lane_issues <= '0;
                        context_slices_written <= '0;
                        output_batches <= '0;
                        output_scalars <= '0;
                        ktv_ii1_streak_q <= '0;
                        qctx_ii1_streak_q <= '0;
                        ktv_max_ii1_streak <= '0;
                        qctx_max_ii1_streak <= '0;
                        slot_wait_cycles <= '0;
                        qctx_issue_bubbles <= '0;
                        output_slot_q <= '0;
                        out_valid_q <= 1'b0;
                        for (slot = 0; slot < QCTX_SLOTS; slot = slot + 1)
                            slot_state_q[slot] <= SLOT_FREE;
                    end
                end

                state_oh_q[B_ATTN_QCTX_INIT]: begin
                    qctx_position_q <= '0;
                    qctx_subissue_q <= '0;
                    qctx_all_requests_q <= 1'b0;
                    qctx_capture_pending_q <= 1'b0;
                    qctx_fifo_count_q <= '0;
                    if (ENABLE_CONTEXT_TILE_FUSION == 0) begin
                        qctx_tile_base_q <= '0;
                        qctx_issue_slot_q <= '0;
                        output_slot_q <= '0;
                        out_valid_q <= 1'b0;
                        for (slot = 0; slot < QCTX_SLOTS; slot = slot + 1)
                            slot_state_q[slot] <= SLOT_FREE;
                    end
                end

                state_oh_q[B_ATTN_DONE]: begin
                    done <= 1'b1;
                end

                default: begin end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n) begin
        if (!$onehot(state_oh_q))
            $fatal(1, "V5_ATTN_CORE_STATE_NOT_ONEHOT");
    end
    logic out_stalled_q;
    logic [POS_W+CHANNEL_W+PE_COUNT+PE_COUNT*QCTX_W*2+
           PE_COUNT*3-1:0] out_hold_q;
    logic start_stalled_q;
    logic [5+7+6-1:0] start_hold_q;
    logic k_req_stalled_q;
    logic v_req_stalled_q;
    logic [8+3:0] k_req_hold_q;
    logic [CHANNEL_W+3-1:0] v_req_hold_q;
    initial begin
        if (((A != 4) && (A != 8)) || (QCTX_SLOTS != 2 && QCTX_SLOTS != 4 && QCTX_SLOTS != 8) || (PE_COUNT != 24) || (LANES != 32) ||
            (HEADS != 8) || (POSITIONS != 196) || (MAX_DK != 24) ||
            (MAX_DV != 96) || (MAX_GLOBAL_V != 768) ||
            (TOKEN_GROUPS != 7) || (CONTEXT_W != 12) ||
            (QCTX_W < 19) || (SUM_W < 20) || (MAX_DK % A != 0) ||
            (PE_COUNT % A != 0) ||
            ((ENABLE_JOINT_SUPPORT_SKIP != 0) &&
             (ENABLE_JOINT_SUPPORT_SKIP != 1)) ||
            ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
             (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 1)) ||
            ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
             (ENABLE_JOINT_SUPPORT_SKIP == 0)) ||
            ((ENABLE_KTV_REQUEST_PIPELINE != 0) &&
             (ENABLE_KTV_REQUEST_PIPELINE != 1)) ||
            ((ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) &&
             (ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 1)) ||
            ((ENABLE_CONTEXT_TILE_FUSION != 0) &&
             (ENABLE_CONTEXT_TILE_FUSION != 1)))
            $fatal(1, "P24_ATTENTION_CORE_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            out_stalled_q <= 1'b0;
            out_hold_q <= '0;
            start_stalled_q <= 1'b0;
            start_hold_q <= '0;
            k_req_stalled_q <= 1'b0;
            v_req_stalled_q <= 1'b0;
            k_req_hold_q <= '0;
            v_req_hold_q <= '0;
        end else begin
            if (out_stalled_q &&
                ((!out_valid) ||
                 ({out_position, out_output_base, out_pe_mask, out_qctx,
                   out_scaled, out_spike} !== out_hold_q)))
                $fatal(1, "P24_ATTENTION_OUTPUT_STALL_UNSTABLE");
            out_stalled_q <= out_valid && !out_ready;
            if (out_valid && !out_ready)
                out_hold_q <= {out_position, out_output_base, out_pe_mask,
                               out_qctx, out_scaled, out_spike};

            if (start_stalled_q &&
                ({cfg_dk, cfg_dv, cfg_scale_num} !== start_hold_q))
                $fatal(1, "P24_ATTENTION_START_CHANGED_WHILE_STALLED");
            start_stalled_q <= start_valid && !start_ready;
            if (start_valid && !start_ready)
                start_hold_q <= {cfg_dk, cfg_dv, cfg_scale_num};

            if (k_req_stalled_q &&
                ((!k_req_valid) ||
                 ({k_req_channel_base, k_req_group} !== k_req_hold_q)))
                $fatal(1, "P24_ATTENTION_K_REQUEST_STALL_UNSTABLE");
            if (v_req_stalled_q &&
                ((!v_req_valid) ||
                 ({v_req_channel, v_req_group} !== v_req_hold_q)))
                $fatal(1, "P24_ATTENTION_V_REQUEST_STALL_UNSTABLE");
            k_req_stalled_q <= k_req_valid && !k_req_ready;
            v_req_stalled_q <= v_req_valid && !v_req_ready;
            if (k_req_valid && !k_req_ready)
                k_req_hold_q <= {k_req_channel_base, k_req_group};
            if (v_req_valid && !v_req_ready)
                v_req_hold_q <= {v_req_channel, v_req_group};
            if ((ENABLE_KTV_REQUEST_PIPELINE != 0) &&
                ktv_request_pair_complete && !ktv_req_stage_valid_q)
                $fatal(1, "P24_ATTENTION_KTV_PIPE_RETIRE_WITHOUT_VALID");
            if ((ENABLE_KTV_REQUEST_PIPELINE != 0) &&
                ktv_req_stage_load && ktv_req_stage_valid_q &&
                !ktv_request_pair_complete)
                $fatal(1, "P24_ATTENTION_KTV_PIPE_OVERWRITE");

            if (reduce_out_any_valid && !reduce_out_all_valid)
                $fatal(1, "P24_ATTENTION_REDUCER_VALID_DIVERGENCE");
            if (ktv_response_pair_fire && (state_q == S_QCTX))
                $fatal(1, "P24_ATTENTION_KTV_RESPONSE_IN_QCTX");
            if (qctx_response_pair_fire &&
                ((q_rsp_lane_valid != 24'h00ffff) &&
                 (q_rsp_lane_valid != 24'hffffff)))
                $fatal(1, "P24_ATTENTION_Q_LANE_MASK");
            if (qctx_result_fire)
                for (integer sim_accel = 0; sim_accel < A;
                     sim_accel = sim_accel + 1)
                    if (reduce_out_sum[sim_accel*SUM_W +: SUM_W] >=
                        (1 << QCTX_W))
                        $fatal(1,
                            "P24_ATTENTION_QCTX_OVERFLOW accel=%0d",
                            sim_accel);
            if (context_valid && (context_dk_base[LOG_A-1:0] != 0))
                $fatal(1, "P24_ATTENTION_CONTEXT_SLICE_ALIGNMENT");
            if (q_req_fire &&
                (head_for_global_v(qctx_issue_global_base, dv_q) !=
                 head_for_global_v(qctx_issue_global_base + CHANNEL_W'(A-1), dv_q)))
                $fatal(1, "P24_ATTENTION_QCTX_SUBISSUE_CROSSES_HEAD");
            if ((ENABLE_CONTEXT_TILE_FUSION != 0) &&
                ktv_result_fire && reduce_tag0[19] &&
                (reduce_tag0[23:21] >= CONTEXT_TILE_GROUPS))
                $fatal(1, "P24_ATTENTION_TILE_CONTEXT_ADDRESS");
            if ((ENABLE_JOINT_SUPPORT_SKIP != 0) &&
                (k_req_valid || v_req_valid) &&
                !ktv_support_mask_valid_q &&
                (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS == 0) &&
                (ENABLE_KTV_REQUEST_PIPELINE == 0))
                $fatal(1, "P24_ATTENTION_UNREGISTERED_SUPPORT_REQUEST");
            if (done && (fault || busy || out_valid))
                $fatal(1, "P24_ATTENTION_INVALID_DONE");
            if (legacy_ddr_requests != 0)
                $fatal(1, "P24_ATTENTION_LEGACY_DDR_NONZERO");
        end
    end
    // synthesis translate_on
`endif
endmodule
