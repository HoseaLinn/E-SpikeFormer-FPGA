`timescale 1ns/1ps

// Production-intent compact-weight refill transport.
//
// This module is the descriptor-planning and AXI64 transport half of
// v5_p24_compact_weight_refill_engine.  It deliberately owns no staged or
// active tile memory.  A shared replay fabric can therefore connect this
// single reader to the currently selected core's staged-buffer endpoint
// without duplicating the AXI planner/reader.
//
// One accepted descriptor emits, in order:
//   1. one stage_begin ready/valid transfer;
//   2. output_count*group_count*5 compact-weight AXI64 beats;
//   3. ceil(output_count/2) compact-bias AXI64 beats.
//
// stage_weight_last and stage_bias_last identify the end of the complete
// logical command, not an individual physical AXI burst.  The leaf reader may
// split commands at MAX_BURST_BEATS and 4 KiB boundaries.  Descriptor beat
// planning, 65-bit exclusive-end address calculation, and validation remain
// separate registered states; do not combine them into the ingress path.
module v5_p24_compact_weight_refill_frontend #(
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer MAX_GROUPS = 72,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer MAX_OUTSTANDING_BURSTS = 1,
    parameter integer COUNT_W = 16,
    parameter integer TILE_TAG_W = 16,
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer OUTPUT_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic refill_begin_valid,
    output logic refill_begin_ready,
    input  logic [63:0] refill_weight_addr,
    input  logic [63:0] refill_bias_addr,
    input  logic [GROUP_COUNT_W-1:0] refill_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] refill_output_count,
    input  logic [TILE_TAG_W-1:0] refill_tile_tag,

    output logic refill_active,
    output logic refill_done,
    output logic [2:0] refill_phase,
    output logic [COUNT_W-1:0] current_weight_beats,
    output logic [COUNT_W-1:0] current_bias_beats,

    output logic stage_begin_valid,
    input  logic stage_begin_ready,
    output logic [GROUP_COUNT_W-1:0] stage_begin_group_count,
    output logic [OUTPUT_COUNT_W-1:0] stage_begin_output_count,
    output logic [TILE_TAG_W-1:0] stage_begin_tile_tag,

    output logic stage_weight_valid,
    input  logic stage_weight_ready,
    output logic [63:0] stage_weight_data,
    output logic stage_weight_last,

    output logic stage_bias_valid,
    input  logic stage_bias_ready,
    output logic [63:0] stage_bias_data,
    output logic stage_bias_last,

    // stage_done is the endpoint's one-cycle completion pulse.  It is latched
    // because it normally coincides with the final bias transfer, one cycle
    // before this controller enters S_WAIT_STAGE.  staged_ready is the held
    // validity level.  Both are required before refill_done is emitted.
    input  logic stage_done,
    input  logic staged_ready,
    input  logic stage_protocol_fault,

    output logic fault,
    output logic reader_fault,

    output logic [63:0] refills_accepted,
    output logic [63:0] refills_completed,
    output logic [63:0] weight_commands_completed,
    output logic [63:0] bias_commands_completed,
    output logic [63:0] reader_commands_accepted,
    output logic [63:0] reader_bursts_issued,
    output logic [63:0] reader_beats_forwarded,
    output logic [63:0] reader_output_backpressure_cycles,
    output logic [63:0] reader_descriptor_plan_cycles,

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
);
    localparam integer AXI_BEAT_W = 64;
    localparam integer WEIGHT_W = LANES * BW_W;
    localparam integer WEIGHT_STRIPES = WEIGHT_W / AXI_BEAT_W;
    localparam logic [64:0] AXI_ADDRESS_LIMIT =
        (65'd1 << AXI_ADDR_W);

    typedef enum logic [3:0] {
        S_IDLE          = 4'd0,
        S_DESC_BEATS    = 4'd1,
        S_DESC_RANGE    = 4'd2,
        S_DESC_CHECK    = 4'd3,
        S_STAGE_BEGIN   = 4'd4,
        S_WEIGHT_CMD    = 4'd5,
        S_WEIGHT_STREAM = 4'd6,
        S_BIAS_CMD      = 4'd7,
        S_BIAS_STREAM   = 4'd8,
        S_WAIT_STAGE    = 4'd9,
        S_BIAS_DRAIN    = 4'd10,
        S_FAULT         = 4'd15
    } refill_state_t;

    (* fsm_encoding = "one_hot" *)
    refill_state_t state_q;

    logic [63:0] weight_addr_q;
    logic [63:0] bias_addr_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    logic [OUTPUT_COUNT_W-1:0] output_count_q;
    logic [TILE_TAG_W-1:0] tile_tag_q;
    logic [COUNT_W-1:0] weight_beats_q;
    logic [COUNT_W-1:0] bias_beats_q;
    logic bias_cmd_pending_q;
    logic [COUNT_W-1:0] begin_weight_beats;
    logic [COUNT_W-1:0] begin_bias_beats;
    logic [64:0] weight_end_exclusive_q;
    logic [64:0] bias_end_exclusive_q;
    logic refill_geometry_ok;
    logic controller_fault_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 8 *)
    logic refill_active_q;
    logic stage_done_seen_q;
    logic refill_begin_fire;

    logic reader_cmd_valid;
    logic reader_cmd_ready;
    logic [63:0] reader_cmd_addr;
    logic [COUNT_W-1:0] reader_cmd_beats;
    logic reader_beat_valid;
    logic reader_beat_ready;
    logic [63:0] reader_beat_data;
    logic reader_beat_last;
    logic [COUNT_W-1:0] reader_beat_index;
    logic reader_beat_error;
    logic reader_busy;
    logic reader_done;

    // The shared staged-buffer endpoint withdraws its public weight/bias
    // READY combinationally on the first visible fabric fault.  Feeding those
    // READY signals directly back into the AXI reader made that fail-stop path
    // cross the reader, owner and global control hierarchy.  This two-entry,
    // non-bypass queue terminates the feedback with registered input credit.
    // The phase tag travels with every beat so a pending final weight beat may
    // drain while the bias command starts without relaxing weight-before-bias
    // ordering.  Two entries retain one beat/cycle throughput until full.
    (* ram_style = "registers", shreg_extract = "no" *)
    logic [65:0] stream_fifo_payload_q [0:1];
    logic stream_fifo_wr_ptr_q;
    logic stream_fifo_rd_ptr_q;
    logic [1:0] stream_fifo_count_q;
    logic [1:0] stream_fifo_count_next;
    (* keep = "true", max_fanout = 8 *)
    logic stream_fifo_s_ready_q;
    logic stream_fifo_push;
    logic stream_fifo_pop;
    logic stream_fifo_m_valid;
    logic stream_fifo_head_is_bias;
    logic stream_fifo_head_last;
    logic [63:0] stream_fifo_head_data;
    logic bias_final_pop;

    assign begin_weight_beats =
        COUNT_W'(output_count_q) *
        COUNT_W'(group_count_q) * COUNT_W'(WEIGHT_STRIPES);
    assign begin_bias_beats =
        (COUNT_W'(output_count_q) + COUNT_W'(1)) >> 1;
    assign refill_geometry_ok =
        (group_count_q != 0) &&
        (group_count_q <= MAX_GROUPS) &&
        (output_count_q != 0) &&
        (output_count_q <= PE_COUNT) &&
        (weight_addr_q[2:0] == 0) &&
        (bias_addr_q[2:0] == 0) &&
        (weight_beats_q != 0) && (bias_beats_q != 0) &&
        (weight_end_exclusive_q <= AXI_ADDRESS_LIMIT) &&
        (bias_end_exclusive_q <= AXI_ADDRESS_LIMIT);

    assign fault = controller_fault_q || reader_fault ||
                   stage_protocol_fault;
    assign refill_active = refill_active_q;
    assign current_weight_beats = weight_beats_q;
    assign current_bias_beats = bias_beats_q;

    always_comb begin
        unique case (state_q)
            S_IDLE:          refill_phase = 3'd0;
            S_DESC_BEATS,
            S_DESC_RANGE,
            S_DESC_CHECK:    refill_phase = 3'd1;
            S_STAGE_BEGIN:   refill_phase = 3'd2;
            S_WEIGHT_CMD:    refill_phase = 3'd3;
            S_WEIGHT_STREAM: refill_phase = 3'd4;
            S_BIAS_CMD:      refill_phase = 3'd5;
            S_BIAS_STREAM,
            S_BIAS_DRAIN:    refill_phase = 3'd6;
            default:         refill_phase = 3'd7;
        endcase
    end

    // The descriptor boundary is an independent elastic boundary.  Once a
    // descriptor is captured, S_STAGE_BEGIN holds its metadata until the
    // shared fabric accepts stage_begin.  Coupling this look-ahead ready to
    // stage_begin_ready lets a downstream phase-local credit change which
    // descriptor is presented by a two-entry upstream FIFO.
    assign refill_begin_ready = rst_n && !clear &&
                                (state_q == S_IDLE) && !fault;
    assign refill_begin_fire = refill_begin_valid && refill_begin_ready;

    assign stage_begin_valid = (state_q == S_STAGE_BEGIN) && !fault;
    assign stage_begin_group_count = group_count_q;
    assign stage_begin_output_count = output_count_q;
    assign stage_begin_tile_tag = tile_tag_q;

    assign stream_fifo_m_valid = (stream_fifo_count_q != 2'd0);
    assign stream_fifo_head_is_bias =
        stream_fifo_payload_q[stream_fifo_rd_ptr_q][65];
    assign stream_fifo_head_last =
        stream_fifo_payload_q[stream_fifo_rd_ptr_q][64];
    assign stream_fifo_head_data =
        stream_fifo_payload_q[stream_fifo_rd_ptr_q][63:0];

    assign stage_weight_valid = stream_fifo_m_valid &&
                                !stream_fifo_head_is_bias && !fault;
    assign stage_weight_data = stream_fifo_head_data;
    assign stage_weight_last = stream_fifo_head_last;
    assign stage_bias_valid = stream_fifo_m_valid &&
                              stream_fifo_head_is_bias && !fault;
    assign stage_bias_data = stream_fifo_head_data;
    assign stage_bias_last = stream_fifo_head_last;

    always_comb begin
        reader_cmd_valid = 1'b0;
        reader_cmd_addr = '0;
        reader_cmd_beats = '0;
        if (state_q == S_WEIGHT_CMD) begin
            reader_cmd_valid = 1'b1;
            reader_cmd_addr = weight_addr_q;
            reader_cmd_beats = weight_beats_q;
        end else if (((state_q == S_WEIGHT_STREAM) && bias_cmd_pending_q) ||
                     (state_q == S_BIAS_CMD)) begin
            reader_cmd_valid = 1'b1;
            reader_cmd_addr = bias_addr_q;
            reader_cmd_beats = bias_beats_q;
        end
    end

    // Downstream stage READY is deliberately absent from reader_beat_ready.
    // Only registered FIFO credit and local phase/fault state reach the AXI
    // reader, while raw fabric fail-stop remains on the public stage READY.
    assign reader_beat_ready = stream_fifo_s_ready_q && !fault &&
        ((state_q == S_WEIGHT_STREAM) || (state_q == S_BIAS_STREAM));
    assign stream_fifo_push = reader_beat_valid && reader_beat_ready;
    assign stream_fifo_pop =
        (stage_weight_valid && stage_weight_ready) ||
        (stage_bias_valid && stage_bias_ready);
    assign bias_final_pop = stream_fifo_pop && stream_fifo_head_is_bias &&
                            stream_fifo_head_last;

    always_comb begin
        stream_fifo_count_next = stream_fifo_count_q;
        unique case ({stream_fifo_push, stream_fifo_pop})
            2'b10: stream_fifo_count_next = stream_fifo_count_q + 2'd1;
            2'b01: stream_fifo_count_next = stream_fifo_count_q - 2'd1;
            default: stream_fifo_count_next = stream_fifo_count_q;
        endcase
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stream_fifo_wr_ptr_q <= 1'b0;
            stream_fifo_rd_ptr_q <= 1'b0;
            stream_fifo_count_q <= 2'd0;
            stream_fifo_s_ready_q <= 1'b1;
        end else begin
            // Occupancy authenticates the payload.  Pre-capturing a writable
            // slot keeps reader VALID/fault out of every payload-bit CE cone.
            if (stream_fifo_s_ready_q)
                stream_fifo_payload_q[stream_fifo_wr_ptr_q] <= {
                    (state_q == S_BIAS_STREAM), reader_beat_last,
                    reader_beat_data
                };
            if (stream_fifo_push)
                stream_fifo_wr_ptr_q <= ~stream_fifo_wr_ptr_q;
            if (stream_fifo_pop)
                stream_fifo_rd_ptr_q <= ~stream_fifo_rd_ptr_q;
            stream_fifo_count_q <= stream_fifo_count_next;
            // A full queue that pops restores upstream credit on the following
            // cycle, intentionally preventing a downstream READY bypass.
            stream_fifo_s_ready_q <=
                (stream_fifo_count_next != 2'd2);
        end
    end

    always_ff @(posedge clk) begin
        refill_done <= 1'b0;
        if (!rst_n || clear) begin
            state_q <= S_IDLE;
            refill_active_q <= 1'b0;
            weight_addr_q <= '0;
            bias_addr_q <= '0;
            group_count_q <= '0;
            output_count_q <= '0;
            tile_tag_q <= '0;
            weight_beats_q <= '0;
            bias_beats_q <= '0;
            bias_cmd_pending_q <= 1'b0;
            weight_end_exclusive_q <= '0;
            bias_end_exclusive_q <= '0;
            controller_fault_q <= 1'b0;
            stage_done_seen_q <= 1'b0;
            refills_accepted <= 64'd0;
            refills_completed <= 64'd0;
            weight_commands_completed <= 64'd0;
            bias_commands_completed <= 64'd0;
        end else begin
            if (refill_active && stage_done)
                stage_done_seen_q <= 1'b1;

            if (reader_fault || stage_protocol_fault) begin
                controller_fault_q <= 1'b1;
                state_q <= S_FAULT;
                refill_active_q <= 1'b0;
            end else begin
                unique case (state_q)
                    S_IDLE: begin
                        if (refill_begin_fire) begin
                            weight_addr_q <= refill_weight_addr;
                            bias_addr_q <= refill_bias_addr;
                            group_count_q <= refill_group_count;
                            output_count_q <= refill_output_count;
                            tile_tag_q <= refill_tile_tag;
                            stage_done_seen_q <= 1'b0;
                            state_q <= S_DESC_BEATS;
                            refill_active_q <= 1'b1;
                        end
                    end

                    S_DESC_BEATS: begin
                        weight_beats_q <= begin_weight_beats;
                        bias_beats_q <= begin_bias_beats;
                        state_q <= S_DESC_RANGE;
                    end

                    S_DESC_RANGE: begin
                        weight_end_exclusive_q <= {1'b0, weight_addr_q} +
                            (65'(weight_beats_q) << 3);
                        bias_end_exclusive_q <= {1'b0, bias_addr_q} +
                            (65'(bias_beats_q) << 3);
                        state_q <= S_DESC_CHECK;
                    end

                    S_DESC_CHECK: begin
                        if (!refill_geometry_ok) begin
                            controller_fault_q <= 1'b1;
                            state_q <= S_FAULT;
                            refill_active_q <= 1'b0;
                        end else begin
                            refills_accepted <= refills_accepted + 64'd1;
                            state_q <= S_STAGE_BEGIN;
                        end
                    end

                    S_STAGE_BEGIN: begin
                        if (stage_begin_valid && stage_begin_ready)
                            state_q <= S_WEIGHT_CMD;
                    end

                    S_WEIGHT_CMD: begin
                        if (reader_cmd_valid && reader_cmd_ready) begin
                            bias_cmd_pending_q <= 1'b1;
                            state_q <= S_WEIGHT_STREAM;
                        end
                    end

                    S_WEIGHT_STREAM: begin
                        if (bias_cmd_pending_q && reader_cmd_valid &&
                            reader_cmd_ready)
                            bias_cmd_pending_q <= 1'b0;
                        if (reader_done) begin
                            weight_commands_completed <=
                                weight_commands_completed + 64'd1;
                            if (!bias_cmd_pending_q ||
                                (reader_cmd_valid && reader_cmd_ready))
                                state_q <= S_BIAS_STREAM;
                            else
                                state_q <= S_BIAS_CMD;
                        end
                    end

                    S_BIAS_CMD: begin
                        if (reader_cmd_valid && reader_cmd_ready) begin
                            bias_cmd_pending_q <= 1'b0;
                            state_q <= S_BIAS_STREAM;
                        end
                    end

                    S_BIAS_STREAM: begin
                        if (reader_done) begin
                            bias_commands_completed <=
                                bias_commands_completed + 64'd1;
                            // reader_done means the final AXI beat entered the
                            // local queue.  Publish the wait-stage boundary only
                            // after the tagged final bias beat actually reaches
                            // the staged buffer.  With no backpressure that pop
                            // is concurrent with reader_done, adding no cycle.
                            if (bias_final_pop)
                                state_q <= S_WAIT_STAGE;
                            else
                                state_q <= S_BIAS_DRAIN;
                        end
                    end

                    S_BIAS_DRAIN: begin
                        if (bias_final_pop)
                            state_q <= S_WAIT_STAGE;
                        end

                    S_WAIT_STAGE: begin
                        if (staged_ready &&
                            (stage_done_seen_q || stage_done)) begin
                            refill_done <= 1'b1;
                            refills_completed <= refills_completed + 64'd1;
                            state_q <= S_IDLE;
                            refill_active_q <= 1'b0;
                        end
                    end

                    default: begin
                        controller_fault_q <= 1'b1;
                        state_q <= S_FAULT;
                        refill_active_q <= 1'b0;
                    end
                endcase
            end
        end
    end

    v8_bitplane_axi_reader #(
        .DOMAIN(1),
        .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_BURST_BEATS(MAX_BURST_BEATS),
        .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS),
        .COUNT_W(COUNT_W)
    ) u_reader (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear),
        .cmd_valid(reader_cmd_valid),
        .cmd_ready(reader_cmd_ready),
        .cmd_addr(reader_cmd_addr),
        .cmd_beats(reader_cmd_beats),
        .beat_valid(reader_beat_valid),
        .beat_ready(reader_beat_ready),
        .beat_data(reader_beat_data),
        .beat_last(reader_beat_last),
        .beat_index(reader_beat_index),
        .beat_error(reader_beat_error),
        .busy(reader_busy),
        .done(reader_done),
        .fault(reader_fault),
        .commands_accepted(reader_commands_accepted),
        .bursts_issued(reader_bursts_issued),
        .beats_forwarded(reader_beats_forwarded),
        .output_backpressure_cycles(
            reader_output_backpressure_cycles),
        .descriptor_plan_cycles(reader_descriptor_plan_cycles),
        .m_axi_araddr(m_axi_araddr),
        .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata),
        .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid),
        .m_axi_rlast(m_axi_rlast),
        .m_axi_rready(m_axi_rready)
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((PE_COUNT != 24) || (LANES != 32) || (BW_W != 10) ||
            (MAX_GROUPS < 1) || (MAX_GROUPS > 128) ||
            (WEIGHT_STRIPES != 5))
            $fatal(1, "P24 refill frontend parameter contract changed");
        if (COUNT_W <
            $clog2(PE_COUNT*MAX_GROUPS*WEIGHT_STRIPES + 1))
            $fatal(1,
                "P24 refill frontend COUNT_W cannot hold max tile beats");
    end

    logic held_cmd_q;
    logic [63:0] held_cmd_addr_q;
    logic [COUNT_W-1:0] held_cmd_beats_q;

    always_ff @(posedge clk) begin
        if (rst_n && clear && (state_q != S_IDLE || reader_busy))
            $fatal(1, "P24_REFILL_FRONTEND_CLEAR_WHILE_ACTIVE");
        if (!rst_n || clear) begin
            held_cmd_q <= 1'b0;
            held_cmd_addr_q <= '0;
            held_cmd_beats_q <= '0;
        end else begin
            if (held_cmd_q &&
                (!reader_cmd_valid ||
                 (reader_cmd_addr != held_cmd_addr_q) ||
                 (reader_cmd_beats != held_cmd_beats_q)))
                $fatal(1,
                    "P24_REFILL_FRONTEND_COMMAND_CHANGED_UNDER_BACKPRESSURE");
            held_cmd_q <= reader_cmd_valid && !reader_cmd_ready;
            held_cmd_addr_q <= reader_cmd_addr;
            held_cmd_beats_q <= reader_cmd_beats;

            if (reader_beat_valid &&
                (state_q != S_WEIGHT_STREAM) &&
                (state_q != S_BIAS_STREAM))
                $fatal(1, "P24_REFILL_FRONTEND_BEAT_OUTSIDE_STREAM_PHASE");
            if (refill_done && (!staged_ready || fault ||
                                !(stage_done_seen_q || stage_done)))
                $fatal(1,
                    "P24_REFILL_FRONTEND_DONE_WITHOUT_VALID_STAGED_TILE");
            if (stage_done && (state_q != S_BIAS_STREAM) &&
                (state_q != S_BIAS_DRAIN) &&
                (state_q != S_WAIT_STAGE))
                $fatal(1, "P24_REFILL_FRONTEND_STAGE_DONE_IN_WRONG_PHASE");
            if (refill_active !== ((state_q != S_IDLE) && (state_q != S_FAULT)))
                $fatal(1, "P24_REFILL_FRONTEND_ACTIVE_SHADOW_MISMATCH");
            if (stream_fifo_count_q > 2)
                $fatal(1, "P24_REFILL_FRONTEND_STREAM_FIFO_OVERFLOW");
            if (stream_fifo_s_ready_q !=
                (stream_fifo_count_q != 2'd2))
                $fatal(1,
                    "P24_REFILL_FRONTEND_STREAM_FIFO_CREDIT_MISMATCH");
            if (refill_done && (stream_fifo_count_q != 0))
                $fatal(1,
                    "P24_REFILL_FRONTEND_DONE_WITH_BUFFERED_STREAM_BEAT");
            if (stream_fifo_m_valid && stream_fifo_head_is_bias &&
                (state_q == S_WEIGHT_STREAM))
                $fatal(1,
                    "P24_REFILL_FRONTEND_BIAS_BEFORE_WEIGHT_READER_DONE");
            if (stream_fifo_m_valid && !stream_fifo_head_is_bias &&
                ((state_q == S_WAIT_STAGE) ||
                 ((state_q == S_BIAS_DRAIN) &&
                  !(stream_fifo_head_last && (stream_fifo_count_q == 2'd2)))))
                $fatal(1,
                    "P24_REFILL_FRONTEND_WEIGHT_AFTER_BIAS_READER_DONE");
        end
    end
    // synthesis translate_on
`endif
endmodule
