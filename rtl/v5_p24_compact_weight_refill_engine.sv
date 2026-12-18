`timescale 1ns/1ps

// Single-reader refill controller for the compact P24 weight tile.
//
// One accepted refill descriptor creates exactly two logical AXI64 read
// commands.  The complete compact-weight command is issued first and streams
// directly into the five-stripe staged BRAM.  The compact-bias command follows
// and streams directly into the 24x32 staged bias store.  The AXI reader may
// split either logical command at MAX_BURST_BEATS and 4 KiB boundaries; its
// beat_last remains logical-command TLAST and is therefore passed through
// unchanged to the staged buffer.
//
// Only the next-tile staging memory is written during refill.  The staged
// buffer deliberately keeps active-tile replay independent, so this controller
// can refill the next descriptor while the current tile is being replayed.
// `clear` is a transaction-boundary operation and must not be asserted during
// refill, copy, or a held replay response; simulation assertions enforce this
// integration contract.
module v5_p24_compact_weight_refill_engine #(
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 32,
    parameter integer MAX_GROUPS = 72,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer COUNT_W = 16,
    parameter integer TILE_TAG_W = 16,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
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

    input  logic activate_valid,
    output logic activate_ready,
    output logic copy_active,
    output logic copy_done,
    output logic staged_ready,

    input  logic replay_req_valid,
    output logic replay_req_ready,
    input  logic [GROUP_ADDR_W-1:0] replay_req_group,
    output logic replay_rsp_valid,
    input  logic replay_rsp_ready,
    output logic [PE_COUNT*LANES*BW_W-1:0] replay_rsp_weight,
    output logic [PE_COUNT*BW_BIAS-1:0] replay_rsp_bias,
    output logic [PE_COUNT-1:0] replay_rsp_pe_mask,
    output logic [GROUP_ADDR_W-1:0] replay_rsp_group,
    output logic replay_rsp_last_group,
    output logic [TILE_TAG_W-1:0] replay_rsp_tile_tag,

    output logic active_valid,
    output logic [PE_COUNT-1:0] active_pe_mask,
    output logic [GROUP_COUNT_W-1:0] active_group_count,
    output logic [TILE_TAG_W-1:0] active_tile_tag,

    output logic fault,
    output logic reader_fault,
    output logic buffer_protocol_fault,

    output logic [63:0] refills_accepted,
    output logic [63:0] refills_completed,
    output logic [63:0] weight_commands_completed,
    output logic [63:0] bias_commands_completed,
    output logic [63:0] reader_commands_accepted,
    output logic [63:0] reader_bursts_issued,
    output logic [63:0] reader_beats_forwarded,
    output logic [63:0] reader_output_backpressure_cycles,
    output logic [63:0] reader_descriptor_plan_cycles,
    output logic [63:0] staged_weight_beats,
    output logic [63:0] staged_bias_beats,
    output logic [63:0] staged_weight_records,
    output logic [63:0] copied_records,
    output logic [63:0] conservative_copy_cycles,
    output logic [63:0] replay_requests,
    output logic [63:0] replay_backpressure_cycles,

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

    // Descriptor validation is deliberately pipelined.  In particular, do
    // not collapse the beat-count multiply, 65-bit end-address add and range
    // compare back into the ingress handshake: that path was 6.187 ns after
    // route on XC7Z035 and prevented a genuine 200 MHz implementation.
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
        S_FAULT         = 4'd15
    } refill_state_t;

    refill_state_t state_q;

    logic [63:0] weight_addr_q;
    logic [63:0] bias_addr_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    logic [OUTPUT_COUNT_W-1:0] output_count_q;
    logic [TILE_TAG_W-1:0] tile_tag_q;
    logic [COUNT_W-1:0] weight_beats_q;
    logic [COUNT_W-1:0] bias_beats_q;
    logic [COUNT_W-1:0] begin_weight_beats;
    logic [COUNT_W-1:0] begin_bias_beats;
    logic refill_geometry_ok;
    logic [64:0] weight_end_exclusive_q;
    logic [64:0] bias_end_exclusive_q;
    localparam logic [64:0] AXI_ADDRESS_LIMIT =
        (65'd1 << AXI_ADDR_W);

    logic controller_fault_q;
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

    logic buffer_stage_begin_valid;
    logic buffer_stage_begin_ready;
    logic buffer_stage_weight_valid;
    logic buffer_stage_weight_ready;
    logic buffer_stage_bias_valid;
    logic buffer_stage_bias_ready;
    logic buffer_stage_done;
    logic buffer_stage_active;
    logic buffer_activate_valid;
    logic buffer_activate_ready;
    logic [2:0] unused_weight_beat_lane;
    logic [OUTPUT_COUNT_W-1:0] unused_weight_output_cursor;
    logic [GROUP_ADDR_W-1:0] unused_weight_group_cursor;
    logic [OUTPUT_COUNT_W-1:0] unused_bias_pair_cursor;
    logic unused_tail_replay_req_ready;
    logic unused_tail_replay_rsp_valid;
    logic [8*LANES*BW_W-1:0] unused_tail_replay_rsp_weight;
    logic [8*BW_BIAS-1:0] unused_tail_replay_rsp_bias;
    logic [7:0] unused_tail_replay_rsp_pe_mask;
    logic [GROUP_ADDR_W-1:0] unused_tail_replay_rsp_group;
    logic unused_tail_replay_rsp_last_group;
    logic [TILE_TAG_W-1:0] unused_tail_replay_rsp_tile_tag;
    logic unused_tail_active_valid;
    logic [GROUP_COUNT_W-1:0] unused_tail_active_group_count;
    logic [TILE_TAG_W-1:0] unused_tail_active_tile_tag;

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
                   buffer_protocol_fault;
    // Preserve the original three-bit observability interface while keeping
    // all descriptor planning states distinct internally.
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
            S_BIAS_STREAM:   refill_phase = 3'd6;
            default:         refill_phase = 3'd7;
        endcase
    end
    assign refill_active = (state_q != S_IDLE) && (state_q != S_FAULT);
    assign current_weight_beats = weight_beats_q;
    assign current_bias_beats = bias_beats_q;

    assign refill_begin_ready = rst_n && !clear &&
                                (state_q == S_IDLE) && !fault &&
                                buffer_stage_begin_ready;
    assign refill_begin_fire = refill_begin_valid && refill_begin_ready;
    assign buffer_stage_begin_valid = (state_q == S_STAGE_BEGIN) && !fault;
    // Activation is a conventional ready/valid channel.  A held valid is
    // harmless under backpressure, while any reader/buffer fault masks both
    // sides so a partially received tile can never become active.
    assign activate_ready = rst_n && !clear &&
                            buffer_activate_ready && !fault;
    assign buffer_activate_valid = rst_n && !clear &&
                                   activate_valid && !fault;

    always_comb begin
        reader_cmd_valid = 1'b0;
        reader_cmd_addr = '0;
        reader_cmd_beats = '0;
        if (state_q == S_WEIGHT_CMD) begin
            reader_cmd_valid = 1'b1;
            reader_cmd_addr = weight_addr_q;
            reader_cmd_beats = weight_beats_q;
        end else if (state_q == S_BIAS_CMD) begin
            reader_cmd_valid = 1'b1;
            reader_cmd_addr = bias_addr_q;
            reader_cmd_beats = bias_beats_q;
        end
    end

    assign buffer_stage_weight_valid = reader_beat_valid &&
                                       (state_q == S_WEIGHT_STREAM);
    assign buffer_stage_bias_valid = reader_beat_valid &&
                                     (state_q == S_BIAS_STREAM);
    always_comb begin
        reader_beat_ready = 1'b0;
        if (state_q == S_WEIGHT_STREAM)
            reader_beat_ready = buffer_stage_weight_ready;
        else if (state_q == S_BIAS_STREAM)
            reader_beat_ready = buffer_stage_bias_ready;
    end

    always_ff @(posedge clk) begin
        refill_done <= 1'b0;
        if (!rst_n || clear) begin
            state_q <= S_IDLE;
            weight_addr_q <= '0;
            bias_addr_q <= '0;
            group_count_q <= '0;
            output_count_q <= '0;
            tile_tag_q <= '0;
            weight_beats_q <= '0;
            bias_beats_q <= '0;
            weight_end_exclusive_q <= '0;
            bias_end_exclusive_q <= '0;
            controller_fault_q <= 1'b0;
            refills_accepted <= 64'd0;
            refills_completed <= 64'd0;
            weight_commands_completed <= 64'd0;
            bias_commands_completed <= 64'd0;
        end else begin
            if (reader_fault || buffer_protocol_fault) begin
                controller_fault_q <= 1'b1;
                state_q <= S_FAULT;
            end else begin
                unique case (state_q)
                    S_IDLE: begin
                        if (refill_begin_fire) begin
                            // Only register ingress fields here.  Geometry is
                            // planned and checked in three subsequent cycles.
                            weight_addr_q <= refill_weight_addr;
                            bias_addr_q <= refill_bias_addr;
                            group_count_q <= refill_group_count;
                            output_count_q <= refill_output_count;
                            tile_tag_q <= refill_tile_tag;
                            state_q <= S_DESC_BEATS;
                        end
                    end

                    S_DESC_BEATS: begin
                        // Registered result of the count multiply.
                        weight_beats_q <= begin_weight_beats;
                        bias_beats_q <= begin_bias_beats;
                        state_q <= S_DESC_RANGE;
                    end

                    S_DESC_RANGE: begin
                        // The wide address additions have their own stage.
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
                        end else begin
                            refills_accepted <= refills_accepted + 64'd1;
                            state_q <= S_STAGE_BEGIN;
                        end
                    end

                    S_STAGE_BEGIN: begin
                        if (buffer_stage_begin_valid &&
                            buffer_stage_begin_ready)
                            state_q <= S_WEIGHT_CMD;
                    end

                    S_WEIGHT_CMD: begin
                        if (reader_cmd_valid && reader_cmd_ready)
                            state_q <= S_WEIGHT_STREAM;
                    end

                    S_WEIGHT_STREAM: begin
                        if (reader_done) begin
                            weight_commands_completed <=
                                weight_commands_completed + 64'd1;
                            state_q <= S_BIAS_CMD;
                        end
                    end

                    S_BIAS_CMD: begin
                        if (reader_cmd_valid && reader_cmd_ready)
                            state_q <= S_BIAS_STREAM;
                    end

                    S_BIAS_STREAM: begin
                        if (reader_done) begin
                            bias_commands_completed <=
                                bias_commands_completed + 64'd1;
                            state_q <= S_WAIT_STAGE;
                        end
                    end

                    S_WAIT_STAGE: begin
                        if (staged_ready) begin
                            refill_done <= 1'b1;
                            refills_completed <= refills_completed + 64'd1;
                            state_q <= S_IDLE;
                        end
                    end

                    default: begin
                        controller_fault_q <= 1'b1;
                        state_q <= S_FAULT;
                    end
                endcase
            end
        end
    end

    v5_axi64_burst_stream_reader #(
        .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_BURST_BEATS(MAX_BURST_BEATS),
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

    v5_p24_compact_weight_tile_staged_buffer #(
        .PE_COUNT(PE_COUNT),
        .LANES(LANES),
        .BW_W(BW_W),
        .BW_BIAS(BW_BIAS),
        .BW_ACC(BW_ACC),
        .MAX_GROUPS(MAX_GROUPS),
        .AXI_BEAT_W(AXI_BEAT_W),
        .TILE_TAG_W(TILE_TAG_W)
    ) u_staged_buffer (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear),
        .idle_cleanup(1'b0),
        .fault_abort_clear(1'b0),
        .stage_begin_valid(buffer_stage_begin_valid),
        .stage_begin_ready(buffer_stage_begin_ready),
        .stage_begin_group_count(group_count_q),
        .stage_begin_output_count(output_count_q),
        .stage_begin_tile_tag(tile_tag_q),
        // This production refill engine owns only the main P24 tile.  The
        // optional op05 P24+P8 sidecar is disabled for every weighted
        // leaf instance, so the staged-buffer selector must be canonical 0
        // rather than an unconnected X.
        .stage_begin_tail_sidecar(1'b0),
        .stage_weight_valid(buffer_stage_weight_valid),
        .stage_weight_ready(buffer_stage_weight_ready),
        .stage_weight_data(reader_beat_data),
        .stage_weight_last(reader_beat_last),
        .stage_bias_valid(buffer_stage_bias_valid),
        .stage_bias_ready(buffer_stage_bias_ready),
        .stage_bias_data(reader_beat_data),
        .stage_bias_last(reader_beat_last),
        .stage_done(buffer_stage_done),
        .stage_active(buffer_stage_active),
        .staged_ready(staged_ready),
        .stage_weight_beat_lane(unused_weight_beat_lane),
        .stage_weight_output_cursor(unused_weight_output_cursor),
        .stage_weight_group_cursor(unused_weight_group_cursor),
        .stage_bias_pair_cursor(unused_bias_pair_cursor),
        .activate_valid(buffer_activate_valid),
        .activate_ready(buffer_activate_ready),
        .copy_active(copy_active),
        .copy_done(copy_done),
        .replay_req_valid(replay_req_valid),
        .replay_req_ready(replay_req_ready),
        .replay_req_group(replay_req_group),
        .replay_rsp_valid(replay_rsp_valid),
        .replay_rsp_ready(replay_rsp_ready),
        .replay_rsp_weight(replay_rsp_weight),
        .replay_rsp_bias(replay_rsp_bias),
        .replay_rsp_pe_mask(replay_rsp_pe_mask),
        .replay_rsp_group(replay_rsp_group),
        .replay_rsp_last_group(replay_rsp_last_group),
        .replay_rsp_tile_tag(replay_rsp_tile_tag),
        // This refill engine instantiates the staged buffer with its
        // default-off P24+P8 sidecar.  Canonically terminate the optional
        // tail replay request channel rather than leaving input pins at X.
        .tail_replay_req_valid(1'b0),
        .tail_replay_req_ready(unused_tail_replay_req_ready),
        .tail_replay_req_group('0),
        .tail_replay_rsp_valid(unused_tail_replay_rsp_valid),
        .tail_replay_rsp_ready(1'b1),
        .tail_replay_rsp_weight(unused_tail_replay_rsp_weight),
        .tail_replay_rsp_bias(unused_tail_replay_rsp_bias),
        .tail_replay_rsp_pe_mask(unused_tail_replay_rsp_pe_mask),
        .tail_replay_rsp_group(unused_tail_replay_rsp_group),
        .tail_replay_rsp_last_group(unused_tail_replay_rsp_last_group),
        .tail_replay_rsp_tile_tag(unused_tail_replay_rsp_tile_tag),
        .tail_active_valid(unused_tail_active_valid),
        .tail_active_group_count(unused_tail_active_group_count),
        .tail_active_tile_tag(unused_tail_active_tile_tag),
        .active_valid(active_valid),
        .active_pe_mask(active_pe_mask),
        .active_group_count(active_group_count),
        .active_tile_tag(active_tile_tag),
        .protocol_fault(buffer_protocol_fault),
        .staged_weight_beats(staged_weight_beats),
        .staged_bias_beats(staged_bias_beats),
        .staged_weight_records(staged_weight_records),
        .copied_records(copied_records),
        .conservative_copy_cycles(conservative_copy_cycles),
        .replay_requests(replay_requests),
        .replay_backpressure_cycles(replay_backpressure_cycles)
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((PE_COUNT != 24) || (LANES != 32) || (BW_W != 10) ||
            (BW_BIAS != 32) || (BW_ACC != 32) ||
            (MAX_GROUPS < 1) || (MAX_GROUPS > 128) ||
            (WEIGHT_STRIPES != 5))
            $fatal(1, "P24 refill engine parameter contract changed");
        if (COUNT_W <
            $clog2(PE_COUNT*MAX_GROUPS*WEIGHT_STRIPES + 1))
            $fatal(1, "P24 refill engine COUNT_W cannot hold max tile beats");
    end

    logic held_cmd_q;
    logic [63:0] held_cmd_addr_q;
    logic [COUNT_W-1:0] held_cmd_beats_q;

    always_ff @(posedge clk) begin
        if (rst_n && clear &&
            (state_q != S_IDLE || reader_busy || copy_active ||
             replay_rsp_valid))
            $fatal(1, "P24_REFILL_CLEAR_WHILE_ACTIVE");
        if (!rst_n || clear) begin
            held_cmd_q <= 1'b0;
            held_cmd_addr_q <= '0;
            held_cmd_beats_q <= '0;
        end else begin
            if (held_cmd_q &&
                (!reader_cmd_valid ||
                 (reader_cmd_addr != held_cmd_addr_q) ||
                 (reader_cmd_beats != held_cmd_beats_q)))
                $fatal(1, "P24_REFILL_COMMAND_CHANGED_UNDER_BACKPRESSURE");
            held_cmd_q <= reader_cmd_valid && !reader_cmd_ready;
            held_cmd_addr_q <= reader_cmd_addr;
            held_cmd_beats_q <= reader_cmd_beats;

            if (reader_beat_valid &&
                (state_q != S_WEIGHT_STREAM) &&
                (state_q != S_BIAS_STREAM))
                $fatal(1, "P24_REFILL_BEAT_OUTSIDE_STREAM_PHASE");
            if (refill_done && (!staged_ready || fault))
                $fatal(1, "P24_REFILL_DONE_WITHOUT_VALID_STAGED_TILE");
            if (buffer_stage_done && (state_q != S_BIAS_STREAM) &&
                (state_q != S_WAIT_STAGE))
                $fatal(1, "P24_REFILL_STAGE_DONE_IN_WRONG_PHASE");
        end
    end
    // synthesis translate_on
`endif
endmodule
