`timescale 1ns/1ps
// Loads Transformer weight tiles from the execution-ordered stream: header, encoded weights, biases.
// The header describes its tile completely, so tiles are loaded ahead into the weight queue of the array for as
// long as it has room, also across layers and during attention. The engine claims the oldest tile; a claim that does
// not match its header stops the engine, so a stream and a program can never drift apart unnoticed.
//   header [31:0] logical address  [47:32] weight words  [63:48] B2CD
//          [71:64] groups  [79:72] outputs  [95:80] tile tag  [105:96] first output  [106] depthwise
module v13_tf_stream_refill #(
    parameter integer GROUP_COUNT_W = 7, OUTPUT_COUNT_W = 5, TILE_TAG_W = 16, QUEUE_LOG2 = 5
)(
    input  logic clk, rst_n, clear,
    input  logic lookahead_enable,
    input  logic begin_valid, output logic begin_ready,
    input  logic [31:0] begin_weight_addr,
    input  logic [GROUP_COUNT_W-1:0] begin_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] begin_output_count,
    input  logic [TILE_TAG_W-1:0] begin_tile_tag,
    output logic active, claimed, done, fault,

    input  logic s_flush, s_valid, output logic s_ready, input logic [127:0] s_data,

    output logic stage_begin_valid, input logic stage_begin_ready,
    output logic [GROUP_COUNT_W-1:0] stage_begin_group_count,
    output logic [OUTPUT_COUNT_W-1:0] stage_begin_output_count,
    output logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    output logic [9:0] stage_begin_output_base,
    output logic stage_begin_depthwise,
    output logic stage_discard,                    // drop the unclaimed tiles of the previous campaign
    output logic stage_weight_valid, input logic stage_weight_ready,
    output logic stage_weight_last,
    output logic stage_bias_valid, input logic stage_bias_ready,
    output logic stage_bias_last,
    output logic [127:0] stage_data,
    input  logic stage_done, stage_active, staged_ready,
    input  logic popped,                           // the claimed tile became the active tile
    output logic [63:0] tiles_loaded, words_loaded
);
    localparam logic [2:0] HEAD = 0, OPEN = 1, WEIGHTS = 2, BIASES = 3, SETTLE = 4, DISCARD = 6, FAILED = 7;
    localparam integer M = 32 + GROUP_COUNT_W + OUTPUT_COUNT_W + TILE_TAG_W;
    logic [2:0] state_q;
    logic claimed_q, match_q, flush_q;
    logic [31:0] addr_q;
    logic [15:0] left_q;
    logic [1:0] quiet_q;
    logic v, take; logic [127:0] d;
    v13_stream_slice #(.W(128)) u_slice (.clk, .rst_n, .clear(s_flush), .s_valid, .s_ready, .s_data, .m_valid(v), .m_ready(take), .m_data(d));

    // Descriptions of the loaded tiles, oldest first. The array keeps their weights in the same order.
    (* ram_style = "distributed" *) logic [M-1:0] list [0:(1<<QUEUE_LOG2)-1];
    logic [QUEUE_LOG2-1:0] lw_q, lr_q; logic [QUEUE_LOG2:0] ln_q; logic head_v; logic [M-1:0] head_q;
    always_ff @(posedge clk) begin
        if (stage_done) list[lw_q] <= {addr_q, stage_begin_group_count, stage_begin_output_count, stage_begin_tile_tag};
        head_q <= list[lr_q];
    end

    wire last = (left_q == 16'd1);
    wire held = (state_q == OPEN) || (state_q == WEIGHTS) || (state_q == BIASES) || (state_q == SETTLE);
    assign begin_ready = match_q && !claimed_q && head_v;
    assign claimed = claimed_q;
    assign stage_begin_valid = (state_q == OPEN);
    assign stage_discard = (state_q == DISCARD);
    assign stage_data = d;
    assign stage_weight_valid = v && (state_q == WEIGHTS); assign stage_weight_last = last;
    assign stage_bias_valid = v && (state_q == BIASES);    assign stage_bias_last = last;
    assign take = (state_q == HEAD) ? lookahead_enable && !s_flush && !flush_q :
                  (state_q == WEIGHTS) ? stage_weight_ready : (state_q == BIASES) && stage_bias_ready;
    wire fire = v && take;
    assign active = 1'b0;                          // a claimed tile is always complete
    assign fault = (state_q == FAILED);
    always_ff @(posedge clk) begin
        done <= 1'b0; flush_q <= s_flush;
        // The claim compares registers and is used one clock later.
        match_q <= begin_valid && head_v && !claimed_q && !begin_ready && !popped &&
                   (head_q == {begin_weight_addr, begin_group_count, begin_output_count, begin_tile_tag});
        if (!rst_n || clear) begin
            state_q <= HEAD; claimed_q <= 1'b0; match_q <= 1'b0; left_q <= '0; lw_q <= '0; lr_q <= '0; ln_q <= '0; head_v <= 1'b0; quiet_q <= '0;
            addr_q <= '0; stage_begin_group_count <= '0; stage_begin_output_count <= '0; stage_begin_tile_tag <= '0;
            stage_begin_output_base <= '0; stage_begin_depthwise <= 1'b0; tiles_loaded <= '0; words_loaded <= '0;
        end else begin
            if (fire) words_loaded <= words_loaded + 64'd1;
            if (popped) claimed_q <= 1'b0; else if (begin_valid && begin_ready) claimed_q <= 1'b1;
            if (stage_done) begin lw_q <= lw_q + 1'b1; tiles_loaded <= tiles_loaded + 64'd1; done <= 1'b1; end
            if (popped) lr_q <= lr_q + 1'b1;
            ln_q <= ln_q + (QUEUE_LOG2+1)'(stage_done) - (QUEUE_LOG2+1)'(popped);
            head_v <= (ln_q != 0) && !popped && staged_ready;
            case (state_q)
                HEAD: if (fire) begin
                    addr_q <= d[31:0]; left_q <= d[47:32];
                    stage_begin_group_count <= GROUP_COUNT_W'(d[71:64]); stage_begin_output_count <= OUTPUT_COUNT_W'(d[79:72]);
                    stage_begin_tile_tag <= TILE_TAG_W'(d[95:80]); stage_begin_output_base <= d[105:96]; stage_begin_depthwise <= d[106];
                    state_q <= (d[63:48] == 16'hB2CD && d[47:32] != 0) ? OPEN : FAILED;
                end
                OPEN: if (stage_begin_ready) state_q <= WEIGHTS;
                WEIGHTS: if (fire) begin
                    left_q <= last ? 16'(stage_begin_output_count >> 2) : left_q - 16'd1;
                    if (last) state_q <= BIASES;
                end
                BIASES: if (fire) begin left_q <= left_q - 16'd1; if (last) state_q <= SETTLE; end
                SETTLE: if (stage_done) state_q <= HEAD;
                DISCARD: begin
                    lw_q <= '0; lr_q <= '0; ln_q <= '0; head_v <= 1'b0; claimed_q <= 1'b0;
                    quiet_q <= (staged_ready || stage_active) ? 2'd0 : quiet_q + 2'd1;
                    if (quiet_q == 2'd3) state_q <= HEAD;
                end
                default: state_q <= FAILED;
            endcase
            // A new campaign restarts the stream. Tiles that were loaded ahead belong to the old one.
            if (s_flush && (held || ln_q != 0) && (state_q != DISCARD)) begin state_q <= DISCARD; quiet_q <= 2'd0; end
        end
    end
`ifdef V5_SIM_ASSERTS
    integer wait_q = 0;
    always_ff @(posedge clk) begin
        wait_q <= (rst_n && begin_valid && !begin_ready && head_v && !claimed_q) ? wait_q + 1 : 0;
        if (wait_q > 8) $fatal(1, "TF_STREAM_PROGRAM_MISMATCH have %h want %h", head_q, begin_weight_addr);
        if (rst_n && !clear && s_flush && claimed_q && state_q != DISCARD) $fatal(1, "TF_STREAM_FLUSH_DURING_LAYER");
        if (rst_n && !clear && popped && !(claimed_q && head_v)) $fatal(1, "TF_STREAM_POP_WITHOUT_CLAIM");
    end
`endif
endmodule
