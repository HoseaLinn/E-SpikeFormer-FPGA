`timescale 1ns/1ps
// Loads one Transformer weight tile from the execution-ordered stream: header, encoded weights, biases.
// Replaces the address lookup, the encoded-tile cache and the burst reader. A header that does not name the
// tile the engine asks for stops the engine, so a stream and a program can never drift apart unnoticed.
module v13_tf_stream_refill #(
    parameter integer GROUP_COUNT_W = 7, OUTPUT_COUNT_W = 5, TILE_TAG_W = 16
)(
    input  logic clk, rst_n, clear,
    input  logic begin_valid, output logic begin_ready,
    input  logic [31:0] begin_weight_addr,
    input  logic [GROUP_COUNT_W-1:0] begin_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] begin_output_count,
    input  logic [TILE_TAG_W-1:0] begin_tile_tag,
    output logic active, done, fault,

    input  logic s_flush, s_valid, output logic s_ready, input logic [127:0] s_data,

    output logic stage_begin_valid, input logic stage_begin_ready,
    output logic [GROUP_COUNT_W-1:0] stage_begin_group_count,
    output logic [OUTPUT_COUNT_W-1:0] stage_begin_output_count,
    output logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    output logic stage_weight_valid, input logic stage_weight_ready,
    output logic stage_weight_last,
    output logic stage_bias_valid, input logic stage_bias_ready,
    output logic stage_bias_last,
    output logic [127:0] stage_data,
    input  logic stage_done, staged_ready,
    output logic [63:0] tiles_loaded, words_loaded
);
    localparam logic [2:0] IDLE = 0, HEAD = 1, WEIGHTS = 2, BIASES = 3, SETTLE = 4, FAILED = 5;
    logic [2:0] state_q;
    logic begin_pending_q, done_seen_q;
    logic [31:0] addr_q;
    logic [15:0] left_q;
    logic v, take; logic [127:0] d;
    v13_stream_slice #(.W(128)) u_slice (.clk, .rst_n, .clear(s_flush), .s_valid, .s_ready, .s_data, .m_valid(v), .m_ready(take), .m_data(d));

    wire last = (left_q == 16'd1);
    wire head_ok = (d[63:48] == 16'hB2CD) && (d[31:0] == addr_q) && (d[47:32] != 0);
    // The endpoint clears its decoder on stage_begin; the header is examined in the same or a later clock.
    assign begin_ready = rst_n && !clear && (state_q == IDLE);
    assign stage_begin_valid = begin_pending_q;
    assign stage_data = d;
    assign stage_weight_valid = v && (state_q == WEIGHTS); assign stage_weight_last = last;
    assign stage_bias_valid = v && (state_q == BIASES);    assign stage_bias_last = last;
    assign take = (state_q == HEAD) ? !begin_pending_q || stage_begin_ready :
                  (state_q == WEIGHTS) ? stage_weight_ready : (state_q == BIASES) && stage_bias_ready;
    wire fire = v && take;
    assign active = (state_q != IDLE) && (state_q != FAILED);
    assign fault = (state_q == FAILED);
    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n || clear) begin
            state_q <= IDLE; begin_pending_q <= 1'b0; done_seen_q <= 1'b0; left_q <= '0;
            addr_q <= '0; stage_begin_group_count <= '0; stage_begin_output_count <= '0; stage_begin_tile_tag <= '0;
            tiles_loaded <= '0; words_loaded <= '0;
        end else begin
            if (stage_done && active) done_seen_q <= 1'b1;
            if (stage_begin_valid && stage_begin_ready) begin_pending_q <= 1'b0;
            if (fire) words_loaded <= words_loaded + 64'd1;
            case (state_q)
                IDLE: if (begin_valid && begin_ready) begin
                    addr_q <= begin_weight_addr; stage_begin_group_count <= begin_group_count;
                    stage_begin_output_count <= begin_output_count; stage_begin_tile_tag <= begin_tile_tag;
                    begin_pending_q <= 1'b1; done_seen_q <= 1'b0; state_q <= HEAD;
                end
                HEAD: if (fire) begin left_q <= d[47:32]; state_q <= head_ok ? WEIGHTS : FAILED; end
                WEIGHTS: if (fire) begin
                    left_q <= last ? 16'(stage_begin_output_count >> 2) : left_q - 16'd1;
                    if (last) state_q <= BIASES;
                end
                BIASES: if (fire) begin left_q <= left_q - 16'd1; if (last) state_q <= SETTLE; end
                SETTLE: if (staged_ready && (done_seen_q || stage_done)) begin
                    done <= 1'b1; tiles_loaded <= tiles_loaded + 64'd1; state_q <= IDLE;
                end
                default: state_q <= FAILED;
            endcase
        end
    end
endmodule
