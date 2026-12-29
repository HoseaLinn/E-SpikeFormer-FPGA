`timescale 1ns/1ps
// Stage-3 ingress: holds the 28x28x64 frame that the repacker hands over and feeds the stride-2 3x3 layer.
// The frame RAM uses both ports for reading during the layer, so two neighbouring output positions are
// served in one clock. The request order of the layer is fixed, therefore the addresses are generated here
// and a request only returns a credit.
//   position   = output row-major 0..195 (even: the response carries position and position + 1)
//   group      = tap * 2 + channel block, tap = kh * 3 + kw
//   input      = (2*out_row-1 + kh, 2*out_col-1 + kw)
module v5_p24_stage3_downsample_activation_provider #(
    parameter integer LANES = 32,
    parameter integer POS_W = 8,
    parameter integer GROUP_W = 5,
    parameter integer RECORDS = 1568,
    parameter integer RECORD_ADDR_W = 11
)(
    input  logic clk, rst_n, clear,
    input  logic preload_valid, output logic preload_ready,
    input  logic [RECORD_ADDR_W-1:0] preload_addr,
    input  logic [LANES*3-1:0] preload_data,
    input  logic preload_last, output logic preload_done, frame_ready,
    input  logic frame_release_valid, output logic frame_release_ready,
    input  logic cfg_valid, output logic cfg_ready, busy, done, fault,
    input  logic req_valid, output logic req_ready,
    input  logic [POS_W-1:0] req_position, input logic [GROUP_W-1:0] req_group,
    output logic rsp_valid, input logic rsp_ready,
    output logic [POS_W-1:0] rsp_position, output logic [GROUP_W-1:0] rsp_group,
    output logic [LANES*3-1:0] activation_rsp_spike, activation_rsp_spike_odd,
    output logic [LANES-1:0] activation_rsp_lane_valid,
    output logic [24*2*3-1:0] activation_rsp_dw_spike,
    output logic [24*LANES-1:0] activation_rsp_pe_lane_valid,
    output logic [63:0] accepted_requests, retired_responses, physical_reads, padding_responses,
    output logic [63:0] request_backpressure_cycles, response_backpressure_cycles, run_cycles
);
    localparam integer W = LANES*3;
    (* ram_style = "block" *) logic [W-1:0] frame_mem [0:RECORDS-1];
    logic frame_ready_q, fault_q, running_q, issue_done_q;
    logic [RECORD_ADDR_W:0] preload_count_q;
    logic [3:0] row_q, col_q; logic [1:0] kh_q, kw_q; logic blk_q;   // next pair to read
    logic [POS_W-1:0] pos_q; logic [GROUP_W-1:0] grp_q;
    logic [4:0] credits_q;                                            // requests not yet answered

    // Address stage, RAM stage, output stage, FIFO.
    logic a_v, r_v, d_v;
    logic [RECORD_ADDR_W-1:0] a0_q, a1_q;
    logic a_ok0, a_ok1, r_ok0, r_ok1, d_ok0, d_ok1;
    logic [W-1:0] r0_q, r1_q, d0_q, d1_q;
    logic [W-1:0] f0 [0:7], f1 [0:7];
    logic [2:0] fw_q, fr_q; logic [3:0] fn_q;
    logic [POS_W-1:0] rpos_q; logic [GROUP_W-1:0] rgrp_q;
    wire pop = rsp_valid && rsp_ready;
    wire issue = running_q && !issue_done_q && (fn_q + 4'(a_v) + 4'(r_v) + 4'(d_v) < 4'd8);

    wire signed [5:0] ir  = $signed({1'b0, row_q, 1'b0}) - 6'sd1 + $signed({4'd0, kh_q});
    wire signed [5:0] ic0 = $signed({1'b0, col_q, 1'b0}) - 6'sd1 + $signed({4'd0, kw_q});
    wire signed [6:0] ic1 = 7'(ic0) + 7'sd2;
    wire signed [11:0] base = ($signed(12'(ir)) <<< 5) - ($signed(12'(ir)) <<< 2);
    wire row_ok = (ir >= 0) && (ir < 6'sd28);

    wire preload_fire = preload_valid && preload_ready;
    // Port A writes the frame before the layer and reads the even position during it; port B only reads.
    wire [RECORD_ADDR_W-1:0] addr_a = running_q ? a0_q : preload_addr;
    always_ff @(posedge clk) begin
        if (preload_fire) frame_mem[addr_a] <= preload_data;
        else r0_q <= frame_mem[addr_a];
    end
    always_ff @(posedge clk) r1_q <= frame_mem[a1_q];

    assign busy = running_q; assign fault = fault_q; assign frame_ready = frame_ready_q;
    assign frame_release_ready = rst_n && !clear && frame_ready_q && !fault_q && !running_q && !cfg_valid;
    assign cfg_ready = rst_n && !clear && frame_ready_q && !fault_q && !running_q && !(frame_release_valid === 1'b1);
    assign preload_ready = rst_n && !clear && !fault_q && !running_q && !frame_ready_q &&
                           (preload_addr == RECORD_ADDR_W'(preload_count_q));
    assign req_ready = running_q && !fault_q && (credits_q < 5'd16);
    assign rsp_valid = (fn_q != 0) && (credits_q != 0);
    assign rsp_position = rpos_q; assign rsp_group = rgrp_q;
    assign activation_rsp_spike = f0[fr_q]; assign activation_rsp_spike_odd = f1[fr_q];
    assign activation_rsp_lane_valid = '1;       // padding is a zero spike value
    assign activation_rsp_dw_spike = '0; assign activation_rsp_pe_lane_valid = '0;
    wire req_fire = req_valid && req_ready;

    always_ff @(posedge clk) begin
        a0_q <= RECORD_ADDR_W'(((base + 12'(ic0)) <<< 1) + $signed({11'd0, blk_q}));
        a1_q <= RECORD_ADDR_W'(((base + 12'(ic1)) <<< 1) + $signed({11'd0, blk_q}));
        a_ok0 <= row_ok && (ic0 >= 0) && (ic0 < 6'sd28); a_ok1 <= row_ok && (ic1 < 7'sd28);
        r_ok0 <= a_ok0; r_ok1 <= a_ok1; d_ok0 <= r_ok0; d_ok1 <= r_ok1;
        d0_q <= r0_q; d1_q <= r1_q;
        if (d_v) begin f0[fw_q] <= d_ok0 ? d0_q : '0; f1[fw_q] <= d_ok1 ? d1_q : '0; end
    end
    always_ff @(posedge clk) begin
        done <= 1'b0; preload_done <= 1'b0;
        if (!rst_n || clear) begin
            frame_ready_q <= 1'b0; fault_q <= 1'b0; running_q <= 1'b0; issue_done_q <= 1'b0; preload_count_q <= '0;
            row_q <= '0; col_q <= '0; kh_q <= '0; kw_q <= '0; blk_q <= 1'b0; pos_q <= '0; grp_q <= '0; credits_q <= '0;
            a_v <= 1'b0; r_v <= 1'b0; d_v <= 1'b0; fw_q <= '0; fr_q <= '0; fn_q <= '0; rpos_q <= '0; rgrp_q <= '0;
            accepted_requests <= '0; retired_responses <= '0; physical_reads <= '0; padding_responses <= '0;
            request_backpressure_cycles <= '0; response_backpressure_cycles <= '0; run_cycles <= '0;
        end else begin
            if (frame_release_valid && frame_release_ready) begin frame_ready_q <= 1'b0; preload_count_q <= '0; end
            if (preload_valid) begin
                if (!preload_ready || (preload_last != (preload_count_q == RECORDS-1))) fault_q <= 1'b1;
                else begin
                    preload_count_q <= preload_count_q + 1'b1;
                    if (preload_last) begin frame_ready_q <= 1'b1; preload_done <= 1'b1; end
                end
            end
            if (cfg_valid) begin
                if (!cfg_ready) fault_q <= 1'b1;
                else begin
                    running_q <= 1'b1; issue_done_q <= 1'b0; credits_q <= '0;
                    row_q <= '0; col_q <= '0; kh_q <= '0; kw_q <= '0; blk_q <= 1'b0;
                    rpos_q <= '0; rgrp_q <= '0;
                    accepted_requests <= '0; retired_responses <= '0; physical_reads <= '0; run_cycles <= '0;
                end
            end
            if (running_q) run_cycles <= run_cycles + 64'd1;
            if (req_valid && running_q && !req_ready) request_backpressure_cycles <= request_backpressure_cycles + 64'd1;
            if (rsp_valid && !rsp_ready) response_backpressure_cycles <= response_backpressure_cycles + 64'd1;
            a_v <= issue; r_v <= a_v; d_v <= r_v;
            if (issue) begin
                physical_reads <= physical_reads + 64'd2;
                blk_q <= !blk_q;
                if (blk_q) begin
                    kw_q <= (kw_q == 2'd2) ? 2'd0 : kw_q + 2'd1;
                    if (kw_q == 2'd2) begin
                        kh_q <= (kh_q == 2'd2) ? 2'd0 : kh_q + 2'd1;
                        if (kh_q == 2'd2) begin
                            col_q <= (col_q == 4'd12) ? 4'd0 : col_q + 4'd2;
                            if (col_q == 4'd12) begin row_q <= row_q + 4'd1; if (row_q == 4'd13) issue_done_q <= 1'b1; end
                        end
                    end
                end
            end
            if (d_v) fw_q <= fw_q + 3'd1;
            if (pop) begin
                fr_q <= fr_q + 3'd1; retired_responses <= retired_responses + 64'd1;
                rgrp_q <= (rgrp_q == GROUP_W'(17)) ? '0 : rgrp_q + 1'b1;
                if (rgrp_q == GROUP_W'(17)) rpos_q <= rpos_q + POS_W'(2);
                if (rgrp_q == GROUP_W'(17) && rpos_q == POS_W'(194)) begin running_q <= 1'b0; done <= 1'b1; end
            end
            fn_q <= fn_q + 4'(d_v) - 4'(pop);
            if (req_fire) accepted_requests <= accepted_requests + 64'd1;
            if (running_q) credits_q <= credits_q + 5'(req_fire) - 5'(pop);
        end
    end
`ifdef V5_SIM_ASSERTS
    logic [POS_W-1:0] chk_pos; logic [GROUP_W-1:0] chk_grp;
    always_ff @(posedge clk) begin
        if (!rst_n || clear || (cfg_valid && cfg_ready)) begin chk_pos <= '0; chk_grp <= '0; end
        else if (req_fire) begin
            if (req_position != chk_pos || req_group != chk_grp) $fatal(1, "P24_STAGE3_INGRESS_REQUEST_ORDER");
            chk_grp <= (chk_grp == 17) ? '0 : chk_grp + 1'b1; if (chk_grp == 17) chk_pos <= chk_pos + 2;
        end
        if (rst_n && !clear) begin
            if (fn_q > 8 || (d_v && fn_q == 8 && !pop)) $fatal(1, "P24_STAGE3_INGRESS_FIFO_OVERFLOW");
            if (a_v && ((a_ok0 && a0_q >= RECORDS) || (a_ok1 && a1_q >= RECORDS))) $fatal(1, "P24_STAGE3_INGRESS_READ_BOUND");
        end
    end
`endif
endmodule

// Reads the Ping-Pong Buffer for the Q, K and V layers of the first Stage-3 block. One buffer read returns all
// 128 channels of a position, so two reads fill the four 32-channel groups of a position pair: the array gets
// two positions per clock, as from its own activation RAM.
module pingpong_pair_reader (
    input  logic clk, rst_n, clear, start,
    output logic rd_valid, input logic rd_ready, output logic [7:0] rd_position,
    input  logic rs_valid, output logic rs_ready, input logic [383:0] rs_data, input logic rs_odd,
    input  logic req_valid, output logic req_ready,
    output logic rsp_valid, input logic rsp_ready, output logic [7:0] rsp_position, output logic [1:0] rsp_group,
    output logic [95:0] rsp_even, rsp_odd
);
    logic run_q, issued_q, even_v, out_v; logic [7:0] pos_q; logic [4:0] credits_q;
    logic [383:0] even_q; logic [383:0] oe_q, oo_q; logic [1:0] g_q; logic [7:0] opos_q;
    assign rd_valid = run_q && !issued_q; assign rd_position = pos_q;
    assign req_ready = run_q && (credits_q < 5'd16);
    assign rsp_valid = out_v && (credits_q != 0);
    assign rsp_position = opos_q; assign rsp_group = g_q; assign rsp_even = oe_q[95:0]; assign rsp_odd = oo_q[95:0];
    wire pop = rsp_valid && rsp_ready, last = pop && (g_q == 2'd3);
    assign rs_ready = run_q && (rs_odd ? (even_v && (!out_v || last)) : !even_v);
    wire take = rs_valid && rs_ready;
    always_ff @(posedge clk) begin
        if (take && !rs_odd) even_q <= rs_data;
        if (take && rs_odd) begin oe_q <= even_q; oo_q <= rs_data; end
        else if (pop) begin oe_q <= oe_q >> 96; oo_q <= oo_q >> 96; end
        if (!rst_n || clear) begin run_q <= 1'b0; issued_q <= 1'b0; even_v <= 1'b0; out_v <= 1'b0; pos_q <= '0; credits_q <= '0; g_q <= '0; opos_q <= '0; end
        else if (start) begin run_q <= 1'b1; issued_q <= 1'b0; even_v <= 1'b0; out_v <= 1'b0; pos_q <= '0; credits_q <= '0; g_q <= '0; opos_q <= '0; end
        else if (run_q) begin
            if (rd_valid && rd_ready) begin pos_q <= pos_q + 8'd1; if (pos_q == 8'd195) issued_q <= 1'b1; end
            if (take) even_v <= !rs_odd;
            if (take && rs_odd) out_v <= 1'b1; else if (last) out_v <= 1'b0;
            if (pop) g_q <= g_q + 2'd1;
            if (last) begin opos_q <= opos_q + 8'd2; if (opos_q == 8'd194) run_q <= 1'b0; end
            credits_q <= credits_q + 5'(req_valid && req_ready) - 5'(pop);
        end
    end
endmodule
