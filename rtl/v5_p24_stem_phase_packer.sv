`timescale 1ns/1ps
// Elastic buffer between the RGB Stem and the convolution array.
// The Stem of the next image starts while the array still runs Stage 1b/2 of the current one. Its results wait
// here (up to DEPTH positions, 36 of 112 rows) until the array lends its activation RAM for the next frame.
// One entry is a position: 16 spikes (3 bit) and 16 residual values (Q6, 10 bit). 'hold' pauses the Stem
// between two positions when the buffer is nearly full.
module stem_elastic_buffer #(
    parameter integer DEPTH_LOG2 = 12
)(
    input  logic clk, rst_n, clear, stem_active,
    input  logic stem_spike_valid, input logic [95:0] stem_spike_data,
    input  logic stem_q6_valid, input logic [3:0] stem_q6_channel, input logic signed [31:0] stem_q6_value,
    output logic hold, empty, fault,
    output logic pos_valid, input logic pos_ready, output logic [47:0] pos_spike, output logic [159:0] pos_q10
);
    localparam integer DEPTH = 1 << DEPTH_LOG2;
    logic [47:0] spike_q; logic [149:0] q10_q; logic drop_q;
    logic push_q; logic [207:0] push_data_q;
    (* ram_style = "block" *) logic [207:0] mem [0:DEPTH-1];
    logic [DEPTH_LOG2-1:0] wr_q, rd_q; logic [DEPTH_LOG2:0] count_q, avail_q;
    logic [207:0] ram_q, ram_qq, skid [0:3];
    logic v1_q, v2_q; logic [1:0] sw_q, sr_q; logic [2:0] sn_q, owed_q;
    wire pop = pos_valid && pos_ready;
    wire rd_en = (avail_q != 0) && (owed_q < 3'd4);
    assign pos_valid = (sn_q != 0); assign {pos_q10, pos_spike} = skid[sr_q];
    assign empty = (count_q == 0) && !push_q;
    always_ff @(posedge clk) begin
        if (stem_spike_valid) spike_q <= stem_spike_data[47:0];
        if (stem_q6_valid && stem_q6_channel != 4'd15) q10_q[stem_q6_channel*10 +: 10] <= stem_q6_value[9:0];
        push_data_q <= {stem_q6_value[9:0], q10_q, spike_q};
        if (push_q) mem[wr_q] <= push_data_q;
        if (rd_en) ram_q <= mem[rd_q];
        ram_qq <= ram_q;
        if (v2_q) skid[sw_q] <= ram_qq;
    end
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            push_q <= 1'b0; wr_q <= '0; rd_q <= '0; count_q <= '0; avail_q <= '0; hold <= 1'b0; fault <= 1'b0;
            v1_q <= 1'b0; v2_q <= 1'b0; sw_q <= '0; sr_q <= '0; sn_q <= '0; owed_q <= '0;
            drop_q <= rst_n && stem_active;            // a cancelled frame runs out unseen
        end else begin
            if (!stem_active) drop_q <= 1'b0;
            push_q <= stem_q6_valid && (stem_q6_channel == 4'd15) && !drop_q;
            wr_q <= wr_q + DEPTH_LOG2'(push_q); rd_q <= rd_q + DEPTH_LOG2'(rd_en);
            avail_q <= avail_q + (DEPTH_LOG2+1)'(push_q) - (DEPTH_LOG2+1)'(rd_en);
            count_q <= count_q + (DEPTH_LOG2+1)'(push_q) - (DEPTH_LOG2+1)'(pop);
            hold <= (count_q >= (DEPTH_LOG2+1)'(DEPTH - 8));
            v1_q <= rd_en; v2_q <= v1_q; sw_q <= sw_q + 2'(v2_q); sr_q <= sr_q + 2'(pop);
            sn_q <= sn_q + 3'(v2_q) - 3'(pop); owed_q <= owed_q + 3'(rd_en) - 3'(pop);
            if ((push_q && avail_q == (DEPTH_LOG2+1)'(DEPTH)) ||
                (stem_q6_valid && !drop_q && stem_q6_value[31:9] != {23{stem_q6_value[9]}})) fault <= 1'b1;
        end
    end
`ifdef V5_SIM_ASSERTS
    logic [3:0] exp_q = 0;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) exp_q <= 0; else if (stem_q6_valid) begin
            if (stem_q6_channel != exp_q && !drop_q) $fatal(1, "STEM_ELASTIC_SCALAR_ORDER"); exp_q <= stem_q6_channel + 1; end
        if (rst_n && !clear && fault) $fatal(1, "STEM_ELASTIC_FAULT");
    end
`endif
endmodule

// Writes the buffered Stem frame into the two memories that the array lends for Stage 1a: spikes and the upper
// 16 residual bits to the activation RAM, the other residual bits of a position pair to the residual RAM.
module v5_p24_stem_phase_packer #(
    parameter integer ENABLE_PHASE_MORPH_STEM = 0, POSITION_COUNT = 12544, POS_W = 14, PROVIDER_ADDR_W = 11, IDENTITY_ADDR_W = 13
)(
    input  logic clk, rst_n, clear,
    input  logic begin_valid, output logic begin_ready, input logic [3:0] begin_epoch,
    output logic capture_active, complete, fault,
    input  logic pos_valid, output logic pos_ready, input logic [47:0] pos_spike, input logic [159:0] pos_q10,
    output logic provider_wr_valid, input logic provider_wr_ready,
    output logic [3:0] provider_wr_bank, output logic [PROVIDER_ADDR_W-1:0] provider_wr_addr, output logic [71:0] provider_wr_data,
    input  logic provider_wr_commit, provider_wr_idle,
    output logic identity_wr_valid, input logic identity_wr_ready,
    output logic [IDENTITY_ADDR_W-1:0] identity_wr_addr, output logic [287:0] identity_wr_data,
    input  logic identity_wr_commit, identity_wr_idle,
    output logic row_commit_valid, output logic [3:0] row_commit_epoch, output logic [7:0] committed_row_count
);
    logic active_q, complete_q, fault_q; logic [3:0] epoch_q;
    logic [6:0] row_q, col_q, pc_col_q; logic [5:0] ic_col_q; logic taken_q;    // taken_q: all positions accepted
    logic [7:0] p_rows_q, i_rows_q, rows_q; logic [3:0] p_out_q, i_out_q;        // writes not yet committed
    logic [143:0] even_q;
    logic tail_v; logic [3:0] tail_bank; logic [PROVIDER_ADDR_W-1:0] tail_addr; logic [71:0] tail_data;   // keeps the RAM's ready away from pos_ready
    wire begin_fire = begin_valid && begin_ready;
    wire p_fire = provider_wr_valid && provider_wr_ready, i_fire = identity_wr_valid && identity_wr_ready;
    wire p_row = provider_wr_commit && (pc_col_q == 7'd111), i_row = identity_wr_commit && (ic_col_q == 6'd55);
    assign begin_ready = rst_n && !clear && (ENABLE_PHASE_MORPH_STEM != 0) && !active_q && !provider_wr_valid && !identity_wr_valid && provider_wr_idle && identity_wr_idle;
    assign capture_active = active_q; assign complete = complete_q && !fault_q; assign fault = fault_q;
    assign pos_ready = active_q && !taken_q && !tail_v && (!col_q[0] || !identity_wr_valid) && (p_out_q < 4'd8);
    wire take = pos_valid && pos_ready;
    assign row_commit_valid = (active_q || complete_q) && !fault_q; assign row_commit_epoch = epoch_q; assign committed_row_count = rows_q;
    wire [9:0] row7 = {row_q, 3'd0} - 10'(row_q);
    wire [3:0] new_bank = 4'(col_q + 7'(row7)); wire [PROVIDER_ADDR_W-1:0] new_addr = PROVIDER_ADDR_W'(row7 + 10'(col_q >> 4));
    wire [71:0] new_data = {epoch_q, 3'b111, col_q[0], pos_q10[159:144], pos_spike};
    always_ff @(posedge clk) begin
        if (!provider_wr_valid || p_fire) begin
            provider_wr_bank <= tail_v ? tail_bank : new_bank; provider_wr_addr <= tail_v ? tail_addr : new_addr; provider_wr_data <= tail_v ? tail_data : new_data;
        end
        if (!tail_v) begin tail_bank <= new_bank; tail_addr <= new_addr; tail_data <= new_data; end
        if (take) begin
            if (col_q[0]) begin identity_wr_addr <= IDENTITY_ADDR_W'(({row_q, 7'd0} - {3'd0, row_q, 4'd0} + 14'(col_q)) >> 1); identity_wr_data <= {pos_q10[143:0], even_q}; end
            else even_q <= pos_q10[143:0];
        end
        if (!rst_n || clear || begin_fire) begin
            active_q <= rst_n && !clear; complete_q <= 1'b0; fault_q <= 1'b0; epoch_q <= begin_epoch; taken_q <= 1'b0;
            row_q <= '0; col_q <= '0; pc_col_q <= '0; ic_col_q <= '0; p_rows_q <= '0; i_rows_q <= '0; rows_q <= '0; p_out_q <= '0; i_out_q <= '0;
            provider_wr_valid <= 1'b0; identity_wr_valid <= 1'b0; tail_v <= 1'b0;
        end else begin
            provider_wr_valid <= (provider_wr_valid && !p_fire) || tail_v || take;
            tail_v <= (tail_v || take) && provider_wr_valid && !p_fire;
            if (i_fire) identity_wr_valid <= 1'b0;
            if (take) begin
                if (col_q[0]) identity_wr_valid <= 1'b1;
                col_q <= (col_q == 7'd111) ? 7'd0 : col_q + 7'd1;
                if (col_q == 7'd111) begin row_q <= row_q + 7'd1; if (row_q == 7'd111) taken_q <= 1'b1; end
            end
            p_out_q <= p_out_q + 4'(p_fire) - 4'(provider_wr_commit); i_out_q <= i_out_q + 4'(i_fire) - 4'(identity_wr_commit);
            if (provider_wr_commit) pc_col_q <= (pc_col_q == 7'd111) ? 7'd0 : pc_col_q + 7'd1;
            if (identity_wr_commit) ic_col_q <= (ic_col_q == 6'd55) ? 6'd0 : ic_col_q + 6'd1;
            if (p_row) p_rows_q <= p_rows_q + 8'd1; if (i_row) i_rows_q <= i_rows_q + 8'd1;
            if ((p_row && i_row) || (p_row && p_rows_q < i_rows_q) || (i_row && i_rows_q < p_rows_q)) rows_q <= rows_q + 8'd1;
            if ((provider_wr_commit && p_out_q == 0) || (identity_wr_commit && i_out_q == 0)) fault_q <= 1'b1;
            if (active_q && taken_q && rows_q == 8'd112 && provider_wr_idle && identity_wr_idle) begin complete_q <= 1'b1; active_q <= 1'b0; end
        end
    end
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (fault_q) $fatal(1, "P24_STEM_PHASE_COMMIT_WITHOUT_WRITE");
        if (p_out_q > 8 || i_out_q > 8 || rows_q > 112) $fatal(1, "P24_STEM_PHASE_COMMIT_BOUNDS");
    end
`endif
endmodule
