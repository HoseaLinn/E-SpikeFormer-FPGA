`timescale 1ns/1ps

// Online, stable Top-5 reduction for the ordered 1,000-logit head stream.
//
// All five signed comparisons are performed in parallel.  The insertion rank
// is then used by one mux level, avoiding a five-comparator serial cascade.
// Logits must arrive with monotonically increasing indices 0..999.  Strict
// greater-than comparison therefore preserves the lower class index on ties.
// The block has no memory or DDR interface and accepts one logit per cycle.
module v5_p24_top5_reducer #(
    parameter integer CLASS_COUNT = 1000,
    parameter integer INDEX_W = 10,
    parameter integer LOGIT_W = 32,
    parameter integer COUNT_W = $clog2(CLASS_COUNT + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic in_valid,
    output logic in_ready,
    input  logic [INDEX_W-1:0] in_index,
    input  logic signed [LOGIT_W-1:0] in_logit,
    input  logic in_last,

    output logic result_valid,
    input  logic result_ready,
    output logic [5*INDEX_W-1:0] top5_indices,
    output logic signed [5*LOGIT_W-1:0] top5_logits,

    output logic busy,
    output logic fault,
    output logic [COUNT_W-1:0] accepted_logits,
    output logic [63:0] completed_frames
);
    logic fault_q;
    logic result_valid_q;
    logic [COUNT_W-1:0] accepted_q;
    logic [INDEX_W-1:0] expected_index_q;
    logic [2:0] valid_count_q;
    logic [INDEX_W-1:0] best_index_q [0:4];
    logic signed [LOGIT_W-1:0] best_logit_q [0:4];

    logic input_fire;
    logic result_fire;
    logic input_protocol_ok;
    logic [4:0] beats_entry;
    logic [2:0] insertion_rank;
    logic insert_in_top5;

    assign in_ready = !fault_q && !result_valid_q;
    assign input_fire = in_valid && in_ready;
    assign result_fire = result_valid_q && result_ready;
    assign result_valid = result_valid_q;
    assign fault = fault_q;
    assign busy = (accepted_q != 0) && !result_valid_q && !fault_q;
    assign accepted_logits = accepted_q;

    assign input_protocol_ok =
        (in_index == expected_index_q) &&
        (in_last == (expected_index_q == INDEX_W'(CLASS_COUNT - 1)));

    always_comb begin : p_rank
        integer rank_i;
        beats_entry = '0;
        for (rank_i = 0; rank_i < 5; rank_i = rank_i + 1)
            beats_entry[rank_i] =
                (rank_i >= valid_count_q) ||
                ($signed(in_logit) > $signed(best_logit_q[rank_i]));

        insertion_rank = 3'd5;
        for (rank_i = 4; rank_i >= 0; rank_i = rank_i - 1)
            if (beats_entry[rank_i])
                insertion_rank = 3'(rank_i);
        insert_in_top5 = insertion_rank < 5;
    end

    always_comb begin : p_outputs
        integer out_i;
        top5_indices = '0;
        top5_logits = '0;
        for (out_i = 0; out_i < 5; out_i = out_i + 1) begin
            top5_indices[out_i*INDEX_W +: INDEX_W] = best_index_q[out_i];
            top5_logits[out_i*LOGIT_W +: LOGIT_W] = best_logit_q[out_i];
        end
    end

    always_ff @(posedge clk) begin : p_state
        integer state_i;
        if (!rst_n) begin
            fault_q <= 1'b0;
            result_valid_q <= 1'b0;
            accepted_q <= '0;
            expected_index_q <= '0;
            valid_count_q <= '0;
            completed_frames <= '0;
            for (state_i = 0; state_i < 5; state_i = state_i + 1) begin
                best_index_q[state_i] <= '0;
                best_logit_q[state_i] <= '0;
            end
        end else if (clear) begin
            fault_q <= 1'b0;
            result_valid_q <= 1'b0;
            accepted_q <= '0;
            expected_index_q <= '0;
            valid_count_q <= '0;
            for (state_i = 0; state_i < 5; state_i = state_i + 1) begin
                best_index_q[state_i] <= '0;
                best_logit_q[state_i] <= '0;
            end
        end else begin
            if (result_fire) begin
                result_valid_q <= 1'b0;
                accepted_q <= '0;
                expected_index_q <= '0;
                valid_count_q <= '0;
                for (state_i = 0; state_i < 5; state_i = state_i + 1) begin
                    best_index_q[state_i] <= '0;
                    best_logit_q[state_i] <= '0;
                end
            end

            if (input_fire) begin
                if (!input_protocol_ok) begin
                    fault_q <= 1'b1;
                end else begin
                    accepted_q <= accepted_q + 1'b1;
                    expected_index_q <= expected_index_q + 1'b1;
                    if (valid_count_q < 5)
                        valid_count_q <= valid_count_q + 1'b1;

                    if (insert_in_top5) begin
                        for (state_i = 4; state_i > 0; state_i = state_i - 1)
                            if (state_i > insertion_rank) begin
                                best_index_q[state_i] <= best_index_q[state_i-1];
                                best_logit_q[state_i] <= best_logit_q[state_i-1];
                            end
                        best_index_q[insertion_rank] <= in_index;
                        best_logit_q[insertion_rank] <= in_logit;
                    end

                    if (in_last) begin
                        result_valid_q <= 1'b1;
                        completed_frames <= completed_frames + 64'd1;
                    end
                end
            end
        end
    end
endmodule
