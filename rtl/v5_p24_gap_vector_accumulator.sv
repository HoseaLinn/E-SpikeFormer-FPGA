`timescale 1ns/1ps

// P24-native Stage4 output -> GAP boundary.
//
// The weighted layer emits one contiguous P24 channel tile for every spatial
// position.  This block keeps 24 signed accumulators, accepts that native
// order at one batch/cycle, and performs four exact restoring divisions in
// parallel after each 196-position tile.  Only one P24 GAP record is emitted
// per tile; no 192x196 frame RAM or DDR replay is required.
module v5_p24_gap_vector_accumulator #(
    parameter integer PE_COUNT = 24,
    parameter integer DIV_LANES = 4,
    parameter integer CHANNELS = 192,
    parameter integer POSITIONS = 196,
    parameter integer VALUE_W = 32,
    parameter integer SUM_W = 40,
    parameter integer CHANNEL_W =
        (CHANNELS <= 1) ? 1 : $clog2(CHANNELS + 1),
    parameter integer POS_W =
        (POSITIONS <= 1) ? 1 : $clog2(POSITIONS)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    output logic clear_ready,

    input  logic frame_begin_valid,
    output logic frame_begin_ready,

    input  logic in_valid,
    output logic in_ready,
    input  logic [POS_W-1:0] in_position,
    input  logic [CHANNEL_W-1:0] in_output_base,
    input  logic [PE_COUNT-1:0] in_pe_mask,
    input  logic [PE_COUNT*VALUE_W-1:0] in_value_q6,

    output logic out_valid,
    input  logic out_ready,
    output logic [CHANNEL_W-1:0] out_output_base,
    output logic [PE_COUNT-1:0] out_pe_mask,
    output logic [PE_COUNT*VALUE_W-1:0] out_value_q6,
    output logic [PE_COUNT*3-1:0] out_spike_q0,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] run_cycles,
    output logic [63:0] input_batches,
    output logic [63:0] input_scalars,
    output logic [63:0] divide_cycles,
    output logic [63:0] output_batches,
    output logic [63:0] legacy_ddr_requests
);
    localparam integer TILES = CHANNELS / PE_COUNT;
    localparam integer DIV_W = SUM_W + 1;
    localparam integer DIV_COUNT_W = $clog2(DIV_W + 1);
    // Restoring division maintains 0<=remainder<POSITIONS after each bit.
    // Only the shifted trial needs one extra bit; the numerator stays wide.
    localparam integer REM_W=(POSITIONS<=1)?1:$clog2(POSITIONS);

    typedef enum logic [2:0] {
        S_IDLE     = 3'd0,
        S_ACCUM    = 3'd1,
        S_DIV_LOAD = 3'd2,
        S_DIV_RUN  = 3'd3,
        S_OUTPUT   = 3'd4,
        S_DONE     = 3'd5,
        S_DIV_SPIKE = 3'd6,
        S_FAULT    = 3'd7
    } state_t;

    state_t state_q;
    logic fault_q;
    logic [POS_W-1:0] expected_position_q;
    logic [CHANNEL_W-1:0] expected_base_q;
    logic [$clog2(PE_COUNT)-1:0] divide_base_q;

    logic signed [SUM_W-1:0] accumulator_q [0:PE_COUNT-1];
    logic signed [VALUE_W-1:0] result_q6_q [0:PE_COUNT-1];
    logic [2:0] result_spike_q [0:PE_COUNT-1];

    logic [DIV_LANES-1:0] divider_negative_q;
    logic [DIV_W-1:0] divider_numerator_q [0:DIV_LANES-1];
    logic [DIV_W-1:0] divider_quotient_q [0:DIV_LANES-1];
    logic [REM_W-1:0] divider_remainder_q [0:DIV_LANES-1];
    logic [DIV_COUNT_W-1:0] divider_count_q;

    logic [REM_W:0] remainder_shift [0:DIV_LANES-1];
    logic quotient_bit_next [0:DIV_LANES-1];
    logic [REM_W:0] remainder_next [0:DIV_LANES-1];
    logic [DIV_W-1:0] numerator_next [0:DIV_LANES-1];
    logic [DIV_W-1:0] quotient_next [0:DIV_LANES-1];
    logic signed [VALUE_W-1:0] signed_result_next [0:DIV_LANES-1];

    logic in_fire;
    logic out_fire;
    logic input_order_ok;
    logic clear_fire;

    function automatic logic [2:0] q6_to_multispike(
        input logic signed [VALUE_W-1:0] value_q6
    );
        begin
            // Exact form of round(clamp(value_q6, 0, 256) / 64).  Using
            // only the sign, the positive overflow bits and bits [7:5]
            // avoids rebuilding a VALUE_W-wide compare/add carry chain after
            // the registered result_q6 boundary.
            if (value_q6[VALUE_W-1]) begin
                q6_to_multispike = 3'd0;
            end else if (|value_q6[VALUE_W-2:8]) begin
                q6_to_multispike = 3'd4;
            end else begin
                unique case (value_q6[7:5])
                    3'b000:         q6_to_multispike = 3'd0;
                    3'b001, 3'b010: q6_to_multispike = 3'd1;
                    3'b011, 3'b100: q6_to_multispike = 3'd2;
                    3'b101, 3'b110: q6_to_multispike = 3'd3;
                    default:        q6_to_multispike = 3'd4;
                endcase
            end
        end
    endfunction

    assign clear_ready = (state_q == S_IDLE) || (state_q == S_FAULT);
    assign clear_fire = clear && clear_ready;
    assign frame_begin_ready = rst_n && !clear && (state_q == S_IDLE) &&
                               !fault_q;
    assign in_ready = (state_q == S_ACCUM) && !fault_q;
    assign in_fire = in_valid && in_ready;
    assign input_order_ok =
        (in_position == expected_position_q) &&
        (in_output_base == expected_base_q) &&
        (in_pe_mask == {PE_COUNT{1'b1}});
    assign out_valid = (state_q == S_OUTPUT) && !fault_q;
    assign out_fire = out_valid && out_ready;
    assign out_output_base = expected_base_q;
    assign out_pe_mask = {PE_COUNT{1'b1}};
    assign busy = (state_q != S_IDLE) && (state_q != S_FAULT);
    assign fault = fault_q;
    assign legacy_ddr_requests = 64'd0;

    always_comb begin : output_pack
        integer pack_lane;
        out_value_q6 = '0;
        out_spike_q0 = '0;
        for (pack_lane = 0; pack_lane < PE_COUNT;
             pack_lane = pack_lane + 1) begin
            out_value_q6[pack_lane*VALUE_W +: VALUE_W] =
                result_q6_q[pack_lane];
            out_spike_q0[pack_lane*3 +: 3] =
                result_spike_q[pack_lane];
        end
    end

    always_comb begin : divider_next_logic
        integer comb_div;
        for (comb_div = 0; comb_div < DIV_LANES;
             comb_div = comb_div + 1) begin
            remainder_shift[comb_div] = {
                divider_remainder_q[comb_div],
                divider_numerator_q[comb_div][DIV_W-1]
            };
            quotient_bit_next[comb_div] =
                remainder_shift[comb_div] >= (REM_W+1)'(POSITIONS);
            remainder_next[comb_div] = quotient_bit_next[comb_div] ?
                remainder_shift[comb_div] - (REM_W+1)'(POSITIONS) :
                remainder_shift[comb_div];
            numerator_next[comb_div] = {
                divider_numerator_q[comb_div][DIV_W-2:0], 1'b0
            };
            quotient_next[comb_div] = {
                divider_quotient_q[comb_div][DIV_W-2:0],
                quotient_bit_next[comb_div]
            };
            signed_result_next[comb_div] =
                divider_negative_q[comb_div] ?
                -$signed(quotient_next[comb_div][VALUE_W-1:0]) :
                $signed(quotient_next[comb_div][VALUE_W-1:0]);
        end
    end

    // The accumulator payload deliberately has no reset/clear/frame-begin
    // branch.  A legal position-zero transfer overwrites every payload bit,
    // so reset and recovery only need to invalidate/control the transaction.
    // Keeping this in its own process also prevents synthesis from folding
    // rst_n/clear into the 960 accumulator clock enables.
    always_ff @(posedge clk) begin : accumulator_datapath
        logic signed [SUM_W-1:0] accumulator_input_extended;
        integer accumulator_lane;
        if (in_fire && input_order_ok) begin
            for (accumulator_lane = 0; accumulator_lane < PE_COUNT;
                 accumulator_lane = accumulator_lane + 1) begin
                accumulator_input_extended = {
                    {(SUM_W-VALUE_W){
                        in_value_q6[
                            accumulator_lane*VALUE_W + VALUE_W-1]
                    }},
                    in_value_q6[
                        accumulator_lane*VALUE_W +: VALUE_W]
                };
                if (expected_position_q == 0)
                    accumulator_q[accumulator_lane] <=
                        accumulator_input_extended;
                else
                    accumulator_q[accumulator_lane] <=
                        accumulator_q[accumulator_lane] +
                        accumulator_input_extended;
            end
        end
    end

    always_ff @(posedge clk) begin : state_and_datapath
        logic signed [SUM_W:0] guarded_sum;
        logic [DIV_W-1:0] rounded_magnitude;
        integer selected_lane;
        integer state_lane;
        integer state_div;

        done <= 1'b0;
        if (!rst_n) begin
            state_q <= S_IDLE;
            fault_q <= 1'b0;
            expected_position_q <= '0;
            expected_base_q <= '0;
            divide_base_q <= '0;
            divider_negative_q <= '0;
            divider_count_q <= '0;
            run_cycles <= '0;
            input_batches <= '0;
            input_scalars <= '0;
            divide_cycles <= '0;
            output_batches <= '0;
            for (state_lane = 0; state_lane < PE_COUNT;
                 state_lane = state_lane + 1) begin
                result_q6_q[state_lane] <= '0;
                result_spike_q[state_lane] <= '0;
            end
            for (state_div = 0; state_div < DIV_LANES;
                 state_div = state_div + 1) begin
                divider_numerator_q[state_div] <= '0;
                divider_quotient_q[state_div] <= '0;
                divider_remainder_q[state_div] <= '0;
            end
        end else begin
            if (busy)
                run_cycles <= run_cycles + 64'd1;

            if (clear_fire) begin
                state_q <= S_IDLE;
                fault_q <= 1'b0;
                expected_position_q <= '0;
                expected_base_q <= '0;
                divide_base_q <= '0;
                divider_negative_q <= '0;
                divider_count_q <= '0;
                run_cycles <= '0;
                input_batches <= '0;
                input_scalars <= '0;
                divide_cycles <= '0;
                output_batches <= '0;
                for (state_lane = 0; state_lane < PE_COUNT;
                     state_lane = state_lane + 1) begin
                    result_q6_q[state_lane] <= '0;
                    result_spike_q[state_lane] <= '0;
                end
            end else begin
                unique case (state_q)
                    S_IDLE: begin
                        if (frame_begin_valid && frame_begin_ready) begin
                            expected_position_q <= '0;
                            expected_base_q <= '0;
                            divide_base_q <= '0;
                            run_cycles <= '0;
                            input_batches <= '0;
                            input_scalars <= '0;
                            divide_cycles <= '0;
                            output_batches <= '0;
                            state_q <= S_ACCUM;
                        end
                    end

                    S_ACCUM: begin
                        if (in_fire) begin
                            if (!input_order_ok) begin
                                fault_q <= 1'b1;
                                state_q <= S_FAULT;
                            end else begin
                                input_batches <= input_batches + 64'd1;
                                input_scalars <=
                                    input_scalars + 64'(PE_COUNT);
                                if (expected_position_q == POSITIONS - 1) begin
                                    expected_position_q <= '0;
                                    divide_base_q <= '0;
                                    state_q <= S_DIV_LOAD;
                                end else begin
                                    expected_position_q <=
                                        expected_position_q + 1'b1;
                                end
                            end
                        end
                    end

                    S_DIV_LOAD: begin
                        // The preceding divider group has already crossed the
                        // result_q6 register wall.  Quantize it while the next
                        // four dividers are loaded, hiding every intermediate
                        // group's quantization latency in an existing cycle.
                        if (divide_base_q != 0) begin
                            for (state_div = 0; state_div < DIV_LANES;
                                 state_div = state_div + 1) begin
                                selected_lane = divide_base_q - DIV_LANES +
                                                state_div;
                                result_spike_q[selected_lane] <=
                                    q6_to_multispike(
                                        result_q6_q[selected_lane]);
                            end
                        end
                        for (state_div = 0; state_div < DIV_LANES;
                             state_div = state_div + 1) begin
                            selected_lane = divide_base_q + state_div;
                            guarded_sum = {
                                accumulator_q[selected_lane][SUM_W-1],
                                accumulator_q[selected_lane]
                            };
                            rounded_magnitude = (guarded_sum < 0) ?
                                $unsigned(-guarded_sum) + DIV_W'(POSITIONS/2) :
                                $unsigned(guarded_sum) + DIV_W'(POSITIONS/2);
                            divider_negative_q[state_div] <=
                                (guarded_sum < 0);
                            divider_numerator_q[state_div] <=
                                rounded_magnitude;
                            divider_quotient_q[state_div] <= '0;
                            divider_remainder_q[state_div] <= '0;
                        end
                        divider_count_q <= DIV_COUNT_W'(DIV_W);
                        state_q <= S_DIV_RUN;
                    end

                    S_DIV_RUN: begin
                        divide_cycles <= divide_cycles + 64'd1;
                        for (state_div = 0; state_div < DIV_LANES;
                             state_div = state_div + 1) begin
                            divider_numerator_q[state_div] <=
                                numerator_next[state_div];
                            divider_quotient_q[state_div] <=
                                quotient_next[state_div];
                            divider_remainder_q[state_div] <=
                                remainder_next[state_div];
                        end
                        if (divider_count_q == 1) begin
                            for (state_div = 0;
                                 state_div < DIV_LANES;
                                 state_div = state_div + 1) begin
                                selected_lane = divide_base_q + state_div;
                                result_q6_q[selected_lane] <=
                                    signed_result_next[state_div];
                            end
                            if (divide_base_q == PE_COUNT - DIV_LANES) begin
                                state_q <= S_DIV_SPIKE;
                            end else begin
                                divide_base_q <=
                                    divide_base_q + DIV_LANES;
                                state_q <= S_DIV_LOAD;
                            end
                        end else begin
                            divider_count_q <= divider_count_q - 1'b1;
                        end
                    end

                    S_DIV_SPIKE: begin
                        // Only the final divider group lacks a following
                        // S_DIV_LOAD slot.  Pay one registered quantization
                        // cycle per output tile, then expose the complete P24
                        // record.
                        for (state_div = 0; state_div < DIV_LANES;
                             state_div = state_div + 1) begin
                            selected_lane = divide_base_q + state_div;
                            result_spike_q[selected_lane] <=
                                q6_to_multispike(
                                    result_q6_q[selected_lane]);
                        end
                        state_q <= S_OUTPUT;
                    end

                    S_OUTPUT: begin
                        if (out_fire) begin
                            output_batches <= output_batches + 64'd1;
                            if (expected_base_q == CHANNELS - PE_COUNT) begin
                                state_q <= S_DONE;
                            end else begin
                                expected_base_q <=
                                    expected_base_q + PE_COUNT;
                                state_q <= S_ACCUM;
                            end
                        end
                    end

                    S_DONE: begin
                        done <= 1'b1;
                        state_q <= S_IDLE;
                    end

                    S_FAULT: state_q <= S_FAULT;
                    default: begin
                        fault_q <= 1'b1;
                        state_q <= S_FAULT;
                    end
                endcase
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic out_stalled_q;
    logic seed_check_q;
    logic [PE_COUNT*SUM_W-1:0] seed_expected_q;
    logic [CHANNEL_W+PE_COUNT+PE_COUNT*VALUE_W+PE_COUNT*3-1:0]
        out_hold_q;
    initial begin
        if ((PE_COUNT != 24) || (DIV_LANES != 4) ||
            (CHANNELS != 192) || (POSITIONS != 196) ||
            (VALUE_W != 32) || (SUM_W < 40) ||
            ((PE_COUNT % DIV_LANES) != 0) ||
            ((CHANNELS % PE_COUNT) != 0))
            $fatal(1, "P24_GAP_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            out_stalled_q <= 1'b0;
            out_hold_q <= '0;
            seed_check_q <= 1'b0;
            seed_expected_q <= '0;
        end else begin
            if (seed_check_q)
                for (integer seed_lane = 0; seed_lane < PE_COUNT;
                     seed_lane = seed_lane + 1)
                    if (accumulator_q[seed_lane] !==
                        seed_expected_q[seed_lane*SUM_W +: SUM_W])
                        $fatal(1, "P24_GAP_POSITION0_SEED_MISMATCH");
            seed_check_q <= in_fire && input_order_ok &&
                            (expected_position_q == 0);
            if (in_fire && input_order_ok &&
                (expected_position_q == 0))
                for (integer seed_lane = 0; seed_lane < PE_COUNT;
                     seed_lane = seed_lane + 1)
                    seed_expected_q[seed_lane*SUM_W +: SUM_W] <= {
                        {(SUM_W-VALUE_W){
                            in_value_q6[seed_lane*VALUE_W + VALUE_W-1]
                        }},
                        in_value_q6[seed_lane*VALUE_W +: VALUE_W]
                    };
            if (out_stalled_q &&
                ((!out_valid) ||
                 ({out_output_base, out_pe_mask, out_value_q6,
                   out_spike_q0} !== out_hold_q)))
                $fatal(1, "P24_GAP_OUTPUT_STALL_UNSTABLE");
            out_stalled_q <= out_valid && !out_ready;
            if (out_valid && !out_ready)
                out_hold_q <= {out_output_base, out_pe_mask,
                               out_value_q6, out_spike_q0};
            if (in_fire && !input_order_ok)
                $display("P24_GAP_EXPECTED_ORDER_FAULT");
            if (legacy_ddr_requests != 0)
                $fatal(1, "P24_GAP_LEGACY_DDR_NONZERO");
            if (done && (fault || busy || out_valid))
                $fatal(1, "P24_GAP_INVALID_DONE");
            if (state_q == S_DIV_RUN)
                for (integer rem_lane = 0; rem_lane < DIV_LANES; rem_lane++)
                    if (divider_remainder_q[rem_lane] >= POSITIONS)
                        $fatal(1, "P24_GAP_REMAINDER_BOUND");
            if ((state_q == S_DIV_RUN) && (divider_count_q == 1))
                for (integer sim_div = 0; sim_div < DIV_LANES;
                     sim_div = sim_div + 1)
                    if (|quotient_next[sim_div][DIV_W-1:VALUE_W])
                        $fatal(1, "P24_GAP_QUOTIENT_OVERFLOW");
        end
    end
    // synthesis translate_on
`endif
endmodule
