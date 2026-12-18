`timescale 1ns/1ps

// Bit-exact vector datapath for the production 16-output RGB 7x7 stem.
//
// The standalone proof established that the serial output-channel loop in
// v5_conv_stem_snn_core can be replaced by 16 parallel output lanes without
// changing its fixed-point contract.  v5_conv_stem16_snn_core now uses this
// unchanged arithmetic pipeline in the production Conv path:
//
//   signed Q6 pixel[3] x signed Q6 weight[16][3]
//   -> 48 registered signed 10x10 products per accepted tap
//   -> 16 registered three-product reductions
//   -> 16 signed 48-bit, two's-complement wrapping accumulators
//   -> symmetric round-away-from-zero >>> 6, signed-10 saturation
//   -> MultiSpike code 0..4
//
// Exactly 49 valid taps form one output position.  Bubbles are legal and the
// input can accept one valid tap on every clock (II=1).  clear synchronously
// aborts a partial position and flushes every pipeline-valid bit.
module v5_rgb_stem16_vector_datapath #(
    parameter integer BW_X = 10,
    parameter integer BW_W = 10,
    parameter integer BW_ACC = 48,
    parameter integer OUT_C = 16,
    parameter integer RGB_C = 3,
    parameter integer TAPS = 49,
    parameter integer OUT_SHIFT = 6,
    parameter integer TAP_COUNT_W = $clog2(TAPS + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic position_start,
    input  logic [OUT_C*BW_ACC-1:0] bias_vec,
    output logic position_busy,

    input  logic tap_valid,
    output logic tap_ready,
    input  logic tap_last,
    input  logic [RGB_C*BW_X-1:0] pixel_q6_vec,
    input  logic [OUT_C*RGB_C*BW_W-1:0] weight_q6_vec,
    output logic [TAP_COUNT_W-1:0] accepted_taps,

    output logic result_valid,
    output logic [OUT_C*BW_ACC-1:0] result_acc_vec,
    output logic [OUT_C*32-1:0] result_value_q6_vec,
    output logic [OUT_C*3-1:0] result_spike_q0_vec
);
    localparam integer PRODUCT_W = BW_X + BW_W;

    logic position_active_q;
    logic input_closed_q;
    logic accept_tap;

    // Stage I: registered broadcast pixel and per-output weights.
    logic signed [BW_X-1:0] input_pixel_q [0:RGB_C-1];
    logic signed [BW_W-1:0] input_weight_q [0:OUT_C-1][0:RGB_C-1];
    logic input_valid_q;
    logic input_last_q;

    // Stage P: 16 outputs x 3 RGB products.  USE_DSP documents and enforces
    // the intended 48-DSP proof mapping on Zynq-7000.
    (* use_dsp = "yes" *)
    logic signed [PRODUCT_W-1:0] product_q [0:OUT_C-1][0:RGB_C-1];
    logic product_valid_q;
    logic product_last_q;

    // Stage R: one registered three-product reduction per output channel.
    logic signed [BW_ACC-1:0] reduction_q [0:OUT_C-1];
    logic reduction_valid_q;
    logic reduction_last_q;

    // Stage A/Q: wrapping accumulator, then an isolated final accumulator
    // register feeding quantization and output registers.
    logic signed [BW_ACC-1:0] accumulator_q [0:OUT_C-1];
    logic signed [BW_ACC-1:0] final_acc_q [0:OUT_C-1];
    logic final_valid_q;
    logic signed [31:0] quantized_q6_q [0:OUT_C-1];
    logic quantized_valid_q;

    assign position_busy = position_active_q;
    assign tap_ready = position_active_q && !input_closed_q && !clear;
    assign accept_tap = tap_valid && tap_ready;

    function automatic logic signed [BW_ACC-1:0] product_to_acc(
        input logic signed [PRODUCT_W-1:0] value
    );
        begin
            product_to_acc =
                {{(BW_ACC-PRODUCT_W){value[PRODUCT_W-1]}}, value};
        end
    endfunction

    function automatic logic signed [BW_ACC-1:0] reduce_rgb_products(
        input logic signed [PRODUCT_W-1:0] product0,
        input logic signed [PRODUCT_W-1:0] product1,
        input logic signed [PRODUCT_W-1:0] product2
    );
        logic signed [PRODUCT_W:0] pair_sum;
        logic signed [PRODUCT_W+1:0] triple_sum;
        begin
            pair_sum = product0 + product1;
            triple_sum = pair_sum + product2;
            reduce_rgb_products =
                {{(BW_ACC-(PRODUCT_W+2)){triple_sum[PRODUCT_W+1]}},
                 triple_sum};
        end
    endfunction

    // Bit-for-bit copy of the legacy stem's signed rounding/saturation rule.
    function automatic logic signed [31:0] round_shift_sat10(
        input logic signed [BW_ACC-1:0] value
    );
        logic signed [16:0] bounded_value;
        logic signed [16:0] magnitude;
        logic signed [16:0] rounded_value;
        begin
            // Exact algebraic specialization of the legacy 64-bit function
            // for OUT_SHIFT=6.  Positive values first round above +511 at
            // 32736; negative values first round below -512 at -32800.
            // Outside those thresholds saturation is known without a wide
            // add/absolute-value chain.  The remaining interval fits signed
            // 17 bits, reducing the timed carry chain while preserving every
            // possible signed 48-bit input value, including overflow wraps.
            if (value >= BW_ACC'(32736)) begin
                round_shift_sat10 = 32'sd511;
            end else if (value <= -BW_ACC'(32800)) begin
                round_shift_sat10 = -32'sd512;
            end else begin
                bounded_value = $signed(value[16:0]);
                if (bounded_value >= 0) begin
                    rounded_value = (bounded_value + 17'sd32) >>> 6;
                end else begin
                    magnitude = -bounded_value;
                    rounded_value = -((magnitude + 17'sd32) >>> 6);
                end
                round_shift_sat10 =
                    {{15{rounded_value[16]}}, rounded_value};
            end
        end
    endfunction

    function automatic logic [2:0] spike_q6_to_q0(
        input logic signed [31:0] value_q6
    );
        begin
            if (value_q6 < 0)
                spike_q6_to_q0 = 3'd0;
            else if (value_q6 > 32'sd256)
                spike_q6_to_q0 = 3'd4;
            else
                spike_q6_to_q0 = 3'((value_q6 + 32'sd32) >>> 6);
        end
    endfunction

    always_ff @(posedge clk) begin : p_vector_pipeline
        integer out_index;
        integer rgb_index;

        result_valid <= 1'b0;

        if (!rst_n || clear) begin
            position_active_q <= 1'b0;
            input_closed_q <= 1'b0;
            accepted_taps <= '0;
            input_valid_q <= 1'b0;
            input_last_q <= 1'b0;
            product_valid_q <= 1'b0;
            product_last_q <= 1'b0;
            reduction_valid_q <= 1'b0;
            reduction_last_q <= 1'b0;
            final_valid_q <= 1'b0;
            quantized_valid_q <= 1'b0;
            result_valid <= 1'b0;
            result_acc_vec <= '0;
            result_value_q6_vec <= '0;
            result_spike_q0_vec <= '0;
            for (out_index = 0; out_index < OUT_C; out_index = out_index + 1) begin
                accumulator_q[out_index] <= '0;
                final_acc_q[out_index] <= '0;
                quantized_q6_q[out_index] <= '0;
                reduction_q[out_index] <= '0;
                for (rgb_index = 0; rgb_index < RGB_C; rgb_index = rgb_index + 1) begin
                    input_weight_q[out_index][rgb_index] <= '0;
                    product_q[out_index][rgb_index] <= '0;
                end
            end
            for (rgb_index = 0; rgb_index < RGB_C; rgb_index = rgb_index + 1)
                input_pixel_q[rgb_index] <= '0;
        end else begin
            // Pipeline valid/last bits advance even through bubbles.
            input_valid_q <= accept_tap;
            product_valid_q <= input_valid_q;
            product_last_q <= input_last_q;
            reduction_valid_q <= product_valid_q;
            reduction_last_q <= product_last_q;
            final_valid_q <= 1'b0;
            quantized_valid_q <= final_valid_q;

            if (position_start) begin
                position_active_q <= 1'b1;
                input_closed_q <= 1'b0;
                accepted_taps <= '0;
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1)
                    accumulator_q[out_index] <=
                        $signed(bias_vec[out_index*BW_ACC +: BW_ACC]);
            end

            if (accept_tap) begin
                for (rgb_index = 0; rgb_index < RGB_C; rgb_index = rgb_index + 1)
                    input_pixel_q[rgb_index] <=
                        $signed(pixel_q6_vec[rgb_index*BW_X +: BW_X]);
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1)
                    for (rgb_index = 0; rgb_index < RGB_C; rgb_index = rgb_index + 1)
                        input_weight_q[out_index][rgb_index] <=
                            $signed(weight_q6_vec[
                                (out_index*RGB_C+rgb_index)*BW_W +: BW_W]);
                // tap_last participates in the hardware retirement contract;
                // the count independently prevents early/extra taps.
                input_last_q <= tap_last && (accepted_taps == TAPS-1);
                accepted_taps <= accepted_taps + 1'b1;
                if (accepted_taps == TAPS-1)
                    input_closed_q <= 1'b1;
            end else begin
                input_last_q <= 1'b0;
            end

            if (input_valid_q) begin
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1)
                    for (rgb_index = 0; rgb_index < RGB_C; rgb_index = rgb_index + 1)
                        product_q[out_index][rgb_index] <=
                            $signed(input_pixel_q[rgb_index]) *
                            $signed(input_weight_q[out_index][rgb_index]);
            end

            if (product_valid_q) begin
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1)
                    reduction_q[out_index] <=
                        reduce_rgb_products(product_q[out_index][0],
                                            product_q[out_index][1],
                                            product_q[out_index][2]);
            end

            if (reduction_valid_q) begin
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1) begin
                    // BW_ACC-sized assignment intentionally preserves the
                    // legacy two's-complement overflow/wrap behavior.
                    if (reduction_last_q)
                        final_acc_q[out_index] <=
                            accumulator_q[out_index] + reduction_q[out_index];
                    else
                        accumulator_q[out_index] <=
                            accumulator_q[out_index] + reduction_q[out_index];
                end
                if (reduction_last_q)
                    final_valid_q <= 1'b1;
            end

            if (final_valid_q) begin
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1) begin
                    quantized_q6_q[out_index] <=
                        round_shift_sat10(final_acc_q[out_index]);
                    result_acc_vec[out_index*BW_ACC +: BW_ACC] <=
                        final_acc_q[out_index];
                end
            end

            // The Q6 round/saturate result is a dedicated register boundary.
            // Only the small 10-bit-domain MultiSpike conversion remains on
            // the following output stage.
            if (quantized_valid_q) begin
                result_valid <= 1'b1;
                position_active_q <= 1'b0;
                input_closed_q <= 1'b0;
                for (out_index = 0; out_index < OUT_C; out_index = out_index + 1) begin
                    result_value_q6_vec[out_index*32 +: 32] <=
                        quantized_q6_q[out_index];
                    result_spike_q0_vec[out_index*3 +: 3] <=
                        spike_q6_to_q0(quantized_q6_q[out_index]);
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((BW_X != 10) || (BW_W != 10) || (BW_ACC != 48) ||
            (OUT_C != 16) || (RGB_C != 3) || (TAPS != 49) ||
            (OUT_SHIFT != 6))
            $fatal(1, "v5_rgb_stem16_vector_datapath: unsupported proof parameters");
    end

    always_ff @(posedge clk) begin
        integer assert_out;
        integer assert_rgb;
        if (rst_n && !clear) begin
            if (position_start && position_active_q)
                $fatal(1, "v5_rgb_stem16_vector_datapath: start while busy");
            if (tap_valid && !tap_ready)
                $fatal(1, "v5_rgb_stem16_vector_datapath: tap without ready");
            if (accept_tap &&
                (tap_last != (accepted_taps == TAPS-1)))
                $fatal(1,
                    "v5_rgb_stem16_vector_datapath: tail mismatch accepted=%0d tap_last=%0b",
                    accepted_taps, tap_last);
            if (reduction_valid_q && reduction_last_q &&
                (accepted_taps != TAPS))
                $fatal(1,
                    "v5_rgb_stem16_vector_datapath: final reduction before 49 taps accepted=%0d",
                    accepted_taps);
            if (input_valid_q) begin
                for (assert_rgb = 0; assert_rgb < RGB_C; assert_rgb = assert_rgb + 1)
                    if ($isunknown(input_pixel_q[assert_rgb]))
                        $fatal(1, "stem16 unknown input pixel rgb=%0d", assert_rgb);
                for (assert_out = 0; assert_out < OUT_C; assert_out = assert_out + 1)
                    for (assert_rgb = 0; assert_rgb < RGB_C; assert_rgb = assert_rgb + 1)
                        if ($isunknown(input_weight_q[assert_out][assert_rgb]))
                            $fatal(1,
                                "stem16 unknown input weight out=%0d rgb=%0d accepted=%0d bus=%h",
                                assert_out, assert_rgb, accepted_taps,
                                weight_q6_vec[
                                    (assert_out*RGB_C+assert_rgb)*BW_W +: BW_W]);
            end
            if (product_valid_q)
                for (assert_out = 0; assert_out < OUT_C; assert_out = assert_out + 1)
                    for (assert_rgb = 0; assert_rgb < RGB_C; assert_rgb = assert_rgb + 1)
                        if ($isunknown(product_q[assert_out][assert_rgb]))
                            $fatal(1, "stem16 unknown product out=%0d rgb=%0d",
                                   assert_out, assert_rgb);
            if (reduction_valid_q)
                for (assert_out = 0; assert_out < OUT_C; assert_out = assert_out + 1)
                    if ($isunknown(reduction_q[assert_out]))
                        $fatal(1,
                            "stem16 unknown reduction out=%0d r=%h p0=%h p1=%h p2=%h e0=%h e1=%h e2=%h",
                            assert_out, reduction_q[assert_out],
                            product_q[assert_out][0],
                            product_q[assert_out][1], product_q[assert_out][2],
                            product_to_acc(product_q[assert_out][0]),
                            product_to_acc(product_q[assert_out][1]),
                            product_to_acc(product_q[assert_out][2]));
        end
    end
    // synthesis translate_on
`endif

endmodule
