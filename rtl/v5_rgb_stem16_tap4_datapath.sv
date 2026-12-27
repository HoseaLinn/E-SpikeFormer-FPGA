`timescale 1ns/1ps

// Bit-exact four-tap-per-clock datapath for the 16-output RGB 7x7 stem.
//
// A group contains four adjacent kernel columns from one kernel row.  The
// second group of each row contains only columns 4..6; its fourth pixel and
// weight lane are forced to zero by the parent.  Each accepted group performs
// 16 outputs x 4 taps x 3 RGB signed products (192 multipliers).  Four
// three-product reductions are added with explicit 48-bit two's-complement
// wrapping, so the result is identical to applying the legacy tap updates in
// order modulo 2**48.
module v5_rgb_stem16_tap4_datapath #(
    parameter integer NATIVE_INPUT_DSP = 0,
    parameter integer BW_X = 10,
    parameter integer BW_W = 10,
    parameter integer BW_ACC = 48,
    parameter integer OUT_C = 16,
    parameter integer RGB_C = 3,
    parameter integer TAP_LANES = 4,
    parameter integer GROUPS = 14,
    parameter integer OUT_SHIFT = 6,
    parameter integer GROUP_COUNT_W = $clog2(GROUPS + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic position_start,
    input  logic [OUT_C*BW_ACC-1:0] bias_vec,
    output logic position_busy,
    output logic accumulation_done,     // result_valid follows two clocks later

    input  logic group_valid,
    output logic group_ready,
    input  logic group_last,
    input  logic [TAP_LANES*RGB_C*BW_X-1:0] pixel_q6_vec,
    input  logic [OUT_C*TAP_LANES*RGB_C*BW_W-1:0] weight_q6_vec,
    output logic [GROUP_COUNT_W-1:0] accepted_groups,

    output logic result_valid,
    output logic [OUT_C*BW_ACC-1:0] result_acc_vec,
    output logic [OUT_C*32-1:0] result_value_q6_vec,
    output logic [OUT_C*3-1:0] result_spike_q0_vec
);
    localparam integer PRODUCT_W = BW_X + BW_W;
    localparam integer PIXEL_BANKS = 4;
    localparam integer OUTPUTS_PER_PIXEL_BANK = OUT_C / PIXEL_BANKS;
    localparam integer LANE_SUM_W = PRODUCT_W + 2;
    localparam integer PAIR_SUM_W = LANE_SUM_W + 1;

    logic position_active_q;
    logic input_closed_q;
    logic accept_group;

    // Replicate the complete 4xRGB input wall once per static four-output
    // bank.  Every bank captures the same accepted group; the generate-time
    // out_index/OUTPUTS_PER_PIXEL_BANK selection keeps each wall local to 48
    // DSP inputs without adding a protocol stage or a run-time selector.
    (* keep = "true", dont_touch = "true",
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic signed [BW_X-1:0]
        input_pixel_bank_q
            [0:PIXEL_BANKS-1][0:TAP_LANES-1][0:RGB_C-1];
    logic signed [BW_W-1:0]
        input_weight_q [0:OUT_C-1][0:TAP_LANES-1][0:RGB_C-1];
    logic input_valid_q;
    logic input_last_q;

    // The 84 explicit DSPs supply the products. Keep the small residual
    // and borrow adders out of the DSP columns.
    (* use_dsp = "no" *)
    logic signed [PRODUCT_W-1:0]
        product_q [0:OUT_C-1][0:TAP_LANES-1][0:RGB_C-1];
    logic product_valid_q;
    logic product_last_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 4 *)
    logic [OUT_C-1:0] product_valid_lane_sum_q;

    // Keep the three-RGB reduction and the four-lane reduction in separate
    // pipeline stages.  The arithmetic order is unchanged, but the register
    // boundary prevents the DSP product path from crossing both adder trees.
    logic signed [BW_ACC-1:0]
        lane_sum_q [0:OUT_C-1][0:TAP_LANES-1];
    logic lane_sum_valid_q;
    logic lane_sum_last_q;

    // The lane values are sign-extended 22-bit sums of three 20-bit
    // products.  Form both 23-bit pair sums in fabric, then sign-extend them
    // into the existing 48-bit registered reduction DSP.  Keeping the pair
    // nets prevents synthesis from rebuilding the former two-DSP chain.
    (* use_dsp = "no", keep = "true" *)
    wire signed [PAIR_SUM_W-1:0]
        lane_pair_sum [0:OUT_C-1][0:1];
    wire signed [BW_ACC-1:0]
        lane_pair_sum_ext [0:OUT_C-1][0:1];

    // Twelve signed10 products fit exactly in signed24. Keep this
    // registered reduction in fabric: a wide DSP sink otherwise rebuilds
    // a combinational DSP pair adder and a long cross-column C-input net.
    // No pipeline stage or valid/last token changes; sign-extend only after
    // the narrow register, preserving signed48 modulo accumulation.
    (* use_dsp = "no", keep = "true" *)
    logic signed [PAIR_SUM_W:0] reduction_narrow_q [0:OUT_C-1];
    wire signed [BW_ACC-1:0] reduction_q [0:OUT_C-1];
    for (genvar rp=0;rp<OUT_C;rp++) begin:g_reduction_extend
        assign reduction_q[rp] =
            {{(BW_ACC-PAIR_SUM_W-1){reduction_narrow_q[rp][PAIR_SUM_W]}},
             reduction_narrow_q[rp]};
    end
    logic reduction_valid_q;
    logic reduction_last_q;

    // Same-next-state, output-local copies of the reduction control.  Every
    // bit takes D directly from the lane-sum token, exactly as the canonical
    // reduction_valid_q/reduction_last_q registers do.  Do not retime these
    // copies from the canonical Q: that would move accumulation one cycle and
    // break consecutive-group II=1 alignment.
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 64 *)
    logic [OUT_C-1:0] reduction_valid_acc_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 64 *)
    logic [OUT_C-1:0] reduction_last_acc_q;

    logic signed [BW_ACC-1:0] accumulator_q [0:OUT_C-1];
    logic signed [BW_ACC-1:0] final_acc_q [0:OUT_C-1];
    logic final_valid_q;
    // 2026-09-17: the unchanged signed48 saturation has range [-512,511].
    // Preserve the external32-bit result and the original pipeline schedule.
    logic signed [9:0] quantized_q6_q [0:OUT_C-1];
    logic quantized_valid_q;

    assign position_busy = position_active_q;
    assign accumulation_done = final_valid_q;
    assign group_ready = position_active_q && !input_closed_q && !clear;
    assign accept_group = group_valid && group_ready;

    generate
        genvar reduction_token_out;
        for (reduction_token_out = 0; reduction_token_out < OUT_C;
             reduction_token_out = reduction_token_out + 1) begin :
                g_reduction_acc_token
            always_ff @(posedge clk) begin
                if (!rst_n || clear) begin
                    reduction_valid_acc_q[reduction_token_out] <= 1'b0;
                    reduction_last_acc_q[reduction_token_out] <= 1'b0;
                end else begin
                    reduction_valid_acc_q[reduction_token_out] <=
                        lane_sum_valid_q;
                    reduction_last_acc_q[reduction_token_out] <=
                        lane_sum_last_q;
                end
            end
        end
    endgenerate

    generate
        genvar pair_out_index;
        for (pair_out_index = 0; pair_out_index < OUT_C;
             pair_out_index = pair_out_index + 1) begin : g_lane_pair_sum
            assign lane_pair_sum[pair_out_index][0] =
                $signed({
                    lane_sum_q[pair_out_index][0][LANE_SUM_W-1],
                    lane_sum_q[pair_out_index][0][LANE_SUM_W-1:0]
                }) +
                $signed({
                    lane_sum_q[pair_out_index][1][LANE_SUM_W-1],
                    lane_sum_q[pair_out_index][1][LANE_SUM_W-1:0]
                });
            assign lane_pair_sum[pair_out_index][1] =
                $signed({
                    lane_sum_q[pair_out_index][2][LANE_SUM_W-1],
                    lane_sum_q[pair_out_index][2][LANE_SUM_W-1:0]
                }) +
                $signed({
                    lane_sum_q[pair_out_index][3][LANE_SUM_W-1],
                    lane_sum_q[pair_out_index][3][LANE_SUM_W-1:0]
                });
            assign lane_pair_sum_ext[pair_out_index][0] =
                {{(BW_ACC-PAIR_SUM_W){lane_pair_sum[pair_out_index][0]
                                      [PAIR_SUM_W-1]}},
                 lane_pair_sum[pair_out_index][0]};
            assign lane_pair_sum_ext[pair_out_index][1] =
                {{(BW_ACC-PAIR_SUM_W){lane_pair_sum[pair_out_index][1]
                                      [PAIR_SUM_W-1]}},
                 lane_pair_sum[pair_out_index][1]};
        end
    endgenerate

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

    function automatic logic signed [BW_ACC-1:0] add_wrap4(
        input logic signed [BW_ACC-1:0] value0,
        input logic signed [BW_ACC-1:0] value1,
        input logic signed [BW_ACC-1:0] value2,
        input logic signed [BW_ACC-1:0] value3
    );
        logic signed [BW_ACC-1:0] pair01;
        logic signed [BW_ACC-1:0] pair23;
        begin
            pair01 = value0 + value1;
            pair23 = value2 + value3;
            add_wrap4 = pair01 + pair23;
        end
    endfunction

    function automatic logic signed [31:0] round_shift_sat10(
        input logic signed [BW_ACC-1:0] value
    );
        logic signed [16:0] bounded_value;
        logic signed [16:0] magnitude;
        logic signed [16:0] rounded_value;
        begin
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

    generate if (NATIVE_INPUT_DSP != 0) begin:g_native_input
    // Capture operands in the DSP input registers on the original input
    // edge. PREG captures the product on the original product edge. Neither
    // arithmetic latency nor valid/reset semantics changes.
    // A 7-wide row arrives as four taps then three. Share tap 3 between
    // output halves, delaying its top eight channels to the padding beat.
    // The phase advances only for accepted groups, including across stalls.
    logic second_input, second_product;
    logic [3*BW_X-1:0] saved_pixels;
    logic [8*3*BW_W-1:0] saved_weights;
    logic [PRODUCT_W-1:0] fourth [0:7][0:2];
    always_ff @(posedge clk) begin
        if (accept_group) begin
            second_input <= accepted_groups[0];
            if (!accepted_groups[0]) begin
                saved_pixels <= pixel_q6_vec[9*BW_X+:3*BW_X];
                for(int h=0;h<8;h++)
                    saved_weights[h*3*BW_W+:3*BW_W] <= weight_q6_vec[((8+h)*12+9)*BW_W+:3*BW_W];
            end
        end
        if (input_valid_q) second_product <= second_input;
    end
`ifdef V5_SIM_ASSERTS
    always @(posedge clk) if(rst_n && !clear && accept_group && accepted_groups[0]) begin
        if(|pixel_q6_vec[9*BW_X+:3*BW_X])
            for(int o=0;o<16;o++) if(|weight_q6_vec[(o*12+9)*BW_W+:3*BW_W])
                $fatal(1,"STEM_NONZERO_PADDING");
    end
`endif
    // Each DSP handles two channels with the same pixel.  Split the low
    // weight as 128*signed(w[9:7])+unsigned(w[6:0]) so both weights
    // retain their entire signed-10 range, even for a different model.
    for (genvar slot=0;slot<8;slot++) begin:g_pair
      localparam integer LO=(slot/4)*8+(slot%4);
      localparam integer HI=LO+4;
      for (genvar tap=0;tap<4;tap++) begin:g_tap
        for (genvar rgb=0;rgb<3;rgb++) begin:g_rgb
          if (tap==3) begin:g_split
              assign product_q[LO][tap][rgb] = second_product==(LO>=8) ? fourth[LO%8][rgb] : '0;
              assign product_q[HI][tap][rgb] = second_product==(HI>=8) ? fourth[HI%8][rgb] : '0;
          end
          if (tap!=3 || slot<4) begin:g_physical
          wire signed [9:0] x0=pixel_q6_vec[(tap*3+rgb)*10+:10];
          wire [9:0] wl=weight_q6_vec[((LO*4+tap)*3+rgb)*10+:10];
          wire [9:0] wh=weight_q6_vec[((HI*4+tap)*3+rgb)*10+:10];
          wire use_saved=(tap==3 && accepted_groups[0]);
          wire signed [9:0] x=use_saved ? saved_pixels[rgb*10+:10] : x0;
          wire [9:0] lo=use_saved ? saved_weights[((LO%8)*3+rgb)*10+:10] : wl;
          wire [9:0] hi=use_saved ? saved_weights[((HI%8)*3+rgb)*10+:10] : wh;
          wire [47:0] p;
          logic signed [9:0] x_q;
          logic signed [2:0] upper_q;
          (* use_dsp="no" *) logic signed [12:0] delta;
          always_ff @(posedge clk) begin
              if (accept_group) begin x_q<=x; upper_q<=$signed(lo[9:7]); end
              if (input_valid_q) delta<=x_q*upper_q;
          end
          // |x * lo[6:0]| <= 65024. p[16] is its borrow into hi.
          (* use_dsp="no" *) wire [19:0] low_result={{3{p[16]}},p[16:0]}+{delta,7'd0};
          (* use_dsp="no" *) wire [19:0] high_result=p[36:17]+20'(p[16]);
          if (tap==3) begin
              assign fourth[LO][rgb]=low_result;
              assign fourth[HI][rgb]=high_result;
          end else begin
              assign product_q[LO][tap][rgb]=low_result;
              assign product_q[HI][tap][rgb]=high_result;
          end
          (* DONT_TOUCH="TRUE" *) DSP48E2 #(
            .AREG(1),.ACASCREG(1),.BREG(1),.BCASCREG(1),.MREG(0),.PREG(1),
            .ADREG(0),.ALUMODEREG(0),.CARRYINREG(0),.CARRYINSELREG(0),
            .CREG(0),.DREG(0),.INMODEREG(0),.OPMODEREG(0),
            .A_INPUT("DIRECT"),.B_INPUT("DIRECT"),.AMULTSEL("A"),.BMULTSEL("B"),
            .PREADDINSEL("A"),.USE_MULT("MULTIPLY"),.USE_SIMD("ONE48"),
            .USE_PATTERN_DETECT("NO_PATDET"),.AUTORESET_PATDET("NO_RESET")
          ) u_product (
            .CLK(clk),.A({{3{hi[9]}},hi,10'd0,lo[6:0]}),.B({{8{x[9]}},x}),
            .C(48'b0),.D(27'b0),.ACIN(30'b0),.BCIN(18'b0),.PCIN(48'b0),
            .ALUMODE(4'b0),.INMODE(5'b0),.OPMODE(9'b000000101),
            .CARRYIN(1'b0),.CARRYINSEL(3'b0),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
            .CEA1(1'b0),.CEA2(accept_group),.CEB1(1'b0),.CEB2(accept_group),
            .CEP(input_valid_q),.CEM(1'b0),.CEC(1'b0),.CED(1'b0),.CEAD(1'b0),
            .CEALUMODE(1'b0),.CECARRYIN(1'b0),.CECTRL(1'b0),.CEINMODE(1'b0),
            .RSTA(1'b0),.RSTB(1'b0),.RSTC(1'b0),.RSTD(1'b0),.RSTM(1'b0),
            .RSTP(!rst_n||clear),.RSTALUMODE(1'b0),.RSTALLCARRYIN(1'b0),
            .RSTCTRL(1'b0),.RSTINMODE(1'b0),
            .P(p),.ACOUT(),.BCOUT(),.PCOUT(),.CARRYCASCOUT(),.CARRYOUT(),
            .XOROUT(),.MULTSIGNOUT(),.OVERFLOW(),.UNDERFLOW(),.PATTERNDETECT(),.PATTERNBDETECT()
          );
          end
        end
      end
    end

    end else begin:g_inferred_product
      always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
          for (integer o=0;o<OUT_C;o++)
            for (integer t=0;t<TAP_LANES;t++)
              for (integer r=0;r<RGB_C;r++) product_q[o][t][r]<='0;
        end else if (input_valid_q) begin
          for (integer o=0;o<OUT_C;o++)
            for (integer t=0;t<TAP_LANES;t++)
              for (integer r=0;r<RGB_C;r++)
                product_q[o][t][r] <=
                  $signed(input_pixel_bank_q[o/OUTPUTS_PER_PIXEL_BANK][t][r]) *
                  $signed(input_weight_q[o][t][r]);
        end
      end
    end endgenerate

    always_ff @(posedge clk) begin : p_tap4_pipeline
        integer bank_index;
        integer out_index;
        integer tap_index;
        integer rgb_index;

        result_valid <= 1'b0;
        // Same-next-state physical copies of product_valid_q.  They update
        // outside reset because lane_sum_valid_q is the architectural token;
        // a stale copy on a reset edge can only recapture don't-care payload.
        // Each preserved bit drives the four lane-sum DSP CEs for one output
        // instead of one central token spanning all 64 DSPs.
        product_valid_lane_sum_q <= {OUT_C{input_valid_q}};

        // Datapath payload is never architectural without the corresponding
        // valid token below.  Keep it outside the reset/clear branch so the
        // board-level soft-reset pulse does not become a device-spanning
        // reset or CE tree through the DSP and accumulator banks.  A reset or
        // clear may therefore leave (or even recapture) don't-care payload on
        // its edge; all validity, position ownership and counters are still
        // cleared synchronously in the control branch.
        if (position_start) begin
            for (out_index = 0; out_index < OUT_C;
                 out_index = out_index + 1)
                accumulator_q[out_index] <=
                    $signed(bias_vec[out_index*BW_ACC +: BW_ACC]);
        end

        if ((NATIVE_INPUT_DSP == 0) && accept_group) begin
            for (bank_index = 0; bank_index < PIXEL_BANKS;
                 bank_index = bank_index + 1)
                for (tap_index = 0; tap_index < TAP_LANES;
                     tap_index = tap_index + 1)
                    for (rgb_index = 0; rgb_index < RGB_C;
                         rgb_index = rgb_index + 1)
                        input_pixel_bank_q
                            [bank_index][tap_index][rgb_index] <=
                            $signed(pixel_q6_vec[
                                (tap_index*RGB_C+rgb_index)*BW_X +: BW_X]);
            for (out_index = 0; out_index < OUT_C;
                 out_index = out_index + 1)
                for (tap_index = 0; tap_index < TAP_LANES;
                     tap_index = tap_index + 1)
                    for (rgb_index = 0; rgb_index < RGB_C;
                         rgb_index = rgb_index + 1)
                        input_weight_q[out_index][tap_index][rgb_index] <=
                            $signed(weight_q6_vec[
                                ((out_index*TAP_LANES+tap_index)*RGB_C+
                                 rgb_index)*BW_W +: BW_W]);
        end

        // The product payload holds its previous value whenever its token is
        // low.  Use the same-phase, output-local token replicas to terminate
        // the former high-fanout product_valid_q timing wall without changing
        // the DSP arithmetic mapping or the visible valid pipeline.
        for (out_index = 0; out_index < OUT_C;
             out_index = out_index + 1) begin
            if (product_valid_lane_sum_q[out_index]) begin
                lane_sum_q[out_index][0] <=
                    reduce_rgb_products(product_q[out_index][0][0],
                                        product_q[out_index][0][1],
                                        product_q[out_index][0][2]);
                lane_sum_q[out_index][1] <=
                    reduce_rgb_products(product_q[out_index][1][0],
                                        product_q[out_index][1][1],
                                        product_q[out_index][1][2]);
                lane_sum_q[out_index][2] <=
                    reduce_rgb_products(product_q[out_index][2][0],
                                        product_q[out_index][2][1],
                                        product_q[out_index][2][2]);
                lane_sum_q[out_index][3] <=
                    reduce_rgb_products(product_q[out_index][3][0],
                                        product_q[out_index][3][1],
                                        product_q[out_index][3][2]);
            end
        end

        if (lane_sum_valid_q) begin
            for (out_index = 0; out_index < OUT_C;
                 out_index = out_index + 1)
                reduction_narrow_q[out_index] <=
                    $signed({lane_pair_sum[out_index][0][PAIR_SUM_W-1],
                             lane_pair_sum[out_index][0]}) +
                    $signed({lane_pair_sum[out_index][1][PAIR_SUM_W-1],
                             lane_pair_sum[out_index][1]});
        end

        for (out_index = 0; out_index < OUT_C;
             out_index = out_index + 1) begin
            if (reduction_valid_acc_q[out_index]) begin
                if (reduction_last_acc_q[out_index])
                    final_acc_q[out_index] <=
                        accumulator_q[out_index] + reduction_q[out_index];
                else
                    accumulator_q[out_index] <=
                        accumulator_q[out_index] + reduction_q[out_index];
            end
        end

        if (final_valid_q) begin
            for (out_index = 0; out_index < OUT_C;
                 out_index = out_index + 1) begin
                quantized_q6_q[out_index] <=
                    round_shift_sat10(final_acc_q[out_index]);
                result_acc_vec[out_index*BW_ACC +: BW_ACC] <=
                    final_acc_q[out_index];
            end
        end

        if (quantized_valid_q) begin
            for (out_index = 0; out_index < OUT_C;
                 out_index = out_index + 1) begin
                result_value_q6_vec[out_index*32 +: 32] <=
                    {{22{quantized_q6_q[out_index][9]}},
                     quantized_q6_q[out_index]};
                result_spike_q0_vec[out_index*3 +: 3] <=
                    spike_q6_to_q0(quantized_q6_q[out_index]);
            end
        end

        if (!rst_n || clear) begin
            position_active_q <= 1'b0;
            input_closed_q <= 1'b0;
            accepted_groups <= '0;
            input_valid_q <= 1'b0;
            input_last_q <= 1'b0;
            product_valid_q <= 1'b0;
            product_last_q <= 1'b0;
            lane_sum_valid_q <= 1'b0;
            lane_sum_last_q <= 1'b0;
            reduction_valid_q <= 1'b0;
            reduction_last_q <= 1'b0;
            final_valid_q <= 1'b0;
            quantized_valid_q <= 1'b0;
            result_valid <= 1'b0;
        end else begin
            input_valid_q <= accept_group;
            product_valid_q <= input_valid_q;
            product_last_q <= input_last_q;
            lane_sum_valid_q <= product_valid_q;
            lane_sum_last_q <= product_last_q;
            reduction_valid_q <= lane_sum_valid_q;
            reduction_last_q <= lane_sum_last_q;
            final_valid_q <= 1'b0;
            quantized_valid_q <= final_valid_q;

            if (position_start) begin
                position_active_q <= 1'b1;
                input_closed_q <= 1'b0;
                accepted_groups <= '0;
            end

            if (accept_group) begin
                input_last_q <=
                    group_last && (accepted_groups == GROUPS-1);
                accepted_groups <= accepted_groups + 1'b1;
                if (accepted_groups == GROUPS-1)
                    input_closed_q <= 1'b1;
            end else begin
                input_last_q <= 1'b0;
            end

            if (reduction_valid_q) begin
                if (reduction_last_q)
                    final_valid_q <= 1'b1;
            end

            if (quantized_valid_q) begin
                result_valid <= 1'b1;
                position_active_q <= 1'b0;
                input_closed_q <= 1'b0;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic reduction_token_clear_check_q = 1'b0;

    initial begin
        if ((NATIVE_INPUT_DSP != 0) && (NATIVE_INPUT_DSP != 1))
            $fatal(1,"STEM_NATIVE_INPUT_DSP_PARAMETER");
        if ((BW_X != 10) || (BW_W != 10) || (BW_ACC != 48) ||
            (OUT_C != 16) || (RGB_C != 3) || (TAP_LANES != 4) ||
            (GROUPS != 14) || (OUT_SHIFT != 6))
            $fatal(1,
                "v5_rgb_stem16_tap4_datapath: unsupported proof parameters");
    end

    always_ff @(posedge clk) begin
        integer assert_bank_index;
        integer assert_out_index;
        integer assert_tap_index;
        integer assert_rgb_index;

        if (reduction_token_clear_check_q) begin
            if (reduction_valid_acc_q !== '0)
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: reduction-valid replicas survived clear");
            if (reduction_last_acc_q !== '0)
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: reduction-last replicas survived clear");
        end
        reduction_token_clear_check_q <= !rst_n || clear;

        if (rst_n && !clear) begin
            if (reduction_valid_acc_q !==
                {OUT_C{reduction_valid_q}})
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: reduction-valid local token phase mismatch canonical=%b replicas=%h",
                    reduction_valid_q, reduction_valid_acc_q);
            if (reduction_last_acc_q !== {OUT_C{reduction_last_q}})
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: reduction-last local token phase mismatch canonical=%b replicas=%h",
                    reduction_last_q, reduction_last_acc_q);
            if (position_start && position_active_q)
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: start while busy");
            if (group_valid && !group_ready)
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: group without ready");
            if (accept_group &&
                (group_last != (accepted_groups == GROUPS-1)))
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: tail mismatch accepted=%0d",
                    accepted_groups);
            if (reduction_valid_q && reduction_last_q &&
                (accepted_groups != GROUPS))
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: early final reduction accepted=%0d",
                    accepted_groups);
            if ((NATIVE_INPUT_DSP == 0) && input_valid_q) begin
                for (assert_bank_index = 1;
                     assert_bank_index < PIXEL_BANKS;
                     assert_bank_index = assert_bank_index + 1)
                    for (assert_tap_index = 0;
                         assert_tap_index < TAP_LANES;
                         assert_tap_index = assert_tap_index + 1)
                        for (assert_rgb_index = 0;
                             assert_rgb_index < RGB_C;
                             assert_rgb_index = assert_rgb_index + 1)
                            if (input_pixel_bank_q
                                    [assert_bank_index]
                                    [assert_tap_index][assert_rgb_index] !==
                                input_pixel_bank_q[0]
                                    [assert_tap_index][assert_rgb_index])
                                $fatal(1,
                                    "v5_rgb_stem16_tap4_datapath: pixel bank mismatch bank=%0d tap=%0d rgb=%0d",
                                    assert_bank_index, assert_tap_index,
                                    assert_rgb_index);
            end
            if (product_valid_q &&
                (product_valid_lane_sum_q !== {OUT_C{1'b1}}))
                $fatal(1,
                    "v5_rgb_stem16_tap4_datapath: product-valid replica mismatch canonical=%b replicas=%h",
                    product_valid_q, product_valid_lane_sum_q);
            if (lane_sum_valid_q) begin
                for (assert_out_index = 0;
                     assert_out_index < OUT_C;
                     assert_out_index = assert_out_index + 1) begin
                    for (assert_tap_index = 0;
                         assert_tap_index < TAP_LANES;
                         assert_tap_index = assert_tap_index + 1)
                        if (lane_sum_q[assert_out_index][assert_tap_index]
                                [BW_ACC-1:LANE_SUM_W] !==
                            {(BW_ACC-LANE_SUM_W){
                                lane_sum_q[assert_out_index][assert_tap_index]
                                    [LANE_SUM_W-1]}})
                            $fatal(1,
                                "v5_rgb_stem16_tap4_datapath: lane sign extension mismatch out=%0d tap=%0d",
                                assert_out_index, assert_tap_index);
                    if (($signed(
                            lane_pair_sum_ext[assert_out_index][0]) +
                         $signed(
                            lane_pair_sum_ext[assert_out_index][1])) !==
                        add_wrap4(
                            lane_sum_q[assert_out_index][0],
                            lane_sum_q[assert_out_index][1],
                            lane_sum_q[assert_out_index][2],
                            lane_sum_q[assert_out_index][3]))
                        $fatal(1,
                            "v5_rgb_stem16_tap4_datapath: pair reduction mismatch out=%0d",
                            assert_out_index);
                end
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
