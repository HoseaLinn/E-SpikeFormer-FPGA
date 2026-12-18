// ZCU102 port: native DSP48E2. Legacy module identifiers are retained.
// W mux is zero; 25-bit operands sign-extend into the 27-bit multiplier.
// Register depths, CEP, signed fields and PCOUT/PCIN scheduling are unchanged.
`timescale 1ns/1ps

// Xilinx-7-series-specific DSP48E1 stage used by the default-off exact op05
// P8 tail array. ADD_PCIN=0 computes P=A*B; ADD_PCIN=1 computes
// P=A*B+PCIN.  PREG=1 and all other arithmetic pipeline registers are zero,
// because the parent module already supplies one cycle of registered,
// transaction-aligned operands per cascade stage.
//
// OPMODE values are the native DSP48E1 encodings:
//   7'b0000101: X=M, Y=0, Z=0
//   7'b0010101: X=M, Y=0, Z=PCIN
module v5_exact_common_event_dual_weight_dsp48e1_stage #(
    parameter integer ADD_PCIN = 0
)(
    input  logic clk,
    input  logic reset,
    input  logic clock_enable,
    input  logic signed [24:0] a,
    input  logic signed [17:0] b,
    input  logic [47:0] pcin,
    output wire signed [47:0] p,
    output wire [47:0] pcout
);
    localparam logic [6:0] DSP_OPMODE =
        ADD_PCIN ? 7'b0010101 : 7'b0000101;

    // Explicit instantiation is intentional: the inferred four-stage
    // expression used C+A*B for one stage and produced only two cascade
    // links per owner.  DONT_TOUCH makes the required PCOUT->PCIN topology
    // an implementation contract rather than a mapper heuristic.
    (* DONT_TOUCH = "TRUE" *)
    DSP48E2 #(
        .ACASCREG(0),
        .ADREG(0),
        .ALUMODEREG(0),
        .AREG(0),
        .AUTORESET_PATDET("NO_RESET"),
        .A_INPUT("DIRECT"),
        .BCASCREG(0),
        .BREG(0),
        .B_INPUT("DIRECT"),
        .CARRYINREG(0),
        .CARRYINSELREG(0),
        .CREG(0),
        .DREG(0),
        .INMODEREG(0),
        .MREG(0),
        .OPMODEREG(0),
        .PREG(1),
        .SEL_MASK("MASK"),
        .SEL_PATTERN("PATTERN"),
        .AMULTSEL("A"),.BMULTSEL("B"),.PREADDINSEL("A"),
        .USE_MULT("MULTIPLY"),
        .USE_PATTERN_DETECT("NO_PATDET"),
        .USE_SIMD("ONE48")
    ) u_dsp48e1 (
        .ACOUT(),
        .BCOUT(),
        .CARRYCASCOUT(),
        .CARRYOUT(),
        .MULTSIGNOUT(),
        .OVERFLOW(),
        .P(p),
        .PATTERNBDETECT(),
        .PATTERNDETECT(),
        .PCOUT(pcout),
        .UNDERFLOW(),

        .A({{5{a[24]}}, a}),
        .ACIN(30'b0),
        .ALUMODE(4'b0000),
        .B(b),
        .BCIN(18'b0),
        .C(48'b0),
        .CARRYCASCIN(1'b0),
        .CARRYIN(1'b0),
        .CARRYINSEL(3'b000),
        .CEA1(1'b0),
        .CEA2(1'b0),
        .CEAD(1'b0),
        .CEALUMODE(1'b0),
        .CEB1(1'b0),
        .CEB2(1'b0),
        .CEC(1'b0),
        .CECARRYIN(1'b0),
        .CECTRL(1'b0),
        .CED(1'b0),
        .CEINMODE(1'b0),
        .CEM(1'b0),
        .CEP(clock_enable),
        .CLK(clk),
        .D(27'b0),
        .INMODE(5'b00000),
        .MULTSIGNIN(1'b0),
        .OPMODE({2'b00, DSP_OPMODE}),
        .PCIN(pcin),
        .RSTA(reset),
        .RSTALLCARRYIN(reset),
        .RSTALUMODE(reset),
        .RSTB(reset),
        .RSTC(reset),
        .RSTCTRL(reset),
        .RSTD(reset),
        .RSTINMODE(reset),
        .RSTM(reset),
        .RSTP(reset)
    );
endmodule


// EXPERIMENT ONLY: exact four-lane common-event dual-weight DSP packing.
//
// This file is intentionally absent from every production filelist.  It
// extends the scalar S=13 identity with an S=15 field separation and sums
// four packed products before unpacking:
//
//   A_i = signed({w1_i[9:0], sign_extend_15(w0_i)})
//   T   = sum(A_i * s_i), i=0..3
//   L0  = sum(w0_i * s_i)
//   L1  = sum(w1_i * s_i)
//   N   = sum((w0_i < 0) * s_i)
//
// Therefore:
//
//   T  = L0 + 2^15 * (L1 + N)
//   L0 = signed(T[14:0])
//   L1 = (T >>> 15) - N + (L0 < 0)
//
// Four explicitly registered A*B(+C) stages are used so an OOC run can
// hard-gate one DSP48E1 per lane and inspect whether the implementation uses
// the dedicated DSP cascade.  The arithmetic pipe accepts one four-lane
// transaction every cycle and has five cycles of input-to-output latency.
module v5_exact_common_event_dual_weight_dsp_pack_group4 (
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic in_valid,
    input  logic [39:0] in_weight0,
    input  logic [39:0] in_weight1,
    input  logic [11:0] in_spike,

    output logic out_valid,
    output logic signed [13:0] out_partial0,
    output logic signed [13:0] out_partial1
);
    localparam integer LANES = 4;
    localparam integer WEIGHT_W = 10;
    localparam integer SPIKE_W = 3;
    localparam integer FIELD_SHIFT = 15;
    localparam integer PACKED_W = WEIGHT_W + FIELD_SHIFT;
    localparam integer DSP_A_W = 25;
    localparam integer DSP_B_W = 18;
    localparam integer DSP_P_W = 48;
    localparam integer LOW_DECODE_W = 15;
    localparam integer PARTIAL_W = 14;
    localparam integer CORRECTION_W = 16;
    localparam integer NEG_EVENT_W = 5;

    logic signed [DSP_A_W-1:0] packed_a_d [0:LANES-1];
    logic [SPIKE_W-1:0] legal_spike_d [0:LANES-1];
    logic signed [DSP_B_W-1:0] spike_b_d [0:LANES-1];
    logic [NEG_EVENT_W-1:0] negative_event_sum_d;

    logic valid0_q;
    logic valid1_q;
    logic valid2_q;
    logic valid3_q;
    logic valid4_q;

    logic signed [DSP_A_W-1:0] a0_q;
    logic signed [DSP_B_W-1:0] b0_q;
    logic signed [DSP_A_W-1:0] a1_q;
    logic signed [DSP_B_W-1:0] b1_q;
    logic signed [DSP_A_W-1:0] a2_q;
    logic signed [DSP_B_W-1:0] b2_q;
    logic signed [DSP_A_W-1:0] a3_q;
    logic signed [DSP_B_W-1:0] b3_q;

    logic signed [DSP_A_W-1:0] a1_d1_q;
    logic signed [DSP_B_W-1:0] b1_d1_q;
    logic signed [DSP_A_W-1:0] a2_d1_q;
    logic signed [DSP_B_W-1:0] b2_d1_q;
    logic signed [DSP_A_W-1:0] a2_d2_q;
    logic signed [DSP_B_W-1:0] b2_d2_q;
    logic signed [DSP_A_W-1:0] a3_d1_q;
    logic signed [DSP_B_W-1:0] b3_d1_q;
    logic signed [DSP_A_W-1:0] a3_d2_q;
    logic signed [DSP_B_W-1:0] b3_d2_q;
    logic signed [DSP_A_W-1:0] a3_d3_q;
    logic signed [DSP_B_W-1:0] b3_d3_q;

    logic [NEG_EVENT_W-1:0] negative_event_sum_q;
    logic [NEG_EVENT_W-1:0] negative_event_sum_d1_q;
    logic [NEG_EVENT_W-1:0] negative_event_sum_d2_q;
    logic [NEG_EVENT_W-1:0] negative_event_sum_d3_q;
    logic [NEG_EVENT_W-1:0] negative_event_sum_d4_q;

    wire signed [DSP_P_W-1:0] dsp_acc0_q;
    wire signed [DSP_P_W-1:0] dsp_acc1_q;
    wire signed [DSP_P_W-1:0] dsp_acc2_q;
    wire signed [DSP_P_W-1:0] dsp_acc3_q;
    wire [DSP_P_W-1:0] dsp_pcout0;
    wire [DSP_P_W-1:0] dsp_pcout1;
    wire [DSP_P_W-1:0] dsp_pcout2;
    wire [DSP_P_W-1:0] dsp_pcout3;
    logic dsp_reset_d;

    logic signed [LOW_DECODE_W-1:0] low_sum_d;
    logic signed [CORRECTION_W-1:0] upper_raw_d;
    logic signed [CORRECTION_W-1:0] negative_event_sum_signed_d;
    logic signed [CORRECTION_W-1:0] corrected_high_sum_d;

    integer lane_index;
    assign dsp_reset_d = !rst_n || clear;

    always_comb begin
        negative_event_sum_d = '0;
        for (lane_index = 0; lane_index < LANES;
             lane_index = lane_index + 1) begin
            packed_a_d[lane_index] = $signed({
                in_weight1[lane_index*WEIGHT_W +: WEIGHT_W],
                {(FIELD_SHIFT-WEIGHT_W){
                    in_weight0[
                        lane_index*WEIGHT_W + WEIGHT_W-1]}},
                in_weight0[lane_index*WEIGHT_W +: WEIGHT_W]
            });
            legal_spike_d[lane_index] =
                (in_spike[lane_index*SPIKE_W +: SPIKE_W] <=
                    SPIKE_W'(4)) ?
                in_spike[lane_index*SPIKE_W +: SPIKE_W] : '0;
            spike_b_d[lane_index] = $signed({
                {(DSP_B_W-SPIKE_W){1'b0}},
                legal_spike_d[lane_index]
            });
            if (in_weight0[
                    lane_index*WEIGHT_W + WEIGHT_W-1])
                negative_event_sum_d =
                    negative_event_sum_d +
                    {{(NEG_EVENT_W-SPIKE_W){1'b0}},
                     legal_spike_d[lane_index]};
        end
    end

    // Four explicit P-registered stages make all three accumulation edges
    // physical PCOUT->PCIN cascade connections.  Operand and valid delays
    // are unchanged from the inferred implementation, preserving the
    // five-cycle input-to-output interface.
    (* keep_hierarchy = "yes" *)
    v5_exact_common_event_dual_weight_dsp48e1_stage #(
        .ADD_PCIN(0)
    ) u_dsp_stage0 (
        .clk(clk),
        .reset(dsp_reset_d),
        .clock_enable(valid0_q),
        .a(a0_q),
        .b(b0_q),
        .pcin(48'b0),
        .p(dsp_acc0_q),
        .pcout(dsp_pcout0)
    );

    (* keep_hierarchy = "yes" *)
    v5_exact_common_event_dual_weight_dsp48e1_stage #(
        .ADD_PCIN(1)
    ) u_dsp_stage1 (
        .clk(clk),
        .reset(dsp_reset_d),
        .clock_enable(valid1_q),
        .a(a1_d1_q),
        .b(b1_d1_q),
        .pcin(dsp_pcout0),
        .p(dsp_acc1_q),
        .pcout(dsp_pcout1)
    );

    (* keep_hierarchy = "yes" *)
    v5_exact_common_event_dual_weight_dsp48e1_stage #(
        .ADD_PCIN(1)
    ) u_dsp_stage2 (
        .clk(clk),
        .reset(dsp_reset_d),
        .clock_enable(valid2_q),
        .a(a2_d2_q),
        .b(b2_d2_q),
        .pcin(dsp_pcout1),
        .p(dsp_acc2_q),
        .pcout(dsp_pcout2)
    );

    (* keep_hierarchy = "yes" *)
    v5_exact_common_event_dual_weight_dsp48e1_stage #(
        .ADD_PCIN(1)
    ) u_dsp_stage3 (
        .clk(clk),
        .reset(dsp_reset_d),
        .clock_enable(valid3_q),
        .a(a3_d3_q),
        .b(b3_d3_q),
        .pcin(dsp_pcout2),
        .p(dsp_acc3_q),
        .pcout(dsp_pcout3)
    );

    always_comb begin
        // The four-product low sum is in [-8192,8176].  It therefore fits
        // signed-14 even though the modulo extraction uses a signed-15 field.
        low_sum_d = $signed(dsp_acc3_q[FIELD_SHIFT-1:0]);
        upper_raw_d = $signed(dsp_acc3_q) >>> FIELD_SHIFT;
        negative_event_sum_signed_d = $signed({
            {(CORRECTION_W-NEG_EVENT_W){1'b0}},
            negative_event_sum_d4_q
        });
        corrected_high_sum_d =
            upper_raw_d - negative_event_sum_signed_d;
        if (low_sum_d[LOW_DECODE_W-1])
            corrected_high_sum_d =
                corrected_high_sum_d + CORRECTION_W'(1);
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            valid0_q <= 1'b0;
            valid1_q <= 1'b0;
            valid2_q <= 1'b0;
            valid3_q <= 1'b0;
            valid4_q <= 1'b0;
            out_valid <= 1'b0;
        end else if (clear) begin
            valid0_q <= 1'b0;
            valid1_q <= 1'b0;
            valid2_q <= 1'b0;
            valid3_q <= 1'b0;
            valid4_q <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            valid0_q <= in_valid;
            valid1_q <= valid0_q;
            valid2_q <= valid1_q;
            valid3_q <= valid2_q;
            valid4_q <= valid3_q;
            out_valid <= valid4_q;

            // The valid pipeline is the sole transaction certificate.  These
            // first-stage payload registers may capture every cycle because
            // invalid samples can never reach a valid retirement.  Removing
            // the in_valid clock-enable cone cuts the high-fanout event/fault
            // acceptance path from all nine first-stage register CEs without
            // changing latency, initiation interval, or numeric semantics.
            a0_q <= packed_a_d[0];
            b0_q <= spike_b_d[0];
            a1_q <= packed_a_d[1];
            b1_q <= spike_b_d[1];
            a2_q <= packed_a_d[2];
            b2_q <= spike_b_d[2];
            a3_q <= packed_a_d[3];
            b3_q <= spike_b_d[3];
            negative_event_sum_q <= negative_event_sum_d;

            if (valid0_q) begin
                a1_d1_q <= a1_q;
                b1_d1_q <= b1_q;
                a2_d1_q <= a2_q;
                b2_d1_q <= b2_q;
                a3_d1_q <= a3_q;
                b3_d1_q <= b3_q;
                negative_event_sum_d1_q <= negative_event_sum_q;
            end

            if (valid1_q) begin
                a2_d2_q <= a2_d1_q;
                b2_d2_q <= b2_d1_q;
                a3_d2_q <= a3_d1_q;
                b3_d2_q <= b3_d1_q;
                negative_event_sum_d2_q <=
                    negative_event_sum_d1_q;
            end

            if (valid2_q) begin
                a3_d3_q <= a3_d2_q;
                b3_d3_q <= b3_d2_q;
                negative_event_sum_d3_q <=
                    negative_event_sum_d2_q;
            end

            if (valid3_q) begin
                negative_event_sum_d4_q <=
                    negative_event_sum_d3_q;
            end

            if (valid4_q) begin
                out_partial0 <= low_sum_d[PARTIAL_W-1:0];
                out_partial1 <=
                    corrected_high_sum_d[PARTIAL_W-1:0];
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((WEIGHT_W != 10) || (SPIKE_W != 3))
            $fatal(1, "ECEDW_GROUP4_FIXED_INPUT_WIDTH_CHANGED");
        if ((FIELD_SHIFT != 15) || (PACKED_W != 25))
            $fatal(1, "ECEDW_GROUP4_REQUIRES_SIGNED25_SHIFT15");
        if ((DSP_A_W != 25) || (DSP_B_W != 18) ||
            (DSP_P_W != 48))
            $fatal(1, "ECEDW_GROUP4_DSP48E1_WIDTH_CHANGED");
        if ((PARTIAL_W != 14) || (NEG_EVENT_W != 5))
            $fatal(1, "ECEDW_GROUP4_OUTPUT_WIDTH_CHANGED");
    end

    always_ff @(posedge clk) begin
        if (rst_n && !clear && valid4_q) begin
            if (low_sum_d[LOW_DECODE_W-1] !=
                low_sum_d[PARTIAL_W-1])
                $fatal(1, "ECEDW_GROUP4_LOW_PARTIAL_OVERFLOW");
            if (corrected_high_sum_d[CORRECTION_W-1:
                    PARTIAL_W] !=
                {(CORRECTION_W-PARTIAL_W){
                    corrected_high_sum_d[PARTIAL_W-1]}})
                $fatal(1, "ECEDW_GROUP4_HIGH_PARTIAL_OVERFLOW");
        end
    end
    // synthesis translate_on
`endif
endmodule


// Isolated E32 partial-bank geometry:
//   16 output pairs x 8 four-lane groups x 4 DSP48E1 = 512 DSP48E1.
//
// Each group emits exact signed-14 partials for two outputs.  The downstream
// eight-partial reduction tree is deliberately outside this arithmetic-only
// prototype so a later OOC experiment can measure the DSP cascade separately
// from the LUT reduction topology.
module v5_exact_common_event_dual_weight_dsp_pack_group4_bank #(
    parameter integer OUTPUT_COUNT = 32,
    parameter integer PAIR_COUNT = OUTPUT_COUNT / 2,
    parameter integer LANES = 32,
    parameter integer GROUP_LANES = 4,
    parameter integer GROUP_COUNT = LANES / GROUP_LANES,
    parameter integer WEIGHT_W = 10,
    parameter integer SPIKE_W = 3,
    parameter integer PARTIAL_W = 14,
    parameter integer CELL_COUNT = PAIR_COUNT * LANES,
    parameter integer PARTIAL_COUNT = PAIR_COUNT * GROUP_COUNT
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic in_valid,
    input  logic [CELL_COUNT*WEIGHT_W-1:0] in_weight0,
    input  logic [CELL_COUNT*WEIGHT_W-1:0] in_weight1,
    input  logic [LANES*SPIKE_W-1:0] in_spike,

    output logic out_valid,
    output logic [PARTIAL_COUNT*PARTIAL_W-1:0] out_partial0,
    output logic [PARTIAL_COUNT*PARTIAL_W-1:0] out_partial1
);
    logic [PARTIAL_COUNT-1:0] unit_valid;

    generate
        genvar pair_index;
        genvar group_index;
        for (pair_index = 0; pair_index < PAIR_COUNT;
             pair_index = pair_index + 1) begin : g_pair
            for (group_index = 0; group_index < GROUP_COUNT;
                 group_index = group_index + 1) begin : g_group
                localparam integer CELL_BASE =
                    pair_index * LANES +
                    group_index * GROUP_LANES;
                localparam integer PARTIAL_INDEX =
                    pair_index * GROUP_COUNT + group_index;

                (* keep_hierarchy = "yes" *)
                v5_exact_common_event_dual_weight_dsp_pack_group4
                    u_group4 (
                        .clk(clk),
                        .rst_n(rst_n),
                        .clear(clear),
                        .in_valid(in_valid),
                        .in_weight0(in_weight0[
                            CELL_BASE*WEIGHT_W +:
                            GROUP_LANES*WEIGHT_W]),
                        .in_weight1(in_weight1[
                            CELL_BASE*WEIGHT_W +:
                            GROUP_LANES*WEIGHT_W]),
                        .in_spike(in_spike[
                            group_index*GROUP_LANES*SPIKE_W +:
                            GROUP_LANES*SPIKE_W]),
                        .out_valid(unit_valid[PARTIAL_INDEX]),
                        .out_partial0(out_partial0[
                            PARTIAL_INDEX*PARTIAL_W +:
                            PARTIAL_W]),
                        .out_partial1(out_partial1[
                            PARTIAL_INDEX*PARTIAL_W +:
                            PARTIAL_W])
                    );
            end
        end
    endgenerate

    assign out_valid = unit_valid[0];

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((PAIR_COUNT < 1) || (LANES < 1))
            $fatal(1, "ECEDW_GROUP4_BANK_GEOMETRY_NOT_POSITIVE");
        if (((OUTPUT_COUNT % 2) != 0) ||
            (PAIR_COUNT*2 != OUTPUT_COUNT))
            $fatal(1, "ECEDW_GROUP4_BANK_OUTPUT_PAIR_MISMATCH");
        if ((GROUP_LANES != 4) || ((LANES % GROUP_LANES) != 0))
            $fatal(1, "ECEDW_GROUP4_BANK_REQUIRES_GROUPS_OF_FOUR");
        if ((WEIGHT_W != 10) || (SPIKE_W != 3) ||
            (PARTIAL_W != 14))
            $fatal(1, "ECEDW_GROUP4_BANK_WIDTH_CONTRACT_CHANGED");
    end

    always_ff @(posedge clk) begin
        if (rst_n && !clear) begin
            if ((unit_valid != '0) &&
                (unit_valid != {PARTIAL_COUNT{1'b1}}))
                $fatal(1, "ECEDW_GROUP4_BANK_VALID_DIVERGED");
        end
    end
    // synthesis translate_on
`endif
endmodule
