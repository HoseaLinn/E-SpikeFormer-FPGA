`timescale 1ns/1ps

// Production 4x12-bit SIMD accumulator mapped onto one UltraScale+ DSP48E2.
// op=0: hold/clear (Z + 0), op=1: Z + ab, op=2: Z + c, where Z = load ? 0 : P.
// Uses USE_SIMD="FOUR12" and USE_MULT="NONE" so the four 12-bit lanes never
// bleed carries into adjacent lanes.
// When IN_REG=1, A2/B2/C/OPMODE are registered internally inside DSP48E2 on
// ce_in, and P updates one cycle later on ce_p (clean 300 MHz timing closure).
module v9_acc4x12 #(
    parameter integer IN_REG = 1
)(
    input  logic        clk,
    input  logic        ce_in,
    input  logic        ce_p,
    input  logic        load,
    input  logic [1:0]  op,
    input  logic [47:0] ab,
    input  logic [47:0] c,
    output logic [47:0] p
);
    wire [8:0] opmode_c = {
        2'b00,
        (load ? 3'b000 : 3'b010),
        ((op == 2'd2) ? 2'b11 : 2'b00),
        ((op == 2'd1) ? 2'b11 : 2'b00)
    };

    DSP48E2 #(
        .AREG(IN_REG),
        .ACASCREG(IN_REG),
        .BREG(IN_REG),
        .BCASCREG(IN_REG),
        .CREG(IN_REG),
        .DREG(0),
        .ADREG(0),
        .MREG(0),
        .PREG(1),
        .OPMODEREG(IN_REG),
        .ALUMODEREG(0),
        .INMODEREG(0),
        .CARRYINREG(0),
        .CARRYINSELREG(0),
        .AMULTSEL("A"),
        .BMULTSEL("B"),
        .PREADDINSEL("A"),
        .A_INPUT("DIRECT"),
        .B_INPUT("DIRECT"),
        .USE_MULT("NONE"),
        .USE_SIMD("FOUR12"),
        .USE_PATTERN_DETECT("NO_PATDET")
    ) u_dsp (
        .CLK(clk),
        .A(ab[47:18]),
        .B(ab[17:0]),
        .C(c),
        .D(27'd0),
        .ACIN(30'd0),
        .BCIN(18'd0),
        .PCIN(48'd0),
        .CARRYCASCIN(1'b0),
        .MULTSIGNIN(1'b0),
        .CARRYIN(1'b0),
        .CARRYINSEL(3'b000),
        .ALUMODE(4'b0000),
        .INMODE(5'b00000),
        .OPMODE(opmode_c),
        .CEA1(1'b0),
        .CEA2(IN_REG != 0 ? ce_in : 1'b0),
        .CEB1(1'b0),
        .CEB2(IN_REG != 0 ? ce_in : 1'b0),
        .CEC(IN_REG != 0 ? ce_in : 1'b0),
        .CED(1'b0),
        .CEAD(1'b0),
        .CEM(1'b0),
        .CEP(ce_p),
        .CECTRL(IN_REG != 0 ? ce_in : 1'b0),
        .CEINMODE(1'b0),
        .CEALUMODE(1'b0),
        .CECARRYIN(1'b0),
        .RSTA(1'b0),
        .RSTB(1'b0),
        .RSTC(1'b0),
        .RSTD(1'b0),
        .RSTM(1'b0),
        .RSTP(1'b0),
        .RSTCTRL(1'b0),
        .RSTINMODE(1'b0),
        .RSTALUMODE(1'b0),
        .RSTALLCARRYIN(1'b0),
        .P(p),
        .PCOUT(),
        .ACOUT(),
        .BCOUT(),
        .CARRYCASCOUT(),
        .CARRYOUT(),
        .MULTSIGNOUT(),
        .OVERFLOW(),
        .UNDERFLOW(),
        .PATTERNDETECT(),
        .PATTERNBDETECT(),
        .XOROUT()
    );
endmodule
