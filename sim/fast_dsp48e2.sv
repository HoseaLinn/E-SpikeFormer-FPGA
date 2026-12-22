// Verification model; public primitive interface follows the installed AMD library.
// Must pass tb_dsp_port before use; no SDF/timing or general DSP behavior claim.
`timescale 1ps/1ps
module DSP48E2 #(

  parameter integer ACASCREG = 1,
  parameter integer ADREG = 1,
  parameter integer ALUMODEREG = 1,
  parameter AMULTSEL = "A",
  parameter integer AREG = 1,
  parameter AUTORESET_PATDET = "NO_RESET",
  parameter AUTORESET_PRIORITY = "RESET",
  parameter A_INPUT = "DIRECT",
  parameter integer BCASCREG = 1,
  parameter BMULTSEL = "B",
  parameter integer BREG = 1,
  parameter B_INPUT = "DIRECT",
  parameter integer CARRYINREG = 1,
  parameter integer CARRYINSELREG = 1,
  parameter integer CREG = 1,
  parameter integer DREG = 1,
  parameter integer INMODEREG = 1,
  parameter [3:0] IS_ALUMODE_INVERTED = 4'b0000,
  parameter [0:0] IS_CARRYIN_INVERTED = 1'b0,
  parameter [0:0] IS_CLK_INVERTED = 1'b0,
  parameter [4:0] IS_INMODE_INVERTED = 5'b00000,
  parameter [8:0] IS_OPMODE_INVERTED = 9'b000000000,
  parameter [0:0] IS_RSTALLCARRYIN_INVERTED = 1'b0,
  parameter [0:0] IS_RSTALUMODE_INVERTED = 1'b0,
  parameter [0:0] IS_RSTA_INVERTED = 1'b0,
  parameter [0:0] IS_RSTB_INVERTED = 1'b0,
  parameter [0:0] IS_RSTCTRL_INVERTED = 1'b0,
  parameter [0:0] IS_RSTC_INVERTED = 1'b0,
  parameter [0:0] IS_RSTD_INVERTED = 1'b0,
  parameter [0:0] IS_RSTINMODE_INVERTED = 1'b0,
  parameter [0:0] IS_RSTM_INVERTED = 1'b0,
  parameter [0:0] IS_RSTP_INVERTED = 1'b0,
  parameter [47:0] MASK = 48'h3FFFFFFFFFFF,
  parameter integer MREG = 1,
  parameter integer OPMODEREG = 1,
  parameter [47:0] PATTERN = 48'h000000000000,
  parameter PREADDINSEL = "A",
  parameter integer PREG = 1,
  parameter [47:0] RND = 48'h000000000000,
  parameter SEL_MASK = "MASK",
  parameter SEL_PATTERN = "PATTERN",
  parameter USE_MULT = "MULTIPLY",
  parameter USE_PATTERN_DETECT = "NO_PATDET",
  parameter USE_SIMD = "ONE48",
  parameter USE_WIDEXOR = "FALSE",
  parameter XORSIMD = "XOR24_48_96"
)(
  output [29:0] ACOUT,
  output [17:0] BCOUT,
  output CARRYCASCOUT,
  output [3:0] CARRYOUT,
  output MULTSIGNOUT,
  output OVERFLOW,
  output [47:0] P,
  output PATTERNBDETECT,
  output PATTERNDETECT,
  output [47:0] PCOUT,
  output UNDERFLOW,
  output [7:0] XOROUT,

  input [29:0] A,
  input [29:0] ACIN,
  input [3:0] ALUMODE,
  input [17:0] B,
  input [17:0] BCIN,
  input [47:0] C,
  input CARRYCASCIN,
  input CARRYIN,
  input [2:0] CARRYINSEL,
  input CEA1,
  input CEA2,
  input CEAD,
  input CEALUMODE,
  input CEB1,
  input CEB2,
  input CEC,
  input CECARRYIN,
  input CECTRL,
  input CED,
  input CEINMODE,
  input CEM,
  input CEP,
  input CLK,
  input [26:0] D,
  input [4:0] INMODE,
  input MULTSIGNIN,
  input [8:0] OPMODE,
  input [47:0] PCIN,
  input RSTA,
  input RSTALLCARRYIN,
  input RSTALUMODE,
  input RSTB,
  input RSTC,
  input RSTCTRL,
  input RSTD,
  input RSTINMODE,
  input RSTM,
  input RSTP
);

  localparam integer VERIFICATION_FAST_MODEL=1;
  // Verification-only specialization. Never add to the production file list.
  // Registered multiply, direct ONE48 add/accumulate and TWO24 add only.
  logic [29:0] a1=0,a2=0;
  logic [17:0] b1=0,b2=0;
  logic [8:0] opmode_q=0;
  logic signed [44:0] m=0;
  logic [47:0] cq=0,pq=0,x,z,result; wire [47:0] cc=(CREG==0)?C:cq;
  wire [8:0] opm=(OPMODEREG==0)?OPMODE:opmode_q;
  wire [29:0] aa=(AREG==0)?A:a2;
  wire [17:0] bb=(BREG==0)?B:b2;
  wire signed [44:0] product=$signed(aa[26:0])*$signed(bb);
  wire signed [44:0] mm=(MREG==0)?product:m;
  assign P=(PREG==0)?result:pq;assign PCOUT=(PREG==0)?result:pq;
  assign ACOUT=aa;assign BCOUT=bb;
  assign {CARRYCASCOUT,CARRYOUT,MULTSIGNOUT,OVERFLOW,UNDERFLOW,PATTERNBDETECT,PATTERNDETECT,XOROUT}=0;
  always_comb begin
    x=0;z=0;
    if(USE_MULT=="MULTIPLY") begin
      x={{3{mm[44]}},mm};
      z=opm[6:4]==3'b001 ? PCIN : opm[6:4]==3'b011 ? cc : 48'd0;
    end else begin
      x={aa,bb};
      case(opm[6:4])3'b011:z=cc;3'b010:z=pq;default:z=0;endcase
    end
    if(USE_SIMD=="TWO24")result={24'(x[47:24]+z[47:24]),24'(x[23:0]+z[23:0])};
    else result=x+z+((opm[8:7]==2'b11)?cc:48'd0);
  end
  always @(posedge CLK or posedge glbl.GSR)begin
    if(glbl.GSR)begin a1<=0;a2<=0;b1<=0;b2<=0;opmode_q<=0;cq<=0;m<=0;pq<=0;end
    else begin
      if(RSTA)begin a1<=0;a2<=0;end
      else begin
        if(CEA1)a1<=A;
        if(CEA2)a2<=(AREG==2)?a1:A;
      end
      if(RSTB)begin b1<=0;b2<=0;end
      else begin
        if(CEB1)b1<=B;
        if(CEB2)b2<=(BREG==2)?b1:B;
      end
      if(RSTCTRL)opmode_q<=0;else if(CECTRL)opmode_q<=OPMODE;
      if(RSTC)cq<=0;else if(CEC)cq<=C;
      if(RSTM)m<=0;else if(CEM)m<=product;
      if(RSTP)pq<=0;else if(CEP)pq<=result;
      if(CEP&&!RSTP)begin
        if(ALUMODE!=0||CARRYIN||CARRYINSEL!=0||(opm[8:7]!=0&&opm!=9'b110010101))$fatal(1,"FAST_DSP_UNSUPPORTED_CONTROL");
        if(USE_MULT=="MULTIPLY"&&opm!=9'b000000101&&opm!=9'b000010101&&opm!=9'b000110101&&opm!=9'b110010101)$fatal(1,"FAST_DSP_UNSUPPORTED_MULT_MODE");
        if(USE_MULT=="NONE"&&opm!=9'b000110011&&opm!=9'b000100011)$fatal(1,"FAST_DSP_UNSUPPORTED_ADD_MODE");
      end
    end
  end
  // PREG=0 is qualified only for the non-feedback direct TWO24 sum.
  always @(posedge CLK) if(PREG==0 && !glbl.GSR) begin
    if(opm!=9'b000110011 || ALUMODE!=0 || CARRYIN || CARRYINSEL!=0 || INMODE!=0)
      $fatal(1,"FAST_DSP_UNSUPPORTED_COMBINATIONAL_SUM_CONTROL");
  end
  initial begin
    if(PREG==0 && (USE_MULT!="NONE" || USE_SIMD!="TWO24" || AREG!=0 || BREG!=0 || MREG!=0 || DREG!=0 || ADREG!=0))
      $fatal(1,"FAST_DSP_UNSUPPORTED_COMBINATIONAL_SUM_PARAMETER");
    if((PREG!=0&&PREG!=1)||OPMODEREG>1||ALUMODEREG!=0||CREG>1||(PREG==0&&CREG!=0)||INMODEREG!=0||CARRYINREG!=0||CARRYINSELREG!=0||AREG>2||BREG>2||A_INPUT!="DIRECT"||B_INPUT!="DIRECT"||AMULTSEL!="A"||BMULTSEL!="B"||USE_PATTERN_DETECT!="NO_PATDET")$fatal(1,"FAST_DSP_UNSUPPORTED_PARAMETER");
  end
endmodule
