// ZCU102 port: native DSP48E2. Legacy module identifiers are retained.
// W mux is zero; 25-bit operands sign-extend into the 27-bit multiplier.
// Register depths, CEP, signed fields and PCOUT/PCIN scheduling are unchanged.
`timescale 1ns/1ps
// 2026-09-23 E1: compute the odd spatial position with the SAME resident
// signed10 weights as the native P24 even position. No next-tile wait/cache.
// 24*32 products use 384 packed DSP multipliers plus 60 DSP reductions.
module v8_tf_dual_position_compute #(
 parameter integer POS_W=12,ACC_W=48,DEPTH=16,POSITION_OFFSET=1,BYPASS_WEIGHT_INPUT_REGISTER=0,POSITION_ALIGNMENT=2,USE_FABRIC_REDUCTION=0,
 parameter integer SEPARATE_OPERAND_CLOCK=0,
 parameter integer ENABLE_R8_TF_ZERO_ISOLATION=0
)(
 input logic clk,rst_n,clear,
 input logic in_valid,in_first,in_last,input logic[POS_W-1:0] in_position,
 input logic[7679:0] in_weight,input logic[767:0] in_bias,
 input logic[95:0] in_spike,input logic[23:0] in_mask,
 output wire out_valid,input logic out_ready,
 output wire[POS_W-1:0] out_position,output wire[23:0] out_mask,
 output wire[24*ACC_W-1:0] out_acc,output logic fault,
 input wire operand_clk
);
 localparam integer PW=$clog2(DEPTH);
 logic e_valid,e_first,e_last;logic[POS_W-1:0] e_pos;
 (* keep="true",equivalent_register_removal="no" *) logic[7679:0] e_weight;
 (* keep="true",equivalent_register_removal="no",max_fanout=4,shreg_extract="no" *) logic[95:0] e_spike;logic[767:0] bias_q;logic[23:0] mask_q;
 wire[3839:0] w0,w1;wire bank_valid;wire[719:0] partial0,partial1;
 logic[9:0] mv,mf,ml;logic[POS_W-1:0] mp[0:9];
 logic r0v,r0f,r0l,r1v,r1f,r1l,cv;logic[POS_W-1:0] r0p,r1p,cp;
 wire signed[17:0] h0[0:23],h1[0:23],sum[0:23];wire signed[32:0] total[0:23];
 wire [791:0] completed_values;
 (* ram_style="distributed" *) logic[791:0] values[0:DEPTH-1];
 (* ram_style="distributed" *) logic[POS_W+23:0] metadata[0:DEPTH-1];
 logic[PW-1:0] wp,rp;logic[PW:0] count;
 wire pop=out_valid&&out_ready;
 wire[791:0] head=values[rp];wire[POS_W+23:0] head_meta=metadata[rp];
 assign out_valid=(count!=0)&&!fault;
 assign out_position=head_meta[POS_W-1:0];assign out_mask=head_meta[POS_W+:24];
 for(genvar p=0;p<12;p++)begin:pack
  assign w0[p*320+:320]=e_weight[(2*p)*320+:320];
  assign w1[p*320+:320]=e_weight[(2*p+1)*320+:320];
 end
 v8_tf_offset_dual_bank #(.OUTPUT_REG(0),.SEPARATE_OPERAND_CLOCK(SEPARATE_OPERAND_CLOCK),.ENABLE_Z1_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION)) arithmetic(.clk(clk),.operand_clk(operand_clk),.rst_n(rst_n),.clear(clear),.in_valid(e_valid),
  .in_weight0(w0),.in_weight1(w1),.in_spike(e_spike),.out_valid(bank_valid),.out_partial0(partial0),.out_partial1(partial1));
 for(genvar p=0;p<24;p++)begin:half
  wire signed[17:0] q[0:3];
  for(genvar g=0;g<4;g++)begin:quarter
   assign q[g]=(p%2)==0?$signed(partial0[((p/2)*4+g)*15+:15]):$signed(partial1[((p/2)*4+g)*15+:15]);
  end
  v8_tf_two18_add_select #(.FABRIC_IMPL(USE_FABRIC_REDUCTION),.INPUT_REG(1)) u_half(.clk(clk),.enable(rst_n&&!clear&&bank_valid),.a0(q[0]),.b0(q[1]),.a1(q[2]),.b1(q[3]),.y0(h0[p]),.y1(h1[p]));
 end
 for(genvar p=0;p<12;p++)begin:reduce
  v8_tf_two18_add_select #(.FABRIC_IMPL(USE_FABRIC_REDUCTION),.EXTERNAL_OUTPUT_REG(1)) u_sum(.clk(clk),.enable(rst_n&&!clear&&r0v),
   .a0(h0[2*p]),.b0(h1[2*p]),.a1(h0[2*p+1]),.b1(h1[2*p+1]),.y0(sum[2*p]),.y1(sum[2*p+1]));
 end
 for(genvar p=0;p<24;p++)begin:accumulate
  v8_tf_accumulate33_dsp #(.OPMODE_REG(1)) u_acc(.clk(clk),.enable(rst_n&&!clear&&r1v),.first(r1f),.first_next(r0f),.ctrl_ce(r0v),
   .bias(33'($signed(bias_q[p*32+:32]))),.term(sum[p]),.total(total[p]));
  assign out_acc[p*ACC_W+:ACC_W]={{(ACC_W-33){head[p*33+32]}},head[p*33+:33]};
  assign completed_values[p*33+:33]=total[p];
 end
 // One packed write process preserves a single FIFO memory write port.
 always_ff @(posedge clk)if(rst_n&&!clear&&cv)values[wp]<=completed_values;
 // Free-running operands retain locality without input-valid in 7680 CEs.
 // A local row store can supply the original E2 weight register edge.
 // Default callers retain their established input-register latency.
 generate if(BYPASS_WEIGHT_INPUT_REGISTER==0)begin:g_registered_weight
  always_ff @(posedge clk)e_weight<=in_weight;
 end else begin:g_local_weight
  assign e_weight=in_weight;
 end endgenerate
 always_ff @(posedge clk)begin
  e_spike<=in_spike;
  if(in_valid)begin bias_q<=in_bias;mask_q<=in_mask;end
  e_first<=in_first;e_last<=in_last;e_pos<=in_position;
  mf<={mf[8:0],e_first};ml<={ml[8:0],e_last};mp[0]<=e_pos;
  for(integer d=1;d<10;d++)mp[d]<=mp[d-1];
  if(bank_valid)begin r0f<=mf[9];r0l<=ml[9];r0p<=mp[9];end
  if(r0v)begin r1f<=r0f;r1l<=r0l;r1p<=r0p;end
  if(r1v)cp<=r1p;
  if(cv)metadata[wp]<={mask_q,cp+POS_W'(POSITION_OFFSET)};
  if(!rst_n||clear)begin e_valid<=0;mv<=0;r0v<=0;r1v<=0;cv<=0;wp<=0;rp<=0;count<=0;fault<=0;end
  else begin
   e_valid<=in_valid;mv<={mv[8:0],e_valid};r0v<=bank_valid;r1v<=r0v;cv<=r1v&&r1l;
   if(bank_valid!=mv[9])fault<=1;
   if(cv)begin wp<=wp+1'b1;if(count==DEPTH&&!pop)fault<=1;end
   if(pop)rp<=rp+1'b1;
   case({cv,pop})2'b10:count<=count+1'b1;2'b01:count<=count-1'b1;default:count<=count;endcase
  end
 end
`ifdef V5_SIM_ASSERTS
 always_ff @(posedge clk)if(rst_n&&!clear)begin
  if(fault)$fatal(1,"DUAL_POSITION_DSP_OR_FIFO_FAULT");
  if(POSITION_OFFSET==1&&in_valid&&(in_position%POSITION_ALIGNMENT)!=0)$fatal(1,"PARALLEL_POSITION_ALIGNMENT");
  if(count>DEPTH)$fatal(1,"DUAL_POSITION_FIFO_OVERFLOW");
 end
 assert property(@(posedge clk)disable iff(!rst_n||clear)out_valid&&!out_ready|=>out_valid&&$stable({out_position,out_mask,out_acc}))
  else $fatal(1,"DUAL_POSITION_RESULT_CHANGED_WHILE_STALLED");
`endif
endmodule

// Offset-binary packing avoids a weight-dependent sign-correction adder
// at every input lane. Eight terms still fit below the 2^15 field boundary:
// sum((w0+512)*s) <= 8*1023*4 = 32736. The shared sum(s) removes the offset.
module v8_tf_offset_dual_bank #(parameter integer CASCADE_SEGMENT=4, OUTPUT_REG=1, SEPARATE_OPERAND_CLOCK=0, ENABLE_Z1_ZERO_ISOLATION=0)(
 input logic clk,rst_n,clear,in_valid,
 input logic [3839:0] in_weight0,in_weight1,
 input logic [95:0] in_spike,
 output logic out_valid,
 output wire [719:0] out_partial0,out_partial1,
 input wire operand_clk
);
 // R7: the reset-free operand skew and spike-count flops may run on a
 // coarse-gated clock that is awake whenever a token can be in flight.
 wire skew_clk = (SEPARATE_OPERAND_CLOCK != 0) ? operand_clk : clk;
 logic [9:0] valid_q;
 logic [5:0] count_q[0:3][0:8];
 always_ff @(posedge clk)begin
  if(!rst_n||clear)valid_q<=0;
  else valid_q<={valid_q[8:0],in_valid};
 end
 assign out_valid=valid_q[9];
 for(genvar g=0;g<4;g++)begin:cnt
  logic [5:0] total;
  always_comb begin
   total=0;
   for(integer l=0;l<8;l++)total=total+6'(in_spike[(g*8+l)*3+:3]);
  end
  always_ff @(posedge skew_clk)begin
   count_q[g][0]<=total;
   for(integer d=1;d<9;d++)count_q[g][d]<=count_q[g][d-1];
  end
 end
 for(genvar p=0;p<12;p++)begin:pair
  for(genvar g=0;g<4;g++)begin:group8
   // Local weight/skew copies prevent merging across spatial arrays.
   // A separate valid shift per physical chain keeps CEP control local.
   // DSP reset is registered locally. Valid is flushed immediately on clear;
   // no new lane CEP can fire before that delayed reset has completed.
   // It has the original latency; no extra bubble or timing exception.
   (* keep="true",dont_touch="true",shreg_extract="no" *) logic [8:0] chain_valid;
   (* keep="true",dont_touch="true" *) logic chain_reset_q;
   always_ff @(posedge clk)begin
    chain_reset_q<=!rst_n||clear;
    // 26101928: flush the lane enables from the LOCAL registered clear instead
    // of the die-wide clear term. chain_reset_q already resets the DSP chain
    // on the next edge, so blocking and cleanup stay separated: no new lane
    // CEP can start after the flush, and the accumulators are wiped one cycle
    // later together with chain_valid. No pipeline stage is added; latency,
    // II and the measured cycle count are unchanged.
    // This removes 821 of the 1683 loads that forced a global buffer on clear.
    if(chain_reset_q)chain_valid<=0;
    else chain_valid<={chain_valid[7:0],in_valid};
   end
   wire [8:0] cv_bus = {chain_valid[7:0], in_valid};
   wire [47:0] chain[0:8];assign chain[0]=0;
   wire [47:0] fabric_result[0:7];
   for(genvar l=0;l<8;l++)begin:lane
    localparam integer I=(p*32+g*8+l)*10;
    // l+1 operand/product stages precede P in every lane, as in D4.
    // Use the otherwise idle hard A/B/M registers for up to three stages.
    // The remaining skew is still free-running external registers.
    localparam integer AB_REGS = (l==0) ? 0 : (l<2) ? 1 : 2;
    localparam integer M_REGS = 1;
    localparam integer EXTERNAL_STAGES = l+1-AB_REGS-M_REGS;
    wire [9:0] low_unsigned={~in_weight0[I+9],in_weight0[I+:9]};
    wire signed [24:0] packed_a=$signed({in_weight1[I+:10],5'd0,low_unsigned});
    wire signed [17:0] spike_b=$signed({15'd0,in_spike[(g*8+l)*3+:3]});
    wire signed [24:0] dsp_a;
    wire signed [17:0] dsp_b;
    if(EXTERNAL_STAGES>0)begin:skew
     (* keep="true",equivalent_register_removal="no",shreg_extract="no" *) logic signed [24:0] a_q[0:EXTERNAL_STAGES-1];
     (* shreg_extract="no" *) logic signed [17:0] b_q[0:EXTERNAL_STAGES-1];
     always_ff @(posedge skew_clk)begin
      a_q[0]<=packed_a; b_q[0]<=spike_b;
      for(integer d=1;d<EXTERNAL_STAGES;d++)begin a_q[d]<=a_q[d-1]; b_q[d]<=b_q[d-1];end
     end
     assign dsp_a=a_q[EXTERNAL_STAGES-1]; assign dsp_b=b_q[EXTERNAL_STAGES-1];
    end else begin:direct
     assign dsp_a=packed_a; assign dsp_b=spike_b;
    end
    // Two four-DSP hard cascades fit fragmented columns better than one
    // eight-DSP macro. The bridge uses the previous registered P value on C
    // on the SAME edge as PCIN, preserving the original ten-cycle bank/II=1.
    localparam integer FABRIC_BRIDGE = (l!=0)&&(l%CASCADE_SEGMENT==0);
    wire [47:0] bridge_c;
    if(FABRIC_BRIDGE)begin:g_bridge
     // Only bits29:0 feed the two signed15 result fields. Addition cannot
     // propagate from discarded upper bits into those fields; tying them
     // low removes18 fabric wires per bridge without rounding/truncation
     // of either decoded result. The native/integer oracle checks extremes.
     assign bridge_c={18'd0,fabric_result[l-1][29:0]};
    end else begin:g_no_bridge
     assign bridge_c=48'd0;
    end
    v8_tf_pipelined_dsp48e1_stage #(.ADD_PCIN((l!=0)&&!FABRIC_BRIDGE),
      .ADD_C(FABRIC_BRIDGE),.INPUT_REGS(AB_REGS),.PRODUCT_REG(M_REGS),
      .ZERO_ISOLATE(ENABLE_Z1_ZERO_ISOLATION),.ZERO_TAG_FREE_RUN(1)) dsp (
     .clk(clk),.reset(chain_reset_q),
     .ce_ab1((l >= 2) ? cv_bus[l-2] : 1'b0),
     .ce_ab2((l >= 1) ? cv_bus[l-1] : 1'b0),
     .ce_m(cv_bus[l]),
     .clock_enable(chain_valid[l]),
     .a(dsp_a),.b(dsp_b),.pcin(FABRIC_BRIDGE?48'd0:chain[l]),
     .c_input(bridge_c),.p(fabric_result[l]),.pcout(chain[l+1]));
   end
   logic signed [14:0] low_q,high_q;
   always_ff @(posedge clk)begin
    // PCOUT is a dedicated cascade-only port; P carries the identical
    // registered value to ordinary fabric at the end of each chain.
    low_q<=fabric_result[7][14:0]-{count_q[g][8],9'd0};
    high_q<=fabric_result[7][29:15];
   end
   assign out_partial0[(p*4+g)*15+:15]=(OUTPUT_REG!=0)?low_q:(fabric_result[7][14:0]-{count_q[g][8],9'd0});
   assign out_partial1[(p*4+g)*15+:15]=(OUTPUT_REG!=0)?high_q:fabric_result[7][29:15];
  end
 end
`ifdef V5_SIM_ASSERTS
 always_ff @(posedge clk)if(rst_n&&!clear&&in_valid)
  for(integer i=0;i<32;i++)if(in_spike[i*3+:3]>4)$fatal(1,"TF_OFFSET_SPIKE_RANGE");
`endif
endmodule


// Native DSP48E2 packing stage derived from the verified V5 schedule.
// A/B/M shift every clock, including invalid slots. CEP alone follows the
// original lane-valid schedule, so bubbles and PCIN alignment are unchanged.
// Operand stages are intentionally unreset; valid flushing hides stale data.
module v8_tf_pipelined_dsp48e1_stage #(
    parameter integer ADD_PCIN = 0,
    parameter integer INPUT_REGS = 2,
    parameter integer PRODUCT_REG = 1,
    parameter integer ADD_C = 0,
    parameter integer ZERO_ISOLATE = 0,
    parameter integer ZERO_TAG_FREE_RUN = 0
)(
    input  logic clk,
    input  logic reset,
    input  logic ce_ab1 = 1'b1,
    input  logic ce_ab2 = 1'b1,
    input  logic ce_m = 1'b1,
    input  logic clock_enable,
    input  logic signed [24:0] a,
    input  logic signed [17:0] b,
    input  logic [47:0] pcin,
    output wire signed [47:0] p,
    output wire [47:0] pcout,
    // Append the optional C port to preserve existing positional callers.
    input  tri0 [47:0] c_input
);
    localparam logic [6:0] DSP_OPMODE =
        ADD_C ? 7'b0110101 : ADD_PCIN ? 7'b0010101 : 7'b0000101;

    // R8b (from v8_plus Z1): carry the B==0 token through the SAME enables as
    // A/B. A zero token does not load the operand registers; RSTM replaces
    // its product with zero at the M edge. CEP and PCIN/C advance normally.
    localparam integer ISOLATE_M = (ZERO_ISOLATE != 0) && (PRODUCT_REG != 0);
    wire zero_input = (b == 18'sd0);
    logic zero_ab1_q = 1'b1, zero_ab2_q = 1'b1;
    always_ff @(posedge clk) begin
        if (ZERO_TAG_FREE_RUN || ce_ab1) zero_ab1_q <= zero_input;
        if (ZERO_TAG_FREE_RUN || ce_ab2) zero_ab2_q <= (INPUT_REGS == 2) ? zero_ab1_q : zero_input;
    end
    wire zero_ab2_input = (INPUT_REGS == 2) ? zero_ab1_q : zero_input;
    wire zero_m_input = (INPUT_REGS == 0) ? zero_input : zero_ab2_q;
    wire operand_ce1 = ce_ab1 && (!ISOLATE_M || !zero_input);
    wire operand_ce2 = ce_ab2 && (!ISOLATE_M || !zero_ab2_input);
    wire product_zero = ISOLATE_M && ce_m && zero_m_input;

    // Explicit PCIN links within each segment and registered P-to-C bridge
    // between segments prevent inference from silently changing alignment.
    // CREG=0 intentionally reads P on the same edge as the former PCIN.
    (* DONT_TOUCH = "TRUE" *)
    DSP48E2 #(
        .ACASCREG(INPUT_REGS),
        .ADREG(0),
        .ALUMODEREG(0),
        .AREG(INPUT_REGS),
        .AUTORESET_PATDET("NO_RESET"),
        .A_INPUT("DIRECT"),
        .BCASCREG(INPUT_REGS),
        .BREG(INPUT_REGS),
        .B_INPUT("DIRECT"),
        .CARRYINREG(0),
        .CARRYINSELREG(0),
        .CREG(0),
        .DREG(0),
        .INMODEREG(0),
        .MREG(PRODUCT_REG),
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
        .XOROUT(),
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
        .C(c_input),
        .CARRYCASCIN(1'b0),
        .CARRYIN(1'b0),
        .CARRYINSEL(3'b000),
        .CEA1((INPUT_REGS == 2) ? operand_ce1 : (INPUT_REGS == 1) ? operand_ce2 : 1'b0),
        .CEA2((INPUT_REGS >= 1) ? operand_ce2 : 1'b0),
        .CEAD(1'b0),
        .CEALUMODE(1'b0),
        .CEB1((INPUT_REGS == 2) ? operand_ce1 : (INPUT_REGS == 1) ? operand_ce2 : 1'b0),
        .CEB2((INPUT_REGS >= 1) ? operand_ce2 : 1'b0),
        .CEC(1'b0),
        .CECARRYIN(1'b0),
        .CECTRL(1'b0),
        .CED(1'b0),
        .CEINMODE(1'b0),
        .CEM(ce_m && !product_zero),
        .CEP(clock_enable),
        .CLK(clk),
        .D(27'b0),
        .INMODE(5'b00000),
        .MULTSIGNIN(1'b0),
        .OPMODE({2'b00, DSP_OPMODE}),
        .PCIN(pcin),
        .RSTA(1'b0),
        .RSTALLCARRYIN(reset),
        .RSTALUMODE(reset),
        .RSTB(1'b0),
        .RSTC(reset),
        .RSTCTRL(reset),
        .RSTD(reset),
        .RSTINMODE(reset),
        .RSTM(product_zero),
        .RSTP(reset)
    );
endmodule

// UG479: X=A:B, Y=0, Z=C (OPMODE 0110011); TWO24 disables
// carry propagation across the two 24-bit fields. Exact signed addition.
module v8_tf_two18_add_dsp #(parameter integer EXTERNAL_OUTPUT_REG=0, INPUT_REG=0)(
    input wire clk,enable,
    input wire signed [17:0] a0,b0,a1,b1,
    output wire signed [17:0] y0,y1
);
    wire [47:0] x={{6{a1[17]}},a1,{6{a0[17]}},a0};
    wire [47:0] z={{6{b1[17]}},b1,{6{b0[17]}},b0};
    wire [47:0] p;
    generate if(EXTERNAL_OUTPUT_REG!=0) begin:g_external
        // Same enabled register edge as native PREG; only the placement freedom changes.
        (* DONT_TOUCH="TRUE", SHREG_EXTRACT="NO" *) logic [17:0] y0_q=18'd0,y1_q=18'd0;
        always_ff @(posedge clk) if(enable) begin
            y0_q<=p[17:0];y1_q<=p[41:24];
        end
        assign y0=y0_q;assign y1=y1_q;
    end else begin:g_internal
        assign y0=p[17:0];assign y1=p[41:24];
    end endgenerate
    (* DONT_TOUCH="TRUE" *) DSP48E2 #(
        .AREG(INPUT_REG!=0 ? 1 : 0),.ACASCREG(INPUT_REG!=0 ? 1 : 0),.BREG(INPUT_REG!=0 ? 1 : 0),.BCASCREG(INPUT_REG!=0 ? 1 : 0),.CREG(INPUT_REG!=0 ? 1 : 0),
        .DREG(0),.ADREG(0),.MREG(0),.PREG(EXTERNAL_OUTPUT_REG!=0 ? 0 : 1),.OPMODEREG(0),
        .ALUMODEREG(0),.CARRYINREG(0),.CARRYINSELREG(0),.INMODEREG(0),
        .AMULTSEL("A"),.BMULTSEL("B"),.PREADDINSEL("A"),.USE_MULT("NONE"),.USE_SIMD("TWO24"),
        .A_INPUT("DIRECT"),.B_INPUT("DIRECT"),.USE_PATTERN_DETECT("NO_PATDET")
    ) u_dsp(
        .CLK(clk),.A(x[47:18]),.B(x[17:0]),.C(z),.D(27'd0),
        .ACIN(30'd0),.BCIN(18'd0),.PCIN(48'd0),.ALUMODE(4'd0),
        .OPMODE({2'b00, 7'b0110011}),.INMODE(5'd0),.CARRYIN(1'b0),
        .CARRYINSEL(3'd0),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
        .CEA1(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEA2(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEB1(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEB2(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEC(INPUT_REG!=0 ? 1'b1 : 1'b0),
        .CED(1'b0),.CEAD(1'b0),.CEM(1'b0),.CEP(enable),.CECTRL(1'b0),
        .CEALUMODE(1'b0),.CECARRYIN(1'b0),.CEINMODE(1'b0),
        .RSTA(1'b0),.RSTB(1'b0),.RSTC(1'b0),.RSTD(1'b0),.RSTM(1'b0),
        .RSTP(1'b0),.RSTCTRL(1'b0),.RSTALUMODE(1'b0),.RSTINMODE(1'b0),
        .RSTALLCARRYIN(1'b0),.P(p),.PCOUT(),.ACOUT(),.BCOUT(),
        .CARRYOUT(),.XOROUT(),.CARRYCASCOUT(),.MULTSIGNOUT(),.OVERFLOW(),
        .UNDERFLOW(),.PATTERNDETECT(),.PATTERNBDETECT()
    );
endmodule

module v8_tf_accumulate33_dsp #(parameter integer INPUT_REG=0, parameter integer OPMODE_REG=0)(
    input wire clk,enable,first,
    input wire first_next = 1'b0, ctrl_ce = 1'b0,
    input wire signed [32:0] bias,
    input wire signed [17:0] term,
    output wire signed [32:0] total
);
    wire [47:0] x={{30{term[17]}},term};
    wire [47:0] z={{15{bias[32]}},bias};
    wire [47:0] p;
    // X=A:B, Y=0; Z=C on first term, Z=P on subsequent terms.
    // OPMODE_REG=1: the DSP control register loads opmode(first_next) with ctrl_ce, i.e. on the same edge
    // and with the same value as the fabric 'first' register (r1f <= r0f when r0v).
    wire [6:0] opmode=(OPMODE_REG!=0) ? (first_next ? 7'b0110011 : 7'b0100011) : (first ? 7'b0110011 : 7'b0100011);
    assign total=p[32:0];
    (* DONT_TOUCH="TRUE" *) DSP48E2 #(
        .AREG(INPUT_REG!=0 ? 1 : 0),.ACASCREG(INPUT_REG!=0 ? 1 : 0),.BREG(INPUT_REG!=0 ? 1 : 0),.BCASCREG(INPUT_REG!=0 ? 1 : 0),.CREG(INPUT_REG!=0 ? 1 : 0),
        .DREG(0),.ADREG(0),.MREG(0),.PREG(1),.OPMODEREG(OPMODE_REG!=0 ? 1 : 0),
        .ALUMODEREG(0),.CARRYINREG(0),.CARRYINSELREG(0),.INMODEREG(0),
        .AMULTSEL("A"),.BMULTSEL("B"),.PREADDINSEL("A"),.USE_MULT("NONE"),.USE_SIMD("ONE48"),
        .A_INPUT("DIRECT"),.B_INPUT("DIRECT"),.USE_PATTERN_DETECT("NO_PATDET")
    ) u_dsp(
        .CLK(clk),.A(x[47:18]),.B(x[17:0]),.C(z),.D(27'd0),
        .ACIN(30'd0),.BCIN(18'd0),.PCIN(48'd0),.ALUMODE(4'd0),
        .OPMODE({2'b00, opmode}),.INMODE(5'd0),.CARRYIN(1'b0),
        .CARRYINSEL(3'd0),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
        .CEA1(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEA2(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEB1(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEB2(INPUT_REG!=0 ? 1'b1 : 1'b0),.CEC(INPUT_REG!=0 ? 1'b1 : 1'b0),
        .CED(1'b0),.CEAD(1'b0),.CEM(1'b0),.CEP(enable),.CECTRL(OPMODE_REG!=0 ? ctrl_ce : 1'b0),
        .CEALUMODE(1'b0),.CECARRYIN(1'b0),.CEINMODE(1'b0),
        .RSTA(1'b0),.RSTB(1'b0),.RSTC(1'b0),.RSTD(1'b0),.RSTM(1'b0),
        .RSTP(1'b0),.RSTCTRL(1'b0),.RSTALUMODE(1'b0),.RSTINMODE(1'b0),
        .RSTALLCARRYIN(1'b0),.P(p),.PCOUT(),.ACOUT(),.BCOUT(),
        .CARRYOUT(),.XOROUT(),.CARRYCASCOUT(),.MULTSIGNOUT(),.OVERFLOW(),
        .UNDERFLOW(),.PATTERNDETECT(),.PATTERNBDETECT()
    );
endmodule

// 26101402: exact 18-bit enabled reductions. The multiplier and 33-bit
// accumulator DSPs are unchanged. Both branches retain the same edge,
// modulo-18 arithmetic, power-up value and enable-hold semantics.
module v8_tf_two18_add_select #(
 parameter integer FABRIC_IMPL=0, EXTERNAL_OUTPUT_REG=0, INPUT_REG=0
)(input wire clk,enable,
 input wire signed [17:0] a0,b0,a1,b1,
 output wire signed [17:0] y0,y1);
 generate if(FABRIC_IMPL!=0)begin:g_fabric
  v8_tf_two18_add_fabric #(.INPUT_REG(INPUT_REG)) u_add(.clk(clk),.enable(enable),
   .a0(a0),.b0(b0),.a1(a1),.b1(b1),.y0(y0),.y1(y1));
 end else begin:g_dsp
  v8_tf_two18_add_dsp #(.EXTERNAL_OUTPUT_REG(EXTERNAL_OUTPUT_REG),.INPUT_REG(INPUT_REG)) u_add(
   .clk(clk),.enable(enable),.a0(a0),.b0(b0),.a1(a1),.b1(b1),.y0(y0),.y1(y1));
 end endgenerate
endmodule
`timescale 1ns/1ps
module v8_tf_two18_add_fabric #(parameter integer INPUT_REG=0)(
 input wire clk,enable,
 input wire signed [17:0] a0,b0,a1,b1,
 output wire signed [17:0] y0,y1
);
 (* use_dsp="no",shreg_extract="no" *) logic signed [17:0] a0_q=0,b0_q=0,a1_q=0,b1_q=0,y0_q=0,y1_q=0;
 always_ff @(posedge clk)begin a0_q<=a0;b0_q<=b0;a1_q<=a1;b1_q<=b1;if(enable)begin y0_q<=(INPUT_REG!=0)?(a0_q+b0_q):(a0+b0);y1_q<=(INPUT_REG!=0)?(a1_q+b1_q):(a1+b1);end end
 assign y0=y0_q;assign y1=y1_q;
endmodule
