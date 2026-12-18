`timescale 1ns/1ps
// ZCU102 shared-input exact packing. Exact shared-input packing for unsigned
// MultiSpike 0..4 and twelve-bit context. Each product fits fourteen bits:
// 4095*4=16380<16384. {context1,2'b0,context0} fits a signed27 operand.
// Two independent 24-bit add fields preserve the 32-term sums (<2^20).
// Capture + MREG/PREG multiply + five add stages give eight-clock II=1.
// The extra DSP stage avoids the full multiply-to-P path in the 300MHz target.
// Context/result consumers retire by returned tags; no fixed-cycle timer changes.
module v5_p24_attention_reduce32x4 #(
    parameter integer A=4,LANES=32,CONTEXT_W=12,SUM_W=20,TAG_W=40
)(
    input logic clk,rst_n,
    input logic [A-1:0] in_valid,in_mode_qctx,
    input logic [A*LANES-1:0] in_lane_valid,
    input logic [A*LANES*3-1:0] in_spike_a,in_spike_b,
    input logic [A*LANES*CONTEXT_W-1:0] in_context_b,
    input logic [A*TAG_W-1:0] in_tag,
    output wire [A-1:0] out_valid,out_mode_qctx,
    output wire [A*SUM_W-1:0] out_sum,
    output wire [A*TAG_W-1:0] out_tag
);
    for(genvar a=0;a<A;a++)begin:metadata
        logic [7:0] valid_q,mode_q;
        logic [TAG_W-1:0] tag_q[0:7];
        always_ff @(posedge clk)begin
            if(!rst_n)begin valid_q<=0;mode_q<=0;for(integer i=0;i<8;i++)tag_q[i]<=0;end
            else begin
                valid_q<={valid_q[6:0],in_valid[a]};
                mode_q<={mode_q[6:0],in_mode_qctx[a]};tag_q[0]<=in_tag[a*TAG_W+:TAG_W];
                for(integer i=1;i<8;i++)tag_q[i]<=tag_q[i-1];
            end
        end
        assign out_valid[a]=valid_q[7];assign out_mode_qctx[a]=mode_q[7];
        assign out_tag[a*TAG_W+:TAG_W]=tag_q[7];
    end
    for(genvar pair=0;pair<A/2;pair++)begin:pair_tree
        (* keep="true",equivalent_register_removal="no",max_fanout=32,shreg_extract="no" *)
        logic [6:0] pair_v_q = 7'd0;
        always_ff @(posedge clk) begin
            if(!rst_n) pair_v_q <= 7'd0;
            else pair_v_q <= {pair_v_q[5:0], in_valid[pair*2] || in_valid[pair*2+1]};
        end
        wire [47:0] product_pair[0:31];
        wire [47:0] level1[0:15],level2[0:7],level3[0:3],level4[0:1],level5;
        for(genvar lane=0;lane<32;lane++)begin:term
            localparam integer U=pair*2*32+lane,V=(pair*2+1)*32+lane;
            wire live0=in_valid[pair*2]&&in_lane_valid[U];
            wire live1=in_valid[pair*2+1]&&in_lane_valid[V];
            wire mode0=in_mode_qctx[pair*2],mode1=in_mode_qctx[pair*2+1];
            wire [2:0] common0=mode0?in_spike_a[U*3+:3]:in_spike_b[U*3+:3];
            wire [2:0] common1=mode1?in_spike_a[V*3+:3]:in_spike_b[V*3+:3];
            wire [11:0] weight0=live0?(mode0?in_context_b[U*12+:12]:{9'd0,in_spike_a[U*3+:3]}):12'd0;
            wire [11:0] weight1=live1?(mode1?in_context_b[V*12+:12]:{9'd0,in_spike_a[V*3+:3]}):12'd0;
            logic [26:0] operand_q;logic [17:0] common_q;
            wire [47:0] multiply_q;
            always_ff @(posedge clk)begin
                if(!rst_n)begin operand_q<=0;common_q<=0;end
                else begin
                    operand_q<={1'b0,weight1,2'b0,weight0};
                    common_q<={15'd0,live0?common0:live1?common1:3'd0};
                end
            end
            v8_zcu102_attention_pair_mult mult(.clk(clk),.reset(!rst_n),
                .ce_m(pair_v_q[0]),.ce_p(pair_v_q[1]),
                .a(operand_q),.b(common_q),.p(multiply_q));
            assign product_pair[lane]={10'd0,multiply_q[27:14],10'd0,multiply_q[13:0]};
`ifdef V5_SIM_ASSERTS
            always_ff @(posedge clk)if(rst_n)begin
                if(live0&&live1&&(mode0!==mode1||common0!==common1))$fatal(1,"ATTENTION_PAIR_COMMON_OPERAND_CONTRACT");
                if((live0&&(common0>4||(!mode0&&in_spike_a[U*3+:3]>4)))||
                   (live1&&(common1>4||(!mode1&&in_spike_a[V*3+:3]>4))))$fatal(1,"ATTENTION_PAIR_SPIKE_RANGE");
            end
`endif
        end
        for(genvar i=0;i<16;i++)begin:l1
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[2]),.x(product_pair[2*i]),.z(product_pair[2*i+1]),.p(level1[i]));
        end
        for(genvar i=0;i<8;i++)begin:l2
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[3]),.x(level1[2*i]),.z(level1[2*i+1]),.p(level2[i]));
        end
        for(genvar i=0;i<4;i++)begin:l3
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[4]),.x(level2[2*i]),.z(level2[2*i+1]),.p(level3[i]));
        end
        for(genvar i=0;i<2;i++)begin:l4
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[5]),.x(level3[2*i]),.z(level3[2*i+1]),.p(level4[i]));
        end
        v8_zcu102_attention_pair_add add_final(.clk(clk),.reset(!rst_n),.ce(pair_v_q[6]),.x(level4[0]),.z(level4[1]),.p(level5));
        assign out_sum[(pair*2)*SUM_W+:SUM_W]=level5[SUM_W-1:0];
        assign out_sum[(pair*2+1)*SUM_W+:SUM_W]=level5[24+:SUM_W];
    end
`ifdef V5_SIM_ASSERTS
    initial begin
        if((A!=4&&A!=8)||LANES!=32||CONTEXT_W!=12||SUM_W!=20)$fatal(1,"ATTENTION_PACKED_STATIC_CONTRACT");
    end
`endif
endmodule

module v8_zcu102_attention_pair_mult(input logic clk,reset,
    input logic ce_m,input logic ce_p,
    input logic [26:0] a,input logic [17:0] b,output wire [47:0] p);
    DSP48E2 #(.AREG(0),.BREG(0),.ACASCREG(0),.BCASCREG(0),.MREG(1),.PREG(1),
        .CREG(0),.DREG(0),.ADREG(0),.INMODEREG(0),.OPMODEREG(0),.ALUMODEREG(0),
        .CARRYINREG(0),.CARRYINSELREG(0),.USE_MULT("MULTIPLY"),.USE_SIMD("ONE48")) dsp(
        .CLK(clk),.A({3'd0,a}),.B(b),.C(48'd0),.D(27'd0),.ACIN(30'd0),.BCIN(18'd0),
        .PCIN(48'd0),.OPMODE(9'b000000101),.ALUMODE(4'd0),.INMODE(5'd0),
        .CARRYIN(1'b0),.CARRYINSEL(3'd0),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
        .CEA1(1'b0),.CEA2(1'b0),.CEB1(1'b0),.CEB2(1'b0),.CEM(ce_m),.CEP(ce_p),
        .CEC(1'b0),.CED(1'b0),.CEAD(1'b0),.CECTRL(1'b0),.CEALUMODE(1'b0),
        .CECARRYIN(1'b0),.CEINMODE(1'b0),.RSTA(1'b0),.RSTB(1'b0),.RSTM(reset),
        .RSTP(reset),.RSTC(1'b0),.RSTD(1'b0),.RSTCTRL(1'b0),.RSTALUMODE(1'b0),
        .RSTINMODE(1'b0),.RSTALLCARRYIN(1'b0),.P(p),.PCOUT(),.ACOUT(),.BCOUT(),
        .CARRYCASCOUT(),.CARRYOUT(),.MULTSIGNOUT(),.OVERFLOW(),.UNDERFLOW(),
        .PATTERNDETECT(),.PATTERNBDETECT(),.XOROUT());
endmodule
module v8_zcu102_attention_pair_add(input logic clk,reset,
    input logic ce,
    input logic [47:0] x,z,output wire [47:0] p);
    DSP48E2 #(.AREG(0),.BREG(0),.ACASCREG(0),.BCASCREG(0),.MREG(0),.PREG(1),
        .CREG(0),.DREG(0),.ADREG(0),.INMODEREG(0),.OPMODEREG(0),.ALUMODEREG(0),
        .CARRYINREG(0),.CARRYINSELREG(0),.USE_MULT("NONE"),.USE_SIMD("TWO24")) dsp(
        .CLK(clk),.A(x[47:18]),.B(x[17:0]),.C(z),.D(27'd0),.ACIN(30'd0),.BCIN(18'd0),
        .PCIN(48'd0),.OPMODE(9'b000110011),.ALUMODE(4'd0),.INMODE(5'd0),
        .CARRYIN(1'b0),.CARRYINSEL(3'd0),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
        .CEA1(1'b0),.CEA2(1'b0),.CEB1(1'b0),.CEB2(1'b0),.CEM(1'b0),.CEP(ce),
        .CEC(1'b0),.CED(1'b0),.CEAD(1'b0),.CECTRL(1'b0),.CEALUMODE(1'b0),
        .CECARRYIN(1'b0),.CEINMODE(1'b0),.RSTA(1'b0),.RSTB(1'b0),.RSTM(1'b0),
        .RSTP(reset),.RSTC(1'b0),.RSTD(1'b0),.RSTCTRL(1'b0),.RSTALUMODE(1'b0),
        .RSTINMODE(1'b0),.RSTALLCARRYIN(1'b0),.P(p),.PCOUT(),.ACOUT(),.BCOUT(),
        .CARRYCASCOUT(),.CARRYOUT(),.MULTSIGNOUT(),.OVERFLOW(),.UNDERFLOW(),
        .PATTERNDETECT(),.PATTERNBDETECT(),.XOROUT());
endmodule
