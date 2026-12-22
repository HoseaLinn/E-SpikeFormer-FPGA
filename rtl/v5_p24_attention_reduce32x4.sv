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
    output wire att_share_valid,
    output wire [863:0] att_share_a,
    output wire [95:0] att_share_b,
    input wire [895:0] att_share_p,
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
        logic [8:0] valid_q,mode_q;
        logic [TAG_W-1:0] tag_q[0:8];
        always_ff @(posedge clk)begin
            if(!rst_n)begin valid_q<=0;mode_q<=0;for(integer i=0;i<9;i++)tag_q[i]<=0;end
            else begin
                valid_q<={valid_q[7:0],in_valid[a]};
                mode_q<={mode_q[7:0],in_mode_qctx[a]};tag_q[0]<=in_tag[a*TAG_W+:TAG_W];
                for(integer i=1;i<9;i++)tag_q[i]<=tag_q[i-1];
            end
        end
        assign out_valid[a]=valid_q[8];assign out_mode_qctx[a]=mode_q[8];
        assign out_tag[a*TAG_W+:TAG_W]=tag_q[8];
    end
    for(genvar pair=0;pair<A/2;pair++)begin:pair_tree
        (* keep="true",equivalent_register_removal="no",max_fanout=32,shreg_extract="no" *)
        logic [7:0] pair_v_q = 8'd0;
        always_ff @(posedge clk) begin
            if(!rst_n) pair_v_q <= 8'd0;
            else pair_v_q <= {pair_v_q[6:0], in_valid[pair*2] || in_valid[pair*2+1]};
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
            // Input lanes are consumed as a pair. Shared operands are
            // loaded speculatively. Only pair_v_q clocks the DSP pipeline.
            wire [11:0] weight0=in_lane_valid[U]?(mode0?in_context_b[U*12+:12]:{9'd0,in_spike_a[U*3+:3]}):12'd0;
            wire [11:0] weight1=in_lane_valid[V]?(mode1?in_context_b[V*12+:12]:{9'd0,in_spike_a[V*3+:3]}):12'd0;
            logic [26:0] operand_q;logic [17:0] common_q;
            wire [47:0] multiply_q;
            always_ff @(posedge clk)begin
                // Only pair_v_q publishes operands. Keep data reset off
                // the product tree. Clear still invalidates all eight tags.
                operand_q<={1'b0,weight1,2'b0,weight0};
                common_q<={15'd0,in_lane_valid[U]?common0:common1};
            end
            if(pair==0)begin:g_shared
      if(lane==0)assign att_share_valid=pair_v_q[0];
      assign att_share_a[lane*27+:27]=operand_q;
      assign att_share_b[lane*3+:3]=common_q[2:0];
      assign multiply_q={20'd0,att_share_p[lane*28+:28]};
    end else begin:g_dedicated
      v8_zcu102_attention_pair_mult mult(.clk(clk),.reset(!rst_n),
         .ce_ab(pair_v_q[0]),.ce_m(pair_v_q[1]),.ce_p(pair_v_q[2]),
         .a(operand_q),.b(common_q),.p(multiply_q));
    end
    assign product_pair[lane]={10'd0,multiply_q[27:14],10'd0,multiply_q[13:0]};
`ifdef V5_SIM_ASSERTS
            always_ff @(posedge clk)if(rst_n)begin
                if(in_valid[pair*2]!==in_valid[pair*2+1])$fatal(1,"ATTENTION_PAIR_VALID_CONTRACT");
                if(live0&&live1&&(mode0!==mode1||common0!==common1))$fatal(1,"ATTENTION_PAIR_COMMON_OPERAND_CONTRACT");
                if((live0&&(common0>4||(!mode0&&in_spike_a[U*3+:3]>4)))||
                   (live1&&(common1>4||(!mode1&&in_spike_a[V*3+:3]>4))))$fatal(1,"ATTENTION_PAIR_SPIKE_RANGE");
            end
`endif
        end
        for(genvar i=0;i<16;i++)begin:l1
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[3]),.x(product_pair[2*i]),.z(product_pair[2*i+1]),.p(level1[i]));
        end
        for(genvar i=0;i<8;i++)begin:l2
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[4]),.x(level1[2*i]),.z(level1[2*i+1]),.p(level2[i]));
        end
        for(genvar i=0;i<4;i++)begin:l3
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[5]),.x(level2[2*i]),.z(level2[2*i+1]),.p(level3[i]));
        end
        for(genvar i=0;i<2;i++)begin:l4
            v8_zcu102_attention_pair_add add(.clk(clk),.reset(!rst_n),.ce(pair_v_q[6]),.x(level3[2*i]),.z(level3[2*i+1]),.p(level4[i]));
        end
        v8_zcu102_attention_pair_add add_final(.clk(clk),.reset(!rst_n),.ce(pair_v_q[7]),.x(level4[0]),.z(level4[1]),.p(level5));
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
    input logic ce_ab,input logic ce_m,input logic ce_p,
    input logic [26:0] a,input logic [17:0] b,output wire [47:0] p);
    // Both fields are unsigned. A spike in 0..4 can be expanded into
    // a unit partial and at most one shifted partial. Keep the AB/M/P
    // pipeline and the shared 32-DSP attention lane in lockstep.
    // As in the TF linear pair, drive S and DI from one LUT per bit.
    // Each unsigned 12-bit field times 0..4 fits 14 bits. There is
    // no carry from the first field into the second for a legal spike.
    (* use_dsp="no" *) logic [27:0] m_q,p_q;
    logic [26:0] a_q;
    (* DONT_TOUCH="TRUE" *) logic [2:0] b_q;
    wire [27:0] x={1'b0,a_q};
    wire [27:0] product;
`ifdef VERILATOR
    wire [27:0] y=b_q[2]?(x<<2):b_q[1]?(x<<1):28'd0;
    assign product=(b_q[0]?x:28'd0)+y;
`else
    wire [27:0] sh1=x<<1, sh2=x<<2;
    wire [31:0] s,di,co,sum;
    for(genvar k=0;k<28;k++) begin:digit
        LUT6_2 #(.INIT(64'h5A5A3CF0_AAAACC00)) u_bit (
          .I0(sh2[k]),.I1(sh1[k]),.I2(x[k]),.I3(b_q[1]),.I4(b_q[2]),.I5(b_q[0]),
          .O5(di[k]),.O6(s[k]));
    end
    assign s[31:28]=0;
    assign di[31:28]=0;
    wire [3:0] ci={co[23],co[15],co[7],1'b0};
    for(genvar g=0;g<4;g++) begin:chain
        CARRY8 #(.CARRY_TYPE("SINGLE_CY8")) u_carry (
          .CI(ci[g]),.CI_TOP(1'b0),.S(s[g*8+:8]),.DI(di[g*8+:8]),
          .O(sum[g*8+:8]),.CO(co[g*8+:8]));
    end
    assign product=sum[27:0];
`endif
    always_ff @(posedge clk) begin
        if(ce_ab) begin a_q<=a; b_q<=b[2:0]; end
        if(ce_m)m_q<=product;
        if(ce_p)p_q<=m_q;
    end
    assign p={20'd0,p_q};
endmodule
module v8_zcu102_attention_pair_add(input logic clk,reset,
    input logic ce,
    input logic [47:0] x,z,output wire [47:0] p);
    // The 32 unsigned products need at most 19 bits per field.
    // Keep the original registered CE and latency, freeing 4*31 DSPs.
    (* use_dsp="no" *) logic [19:0] lo, hi;
    always_ff @(posedge clk) begin
        if (ce) begin
            lo <= x[19:0] + z[19:0];
            hi <= x[43:24] + z[43:24];
        end
    end
    assign p = {4'b0,hi,4'b0,lo};
endmodule
