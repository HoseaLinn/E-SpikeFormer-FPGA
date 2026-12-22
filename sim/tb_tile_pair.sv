`timescale 1ns/1ps
// Scalar reference uses direct signed MACs and the two separable rows of A^T.
// Exercise both C16 component packing and full 32-channel groups with bubbles.
module tb_tile_pair;
    glbl #(.ROC_WIDTH(100), .GRES_START(10), .GRES_WIDTH(10)) glbl();
    bit clk, rst_n, valid, first, last, split;
    always #1 clk = !clk;
    logic [191:0] lo, hi;
    logic [319:0] weights;
    logic [4:0] component;
    logic [31:0] zeros, lane_valid;
    logic [15:0] pos;
    logic signed [47:0] bias;
    wire out_valid;
    wire [15:0] out_pos;
    wire signed [47:0] out_acc;
    v5_spike_replay_pe_cluster #(
        .PE_COUNT(1),.BROADCAST_GROUP_SIZE(1),.DSP_PRODUCT_PE_COUNT(1),
        .ENABLE_WINOGRAD_F23(1),.ENABLE_DUAL_POSITION(1),
        .ENABLE_F23_EXACT_EXTENSION(1),.ENABLE_R9_DSP_PAIR(1),
        .ENABLE_SHARED_LANE_MASK(1),.ENABLE_R8_ZERO_HOLD(1),.INTERNAL_ACC_W(34)
    ) dut(.clk,.rst_n,.clear(1'b0),.in_valid(valid),.in_ready(),
        .in_issue_ce(valid),.in_pe_mask(1'b1),.in_first(first),.in_last(last),
        .in_pos(pos),.in_bias(bias),.in_lane_valid(lane_valid),.in_weight(weights),
        .in_spike('0),.in_dw_spike('0),.in_depthwise(1'b0),
        .in_dual_position(1'b0),.in_winograd_f23(1'b1),.in_winograd_2d(1'b1),
        .in_winograd_split_c16(split),.in_winograd_component(component),
        .in_winograd_spike(lo),.in_prior_factor(hi),.in_tile_pair(1'b1),
        .in_lane_zero_win(zeros),.in_lane_zero_spike('0),.in_lane_zero_odd('0),
        .in_winograd_extension_kind('0),.in_winograd_layer_id(5'd31),
        .in_output_base('0),.in_group('0),.out_valid,.out_pos,.out_acc);

    function automatic int at(input int r, k);
        if (r==0) return k==3 ? 0 : 1;
        return k==0 ? 0 : k==1 ? 1 : -1;
    endfunction
    localparam int N=512;
    longint signed expected [0:N*8-1];
    int seen;
    always @(negedge clk) if (rst_n && out_valid) begin
        if (out_pos!==seen || $signed(out_acc)!==expected[seen])
            $fatal(1,"position=%0d expected pos=%0d value=%0d expected=%0d",out_pos,seen,out_acc,expected[seen]);
        seen++;
    end
    initial begin
        repeat (4) @(negedge clk);
        rst_n=1;
        for (int t=0;t<N;t++) begin
            split=t%2;
            pos=t*8+4;
            bias=$signed($urandom);
            for (int j=0;j<8;j++) expected[8*t+j]=bias;
            for (int c=0;c<16;c+=(split?2:1)) begin
                valid=0;
                repeat ($urandom_range(2)) @(negedge clk);
                valid=1; first=c==0; last=c==(split?14:15); component=c;
                for (int l=0;l<32;l++) begin
                    int a,b,w;
                    a=int'($urandom_range(24))-8;
                    b=int'($urandom_range(24))-8;
                    if (a==11 || a==13) a=0; // split by the provider on the low path
                    w=(int'($urandom_range(255))-128)*4;
                    // Stress simultaneous extrema, stale weight hold and
                    // signed borrow even when one whole tile is zero.
                    case (t % 32)
                        0: begin a=-8; b=16; w=-512; end
                        1: begin a=16; b=-8; w=508; end
                        2: begin a=0; b=0; end
                        3: begin a=-1; b=0; end
                        4: begin a=0; b=13; end
                        default: ;
                    endcase
                    lane_valid[l]=(t%32<5) || ($urandom_range(7)!=0);
                    lo[l*6+:6]=a; hi[l*6+:6]=b;
                    zeros[l]=a==0;
                    weights[l*10+:10]=w;
                    for (int j=0;j<8;j++)
                        expected[8*t+j]+=at((j/2)%2,c/4)*at(j%2,c%4+(split && l>=16))*
                                          (j<4?b:a)*(lane_valid[l]?w/4:0);
                end
                @(negedge clk);
            end
        end
        valid=0;
        repeat (24) @(negedge clk);
        if (seen!=N*8) $fatal(1,"missing results: %0d",seen);
        $display("F23_TILE_PAIR_PASS outputs=%0d",seen);
        $finish;
    end
endmodule
