`timescale 1ns/1ps
// One to four positions share resident weights. This eight-bank mirror observes
// canonical activation writes; the original store owns epoch publication.
module v8_zcu102_linear_activation_provider #(
    parameter integer SPATIAL_LANES=4, POS_W=8, GROUP_W=7, CHANNEL_W=10,
    parameter integer STATIC_SHARED_ARRAY=0
)(
    input logic clk,rst_n,clear,
    input logic wr_valid,write_epoch,active_epoch,active_valid,
    input logic [POS_W-1:0] wr_position,
    input logic [4:0] wr_tile,wr_valid_lanes,
    input logic [71:0] wr_data,
    input logic cfg_valid,input logic [CHANNEL_W-1:0] cfg_channels,
    input tri0 cfg_single_position,
    input tri0 cfg_spatial_3x3,
    input tri0 cfg_dw_3x3,
    input tri0 [4:0] cfg_dw_blk0,
    input logic [GROUP_W-1:0] cfg_group_count,
    output wire cfg_ready,busy,fault,
    input logic req_valid,output wire req_ready,
    input logic [POS_W-1:0] req_position,
    input logic [GROUP_W-1:0] req_group,
    output logic rsp_valid,input logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_W-1:0] rsp_group,
    output logic [383:0] rsp_spikes,
    output logic [31:0] rsp_lane_valid,
    output logic [63:0] accepted_requests,retired_responses,physical_reads
);
    // 26101617: an elastic capture stage separates the BRAM read from
    // record rotation/lane selection. Payload has no reset and can be absorbed
    // into the native BRAM output register; native synthesis must prove this.
    logic capture_valid;
    logic [POS_W-1:0] capture_position;
    logic [GROUP_W-1:0] capture_group;
    logic [1:0] capture_offset;
    logic capture_tile_odd;
    logic capture_valid0,capture_valid1;
    logic [1:0] capture_sb0,capture_sb1;
    logic [4:0] capture_ch_blk;
    logic [71:0] capture_words[0:7];
    logic mem_valid,fault_q,wvalid,wepoch,configured;
    logic single_position_q;
    logic spatial_3x3_q,dw_3x3_q;
    logic [4:0] dw_blk0_q;
    logic [GROUP_W-1:0] groups_q;
    logic [POS_W-1:0] mem_position,wposition;
    logic [GROUP_W-1:0] mem_group;
    logic [4:0] wtile;
    logic [71:0] wdata,read_words[0:7];
    wire [143:0] ordered_record[0:3];
    logic [1:0] mem_offset;
    logic mem_tile_odd;
    logic mem_valid0,mem_valid1;
    logic [1:0] mem_sb0,mem_sb1;
    logic [4:0] mem_ch_blk;
    logic [CHANNEL_W-1:0] channels_q;
    wire out_space=!rsp_valid || rsp_ready;
    wire capture_space=!capture_valid || out_space;
    wire mem_space=!mem_valid || capture_space;
    // Keep the 3x3 geometry and reset/admission logic off BRAM
    // ADDR/EN pins. A command holds the epoch, address and lane rotation
    // until the memory stage advances, including arbitrary output stalls.
    logic cmd_valid;
    logic [POS_W-1:0] cmd_position;
    logic [GROUP_W-1:0] cmd_group;
    logic [1:0] cmd_offset,cmd_sb0,cmd_sb1,cmd_start;
    logic cmd_odd,cmd_valid0,cmd_valid1;
    logic [4:0] cmd_blk;
    logic [3:0] cmd_mask;
    wire cmd_space=!cmd_valid || mem_space;
    wire request_gate=rst_n && !clear && !fault_q && active_valid;
    wire request_space,issue_valid,issue_ready,issue_epoch;
    wire [POS_W-1:0] issue_position;
    wire [GROUP_W-1:0] issue_group;
    wire req_fire=req_valid && req_ready;
    wire issue_fire=issue_valid && issue_ready;
    // The queue owns the epoch/address until the BRAM read. Registered head
    // and local credit remove remaining-mask/request-last from BRAM EN/ADDR.
    // Full-queue drain may cost one admission bubble; steady-state II is one.
    v5_p24_ready_cut_head_tail2 #(.PAYLOAD_W(1+POS_W+GROUP_W)) request_cut (
        .clk(clk),.rst_n(rst_n),.clear(clear),
        .s_valid(req_valid && request_gate),.s_ready(request_space),
        .s_payload({active_epoch,req_position,req_group}),
        .m_valid(issue_valid),.m_ready(issue_ready),
        .m_payload({issue_epoch,issue_position,issue_group}));
    assign issue_ready=rst_n && !clear && !fault_q && cmd_space;
    wire ext_3x3_mode = (STATIC_SHARED_ARRAY != 0) && (spatial_3x3_q || dw_3x3_q);
    logic [3:0] ext_tap_c;
    logic [4:0] eff_ch_blk_c;
    logic [3:0] ext_oy_c, ext_ox0_c;
    logic [1:0] ext_ky_c, ext_kx_c;
    logic signed [5:0] ext_iy_c, ext_ix0_c, ext_ix1_c;
    logic ext_valid0_c, ext_valid1_c;
    logic [7:0] ext_in_pos0_c, ext_in_pos1_c;
    always_comb begin
        ext_tap_c = 4'd4;
        eff_ch_blk_c = issue_group[4:0];
        if (STATIC_SHARED_ARRAY != 0) begin
            if (spatial_3x3_q) begin
                ext_tap_c = issue_group[5:2];
                eff_ch_blk_c = {3'd0, issue_group[1:0]};
            end else if (dw_3x3_q) begin
                if (issue_group >= GROUP_W'(9)) begin
                    ext_tap_c = 4'(issue_group - GROUP_W'(9));
                    eff_ch_blk_c = dw_blk0_q + 5'd1;
                end else begin
                    ext_tap_c = issue_group[3:0];
                    eff_ch_blk_c = dw_blk0_q;
                end
            end
        end
        ext_oy_c = 4'(issue_position / 8'd14);
        ext_ox0_c = 4'(issue_position % 8'd14);
        unique case (ext_tap_c)
            4'd0: begin ext_ky_c=2'd0; ext_kx_c=2'd0; end
            4'd1: begin ext_ky_c=2'd0; ext_kx_c=2'd1; end
            4'd2: begin ext_ky_c=2'd0; ext_kx_c=2'd2; end
            4'd3: begin ext_ky_c=2'd1; ext_kx_c=2'd0; end
            4'd4: begin ext_ky_c=2'd1; ext_kx_c=2'd1; end
            4'd5: begin ext_ky_c=2'd1; ext_kx_c=2'd2; end
            4'd6: begin ext_ky_c=2'd2; ext_kx_c=2'd0; end
            4'd7: begin ext_ky_c=2'd2; ext_kx_c=2'd1; end
            default: begin ext_ky_c=2'd2; ext_kx_c=2'd2; end
        endcase
        ext_iy_c  = $signed({2'd0, ext_oy_c})  + $signed({4'd0, ext_ky_c}) - 6'sd1;
        ext_ix0_c = $signed({2'd0, ext_ox0_c}) + $signed({4'd0, ext_kx_c}) - 6'sd1;
        ext_ix1_c = ext_ix0_c + 6'sd1;
        ext_valid0_c = ext_3x3_mode ? ((ext_iy_c >= 0) && (ext_iy_c < 6'sd14) && (ext_ix0_c >= 0) && (ext_ix0_c < 6'sd14)) : 1'b1;
        ext_valid1_c = ext_3x3_mode ? ((ext_iy_c >= 0) && (ext_iy_c < 6'sd14) && (ext_ix1_c >= 0) && (ext_ix1_c < 6'sd14)) : (!single_position_q);
        ext_in_pos0_c = ext_3x3_mode ? (ext_valid0_c ? 8'(ext_iy_c * 6'sd14 + ext_ix0_c) : 8'd0) : issue_position;
        ext_in_pos1_c = ext_3x3_mode ? (ext_valid1_c ? 8'(ext_iy_c * 6'sd14 + ext_ix1_c) : 8'd0) : (issue_position + 8'd1);
    end
    wire [6:0] channel_tile=(7'(eff_ch_blk_c)*7'd4)/7'd3;
    wire [1:0] channel_offset=2'(eff_ch_blk_c % 3);
    localparam integer LAST_REQUEST_POSITION=((196-1)/SPATIAL_LANES)*SPATIAL_LANES;
    wire [POS_W-1:0] last_request_position=single_position_q?'0:POS_W'(LAST_REQUEST_POSITION);
    wire [8:0] valid_positions=single_position_q?9'd1:9'd196;
    wire [3:0] tile_even_c = 4'((channel_tile+channel_tile[0])>>1);
    wire [3:0] tile_odd_c  = 4'(channel_tile>>1);
    wire [10:0] even_addr={issue_epoch,issue_position[7:2],tile_even_c};
    wire [10:0] odd_addr={issue_epoch,issue_position[7:2],tile_odd_c};
    wire [10:0] write_addr={wepoch,wposition[7:2],wtile[4:1]};
    assign fault=fault_q;
    wire busy_raw=configured || issue_valid || cmd_valid || mem_valid || capture_valid || rsp_valid;
    logic busy_q;
    // Publish ownership on the same configuration/request edge. Idle is
    // conservative by one clock, cutting child pipeline state from the
    // descriptor-admission and counter clock-enable cones.
    always_ff @(posedge clk) begin
        if(!rst_n || clear)busy_q<=1'b0;
        else if((cfg_valid&&cfg_ready)||req_fire)busy_q<=1'b1;
        else if(!busy_raw)busy_q<=1'b0;
    end
    assign busy=busy_q;
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk)if(rst_n&&!clear&&busy_raw&&!busy)
        $fatal(1,"ZCU_PARALLEL_BUSY_EARLY_IDLE");
`endif
    assign cfg_ready=!busy && !clear;
    assign req_ready=request_gate && request_space;
    for(genvar p=0;p<4;p++)begin:record_order
        assign ordered_record[p]=capture_tile_odd?{capture_words[p*2],capture_words[p*2+1]}:{capture_words[p*2+1],capture_words[p*2]};
    end
    always_ff @(posedge clk) begin
        wvalid<=rst_n && wr_valid;
        // Payload is observed only when the independently registered wvalid
        // commits it on the following edge. Free sampling removes the global
        // write-admission cone from payload/address CE/R without adding latency.
        wposition<=wr_position;wtile<=wr_tile;wepoch<=write_epoch;
        for(integer l=0;l<24;l++)wdata[l*3+:3]<=(l<wr_valid_lanes)?wr_data[l*3+:3]:3'd0;
    end
    // P2 DW: columns x-1..x+2 are always in four distinct spatial banks.
    // Each bank supplies the same 24-channel record. Never wrap across rows.
    wire [7:0] dw_start = issue_position[7:0] + (issue_group==0 ? 8'd241 :
                                                 issue_group==1 ? 8'd255 : 8'd13);
    wire dw_row_ok = !(issue_group==0 && issue_position<14 ||
                       issue_group==2 && issue_position>=182);
    wire dw_left = issue_position==0 || issue_position==14 || issue_position==28 || issue_position==42 || issue_position==56 || issue_position==70 || issue_position==84 || issue_position==98 || issue_position==112 || issue_position==126 || issue_position==140 || issue_position==154 || issue_position==168 || issue_position==182;
    wire dw_right = issue_position==12 || issue_position==26 || issue_position==40 || issue_position==54 || issue_position==68 || issue_position==82 || issue_position==96 || issue_position==110 || issue_position==124 || issue_position==138 || issue_position==152 || issue_position==166 || issue_position==180 || issue_position==194;
    logic [3:0] dw_mask_m,dw_mask_c;
    logic [1:0] dw_start_m,dw_start_c;
    for(genvar b=0;b<8;b++) begin:activation_bank
        (* ram_style="block" *) logic [71:0] payload[0:2047];
        // A three-position block can cross the four-bank row boundary.
        // Compute the row separately for each bank; never read beyond 195.
        wire [1:0] spatial_distance=2'(b/2)-issue_position[1:0];
        wire [5:0] spatial_row=issue_position[7:2]+6'((b/2)<issue_position[1:0]);
        wire [10:0] bank_addr={issue_epoch,spatial_row,
            ((b%2)==0 ? even_addr[3:0] : odd_addr[3:0])};
        wire normal_bank_read=(SPATIAL_LANES==3) ?
            (spatial_distance<3 && (9'(issue_position)+9'(spatial_distance))<valid_positions) :
            (SPATIAL_LANES==1 ? (b/2)==issue_position[1:0] :
             (SPATIAL_LANES==4 || (b/2)/2==issue_position[1]));
        wire ext_hit0 = ext_3x3_mode && ext_valid0_c && (ext_in_pos0_c[1:0] == 2'(b/2));
        wire ext_hit1 = ext_3x3_mode && ext_valid1_c && (ext_in_pos1_c[1:0] == 2'(b/2));
        wire [5:0] ext_row_sel = ext_hit0 ? ext_in_pos0_c[7:2] : ext_in_pos1_c[7:2];
        wire [10:0] ext_bank_addr = {issue_epoch, ext_row_sel, ((b%2)==0 ? tile_even_c : tile_odd_c)};
        // A P2 single-position head reads only spatial position zero.
        // Ordinary P2/P3/P4 addressing and the response pipeline are unchanged.
        wire [5:0] dw_row = dw_start[7:2] + 6'((b/2)<dw_start[1:0]);
        wire bank_read = dw_3x3_q ? (dw_blk0_q[0]==(b%2)) : ext_3x3_mode ? (ext_hit0 || ext_hit1) :
            (normal_bank_read && !(SPATIAL_LANES==2 && single_position_q && (b/2)!=0));
        wire [10:0] eff_rd_addr = dw_3x3_q ? {issue_epoch,dw_row,dw_blk0_q[4:1]} : ext_3x3_mode ? ext_bank_addr :
            ((SPATIAL_LANES==3)?bank_addr:((b%2)==0?even_addr:odd_addr));
        (* keep="true", shreg_extract="no" *) logic [10:0] addr_q;
        logic read_q;
        always_ff @(posedge clk) begin
            if(cmd_space)begin
                addr_q<=eff_rd_addr;
                read_q<=bank_read;
            end
            if(wvalid && {wposition[1:0],wtile[0]}==3'(b))payload[write_addr]<=wdata;
            if(cmd_valid && read_q && mem_space)read_words[b]<=payload[addr_q];
            if(capture_space)capture_words[b]<=read_words[b];
        end
    end
    always_ff @(posedge clk) begin
        if(!rst_n || clear) begin
            cmd_valid<=0;mem_valid<=0;capture_valid<=0;rsp_valid<=0;fault_q<=0;configured<=0;single_position_q<=0;
            spatial_3x3_q<=0;dw_3x3_q<=0;dw_blk0_q<=0;
            mem_valid0<=0;mem_valid1<=0;mem_sb0<=0;mem_sb1<=0;mem_ch_blk<=0;
            capture_valid0<=0;capture_valid1<=0;capture_sb0<=0;capture_sb1<=0;capture_ch_blk<=0;
            accepted_requests<=0;retired_responses<=0;physical_reads<=0;
        end else begin
            if(cfg_valid&&cfg_ready)begin
                channels_q<=cfg_channels;groups_q<=cfg_group_count;configured<=1;single_position_q<=cfg_single_position;
                spatial_3x3_q<=(STATIC_SHARED_ARRAY!=0)&&cfg_spatial_3x3;
                dw_3x3_q<=(STATIC_SHARED_ARRAY!=0)&&cfg_dw_3x3;
                dw_blk0_q<=cfg_dw_blk0;
                if(cfg_single_position && SPATIAL_LANES!=1 && SPATIAL_LANES!=2 && SPATIAL_LANES!=3)fault_q<=1;
            end
            if(rsp_valid&&rsp_ready&&rsp_position==last_request_position&&rsp_group==groups_q-1'b1)configured<=0;
            if(cmd_space)cmd_valid<=issue_fire;
            if(mem_space)begin
                mem_valid<=cmd_valid;
                dw_start_m<=cmd_start;dw_mask_m<=cmd_mask;
                mem_position<=cmd_position;mem_group<=cmd_group;
                mem_offset<=cmd_offset;mem_tile_odd<=cmd_odd;
                mem_valid0<=cmd_valid0;mem_valid1<=cmd_valid1;
                mem_sb0<=cmd_sb0;mem_sb1<=cmd_sb1;mem_ch_blk<=cmd_blk;
            end
            if(capture_space)begin
                capture_valid<=mem_valid;
                if(mem_valid)begin
                    dw_start_c<=dw_start_m;dw_mask_c<=dw_mask_m;
                    capture_position<=mem_position;capture_group<=mem_group;
                    capture_offset<=mem_offset;capture_tile_odd<=mem_tile_odd;
                    capture_valid0<=mem_valid0;capture_valid1<=mem_valid1;
                    capture_sb0<=mem_sb0;capture_sb1<=mem_sb1;capture_ch_blk<=mem_ch_blk;
                end
            end
            if(req_fire)accepted_requests<=accepted_requests+1'b1;
            if(issue_fire)begin
                cmd_start<=dw_start[1:0];
                cmd_mask<={4{dw_row_ok}} & {!dw_right,2'b11,!dw_left};
                cmd_position<=issue_position;cmd_group<=issue_group;
                cmd_offset<=channel_offset;cmd_odd<=channel_tile[0];
                cmd_valid0<=ext_valid0_c;cmd_valid1<=ext_valid1_c;
                cmd_sb0<=ext_in_pos0_c[1:0];cmd_sb1<=ext_in_pos1_c[1:0];cmd_blk<=eff_ch_blk_c;
                physical_reads<=physical_reads+64'(((SPATIAL_LANES==2 && single_position_q) || (SPATIAL_LANES==3 && (single_position_q || issue_position==195)))?2:SPATIAL_LANES*2);
                if((issue_position%SPATIAL_LANES)!=0||issue_position>last_request_position||
                   (ext_3x3_mode ? (issue_group>=groups_q) : (issue_group>23)))fault_q<=1;
            end
            if(rsp_valid&&rsp_ready)retired_responses<=retired_responses+1'b1;
            if(out_space)begin
                rsp_valid<=capture_valid;
                if(capture_valid)begin
                    rsp_position<=capture_position;rsp_group<=capture_group;
                    rsp_spikes<=0;
                    if(dw_3x3_q)begin
                        for(integer k=0;k<4;k++)
                            rsp_spikes[k*72+:72]<=dw_mask_c[k] ? capture_words[{(dw_start_c+2'(k)),dw_blk0_q[0]}] : 72'd0;
                    end else for(integer p=0;p<SPATIAL_LANES;p++)for(integer l=0;l<32;l++)begin
                        if (ext_3x3_mode) begin
                            automatic logic lane_v = (p==0) ? capture_valid0 : (p==1) ? capture_valid1 : 1'b0;
                            automatic integer sb_idx = (p==0) ? integer'(capture_sb0) : integer'(capture_sb1);
                            if (!lane_v || (integer'(capture_ch_blk)*32+l)>=channels_q) begin
                                rsp_spikes[p*96+l*3+:3]<=3'd0;
                            end else begin
                                case(capture_offset)
                                    0:rsp_spikes[p*96+l*3+:3]<=ordered_record[sb_idx][l*3+:3];
                                    1:rsp_spikes[p*96+l*3+:3]<=ordered_record[sb_idx][(l+8)*3+:3];
                                    default:rsp_spikes[p*96+l*3+:3]<=ordered_record[sb_idx][(l+16)*3+:3];
                                endcase
                            end
                        end else begin
                            case(capture_offset)
                                0:rsp_spikes[p*96+l*3+:3]<=ordered_record[(p+integer'(capture_position[1:0]))%4][l*3+:3];
                                1:rsp_spikes[p*96+l*3+:3]<=ordered_record[(p+integer'(capture_position[1:0]))%4][(l+8)*3+:3];
                                default:rsp_spikes[p*96+l*3+:3]<=ordered_record[(p+integer'(capture_position[1:0]))%4][(l+16)*3+:3];
                            endcase
                            if((capture_group*32+l)>=channels_q || (SPATIAL_LANES==3 && (9'(capture_position)+p)>=valid_positions) || (SPATIAL_LANES==2 && single_position_q && p!=0))rsp_spikes[p*96+l*3+:3]<=0;
                        end
                    end
                    for(integer l=0;l<32;l++)rsp_lane_valid[l]<=((ext_3x3_mode ? integer'(capture_ch_blk) : integer'(capture_group))*32+l)<channels_q;
                end
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    initial if(SPATIAL_LANES<1 || SPATIAL_LANES>4)$fatal(1,"ZCU_SPATIAL_LANES_UNSUPPORTED");
    assert property(@(posedge clk) disable iff(!rst_n||clear)
        !clear && rsp_valid&&!rsp_ready |=> rsp_valid&&$stable({rsp_position,rsp_group,rsp_spikes,rsp_lane_valid}))
        else $fatal(1,"ZCU_PARALLEL_ACTIVATION_STALL");
    always_ff @(posedge clk)if(rst_n&&!clear)begin
        if(wvalid&&active_valid&&wepoch==active_epoch)$fatal(1,"ZCU_PARALLEL_ACTIVE_WRITE");
        // Holding VALID while READY is low is legal; configured blocks replay.
    end
`endif
endmodule

// Direct inactive-bank writes hide refill behind arithmetic. Bank ownership
// switches only after all results drain; no staged-to-working payload copy.
module v8_zcu102_parallel_linear_endpoint #(
    parameter integer SPATIAL_LANES=4, POS_W=8,POSITION_COUNT_W=8,GROUP_W=7,
    parameter integer OUTPUT_W=10,TILE_TAG_W=16,ACC_W=48,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter integer STATIC_SHARED_ARRAY = 0
)(
    input wire att_share_valid,
    input wire [863:0] att_share_a,
    input wire [95:0] att_share_b,
    output wire [895:0] att_share_p,
    input logic clk,rst_n,clear,
    input logic stage_begin_valid,output wire stage_begin_ready,
    input logic [GROUP_W-1:0] stage_begin_group_count,
    input logic [4:0] stage_begin_output_count,
    input logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    input tri0 stage_begin_depthwise,
    input tri0 [OUTPUT_W-1:0] stage_begin_output_base,
    input tri0 stage_discard,               // forget a staged tile that nobody has claimed
    input logic stage_weight_valid,output wire stage_weight_ready,
    input logic [127:0] stage_weight_data,input logic stage_weight_last,
    input logic stage_bias_valid,output wire stage_bias_ready,
    input logic [127:0] stage_bias_data,input logic stage_bias_last,
    output logic stage_done,stage_active,staged_ready,
    output wire stage_full,
    input logic activate_valid,
    input tri0 use_unowned_activate_block,
    input tri0 activate_block_start,
    output wire activate_ready,
    output wire copy_active,output logic copy_done,
    input logic start_valid,output wire start_ready,
    input logic [POSITION_COUNT_W-1:0] cfg_position_count,
    input logic [GROUP_W-1:0] cfg_group_count,
    input logic [OUTPUT_W-1:0] cfg_output_base,
    input logic [TILE_TAG_W-1:0] cfg_tile_tag,
    input tri0 cfg_depthwise,
    input logic cfg_use_group_mask,group_mask_valid,
    output wire group_mask_ready,
    input logic [POS_W-1:0] group_mask_position,
    input logic [23:0] group_mask_bits,
    output logic busy,done,output wire fault,
    output wire activation_req_valid,input logic activation_req_ready,
    output wire [POS_W-1:0] activation_req_position,
    output wire [GROUP_W-1:0] activation_req_group,
    input logic activation_rsp_valid,output wire activation_rsp_ready,
    input logic [POS_W-1:0] activation_rsp_position,
    input logic [GROUP_W-1:0] activation_rsp_group,
    input logic [383:0] activation_rsp_parallel_spike,
    input logic [95:0] activation_rsp_spike,
    input logic [31:0] activation_rsp_lane_valid,
    output wire result_valid,input logic result_ready,
    output wire [POS_W-1:0] result_position,
    output wire [OUTPUT_W-1:0] result_output_base,
    output wire [TILE_TAG_W-1:0] result_tile_tag,
    output wire [23:0] result_pe_mask,
    output wire [24*ACC_W-1:0] result_acc,
    input wire power_root_clk
);
    logic active_valid,local_fault;
    // The 512-row RAM of every PE row holds a queue of tiles: the active one and up to 31 loaded ahead.
    // A tile takes 4, 8, 16, 32 or 64 rows at an address aligned to that size, so base | group is the address
    // and neither the read nor the write path contains an adder.
    localparam integer QL=5;
    (* max_fanout=12 *) logic [8:0] stage_base;
    logic [8:0] active_base,head_base,plan_base,row_end;
    logic [6:0] plan_size;logic [7:0] plan_cost,stage_cost,active_cost,head_cost;logic [9:0] rows_used;
    logic [3:0] plan_age;logic plan_fit;
    logic [QL-1:0] queue_wr,queue_rd;logic [QL:0] queue_n;logic popped_q;
    logic [5:0] head_groups;logic [4:0] head_outputs;logic head_dw;logic [TILE_TAG_W-1:0] head_tag;
    localparam integer MW=9+8+6+5+1+TILE_TAG_W;
    (* ram_style="distributed" *) logic [MW-1:0] queue_meta[0:(1<<QL)-1];
    (* ram_style="distributed" *) logic [127:0] queue_bias0[0:(1<<QL)-1],queue_bias1[0:(1<<QL)-1],queue_bias2[0:(1<<QL)-1],
                                               queue_bias3[0:(1<<QL)-1],queue_bias4[0:(1<<QL)-1],queue_bias5[0:(1<<QL)-1];
    logic [5:0] stage_groups,active_groups,stage_ddr_groups;
    logic [4:0] stage_outputs,bias_pair; (* max_fanout=12 *) logic [5:0] write_group; (* max_fanout=12 *) logic [4:0] write_pe;
    logic stage_dw_q,active_dw_q;
    logic [OUTPUT_W-1:0] stage_dw_base_q;
    logic [4:0] stage_dw_blk0_q;
    logic [TILE_TAG_W-1:0] stage_tag,active_tag;
    logic [767:0] stage_bias,active_bias;
    logic [23:0] active_mask;
    logic weights_done,biases_done;
    logic [10:0] stage_records;
    wire begin_fire=stage_begin_valid&&stage_begin_ready;
    wire activate_fire=activate_valid&&activate_ready;
    // R9c T1: 768-bit bias copy one cycle after activation from a registered pulse.
    (* max_fanout = 48 *) logic r9c_activate_q = 1'b0;
    always_ff @(posedge clk) r9c_activate_q <= activate_fire;
    always_ff @(posedge clk) if (r9c_activate_q) active_bias <= stage_bias;
    wire start_fire=start_valid&&start_ready;
    wire [319:0] record;
    // All three positions consume the same group on the same edge.
    // P3 shares one resident owner; P2/P4 retain their original pairing.
    localparam integer WEIGHT_OUTPUT_COPIES=(SPATIAL_LANES==3 ? 1 : (SPATIAL_LANES+1)/2)*4;
    wire [WEIGHT_OUTPUT_COPIES*320-1:0] local_weight_records;
    wire decoded_valid,decoded_last,decoder_ready,decoder_fault;
    wire pe_write_fire=decoded_valid&&stage_active&&!weights_done;
    wire dw_expand_last=(!stage_dw_q)||(write_group==stage_groups-6'd1);
    wire decoded_fire=pe_write_fire&&dw_expand_last;
    wire bias_fire=stage_bias_valid&&stage_bias_ready;
    logic [POSITION_COUNT_W-1:0] positions, positions_m1;
    // P3 has a partial final spatial block; P2 additionally supports the
    // one-position classification head without issuing or retiring lane one.
    wire clipped_tail=(SPATIAL_LANES==3) ||
        (SPATIAL_LANES==2 && positions==1);
    logic [OUTPUT_W-1:0] output_base;
    logic [POS_W-1:0] request_position;
    logic [5:0] request_group;
    logic requests_done;
    logic [4:0] outstanding;
    (* extract_enable = "no" *) logic [4:0] reservations;
    (* extract_reset="no" *) logic [1:0] output_lane;
    wire local_active_ok = rst_n && !clear;
    logic response_pipe_valid,response_pipe_first,response_pipe_last;
    (* keep="true" *) wire rsp_spikes_nonzero = |activation_rsp_parallel_spike[SPATIAL_LANES*96-1:0];
    (* keep="true",equivalent_register_removal="no",max_fanout=32,shreg_extract="no" *)
    logic response_pipe_nonzero_q;
    logic [POS_W-1:0] response_pipe_position;
    logic [383:0] response_pipe_spikes;
    logic math_valid,math_first,math_last;
    logic [POS_W-1:0] math_position;
    logic [383:0] math_spikes;
    wire [SPATIAL_LANES-1:0] math_out_valid,math_out_ready,math_fault;
    wire [POS_W-1:0] math_out_position[0:SPATIAL_LANES-1];
    wire [23:0] math_out_mask[0:SPATIAL_LANES-1];
    wire [24*ACC_W-1:0] math_out_acc[0:SPATIAL_LANES-1];
    // One issue serves every spatial lane. Skip a group only when all of
    // their exact support masks say zero; keep the physical final group as
    // the provider retirement sentinel, including an entirely zero block.
    logic use_mask,mask_valid,mask_first,next_mask_valid,masks_received;
    logic [23:0] active_group_mask,remaining_mask,next_mask,merge_mask;
    logic [POS_W-1:0] mask_receive_position;
    wire [23:0] final_group_onehot=active_group_mask & ~(active_group_mask>>1);
    wire [23:0] after_group=remaining_mask & (remaining_mask-24'd1);
    wire [23:0] merged_raw=merge_mask | (group_mask_bits & active_group_mask);
    wire need_final_sentinel=(merged_raw==24'd0) || (mask_receive_position==positions_m1);
    wire [23:0] merged_support=merged_raw | (need_final_sentinel ? final_group_onehot : 24'd0);
    wire mask_fire=group_mask_valid&&group_mask_ready;
    wire mask_block_last=(mask_receive_position%SPATIAL_LANES)==SPATIAL_LANES-1 ||
        (clipped_tail && mask_receive_position==positions_m1);
    logic [4:0] selected_group;
    always_comb begin
        selected_group=0;
        for(integer g=23;g>=0;g=g-1)if(remaining_mask[g])selected_group=5'(g);
    end
    wire request_last=use_mask ? (after_group==24'd0) : request_group==active_groups-1'b1;
    wire request_first=use_mask ? mask_first : request_group==0;
    localparam integer META_W=POS_W+8;
    (* ram_style="distributed" *) logic [META_W-1:0] issue_meta[0:15];
    logic [3:0] issue_write,issue_read;
    wire [META_W-1:0] response_meta=issue_meta[issue_read];
    wire request_fire=activation_req_valid&&activation_req_ready;
    wire response_fire=activation_rsp_valid&&activation_rsp_ready;
    wire result_fire=result_valid&&result_ready;
    wire retire_quad=result_fire&&(output_lane==SPATIAL_LANES-1 ||
        (clipped_tail && result_position==positions_m1));
    assign fault=local_fault||decoder_fault||(|math_fault);
    assign stage_begin_ready=local_active_ok&&!fault&&!stage_active&&!stage_done&&plan_age[3]&&plan_fit;
    assign stage_weight_ready=local_active_ok&&!fault&&stage_active&&!weights_done&&decoder_ready;
    assign stage_bias_ready=local_active_ok&&!fault&&stage_active&&!biases_done;
    assign activate_ready=local_active_ok&&!fault&&staged_ready&&!stage_done&&!busy&&!math_valid&&!response_pipe_valid&&reservations==0;
    assign copy_active=1'b0;
    wire effective_activate_block_start=use_unowned_activate_block ? activate_block_start : activate_valid;
    assign start_ready=local_active_ok&&!fault&&active_valid&&!busy&&!math_valid&&!response_pipe_valid&&!effective_activate_block_start&&!copy_done;
    assign group_mask_ready=local_active_ok&&busy&&!fault&&use_mask&&!next_mask_valid&&!masks_received;
    assign activation_req_valid=local_active_ok&&!fault&&busy&&!requests_done&&outstanding<16&&(!request_last||reservations<12)&&(!use_mask||mask_valid);
    assign activation_req_position=request_position;
    assign activation_req_group=GROUP_W'(use_mask ? {1'b0, selected_group} : request_group);
    assign activation_rsp_ready=local_active_ok&&!fault&&busy&&outstanding!=0;
    assign result_valid=busy&&!fault&&math_out_valid[output_lane];
    assign result_position=math_out_position[output_lane];
    assign result_pe_mask=math_out_mask[output_lane];
    assign result_acc=math_out_acc[output_lane];
    assign result_output_base=output_base;
    assign result_tile_tag=active_tag;

    // R7 coarse gate (ported from v8_plus R4 candidate 453aebb7).
    // A math token cannot exist until a tile starts, an activation request
    // fires and its response crosses the local pipeline. Only reset-free
    // operand skew and spike-count flops move to this clock; DSP reset,
    // valid propagation, FIFO, refill and result control stay on clk.
    wire tf_operand_clk;
    generate if (ENABLE_R7_COARSE_CLOCK_GATING != 0) begin : g_operand_clock
        (* DONT_TOUCH = "TRUE" *) logic tf_operand_clk_en_q = 1'b1;
        logic [1:0] drain_q = 2'd3;
        always_ff @(posedge power_root_clk) begin
            if (!rst_n || clear || start_valid || busy) begin
                tf_operand_clk_en_q <= 1'b1;
                drain_q <= 2'd3;
            end else if (drain_q != 0) begin
                tf_operand_clk_en_q <= 1'b1;
                drain_q <= drain_q - 1'b1;
            end else begin
                tf_operand_clk_en_q <= 1'b0;
            end
        end
        (* keep = "true", equivalent_register_removal = "no" *) logic tf_operand_clk_en_neg_q = 1'b1;
        always_ff @(negedge power_root_clk) tf_operand_clk_en_neg_q <= tf_operand_clk_en_q;
`ifdef SYNTHESIS
        (* DONT_TOUCH = "TRUE" *)
        BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_tf_operand (
            .I(power_root_clk), .CE(tf_operand_clk_en_neg_q), .O(tf_operand_clk)
        );
`elsif R7_SIM_BUFGCE
        // Glitch-free behavioural model: enable only changes while clk is low.
        assign tf_operand_clk = power_root_clk & tf_operand_clk_en_neg_q;
`else
        assign tf_operand_clk = clk;
`endif
`ifdef V5_SIM_ASSERTS
        always_ff @(posedge clk) if (rst_n && !clear && (math_valid || response_pipe_valid) && !tf_operand_clk_en_neg_q)
            $fatal(1,"R7_TF_OPERAND_CLOCK_ASLEEP_ON_MATH");
`endif
    end else begin : g_original_operand_clock
        assign tf_operand_clk = clk;
    end endgenerate
    for(genvar p=0;p<SPATIAL_LANES;p++)begin:spatial_lane
        wire [7679:0] local_read_weights;
        // One resident weight owner per adjacent arithmetic pair.
        // Both consumers use the same weight group for each response token.
        if ((SPATIAL_LANES==3) ? (p==0) : ((p % 2)==0)) begin:weight_owner
            for(genvar pe=0;pe<24;pe++)begin:local_weight_bank
                // Same refill edge as A9, but one physical payload register
                // beside each row. Gate capture by PE match to cut 23/24 idle writes.
                // R9c T2: capture enable from registers only (write_pe); data is used by the row
                // write of the fire cycle exactly as before.
                (* keep="true", max_fanout=80 *) wire pe_refill_en = (write_pe == pe);
                (* keep="true",equivalent_register_removal="no",shreg_extract="no" *)
                logic [319:0] refill_payload_q;
                wire [319:0] raw_pe_rec = local_weight_records[((p/2)*4+pe/6)*320+:320];
                logic [319:0] dw_pe_rec;
                logic [29:0] row_taps;
                always_comb begin
                    case(write_group[1:0])
                        0: row_taps=raw_pe_rec[29:0];
                        1: row_taps=raw_pe_rec[59:30];
                        default: row_taps=raw_pe_rec[89:60];
                    endcase
                    // DW channel pair uses separate B inputs. Lanes 0..2
                    // feed only the low field, 3..5 only the high field.
                    // Signed -512 encodes zero in offset-binary.
                    dw_pe_rec='0;
                    if(pe%2==0)dw_pe_rec[59:0]={{3{10'h200}},row_taps};
                    else dw_pe_rec[59:30]=row_taps;
                end
                always_ff @(posedge clk) if (pe_refill_en)
                    refill_payload_q <= ((STATIC_SHARED_ARRAY != 0) && stage_dw_q) ? dw_pe_rec : raw_pe_rec;
                wire [8:0] row_wr_addr = stage_base | 9'(write_group);
                wire [8:0] row_rd_addr = active_base | 9'(activation_rsp_group[5:0]);
                v8_zcu102_local_weight_row row(
                    .clk(clk),.rst_n(rst_n),.clear(clear),
                    .write_valid(pe_write_fire&&write_pe==pe),
                    .write_address(row_wr_addr),
                    .write_data(refill_payload_q),
                    .read_en_0(busy),
                    .read_en_1(response_pipe_nonzero_q),
                    .read_address(row_rd_addr),
                    .read_data(local_read_weights[pe*320+:320]));
`ifdef V5_SIM_ASSERTS
    initial if(SPATIAL_LANES<1 || SPATIAL_LANES>4)$fatal(1,"ZCU_SPATIAL_LANES_UNSUPPORTED");
                always_ff @(posedge clk)if(rst_n&&!clear&&row.write_valid_q&&active_valid)begin
                    if(9'(row.write_address_q-active_base)<9'(active_groups))
                        $fatal(1,"ZCU_LOCAL_WEIGHT_PENDING_LIVE_OVERWRITE");
                end
`endif
            end
        end else begin:weight_consumer
            assign local_read_weights=spatial_lane[(SPATIAL_LANES==3)?0:p-1].local_read_weights;
        end
        wire [895:0] share_out;
        if(p==0)assign att_share_p=share_out;
        assign math_out_ready[p]=result_ready&&busy&&!fault&&output_lane==p;
        v8_tf_dual_position_compute #(.SHARE_ENABLE(p==0),.POS_W(POS_W),.ACC_W(ACC_W),.POSITION_OFFSET(p),.BYPASS_WEIGHT_INPUT_REGISTER(1),.POSITION_ALIGNMENT(SPATIAL_LANES),.USE_FABRIC_REDUCTION(1),
            .SEPARATE_OPERAND_CLOCK(ENABLE_R7_COARSE_CLOCK_GATING),.ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION)) arithmetic(
                    .att_share_valid(att_share_valid),.att_share_a(att_share_a),
        .att_share_b(att_share_b),.att_share_p(share_out),
.share_clk(power_root_clk),.operand_clk(tf_operand_clk),
            .clk(clk),.rst_n(rst_n),.clear(clear),.dw_issue(math_valid && active_dw_q),
            .dw_window(math_spikes[(p%2)*72+:216]),.in_valid(math_valid && !active_dw_q &&
                (!clipped_tail || (9'(math_position)+p)<9'(positions))),
            .in_first(math_first),.in_last(math_last),.in_position(math_position),
            .in_weight(local_read_weights),.in_bias(active_bias),.in_spike(math_spikes[p*96+:96]),
            .in_mask(active_mask),.out_valid(math_out_valid[p]),.out_ready(math_out_ready[p]),
            .out_position(math_out_position[p]),.out_mask(math_out_mask[p]),
            .out_acc(math_out_acc[p]),.fault(math_fault[p]));
    end
    v13_tf_bitplane_decoder #(.OUTPUT_COPIES(WEIGHT_OUTPUT_COPIES)) decoder(
        .clk(clk),.rst_n(rst_n),.clear(clear || stage_discard),.start(begin_fire),
        .record_count(12'(stage_begin_group_count)*12'(stage_begin_output_count)),
        .s_valid(stage_weight_valid&&stage_active&&!weights_done),.s_ready(decoder_ready),
        .s_data(stage_weight_data),.s_last(stage_weight_last),
        .m_valid(decoded_valid),.m_ready(stage_active&&!weights_done&&dw_expand_last),
        .m_record(record),.m_record_copies(local_weight_records),.m_last(decoded_last),.busy(),.done(),.fault(decoder_fault),
        .input_beats(),.output_records());
    // Capture the next-mask payload while its slot is unowned. Publishing
    // the slot still uses the original handshake. A valid slot is held until
    // consumed; no mask can arrive on its consumption edge because READY
    // requires !next_mask_valid. This removes the request/last/fault cone
    // from the 24 payload register enables without changing any token edge.
    always_ff @(posedge clk) if(!next_mask_valid) next_mask<=merged_support;
`ifdef V5_SIM_ASSERTS
    logic [23:0] reference_next_mask;
    always_ff @(posedge clk)begin
        if(!rst_n||clear||start_fire)reference_next_mask<=0;
        else if(mask_fire&&mask_block_last&&mask_valid&&!(request_fire&&request_last))
            reference_next_mask<=merged_support;
        if(rst_n&&!clear&&next_mask_valid && next_mask!==reference_next_mask)
            $fatal(1,"NEXT_MASK_OWNED_PAYLOAD_MISMATCH");
    end
`endif
    // ---------------- weight queue ----------------
    assign stage_full=plan_age[3]&&!plan_fit;
    wire [5:0] plan_groups=((STATIC_SHARED_ARRAY!=0)&&stage_begin_depthwise)?6'd3:stage_begin_group_count[5:0];
    always_ff @(posedge clk)begin
        // place the next tile: size, aligned base, room; four clocks while the loader waits
        plan_age<=(rst_n&&!clear&&stage_begin_valid&&!begin_fire&&!stage_active&&!stage_done)?{plan_age[2:0],1'b1}:4'd0;
        plan_size<=plan_groups<=4?7'd4:plan_groups<=8?7'd8:plan_groups<=16?7'd16:plan_groups<=32?7'd32:7'd64;
        plan_base<=(row_end+9'(plan_size)-9'd1)&~(9'(plan_size)-9'd1);
        plan_cost<=8'(9'(plan_base-row_end))+8'(plan_size);
        plan_fit<=(rows_used+10'(plan_cost)<=10'd512)&&(queue_n<(QL+1)'(31))&&plan_age[2];
        if(begin_fire)queue_meta[queue_wr]<={plan_base,plan_cost,plan_groups,stage_begin_output_count,(STATIC_SHARED_ARRAY!=0)&&stage_begin_depthwise,stage_begin_tile_tag};
        if(bias_fire)case(bias_pair)
            0:queue_bias0[queue_wr]<=stage_bias_data;1:queue_bias1[queue_wr]<=stage_bias_data;2:queue_bias2[queue_wr]<=stage_bias_data;
            3:queue_bias3[queue_wr]<=stage_bias_data;4:queue_bias4[queue_wr]<=stage_bias_data;default:queue_bias5[queue_wr]<=stage_bias_data;
        endcase
        {head_base,head_cost,head_groups,head_outputs,head_dw,head_tag}<=queue_meta[queue_rd];
        stage_bias<={queue_bias5[queue_rd],queue_bias4[queue_rd],queue_bias3[queue_rd],queue_bias2[queue_rd],queue_bias1[queue_rd],queue_bias0[queue_rd]};
        popped_q<=activate_fire;
        if(!rst_n||clear||stage_discard)begin
            queue_wr<=0;queue_rd<=0;queue_n<=0;staged_ready<=0;
            rows_used<=0;row_end<=0;
        end else begin
            staged_ready<=(queue_n!=0)&&!activate_fire&&!popped_q;
            if(stage_done)queue_wr<=queue_wr+1'b1;
            if(activate_fire)queue_rd<=queue_rd+1'b1;
            queue_n<=queue_n+(QL+1)'(stage_done)-(QL+1)'(activate_fire);
            rows_used<=rows_used+(begin_fire?10'(plan_cost):10'd0)-(activate_fire?10'(active_cost):10'd0);
            if(begin_fire)row_end<=plan_base+9'(plan_size);
        end
    end
    // A response is consumed into math only with response_pipe_valid.
    // Its payload may be captured on any offered beat, including a stall.
    // The token still uses response_fire and is flushed on reset or clear.
    always_ff @(posedge clk) if (activation_rsp_valid)
        response_pipe_spikes<=activation_rsp_parallel_spike;
    always_ff @(posedge clk)begin
        stage_done<=0;copy_done<=0;done<=0;
        if(!rst_n||clear)begin
            active_base<=0;active_cost<=0;active_valid<=0;stage_base<=0;stage_cost<=0;local_fault<=0;
            stage_active<=0;weights_done<=0;biases_done<=0;
            write_group<=0;write_pe<=0;bias_pair<=0;stage_records<=0;
            busy<=0;requests_done<=0;outstanding<=0;reservations<=0;output_lane<=0;math_valid<=0;response_pipe_valid<=0;response_pipe_nonzero_q<=0;
            stage_groups<=0;active_groups<=0;stage_ddr_groups<=0;
            stage_dw_q<=0;active_dw_q<=0;
            stage_dw_base_q<=0;stage_dw_blk0_q<=0;
            use_mask<=0;mask_valid<=0;mask_first<=1;next_mask_valid<=0;masks_received<=0;
            active_group_mask<=0;remaining_mask<=0;merge_mask<=0;
            mask_receive_position<=0;issue_write<=0;issue_read<=0;
        end else begin
            response_pipe_valid<=response_fire;
            response_pipe_nonzero_q<=response_fire && (active_dw_q || rsp_spikes_nonzero);
            math_valid<=response_pipe_valid;
            if(begin_fire)begin
                automatic logic dw_mode_c = (STATIC_SHARED_ARRAY != 0) && stage_begin_depthwise;
                automatic logic [OUTPUT_W-1:0] dw_end_c = stage_begin_output_base + OUTPUT_W'(stage_begin_output_count) - OUTPUT_W'(1);
                automatic logic dw_two_c = (dw_end_c[9:5] != stage_begin_output_base[9:5]);
                automatic logic [5:0] eff_g_c = dw_mode_c ? 6'd3 : stage_begin_group_count[5:0];
                stage_active<=1;stage_base<=plan_base;stage_cost<=plan_cost;
                stage_dw_q<=dw_mode_c;
                stage_dw_base_q<=stage_begin_output_base;
                stage_dw_blk0_q<=stage_begin_output_base[9:5];
                stage_ddr_groups<=stage_begin_group_count[5:0];
                stage_groups<=eff_g_c;
                stage_outputs<=stage_begin_output_count;stage_tag<=stage_begin_tile_tag;
                weights_done<=0;biases_done<=0;write_group<=0;write_pe<=0;bias_pair<=0;stage_records<=0;
                if(stage_begin_group_count==0||
                   stage_begin_group_count>GROUP_W'((STATIC_SHARED_ARRAY!=0)?36:24)||
                   !(stage_begin_output_count==8||stage_begin_output_count==16||stage_begin_output_count==24))local_fault<=1;
            end
            if(pe_write_fire)begin
                if(write_group==stage_groups-6'd1)begin write_group<=0;write_pe<=write_pe+1'b1;end
                else write_group<=write_group+6'd1;
            end
            if(decoded_fire)begin
                stage_records<=stage_records+1'b1;
                if(decoded_last!=(stage_records==11'(stage_ddr_groups)*11'(stage_outputs)-11'd1))local_fault<=1;
                if(decoded_last)weights_done<=1;
            end
            if(bias_fire)begin
                bias_pair<=bias_pair+1'b1;
                if(stage_bias_last!=(bias_pair==(stage_outputs>>2)-1'b1))local_fault<=1;
                if(stage_bias_last)biases_done<=1;
            end
            if(stage_active&&weights_done&&biases_done)begin stage_active<=0;stage_done<=1;end
            if(stage_discard)begin stage_active<=0;stage_done<=0;weights_done<=0;biases_done<=0;active_valid<=0;active_cost<=0;end
            if(activate_fire)begin
                active_base<=head_base;active_cost<=head_cost;active_groups<=head_groups;active_tag<=head_tag;
                active_dw_q<=head_dw;
                for(integer p=0;p<24;p++)active_mask[p]<=p<head_outputs;
                for(integer g=0;g<24;g++)active_group_mask[g]<=g<head_groups;
                active_valid<=1;copy_done<=1;
            end
            if(start_fire)begin
                busy<=1;positions<=cfg_position_count;positions_m1<=cfg_position_count-1'b1;output_base<=cfg_output_base;
                request_position<=0;request_group<=0;requests_done<=0;outstanding<=0;reservations<=0;output_lane<=0;
                use_mask<=cfg_use_group_mask;mask_valid<=0;mask_first<=1;next_mask_valid<=0;masks_received<=0;
                remaining_mask<=0;merge_mask<=0;mask_receive_position<=0;issue_write<=0;issue_read<=0;
                if(cfg_position_count==0||(SPATIAL_LANES==3 ? cfg_position_count>196 : ((cfg_position_count%SPATIAL_LANES)!=0 && !(SPATIAL_LANES==2 && cfg_position_count==1)))||
                   (cfg_group_count!=(active_dw_q ? GROUP_W'(1) : GROUP_W'(active_groups)))||cfg_tile_tag!=active_tag)local_fault<=1;
            end
            if(request_fire)begin
                issue_meta[issue_write]<={request_position,6'(activation_req_group),request_first,request_last};
                issue_write<=issue_write+1'b1;
                if(use_mask)begin
                    remaining_mask<=after_group;mask_first<=0;
                    if(request_last)begin
                        remaining_mask<=next_mask;mask_valid<=next_mask_valid;
                        mask_first<=1;next_mask_valid<=0;
                    end
                end
                if(request_last)begin
                    request_group<=0;
                    if(clipped_tail ? (9'(request_position)+SPATIAL_LANES)>=9'(positions) :
                        request_position+POS_W'(SPATIAL_LANES)==positions)requests_done<=1;
                    else request_position<=request_position+POS_W'(SPATIAL_LANES);
                end else request_group<=request_group+1'b1;
            end
            if(mask_fire)begin
                if(group_mask_position!=mask_receive_position)local_fault<=1;
                if(mask_receive_position==positions_m1)masks_received<=1;
                else mask_receive_position<=mask_receive_position+1'b1;
                if(mask_block_last)begin
                    merge_mask<=0;
                    if(!mask_valid || (request_fire&&request_last))begin
                        remaining_mask<=merged_support;mask_valid<=1;mask_first<=1;
                    end else begin next_mask_valid<=1;end
                end else merge_mask<=merge_mask | (group_mask_bits & active_group_mask);
            end
            case({request_fire,response_fire})
                2'b10:outstanding<=outstanding+1'b1;2'b01:outstanding<=outstanding-1'b1;default:;
            endcase
            case({request_fire&&request_last,retire_quad})
                2'b10:reservations<=reservations+1'b1;2'b01:reservations<=reservations-1'b1;default:;
            endcase
            if(response_fire)begin
                issue_read<=issue_read+1'b1;
                response_pipe_first<=response_meta[1];
                response_pipe_last<=response_meta[0];
                if(activation_rsp_position!=response_meta[META_W-1:8] ||
                   activation_rsp_group!=GROUP_W'(response_meta[7:2]))local_fault<=1;
                response_pipe_position<=activation_rsp_position;
            end
            if(response_pipe_valid)begin
                math_first<=response_pipe_first;math_last<=response_pipe_last;
                math_position<=response_pipe_position;math_spikes<=response_pipe_spikes;
            end
            if(result_fire)begin
                output_lane<=retire_quad?2'd0:output_lane+1'b1;
                if(result_position==positions_m1)begin busy<=0;done<=1;end
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    initial if(SPATIAL_LANES<1 || SPATIAL_LANES>4)$fatal(1,"ZCU_SPATIAL_LANES_UNSUPPORTED");
    always_ff @(posedge clk)if(rst_n&&!clear)begin
        if(pe_write_fire&&active_valid&&9'((stage_base|9'(write_group))-active_base)<9'(active_groups))$fatal(1,"ZCU_PARALLEL_LIVE_WEIGHT_OVERWRITE");
        if(rows_used>512||queue_n>31)$fatal(1,"ZCU_WEIGHT_QUEUE_BOUNDS");
        if(reservations>12||outstanding>16)$fatal(1,"ZCU_PARALLEL_CREDIT_OVERFLOW");
        if(activate_fire&&((|math_out_valid)||outstanding!=0))$fatal(1,"ZCU_PARALLEL_SWITCH_BEFORE_DRAIN");
        if(response_fire&&(activation_rsp_position%SPATIAL_LANES)!=0)$fatal(1,"ZCU_PARALLEL_RESPONSE_GEOMETRY");
    end
`endif
endmodule

// Two-bank working row replicated per spatial array. The E0/E1 address
// registers and E2 read reproduce the old global-read/E2 operand wall exactly.
// Refills commit one edge after acceptance, before staged_ready/activate can
// publish that bank. Clear cancels a pending write; payload is unreset.
module v8_zcu102_local_weight_row(
    input logic clk,rst_n,clear,write_valid,
    input logic read_en_0,read_en_1,
    input logic [8:0] write_address,read_address,
    input logic [319:0] write_data,
    output logic [319:0] read_data
);
    // All 512 rows of the same RAMB36 stripe are used without extra BRAM blocks.
    // The 64x320 resident row maps from 368 RAMD64E LUTRAMs to a
    // shallow RAMB36x4 + RAMB18 SDP stripe.  The BRAM read latch replaces
    // read_address1_q and DOB_REG replaces the old fabric read_data register,
    // so the response-to-weight latency is unchanged.  The latch is enabled
    // by read_en_1 exactly when read_address1_q used to load; writes never hit
    // the active bank (ZCU_LOCAL_WEIGHT_PENDING_LIVE_OVERWRITE).
    (* ram_style="block" *) logic [319:0] weight_mem[0:511];
    (* keep="true",equivalent_register_removal="no",max_fanout=32,shreg_extract="no" *)
    logic [8:0] read_address0_q = '0, write_address_q = '0;
    (* keep="true",equivalent_register_removal="no",max_fanout=32 *) logic write_valid_q = 1'b0;
    logic [319:0] ram_q;
    always_ff @(posedge clk)begin
        if(read_en_0)read_address0_q<=read_address;
        write_address_q<=write_address;
        if(!rst_n||clear)write_valid_q<=0;
        else write_valid_q<=write_valid;
        if(rst_n&&!clear&&write_valid_q)weight_mem[write_address_q]<=write_data;
        if(read_en_1)ram_q<=weight_mem[read_address0_q];
        read_data<=ram_q;
    end
endmodule
