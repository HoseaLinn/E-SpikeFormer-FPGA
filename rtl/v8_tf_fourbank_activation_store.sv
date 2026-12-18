`timescale 1ns/1ps
// 2026-09-23: four 72-bit banks, two epochs, no replicated payload.
// bank = tile[1:0] XOR {position[0],position[1]}. Paired even/odd
// positions and their two adjacent channel records occupy four distinct banks.
// The original store owns publication, canonical writes and support metadata;
// its unused payload memories are removed by synthesis (all reads tied off).
module v8_tf_fourbank_activation_store #(
 parameter integer POSITIONS=196,MAX_CHANNELS=768,TILE_CHANNELS=24,
 parameter integer EVENT_SUPPORT_POSITIONS=196,MAX_SUPPORT_GROUPS=72,
 parameter integer ENABLE_EXACT_EVENT_SUPPORT=1,ENABLE_BRAM_EVENT_SUPPORT=1,
 parameter integer ENABLE_SPATIAL_BANK_XOR=1,
 parameter integer POS_W=$clog2(POSITIONS),TILE_W=$clog2((MAX_CHANNELS+23)/24),
 parameter integer ADDR_W=$clog2(POSITIONS*((MAX_CHANNELS+23)/24))
)(
 input logic clk,rst_n,
 input logic wr_valid,output wire wr_ready,input logic[POS_W-1:0] wr_position,
 input logic[TILE_W-1:0] wr_tile,input logic[4:0] wr_valid_lanes,input logic[71:0] wr_data,
 input logic swap_valid,output wire swap_ready,swap_done,active_valid,active_epoch,write_epoch,
 input logic resident_select_valid,output wire resident_select_ready,input logic resident_select_epoch,
 input logic resident_release_valid,output wire resident_release_ready,output wire resident_select_active,resident_selected_epoch,
 output wire[1:0] resident_epoch_valid,
 input logic[POS_W-1:0] support_query_position,output wire[MAX_SUPPORT_GROUPS-1:0] support_query_mask,output wire support_query_valid,
 input logic paired_mode,
 input logic rd0_req_valid,output wire rd0_req_ready,input logic[ADDR_W-1:0] rd0_req_addr,
 output wire rd0_rsp_valid,input logic rd0_rsp_ready,output wire[ADDR_W-1:0] rd0_rsp_addr,output wire[71:0] rd0_rsp_data,
 input logic rd1_req_valid,output wire rd1_req_ready,input logic[ADDR_W-1:0] rd1_req_addr,
 output wire rd1_rsp_valid,input logic rd1_rsp_ready,output wire[ADDR_W-1:0] rd1_rsp_addr,output wire[71:0] rd1_rsp_data,
 input logic rd2_req_valid,output wire rd2_req_ready,input logic[ADDR_W-1:0] rd2_req_addr,
 output wire rd2_rsp_valid,input logic rd2_rsp_ready,output wire[ADDR_W-1:0] rd2_rsp_addr,output wire[71:0] rd2_rsp_data,
 input logic rd3_req_valid,output wire rd3_req_ready,input logic[ADDR_W-1:0] rd3_req_addr,
 output wire rd3_rsp_valid,input logic rd3_rsp_ready,output wire[ADDR_W-1:0] rd3_rsp_addr,output wire[71:0] rd3_rsp_data
);
 localparam integer RECORDS=POSITIONS*((MAX_CHANNELS+23)/24),SEGMENTS=(RECORDS+2047)/2048;
 localparam integer TAIL_ROWS=((RECORDS+3)/4)%512;
 localparam integer SW=(SEGMENTS<=1)?1:$clog2(SEGMENTS);
 wire[3:0] rqv={rd3_req_valid,rd2_req_valid,rd1_req_valid,rd0_req_valid};
 wire[3:0] rspr={rd3_rsp_ready,rd2_rsp_ready,rd1_rsp_ready,rd0_rsp_ready};
 wire[ADDR_W-1:0] addr[0:3]='{rd0_req_addr,rd1_req_addr,rd2_req_addr,rd3_req_addr};
 logic[3:0] accept,iv,ov;logic[ADDR_W-1:0] ia[0:3],oa[0:3];
 logic[1:0] ib[0:3];logic[SW-1:0] iseg[0:3];logic[3:0] ie;
 logic[71:0] od[0:3];wire[3:0] space=~iv | ~ov | rspr;
 logic[3:0] locked,used;logic[3:0] bank_en;logic[ADDR_W-3:0] bank_row[0:3];
 wire[71:0] data[0:1][0:3][0:SEGMENTS-1];
 // Select epoch/segment once per physical bank. Every reader of a bank
 // sees the same registered RAM output; a blocked capture locks that bank.
 // This shares four 8:1 word muxes instead of four independent 32:1 muxes.
 logic [3:0] bank_epoch_q;
 logic [SW-1:0] bank_segment_q[0:3];
 wire [71:0] bank_data[0:3];
 for(genvar b=0;b<4;b++)begin:bank_read_select
  assign bank_data[b]=data[bank_epoch_q[b]][b][bank_segment_q[b]];
  always_ff @(posedge clk)if(bank_en[b])begin
   bank_epoch_q[b]<=active_epoch;bank_segment_q[b]<=SW'(bank_row[b]>>9);
  end
 end
 wire read_idle=(iv==0)&&(ov==0);
 wire ctrl_swap_ready;wire swap_req=swap_valid&&read_idle;
 assign swap_ready=ctrl_swap_ready&&read_idle;
 function automatic[1:0] bank(input logic[ADDR_W-1:0] a);
  bank=a[1:0]^{a[5],a[6]};
 endfunction
 wire[1:0] pair_bank0=bank(addr[0]),pair_bank1=bank(addr[1]);
 // Only this instance's metadata and transaction state have live consumers.
 v5_p24_tiled_activation_store #(.POSITIONS(POSITIONS),.MAX_CHANNELS(MAX_CHANNELS),
  .TILE_CHANNELS(TILE_CHANNELS),.EVENT_SUPPORT_POSITIONS(EVENT_SUPPORT_POSITIONS),
  .MAX_SUPPORT_GROUPS(MAX_SUPPORT_GROUPS),.ENABLE_EXACT_EVENT_SUPPORT(ENABLE_EXACT_EVENT_SUPPORT),
  .ENABLE_BRAM_EVENT_SUPPORT(ENABLE_BRAM_EVENT_SUPPORT)) u_control(
  .clk(clk),.rst_n(rst_n),.wr_valid(wr_valid),.wr_ready(wr_ready),.wr_position(wr_position),.wr_tile(wr_tile),
  .wr_valid_lanes(wr_valid_lanes),.wr_data(wr_data),.swap_valid(swap_req),.swap_ready(ctrl_swap_ready),
  .swap_done(swap_done),.active_valid(active_valid),.active_epoch(active_epoch),.write_epoch(write_epoch),
  .resident_select_valid(resident_select_valid),.resident_select_ready(resident_select_ready),.resident_select_epoch(resident_select_epoch),
  .resident_release_valid(resident_release_valid),.resident_release_ready(resident_release_ready),
  .resident_select_active(resident_select_active),.resident_selected_epoch(resident_selected_epoch),.resident_epoch_valid(resident_epoch_valid),
  .support_query_position(support_query_position),.support_query_mask(support_query_mask),.support_query_valid(support_query_valid),
  .rd0_req_valid(1'b0),.rd0_req_addr({ADDR_W{1'b0}}),.rd0_rsp_ready(1'b1),
  .rd1_req_valid(1'b0),.rd1_req_addr({ADDR_W{1'b0}}),.rd1_rsp_ready(1'b1));
 logic wv0,wv1,we0,we1;logic[ADDR_W-1:0] wa0,wa1;logic[71:0] wd0,wd1;
 always_ff @(posedge clk)begin
  if(!rst_n)begin wv0<=0;wv1<=0;end
  else begin
   wv0<=wr_valid&&wr_ready;wv1<=wv0;
   if(wr_valid&&wr_ready)begin
    wa0<=ADDR_W'((wr_position<<5)+wr_tile);we0<=write_epoch;
    for(integer l=0;l<24;l++)wd0[l*3+:3]<=(l<wr_valid_lanes)?wr_data[l*3+:3]:3'd0;
   end
   if(wv0)begin wa1<=wa0;we1<=we0;wd1<=wd0;end
  end
 end
 always_comb begin
  locked=0;used=0;accept=0;bank_en=0;
  for(integer b=0;b<4;b++)bank_row[b]=0;
  for(integer p=0;p<4;p++)if(iv[p]&&ov[p]&&!rspr[p])locked[ib[p]]=1;
  if(rst_n&&active_valid&&!swap_valid)begin
   if(paired_mode)begin
    // The private dual-position interface supplies even/odd addresses:
    // port2 = port0 | 32 and port3 = port1 | 32, with base bit5 zero.
    // Thus each pair occupies bank b and b^2. Two pairs conflict iff their
    // bank low bits match. Avoid four serial dynamic used[] updates.
    accept[0]=rqv[0]&&rqv[2]&&space[0]&&space[2]&&addr[0]<RECORDS&&addr[2]<RECORDS&&
       (pair_bank0[0]?!(locked[1]||locked[3]):!(locked[0]||locked[2]));
    accept[2]=accept[0];
    accept[1]=rqv[1]&&rqv[3]&&space[1]&&space[3]&&addr[1]<RECORDS&&addr[3]<RECORDS&&
       (pair_bank1[0]?!(locked[1]||locked[3]):!(locked[0]||locked[2]))&&
       !(accept[0]&&(pair_bank0[0]==pair_bank1[0]));
    accept[3]=accept[1];
   end else begin
    for(integer p=0;p<4;p++)if(rqv[p]&&space[p]&&addr[p]<RECORDS&&!locked[bank(addr[p])]&&!used[bank(addr[p])])begin
     accept[p]=1;used[bank(addr[p])]=1;
    end
   end
  end
  for(integer p=0;p<4;p++)if(accept[p])begin bank_en[bank(addr[p])]=1;bank_row[bank(addr[p])]=addr[p]>>2;end
 end
 assign {rd3_req_ready,rd2_req_ready,rd1_req_ready,rd0_req_ready}=accept;
 assign {rd3_rsp_valid,rd2_rsp_valid,rd1_rsp_valid,rd0_rsp_valid}=ov;
 assign rd0_rsp_addr=oa[0];assign rd1_rsp_addr=oa[1];assign rd2_rsp_addr=oa[2];assign rd3_rsp_addr=oa[3];
 assign rd0_rsp_data=od[0];assign rd1_rsp_data=od[1];assign rd2_rsp_data=od[2];assign rd3_rsp_data=od[3];
 for(genvar e=0;e<2;e++)begin:epoch
  for(genvar b=0;b<4;b++)begin:physical_bank
   for(genvar s=0;s<SEGMENTS;s++)begin:segment
    wire wr=wv1&&(we1==e)&&(bank(wa1)==b)&&((wa1>>11)==s);
    wire rd=bank_en[b]&&(active_epoch==e)&&((bank_row[b]>>9)==s);
    if((s==SEGMENTS-1)&&(TAIL_ROWS>0)&&(TAIL_ROWS<=64))begin:short_tail
     // 196 positions use 1568 rows/bank: three full segments and only32
     // tail rows. Keep that short tail in LUTRAM, freeing8 whole BRAM36s.
     v8_tf_activation_short_segment #(.DEPTH(TAIL_ROWS)) ram(
      .clk(clk),.en(wr||rd),.we(wr),.addr(wr?9'(wa1>>2):9'(bank_row[b])),
      .wr_data(wd1),.rd_data(data[e][b][s]));
    end else begin:full_segment
     v5_p24_tiled_activation_sp_segment ram(.clk(clk),.en(wr||rd),.we(wr),
      .addr(wr?9'(wa1>>2):9'(bank_row[b])),.wr_data(wd1),.rd_data(data[e][b][s]));
    end
   end
  end
 end
 always_ff @(posedge clk)begin
  if(!rst_n)begin iv<=0;ov<=0;end
  else for(integer p=0;p<4;p++)begin
   if(!ov[p]||rspr[p])begin
    ov[p]<=iv[p];
    if(iv[p])begin od[p]<=bank_data[ib[p]];oa[p]<=ia[p];end
   end
   if(space[p])iv[p]<=accept[p];
   if(accept[p])begin ia[p]<=addr[p];ib[p]<=bank(addr[p]);iseg[p]<=SW'(addr[p]>>11);ie[p]<=active_epoch;end
  end
 end
`ifdef V5_SIM_ASSERTS
 always_ff @(posedge clk)if(rst_n)begin
  if(resident_select_valid||resident_release_valid)$fatal(1,"FOURBANK_SINGLE_CONTEXT_ONLY");
  if(swap_done&&(wv0||wv1))$fatal(1,"FOURBANK_PUBLICATION_BEFORE_WRITES");
  if(wv1&&active_valid&&(we1==active_epoch))$fatal(1,"FOURBANK_ACTIVE_WRITE");
  if(paired_mode&&((accept[0]!=accept[2])||(accept[1]!=accept[3])))$fatal(1,"FOURBANK_PAIR_SPLIT");
  if(paired_mode&&rqv[0]&&rqv[2]&&(addr[0][5]||(addr[2]!=(addr[0]|ADDR_W'(32)))))$fatal(1,"FOURBANK_PAIR0_GEOMETRY");
  if(paired_mode&&rqv[1]&&rqv[3]&&(addr[1][5]||(addr[3]!=(addr[1]|ADDR_W'(32)))))$fatal(1,"FOURBANK_PAIR1_GEOMETRY");
 end
 for(genvar p=0;p<4;p++)begin:hold_check
  assert property(@(posedge clk)disable iff(!rst_n)ov[p]&&!rspr[p]|=>ov[p]&&$stable({oa[p],od[p]}))else $fatal(1,"FOURBANK_STALLED_RESPONSE");
 end
`endif
endmodule

module v8_tf_activation_short_segment #(parameter integer DEPTH=32)(
 input logic clk,en,we,input logic[8:0]addr,input logic[71:0]wr_data,
 output logic[71:0]rd_data
);
 localparam integer AW=(DEPTH<=1)?1:$clog2(DEPTH);
 (* ram_style="distributed" *)logic[71:0]mem[0:DEPTH-1];
 // Identical observable latency and write/read exclusivity to the full
 // 512x72 block-RAM segment. Writes do not modify the read output register.
 always_ff @(posedge clk)if(en)begin
  if(we)mem[addr[AW-1:0]]<=wr_data;
  else rd_data<=mem[addr[AW-1:0]];
 end
`ifdef V5_SIM_ASSERTS
 always_ff @(posedge clk)if(en&&($unsigned(addr)>=DEPTH))$fatal(1,"TF_SHORT_SEGMENT_ADDRESS");
`endif
endmodule
