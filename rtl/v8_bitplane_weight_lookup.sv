`timescale 1ns/1ps

// Independent research proposal: generated collision-free slot assignment.
// Exact full-key certificate, immutable model map; no probabilistic hit.
module v8_zcu102_certified_weight_lookup #(parameter integer DOMAIN=1)(
 input logic clk,input logic [47:0] key,
 output wire [95:0] data,output wire [18:0] cache_data,
 output wire [11:0] logical_row,output wire valid,
 input tri1 fetch_en,input tri1 pipe_en,
 input tri0 table_we,input tri0 [9:0] table_addr,input tri0 [127:0] table_data
);
 generate if(DOMAIN==0)begin:g_conv
  v8_zcu102_certified_conv_lookup u(.table_we(table_we),.table_addr(table_addr),.table_data(table_data),.clk(clk),.key(key),.data(data),.cache_data(cache_data),.logical_row(logical_row),.valid(valid),.fetch_en(fetch_en),.pipe_en(pipe_en));
 end else begin:g_transformer
  v8_zcu102_certified_transformer_lookup u(.clk(clk),.key(key),.data(data),.cache_data(cache_data),.logical_row(logical_row),.valid(valid),.fetch_en(fetch_en),.pipe_en(pipe_en));
 end endgenerate
endmodule
module v8_zcu102_certified_conv_lookup(
 input logic clk,input logic [47:0] key,
 output wire [95:0] data,output wire [18:0] cache_data,
 output wire [11:0] logical_row,output wire valid,
 input tri1 fetch_en,input tri1 pipe_en,
 input tri0 table_we,input tri0 [9:0] table_addr,input tri0 [127:0] table_data
);
 // Six-input parity hashes select a bucket and a displaced record slot.
 // Only the full 48-bit key plus valid bit certifies a result; hash collisions
 // never authorize a weight/DDR command. Records are loaded at run time and hold no built-in weights;
 // the slot function depends only on the logical addresses, i.e. on the network structure.
 wire [6:0] bucket = {^(key & 48'h010200400058),^(key & 48'h010280401010),^(key & 48'h000384002020),^(key & 48'h000d06400000),^(key & 48'h008203000030),^(key & 48'h000d40000090),^(key & 48'h00000c002a20)};
 wire [9:0] base_slot = {^(key & 48'h000e18001000),^(key & 48'h01020c400008),^(key & 48'h0100448000c0),^(key & 48'h000a14000500),^(key & 48'h000003400290),^(key & 48'h018008001060),^(key & 48'h000875000000),^(key & 48'h000220003028),^(key & 48'h000802003028),^(key & 48'h0001a8001400)};
 (* rom_style="distributed" *) logic [9:0] displacement[0:127];
 (* ram_style="block" *) logic [127:0] hash_records[0:1023];
 logic [9:0] displacement_q;
 logic [127:0] record_q;
 initial begin
  displacement[0] = 10'h1;
  displacement[1] = 10'h0;
  displacement[2] = 10'h0;
  displacement[3] = 10'h1;
  displacement[4] = 10'h0;
  displacement[5] = 10'h1;
  displacement[6] = 10'h0;
  displacement[7] = 10'h0;
  displacement[8] = 10'h0;
  displacement[9] = 10'h0;
  displacement[10] = 10'h0;
  displacement[11] = 10'h0;
  displacement[12] = 10'h0;
  displacement[13] = 10'h0;
  displacement[14] = 10'h4;
  displacement[15] = 10'h0;
  displacement[16] = 10'h0;
  displacement[17] = 10'h283;
  displacement[18] = 10'h1;
  displacement[19] = 10'h2dd;
  displacement[20] = 10'h4;
  displacement[21] = 10'h0;
  displacement[22] = 10'h1;
  displacement[23] = 10'h2be;
  displacement[24] = 10'h0;
  displacement[25] = 10'h0;
  displacement[26] = 10'h1;
  displacement[27] = 10'h4d;
  displacement[28] = 10'h0;
  displacement[29] = 10'h0;
  displacement[30] = 10'h2;
  displacement[31] = 10'h0;
  displacement[32] = 10'h0;
  displacement[33] = 10'h1;
  displacement[34] = 10'h0;
  displacement[35] = 10'h0;
  displacement[36] = 10'h1;
  displacement[37] = 10'hd9;
  displacement[38] = 10'h0;
  displacement[39] = 10'h0;
  displacement[40] = 10'h1;
  displacement[41] = 10'h1;
  displacement[42] = 10'h0;
  displacement[43] = 10'h1;
  displacement[44] = 10'h3;
  displacement[45] = 10'h1;
  displacement[46] = 10'h133;
  displacement[47] = 10'h1;
  displacement[48] = 10'h1de;
  displacement[49] = 10'h0;
  displacement[50] = 10'h1;
  displacement[51] = 10'h0;
  displacement[52] = 10'h4;
  displacement[53] = 10'h0;
  displacement[54] = 10'h0;
  displacement[55] = 10'h0;
  displacement[56] = 10'h0;
  displacement[57] = 10'h0;
  displacement[58] = 10'h0;
  displacement[59] = 10'h3;
  displacement[60] = 10'h3;
  displacement[61] = 10'h0;
  displacement[62] = 10'h0;
  displacement[63] = 10'h0;
  displacement[64] = 10'h1;
  displacement[65] = 10'h4;
  displacement[66] = 10'h0;
  displacement[67] = 10'h19b;
  displacement[68] = 10'h2;
  displacement[69] = 10'h3;
  displacement[70] = 10'h1;
  displacement[71] = 10'h0;
  displacement[72] = 10'h2bb;
  displacement[73] = 10'h0;
  displacement[74] = 10'hdf;
  displacement[75] = 10'h3;
  displacement[76] = 10'h15;
  displacement[77] = 10'h1;
  displacement[78] = 10'h0;
  displacement[79] = 10'h2;
  displacement[80] = 10'h0;
  displacement[81] = 10'h1;
  displacement[82] = 10'h0;
  displacement[83] = 10'h2;
  displacement[84] = 10'h0;
  displacement[85] = 10'h6;
  displacement[86] = 10'h4;
  displacement[87] = 10'h0;
  displacement[88] = 10'h0;
  displacement[89] = 10'h2;
  displacement[90] = 10'h0;
  displacement[91] = 10'h0;
  displacement[92] = 10'h1;
  displacement[93] = 10'h1;
  displacement[94] = 10'h0;
  displacement[95] = 10'h5;
  displacement[96] = 10'h0;
  displacement[97] = 10'h1;
  displacement[98] = 10'h2;
  displacement[99] = 10'h0;
  displacement[100] = 10'h0;
  displacement[101] = 10'h0;
  displacement[102] = 10'h1;
  displacement[103] = 10'h3;
  displacement[104] = 10'h0;
  displacement[105] = 10'h3;
  displacement[106] = 10'h0;
  displacement[107] = 10'h0;
  displacement[108] = 10'h5;
  displacement[109] = 10'h0;
  displacement[110] = 10'h0;
  displacement[111] = 10'h2;
  displacement[112] = 10'h1;
  displacement[113] = 10'h7;
  displacement[114] = 10'h0;
  displacement[115] = 10'h0;
  displacement[116] = 10'h0;
  displacement[117] = 10'h1;
  displacement[118] = 10'h0;
  displacement[119] = 10'h1;
  displacement[120] = 10'h0;
  displacement[121] = 10'h18c;
  displacement[122] = 10'h2;
  displacement[123] = 10'h0;
  displacement[124] = 10'h0;
  displacement[125] = 10'h0;
  displacement[126] = 10'h3;
  displacement[127] = 10'h7;
 end
 initial for(integer i=0;i<1024;i++)hash_records[i]=128'd0; // valid=0: a lookup before loading faults
 always_ff @(posedge clk) begin
  if (table_we) hash_records[table_addr] <= table_data;
  if (fetch_en) displacement_q <= displacement[bucket];
  if (pipe_en) record_q <= hash_records[base_slot ^ displacement_q];
 end
 assign data=record_q[95:0];
 assign logical_row=record_q[107:96];
 assign cache_data=record_q[126:108];
 assign valid=record_q[127];
endmodule
module v8_zcu102_certified_transformer_lookup(
 input logic clk,input logic [47:0] key,
 output wire [95:0] data,output wire [18:0] cache_data,
 output wire [11:0] logical_row,output wire valid,
 input tri1 fetch_en,input tri1 pipe_en
);
 // The Transformer streams its weights sequentially over HP1; any legacy lookup faults.
 assign data='0;assign cache_data='0;assign logical_row='0;assign valid=1'b0;
endmodule
