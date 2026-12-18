`timescale 1ns/1ps
// Legacy FFN binary-search cache map stub; production uses certified hash lookup.
module v8_zcu102_weight_cache_map(input logic clk,input logic [11:0] row,output logic [18:0] data);
    always_ff @(posedge clk) data <= {7'd0, row} & 19'd0;
endmodule
