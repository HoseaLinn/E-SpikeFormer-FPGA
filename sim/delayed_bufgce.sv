`timescale 1ns/1ps
// Model the pulse sequence guaranteed by setup=2 with the default
// corresponding hold check. The negedge FF launched at fall(n) must
// miss rise(n+1) and control rise(n+2). No analog skew is modeled.
module BUFGCE #(parameter CE_TYPE="SYNC", SIM_DEVICE="ULTRASCALE_PLUS")
    (input wire I, CE, output wire O);
    logic enabled = 1;
    always_ff @(negedge I) enabled <= CE;
    assign O = enabled && I;
endmodule
