`timescale 1ns/1ps
module simulation_top;
 glbl #(.ROC_WIDTH(100),.GRES_START(10),.GRES_WIDTH(10)) glbl();
 tb_zcu102_fullchain tb();
 initial begin #1;
 if(tb.dut.winograd_layer_enable!==6'd31 || tb.dut.u_fullchain.winograd_layer_enable!==6'd31 || tb.dut.u_fullchain.u_transformer_core.winograd_layer_enable!==1'b0) $fatal(1,"BACKEND_PROFILE_WINOGRAD_MISMATCH");
 $display("BACKEND_PROFILE_PASS winograd_layer_enable=31 transformer_winograd=0");
 end
endmodule
