`timescale 1ns/1ps
// Register test of the runtime weight-loading interface against the AXI-Lite top.
module tb_axil;
    glbl #(.ROC_WIDTH(100), .GRES_START(10), .GRES_WIDTH(10)) glbl();
    logic clk = 0, rst_n = 0; always #1.667 clk = ~clk;
    logic [11:0] awaddr = 0, araddr = 0; logic awvalid = 0, wvalid = 0, arvalid = 0, awready, wready, bvalid, arready, rvalid; logic [31:0] wdata = 0, rdata; logic [1:0] bresp, rresp;
    v5_p24_production_axi_lite_top dut (.clk, .rst_n, .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready), .s_axi_wdata(wdata), .s_axi_wstrb(4'hf), .s_axi_wvalid(wvalid),
        .s_axi_wready(wready), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1), .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready), .s_axi_rdata(rdata), .s_axi_rresp(rresp),
        .s_axi_rvalid(rvalid), .s_axi_rready(1'b1), .m_axi_tf_arready(1'b0), .m_axi_tf_rdata('0), .m_axi_tf_rresp('0), .m_axi_tf_rvalid(1'b0), .m_axi_tf_rlast(1'b0),
        .m_axi_arready(1'b0), .m_axi_rdata('0), .m_axi_rresp('0), .m_axi_rvalid(1'b0), .m_axi_rlast(1'b0), .m_axi_awready(1'b0), .m_axi_wready(1'b0), .m_axi_bresp('0), .m_axi_bvalid(1'b0));
    task wr(input [11:0] a, input [31:0] d); @(negedge clk); awaddr = a; wdata = d; awvalid = 1; wvalid = 1;
        fork begin do @(posedge clk); while (!awready); #0.1 awvalid = 0; end begin do @(posedge clk); while (!wready); #0.1 wvalid = 0; end join
        while (!bvalid) @(posedge clk); if (bresp != 0) begin $display("WRITE %h refused", a); bad++; end @(posedge clk); endtask
    task rd(input [11:0] a, output [31:0] d); @(negedge clk); araddr = a; arvalid = 1; do @(posedge clk); while (!arready); #0.1 arvalid = 0; while (!rvalid) @(posedge clk); d = rdata; @(posedge clk); endtask
    integer bad = 0, seen = 0; logic [159:0] recs [0:127]; logic [31:0] v; logic [159:0] r; integer fd, n;
    string asset_root = "weights";
    always @(posedge clk) if (dut.u_pipeline.weight_table_we) begin
        r = recs[seen]; for (integer b = 0; b < 16; b++) if (dut.u_pipeline.weight_table_data[b*8+:8] != r[127-b*8-:8]) bad++;
        if (dut.u_pipeline.weight_table_addr != {r[145:144], r[159:152]}) bad++; seen++; end
    initial begin
        void'($value$plusargs("V5_ASSET_ROOT=%s", asset_root));
        fd = $fopen({asset_root, "/conv_table.bin"}, "rb"); if (fd == 0) $fatal(1, "conv_table.bin missing");
        n = $fread(recs, fd); $fclose(fd);
        repeat (200) @(posedge clk); rst_n = 1; repeat (5000) @(posedge clk);
        rd(12'h260, v); if (v != 32'h57545231) bad++; rd(12'h264, v); if (v != 0) bad++;
        for (integer i = 0; i < 128; i++) begin r = recs[i];
            for (integer w = 0; w < 4; w++) wr(12'h268 + 12'(4*w), {r[127-(4*w+3)*8-:8], r[127-(4*w+2)*8-:8], r[127-(4*w+1)*8-:8], r[127-4*w*8-:8]});
            wr(12'h278, {r[135:128], r[143:136], r[151:144], r[159:152]}); end
        wr(12'h264, 265383); repeat (10) @(posedge clk);
        rd(12'h27c, v); if (v != 128) bad++; rd(12'h264, v); if (v != 265383 || dut.u_pipeline.tf_stream_words != 265383) bad++;
        $display("AXIL_WEIGHT_REGISTERS bytes=%0d records=%0d errors=%0d %s", n, seen, bad, (bad == 0 && seen == 128) ? "PASS" : "FAIL"); $finish;
    end
endmodule
