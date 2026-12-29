`timescale 1ns/1ps
// Transformer weight port (HP1). The weights of one image lie in DDR in execution order, so the port needs no
// addresses from the engine: it reads the stream front to back, wraps, and keeps a BRAM FIFO full. DDR latency
// and the engine's idle phases (attention, layer changes) are hidden behind the FIFO.
//   restart: one pulse per campaign. Outstanding bursts are drained and dropped, then the stream starts again.
module v13_tf_stream_port #(
    parameter logic [31:0] BASE = 32'h2500_0000,   // 4 KiB aligned, so a 256-byte burst never crosses a 4 KiB line
    parameter integer REM_W = 20,
    parameter integer FIFO_LOG2 = 12,
    parameter integer MAX_OUTSTANDING = 8
)(
    input  logic clk, rst_n, restart,
    input  logic [REM_W-1:0] words,                // 128-bit words per image, stable from 'restart' on
    output logic m_valid, input logic m_ready, output logic [127:0] m_data,
    output logic flushing,                         // the engine drops what it still holds of the old stream
    output logic fault,
    output logic [31:0] m_axi_araddr, output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize, output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid, input logic m_axi_arready,
    input  logic [127:0] m_axi_rdata, input logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid, m_axi_rlast, output logic m_axi_rready
);
    localparam integer DEPTH = 1 << FIFO_LOG2;
    logic [REM_W-1:0] words_q; logic [3:0] tail_q; // length of the last burst minus one
    always_ff @(posedge clk) begin words_q <= words; tail_q <= words_q[3:0] - 4'd1; end
    logic run_q, drain_q;
    logic [FIFO_LOG2-1:0] wr_q, rd_q;
    logic [FIFO_LOG2:0] reserved_q, avail_q;       // words requested or stored; words readable
    logic space_q;
    logic [REM_W-1:0] remain_q;
    logic [3:0] bursts_q;
    logic [23:0] line_q;                           // address in 256-byte bursts

    wire last_burst = (remain_q <= REM_W'(16));
    wire ar_fire = m_axi_arvalid && m_axi_arready;
    wire ar_load = run_q && !drain_q && !m_axi_arvalid && space_q && (bursts_q < 4'(MAX_OUTSTANDING));
    assign m_axi_arsize = 3'd4; assign m_axi_arburst = 2'b01;
    assign m_axi_araddr = {line_q, 8'd0};
    assign m_axi_rready = 1'b1;                    // space is reserved before the address leaves

    // Input stage in front of the BRAM write port.
    logic in_valid_q; logic [127:0] in_data_q;
    always_ff @(posedge clk) begin in_data_q <= m_axi_rdata; in_valid_q <= rst_n && m_axi_rvalid && !drain_q; end

    (* ram_style = "block" *) logic [127:0] mem [0:DEPTH-1];
    logic [127:0] ram_q, ram_qq;
    logic rd_v1_q, rd_v2_q;
    logic [2:0] owed_q;                            // read from the BRAM side, not yet taken by the engine
    wire pop = m_valid && m_ready;
    wire rd_en = (avail_q != 0) && (owed_q < 3'd4) && !drain_q;
    always_ff @(posedge clk) begin
        if (in_valid_q) mem[wr_q] <= in_data_q;
        if (rd_en) ram_q <= mem[rd_q];
        ram_qq <= ram_q;
    end
    (* ram_style = "distributed" *) logic [127:0] out_mem [0:3];
    logic [1:0] ow_q, or_q; logic [2:0] on_q;
    assign m_valid = (on_q != 0);
    assign m_data = out_mem[or_q];
    always_ff @(posedge clk) if (rd_v2_q) out_mem[ow_q] <= ram_qq;

    always_ff @(posedge clk) flushing <= !rst_n || drain_q;
    wire flush = drain_q && (bursts_q == 0) && !m_axi_arvalid;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            run_q <= 1'b0; drain_q <= 1'b0; m_axi_arvalid <= 1'b0; bursts_q <= '0; fault <= 1'b0;
            space_q <= 1'b0; line_q <= BASE[31:8]; remain_q <= words_q; m_axi_arlen <= 8'd15;
        end else begin
            if (restart) begin drain_q <= 1'b1; run_q <= 1'b1; end
            else if (flush) drain_q <= 1'b0;
            if (ar_load) begin m_axi_arvalid <= 1'b1; m_axi_arlen <= last_burst ? 8'(tail_q) : 8'd15; end
            if (ar_fire) begin
                m_axi_arvalid <= 1'b0;
                line_q <= last_burst ? BASE[31:8] : line_q + 24'd1;
                remain_q <= last_burst ? words_q : remain_q - REM_W'(16);
            end
            if (flush) begin line_q <= BASE[31:8]; remain_q <= words_q; end
            bursts_q <= bursts_q + 4'(ar_fire) - 4'(m_axi_rvalid && m_axi_rlast);
            // Conservative by one burst: the reservation of an address that fires now is seen one clock later.
            space_q <= (reserved_q <= (FIFO_LOG2+1)'(DEPTH - 48));
            if (restart) fault <= 1'b0;
            else if ((m_axi_rvalid && m_axi_rresp[1] && !drain_q) || (flush && words_q == 0)) fault <= 1'b1;
        end
        if (!rst_n || flush || drain_q) begin
            wr_q <= '0; rd_q <= '0; avail_q <= '0; reserved_q <= '0;
            rd_v1_q <= 1'b0; rd_v2_q <= 1'b0; owed_q <= '0; ow_q <= '0; or_q <= '0; on_q <= '0;
        end else begin
            wr_q <= wr_q + FIFO_LOG2'(in_valid_q); rd_q <= rd_q + FIFO_LOG2'(rd_en);
            avail_q <= avail_q + (FIFO_LOG2+1)'(in_valid_q) - (FIFO_LOG2+1)'(rd_en);
            reserved_q <= reserved_q + (ar_fire ? (FIFO_LOG2+1)'(m_axi_arlen) + 1'b1 : '0) - (FIFO_LOG2+1)'(rd_en);
            rd_v1_q <= rd_en; rd_v2_q <= rd_v1_q;
            owed_q <= owed_q + 3'(rd_en) - 3'(pop);
            ow_q <= ow_q + 2'(rd_v2_q); or_q <= or_q + 2'(pop);
            on_q <= on_q + 3'(rd_v2_q) - 3'(pop);
        end
    end
`ifdef V5_SIM_ASSERTS
    initial if (BASE[11:0] != 0) $fatal(1, "TF_STREAM_PORT_PARAMETERS");
    always_ff @(posedge clk) if (rst_n && !drain_q) begin
        if (reserved_q > DEPTH || avail_q > reserved_q || owed_q > 4 || on_q > 4) $fatal(1, "TF_STREAM_FIFO_BOUNDS");
        if (m_axi_rvalid && bursts_q == 0) $fatal(1, "TF_STREAM_UNREQUESTED_BEAT");
    end
    assert property (@(posedge clk) disable iff (!rst_n) m_axi_arvalid && !m_axi_arready |=> m_axi_arvalid && $stable({m_axi_araddr, m_axi_arlen}))
        else $fatal(1, "TF_STREAM_AR_CHANGED");
`endif
endmodule

// Two-entry stream slice. READY comes from a register only.
module v13_stream_slice #(parameter integer W = 128)(
    input  logic clk, rst_n, clear,
    input  logic s_valid, output logic s_ready, input logic [W-1:0] s_data,
    output logic m_valid, input logic m_ready, output logic [W-1:0] m_data
);
    logic [W-1:0] mem [0:1];
    logic wr_q, rd_q; logic [1:0] count_q;
    assign s_ready = !count_q[1]; assign m_valid = (count_q != 0); assign m_data = mem[rd_q];
    wire push = s_valid && s_ready, pop = m_valid && m_ready;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin wr_q <= 1'b0; rd_q <= 1'b0; count_q <= '0; end
        else begin wr_q <= wr_q ^ push; rd_q <= rd_q ^ pop; count_q <= count_q + 2'(push) - 2'(pop); end
        if (push) mem[wr_q] <= s_data;
    end
endmodule
