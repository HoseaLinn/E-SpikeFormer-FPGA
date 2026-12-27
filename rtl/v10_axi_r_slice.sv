`timescale 1ns/1ps
// Two-entry read-data slice between an HP port and the token arbiter. READY comes from a register only.
module v10_axi_r_slice (
    input  logic clk, rst_n,
    input  logic s_valid, output logic s_ready, input logic [66:0] s_data,
    output logic m_valid, input  logic m_ready, output logic [66:0] m_data
);
    logic [66:0] mem [0:1];
    logic wr_q, rd_q; logic [1:0] count_q;
    assign s_ready = !count_q[1];
    assign m_valid = (count_q != 0);
    assign m_data = mem[rd_q];
    wire push = s_valid && s_ready, pop = m_valid && m_ready;
    always_ff @(posedge clk) begin
        if (!rst_n) begin wr_q <= 1'b0; rd_q <= 1'b0; count_q <= '0; end
        else begin
            if (push) wr_q <= !wr_q;
            if (pop) rd_q <= !rd_q;
            count_q <= count_q + 2'(push) - 2'(pop);
        end
        if (push) mem[wr_q] <= s_data;
    end
endmodule
