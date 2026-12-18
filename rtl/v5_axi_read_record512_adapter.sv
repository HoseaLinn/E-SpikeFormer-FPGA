`timescale 1ns/1ps

// One-outstanding logical 64-byte record reader for a 32- or 64-bit AXI HP
// port.  Production uses 64 bits so each resident weight row consumes eight
// beats instead of the legacy sixteen-beat AXI32 transfer.
module v5_axi_read_record512_adapter #(
    parameter integer AXI_DATA_W = 64,
    parameter integer AXI_ADDR_W = 32,
    parameter integer AXI_BYTES = AXI_DATA_W / 8,
    parameter integer RECORD_BEATS = 64 / AXI_BYTES,
    parameter integer BEAT_W = (RECORD_BEATS <= 1) ? 1 :
                               $clog2(RECORD_BEATS)
)(
    input  logic clk,
    input  logic rst_n,

    input  logic rd_cmd_valid,
    output logic rd_cmd_ready,
    input  logic [63:0] rd_cmd_addr,
    input  logic [15:0] rd_cmd_bytes,
    output logic rd_rsp_valid,
    output logic [511:0] rd_rsp_data,
    output logic rd_rsp_error,
    output logic fault,

    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [AXI_DATA_W-1:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready
);
    localparam integer AXI_SHIFT_W = $clog2(AXI_BYTES);
    typedef enum logic [1:0] {A_IDLE, A_SEND_AR, A_RECV_R, A_FAULT} state_t;
    state_t state;

    logic [AXI_ADDR_W-1:0] active_addr_q;
    logic [7:0] active_arlen_q;
    logic [7:0] beats_remaining_q;
    logic [BEAT_W-1:0] beat_index_q;
    logic [511-AXI_DATA_W:0] record_q;
    logic [511:0] rsp_data_q;
    (* equivalent_register_removal = "no", shreg_extract = "no", max_fanout = 64 *)
    logic [7:0] rsp_zero_rep_q;
    logic rresp_error_seen_q;
    logic cmd_fire;
    logic cmd_contract_ok;
    logic ar_fire;
    logic r_fire;
    logic response_error;
    logic last_beat_of_record;
    logic last_beat_of_burst;
    logic rsp_valid_capture_c;
    logic [511:0] rsp_full_word_c;
    logic [7:0] rsp_capture_en_grp_c;
    logic [RECORD_BEATS-2:0] record_clear_beat_c;

    function automatic logic [2:0] axi_size(input integer bytes);
        begin
            unique case (bytes)
                4: axi_size = 3'd2;
                8: axi_size = 3'd3;
                default: axi_size = 3'd0;
            endcase
        end
    endfunction

    always_comb begin
        rd_cmd_ready = (state == A_IDLE) && !rd_rsp_valid;
        m_axi_araddr = active_addr_q;
        m_axi_arlen = active_arlen_q;
        m_axi_arsize = axi_size(AXI_BYTES);
        m_axi_arburst = 2'b01;
        m_axi_arvalid = (state == A_SEND_AR);
        m_axi_rready = (state == A_RECV_R);
        cmd_fire = rd_cmd_valid && rd_cmd_ready;
        cmd_contract_ok = (rd_cmd_bytes != 16'd0) &&
                          (rd_cmd_bytes <= 16'd512) &&
                          (rd_cmd_bytes[5:0] == 6'd0) &&
                          (rd_cmd_addr[63:AXI_ADDR_W] == 0) &&
                          (rd_cmd_addr[5:0] == 6'd0) &&
                          (({1'b0, rd_cmd_addr[11:0]} +
                            {1'b0, rd_cmd_bytes[11:0]}) <= 13'd4096);
        ar_fire = m_axi_arvalid && m_axi_arready;
        r_fire = m_axi_rvalid && m_axi_rready;
        response_error = rresp_error_seen_q || (m_axi_rresp != 2'b00);
        last_beat_of_record = (beat_index_q == BEAT_W'(RECORD_BEATS - 1));
        last_beat_of_burst = (beats_remaining_q == 8'd0);
        rsp_valid_capture_c = (state == A_RECV_R) && r_fire &&
            !((m_axi_rlast && !last_beat_of_burst) ||
              (last_beat_of_burst && !m_axi_rlast)) &&
            (last_beat_of_burst || last_beat_of_record);
        rsp_full_word_c = {m_axi_rdata, record_q};
        rsp_capture_en_grp_c = {8{rsp_valid_capture_c}};
        record_clear_beat_c = {(RECORD_BEATS-1){(state == A_IDLE) && cmd_fire}};
    end

    // Payload storage is intentionally speculative while the read channel is
    // active.  RVALID advances beat_index_q and controls publication, while
    // 8 local group enables capture rsp_data_q and an 8-bit replicated mask
    // enforces async-reset and malformed-command/RLAST zeroing without routing
    // cmd_contract_ok across 512 flip-flops.
    generate
        for (genvar rg = 0; rg < 8; rg++) begin : g_rsp_out
            assign rd_rsp_data[rg*64 +: 64] =
                rsp_zero_rep_q[rg] ? 64'd0 : rsp_data_q[rg*64 +: 64];
        end
    endgenerate

    always_ff @(posedge clk) begin
        for (int rb = 0; rb < RECORD_BEATS - 1; rb++) begin
            if (record_clear_beat_c[rb])
                record_q[rb*AXI_DATA_W +: AXI_DATA_W] <= '0;
            else if ((state == A_RECV_R) && !last_beat_of_record &&
                     (beat_index_q == BEAT_W'(rb)))
                record_q[rb*AXI_DATA_W +: AXI_DATA_W] <= m_axi_rdata;
        end
        for (int rg = 0; rg < 8; rg++) begin
            if (rsp_capture_en_grp_c[rg])
                rsp_data_q[rg*64 +: 64] <= rsp_full_word_c[rg*64 +: 64];
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= A_IDLE;
            active_addr_q <= '0;
            active_arlen_q <= 8'(RECORD_BEATS - 1);
            beats_remaining_q <= 8'd0;
            beat_index_q <= '0;
            rsp_zero_rep_q <= 8'hFF;
            rresp_error_seen_q <= 1'b0;
            rd_rsp_valid <= 1'b0;
            rd_rsp_error <= 1'b0;
            fault <= 1'b0;
        end else begin
            rd_rsp_valid <= 1'b0;
            rd_rsp_error <= 1'b0;

            unique case (state)
                A_IDLE: begin
                    if (cmd_fire) begin
                        beat_index_q <= '0;
                        rresp_error_seen_q <= 1'b0;
                        if (!cmd_contract_ok) begin
                            rd_rsp_valid <= 1'b1;
                            rd_rsp_error <= 1'b1;
                            rsp_zero_rep_q <= 8'hFF;
                            fault <= 1'b1;
                            state <= A_FAULT;
                        end else begin
                            active_addr_q <= rd_cmd_addr[AXI_ADDR_W-1:0];
                            active_arlen_q <= 8'(
                                (rd_cmd_bytes >> AXI_SHIFT_W) - 16'd1);
                            beats_remaining_q <= 8'(
                                (rd_cmd_bytes >> AXI_SHIFT_W) - 16'd1);
                            state <= A_SEND_AR;
                        end
                    end
                end
                A_SEND_AR: if (ar_fire) state <= A_RECV_R;
                A_RECV_R: begin
                    if (r_fire) begin
                        rresp_error_seen_q <= response_error;
                        if (m_axi_rlast && !last_beat_of_burst) begin
                            rd_rsp_valid <= 1'b1;
                            rd_rsp_error <= 1'b1;
                            rsp_zero_rep_q <= 8'hFF;
                            fault <= 1'b1;
                            state <= A_FAULT;
                        end else if (last_beat_of_burst && !m_axi_rlast) begin
                            rd_rsp_valid <= 1'b1;
                            rd_rsp_error <= 1'b1;
                            rsp_zero_rep_q <= 8'hFF;
                            fault <= 1'b1;
                            state <= A_FAULT;
                        end else if (last_beat_of_burst) begin
                            rd_rsp_valid <= 1'b1;
                            rd_rsp_error <= response_error ||
                                            !last_beat_of_record;
                            rsp_zero_rep_q <= 8'h00;
                            if (response_error || !last_beat_of_record) begin
                                fault <= 1'b1;
                                state <= A_FAULT;
                            end else begin
                                state <= A_IDLE;
                            end
                        end else begin
                            beats_remaining_q <= beats_remaining_q - 8'd1;
                            if (last_beat_of_record) begin
                                beat_index_q <= '0;
                                rd_rsp_valid <= 1'b1;
                                rd_rsp_error <= response_error;
                                rsp_zero_rep_q <= 8'h00;
                            end else begin
                                beat_index_q <= beat_index_q + BEAT_W'(1);
                            end
                        end
                    end
                end
                default: begin
                    state <= A_FAULT;
                    fault <= 1'b1;
                end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((AXI_DATA_W != 32) && (AXI_DATA_W != 64))
            $fatal(1, "record adapter AXI_DATA_W must be 32 or 64");
        if ((512 % AXI_DATA_W) != 0 || (64 % AXI_BYTES) != 0)
            $fatal(1, "record adapter width does not divide 512 bits");
    end
    logic held_ar_q;
    logic [AXI_ADDR_W-1:0] held_addr_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            held_ar_q <= 1'b0;
            held_addr_q <= '0;
        end else begin
            if (held_ar_q && (!m_axi_arvalid ||
                (m_axi_araddr != held_addr_q)))
                $fatal(1, "record adapter AR changed under backpressure");
            held_ar_q <= m_axi_arvalid && !m_axi_arready;
            held_addr_q <= m_axi_araddr;
        end
    end
    // synthesis translate_on
`endif
endmodule
