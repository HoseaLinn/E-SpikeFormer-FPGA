`timescale 1ns/1ps

// Resident Stage2 -> Stage3 format bridge (streaming II=1 pipeline).
//
// The P24 Conv core stores one pixel as three 72-bit records:
//   record 0 = channels  0..23
//   record 1 = channels 24..47
//   record 2 = channels 48..63 (lanes 16..23 are padding)
// The Transformer Stage3 preload boundary consumes two 96-bit records per
// pixel, channels 0..31 followed by channels 32..63.  This bridge streams
// ascending frame reads at 1 record/cycle (up to 3 requests outstanding)
// and repacks 3x72b -> 2x96b on the fly in ~2,356 cycles; no DDR interface.
module v5_p24_stage2_to_stage3_repacker #(
    parameter integer ENABLE_LIFETIME_RESIDENT_COSCHED = 0,
    parameter integer POSITIONS = 784,
    parameter integer IN_RECORDS_PER_POSITION = 3,
    parameter integer OUT_RECORDS_PER_POSITION = 2,
    parameter integer IN_ADDR_W =
        $clog2(POSITIONS * IN_RECORDS_PER_POSITION),
    parameter integer OUT_ADDR_W =
        $clog2(POSITIONS * OUT_RECORDS_PER_POSITION),
    parameter integer POS_W =
        (POSITIONS <= 1) ? 1 : $clog2(POSITIONS),
    parameter integer POSITION_COUNT_W =
        (POSITIONS <= 1) ? 1 : $clog2(POSITIONS + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic start_valid,
    output logic start_ready,

    input  logic frame_commit_certificate_valid,
    input  logic [POSITION_COUNT_W-1:0] frame_committed_positions,

    // Ordered resident P24 frame read port (up to three requests outstanding).
    output logic frame_read_req_valid,
    input  logic frame_read_req_ready,
    output logic [IN_ADDR_W-1:0] frame_read_req_addr,
    input  logic frame_read_rsp_valid,
    output logic frame_read_rsp_ready,
    input  logic [IN_ADDR_W-1:0] frame_read_rsp_addr,
    input  logic [71:0] frame_read_rsp_data,

    // Transformer Stage3 whole-frame preload stream.
    output logic stage3_preload_valid,
    input  logic stage3_preload_ready,
    output logic [OUT_ADDR_W-1:0] stage3_preload_addr,
    output logic [95:0] stage3_preload_data,
    output logic stage3_preload_last,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] total_cycles,
    output logic [63:0] frame_read_requests,
    output logic [63:0] frame_read_responses,
    output logic [63:0] stage3_preload_records,
    output logic lifetime_resident_active,
    output logic [63:0] producer_wait_cycles,
    output logic [63:0] lifetime_resident_starts,
    output logic [63:0] strict_fallback_starts
);
    localparam integer TOTAL_IN_RECORDS = POSITIONS * IN_RECORDS_PER_POSITION;

    typedef enum logic [1:0] {
        S_IDLE   = 2'd0,
        S_STREAM = 2'd1,
        S_DONE   = 2'd2,
        S_FAULT  = 2'd3
    } state_t;

    state_t state_q;
    logic fault_q;
    logic lifetime_resident_active_q;

    // Request stream state
    logic [POS_W-1:0] req_pixel_q;
    logic [1:0] req_sub_q;
    logic [IN_ADDR_W-1:0] req_addr_q;
    logic req_done_q;
    logic [2:0] outstanding_q;

    // Response & 3->2 packer state (payloads unreset)
    logic [POS_W-1:0] rsp_pixel_q;
    logic [1:0] rsp_sub_q;
    logic [IN_ADDR_W-1:0] expected_rsp_addr_q;
    logic [71:0] record0_q;
    logic [71:0] record1_q;

    // 2-entry elastic output FIFO
    logic [OUT_ADDR_W-1:0] out_addr_q [0:1];
    logic [95:0] out_data_q [0:1];
    logic out_last_q [0:1];
    logic out_wr_ptr_q;
    logic out_rd_ptr_q;
    logic [1:0] out_count_q;

    logic req_fire;
    logic rsp_fire;
    logic preload_fire;
    logic out_push_c;
    logic out_space_c;
    logic third_record_safe;
    logic producer_wait;

    assign start_ready = (state_q == S_IDLE) && !fault_q;
    assign busy = (state_q == S_STREAM);
    assign done = (state_q == S_DONE);
    assign fault = fault_q || (state_q == S_FAULT);
    assign lifetime_resident_active = lifetime_resident_active_q;

    assign third_record_safe = !lifetime_resident_active_q ||
        (frame_commit_certificate_valid &&
         (frame_committed_positions > POSITION_COUNT_W'(req_pixel_q)));
    assign producer_wait = (state_q == S_STREAM) && !req_done_q &&
                           lifetime_resident_active_q &&
                           (req_sub_q == 2'd2) && !third_record_safe;

    assign frame_read_req_valid = (state_q == S_STREAM) && !fault_q &&
                                  !req_done_q && (outstanding_q < 3'd3) &&
                                  ((req_sub_q != 2'd2) || third_record_safe);
    assign frame_read_req_addr = req_addr_q;
    assign req_fire = frame_read_req_valid && frame_read_req_ready;

    assign stage3_preload_valid = (state_q == S_STREAM) && !fault_q &&
                                  (out_count_q != 2'd0);
    assign stage3_preload_addr = out_addr_q[out_rd_ptr_q];
    assign stage3_preload_data = out_data_q[out_rd_ptr_q];
    assign stage3_preload_last = out_last_q[out_rd_ptr_q];
    assign preload_fire = stage3_preload_valid && stage3_preload_ready;

    assign out_space_c = (out_count_q != 2'd2) || preload_fire;
    assign frame_read_rsp_ready = (state_q == S_STREAM) && !fault_q &&
                                  (outstanding_q != 3'd0) &&
                                  ((rsp_sub_q == 2'd0) || out_space_c);
    assign rsp_fire = frame_read_rsp_valid && frame_read_rsp_ready;
    assign out_push_c = rsp_fire &&
                        (frame_read_rsp_addr == expected_rsp_addr_q) &&
                        (rsp_sub_q != 2'd0);

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            state_q <= S_IDLE;
            fault_q <= 1'b0;
            lifetime_resident_active_q <= 1'b0;
            req_pixel_q <= '0;
            req_sub_q <= 2'd0;
            req_addr_q <= '0;
            req_done_q <= 1'b0;
            outstanding_q <= 3'd0;
            rsp_pixel_q <= '0;
            rsp_sub_q <= 2'd0;
            expected_rsp_addr_q <= '0;
            out_wr_ptr_q <= 1'b0;
            out_rd_ptr_q <= 1'b0;
            out_count_q <= 2'd0;
            out_last_q[0] <= 1'b0;
            out_last_q[1] <= 1'b0;
            total_cycles <= '0;
            frame_read_requests <= '0;
            frame_read_responses <= '0;
            stage3_preload_records <= '0;
            producer_wait_cycles <= '0;
            lifetime_resident_starts <= '0;
            strict_fallback_starts <= '0;
        end else begin
            if (busy)
                total_cycles <= total_cycles + 64'd1;
            if (req_fire)
                frame_read_requests <= frame_read_requests + 64'd1;
            if (rsp_fire)
                frame_read_responses <= frame_read_responses + 64'd1;
            if (preload_fire)
                stage3_preload_records <= stage3_preload_records + 64'd1;
            if (producer_wait)
                producer_wait_cycles <= producer_wait_cycles + 64'd1;

            case (state_q)
                S_IDLE: begin
                    if (start_valid && start_ready) begin
                        req_pixel_q <= '0;
                        req_sub_q <= 2'd0;
                        req_addr_q <= '0;
                        req_done_q <= 1'b0;
                        outstanding_q <= 3'd0;
                        rsp_pixel_q <= '0;
                        rsp_sub_q <= 2'd0;
                        expected_rsp_addr_q <= '0;
                        out_wr_ptr_q <= 1'b0;
                        out_rd_ptr_q <= 1'b0;
                        out_count_q <= 2'd0;
                        total_cycles <= '0;
                        frame_read_requests <= '0;
                        frame_read_responses <= '0;
                        stage3_preload_records <= '0;
                        producer_wait_cycles <= '0;
                        lifetime_resident_active_q <=
                            (ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                            frame_commit_certificate_valid;
                        if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                            frame_commit_certificate_valid)
                            lifetime_resident_starts <=
                                lifetime_resident_starts + 64'd1;
                        else
                            strict_fallback_starts <=
                                strict_fallback_starts + 64'd1;
                        state_q <= S_STREAM;
                    end
                end

                S_STREAM: begin
                    unique case ({req_fire, rsp_fire})
                        2'b10: outstanding_q <= outstanding_q + 3'd1;
                        2'b01: outstanding_q <= outstanding_q - 3'd1;
                        default: begin end
                    endcase

                    if (req_fire) begin
                        if (req_addr_q == IN_ADDR_W'(TOTAL_IN_RECORDS - 1)) begin
                            req_done_q <= 1'b1;
                        end else begin
                            req_addr_q <= req_addr_q + 1'b1;
                            if (req_sub_q == 2'd2) begin
                                req_sub_q <= 2'd0;
                                req_pixel_q <= req_pixel_q + 1'b1;
                            end else begin
                                req_sub_q <= req_sub_q + 2'd1;
                            end
                        end
                    end

                    unique case ({out_push_c, preload_fire})
                        2'b10: out_count_q <= out_count_q + 2'd1;
                        2'b01: out_count_q <= out_count_q - 2'd1;
                        default: begin end
                    endcase

                    if (preload_fire)
                        out_rd_ptr_q <= ~out_rd_ptr_q;

                    if (rsp_fire) begin
                        if (frame_read_rsp_addr != expected_rsp_addr_q) begin
                            fault_q <= 1'b1;
                            state_q <= S_FAULT;
                        end else begin
                            expected_rsp_addr_q <= expected_rsp_addr_q + 1'b1;
                            unique case (rsp_sub_q)
                                2'd0: begin
                                    record0_q <= frame_read_rsp_data;
                                    rsp_sub_q <= 2'd1;
                                end
                                2'd1: begin
                                    record1_q <= frame_read_rsp_data;
                                    out_addr_q[out_wr_ptr_q] <=
                                        OUT_ADDR_W'(rsp_pixel_q) << 1;
                                    out_data_q[out_wr_ptr_q] <=
                                        {frame_read_rsp_data[23:0], record0_q};
                                    out_last_q[out_wr_ptr_q] <= 1'b0;
                                    out_wr_ptr_q <= ~out_wr_ptr_q;
                                    rsp_sub_q <= 2'd2;
                                end
                                2'd2: begin
                                    out_addr_q[out_wr_ptr_q] <=
                                        (OUT_ADDR_W'(rsp_pixel_q) << 1) |
                                        OUT_ADDR_W'(1);
                                    out_data_q[out_wr_ptr_q] <=
                                        {frame_read_rsp_data[47:0],
                                         record1_q[71:24]};
                                    out_last_q[out_wr_ptr_q] <=
                                        (rsp_pixel_q == POS_W'(POSITIONS - 1));
                                    out_wr_ptr_q <= ~out_wr_ptr_q;
                                    rsp_sub_q <= 2'd0;
                                    rsp_pixel_q <= rsp_pixel_q + 1'b1;
                                end
                                default: begin
                                    fault_q <= 1'b1;
                                    state_q <= S_FAULT;
                                end
                            endcase
                        end
                    end

                    if (preload_fire && stage3_preload_last)
                        state_q <= S_DONE;
                end

                S_DONE: begin
                    lifetime_resident_active_q <= 1'b0;
                    state_q <= S_IDLE;
                end

                S_FAULT: state_q <= S_FAULT;
                default: begin
                    fault_q <= 1'b1;
                    state_q <= S_FAULT;
                end
            endcase

            if (lifetime_resident_active_q && busy &&
                !frame_commit_certificate_valid) begin
                fault_q <= 1'b1;
                state_q <= S_FAULT;
            end
            if ((state_q == S_STREAM) && frame_read_rsp_valid &&
                (outstanding_q == 3'd0)) begin
                fault_q <= 1'b1;
                state_q <= S_FAULT;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if (POSITIONS < 1 || IN_RECORDS_PER_POSITION != 3 ||
            OUT_RECORDS_PER_POSITION != 2)
            $fatal(1, "P24_STAGE2_STAGE3_REPACK_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (rst_n && !clear && start_valid && !start_ready)
            $fatal(1, "P24_STAGE2_STAGE3_REPACK_START_NOT_READY");
        if (rst_n && !clear && stage3_preload_valid &&
            (stage3_preload_addr >= (POSITIONS * 2)))
            $fatal(1, "P24_STAGE2_STAGE3_REPACK_OUTPUT_RANGE");
        if (rst_n && !clear && lifetime_resident_active_q && req_fire &&
            (req_sub_q == 2'd2) &&
            (!frame_commit_certificate_valid ||
             (frame_committed_positions <= POSITION_COUNT_W'(req_pixel_q))))
            $fatal(1, "P24_STAGE2_STAGE3_UNCOMMITTED_RECORD2_READ");
        if (rst_n && !clear && producer_wait && frame_read_req_valid)
            $fatal(1, "P24_STAGE2_STAGE3_PRODUCER_WAIT_REQUEST_LEAK");
    end
    // synthesis translate_on
`endif
endmodule
