`timescale 1ns/1ps

// Resident Stage2 -> Stage3 format bridge.
//
// The P24 Conv core stores one pixel as three 72-bit records:
//   record 0 = channels  0..23
//   record 1 = channels 24..47
//   record 2 = channels 48..63 (lanes 16..23 are padding)
// The Transformer Stage3 preload boundary consumes two 96-bit records per
// pixel, channels 0..31 followed by channels 32..63.  This bridge reads the
// final Conv frame in ascending address order and repacks it entirely on chip;
// it has no DDR interface.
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

    // Exact producer frontier from v5_p24_conv_frame_store.  In G3 mode,
    // records 0/1 may be prefetched after the certified final-tile schedule
    // starts, but record 2 for pixel p is never requested until the producer
    // has committed a contiguous prefix strictly beyond p.  If no
    // certificate is present at start, behavior falls back to the original
    // post-frame schedule with no watermark gating.
    input  logic frame_commit_certificate_valid,
    input  logic [POSITION_COUNT_W-1:0] frame_committed_positions,

    // Ordered resident P24 frame read port.  Up to three requests may be
    // outstanding; responses must preserve request order and return address.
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
    typedef enum logic [2:0] {
        S_IDLE,
        S_READ_PIXEL,
        S_EMIT_GROUP0,
        S_EMIT_GROUP1,
        S_DONE,
        S_FAULT
    } state_t;

    state_t state_q;
    logic [POS_W-1:0] pixel_q;
    logic [1:0] issued_q;
    logic [1:0] captured_q;
    logic [71:0] record0_q;
    logic [71:0] record1_q;
    logic [71:0] record2_q;
    logic fault_q;
    logic lifetime_resident_active_q;

    logic req_fire;
    logic rsp_fire;
    logic preload_fire;
    logic [IN_ADDR_W-1:0] pixel_input_base;
    logic [OUT_ADDR_W-1:0] pixel_output_base;
    logic [IN_ADDR_W-1:0] expected_rsp_addr;
    logic third_record_safe;
    logic producer_wait;

    // Constant shift/add maps keep the bridge multiplier-free.
    assign pixel_input_base = IN_ADDR_W'(pixel_q) +
                              (IN_ADDR_W'(pixel_q) << 1);
    assign pixel_output_base = OUT_ADDR_W'(pixel_q) << 1;

    assign start_ready = (state_q == S_IDLE) && !fault_q;
    assign busy = (state_q == S_READ_PIXEL) ||
                  (state_q == S_EMIT_GROUP0) ||
                  (state_q == S_EMIT_GROUP1);
    assign done = (state_q == S_DONE);
    assign fault = fault_q || (state_q == S_FAULT);
    assign lifetime_resident_active = lifetime_resident_active_q;

    assign third_record_safe = !lifetime_resident_active_q ||
        (frame_commit_certificate_valid &&
         (frame_committed_positions > POSITION_COUNT_W'(pixel_q)));
    assign producer_wait = (state_q == S_READ_PIXEL) &&
                           lifetime_resident_active_q &&
                           (issued_q == 2'd2) && !third_record_safe;

    assign frame_read_req_valid = (state_q == S_READ_PIXEL) &&
                                  !fault_q && (issued_q < 2'd3) &&
                                  ((issued_q != 2'd2) ||
                                   third_record_safe);
    assign frame_read_req_addr = pixel_input_base + IN_ADDR_W'(issued_q);
    assign req_fire = frame_read_req_valid && frame_read_req_ready;

    // Do not accept an unsolicited response.  The difference between issued
    // and captured is the exact number of outstanding ordered requests.
    assign frame_read_rsp_ready = (state_q == S_READ_PIXEL) &&
                                  !fault_q && (captured_q < issued_q);
    assign rsp_fire = frame_read_rsp_valid && frame_read_rsp_ready;
    assign expected_rsp_addr = pixel_input_base + IN_ADDR_W'(captured_q);

    assign stage3_preload_valid =
        ((state_q == S_EMIT_GROUP0) || (state_q == S_EMIT_GROUP1)) &&
        !fault_q;
    assign stage3_preload_addr = pixel_output_base +
        OUT_ADDR_W'(state_q == S_EMIT_GROUP1);
    assign stage3_preload_data = (state_q == S_EMIT_GROUP0) ?
        {record1_q[23:0], record0_q} :
        {record2_q[47:0], record1_q[71:24]};
    assign stage3_preload_last = (state_q == S_EMIT_GROUP1) &&
                                 (pixel_q == POS_W'(POSITIONS - 1));
    assign preload_fire = stage3_preload_valid && stage3_preload_ready;

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            state_q <= S_IDLE;
            pixel_q <= '0;
            issued_q <= '0;
            captured_q <= '0;
            // 26101929: the three staging records are payload only. They are
            // re-loaded from captured_q=0 on every start before
            // stage3_preload_valid can assert, and the clear cycle returns the
            // FSM to S_IDLE, so stale records are never emitted.
            // Removes 216 loads from the shared clear cone.
            fault_q <= 1'b0;
            lifetime_resident_active_q <= 1'b0;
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
                        pixel_q <= '0;
                        issued_q <= '0;
                        captured_q <= '0;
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
                        state_q <= S_READ_PIXEL;
                    end
                end

                S_READ_PIXEL: begin
                    if (req_fire)
                        issued_q <= issued_q + 2'd1;

                    if (rsp_fire) begin
                        if (frame_read_rsp_addr != expected_rsp_addr) begin
                            fault_q <= 1'b1;
                            state_q <= S_FAULT;
                        end else begin
                            unique case (captured_q)
                                2'd0: record0_q <= frame_read_rsp_data;
                                2'd1: record1_q <= frame_read_rsp_data;
                                2'd2: record2_q <= frame_read_rsp_data;
                                default: begin
                                    fault_q <= 1'b1;
                                    state_q <= S_FAULT;
                                end
                            endcase
                            captured_q <= captured_q + 2'd1;
                            if (captured_q == 2'd2)
                                state_q <= S_EMIT_GROUP0;
                        end
                    end
                end

                S_EMIT_GROUP0: begin
                    if (preload_fire)
                        state_q <= S_EMIT_GROUP1;
                end

                S_EMIT_GROUP1: begin
                    if (preload_fire) begin
                        if (pixel_q == POS_W'(POSITIONS - 1)) begin
                            state_q <= S_DONE;
                        end else begin
                            pixel_q <= pixel_q + 1'b1;
                            issued_q <= '0;
                            captured_q <= '0;
                            state_q <= S_READ_PIXEL;
                        end
                    end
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

            // These terminal safety checks intentionally follow the normal
            // state updates so no simultaneous response or emit transition
            // can override containment.
            if (lifetime_resident_active_q && busy &&
                !frame_commit_certificate_valid) begin
                fault_q <= 1'b1;
                state_q <= S_FAULT;
            end
            // A source may hold a legal response while ready is low.  It may
            // not present one before any request is outstanding.
            if ((state_q == S_READ_PIXEL) && frame_read_rsp_valid &&
                (captured_q >= issued_q)) begin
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
            (issued_q == 2'd2) &&
            (!frame_commit_certificate_valid ||
             (frame_committed_positions <= POSITION_COUNT_W'(pixel_q))))
            $fatal(1, "P24_STAGE2_STAGE3_UNCOMMITTED_RECORD2_READ");
        if (rst_n && !clear && producer_wait && frame_read_req_valid)
            $fatal(1, "P24_STAGE2_STAGE3_PRODUCER_WAIT_REQUEST_LEAK");
    end
    // synthesis translate_on
`endif
endmodule
