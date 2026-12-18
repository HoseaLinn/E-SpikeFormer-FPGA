`timescale 1ns/1ps

// AXI64 burst reader with a streaming beat output.
//
// A logical command may contain many thousands of beats.  The reader splits
// it into MAX_BURST_BEATS AXI INCR bursts and also truncates every burst at a
// 4 KiB boundary.  Unlike v5_axi_read_record512_adapter, data is not assembled
// into a fixed 512-bit response; every accepted R beat is forwarded directly
// to a local staging buffer.  This is the transport required by the compact
// 40-byte weight-row format.
// MAX_OUTSTANDING_BURSTS defaults to one and selects the frozen implementation
// below.  Setting it to 2, 4 or 8 selects an ordered, same-ID read window with
// that many accepted burst descriptors while preserving the same command/beat
// interface.  No response-data reorder RAM is required: AXI responses for the
// single ID used by the production wrapper are returned in AR acceptance order.
module v5_axi64_burst_stream_reader #(
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer COUNT_W = 16,
    parameter integer MAX_OUTSTANDING_BURSTS = 1
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic cmd_valid,
    output logic cmd_ready,
    input  logic [63:0] cmd_addr,
    input  logic [COUNT_W-1:0] cmd_beats,

    output logic beat_valid,
    input  logic beat_ready,
    output logic [63:0] beat_data,
    output logic beat_last,
    output logic [COUNT_W-1:0] beat_index,
    output logic beat_error,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] commands_accepted,
    output logic [63:0] bursts_issued,
    output logic [63:0] beats_forwarded,
    output logic [63:0] output_backpressure_cycles,
    output logic [63:0] descriptor_plan_cycles,

    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready
);
    generate
        if (MAX_OUTSTANDING_BURSTS == 1) begin : g_single_outstanding
            v5_axi64_burst_stream_reader_single_impl #(
                .AXI_ADDR_W(AXI_ADDR_W),
                .MAX_BURST_BEATS(MAX_BURST_BEATS),
                .COUNT_W(COUNT_W)
            ) u_impl (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .cmd_valid(cmd_valid), .cmd_ready(cmd_ready),
                .cmd_addr(cmd_addr), .cmd_beats(cmd_beats),
                .beat_valid(beat_valid), .beat_ready(beat_ready),
                .beat_data(beat_data), .beat_last(beat_last),
                .beat_index(beat_index), .beat_error(beat_error),
                .busy(busy), .done(done), .fault(fault),
                .commands_accepted(commands_accepted),
                .bursts_issued(bursts_issued),
                .beats_forwarded(beats_forwarded),
                .output_backpressure_cycles(output_backpressure_cycles),
                .descriptor_plan_cycles(descriptor_plan_cycles),
                .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
                .m_axi_arsize(m_axi_arsize),
                .m_axi_arburst(m_axi_arburst),
                .m_axi_arvalid(m_axi_arvalid),
                .m_axi_arready(m_axi_arready),
                .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
                .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
                .m_axi_rready(m_axi_rready)
            );
        end else begin : g_two_outstanding
`ifndef SYNTHESIS
            initial begin
                if ((MAX_OUTSTANDING_BURSTS != 2) &&
                    (MAX_OUTSTANDING_BURSTS != 4) &&
                    (MAX_OUTSTANDING_BURSTS != 8))
                    $fatal(1,
                        "AXI64 burst stream reader outstanding depth must be 1, 2, 4 or 8");
            end
`endif
            v5_axi64_burst_stream_reader_two_impl #(
                .AXI_ADDR_W(AXI_ADDR_W),
                .MAX_BURST_BEATS(MAX_BURST_BEATS),
                .COUNT_W(COUNT_W),
                .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS)
            ) u_impl (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .cmd_valid(cmd_valid), .cmd_ready(cmd_ready),
                .cmd_addr(cmd_addr), .cmd_beats(cmd_beats),
                .beat_valid(beat_valid), .beat_ready(beat_ready),
                .beat_data(beat_data), .beat_last(beat_last),
                .beat_index(beat_index), .beat_error(beat_error),
                .busy(busy), .done(done), .fault(fault),
                .commands_accepted(commands_accepted),
                .bursts_issued(bursts_issued),
                .beats_forwarded(beats_forwarded),
                .output_backpressure_cycles(output_backpressure_cycles),
                .descriptor_plan_cycles(descriptor_plan_cycles),
                .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
                .m_axi_arsize(m_axi_arsize),
                .m_axi_arburst(m_axi_arburst),
                .m_axi_arvalid(m_axi_arvalid),
                .m_axi_arready(m_axi_arready),
                .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
                .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
                .m_axi_rready(m_axi_rready)
            );
        end
    endgenerate
endmodule

// Parameterized ordered implementation (legacy module/hierarchy name retained).
//
// This implementation intentionally has no AXI ID ports.  Its integration
// contract is that every AR emitted by this instance uses one constant AXI ID,
// so complete R bursts return in AR acceptance order.  The metadata
// queue stores only the expected beat count for each accepted burst; response
// data is still forwarded directly and is never buffered or reordered here.
// The production HP0 path has a registered response channel.  Consequently an
// R beat is accepted only when at least one older AR handshake is recorded;
// an artificial same-cycle AR/first-R model is outside this module's contract.
module v5_axi64_burst_stream_reader_two_impl #(
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer COUNT_W = 16,
    parameter integer MAX_OUTSTANDING_BURSTS = 2
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic cmd_valid,
    output logic cmd_ready,
    input  logic [63:0] cmd_addr,
    input  logic [COUNT_W-1:0] cmd_beats,

    output logic beat_valid,
    input  logic beat_ready,
    output logic [63:0] beat_data,
    output logic beat_last,
    output logic [COUNT_W-1:0] beat_index,
    output logic beat_error,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] commands_accepted,
    output logic [63:0] bursts_issued,
    output logic [63:0] beats_forwarded,
    output logic [63:0] output_backpressure_cycles,
    output logic [63:0] descriptor_plan_cycles,

    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready
);
    localparam integer BURST_COUNT_W = 10;
    localparam integer RESPONSE_PTR_W = $clog2(MAX_OUTSTANDING_BURSTS);
    localparam integer OUTSTANDING_COUNT_W = $clog2(MAX_OUTSTANDING_BURSTS + 1);
    localparam logic [OUTSTANDING_COUNT_W-1:0] RESPONSE_DEPTH =
        OUTSTANDING_COUNT_W'(MAX_OUTSTANDING_BURSTS);
    localparam logic [BURST_COUNT_W-1:0] MAX_BURST =
        BURST_COUNT_W'(MAX_BURST_BEATS);
    localparam logic [64:0] AXI_ADDRESS_LIMIT =
        (65'd1 << AXI_ADDR_W);

    typedef enum logic [2:0] {
        T_IDLE        = 3'd0,
        T_CMD_RANGE   = 3'd1,
        T_CMD_CHECK   = 3'd2,
        T_PLAN_FIRST  = 3'd3,
        T_RUN         = 3'd4,
        T_FAULT_DRAIN = 3'd5,
        T_FAULT       = 3'd7
    } state_t;
    (* fsm_encoding = "one_hot" *) state_t state;

    logic [63:0] command_addr_q;
    logic [COUNT_W-1:0] command_beats_q;
    logic [64:0] command_end_exclusive_q;
    logic command_addr_fits;
    logic command_range_fits;
    logic command_geometry_ok;

    // One registered AR issue slot.  After each AR handshake, the next
    // continuation descriptor is planned into this slot immediately.  It may
    // wait while every response metadata entry is occupied, but its payload
    // remains stable and independent of the R channel.
    logic issue_valid_q;
    logic [AXI_ADDR_W-1:0] issue_addr_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [7:0] issue_len_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [BURST_COUNT_W-1:0] issue_beats_q;
    logic [COUNT_W-1:0] unissued_beats_q;

    logic [AXI_ADDR_W-1:0] continuation_addr;
    logic [COUNT_W-1:0] continuation_remaining;
    logic [12:0] continuation_bytes_to_4k;
    logic [BURST_COUNT_W-1:0] continuation_boundary_beats;
    logic [BURST_COUNT_W-1:0] continuation_remaining_limited;
    logic [BURST_COUNT_W-1:0] continuation_burst_beats;
    logic continuation_valid;

    logic [12:0] first_bytes_to_4k;
    logic [BURST_COUNT_W-1:0] first_boundary_beats;
    logic [BURST_COUNT_W-1:0] first_remaining_limited;
    logic [BURST_COUNT_W-1:0] first_boundary_beats_q;
    logic [BURST_COUNT_W-1:0] first_remaining_limited_q;
    logic [BURST_COUNT_W-1:0] first_burst_beats;
    logic [7:0] first_burst_len_c;
    logic [7:0] continuation_burst_len_c;

    // Power-of-two ordered response-descriptor ring.  Only the head entry is
    // decremented by R handshakes.  AR may push the tail concurrently with an
    // RLAST pop because AR only issues when the ring is not full; head and
    // tail therefore select different registers whenever an R beat can fire.
    // Truncating the pointer increment wraps exactly at supported depths.
    logic [BURST_COUNT_W-1:0] response_beats_q [0:MAX_OUTSTANDING_BURSTS-1];
    logic [RESPONSE_PTR_W-1:0] response_head_q;
    logic [RESPONSE_PTR_W-1:0] response_tail_q;
    logic [OUTSTANDING_COUNT_W-1:0] outstanding_count_q;
    logic [BURST_COUNT_W-1:0] head_beats_remaining;

    logic [COUNT_W-1:0] unreceived_beats_q;
    logic [COUNT_W-1:0] beat_index_q;
    logic command_error_q;
    logic r_active_q;
    logic r_active_ar_done_q;
    logic r_next_valid_q;
    logic r_next_ar_done_q;
    logic [COUNT_W-1:0] r_next_beats_q;

    logic cmd_fire;
    logic ar_fire;
    logic cmd_last_ar_fire;
    logic r_fire;
    logic burst_pop;
    logic expected_rlast;
    logic rlast_mismatch;
    logic response_error_event;
    logic stray_response_event;
    logic response_fault_event;
    logic logical_last_fire;
    logic normal_complete_fire;
    logic ar_offer_stalled_q;

    assign busy = (state != T_IDLE) || r_active_q || r_next_valid_q;
    assign cmd_ready = rst_n && !clear && (state == T_IDLE) &&
                       !r_next_valid_q && !fault;
    assign cmd_fire = cmd_valid && cmd_ready;

    generate
        if (AXI_ADDR_W < 64) begin : g_two_check_addr_width
            assign command_addr_fits =
                (command_addr_q[63:AXI_ADDR_W] == 0);
        end else begin : g_two_full_addr_width
            assign command_addr_fits = 1'b1;
        end
    endgenerate
    assign command_range_fits =
        (command_end_exclusive_q <= AXI_ADDRESS_LIMIT);
    assign command_geometry_ok =
        (command_beats_q != 0) &&
        (command_addr_q[2:0] == 0) &&
        command_addr_fits && command_range_fits;

    assign first_bytes_to_4k =
        13'd4096 - {1'b0, issue_addr_q[11:0]};
    assign first_boundary_beats =
        BURST_COUNT_W'(first_bytes_to_4k >> 3);
    assign first_remaining_limited =
        (unissued_beats_q > COUNT_W'(MAX_BURST_BEATS)) ?
        MAX_BURST : BURST_COUNT_W'(unissued_beats_q);
    assign first_burst_beats =
        (first_remaining_limited_q > first_boundary_beats_q) ?
        first_boundary_beats_q : first_remaining_limited_q;
    assign first_burst_len_c =
        (first_remaining_limited_q > first_boundary_beats_q) ?
        8'(first_boundary_beats_q - 1'b1) : 8'(first_remaining_limited_q - 1'b1);

    assign continuation_addr = issue_addr_q +
        AXI_ADDR_W'(issue_beats_q * 8);
    assign continuation_remaining = unissued_beats_q -
        COUNT_W'(issue_beats_q);
    assign continuation_bytes_to_4k =
        13'd4096 - {1'b0, continuation_addr[11:0]};
    assign continuation_boundary_beats =
        BURST_COUNT_W'(continuation_bytes_to_4k >> 3);
    assign continuation_remaining_limited =
        (continuation_remaining > COUNT_W'(MAX_BURST_BEATS)) ?
        MAX_BURST : BURST_COUNT_W'(continuation_remaining);
    assign continuation_burst_beats =
        (continuation_remaining_limited > continuation_boundary_beats) ?
        continuation_boundary_beats : continuation_remaining_limited;
    wire [7:0] continuation_boundary_len_c =
        8'(continuation_boundary_beats - 1'b1);
    wire [7:0] continuation_rem_len_c =
        (continuation_remaining > COUNT_W'(MAX_BURST_BEATS)) ?
        8'(MAX_BURST_BEATS - 1) : 8'(continuation_remaining - 1'b1);
    assign continuation_burst_len_c =
        (continuation_remaining_limited > continuation_boundary_beats) ?
        continuation_boundary_len_c : continuation_rem_len_c;
    wire continuation_has_remaining_c =
        (unissued_beats_q != COUNT_W'(issue_beats_q));
    wire continuation_has_4k_beats_c =
        (continuation_bytes_to_4k[12:3] != 10'd0);
    assign continuation_valid =
        continuation_has_remaining_c && continuation_has_4k_beats_c;

    assign m_axi_araddr = issue_addr_q;
    assign m_axi_arlen = issue_len_q;
    assign m_axi_arsize = 3'd3;
    assign m_axi_arburst = 2'b01;
    // Deliberately do not borrow a slot from a same-cycle RLAST.  Refilling on
    // the following cycle keeps RREADY/RLAST out of the ARVALID timing cone;
    // the other already-outstanding bursts cover this one-cycle register cut.
    assign m_axi_arvalid = rst_n && issue_valid_q &&
        (outstanding_count_q < RESPONSE_DEPTH) &&
        ((state == T_RUN) ||
         ((state == T_FAULT_DRAIN) && ar_offer_stalled_q));
    assign ar_fire = m_axi_arvalid && m_axi_arready;
    assign cmd_last_ar_fire = (state == T_RUN) && ar_fire &&
        !response_fault_event && !continuation_valid;

    assign head_beats_remaining = response_beats_q[response_head_q];
    assign beat_valid = r_active_q && !done && !fault &&
        (outstanding_count_q != 0) && m_axi_rvalid;
    assign beat_data = m_axi_rdata;
    assign beat_last = (unreceived_beats_q == COUNT_W'(1));
    assign beat_index = beat_index_q;
    assign beat_error = (m_axi_rresp != 2'b00);
    assign m_axi_rready = (outstanding_count_q != 0) &&
        ((r_active_q && !done && !fault && beat_ready) ||
         (state == T_FAULT_DRAIN));
    assign r_fire = m_axi_rvalid && m_axi_rready;
    assign burst_pop = r_fire && m_axi_rlast;
    assign expected_rlast = (outstanding_count_q != 0) &&
        (head_beats_remaining == BURST_COUNT_W'(1));
    assign rlast_mismatch = r_fire &&
        (m_axi_rlast != expected_rlast);
    assign response_error_event = r_fire && (m_axi_rresp != 2'b00);
    assign stray_response_event = m_axi_rvalid &&
        (outstanding_count_q == 0);
    assign response_fault_event = rlast_mismatch || response_error_event ||
        stray_response_event;
    assign logical_last_fire = r_fire &&
        (unreceived_beats_q == COUNT_W'(1));
    assign normal_complete_fire = r_active_q && r_active_ar_done_q &&
        logical_last_fire && expected_rlast && m_axi_rlast &&
        !command_error_q && !response_error_event && !rlast_mismatch;

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n || clear) begin
            state <= T_IDLE;
            command_addr_q <= '0;
            command_beats_q <= '0;
            command_end_exclusive_q <= '0;
            issue_valid_q <= 1'b0;
            ar_offer_stalled_q <= 1'b0;
            issue_addr_q <= '0;
            issue_len_q <= '0;
            issue_beats_q <= '0;
            first_boundary_beats_q <= '0;
            first_remaining_limited_q <= '0;
            unissued_beats_q <= '0;
            for (integer i = 0; i < MAX_OUTSTANDING_BURSTS; i = i + 1)
                response_beats_q[i] <= '0;
            response_head_q <= '0;
            response_tail_q <= '0;
            outstanding_count_q <= '0;
            unreceived_beats_q <= '0;
            beat_index_q <= '0;
            command_error_q <= 1'b0;
            r_active_q <= 1'b0;
            r_active_ar_done_q <= 1'b0;
            r_next_valid_q <= 1'b0;
            r_next_ar_done_q <= 1'b0;
            r_next_beats_q <= '0;
            done <= 1'b0;
            fault <= 1'b0;
            commands_accepted <= 64'd0;
            bursts_issued <= 64'd0;
            beats_forwarded <= 64'd0;
            output_backpressure_cycles <= 64'd0;
            descriptor_plan_cycles <= 64'd0;
        end else begin
            if (ar_fire)
                ar_offer_stalled_q <= 1'b0;
            else if (m_axi_arvalid && !m_axi_arready)
                ar_offer_stalled_q <= 1'b1;

            if (beat_valid && !beat_ready)
                output_backpressure_cycles <=
                    output_backpressure_cycles + 64'd1;

            // Ordered response-metadata ring updates.  Same-cycle push/pop is
            // legal for every nonempty, nonfull ring; head and tail address
            // different entries and the count remains unchanged.
            unique case ({ar_fire, burst_pop})
                2'b10: begin
                    response_beats_q[response_tail_q] <= issue_beats_q;
                    response_tail_q <= response_tail_q + 1'b1;
                    outstanding_count_q <= outstanding_count_q + 1'b1;
                end
                2'b01: begin
                    response_head_q <= response_head_q + 1'b1;
                    outstanding_count_q <= outstanding_count_q - 1'b1;
                end
                2'b11: begin
                    response_beats_q[response_tail_q] <= issue_beats_q;
                    response_head_q <= response_head_q + 1'b1;
                    response_tail_q <= response_tail_q + 1'b1;
                    outstanding_count_q <= outstanding_count_q;
                end
                default: outstanding_count_q <= outstanding_count_q;
            endcase
            if (r_fire && !m_axi_rlast &&
                (head_beats_remaining != 0)) begin
                response_beats_q[response_head_q] <=
                    head_beats_remaining - 1'b1;
            end

            if (ar_fire) begin
                bursts_issued <= bursts_issued + 64'd1;
                unissued_beats_q <= continuation_remaining;
                // Payload is qualified exclusively by issue_valid_q; keep
                // continuation_valid out of the 49-bit payload CE cone.
                issue_addr_q <= continuation_addr;
                issue_beats_q <= continuation_burst_beats;
                issue_len_q <= continuation_burst_len_c;
                // A descriptor already presented to AXI is never withdrawn.
                // On a registered response fault, this handshake may coincide
                // with the fault beat; no further continuation is planned.
                if ((state == T_RUN) && !response_fault_event &&
                    continuation_valid) begin
                    issue_valid_q <= 1'b1;
                    descriptor_plan_cycles <=
                        descriptor_plan_cycles + 64'd1;
                end else begin
                    issue_valid_q <= 1'b0;
                    if (response_fault_event ||
                        (state == T_FAULT_DRAIN))
                        unissued_beats_q <= '0;
                end
            end

            if (r_fire && r_active_q && !done && !fault &&
                (state != T_FAULT_DRAIN)) begin
                beats_forwarded <= beats_forwarded + 64'd1;
                if (unreceived_beats_q != 0)
                    unreceived_beats_q <= unreceived_beats_q - 1'b1;
                beat_index_q <= beat_index_q + 1'b1;
                if (m_axi_rresp != 2'b00)
                    command_error_q <= 1'b1;
            end

            if (response_fault_event) begin
                fault <= 1'b1;
                command_error_q <= 1'b1;
                state <= T_FAULT_DRAIN;
                r_active_q <= 1'b0;
                r_active_ar_done_q <= 1'b0;
                r_next_valid_q <= 1'b0;
                r_next_ar_done_q <= 1'b0;
                unissued_beats_q <= '0;
                // Keep only an AR offer that AXI has already observed
                // stalled.  A planned descriptor hidden behind a full window
                // has not been presented and is canceled at fail-stop entry.
                if (!(m_axi_arvalid && !m_axi_arready)) begin
                    issue_valid_q <= 1'b0;
                    ar_offer_stalled_q <= 1'b0;
                end
            end else begin
              if (cmd_last_ar_fire) begin
                  if (r_next_valid_q)
                      r_next_ar_done_q <= 1'b1;
                  else
                      r_active_ar_done_q <= 1'b1;
              end

              if (normal_complete_fire) begin
                  done <= 1'b1;
                  if (r_next_valid_q) begin
                      r_active_q <= 1'b1;
                      r_active_ar_done_q <=
                          cmd_last_ar_fire ? 1'b1 : r_next_ar_done_q;
                      r_next_valid_q <= 1'b0;
                      r_next_ar_done_q <= 1'b0;
                      unreceived_beats_q <= r_next_beats_q;
                      beat_index_q <= '0;
                      command_error_q <= 1'b0;
                  end else begin
                      r_active_q <= 1'b0;
                      r_active_ar_done_q <= 1'b0;
                  end
              end

              unique case (state)
                T_IDLE: begin
                    if (cmd_fire) begin
                        command_addr_q <= cmd_addr;
                        command_beats_q <= cmd_beats;
                        state <= T_CMD_RANGE;
                    end
                end

                T_CMD_RANGE: begin
                    command_end_exclusive_q <= {1'b0, command_addr_q} +
                        (65'(command_beats_q) << 3);
                    state <= T_CMD_CHECK;
                end

                T_CMD_CHECK: begin
                    if (!command_geometry_ok) begin
                        fault <= 1'b1;
                        command_error_q <= 1'b1;
                        r_active_q <= 1'b0;
                        r_active_ar_done_q <= 1'b0;
                        r_next_valid_q <= 1'b0;
                        r_next_ar_done_q <= 1'b0;
                        state <= ((outstanding_count_q != 0) &&
                                  !((outstanding_count_q == 1) && burst_pop)) ?
                                 T_FAULT_DRAIN : T_FAULT;
                    end else begin
                        issue_addr_q <= command_addr_q[AXI_ADDR_W-1:0];
                        unissued_beats_q <= command_beats_q;
                        first_boundary_beats_q <=
                            BURST_COUNT_W'((13'd4096 - {1'b0, command_addr_q[11:0]}) >> 3);
                        first_remaining_limited_q <=
                            (command_beats_q > COUNT_W'(MAX_BURST_BEATS)) ?
                            MAX_BURST : BURST_COUNT_W'(command_beats_q);
                        commands_accepted <= commands_accepted + 64'd1;
                        state <= T_PLAN_FIRST;
                        if (!r_active_q || normal_complete_fire) begin
                            r_active_q <= 1'b1;
                            r_active_ar_done_q <= 1'b0;
                            r_next_valid_q <= 1'b0;
                            r_next_ar_done_q <= 1'b0;
                            unreceived_beats_q <= command_beats_q;
                            beat_index_q <= '0;
                            command_error_q <= 1'b0;
                        end else begin
                            r_next_valid_q <= 1'b1;
                            r_next_ar_done_q <= 1'b0;
                            r_next_beats_q <= command_beats_q;
                        end
                    end
                end

                T_PLAN_FIRST: begin
                    descriptor_plan_cycles <=
                        descriptor_plan_cycles + 64'd1;
                    // Payload is guarded by issue_valid_q; capture unconditionally
                    // in T_PLAN_FIRST so first_burst_beats stays off the 18-bit CE.
                    issue_beats_q <= first_burst_beats;
                    issue_len_q <= first_burst_len_c;
                    if ((unissued_beats_q == 0) ||
                        (first_boundary_beats_q == 0)) begin
                        fault <= 1'b1;
                        command_error_q <= 1'b1;
                        r_active_q <= 1'b0;
                        r_active_ar_done_q <= 1'b0;
                        r_next_valid_q <= 1'b0;
                        r_next_ar_done_q <= 1'b0;
                        unissued_beats_q <= '0;
                        state <= ((outstanding_count_q != 0) &&
                                  !((outstanding_count_q == 1) && burst_pop)) ?
                                 T_FAULT_DRAIN : T_FAULT;
                    end else begin
                        issue_valid_q <= 1'b1;
                        state <= T_RUN;
                    end
                end

                T_RUN: begin
                    if (cmd_last_ar_fire)
                        state <= T_IDLE;
                end

                T_FAULT_DRAIN: begin
                    // Only a descriptor whose ARVALID was already observed
                    // stalled is allowed to handshake.  Accepted responses
                    // drain with RREADY high and are never forwarded upstream.
                    if ((outstanding_count_q == 0) && !issue_valid_q)
                        state <= T_FAULT;
                end

                default: begin
                    state <= T_FAULT;
                    fault <= 1'b1;
                end
              endcase
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic held_ar_q;
    logic [AXI_ADDR_W-1:0] held_araddr_q;
    logic [7:0] held_arlen_q;
    logic held_r_q;
    logic [63:0] held_rdata_q;
    logic [1:0] held_rresp_q;
    logic held_rlast_q;
    logic [31:0] accepted_ar_count_q;
    logic [31:0] accepted_rlast_count_q;
    logic rlast_fault_due_q;

    initial begin
        if ((AXI_ADDR_W < 13) || (AXI_ADDR_W > 64))
            $fatal(1, "AXI64 depth-two reader bad AXI_ADDR_W");
        if ((MAX_BURST_BEATS < 1) || (MAX_BURST_BEATS > 256))
            $fatal(1, "AXI64 depth-two reader bad MAX_BURST_BEATS");
        if (COUNT_W < 9)
            $fatal(1, "AXI64 depth-two reader COUNT_W too narrow");
    end

    always_ff @(posedge clk) begin
        if (rst_n && clear &&
            !((!busy && !done) ||
              ((state == T_FAULT) &&
               (outstanding_count_q == 0) && !issue_valid_q &&
               !m_axi_rvalid)))
            $fatal(1, "AXI64_TWO_BURST_READER_CLEAR_WHILE_ACTIVE");
        if (!rst_n || clear) begin
            held_ar_q <= 1'b0;
            held_r_q <= 1'b0;
            accepted_ar_count_q <= 32'd0;
            accepted_rlast_count_q <= 32'd0;
            rlast_fault_due_q <= 1'b0;
        end else begin
            if (rlast_fault_due_q &&
                (!fault || ((state != T_FAULT_DRAIN) &&
                            (state != T_FAULT))))
                $fatal(1,
                    "AXI64 depth-two reader did not latch RLAST fault");
            rlast_fault_due_q <= rlast_mismatch;

            if (held_ar_q &&
                (!m_axi_arvalid || (m_axi_araddr != held_araddr_q) ||
                 (m_axi_arlen != held_arlen_q)))
                $fatal(1,
                    "AXI64 depth-two reader AR changed under backpressure");
            held_ar_q <= m_axi_arvalid && !m_axi_arready;
            held_araddr_q <= m_axi_araddr;
            held_arlen_q <= m_axi_arlen;

            if (held_r_q &&
                (!m_axi_rvalid || (m_axi_rdata != held_rdata_q) ||
                 (m_axi_rresp != held_rresp_q) ||
                 (m_axi_rlast != held_rlast_q)))
                $fatal(1,
                    "AXI64 depth-two reader R changed under backpressure");
            held_r_q <= m_axi_rvalid && !m_axi_rready;
            held_rdata_q <= m_axi_rdata;
            held_rresp_q <= m_axi_rresp;
            held_rlast_q <= m_axi_rlast;

            if (ar_fire)
                accepted_ar_count_q <= accepted_ar_count_q + 1'b1;
            if (burst_pop)
                accepted_rlast_count_q <=
                    accepted_rlast_count_q + 1'b1;

            if (outstanding_count_q > RESPONSE_DEPTH)
                $fatal(1,
                    "AXI64 depth-two reader outstanding count overflow");
            if (ar_fire && (outstanding_count_q >= RESPONSE_DEPTH))
                $fatal(1,
                    "AXI64 ordered reader accepted AR while response window full");
            if (r_fire && (outstanding_count_q == 0))
                $fatal(1,
                    "AXI64 depth-two reader accepted R without AR");
            if ((accepted_ar_count_q - accepted_rlast_count_q) !=
                outstanding_count_q)
                $fatal(1,
                    "AXI64 depth-two reader descriptor accounting mismatch");
            if (ar_fire &&
                (({1'b0, m_axi_araddr[11:0]} +
                  (({5'd0, m_axi_arlen} + 13'd1) << 3)) > 13'd4096))
                $fatal(1,
                    "AXI64 depth-two reader crossed 4KiB boundary");
            if (ar_fire &&
                (({1'b0, m_axi_arlen} + 9'd1) > MAX_BURST_BEATS))
                $fatal(1,
                    "AXI64 depth-two reader exceeded maximum burst");
            if (normal_complete_fire && !r_next_valid_q && (state == T_IDLE) &&
                ((outstanding_count_q != 1) || issue_valid_q ||
                 (unissued_beats_q != 0)))
                $fatal(1,
                    "AXI64 depth-two reader completed with queued work");
        end
    end
    // synthesis translate_on
`endif
endmodule

// Frozen depth-one implementation.  Keeping this as a complete generate-time
// alternative makes the default build cycle- and structure-compatible with the
// signed baseline instead of forcing the new queue logic into its control cone.
module v5_axi64_burst_stream_reader_single_impl #(
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer COUNT_W = 16
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic cmd_valid,
    output logic cmd_ready,
    input  logic [63:0] cmd_addr,
    input  logic [COUNT_W-1:0] cmd_beats,

    output logic beat_valid,
    input  logic beat_ready,
    output logic [63:0] beat_data,
    output logic beat_last,
    output logic [COUNT_W-1:0] beat_index,
    output logic beat_error,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] commands_accepted,
    output logic [63:0] bursts_issued,
    output logic [63:0] beats_forwarded,
    output logic [63:0] output_backpressure_cycles,
    output logic [63:0] descriptor_plan_cycles,

    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready
);
    // Ten bits are required to represent the 512 AXI64 beats from a 4 KiB
    // aligned address to the next boundary.
    localparam integer BURST_COUNT_W = 10;
    localparam logic [BURST_COUNT_W-1:0] MAX_BURST =
        BURST_COUNT_W'(MAX_BURST_BEATS);

    // A logical command is validated over two registered stages before burst
    // planning.  Keeping the 65-bit end-address adder and its range compare
    // out of the ready/valid handshake removes a 19-level command-control
    // path that otherwise left only 72 ps at 200 MHz on XC7Z035.
    typedef enum logic [2:0] {
        S_IDLE      = 3'd0,
        S_CMD_RANGE = 3'd1,
        S_CMD_CHECK = 3'd2,
        S_PLAN      = 3'd3,
        S_AR        = 3'd4,
        S_R         = 3'd5,
        S_FAULT     = 3'd7
    } state_t;
    (* fsm_encoding = "one_hot" *) state_t state;

    logic [AXI_ADDR_W-1:0] current_addr_q;
    logic [63:0] command_addr_q;
    logic [COUNT_W-1:0] command_beats_q;
    logic [64:0] command_end_exclusive_q;
    logic [AXI_ADDR_W-1:0] araddr_q;
    logic [7:0] arlen_q;
    logic [COUNT_W-1:0] remaining_beats_q;
    logic [COUNT_W-1:0] beat_index_q;
    logic [BURST_COUNT_W-1:0] burst_beats_q;
    logic [BURST_COUNT_W-1:0] burst_beat_index_q;
    logic continuation_preview_valid_q;
    logic [AXI_ADDR_W-1:0] continuation_preview_addr_q;
    logic [COUNT_W-1:0] continuation_preview_remaining_q;
    logic [BURST_COUNT_W-1:0] continuation_preview_burst_beats_q;
    logic [7:0] continuation_preview_arlen_q;
    logic response_error_q;

    logic cmd_fire;
    logic ar_fire;
    logic r_fire;
    logic expected_burst_last;
    logic [12:0] bytes_to_4k;
    logic [BURST_COUNT_W-1:0] boundary_beats;
    logic [BURST_COUNT_W-1:0] remaining_beats_limited;
    logic [BURST_COUNT_W-1:0] planned_burst_beats;
    logic continuation_candidate_needed;
    logic continuation_candidate_valid;
    logic [AXI_ADDR_W-1:0] continuation_candidate_addr;
    logic [COUNT_W-1:0] continuation_candidate_remaining;
    logic [12:0] continuation_candidate_bytes_to_4k;
    logic [BURST_COUNT_W-1:0] continuation_candidate_boundary_beats;
    logic [BURST_COUNT_W-1:0] continuation_candidate_remaining_limited;
    logic [BURST_COUNT_W-1:0] continuation_candidate_burst_beats;
    logic [7:0] continuation_candidate_arlen;
    logic command_geometry_ok;
    logic command_addr_fits;
    logic command_range_fits;
    localparam logic [64:0] AXI_ADDRESS_LIMIT =
        (65'd1 << AXI_ADDR_W);

    assign busy = (state != S_IDLE);
    assign cmd_ready = rst_n && !clear && (state == S_IDLE) && !fault;
    assign cmd_fire = cmd_valid && cmd_ready;

    generate
        if (AXI_ADDR_W < 64) begin : g_check_addr_width
            assign command_addr_fits =
                (command_addr_q[63:AXI_ADDR_W] == 0);
        end else begin : g_full_addr_width
            assign command_addr_fits = 1'b1;
        end
    endgenerate

    assign command_geometry_ok =
        (command_beats_q != 0) &&
        (command_addr_q[2:0] == 0) &&
        command_addr_fits && command_range_fits;
    // An exclusive end equal to 2^AXI_ADDR_W is legal; a larger value would
    // make current_addr_q wrap before the logical command completes.
    assign command_range_fits =
        (command_end_exclusive_q <= AXI_ADDRESS_LIMIT);

    assign bytes_to_4k = 13'd4096 - {1'b0, current_addr_q[11:0]};
    assign boundary_beats = BURST_COUNT_W'(bytes_to_4k >> 3);
    assign remaining_beats_limited =
        (remaining_beats_q > COUNT_W'(MAX_BURST_BEATS)) ?
        MAX_BURST : BURST_COUNT_W'(remaining_beats_q);
    assign planned_burst_beats =
        (remaining_beats_limited > boundary_beats) ?
        boundary_beats : remaining_beats_limited;

    // Continuation preview.  The next descriptor is planned from the current
    // burst-start geometry while S_AR is waiting, then certified and captured
    // on ar_fire.  The R channel therefore only selects registered preview
    // fields on the terminal beat; remaining_beats_q is no longer routed
    // through subtract/4 KiB/min logic into the timed AR descriptor mux.
    //
    // The reader remains one-outstanding: preview capture never asserts a new
    // ARVALID.  Accepted RLAST still advances directly to S_AR, so the next
    // cycle retains the continuation-fusion throughput of the prior design.
    assign continuation_candidate_needed =
        (remaining_beats_q > COUNT_W'(burst_beats_q));
    assign continuation_candidate_addr = araddr_q +
        AXI_ADDR_W'(burst_beats_q * 8);
    assign continuation_candidate_remaining = remaining_beats_q -
        COUNT_W'(burst_beats_q);
    assign continuation_candidate_bytes_to_4k =
        13'd4096 - {1'b0, continuation_candidate_addr[11:0]};
    assign continuation_candidate_boundary_beats =
        BURST_COUNT_W'(continuation_candidate_bytes_to_4k >> 3);
    assign continuation_candidate_remaining_limited =
        (continuation_candidate_remaining >
         COUNT_W'(MAX_BURST_BEATS)) ?
        MAX_BURST : BURST_COUNT_W'(continuation_candidate_remaining);
    assign continuation_candidate_burst_beats =
        (continuation_candidate_remaining_limited >
         continuation_candidate_boundary_beats) ?
        continuation_candidate_boundary_beats :
        continuation_candidate_remaining_limited;
    wire continuation_candidate_has_4k_beats_c =
        (continuation_candidate_bytes_to_4k[12:3] != 10'd0);
    assign continuation_candidate_valid =
        continuation_candidate_needed &&
        continuation_candidate_has_4k_beats_c;
    assign continuation_candidate_arlen =
        continuation_candidate_valid ?
        8'(continuation_candidate_burst_beats - 1'b1) : 8'd0;

    // The externally timed AR descriptor is fully registered.  Initial-burst
    // planning happens in S_PLAN; continuation planning is captured on the
    // preceding ar_fire.  S_AR only holds the selected descriptor until the
    // AXI handshake completes.
    assign m_axi_araddr = araddr_q;
    assign m_axi_arlen = arlen_q;
    assign m_axi_arsize = 3'd3;
    assign m_axi_arburst = 2'b01;
    assign m_axi_arvalid = (state == S_AR);
    assign ar_fire = m_axi_arvalid && m_axi_arready;

    assign beat_valid = (state == S_R) && m_axi_rvalid;
    assign beat_data = m_axi_rdata;
    assign beat_last = (remaining_beats_q == COUNT_W'(1));
    assign beat_index = beat_index_q;
    assign beat_error = (m_axi_rresp != 2'b00);
    assign m_axi_rready = (state == S_R) && beat_ready;
    assign r_fire = m_axi_rvalid && m_axi_rready;
    assign expected_burst_last =
        (burst_beat_index_q == burst_beats_q - 1'b1);

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n || clear) begin
            state <= S_IDLE;
            current_addr_q <= '0;
            command_addr_q <= '0;
            command_beats_q <= '0;
            command_end_exclusive_q <= '0;
            araddr_q <= '0;
            arlen_q <= '0;
            remaining_beats_q <= '0;
            beat_index_q <= '0;
            burst_beats_q <= '0;
            burst_beat_index_q <= '0;
            continuation_preview_valid_q <= 1'b0;
            continuation_preview_addr_q <= '0;
            continuation_preview_remaining_q <= '0;
            continuation_preview_burst_beats_q <= '0;
            continuation_preview_arlen_q <= '0;
            response_error_q <= 1'b0;
            done <= 1'b0;
            fault <= 1'b0;
            commands_accepted <= 64'd0;
            bursts_issued <= 64'd0;
            beats_forwarded <= 64'd0;
            output_backpressure_cycles <= 64'd0;
            descriptor_plan_cycles <= 64'd0;
        end else begin
            if (beat_valid && !beat_ready)
                output_backpressure_cycles <=
                    output_backpressure_cycles + 64'd1;

            unique case (state)
                S_IDLE: begin
                    if (cmd_fire) begin
                        command_addr_q <= cmd_addr;
                        command_beats_q <= cmd_beats;
                        state <= S_CMD_RANGE;
                    end
                end

                S_CMD_RANGE: begin
                    command_end_exclusive_q <= {1'b0, command_addr_q} +
                        (65'(command_beats_q) << 3);
                    state <= S_CMD_CHECK;
                end

                S_CMD_CHECK: begin
                    if (!command_geometry_ok) begin
                            fault <= 1'b1;
                            state <= S_FAULT;
                    end else begin
                        current_addr_q <=
                            command_addr_q[AXI_ADDR_W-1:0];
                        remaining_beats_q <= command_beats_q;
                        beat_index_q <= '0;
                        response_error_q <= 1'b0;
                        commands_accepted <= commands_accepted + 64'd1;
                        state <= S_PLAN;
                    end
                end

                S_PLAN: begin
                    descriptor_plan_cycles <= descriptor_plan_cycles + 64'd1;
                    if ((planned_burst_beats == 0) ||
                        (planned_burst_beats > MAX_BURST)) begin
                        fault <= 1'b1;
                        state <= S_FAULT;
                    end else begin
                        araddr_q <= current_addr_q;
                        arlen_q <= 8'(planned_burst_beats - 1'b1);
                        burst_beats_q <= planned_burst_beats;
                        burst_beat_index_q <= '0;
                        state <= S_AR;
                    end
                end

                S_AR: begin
                    if (ar_fire) begin
                        burst_beat_index_q <= '0;
                        response_error_q <= 1'b0;
                        continuation_preview_valid_q <=
                            continuation_candidate_valid;
                        continuation_preview_addr_q <=
                            continuation_candidate_addr;
                        continuation_preview_remaining_q <=
                            continuation_candidate_remaining;
                        continuation_preview_burst_beats_q <=
                            continuation_candidate_burst_beats;
                        continuation_preview_arlen_q <=
                            continuation_candidate_arlen;
                        if (continuation_candidate_needed)
                            descriptor_plan_cycles <=
                                descriptor_plan_cycles + 64'd1;
                        bursts_issued <= bursts_issued + 64'd1;
                        state <= S_R;
                    end
                end

                S_R: begin
                    if (r_fire) begin
                        beats_forwarded <= beats_forwarded + 64'd1;
                        response_error_q <= response_error_q || beat_error;

                        if (m_axi_rlast != expected_burst_last) begin
                            fault <= 1'b1;
                            state <= S_FAULT;
                        end else begin
                            remaining_beats_q <= remaining_beats_q - 1'b1;
                            beat_index_q <= beat_index_q + 1'b1;
                            if (expected_burst_last) begin
                                if (remaining_beats_q == COUNT_W'(1)) begin
                                    if (response_error_q || beat_error) begin
                                        fault <= 1'b1;
                                        state <= S_FAULT;
                                    end else begin
                                        done <= 1'b1;
                                        state <= S_IDLE;
                                    end
                                end else if (response_error_q || beat_error) begin
                                    fault <= 1'b1;
                                    state <= S_FAULT;
                                end else if (!continuation_preview_valid_q) begin
                                    fault <= 1'b1;
                                    state <= S_FAULT;
                                end else begin
                                    current_addr_q <=
                                        continuation_preview_addr_q;
                                    remaining_beats_q <=
                                        continuation_preview_remaining_q;
                                    araddr_q <= continuation_preview_addr_q;
                                    arlen_q <= continuation_preview_arlen_q;
                                    burst_beats_q <=
                                        continuation_preview_burst_beats_q;
                                    burst_beat_index_q <= '0;
                                    state <= S_AR;
                                end
                            end else begin
                                burst_beat_index_q <=
                                    burst_beat_index_q + 1'b1;
                            end
                        end
                    end
                end

                default: begin
                    state <= S_FAULT;
                    fault <= 1'b1;
                end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((AXI_ADDR_W < 13) || (AXI_ADDR_W > 64))
            $fatal(1, "AXI64 burst stream reader bad AXI_ADDR_W");
        if ((MAX_BURST_BEATS < 1) || (MAX_BURST_BEATS > 256))
            $fatal(1, "AXI64 burst stream reader bad MAX_BURST_BEATS");
        if (COUNT_W < 9)
            $fatal(1, "AXI64 burst stream reader COUNT_W too narrow");
    end

    logic held_ar_q;
    logic [AXI_ADDR_W-1:0] held_araddr_q;
    logic [7:0] held_arlen_q;
    logic held_r_q;
    logic [63:0] held_rdata_q;
    logic held_rlast_q;
    logic [1:0] held_rresp_q;
    logic preview_certificate_armed_q;
    logic preview_certificate_valid_q;
    logic [AXI_ADDR_W-1:0] preview_certificate_addr_q;
    logic [COUNT_W-1:0] preview_certificate_remaining_q;
    logic [BURST_COUNT_W-1:0] preview_certificate_burst_beats_q;
    logic [7:0] preview_certificate_arlen_q;
    logic terminal_preview_use_pending_q;
    logic [AXI_ADDR_W-1:0] terminal_preview_addr_q;
    logic [BURST_COUNT_W-1:0] terminal_preview_burst_beats_q;
    logic [7:0] terminal_preview_arlen_q;

    always_ff @(posedge clk) begin
        if (rst_n && clear && (state != S_IDLE))
            $fatal(1, "AXI64_BURST_READER_CLEAR_WHILE_OUTSTANDING");
        if (!rst_n || clear) begin
            held_ar_q <= 1'b0;
            held_araddr_q <= '0;
            held_arlen_q <= '0;
            held_r_q <= 1'b0;
            held_rdata_q <= '0;
            held_rlast_q <= 1'b0;
            held_rresp_q <= '0;
            preview_certificate_armed_q <= 1'b0;
            preview_certificate_valid_q <= 1'b0;
            preview_certificate_addr_q <= '0;
            preview_certificate_remaining_q <= '0;
            preview_certificate_burst_beats_q <= '0;
            preview_certificate_arlen_q <= '0;
            terminal_preview_use_pending_q <= 1'b0;
            terminal_preview_addr_q <= '0;
            terminal_preview_burst_beats_q <= '0;
            terminal_preview_arlen_q <= '0;
        end else begin
            if (terminal_preview_use_pending_q &&
                ((state != S_AR) || !m_axi_arvalid ||
                 (m_axi_araddr != terminal_preview_addr_q) ||
                 (m_axi_arlen != terminal_preview_arlen_q) ||
                 (burst_beats_q != terminal_preview_burst_beats_q)))
                $fatal(1,
                    "AXI64 burst stream terminal did not load preview");
            terminal_preview_use_pending_q <= 1'b0;

            if (held_ar_q &&
                (!m_axi_arvalid || (m_axi_araddr != held_araddr_q) ||
                 (m_axi_arlen != held_arlen_q)))
                $fatal(1, "AXI64 burst stream AR changed under backpressure");
            held_ar_q <= m_axi_arvalid && !m_axi_arready;
            held_araddr_q <= m_axi_araddr;
            held_arlen_q <= m_axi_arlen;

            if (held_r_q &&
                (!m_axi_rvalid || (m_axi_rdata != held_rdata_q) ||
                 (m_axi_rlast != held_rlast_q) ||
                 (m_axi_rresp != held_rresp_q)))
                $fatal(1, "AXI64 burst stream R changed under backpressure");
            held_r_q <= m_axi_rvalid && !m_axi_rready;
            held_rdata_q <= m_axi_rdata;
            held_rlast_q <= m_axi_rlast;
            held_rresp_q <= m_axi_rresp;

            if ((state == S_R) && preview_certificate_armed_q &&
                ((continuation_preview_valid_q !=
                  preview_certificate_valid_q) ||
                 (continuation_preview_addr_q !=
                  preview_certificate_addr_q) ||
                 (continuation_preview_remaining_q !=
                  preview_certificate_remaining_q) ||
                 (continuation_preview_burst_beats_q !=
                  preview_certificate_burst_beats_q) ||
                 (continuation_preview_arlen_q !=
                  preview_certificate_arlen_q)))
                $fatal(1,
                    "AXI64 burst stream preview changed while R outstanding");

            if (ar_fire) begin
                preview_certificate_armed_q <= 1'b1;
                preview_certificate_valid_q <=
                    continuation_candidate_valid;
                preview_certificate_addr_q <=
                    continuation_candidate_addr;
                preview_certificate_remaining_q <=
                    continuation_candidate_remaining;
                preview_certificate_burst_beats_q <=
                    continuation_candidate_burst_beats;
                preview_certificate_arlen_q <=
                    continuation_candidate_arlen;

                if (continuation_candidate_needed &&
                    !continuation_candidate_valid)
                    $fatal(1,
                        "AXI64 burst stream continuation preview invalid");
                if (continuation_candidate_needed &&
                    ((continuation_candidate_addr[2:0] != 0) ||
                     (continuation_candidate_remaining == 0) ||
                     (COUNT_W'(continuation_candidate_burst_beats) >
                      continuation_candidate_remaining) ||
                     (({1'b0, continuation_candidate_addr[11:0]} +
                       ({3'd0, continuation_candidate_burst_beats} << 3)) >
                      13'd4096)))
                    $fatal(1,
                        "AXI64 burst stream continuation preview geometry");
            end

            // Arm the next-cycle descriptor-use certificate only when the
            // main FSM takes its successful continuation branch.  A response
            // error deliberately drains the accepted burst and enters
            // S_FAULT at RLAST, so no continuation AR is legal in that case.
            if (r_fire && m_axi_rlast && expected_burst_last &&
                (remaining_beats_q != COUNT_W'(1)) &&
                !(response_error_q || beat_error)) begin
                if (!continuation_preview_valid_q ||
                    !preview_certificate_armed_q ||
                    !preview_certificate_valid_q)
                    $fatal(1,
                        "AXI64 burst stream terminal preview certificate missing");
                if ((continuation_preview_addr_q !=
                     (araddr_q + AXI_ADDR_W'(burst_beats_q * 8))) ||
                    (continuation_preview_remaining_q !=
                     (remaining_beats_q - 1'b1)) ||
                    (continuation_preview_arlen_q !=
                     8'(continuation_preview_burst_beats_q - 1'b1)) ||
                    (continuation_preview_burst_beats_q == 0) ||
                    (continuation_preview_burst_beats_q > MAX_BURST) ||
                    (COUNT_W'(continuation_preview_burst_beats_q) >
                     continuation_preview_remaining_q) ||
                    (({1'b0, continuation_preview_addr_q[11:0]} +
                      ({3'd0, continuation_preview_burst_beats_q} << 3)) >
                     13'd4096))
                    $fatal(1,
                        "AXI64 burst stream terminal preview certificate mismatch");

                terminal_preview_use_pending_q <= 1'b1;
                terminal_preview_addr_q <= continuation_preview_addr_q;
                terminal_preview_burst_beats_q <=
                    continuation_preview_burst_beats_q;
                terminal_preview_arlen_q <= continuation_preview_arlen_q;
            end

            if (ar_fire &&
                (({1'b0, m_axi_araddr[11:0]} +
                  (({5'd0, m_axi_arlen} + 13'd1) << 3)) > 13'd4096))
                $fatal(1, "AXI64 burst stream crossed 4KiB boundary");
            if (ar_fire &&
                (({1'b0, m_axi_arlen} + 9'd1) > MAX_BURST_BEATS))
                $fatal(1, "AXI64 burst stream exceeded maximum burst");
            if (r_fire && (m_axi_rlast != expected_burst_last))
                $fatal(1, "AXI64 burst stream RLAST mismatch");
        end
    end
    // synthesis translate_on
`endif
endmodule
