`timescale 1ns/1ps

// Phase-static two-client AXI4 read-channel owner.
//
// The legacy 512-bit record adapter and the compact AXI64 burst reader share
// one physical HP read port.  Ownership may change only at a transaction-free
// boundary supplied by the enclosing pipeline.  Up to MAX_OUTSTANDING ordered
// bursts from one phase owner may be in flight.  The owner and response route
// remain locked until every accepted burst retires through RLAST.  The
// inactive client observes neither ARREADY nor RVALID.  The production HP0
// path uses one fixed AXI ID, so responses for these requests are ordered.
module v5_axi64_read_phase_owner_mux #(
    parameter integer AXI_ADDR_W = 32,
    parameter integer ENABLE_TELEMETRY = 1,
    // Simulation environments may legally exercise an AR/R response in one
    // cycle.  The Zynq HP0 production path is registered and disables this
    // bypass so downstream RREADY/fault logic cannot feed combinationally
    // through ARREADY into the enclosing level-1 arbiter.
    parameter integer ENABLE_ZERO_LATENCY_RESPONSE = 1,
    // Ordered same-owner window: one, two, four, or eight bursts.
    parameter integer MAX_OUTSTANDING = 1
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    output logic clear_ready,

    input  logic compact_owner_req,
    input  logic legacy_release_safe,
    input  logic compact_release_safe,
    output logic owner_compact,
    output logic compact_owner_grant,
    output logic switch_pending,
    output logic transaction_outstanding,
    output logic fault,

    output logic [63:0] owner_switches,
    output logic [63:0] owner_wait_cycles,
    output logic [63:0] ar_transactions,
    output logic [63:0] r_beats,
    output logic [63:0] response_errors,

    input  logic [AXI_ADDR_W-1:0] legacy_araddr,
    input  logic [7:0] legacy_arlen,
    input  logic [2:0] legacy_arsize,
    input  logic [1:0] legacy_arburst,
    input  logic legacy_arvalid,
    output logic legacy_arready,
    output logic [63:0] legacy_rdata,
    output logic [1:0] legacy_rresp,
    output logic legacy_rvalid,
    output logic legacy_rlast,
    input  logic legacy_rready,

    input  logic [AXI_ADDR_W-1:0] compact_araddr,
    input  logic [7:0] compact_arlen,
    input  logic [2:0] compact_arsize,
    input  logic [1:0] compact_arburst,
    input  logic compact_arvalid,
    output logic compact_arready,
    output logic [63:0] compact_rdata,
    output logic [1:0] compact_rresp,
    output logic compact_rvalid,
    output logic compact_rlast,
    input  logic compact_rready,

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
    logic owner_compact_q;
    logic transaction_owner_q;
    localparam integer OUTSTANDING_COUNT_W = $clog2(MAX_OUTSTANDING + 1);
    logic [OUTSTANDING_COUNT_W-1:0] outstanding_count_q;
    logic ar_offer_stalled_q;
    logic fault_q;

    logic selected_arvalid;
    logic issue_window;
    logic selected_rready;
    logic response_owner;
    logic response_context;
    logic ar_fire;
    logic r_fire;
    logic rlast_fire;
    logic switch_to_compact;
    logic switch_to_legacy;

    assign owner_compact = owner_compact_q;
    assign compact_owner_grant = owner_compact_q;
    assign transaction_outstanding = (outstanding_count_q != 0);
    assign switch_pending = compact_owner_req != owner_compact_q;
    assign fault = fault_q;

    assign selected_arvalid = owner_compact_q ?
                              compact_arvalid : legacy_arvalid;
    assign m_axi_araddr = owner_compact_q ? compact_araddr : legacy_araddr;
    assign m_axi_arlen = owner_compact_q ? compact_arlen : legacy_arlen;
    assign m_axi_arsize = owner_compact_q ? compact_arsize : legacy_arsize;
    assign m_axi_arburst = owner_compact_q ?
                           compact_arburst : legacy_arburst;
    // Once a phase switch is requested, stop filling the old owner's window
    // and drain it.  At an idle boundary the historical rule still applies:
    // a live old-owner AR must retire before ownership can change.
    // Once VALID has been presented under backpressure it is grandfathered
    // through a later owner request or fault.  AXI forbids withdrawing that
    // offer before its handshake; no new offer is admitted after the window
    // closes.
    assign issue_window = ar_offer_stalled_q ||
        (!fault_q && (outstanding_count_q < MAX_OUTSTANDING) &&
         !((outstanding_count_q != 0) && switch_pending));
    assign m_axi_arvalid = selected_arvalid && issue_window;

    assign legacy_arready = !owner_compact_q && issue_window &&
                            m_axi_arready;
    assign compact_arready = owner_compact_q && issue_window &&
                             m_axi_arready;
    assign ar_fire = m_axi_arvalid && m_axi_arready;

    // A zero-latency test model may return the first/last beat in the same
    // cycle as AR acceptance.  Before the outstanding register is set, the
    // current phase owner is therefore the response owner.
    assign response_owner = (outstanding_count_q != 0) ?
                            transaction_owner_q : owner_compact_q;
    assign response_context = (outstanding_count_q != 0) ||
        ((ENABLE_ZERO_LATENCY_RESPONSE != 0) && ar_fire);
    assign selected_rready = response_owner ?
                             compact_rready : legacy_rready;
    assign m_axi_rready = response_context && !fault_q && selected_rready;
    assign r_fire = m_axi_rvalid && m_axi_rready;
    assign rlast_fire = r_fire && m_axi_rlast;

    assign legacy_rdata = m_axi_rdata;
    assign legacy_rresp = m_axi_rresp;
    assign legacy_rlast = m_axi_rlast;
    assign legacy_rvalid = m_axi_rvalid && response_context &&
                           !response_owner && !fault_q;
    assign compact_rdata = m_axi_rdata;
    assign compact_rresp = m_axi_rresp;
    assign compact_rlast = m_axi_rlast;
    assign compact_rvalid = m_axi_rvalid && response_context &&
                            response_owner && !fault_q;

    assign switch_to_compact = !owner_compact_q && compact_owner_req &&
        (outstanding_count_q == 0) && legacy_release_safe && !legacy_arvalid &&
        !m_axi_rvalid && !fault_q;
    assign switch_to_legacy = owner_compact_q && !compact_owner_req &&
        (outstanding_count_q == 0) && compact_release_safe && !compact_arvalid &&
        !m_axi_rvalid && !fault_q;

    assign clear_ready = !owner_compact_q && !compact_owner_req &&
        (outstanding_count_q == 0) && legacy_release_safe &&
        compact_release_safe &&
        !legacy_arvalid && !compact_arvalid && !m_axi_rvalid;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            owner_compact_q <= 1'b0;
            transaction_owner_q <= 1'b0;
            outstanding_count_q <= '0;
            ar_offer_stalled_q <= 1'b0;
            fault_q <= 1'b0;
        end else if (clear) begin
            if (!clear_ready) begin
                fault_q <= 1'b1;
            end else begin
                owner_compact_q <= 1'b0;
                transaction_owner_q <= 1'b0;
                outstanding_count_q <= '0;
                ar_offer_stalled_q <= 1'b0;
                fault_q <= 1'b0;
            end
        end else begin
            if (switch_to_compact || switch_to_legacy) begin
                owner_compact_q <= switch_to_compact;
            end

            if (ar_fire) begin
                transaction_owner_q <= owner_compact_q;
                ar_offer_stalled_q <= 1'b0;
            end else if (m_axi_arvalid && !m_axi_arready) begin
                ar_offer_stalled_q <= 1'b1;
            end

            unique case ({ar_fire, rlast_fire})
                2'b10: outstanding_count_q <= outstanding_count_q + 1'b1;
                2'b01: outstanding_count_q <= outstanding_count_q - 1'b1;
                2'b11: outstanding_count_q <= outstanding_count_q;
                default: outstanding_count_q <= outstanding_count_q;
            endcase

            if ((m_axi_rvalid && !response_context) ||
                (r_fire && m_axi_rlast && !response_context))
                fault_q <= 1'b1;
        end
    end

    // Telemetry is intentionally isolated from the owner and AXI protocol
    // state.  Production builds that do not consume these counters can set
    // ENABLE_TELEMETRY=0; the constant branch removes all five 64-bit adders
    // while leaving owner handoff, outstanding tracking and sticky-fault
    // behavior bit-identical.
    generate
        if (ENABLE_TELEMETRY != 0) begin : g_telemetry
            always_ff @(posedge clk) begin
                if (!rst_n) begin
                    owner_switches <= 64'd0;
                    owner_wait_cycles <= 64'd0;
                    ar_transactions <= 64'd0;
                    r_beats <= 64'd0;
                    response_errors <= 64'd0;
                end else if (clear) begin
                    if (clear_ready) begin
                        owner_switches <= 64'd0;
                        owner_wait_cycles <= 64'd0;
                        ar_transactions <= 64'd0;
                        r_beats <= 64'd0;
                        response_errors <= 64'd0;
                    end
                end else begin
                    if (switch_pending)
                        owner_wait_cycles <= owner_wait_cycles + 64'd1;
                    if (switch_to_compact || switch_to_legacy)
                        owner_switches <= owner_switches + 64'd1;
                    if (ar_fire)
                        ar_transactions <= ar_transactions + 64'd1;
                    if (r_fire) begin
                        r_beats <= r_beats + 64'd1;
                        if (m_axi_rresp != 2'b00)
                            response_errors <= response_errors + 64'd1;
                    end
                end
            end
        end else begin : g_no_telemetry
            always_comb begin
                owner_switches = 64'd0;
                owner_wait_cycles = 64'd0;
                ar_transactions = 64'd0;
                r_beats = 64'd0;
                response_errors = 64'd0;
            end
        end
    endgenerate

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic owner_compact_prev_q;
    logic outstanding_prev_q;
    logic ar_stalled_q;
    logic [AXI_ADDR_W-1:0] held_araddr_q;
    logic [7:0] held_arlen_q;
    logic [2:0] held_arsize_q;
    logic [1:0] held_arburst_q;

    initial begin
        if (AXI_ADDR_W < 12)
            $fatal(1, "AXI64_PHASE_OWNER_ADDR_WIDTH_TOO_SMALL");
        if ((ENABLE_TELEMETRY != 0) && (ENABLE_TELEMETRY != 1))
            $fatal(1, "AXI64_PHASE_OWNER_TELEMETRY_PARAMETER");
        if ((ENABLE_ZERO_LATENCY_RESPONSE != 0) &&
            (ENABLE_ZERO_LATENCY_RESPONSE != 1))
            $fatal(1, "AXI64_PHASE_OWNER_ZERO_LATENCY_PARAMETER");
        if ((MAX_OUTSTANDING != 1) && (MAX_OUTSTANDING != 2) &&
            (MAX_OUTSTANDING != 4) && (MAX_OUTSTANDING != 8))
            $fatal(1, "AXI64_PHASE_OWNER_MAX_OUTSTANDING_PARAMETER");
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            owner_compact_prev_q <= 1'b0;
            outstanding_prev_q <= 1'b0;
            ar_stalled_q <= 1'b0;
            held_araddr_q <= '0;
            held_arlen_q <= '0;
            held_arsize_q <= '0;
            held_arburst_q <= '0;
        end else begin
            if (owner_compact_q != owner_compact_prev_q &&
                outstanding_prev_q)
                $fatal(1, "AXI64_PHASE_OWNER_SWITCHED_WHILE_OUTSTANDING");
            if (legacy_arready && compact_arready)
                $fatal(1, "AXI64_PHASE_OWNER_DUAL_ARREADY");
            if (legacy_rvalid && compact_rvalid)
                $fatal(1, "AXI64_PHASE_OWNER_DUAL_RVALID");
            if (owner_compact_q && legacy_arready)
                $fatal(1, "AXI64_PHASE_OWNER_INACTIVE_LEGACY_ARREADY");
            if (!owner_compact_q && compact_arready)
                $fatal(1, "AXI64_PHASE_OWNER_INACTIVE_COMPACT_ARREADY");
            if (ar_stalled_q &&
                !m_axi_arvalid)
                $fatal(1, "AXI64_PHASE_OWNER_ARVALID_WITHDRAWN_WHILE_STALLED");
            if (ar_stalled_q &&
                ({m_axi_araddr, m_axi_arlen, m_axi_arsize,
                  m_axi_arburst} !==
                 {held_araddr_q, held_arlen_q, held_arsize_q,
                  held_arburst_q}))
                $fatal(1, "AXI64_PHASE_OWNER_AR_CHANGED_WHILE_STALLED");

            ar_stalled_q <= m_axi_arvalid && !m_axi_arready;
            if (m_axi_arvalid && !m_axi_arready) begin
                held_araddr_q <= m_axi_araddr;
                held_arlen_q <= m_axi_arlen;
                held_arsize_q <= m_axi_arsize;
                held_arburst_q <= m_axi_arburst;
            end
            owner_compact_prev_q <= owner_compact_q;
            outstanding_prev_q <= (outstanding_count_q != 0);
            assert (outstanding_count_q <= MAX_OUTSTANDING)
                else $fatal(1, "AXI64_PHASE_OWNER_OUTSTANDING_OVERFLOW");
        end
    end
    // synthesis translate_on
`endif
endmodule
