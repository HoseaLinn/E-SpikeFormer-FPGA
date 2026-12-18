`timescale 1ns/1ps

// Isolated V8 experiment: two-client ordered-window AXI4 HP0 read arbiter.
//
// The production hierarchy uses this arbiter at the outer HP0 level so the
// next-image loader may make progress while Transformer weight traffic is
// active.  Keep the protocol surface self-contained: clients see independent
// request/completion channels while the physical AXI port supports 1/2/4/8
// ordered outstanding bursts.  Response ownership is tracked by a descriptor
// ring and advances only through accepted RLAST.
// Both clients have registered one-entry request skids.  When the issue slot
// is empty and no older skid entry can issue, a legal accepted live request
// may load that registered slot directly, removing one idle-request cycle.
// The registered issue slot freezes the selected AXI AR payload through stalls.
// An accepted physical AR locks owner, request tag, response routing and beat
// accounting until the matching accepted RLAST.
//
// Arbitration is weight-first while the loader is young.  A saturating loader
// age overrides that priority at LOADER_AGE_LIMIT, bounding starvation without
// putting live client payloads in the grant cone.  Each client has an
// independent sticky completion slot.  A completion is produced for every
// physically completed request and for every accepted-but-unlaunched request
// canceled after a fail-closed protocol fault.
//
// clear is a drain transaction, not an asynchronous flush.  Once observed it
// blocks new requests but continues all already accepted work and completions.
// clear_ready becomes true only after request/issue/response/completion state
// and the physical R channel are empty.  A protocol fault stops new AR issue,
// drains an in-flight response, cancels queued requests in client order, and
// is recoverable only through the same quiescent clear handshake.
module v8_p24_hp0_burst_token_arbiter_proto #(
    parameter integer AXI_ADDR_W = 32,
    parameter integer AXI_DATA_W = 64,
    parameter integer TAG_W = 8,
    parameter integer LOADER_AGE_W = 8,
    parameter integer LOADER_AGE_LIMIT = 16,
    // One preserves the original default.  The production parent selects its
    // window explicitly; all depths retain one fixed ID and ordered R data.
    parameter integer MAX_OUTSTANDING = 1
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    output logic clear_ready,
    output logic draining,

    // High-priority compact-weight request skid.
    input  logic [AXI_ADDR_W-1:0] weight_araddr,
    input  logic [7:0]            weight_arlen,
    input  logic [2:0]            weight_arsize,
    input  logic [1:0]            weight_arburst,
    input  logic [TAG_W-1:0]      weight_artag,
    input  logic                  weight_arvalid,
    output logic                  weight_arready,

    output logic [AXI_DATA_W-1:0] weight_rdata,
    output logic [1:0]            weight_rresp,
    output logic                  weight_rlast,
    output logic                  weight_rvalid,
    input  logic                  weight_rready,

    output logic                  weight_done_valid,
    input  logic                  weight_done_ready,
    output logic [TAG_W-1:0]      weight_done_tag,
    output logic                  weight_done_error,
    output logic                  weight_done_canceled,

    // Aged, lower-priority image-loader request skid.
    input  logic [AXI_ADDR_W-1:0] loader_araddr,
    input  logic [7:0]            loader_arlen,
    input  logic [2:0]            loader_arsize,
    input  logic [1:0]            loader_arburst,
    input  logic [TAG_W-1:0]      loader_artag,
    input  logic                  loader_arvalid,
    output logic                  loader_arready,

    output logic [AXI_DATA_W-1:0] loader_rdata,
    output logic [1:0]            loader_rresp,
    output logic                  loader_rlast,
    output logic                  loader_rvalid,
    input  logic                  loader_rready,

    output logic                  loader_done_valid,
    input  logic                  loader_done_ready,
    output logic [TAG_W-1:0]      loader_done_tag,
    output logic                  loader_done_error,
    output logic                  loader_done_canceled,

    // One physical Zynq-7000 HP0 AXI4 read channel.  AXI IDs are intentionally
    // absent from this boundary; the enclosing BD drives one fixed ID, so the
    // outstanding window relies on same-ID ordered responses.
    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0]            m_axi_arlen,
    output logic [2:0]            m_axi_arsize,
    output logic [1:0]            m_axi_arburst,
    output logic                  m_axi_arvalid,
    input  logic                  m_axi_arready,

    input  logic [AXI_DATA_W-1:0] m_axi_rdata,
    input  logic [1:0]            m_axi_rresp,
    input  logic                  m_axi_rlast,
    input  logic                  m_axi_rvalid,
    output logic                  m_axi_rready,

    output logic                  issue_pending,
    output logic                  issue_owner_loader,
    output logic [TAG_W-1:0]      issue_tag,
    output logic                  transaction_outstanding,
    output logic                  transaction_owner_loader,
    output logic [TAG_W-1:0]      transaction_tag,
    output logic [8:0]            transaction_beats_remaining,
    output logic [LOADER_AGE_W-1:0] loader_age,
    output logic                  fault,
    output logic [7:0]            fault_code
);
    localparam logic OWNER_WEIGHT = 1'b0;
    localparam logic OWNER_LOADER = 1'b1;
    localparam integer DESC_PTR_W = (MAX_OUTSTANDING > 1) ?
                                   $clog2(MAX_OUTSTANDING) : 1;
    localparam integer DESC_COUNT_W = $clog2(MAX_OUTSTANDING + 1);

    localparam logic [7:0] FAULT_NONE             = 8'h00;
    localparam logic [7:0] FAULT_WEIGHT_REQUEST   = 8'h01;
    localparam logic [7:0] FAULT_LOADER_REQUEST   = 8'h02;
    localparam logic [7:0] FAULT_DUAL_REQUEST     = 8'h03;
    localparam logic [7:0] FAULT_R_WITHOUT_AR     = 8'h04;
    localparam logic [7:0] FAULT_RRESP             = 8'h05;
    localparam logic [7:0] FAULT_RLAST_ACCOUNTING = 8'h06;

    logic clear_pending_q;
    logic fault_q;
    logic [7:0] fault_code_q;

    logic weight_req_valid_q;
    logic [AXI_ADDR_W-1:0] weight_req_addr_q;
    logic [7:0] weight_req_len_q;
    logic [2:0] weight_req_size_q;
    logic [1:0] weight_req_burst_q;
    logic [TAG_W-1:0] weight_req_tag_q;
    logic weight_req_legal_q;

    logic loader_req_valid_q;
    logic [AXI_ADDR_W-1:0] loader_req_addr_q;
    logic [7:0] loader_req_len_q;
    logic [2:0] loader_req_size_q;
    logic [1:0] loader_req_burst_q;
    logic [TAG_W-1:0] loader_req_tag_q;
    logic loader_req_legal_q;
    logic [LOADER_AGE_W-1:0] loader_age_q;

    logic issue_valid_q;
    logic issue_owner_q;
    logic [AXI_ADDR_W-1:0] issue_addr_q;
    logic [7:0] issue_len_q;
    logic [2:0] issue_size_q;
    logic [1:0] issue_burst_q;
    logic [TAG_W-1:0] issue_tag_q;
    // Once an AXI AR offer has been presented, AXI requires VALID and payload
    // to remain stable until READY accepts it.  Completion credit or a fault
    // may change while READY is low, so remember that grandfathered offer.
    logic ar_offer_stalled_q;

    logic [DESC_COUNT_W-1:0] outstanding_count_q;
    logic outstanding_any_q;
    logic [DESC_COUNT_W-1:0] outstanding_weight_count_q;
    logic [DESC_COUNT_W-1:0] outstanding_loader_count_q;
    logic [DESC_PTR_W-1:0] descriptor_head_q;
    logic [DESC_PTR_W-1:0] descriptor_tail_q;
    logic [DESC_PTR_W-1:0] descriptor_next_head;
    logic transaction_owner_ring_q [0:MAX_OUTSTANDING-1];
    logic [TAG_W-1:0] transaction_tag_ring_q [0:MAX_OUTSTANDING-1];
    logic [8:0] beats_remaining_ring_q [0:MAX_OUTSTANDING-1];
    // Keep the active descriptor in registers: R routing and beat accounting
    // do not depend on a variable-index read of the descriptor ring.  The ring
    // stores the original burst length and is read only when promoting a head.
    logic transaction_owner_q;
    logic [TAG_W-1:0] transaction_tag_q;
    logic [8:0] beats_remaining_q;
    logic response_error_q;

    logic weight_done_valid_q;
    logic [TAG_W-1:0] weight_done_tag_q;
    logic weight_done_error_q;
    logic weight_done_canceled_q;
    logic loader_done_valid_q;
    logic [TAG_W-1:0] loader_done_tag_q;
    logic loader_done_error_q;
    logic loader_done_canceled_q;

    logic weight_request_fire;
    logic loader_request_fire;
    logic weight_request_legal;
    logic loader_request_legal;
    logic invalid_weight_request;
    logic invalid_loader_request;
    logic weight_done_pop;
    logic loader_done_pop;
    logic weight_done_space;
    logic loader_done_space;
    logic weight_select;
    logic loader_select;
    logic loader_is_aged;
    logic accepted_invalid_request;
    logic direct_issue_window;
    logic direct_weight;
    logic direct_loader;
    logic enqueue_weight;
    logic enqueue_loader;
    logic ar_fire;
    logic r_fire;
    logic rlast_fire;
    logic expected_rlast;
    logic rlast_mismatch;
    logic stray_r_event;
    logic response_error_event;
    logic fault_event;
    logic issue_stop_event;
    logic [7:0] first_fault_code;
    logic selected_rready;
    logic selected_done_space;
    logic response_completion_credit;
    logic issue_done_space;
    logic quiescent;
    logic clear_fire;
    logic cancel_issue_weight;
    logic cancel_issue_loader;
    logic cancel_req_weight;
    logic cancel_req_loader;
    logic outstanding_any;
    logic outstanding_weight;
    logic outstanding_loader;

    function automatic logic [DESC_PTR_W-1:0] descriptor_next(
        input logic [DESC_PTR_W-1:0] pointer_i
    );
        if (MAX_OUTSTANDING == 1)
            descriptor_next = '0;
        else
            descriptor_next = pointer_i + 1'b1;
    endfunction

    function automatic logic request_contract_legal(
        input logic [AXI_ADDR_W-1:0] address_i,
        input logic [7:0] length_i,
        input logic [2:0] size_i,
        input logic [1:0] burst_i
    );
        logic [12:0] burst_bytes;
        logic [12:0] page_end;
        begin
            // HP0 is frozen to aligned 64-bit INCR bursts.  The explicit
            // thirteen-bit addition prevents a 4 KiB boundary wrap.
            burst_bytes = ({5'd0, length_i} + 13'd1) << 3;
            page_end = {1'b0, address_i[11:0]} + burst_bytes;
            request_contract_legal = (size_i == 3'd3) &&
                (burst_i == 2'b01) && (address_i[2:0] == 3'b000) &&
                (page_end <= 13'd4096);
        end
    endfunction

    assign weight_done_pop = weight_done_valid_q && weight_done_ready;
    assign loader_done_pop = loader_done_valid_q && loader_done_ready;
    assign weight_done_space = !weight_done_valid_q || weight_done_pop;
    assign loader_done_space = !loader_done_valid_q || loader_done_pop;

    assign outstanding_any = outstanding_any_q;
    // Cancellation must wait for every older accepted burst of that client,
    // even when its last descriptor is deep in a mixed-owner window.
    assign outstanding_weight = (outstanding_weight_count_q != 0);
    assign outstanding_loader = (outstanding_loader_count_q != 0);
    assign descriptor_next_head = descriptor_next(descriptor_head_q);

    assign draining = clear || clear_pending_q;
    assign quiescent = !weight_req_valid_q && !loader_req_valid_q &&
        !issue_valid_q && !outstanding_any && !weight_done_valid_q &&
        !loader_done_valid_q && !m_axi_rvalid;
    assign clear_ready = rst_n && quiescent;
    assign clear_fire = clear && clear_ready;

    // READY depends only on local registered occupancy, completion credit and
    // events that can coincide with an idle issue channel.  A response-only
    // fault occurs while an older response is active; a
    // same-cycle client request may therefore enter its registered skid and is
    // canceled by fault_q on the following cycle.  Keeping response RREADY out
    // of client READY breaks the reader -> HP0 -> reader control loop.
    assign weight_arready = rst_n && !clear && !clear_pending_q && !fault_q &&
        !issue_stop_event && !weight_req_valid_q && weight_done_space;
    assign loader_arready = rst_n && !clear && !clear_pending_q && !fault_q &&
        !issue_stop_event && !loader_req_valid_q && loader_done_space;
    assign weight_request_fire = weight_arvalid && weight_arready;
    assign loader_request_fire = loader_arvalid && loader_arready;
    assign weight_request_legal = request_contract_legal(
        weight_araddr, weight_arlen, weight_arsize, weight_arburst);
    assign loader_request_legal = request_contract_legal(
        loader_araddr, loader_arlen, loader_arsize, loader_arburst);
    // Contract checking is performed from the registered skid payload.  Apart
    // from making the accepted request immutable, this removes live client
    // payload/READY paths from the physical AR fail-closed cone.
    assign invalid_weight_request = weight_req_valid_q &&
                                    !weight_req_legal_q;
    assign invalid_loader_request = loader_req_valid_q &&
                                    !loader_req_legal_q;

    assign loader_is_aged = loader_age_q >=
        LOADER_AGE_W'(LOADER_AGE_LIMIT);
    // Fill the registered issue slot while the current R burst is still in
    // flight.  The slot remains blocked from the physical AR channel until
    // that burst retires, but the next AR can then launch on the immediately
    // following cycle instead of paying a per-burst selection bubble.
    assign loader_select = rst_n && !clear_fire && !fault_q &&
        !issue_stop_event &&
        !issue_valid_q && loader_req_valid_q &&
        loader_done_space &&
        (!weight_req_valid_q || !weight_done_space || loader_is_aged);
    assign weight_select = rst_n && !clear_fire && !fault_q &&
        !issue_stop_event &&
        !issue_valid_q && weight_req_valid_q &&
        weight_done_space && !loader_select;

    // A live request may bypass its input skid only into an empty registered
    // issue slot.  Existing selectable skid entries remain older and win.
    // READY and the physical AR channel do not depend on these signals: the
    // bypass feeds only issue-register D inputs, preserving the register cut
    // from client READY/live payloads to physical ARVALID/payloads.
    assign accepted_invalid_request =
        (weight_request_fire && !weight_request_legal) ||
        (loader_request_fire && !loader_request_legal);
    assign direct_issue_window = rst_n && !clear && !clear_pending_q &&
        !fault_q && !fault_event && !issue_stop_event &&
        !issue_valid_q && !weight_select && !loader_select &&
        !accepted_invalid_request;
    assign direct_weight = direct_issue_window && weight_request_fire &&
        weight_request_legal;
    // A fresh loader has age zero, so simultaneous fresh legal requests retain
    // the documented young-loader weight priority.
    assign direct_loader = direct_issue_window && loader_request_fire &&
        loader_request_legal && !direct_weight;
    assign enqueue_weight = weight_request_fire && !direct_weight;
    assign enqueue_loader = loader_request_fire && !direct_loader;

    assign m_axi_araddr = issue_addr_q;
    assign m_axi_arlen = issue_len_q;
    assign m_axi_arsize = issue_size_q;
    assign m_axi_arburst = issue_burst_q;
    assign issue_done_space = issue_owner_q == OWNER_LOADER ?
                              loader_done_space : weight_done_space;
    // The count guard remains valid for a grandfathered offer: while one
    // physical AR is stalled, no other AR can increase the count; RLAST can
    // only make more room in the ordered descriptor window.
    assign m_axi_arvalid = rst_n && issue_valid_q &&
                           (outstanding_count_q < MAX_OUTSTANDING) &&
                           (ar_offer_stalled_q ||
                            (issue_done_space && !fault_q &&
                             !issue_stop_event));
    assign ar_fire = m_axi_arvalid && m_axi_arready;

    assign expected_rlast = outstanding_any &&
                            (beats_remaining_q == 9'd1);
    assign selected_rready = transaction_owner_q == OWNER_LOADER ?
                             loader_rready : weight_rready;
    assign selected_done_space = transaction_owner_q == OWNER_LOADER ?
                                 loader_done_space : weight_done_space;
    // A second ordered response may reach its terminal beat while the first
    // completion is host-stalled.  Hold only that terminal beat until the
    // owner's one-entry completion slot has credit; all nonterminal beats keep
    // streaming.  This makes the window lossless without a completion FIFO.
    assign response_completion_credit =
        !m_axi_rlast || selected_done_space;
    assign m_axi_rready = rst_n && outstanding_any && selected_rready &&
                          response_completion_credit;
    assign r_fire = m_axi_rvalid && m_axi_rready;
    assign rlast_fire = r_fire && m_axi_rlast;
    assign rlast_mismatch = r_fire && (m_axi_rlast != expected_rlast);
    assign stray_r_event = m_axi_rvalid && !outstanding_any;
    assign response_error_event = r_fire && (m_axi_rresp != 2'b00);
    assign fault_event = invalid_weight_request || invalid_loader_request ||
                         stray_r_event || response_error_event ||
                         rlast_mismatch;
    // Keep only events that can coincide with an idle physical channel in the
    // immediate issue-stop cone.  A response fault may coincide with the legal
    // second AR; that already accepted descriptor is retained and drained.
    assign issue_stop_event = invalid_weight_request ||
                              invalid_loader_request || stray_r_event;

    always_comb begin
        if (invalid_weight_request && invalid_loader_request)
            first_fault_code = FAULT_DUAL_REQUEST;
        else if (invalid_weight_request)
            first_fault_code = FAULT_WEIGHT_REQUEST;
        else if (invalid_loader_request)
            first_fault_code = FAULT_LOADER_REQUEST;
        else if (stray_r_event)
            first_fault_code = FAULT_R_WITHOUT_AR;
        else if (response_error_event)
            first_fault_code = FAULT_RRESP;
        else if (rlast_mismatch)
            first_fault_code = FAULT_RLAST_ACCOUNTING;
        else
            first_fault_code = FAULT_NONE;
    end

    assign weight_rdata = m_axi_rdata;
    assign weight_rresp = m_axi_rresp;
    assign weight_rlast = m_axi_rlast;
    assign weight_rvalid = rst_n && outstanding_any &&
                           (transaction_owner_q == OWNER_WEIGHT) &&
                           m_axi_rvalid && response_completion_credit;
    assign loader_rdata = m_axi_rdata;
    assign loader_rresp = m_axi_rresp;
    assign loader_rlast = m_axi_rlast;
    assign loader_rvalid = rst_n && outstanding_any &&
                           (transaction_owner_q == OWNER_LOADER) &&
                           m_axi_rvalid && response_completion_credit;

    assign weight_done_valid = weight_done_valid_q;
    assign weight_done_tag = weight_done_tag_q;
    assign weight_done_error = weight_done_error_q;
    assign weight_done_canceled = weight_done_canceled_q;
    assign loader_done_valid = loader_done_valid_q;
    assign loader_done_tag = loader_done_tag_q;
    assign loader_done_error = loader_done_error_q;
    assign loader_done_canceled = loader_done_canceled_q;

    assign issue_pending = issue_valid_q;
    assign issue_owner_loader = issue_owner_q;
    assign issue_tag = issue_tag_q;
    assign transaction_outstanding = outstanding_any;
    assign transaction_owner_loader = transaction_owner_q;
    assign transaction_tag = transaction_tag_q;
    assign transaction_beats_remaining = beats_remaining_q;
    assign loader_age = loader_age_q;
    assign fault = fault_q;
    assign fault_code = fault_code_q;

    // After a fault, cancel at most one unlaunched request per client per
    // cycle.  An in-flight request is always older than that client's issue or
    // skid entry and must complete first.  The issue slot is older than the
    // same client's registered input skid.
    assign cancel_issue_weight = fault_q && issue_valid_q &&
        (issue_owner_q == OWNER_WEIGHT) && !outstanding_any &&
        !ar_offer_stalled_q && weight_done_space;
    assign cancel_issue_loader = fault_q && issue_valid_q &&
        (issue_owner_q == OWNER_LOADER) && !outstanding_any &&
        !ar_offer_stalled_q && loader_done_space;
    assign cancel_req_weight = fault_q && weight_req_valid_q &&
        !outstanding_weight &&
        !(issue_valid_q && (issue_owner_q == OWNER_WEIGHT)) &&
        weight_done_space;
    assign cancel_req_loader = fault_q && loader_req_valid_q &&
        !outstanding_loader &&
        !(issue_valid_q && (issue_owner_q == OWNER_LOADER)) &&
        loader_done_space;

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            clear_pending_q <= 1'b0;
            fault_q <= 1'b0;
            fault_code_q <= FAULT_NONE;

            weight_req_valid_q <= 1'b0;
            weight_req_addr_q <= '0;
            weight_req_len_q <= '0;
            weight_req_size_q <= 3'd3;
            weight_req_burst_q <= 2'b01;
            weight_req_tag_q <= '0;
            weight_req_legal_q <= 1'b1;
            loader_req_valid_q <= 1'b0;
            loader_req_addr_q <= '0;
            loader_req_len_q <= '0;
            loader_req_size_q <= 3'd3;
            loader_req_burst_q <= 2'b01;
            loader_req_tag_q <= '0;
            loader_req_legal_q <= 1'b1;
            loader_age_q <= '0;

            issue_valid_q <= 1'b0;
            issue_owner_q <= OWNER_WEIGHT;
            issue_addr_q <= '0;
            issue_len_q <= '0;
            issue_size_q <= 3'd3;
            issue_burst_q <= 2'b01;
            issue_tag_q <= '0;
            ar_offer_stalled_q <= 1'b0;

            outstanding_count_q <= '0;
            outstanding_any_q <= 1'b0;
            outstanding_weight_count_q <= '0;
            outstanding_loader_count_q <= '0;
            descriptor_head_q <= '0;
            descriptor_tail_q <= '0;
            transaction_owner_q <= OWNER_WEIGHT;
            transaction_tag_q <= '0;
            beats_remaining_q <= '0;
            response_error_q <= 1'b0;

            weight_done_valid_q <= 1'b0;
            weight_done_tag_q <= '0;
            weight_done_error_q <= 1'b0;
            weight_done_canceled_q <= 1'b0;
            loader_done_valid_q <= 1'b0;
            loader_done_tag_q <= '0;
            loader_done_error_q <= 1'b0;
            loader_done_canceled_q <= 1'b0;
        end else begin
            if (ar_fire)
                ar_offer_stalled_q <= 1'b0;
            else if (m_axi_arvalid && !m_axi_arready)
                ar_offer_stalled_q <= 1'b1;

            if (clear && !clear_ready)
                clear_pending_q <= 1'b1;

            if (weight_done_pop)
                weight_done_valid_q <= 1'b0;
            if (loader_done_pop)
                loader_done_valid_q <= 1'b0;

            if (enqueue_weight) begin
                weight_req_valid_q <= 1'b1;
                weight_req_addr_q <= weight_araddr;
                weight_req_len_q <= weight_arlen;
                weight_req_size_q <= weight_arsize;
                weight_req_burst_q <= weight_arburst;
                weight_req_tag_q <= weight_artag;
                weight_req_legal_q <= weight_request_legal;
            end
            if (enqueue_loader) begin
                loader_req_valid_q <= 1'b1;
                loader_req_addr_q <= loader_araddr;
                loader_req_len_q <= loader_arlen;
                loader_req_size_q <= loader_arsize;
                loader_req_burst_q <= loader_arburst;
                loader_req_tag_q <= loader_artag;
                loader_req_legal_q <= loader_request_legal;
            end

            if (!loader_req_valid_q || loader_select) begin
                loader_age_q <= '0;
            end else if (!(&loader_age_q)) begin
                loader_age_q <= loader_age_q + 1'b1;
            end

            if (weight_select) begin
                issue_valid_q <= 1'b1;
                issue_owner_q <= OWNER_WEIGHT;
                issue_addr_q <= weight_req_addr_q;
                issue_len_q <= weight_req_len_q;
                issue_size_q <= weight_req_size_q;
                issue_burst_q <= weight_req_burst_q;
                issue_tag_q <= weight_req_tag_q;
                weight_req_valid_q <= 1'b0;
            end else if (loader_select) begin
                issue_valid_q <= 1'b1;
                issue_owner_q <= OWNER_LOADER;
                issue_addr_q <= loader_req_addr_q;
                issue_len_q <= loader_req_len_q;
                issue_size_q <= loader_req_size_q;
                issue_burst_q <= loader_req_burst_q;
                issue_tag_q <= loader_req_tag_q;
                loader_req_valid_q <= 1'b0;
            end else if (direct_weight) begin
                issue_valid_q <= 1'b1;
                issue_owner_q <= OWNER_WEIGHT;
                issue_addr_q <= weight_araddr;
                issue_len_q <= weight_arlen;
                issue_size_q <= weight_arsize;
                issue_burst_q <= weight_arburst;
                issue_tag_q <= weight_artag;
            end else if (direct_loader) begin
                issue_valid_q <= 1'b1;
                issue_owner_q <= OWNER_LOADER;
                issue_addr_q <= loader_araddr;
                issue_len_q <= loader_arlen;
                issue_size_q <= loader_arsize;
                issue_burst_q <= loader_arburst;
                issue_tag_q <= loader_artag;
            end

            if (ar_fire) begin
                issue_valid_q <= 1'b0;
                transaction_owner_ring_q[descriptor_tail_q] <= issue_owner_q;
                transaction_tag_ring_q[descriptor_tail_q] <= issue_tag_q;
                beats_remaining_ring_q[descriptor_tail_q] <=
                    {1'b0, issue_len_q} + 9'd1;
                descriptor_tail_q <= descriptor_next(descriptor_tail_q);
                if (outstanding_count_q == 0) begin
                    transaction_owner_q <= issue_owner_q;
                    transaction_tag_q <= issue_tag_q;
                    beats_remaining_q <= {1'b0, issue_len_q} + 9'd1;
                    response_error_q <= 1'b0;
                end else if ((outstanding_count_q == 1) && rlast_fire) begin
                    // The old head retires on this edge; install the newly
                    // accepted descriptor directly as the replacement head.
                    transaction_owner_q <= issue_owner_q;
                    transaction_tag_q <= issue_tag_q;
                    beats_remaining_q <= {1'b0, issue_len_q} + 9'd1;
                    response_error_q <= 1'b0;
                end
            end

            unique case ({ar_fire, rlast_fire})
                2'b10: begin
                    outstanding_count_q <= outstanding_count_q + 1'b1;
                    outstanding_any_q <= 1'b1;
                end
                2'b01: begin
                    outstanding_count_q <= outstanding_count_q - 1'b1;
                    outstanding_any_q <= (outstanding_count_q > 1);
                end
                2'b11: begin
                    outstanding_count_q <= outstanding_count_q;
                    outstanding_any_q <= outstanding_any_q;
                end
                default: begin end
            endcase

            unique case ({ar_fire && (issue_owner_q == OWNER_WEIGHT),
                          rlast_fire && (transaction_owner_q == OWNER_WEIGHT)})
                2'b10: outstanding_weight_count_q <= outstanding_weight_count_q + 1'b1;
                2'b01: outstanding_weight_count_q <= outstanding_weight_count_q - 1'b1;
                default: begin end
            endcase
            unique case ({ar_fire && (issue_owner_q == OWNER_LOADER),
                          rlast_fire && (transaction_owner_q == OWNER_LOADER)})
                2'b10: outstanding_loader_count_q <= outstanding_loader_count_q + 1'b1;
                2'b01: outstanding_loader_count_q <= outstanding_loader_count_q - 1'b1;
                default: begin end
            endcase

            if (r_fire) begin
                if (m_axi_rresp != 2'b00)
                    response_error_q <= 1'b1;
                if (m_axi_rlast) begin
                    descriptor_head_q <= descriptor_next_head;
                    // Error history belongs to the retiring burst, including
                    // when a same-edge AR directly replaces the sole head.
                    response_error_q <= 1'b0;
                    if (transaction_owner_q == OWNER_WEIGHT) begin
                        weight_done_valid_q <= 1'b1;
                        weight_done_tag_q <= transaction_tag_q;
                        weight_done_error_q <= response_error_q ||
                            (m_axi_rresp != 2'b00) || rlast_mismatch;
                        weight_done_canceled_q <= 1'b0;
                    end else begin
                        loader_done_valid_q <= 1'b1;
                        loader_done_tag_q <= transaction_tag_q;
                        loader_done_error_q <= response_error_q ||
                            (m_axi_rresp != 2'b00) || rlast_mismatch;
                        loader_done_canceled_q <= 1'b0;
                    end
                    if (outstanding_count_q > 1) begin
                        transaction_owner_q <= transaction_owner_ring_q[descriptor_next_head];
                        transaction_tag_q <= transaction_tag_ring_q[descriptor_next_head];
                        beats_remaining_q <= beats_remaining_ring_q[descriptor_next_head];
                        response_error_q <= 1'b0;
                    end else if (!ar_fire) begin
                        beats_remaining_q <= '0;
                        response_error_q <= 1'b0;
                    end
                end else if (beats_remaining_q != 0) begin
                    beats_remaining_q <= beats_remaining_q - 1'b1;
                end
            end

            if (fault_event && !fault_q) begin
                fault_q <= 1'b1;
                fault_code_q <= first_fault_code;
            end

            if (cancel_issue_weight) begin
                issue_valid_q <= 1'b0;
                weight_done_valid_q <= 1'b1;
                weight_done_tag_q <= issue_tag_q;
                weight_done_error_q <= 1'b1;
                weight_done_canceled_q <= 1'b1;
            end else if (cancel_issue_loader) begin
                issue_valid_q <= 1'b0;
                loader_done_valid_q <= 1'b1;
                loader_done_tag_q <= issue_tag_q;
                loader_done_error_q <= 1'b1;
                loader_done_canceled_q <= 1'b1;
            end

            if (cancel_req_weight) begin
                weight_req_valid_q <= 1'b0;
                weight_done_valid_q <= 1'b1;
                weight_done_tag_q <= weight_req_tag_q;
                weight_done_error_q <= 1'b1;
                weight_done_canceled_q <= 1'b1;
            end
            if (cancel_req_loader) begin
                loader_req_valid_q <= 1'b0;
                loader_done_valid_q <= 1'b1;
                loader_done_tag_q <= loader_req_tag_q;
                loader_done_error_q <= 1'b1;
                loader_done_canceled_q <= 1'b1;
            end
        end
    end

`ifndef SYNTHESIS
    initial begin
        if (AXI_ADDR_W < 12)
            $fatal(1, "V8_HP0_ARB_REQUIRES_AXI_ADDR_W_GE_12");
        if (AXI_DATA_W != 64)
            $fatal(1, "V8_HP0_ARB_REQUIRES_AXI_DATA_W_64");
        if (LOADER_AGE_LIMIT <= 0 ||
            LOADER_AGE_LIMIT >= (1 << LOADER_AGE_W))
            $fatal(1, "V8_HP0_ARB_INVALID_LOADER_AGE_LIMIT");
        if ((MAX_OUTSTANDING != 1) && (MAX_OUTSTANDING != 2) &&
            (MAX_OUTSTANDING != 4) && (MAX_OUTSTANDING != 8))
            $fatal(1, "V8_HP0_ARB_INVALID_MAX_OUTSTANDING");
    end

`ifdef V5_SIM_ASSERTS
    logic stalled_physical_ar_q;
    logic [AXI_ADDR_W-1:0] stalled_physical_addr_q;
    logic [7:0] stalled_physical_len_q;
    logic [2:0] stalled_physical_size_q;
    logic [1:0] stalled_physical_burst_q;
    logic stalled_weight_done_q;
    logic [TAG_W-1:0] stalled_weight_done_tag_q;
    logic stalled_weight_done_error_q;
    logic stalled_weight_done_canceled_q;
    logic stalled_loader_done_q;
    logic [TAG_W-1:0] stalled_loader_done_tag_q;
    logic stalled_loader_done_error_q;
    logic stalled_loader_done_canceled_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire) begin
            stalled_physical_ar_q <= 1'b0;
            stalled_weight_done_q <= 1'b0;
            stalled_loader_done_q <= 1'b0;
        end else begin
            if (stalled_physical_ar_q) begin
                assert (m_axi_arvalid &&
                        (m_axi_araddr == stalled_physical_addr_q) &&
                        (m_axi_arlen == stalled_physical_len_q) &&
                        (m_axi_arsize == stalled_physical_size_q) &&
                        (m_axi_arburst == stalled_physical_burst_q))
                    else $fatal(1, "V8_HP0_ARB_STALLED_AR_CHANGED");
            end
            stalled_physical_ar_q <= m_axi_arvalid && !m_axi_arready;
            if (m_axi_arvalid && !m_axi_arready) begin
                stalled_physical_addr_q <= m_axi_araddr;
                stalled_physical_len_q <= m_axi_arlen;
                stalled_physical_size_q <= m_axi_arsize;
                stalled_physical_burst_q <= m_axi_arburst;
            end

            if (stalled_weight_done_q) begin
                assert (weight_done_valid &&
                        (weight_done_tag == stalled_weight_done_tag_q) &&
                        (weight_done_error == stalled_weight_done_error_q) &&
                        (weight_done_canceled ==
                         stalled_weight_done_canceled_q))
                    else $fatal(1, "V8_HP0_ARB_WEIGHT_COMPLETION_CHANGED");
            end
            stalled_weight_done_q <= weight_done_valid && !weight_done_ready;
            if (weight_done_valid && !weight_done_ready) begin
                stalled_weight_done_tag_q <= weight_done_tag;
                stalled_weight_done_error_q <= weight_done_error;
                stalled_weight_done_canceled_q <= weight_done_canceled;
            end

            if (stalled_loader_done_q) begin
                assert (loader_done_valid &&
                        (loader_done_tag == stalled_loader_done_tag_q) &&
                        (loader_done_error == stalled_loader_done_error_q) &&
                        (loader_done_canceled ==
                         stalled_loader_done_canceled_q))
                    else $fatal(1, "V8_HP0_ARB_LOADER_COMPLETION_CHANGED");
            end
            stalled_loader_done_q <= loader_done_valid && !loader_done_ready;
            if (loader_done_valid && !loader_done_ready) begin
                stalled_loader_done_tag_q <= loader_done_tag;
                stalled_loader_done_error_q <= loader_done_error;
                stalled_loader_done_canceled_q <= loader_done_canceled;
            end

            assert (!(weight_rvalid && loader_rvalid))
                else $fatal(1, "V8_HP0_ARB_RESPONSE_ROUTED_TO_BOTH_CLIENTS");
            assert (!(direct_weight && direct_loader))
                else $fatal(1, "V8_HP0_ARB_DUAL_DIRECT_ISSUE");
            if (direct_weight) begin
                assert (weight_request_fire && weight_request_legal &&
                        !enqueue_weight && !issue_valid_q &&
                        !weight_select && !loader_select)
                    else $fatal(1,
                        "V8_HP0_ARB_WEIGHT_DIRECT_ISSUE_CONTRACT");
            end
            if (direct_loader) begin
                assert (loader_request_fire && loader_request_legal &&
                        !enqueue_loader && !issue_valid_q &&
                        !weight_select && !loader_select)
                    else $fatal(1,
                        "V8_HP0_ARB_LOADER_DIRECT_ISSUE_CONTRACT");
            end
            if (accepted_invalid_request) begin
                assert (!direct_weight && !direct_loader)
                    else $fatal(1,
                        "V8_HP0_ARB_INVALID_REQUEST_BYPASSED_SKID");
            end
            if (fault_event && !issue_stop_event) begin
                assert (!direct_weight && !direct_loader)
                    else $fatal(1,
                        "V8_HP0_ARB_RESPONSE_FAULT_DIRECT_ISSUE");
            end
            assert (outstanding_any_q === (outstanding_count_q != 0))
                else $fatal(1, "V8_HP0_ARB_OUTSTANDING_ANY_SHADOW_MISMATCH");
            assert (outstanding_count_q <= MAX_OUTSTANDING)
                else $fatal(1, "V8_HP0_ARB_OUTSTANDING_OVERFLOW");
            assert ((outstanding_weight_count_q + outstanding_loader_count_q) ==
                    outstanding_count_q)
                else $fatal(1, "V8_HP0_ARB_OWNER_COUNT_MISMATCH");
            if (m_axi_arvalid)
                assert (outstanding_count_q < MAX_OUTSTANDING)
                    else $fatal(1, "V8_HP0_ARB_ISSUE_WINDOW_OVERFLOW");
            if (outstanding_any && !fault_q)
                assert (beats_remaining_q != 0)
                    else $fatal(1, "V8_HP0_ARB_ZERO_BEAT_OUTSTANDING");
            if ((outstanding_count_q > 1) && !fault_q)
                assert (beats_remaining_ring_q[descriptor_next_head] != 0)
                    else $fatal(1, "V8_HP0_ARB_ZERO_BEAT_NEXT_HEAD");
            if (r_fire && m_axi_rlast)
                assert (selected_done_space)
                    else $fatal(1,
                        "V8_HP0_ARB_COMPLETION_RESERVATION_LOST");
            if (fault_q && !ar_offer_stalled_q)
                assert (!m_axi_arvalid)
                    else $fatal(1, "V8_HP0_ARB_AR_ESCAPED_AFTER_FAULT");
            if (ar_offer_stalled_q)
                assert (issue_valid_q && m_axi_arvalid)
                    else $fatal(1,
                        "V8_HP0_ARB_GRANDFATHERED_AR_WITHDRAWN");
            if (draining)
                assert (!weight_arready && !loader_arready)
                    else $fatal(1, "V8_HP0_ARB_ACCEPTED_REQUEST_DURING_DRAIN");
        end
    end
`endif
`endif
endmodule
