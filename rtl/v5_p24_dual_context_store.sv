`timescale 1ns/1ps

// One native 512x72 simple-dual-port storage bank.  There is deliberately no
// payload reset: context publication metadata is the validity boundary.
module v5_p24_dual_context_bank512x72 (
    input  logic        clk,
    input  logic        wr_en,
    input  logic [8:0]  wr_addr,
    input  logic [71:0] wr_data,
    input  logic        rd_en,
    input  logic [8:0]  rd_addr,
    output logic [71:0] rd_data_q
);
    (* ram_style = "block" *) logic [71:0] memory [0:511];

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[wr_addr] <= wr_data;
        // Gated by local phase-static context lease FF (0 LUT levels).
        if (rd_en)
            rd_data_q <= memory[rd_addr];
    end
endmodule


// Production P3 dual-image activation-context store.
//
// Geometry is frozen to two contexts, 196 positions, 128 three-bit channels,
// and a P24 capture stream.  Each position is captured as six 72-bit records:
// five full P24 tiles followed by one P8 tail.  Tile N is bank N and every bank
// uses the BRAM-native nine-bit address {context,position}; addresses 196..255
// in each half are unused.  The expected physical inference is therefore six
// RAMB36 (one 512x72 bank apiece).  This is an inference expectation only; this
// standalone proof performs no synthesis or implementation measurement.
//
// A capture begins an unpublished identity and accepts the production-native
// strict tile-major/position-minor order: (tile 0,position 0)..(tile 0,
// position 195), then tiles 1..5 in the same position order.  Publication is
// atomic with the final (tile 5,position 195) record.  A published context
// cannot be overwritten while it is leased.  Reads require an exact
// {context,generation,epoch} lease and emit one P4 activation group per request:
//   g0 = {bank1[23:0],  bank0[71:0]}
//   g1 = {bank2[47:0],  bank1[71:24]}
//   g2 = {bank3[71:0],  bank2[71:48]}
//   g3 = {bank5[23:0],  bank4[71:0]}
// A second restore port returns one captured tile (72 bits, with 24 valid
// lanes except for the eight-lane tile 5 tail).  P4 group reads and restore
// tile reads share the six physical SDP read ports and are therefore mutually
// exclusive at issue.  P4 has explicit same-cycle request priority.  Both
// response classes have independent elastic output slots; the shared issue
// pipe accepts at II=1 whenever the destination response class can advance.
// A held release request backpressures new reads for its context and becomes
// ready only after both response classes and the shared issue pipe have drained.
module v5_p24_dual_context_store #(
    parameter integer GENERATION_W = 16,
    parameter integer EPOCH_W = 16,
    parameter integer POSITIONS = 196,
    parameter integer TILES = 6,
    parameter integer COUNT_W = 11
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    clear,

    input  logic                    capture_begin_valid,
    output logic                    capture_begin_ready,
    input  logic                    capture_begin_context,
    input  logic [GENERATION_W-1:0] capture_begin_generation,
    input  logic [EPOCH_W-1:0]      capture_begin_epoch,
    input  logic [COUNT_W-1:0]      capture_begin_expected_count,

    input  logic                    capture_valid,
    output logic                    capture_ready,
    input  logic                    capture_context,
    input  logic [GENERATION_W-1:0] capture_generation,
    input  logic [EPOCH_W-1:0]      capture_epoch,
    input  logic [7:0]              capture_position,
    input  logic [2:0]              capture_tile,
    input  logic [4:0]              capture_valid_lanes,
    input  logic [71:0]             capture_data,
    input  logic                    capture_last,

    output logic                    capture_active,
    output logic                    capture_active_context,
    output logic [7:0]              capture_next_position,
    output logic [2:0]              capture_next_tile,
    output logic                    capture_publish,
    output logic                    capture_publish_context,
    output logic [GENERATION_W-1:0] capture_publish_generation,
    output logic [EPOCH_W-1:0]      capture_publish_epoch,

    input  logic                    lease_valid,
    output logic                    lease_ready,
    input  logic                    lease_context,
    input  logic [GENERATION_W-1:0] lease_generation,
    input  logic [EPOCH_W-1:0]      lease_epoch,
    output logic                    lease_grant,
    output logic                    lease_grant_context,

    input  logic                    release_valid,
    output logic                    release_ready,
    input  logic                    release_context,
    input  logic [GENERATION_W-1:0] release_generation,
    input  logic [EPOCH_W-1:0]      release_epoch,
    output logic                    release_done,
    output logic                    release_done_context,

    input  logic                    read_req_valid,
    output logic                    read_req_ready,
    input  logic                    read_req_context,
    input  logic [GENERATION_W-1:0] read_req_generation,
    input  logic [EPOCH_W-1:0]      read_req_epoch,
    input  logic [7:0]              read_req_position,
    input  logic [1:0]              read_req_group,

    output logic                    read_rsp_valid,
    input  logic                    read_rsp_ready,
    output logic                    read_rsp_context,
    output logic [GENERATION_W-1:0] read_rsp_generation,
    output logic [EPOCH_W-1:0]      read_rsp_epoch,
    output logic [7:0]              read_rsp_position,
    output logic [1:0]              read_rsp_group,
    output logic [95:0]             read_rsp_data,

    input  logic                    restore_req_valid,
    output logic                    restore_req_ready,
    input  logic                    restore_req_context,
    input  logic [GENERATION_W-1:0] restore_req_generation,
    input  logic [EPOCH_W-1:0]      restore_req_epoch,
    input  logic [7:0]              restore_req_position,
    input  logic [2:0]              restore_req_tile,

    output logic                    restore_rsp_valid,
    input  logic                    restore_rsp_ready,
    output logic                    restore_rsp_context,
    output logic [GENERATION_W-1:0] restore_rsp_generation,
    output logic [EPOCH_W-1:0]      restore_rsp_epoch,
    output logic [7:0]              restore_rsp_position,
    output logic [2:0]              restore_rsp_tile,
    output logic [4:0]              restore_rsp_valid_lanes,
    output logic [71:0]             restore_rsp_data,

    output logic [1:0]              context_valid,
    output logic [1:0]              context_leased,
    output logic [2*GENERATION_W-1:0] context_generation,
    output logic [2*EPOCH_W-1:0]      context_epoch,
    output logic                    fault
);
    localparam integer RECORDS_PER_CONTEXT = POSITIONS * TILES;

    logic [1:0] valid_q;
    logic [1:0] leased_q;
    logic [1:0] seen_q;
    logic [GENERATION_W-1:0] generation_q [0:1];
    logic [EPOCH_W-1:0] epoch_q [0:1];

    logic capture_active_q;
    logic capture_context_q;
    logic [GENERATION_W-1:0] capture_generation_q;
    logic [EPOCH_W-1:0] capture_epoch_q;
    logic [7:0] capture_position_q;
    logic [2:0] capture_tile_q;

    logic pipe_valid_q;
    logic pipe_context_q;
    logic [GENERATION_W-1:0] pipe_generation_q;
    logic [EPOCH_W-1:0] pipe_epoch_q;
    logic [7:0] pipe_position_q;
    logic [1:0] pipe_group_q;
    logic [2:0] pipe_tile_q;
    logic pipe_restore_q;

    logic rsp_valid_q;
    logic rsp_context_q;
    logic [GENERATION_W-1:0] rsp_generation_q;
    logic [EPOCH_W-1:0] rsp_epoch_q;
    logic [7:0] rsp_position_q;
    logic [1:0] rsp_group_q;
    logic [95:0] rsp_data_q;
    // A registered tail cuts downstream READY/fault from the shared BRAM
    // issue pipe.  The public head remains the original response slot, so an
    // empty or singly occupied queue retains first-response latency and II=1.
    logic rsp_tail_valid_q;
    logic rsp_tail_context_q;
    logic [GENERATION_W-1:0] rsp_tail_generation_q;
    logic [EPOCH_W-1:0] rsp_tail_epoch_q;
    logic [7:0] rsp_tail_position_q;
    logic [1:0] rsp_tail_group_q;
    logic [95:0] rsp_tail_data_q;

    logic restore_rsp_valid_q;
    logic restore_rsp_context_q;
    logic [GENERATION_W-1:0] restore_rsp_generation_q;
    logic [EPOCH_W-1:0] restore_rsp_epoch_q;
    logic [7:0] restore_rsp_position_q;
    logic [2:0] restore_rsp_tile_q;
    logic [4:0] restore_rsp_valid_lanes_q;
    logic [71:0] restore_rsp_data_q;
    logic fault_q;

    logic begin_attempt;
    logic capture_attempt;
    logic lease_attempt;
    logic release_attempt;
    logic read_attempt;
    logic restore_attempt;
    logic begin_legal;
    logic capture_legal;
    logic lease_legal;
    logic release_legal;
    logic read_legal;
    logic restore_legal;
    logic command_conflict;
    logic fault_event;
    logic capture_final;
    logic capture_fire;
    logic read_fire;
    logic restore_fire;
    logic issue_fire;
    logic pipe_pop;
    logic rsp_pop;
    logic rsp_push;
    logic read_rsp_slot;
    logic restore_rsp_slot;
    logic pipe_destination_slot;
    logic issue_slot;
    logic release_context_inflight;
    logic [8:0] capture_address;
    logic [8:0] issue_address;
    logic [71:0] capture_padded_data;
    logic [5:0] bank_wr_en;
    logic [5:0] bank_wr_certificate_q;
    logic [8:0] bank_wr_address_q;
    logic [71:0] bank_wr_payload_q;
    logic [5:0] bank_rd_en;
    logic [71:0] bank_rd_data [0:5];
    logic [95:0] selected_group_data;

    assign context_valid = valid_q;
    assign context_leased = leased_q;
    assign context_generation[0*GENERATION_W +: GENERATION_W] = generation_q[0];
    assign context_generation[1*GENERATION_W +: GENERATION_W] = generation_q[1];
    assign context_epoch[0*EPOCH_W +: EPOCH_W] = epoch_q[0];
    assign context_epoch[1*EPOCH_W +: EPOCH_W] = epoch_q[1];
    assign capture_active = capture_active_q;
    assign capture_active_context = capture_context_q;
    assign capture_next_position = capture_position_q;
    assign capture_next_tile = capture_tile_q;
    assign fault = fault_q;

    // READY means that this interface can consume an attempted command.  The
    // legality checks below decide whether that attempt mutates state or
    // atomically enters the fail-closed sticky-fault state.
    assign capture_begin_ready = rst_n && !clear && !fault_q;
    assign capture_ready = rst_n && !clear && !fault_q;
    assign lease_ready = rst_n && !clear && !fault_q;
    // Capacity is purely registered.  When both head and tail are occupied,
    // a simultaneous head pop promotes the tail but conservatively does not
    // consume the shared read pipe until the following cycle.  This removes
    // read_rsp_ready from BRAM WE/address and response-bank timing cones.
    assign rsp_pop = rsp_valid_q && read_rsp_ready;
    assign read_rsp_slot = !rsp_tail_valid_q;
    assign restore_rsp_slot = !restore_rsp_valid_q || restore_rsp_ready;
    assign pipe_destination_slot = pipe_restore_q ?
        restore_rsp_slot : read_rsp_slot;
    assign issue_slot = !pipe_valid_q || pipe_destination_slot;

    assign release_context_inflight = release_valid && (
        (pipe_valid_q && (pipe_context_q == release_context)) ||
        (rsp_valid_q && (rsp_context_q == release_context)) ||
        (rsp_tail_valid_q &&
         (rsp_tail_context_q == release_context)) ||
        (restore_rsp_valid_q &&
         (restore_rsp_context_q == release_context)));
    assign release_ready = rst_n && !clear && !fault_q &&
        !release_context_inflight;

    // P4 group reads have explicit priority over restore reads.  A held
    // release request also closes both request ports for its own context so
    // the already-issued work can drain without starvation.
    assign read_req_ready = rst_n && !clear && !fault_q &&
        issue_slot &&
        !(release_valid && (release_context == read_req_context));
    assign restore_req_ready = rst_n && !clear && !fault_q &&
        issue_slot && !read_req_valid &&
        !(release_valid && (release_context == restore_req_context));

    assign begin_attempt = capture_begin_valid && capture_begin_ready;
    assign capture_attempt = capture_valid && capture_ready;
    assign lease_attempt = lease_valid && lease_ready;
    assign release_attempt = release_valid && release_ready;
    assign read_attempt = read_req_valid && read_req_ready;
    assign restore_attempt = restore_req_valid && restore_req_ready;

    assign begin_legal = !capture_active_q &&
        !leased_q[capture_begin_context] &&
        (capture_begin_expected_count == COUNT_W'(RECORDS_PER_CONTEXT)) &&
        !(seen_q[capture_begin_context] &&
          (generation_q[capture_begin_context] == capture_begin_generation) &&
          (epoch_q[capture_begin_context] == capture_begin_epoch));

    assign capture_final =
        (capture_position_q == 8'd195) && (capture_tile_q == 3'd5);
    assign capture_legal = capture_active_q &&
        (capture_context == capture_context_q) &&
        (capture_generation == capture_generation_q) &&
        (capture_epoch == capture_epoch_q) &&
        (capture_position < 8'd196) &&
        (capture_tile < 3'd6) &&
        (capture_position == capture_position_q) &&
        (capture_tile == capture_tile_q) &&
        (capture_valid_lanes ==
            ((capture_tile_q == 3'd5) ? 5'd8 : 5'd24)) &&
        (capture_last == capture_final);

    assign lease_legal = valid_q[lease_context] &&
        !leased_q[lease_context] &&
        (generation_q[lease_context] == lease_generation) &&
        (epoch_q[lease_context] == lease_epoch);

    assign release_legal = valid_q[release_context] &&
        leased_q[release_context] &&
        (generation_q[release_context] == release_generation) &&
        (epoch_q[release_context] == release_epoch) &&
        !release_context_inflight;

    assign read_legal = valid_q[read_req_context] &&
        leased_q[read_req_context] &&
        (generation_q[read_req_context] == read_req_generation) &&
        (epoch_q[read_req_context] == read_req_epoch) &&
        (read_req_position < 8'd196);

    assign restore_legal = valid_q[restore_req_context] &&
        leased_q[restore_req_context] &&
        (generation_q[restore_req_context] == restore_req_generation) &&
        (epoch_q[restore_req_context] == restore_req_epoch) &&
        (restore_req_position < 8'd196) &&
        (restore_req_tile < 3'd6);

    // Same-context lifecycle actions are serialized.  A capture write may run
    // concurrently with a read from the other context through the SDP banks.
    assign command_conflict =
        (begin_attempt && lease_attempt &&
         (capture_begin_context == lease_context)) ||
        (begin_attempt && release_attempt &&
         (capture_begin_context == release_context)) ||
        (begin_attempt && read_attempt &&
         (capture_begin_context == read_req_context)) ||
        (begin_attempt && restore_attempt &&
         (capture_begin_context == restore_req_context)) ||
        (capture_attempt && lease_attempt &&
         (capture_context == lease_context)) ||
        (capture_attempt && release_attempt &&
         (capture_context == release_context)) ||
        (capture_attempt && read_attempt &&
         (capture_context == read_req_context)) ||
        (capture_attempt && restore_attempt &&
         (capture_context == restore_req_context)) ||
        (lease_attempt && release_attempt &&
         (lease_context == release_context)) ||
        (lease_attempt && read_attempt &&
         (lease_context == read_req_context)) ||
        (lease_attempt && restore_attempt &&
         (lease_context == restore_req_context)) ||
        (release_attempt && read_attempt &&
         (release_context == read_req_context)) ||
        (release_attempt && restore_attempt &&
         (release_context == restore_req_context));

    assign fault_event = command_conflict ||
        (begin_attempt && !begin_legal) ||
        (capture_attempt && !capture_legal) ||
        (lease_attempt && !lease_legal) ||
        (release_attempt && !release_legal) ||
        (read_attempt && !read_legal) ||
        (restore_attempt && !restore_legal);

    assign capture_fire = capture_attempt && capture_legal && !fault_event;
    assign read_fire = read_attempt && read_legal && !fault_event;
    assign restore_fire = restore_attempt && restore_legal && !fault_event;
    assign issue_fire = read_fire || restore_fire;
    assign pipe_pop = pipe_valid_q && pipe_destination_slot;
    assign rsp_push = pipe_pop && !pipe_restore_q;
    assign capture_address = {capture_context_q, capture_position_q};
    // Physical address selection uses only the owned issue-slot attempt.
    // Legality and global same-edge fault certificates still gate pipe_valid
    // and metadata publication below. A malformed attempted read can perform
    // an ignored RAM read on the fault edge; it cannot change a published
    // response, mutate RAM, or publish new metadata. A blocked pipe retains
    // its old address, preserving its RAM output under response backpressure.
    // This cuts the measured global fault-event cone from RAM address pins.
    assign issue_address = read_attempt ?
        {read_req_context, read_req_position} :
        (restore_attempt ? {restore_req_context, restore_req_position} :
                          {pipe_context_q, pipe_position_q});
    assign capture_padded_data = (capture_tile_q == 3'd5) ?
        {48'd0, capture_data[23:0]} : capture_data;

    always_comb begin
        bank_wr_en = 6'b000000;
        if (capture_fire)
            bank_wr_en[capture_tile_q] = 1'b1;

        bank_rd_en = 6'b000000;
        if (read_fire) begin
            unique case (read_req_group)
                2'd0: bank_rd_en = 6'b000011;
                2'd1: bank_rd_en = 6'b000110;
                2'd2: bank_rd_en = 6'b001100;
                2'd3: bank_rd_en = 6'b110000;
            endcase
        end else if (restore_fire)
            bank_rd_en[restore_req_tile] = 1'b1;
    end

    always_comb begin
        unique case (pipe_group_q)
            2'd0: selected_group_data =
                {bank_rd_data[1][23:0], bank_rd_data[0][71:0]};
            2'd1: selected_group_data =
                {bank_rd_data[2][47:0], bank_rd_data[1][71:24]};
            2'd2: selected_group_data =
                {bank_rd_data[3][71:0], bank_rd_data[2][71:48]};
            2'd3: selected_group_data =
                {bank_rd_data[5][23:0], bank_rd_data[4][71:0]};
            default: selected_group_data = '0;
        endcase
    end

    // The command acceptance edge owns write legality and payload. The RAM
    // commits that certificate one edge later; its enable sees registered
    // control only. Publication/lease/read protocols retain their original
    // edges: a just-published context must accept a lease before any read.
    // Runtime clear cancels the pending certificate, and stale unpublished
    // RAM bytes have no validity or response effect.
    always_ff @(posedge clk) begin
        bank_wr_address_q <= capture_address;
        bank_wr_payload_q <= capture_padded_data;
        if (!rst_n || clear)
            bank_wr_certificate_q <= '0;
        else
            bank_wr_certificate_q <= bank_wr_en;
    end

    (* keep = "true", equivalent_register_removal = "no", max_fanout = 6, shreg_extract = "no" *)
    logic any_leased_q;

    generate
        genvar bank;
        for (bank = 0; bank < 6; bank = bank + 1) begin : g_bank
            v5_p24_dual_context_bank512x72 u_bank (
                .clk(clk),
                .wr_en(bank_wr_certificate_q[bank] && rst_n && !clear),
                .wr_addr(bank_wr_address_q),
                .wr_data(bank_wr_payload_q),
                .rd_en(any_leased_q),
                .rd_addr(issue_address),
                .rd_data_q(bank_rd_data[bank])
            );
        end
    endgenerate

    // Published responses certify a previously accepted legal request.
    // A new malformed command cannot retract that response combinationally.
    // Incoming commands still fail closed on fault_event; the fault edge
    // then suppresses all remaining responses through sticky fault_q.
    assign read_rsp_valid = rsp_valid_q && rst_n && !clear &&
        !fault_q;
    assign read_rsp_context = rsp_context_q;
    assign read_rsp_generation = rsp_generation_q;
    assign read_rsp_epoch = rsp_epoch_q;
    assign read_rsp_position = rsp_position_q;
    assign read_rsp_group = rsp_group_q;
    assign read_rsp_data = rsp_data_q;

    assign restore_rsp_valid = restore_rsp_valid_q && rst_n && !clear &&
        !fault_q;
    assign restore_rsp_context = restore_rsp_context_q;
    assign restore_rsp_generation = restore_rsp_generation_q;
    assign restore_rsp_epoch = restore_rsp_epoch_q;
    assign restore_rsp_position = restore_rsp_position_q;
    assign restore_rsp_tile = restore_rsp_tile_q;
    assign restore_rsp_valid_lanes = restore_rsp_valid_lanes_q;
    assign restore_rsp_data = restore_rsp_data_q;

    // Speculatively sample the selected BRAM data whenever the restore
    // response slot can change. Original valid/tag publication remains the
    // sole authority. A held valid response keeps its data; unowned data
    // may change, so reset, fault and pipe arbitration leave the 72-bit CE.
    always_ff @(posedge clk) if(restore_rsp_slot)
        restore_rsp_data_q <= bank_rd_data[pipe_tile_q];

    // Partition the P4 96-bit head/tail payload CE trees into eight 12-bit
    // local slices (fanout 12 instead of 285) while keeping exact 4-state
    // cycle-by-cycle equivalence on read_rsp_data across reset/clear/fault.
    wire [7:0] rsp_head_push_ce;
    wire [7:0] rsp_head_shift_ce;
    wire [7:0] rsp_tail_push_ce;
    generate
        genvar sl;
        for (sl = 0; sl < 8; sl = sl + 1) begin : g_rsp_payload_slice
            assign rsp_head_push_ce[sl] = rst_n && !clear && !fault_q &&
                !fault_event && rsp_push && (!rsp_valid_q || rsp_pop);
            assign rsp_head_shift_ce[sl] = rst_n && !clear && !fault_q &&
                !fault_event && !rsp_push && rsp_pop && rsp_tail_valid_q;
            assign rsp_tail_push_ce[sl] = rst_n && !clear && !fault_q &&
                !fault_event && rsp_push && !rsp_pop && rsp_valid_q;
            always_ff @(posedge clk) begin
                if (rsp_head_push_ce[sl])
                    rsp_data_q[sl*12 +: 12] <= selected_group_data[sl*12 +: 12];
                else if (rsp_head_shift_ce[sl])
                    rsp_data_q[sl*12 +: 12] <= rsp_tail_data_q[sl*12 +: 12];
                if (rsp_tail_push_ce[sl])
                    rsp_tail_data_q[sl*12 +: 12] <= selected_group_data[sl*12 +: 12];
            end
        end
    endgenerate


    always_ff @(posedge clk) begin
        capture_publish <= 1'b0;
        lease_grant <= 1'b0;
        release_done <= 1'b0;

        if (!rst_n || clear) begin
            valid_q <= 2'b00;
            leased_q <= 2'b00;
            any_leased_q <= 1'b0;
            seen_q <= 2'b00;
            generation_q[0] <= '0;
            generation_q[1] <= '0;
            epoch_q[0] <= '0;
            epoch_q[1] <= '0;
            capture_active_q <= 1'b0;
            capture_context_q <= 1'b0;
            capture_generation_q <= '0;
            capture_epoch_q <= '0;
            capture_position_q <= '0;
            capture_tile_q <= '0;
            capture_publish <= 1'b0;
            capture_publish_context <= 1'b0;
            capture_publish_generation <= '0;
            capture_publish_epoch <= '0;
            lease_grant <= 1'b0;
            lease_grant_context <= 1'b0;
            release_done <= 1'b0;
            release_done_context <= 1'b0;
            pipe_valid_q <= 1'b0;
            pipe_context_q <= 1'b0;
            pipe_generation_q <= '0;
            pipe_epoch_q <= '0;
            pipe_position_q <= '0;
            pipe_group_q <= '0;
            pipe_tile_q <= '0;
            pipe_restore_q <= 1'b0;
            rsp_valid_q <= 1'b0;
            rsp_context_q <= 1'b0;
            rsp_generation_q <= '0;
            rsp_epoch_q <= '0;
            rsp_position_q <= '0;
            rsp_group_q <= '0;
            // 26101929: rsp_data_q is payload only. read_rsp_valid is gated by
            // !clear in the same cycle, so a stale word is never published.
            // Removing it takes 96 loads off the shared clear cone.
            rsp_tail_valid_q <= 1'b0;
            rsp_tail_context_q <= 1'b0;
            rsp_tail_generation_q <= '0;
            rsp_tail_epoch_q <= '0;
            rsp_tail_position_q <= '0;
            rsp_tail_group_q <= '0;
            // 26101929: payload only; rsp_tail_valid_q still clears here.
            restore_rsp_valid_q <= 1'b0;
            restore_rsp_context_q <= 1'b0;
            restore_rsp_generation_q <= '0;
            restore_rsp_epoch_q <= '0;
            restore_rsp_position_q <= '0;
            restore_rsp_tile_q <= '0;
            restore_rsp_valid_lanes_q <= '0;
            // 26101929: payload only; restore_rsp_valid is gated by !clear.
            fault_q <= 1'b0;
        end else if (!fault_q) begin
            if (fault_event) begin
                fault_q <= 1'b1;
            end else begin
                if (begin_attempt) begin
                    capture_active_q <= 1'b1;
                    capture_context_q <= capture_begin_context;
                    capture_generation_q <= capture_begin_generation;
                    capture_epoch_q <= capture_begin_epoch;
                    capture_position_q <= 8'd0;
                    capture_tile_q <= 3'd0;
                    valid_q[capture_begin_context] <= 1'b0;
                    seen_q[capture_begin_context] <= 1'b1;
                    generation_q[capture_begin_context] <=
                        capture_begin_generation;
                    epoch_q[capture_begin_context] <= capture_begin_epoch;
                end

                if (capture_fire) begin
                    if (capture_final) begin
                        capture_active_q <= 1'b0;
                        valid_q[capture_context_q] <= 1'b1;
                        capture_publish <= 1'b1;
                        capture_publish_context <= capture_context_q;
                        capture_publish_generation <= capture_generation_q;
                        capture_publish_epoch <= capture_epoch_q;
                    end else if (capture_position_q == 8'd195) begin
                        capture_position_q <= 8'd0;
                        capture_tile_q <= capture_tile_q + 3'd1;
                    end else begin
                        capture_position_q <= capture_position_q + 8'd1;
                    end
                end

                begin : p_leased_mirror
                    logic [1:0] next_leased_c;
                    next_leased_c = leased_q;
                    if (lease_attempt) begin
                        leased_q[lease_context] <= 1'b1;
                        next_leased_c[lease_context] = 1'b1;
                        lease_grant <= 1'b1;
                        lease_grant_context <= lease_context;
                    end
                    if (release_attempt) begin
                        leased_q[release_context] <= 1'b0;
                        next_leased_c[release_context] = 1'b0;
                        release_done <= 1'b1;
                        release_done_context <= release_context;
                    end
                    any_leased_q <= |next_leased_c;
                end

                // The P4 response is a two-entry, non-bypass head/tail queue.
                // The old pipe payload is captured before the same edge's
                // replacement request updates the physical BRAM output.
                unique case ({rsp_push, rsp_pop})
                    2'b10: begin
                        if (!rsp_valid_q) begin
                            rsp_valid_q <= 1'b1;
                            rsp_tail_valid_q <= 1'b0;
                            rsp_context_q <= pipe_context_q;
                            rsp_generation_q <= pipe_generation_q;
                            rsp_epoch_q <= pipe_epoch_q;
                            rsp_position_q <= pipe_position_q;
                            rsp_group_q <= pipe_group_q;
                        end else begin
                            rsp_tail_valid_q <= 1'b1;
                            rsp_tail_context_q <= pipe_context_q;
                            rsp_tail_generation_q <= pipe_generation_q;
                            rsp_tail_epoch_q <= pipe_epoch_q;
                            rsp_tail_position_q <= pipe_position_q;
                            rsp_tail_group_q <= pipe_group_q;
                        end
                    end
                    2'b01: begin
                        if (rsp_tail_valid_q) begin
                            rsp_valid_q <= 1'b1;
                            rsp_tail_valid_q <= 1'b0;
                            rsp_context_q <= rsp_tail_context_q;
                            rsp_generation_q <= rsp_tail_generation_q;
                            rsp_epoch_q <= rsp_tail_epoch_q;
                            rsp_position_q <= rsp_tail_position_q;
                            rsp_group_q <= rsp_tail_group_q;
                        end else begin
                            rsp_valid_q <= 1'b0;
                        end
                    end
                    2'b11: begin
                        // A push concurrent with a head pop can only occur
                        // while the registered tail is empty.
                        rsp_valid_q <= 1'b1;
                        rsp_tail_valid_q <= 1'b0;
                        rsp_context_q <= pipe_context_q;
                        rsp_generation_q <= pipe_generation_q;
                        rsp_epoch_q <= pipe_epoch_q;
                        rsp_position_q <= pipe_position_q;
                        rsp_group_q <= pipe_group_q;
                    end
                    default: begin end
                endcase

                if (restore_rsp_slot) begin
                    restore_rsp_valid_q <= pipe_pop && pipe_restore_q;
                    if (pipe_pop && pipe_restore_q) begin
                        restore_rsp_context_q <= pipe_context_q;
                        restore_rsp_generation_q <= pipe_generation_q;
                        restore_rsp_epoch_q <= pipe_epoch_q;
                        restore_rsp_position_q <= pipe_position_q;
                        restore_rsp_tile_q <= pipe_tile_q;
                        restore_rsp_valid_lanes_q <=
                            (pipe_tile_q == 3'd5) ? 5'd8 : 5'd24;

                    end
                end

                unique case ({issue_fire, pipe_pop})
                    2'b10, 2'b11: begin
                        pipe_valid_q <= 1'b1;
                        pipe_restore_q <= restore_fire;
                        if (read_fire) begin
                            pipe_context_q <= read_req_context;
                            pipe_generation_q <= read_req_generation;
                            pipe_epoch_q <= read_req_epoch;
                            pipe_position_q <= read_req_position;
                            pipe_group_q <= read_req_group;
                            pipe_tile_q <= 3'd0;
                        end else begin
                            pipe_context_q <= restore_req_context;
                            pipe_generation_q <= restore_req_generation;
                            pipe_epoch_q <= restore_req_epoch;
                            pipe_position_q <= restore_req_position;
                            pipe_group_q <= 2'd0;
                            pipe_tile_q <= restore_req_tile;
                        end
                    end
                    2'b01: pipe_valid_q <= 1'b0;
                    default: pipe_valid_q <= pipe_valid_q;
                endcase
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    assert property (@(posedge clk) disable iff(!rst_n || clear)
        pipe_valid_q && !pipe_destination_slot |->
        issue_address == {pipe_context_q, pipe_position_q})
        else $fatal(1,"P3_BLOCKED_ADDRESS_OWNERSHIP");
    assert property (@(posedge clk) disable iff(!rst_n || clear)
        read_fire |-> issue_address == {read_req_context, read_req_position})
        else $fatal(1,"P3_READ_ADDRESS_CERTIFICATE");
    assert property (@(posedge clk) disable iff(!rst_n || clear)
        restore_fire |-> issue_address == {restore_req_context, restore_req_position})
        else $fatal(1,"P3_RESTORE_ADDRESS_CERTIFICATE");

    // synthesis translate_off
    logic stalled_q;
    logic stalled_context_q;
    logic [GENERATION_W-1:0] stalled_generation_q;
    logic [EPOCH_W-1:0] stalled_epoch_q;
    logic [7:0] stalled_position_q;
    logic [1:0] stalled_group_q;
    logic [95:0] stalled_data_q;
    logic restore_stalled_q;
    logic restore_stalled_context_q;
    logic [GENERATION_W-1:0] restore_stalled_generation_q;
    logic [EPOCH_W-1:0] restore_stalled_epoch_q;
    logic [7:0] restore_stalled_position_q;
    logic [2:0] restore_stalled_tile_q;
    logic [4:0] restore_stalled_valid_lanes_q;
    logic [71:0] restore_stalled_data_q;

    initial begin
        if ((GENERATION_W != 16) || (EPOCH_W != 16) ||
            (POSITIONS != 196) || (TILES != 6) ||
            (RECORDS_PER_CONTEXT != 1176) || (COUNT_W != 11))
            $fatal(1, "P3 context store frozen geometry mismatch");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stalled_q <= 1'b0;
            stalled_context_q <= '0;
            stalled_generation_q <= '0;
            stalled_epoch_q <= '0;
            stalled_position_q <= '0;
            stalled_group_q <= '0;
            stalled_data_q <= '0;
            restore_stalled_q <= 1'b0;
            restore_stalled_context_q <= '0;
            restore_stalled_generation_q <= '0;
            restore_stalled_epoch_q <= '0;
            restore_stalled_position_q <= '0;
            restore_stalled_tile_q <= '0;
            restore_stalled_valid_lanes_q <= '0;
            restore_stalled_data_q <= '0;
        end else begin
            if (capture_valid && $isunknown({
                    capture_context, capture_generation, capture_epoch,
                    capture_position, capture_tile, capture_valid_lanes,
                    capture_data, capture_last}))
                $fatal(1, "P3 capture contains X/Z");
            if (read_req_valid && $isunknown({
                    read_req_context, read_req_generation, read_req_epoch,
                    read_req_position, read_req_group}))
                $fatal(1, "P3 read request contains X/Z");
            if (restore_req_valid && $isunknown({
                    restore_req_context, restore_req_generation,
                    restore_req_epoch, restore_req_position,
                    restore_req_tile}))
                $fatal(1, "P3 restore request contains X/Z");
            if (read_req_valid && restore_req_valid &&
                read_req_ready && restore_req_ready)
                $fatal(1, "P3 P4/restore arbitration accepted two reads");
            if (rsp_tail_valid_q && !rsp_valid_q)
                $fatal(1, "P3 response tail occupied without head");
            if (rsp_push && rsp_pop && rsp_tail_valid_q)
                $fatal(1, "P3 full response queue accepted bypass refill");
            if (release_attempt && rsp_tail_valid_q &&
                (rsp_tail_context_q == release_context))
                $fatal(1, "P3 release ignored queued tail response");
            if (stalled_q && !read_rsp_ready && !fault_event && !fault_q &&
                ((!read_rsp_valid) ||
                 (read_rsp_context !== stalled_context_q) ||
                 (read_rsp_generation !== stalled_generation_q) ||
                 (read_rsp_epoch !== stalled_epoch_q) ||
                 (read_rsp_position !== stalled_position_q) ||
                 (read_rsp_group !== stalled_group_q) ||
                 (read_rsp_data !== stalled_data_q)))
                $fatal(1, "P3 response changed under backpressure");
            stalled_q <= read_rsp_valid && !read_rsp_ready;
            if (read_rsp_valid && !read_rsp_ready) begin
                stalled_context_q <= read_rsp_context;
                stalled_generation_q <= read_rsp_generation;
                stalled_epoch_q <= read_rsp_epoch;
                stalled_position_q <= read_rsp_position;
                stalled_group_q <= read_rsp_group;
                stalled_data_q <= read_rsp_data;
            end
            if (restore_stalled_q && !restore_rsp_ready && !fault_event && !fault_q &&
                ((!restore_rsp_valid) ||
                 (restore_rsp_context !== restore_stalled_context_q) ||
                 (restore_rsp_generation !==
                    restore_stalled_generation_q) ||
                 (restore_rsp_epoch !== restore_stalled_epoch_q) ||
                 (restore_rsp_position !== restore_stalled_position_q) ||
                 (restore_rsp_tile !== restore_stalled_tile_q) ||
                 (restore_rsp_valid_lanes !==
                    restore_stalled_valid_lanes_q) ||
                 (restore_rsp_data !== restore_stalled_data_q)))
                $fatal(1, "P3 restore response changed under backpressure");
            restore_stalled_q <= restore_rsp_valid && !restore_rsp_ready;
            if (restore_rsp_valid && !restore_rsp_ready) begin
                restore_stalled_context_q <= restore_rsp_context;
                restore_stalled_generation_q <= restore_rsp_generation;
                restore_stalled_epoch_q <= restore_rsp_epoch;
                restore_stalled_position_q <= restore_rsp_position;
                restore_stalled_tile_q <= restore_rsp_tile;
                restore_stalled_valid_lanes_q <= restore_rsp_valid_lanes;
                restore_stalled_data_q <= restore_rsp_data;
            end
        end
    end
    assert property (@(posedge clk) disable iff(!rst_n || clear)
        bank_wr_certificate_q == $past(bank_wr_en))
        else $fatal(1,"P3 RAM write certificate not owned by preceding edge");
    assert property (@(posedge clk) disable iff(!rst_n || clear)
        (|bank_wr_certificate_q) |->
        {bank_wr_address_q,bank_wr_payload_q} ==
        $past({capture_address,capture_padded_data}))
        else $fatal(1,"P3 RAM write payload/certificate edge mismatch");
    // synthesis translate_on
`endif
endmodule
