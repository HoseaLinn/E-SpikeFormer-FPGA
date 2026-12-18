`timescale 1ns/1ps

// One 512x72 single-port segment in an explicit odd/even activation bank.
// An epoch is exclusively active (read) or inactive (write), so a physical
// parity bank performs at most one operation per cycle.
module v5_p24_tiled_activation_sp_segment #(
    parameter integer RECORD_W = 72,
    parameter integer DEPTH = 512,
    parameter integer ADDR_W = 9
)(
    input  logic clk,
    input  logic en,
    input  logic we,
    input  logic [ADDR_W-1:0] addr,
    input  logic [RECORD_W-1:0] wr_data,
    output logic [RECORD_W-1:0] rd_data
);
    (* ram_style = "block" *)
    logic [RECORD_W-1:0] mem [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (en) begin
            if (we)
                mem[addr] <= wr_data;
            else
                rd_data <= mem[addr];
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((RECORD_W != 72) || (DEPTH != 512) || (ADDR_W != 9))
            $fatal(1,
                "P24 parity segment requires frozen 512x72 geometry");
    end
    // synthesis translate_on
`endif
endmodule

// Two-bit whole-slot writes and 32-bit synchronous reads. Each read row
// contains 16 independently written P24 slots; no read-modify-write occurs.
// The explicit concatenated address enables mixed-width block RAM inference.
module v5_p24_support_bram_2w32r (
    input logic clk,
    input logic wr_en,
    input logic [12:0] wr_addr,
    input logic [1:0] wr_data,
    input logic rd_en,
    input logic [8:0] rd_addr,
    output logic [31:0] rd_data
);
    (* ram_style = "block" *) logic [1:0] mem [0:8191];
    always_ff @(posedge clk)
        if (wr_en) mem[wr_addr] <= wr_data;
    always_ff @(posedge clk)
        if (rd_en)
            for (integer i=0;i<16;i=i+1)
                rd_data[i*2 +: 2] <= mem[{rd_addr, 4'(i)}];
endmodule

// Production spike-only activation store for one P24 compute cluster.
//
// Logical record:
//   24 lanes x 3-bit spike = 72 bits.
// Logical address:
//   position * ceil(768/24) + tile = position * 32 + tile.
//
// Each epoch is split into two explicit record banks.  Opposite-bank
// read requests use the two banks concurrently.  Same-parity requests are
// deterministic: channel 0 wins the first cycle and channel 1 remains
// unaccepted until the next cycle.  A stalled response locks its parity bank,
// so a later read can never overwrite the synchronous RAM output being held.
//
// The inactive epoch accepts one whole 72-bit record each cycle.  Tail8 and
// Tail16 records canonicalize all unused high lanes to zero before RAM; no
// byte mask and no scalar read/modify/write path exists.
module v5_p24_tiled_activation_store #(
    parameter integer POSITIONS = 196,
    parameter integer MAX_CHANNELS = 768,
    parameter integer TILE_CHANNELS = 24,
    // Optional write-time exact event-support synopsis.  Disabled builds
    // expose an all-one mask so any accidentally connected scheduler fails
    // open to the original dense request stream.
    parameter integer ENABLE_EXACT_EVENT_SUPPORT = 0,
    // Each canonical32 group straddles two P24 records. Store one OR per
    // fragment (48 bits/position), rather than per eight channels (96 bits).
    // Default enabled; zero selects the legacy exact synopsis for A/B tests.
    parameter integer ENABLE_COMPACT_EVENT_SUPPORT = 1,
    // Synchronous metadata response, exactly one clock after query position.
    // Payload ports are unchanged. A caller must prefetch the next position.
    parameter integer ENABLE_BRAM_EVENT_SUPPORT = 0,
    // Only metadata is capacity-limited; payload geometry is unchanged.
    parameter integer EVENT_SUPPORT_POSITIONS = POSITIONS,
    // Default-off P331 extension.  When enabled, a consumer must acquire an
    // explicit read lease for one published physical epoch.  The lease freezes
    // the payload and support-query selector and blocks all write/swap traffic
    // until every read response has drained and the lease is released.
    parameter integer ENABLE_DUAL_RESIDENT_READ_SELECT = 0,
    // 2026-09-15: preserve tile-pair row addresses, but invert the physical
    // bank on odd spatial positions. Adjacent DW taps can then read together;
    // writes and both read ports must use the same bijective mapping.
    parameter integer ENABLE_SPATIAL_BANK_XOR = 0,
    parameter integer MAX_SUPPORT_GROUPS = 36,
    parameter integer RECORD_W = TILE_CHANNELS * 3,
    parameter integer TILE_COUNT =
        (MAX_CHANNELS + TILE_CHANNELS - 1) / TILE_CHANNELS,
    parameter integer TILE_W =
        (TILE_COUNT <= 1) ? 1 : $clog2(TILE_COUNT),
    parameter integer POS_W =
        (POSITIONS <= 1) ? 1 : $clog2(POSITIONS),
    parameter integer RECORDS = POSITIONS * TILE_COUNT,
    parameter integer ADDR_W =
        (RECORDS <= 1) ? 1 : $clog2(RECORDS)
)(
    input  logic clk,
    input  logic rst_n,

    input  logic wr_valid,
    output logic wr_ready,
    input  logic [POS_W-1:0] wr_position,
    input  logic [TILE_W-1:0] wr_tile,
    input  logic [4:0] wr_valid_lanes,
    input  logic [RECORD_W-1:0] wr_data,

    input  logic swap_valid,
    output logic swap_ready,
    output logic swap_done,
    output logic active_valid,
    output logic active_epoch,
    output logic write_epoch,

    input  logic resident_select_valid,
    output logic resident_select_ready,
    input  logic resident_select_epoch,
    input  logic resident_release_valid,
    output logic resident_release_ready,
    output logic resident_select_active,
    output logic resident_selected_epoch,
    output logic [1:0] resident_epoch_valid,

    // Asynchronous support query for the active epoch.  Each low-order bit is
    // one iff at least one canonicalized 3-bit spike in the corresponding
    // 32-channel group is nonzero.  Groups above MAX_CHANNELS are exact zero
    // when support is enabled.  Invalid queries return all ones and valid=0.
    input  logic [POS_W-1:0] support_query_position,
    output logic [MAX_SUPPORT_GROUPS-1:0] support_query_mask,
    output logic support_query_valid,

    input  logic rd0_req_valid,
    output logic rd0_req_ready,
    input  logic [ADDR_W-1:0] rd0_req_addr,
    output logic rd0_rsp_valid,
    input  logic rd0_rsp_ready,
    output logic [ADDR_W-1:0] rd0_rsp_addr,
    output logic [RECORD_W-1:0] rd0_rsp_data,

    input  logic rd1_req_valid,
    output logic rd1_req_ready,
    input  logic [ADDR_W-1:0] rd1_req_addr,
    output logic rd1_rsp_valid,
    input  logic rd1_rsp_ready,
    output logic [ADDR_W-1:0] rd1_rsp_addr,
    output logic [RECORD_W-1:0] rd1_rsp_data
);
    localparam integer PARITY_DEPTH = (RECORDS + 1) / 2;
    localparam integer PARITY_ADDR_W =
        (PARITY_DEPTH <= 1) ? 1 : $clog2(PARITY_DEPTH);
    localparam integer SEGMENT_DEPTH = 512;
    localparam integer SEGMENT_OFFSET_W = 9;
    localparam integer SEGMENTS =
        (PARITY_DEPTH + SEGMENT_DEPTH - 1) / SEGMENT_DEPTH;
    localparam integer SEGMENT_W =
        (SEGMENTS <= 1) ? 1 : $clog2(SEGMENTS);
    localparam integer SUPPORT_CHUNK_CHANNELS = 8;
    localparam integer SUPPORT_CHUNKS_PER_RECORD =
        TILE_CHANNELS / SUPPORT_CHUNK_CHANNELS;
    localparam integer SUPPORT_CHUNK_COUNT =
        (MAX_CHANNELS + SUPPORT_CHUNK_CHANNELS - 1) /
        SUPPORT_CHUNK_CHANNELS;
    localparam integer SUPPORT_GROUP_COUNT =
        (MAX_CHANNELS + 31) / 32;
    localparam integer SUPPORT_GROUP_ADDR_W =
        (SUPPORT_GROUP_COUNT <= 1) ? 1 : $clog2(SUPPORT_GROUP_COUNT);
    localparam integer SUPPORT_CHUNK_ADDR_W =
        (SUPPORT_CHUNK_COUNT <= 1) ? 1 : $clog2(SUPPORT_CHUNK_COUNT);

    logic [RECORD_W-1:0] e0_even_segment_q [0:SEGMENTS-1];
    logic [RECORD_W-1:0] e0_odd_segment_q [0:SEGMENTS-1];
    logic [RECORD_W-1:0] e1_even_segment_q [0:SEGMENTS-1];
    logic [RECORD_W-1:0] e1_odd_segment_q [0:SEGMENTS-1];

    logic read_epoch_q;
    logic write_epoch_q;
    logic write_dirty_q;
    logic [1:0] epoch_valid_q;
    logic resident_select_active_q;
    logic resident_select_epoch_q;
    logic selected_read_epoch;
    logic selected_read_valid;
    logic resident_select_fire;
    logic resident_release_fire;

    // A P24 record owns three eight-channel support bits. Bank by its
    // compile-time tile number so every RAM has a whole-word write, instead
    // of three dynamic bit writes into four 32-channel planes. Read mapping
    // back to 32-channel groups is constant wiring plus four-input ORs.
    // No reset: publication requires the same complete writes as payload RAM.
    wire [SUPPORT_GROUP_COUNT-1:0] support_groups_e0;
    wire [SUPPORT_GROUP_COUNT-1:0] support_groups_e1;
    wire support_sync_valid;
    wire support_sync_exact;
    wire support_sync_epoch;

    // Replaceable input capture stage.  wr_ready has no address/pack cone.
    logic raw_valid_q;
    logic [POS_W-1:0] raw_position_q;
    logic [TILE_W-1:0] raw_tile_q;
    logic [4:0] raw_valid_lanes_q;
    logic [RECORD_W-1:0] raw_data_q;

    // Final whole-record command stage.
    (* max_fanout = 8 *) logic cmd_valid_q;
    (* max_fanout = 8 *) logic [ADDR_W-1:0] cmd_addr_q;
    logic [4:0] cmd_valid_lanes_q;
    // Each bit feeds all 28 physical epoch/parity/segment BRAMs.  Explicit
    // register replication keeps those write-data nets local at 200 MHz.
    (* max_fanout = 4 *) logic [RECORD_W-1:0] cmd_data_q;
    logic [POS_W-1:0] cmd_position_q;
    logic [TILE_W-1:0] cmd_tile_q;
    logic [SUPPORT_CHUNKS_PER_RECORD-1:0] cmd_chunk_support;
    logic [RECORD_W-1:0] packed_raw_data;
    logic raw_contract_ok;
    logic raw_spikes_ok;

    logic wr_fire;
    logic process_fire;
    logic swap_fire;
    logic rd0_req_fire;
    logic rd0_rsp_fire;
    logic rd1_req_fire;
    logic rd1_rsp_fire;

    // Elastic BRAM-output capture.  The internal stage owns the synchronous
    // BRAM output; the external stage removes the seven-segment/epoch/parity
    // mux from the module boundary while preserving one request per cycle.
    logic rd0_int_valid_q;
    logic rd0_int_ready;
    logic rd0_int_fire;
    logic [ADDR_W-1:0] rd0_int_addr_q;
    logic rd0_int_parity_q;
    logic [SEGMENT_W-1:0] rd0_int_segment_q;
    logic rd0_int_epoch_q;
    logic [RECORD_W-1:0] rd0_int_data;
    logic rd1_int_valid_q;
    logic rd1_int_ready;
    logic rd1_int_fire;
    logic [ADDR_W-1:0] rd1_int_addr_q;
    logic rd1_int_parity_q;
    logic [SEGMENT_W-1:0] rd1_int_segment_q;
    logic rd1_int_epoch_q;
    logic [RECORD_W-1:0] rd1_int_data;

    logic rd0_slot_available;
    logic rd1_slot_available;
    logic even_bank_stalled;
    logic odd_bank_stalled;
    logic rd0_bank_available;
    logic rd1_bank_available;
    logic same_parity_conflict;

    logic cmd_parity;
    logic [PARITY_ADDR_W-1:0] cmd_parity_row;
    logic [SEGMENT_W-1:0] cmd_segment;
    logic [SEGMENT_OFFSET_W-1:0] cmd_offset;

    logic rd0_req_parity;
    logic [PARITY_ADDR_W-1:0] rd0_req_row;
    logic [SEGMENT_W-1:0] rd0_req_segment;
    logic [SEGMENT_OFFSET_W-1:0] rd0_req_offset;
    logic rd1_req_parity;
    logic [PARITY_ADDR_W-1:0] rd1_req_row;
    logic [SEGMENT_W-1:0] rd1_req_segment;
    logic [SEGMENT_OFFSET_W-1:0] rd1_req_offset;

    logic even_read_fire;
    logic odd_read_fire;
    logic [SEGMENT_W-1:0] even_read_segment;
    logic [SEGMENT_OFFSET_W-1:0] even_read_offset;
    logic [SEGMENT_W-1:0] odd_read_segment;
    logic [SEGMENT_OFFSET_W-1:0] odd_read_offset;

    integer raw_lane_i;
    integer support_query_group_i;
    integer support_prepare_chunk_i;

    assign active_epoch = read_epoch_q;
    assign write_epoch = write_epoch_q;
    assign resident_epoch_valid = epoch_valid_q;
    assign resident_select_active =
        (ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
        resident_select_active_q;
    assign resident_selected_epoch =
        (ENABLE_DUAL_RESIDENT_READ_SELECT != 0) ?
        resident_select_epoch_q : read_epoch_q;
    assign selected_read_epoch =
        (ENABLE_DUAL_RESIDENT_READ_SELECT != 0) ?
        resident_select_epoch_q : read_epoch_q;
    assign selected_read_valid =
        (ENABLE_DUAL_RESIDENT_READ_SELECT != 0) ?
        (resident_select_active_q &&
         epoch_valid_q[resident_select_epoch_q]) : active_valid;

    // A selection request is accepted only at a completely quiescent store.
    // Explicitly giving writes and swaps priority makes illegal overlap
    // fail-closed (READY low) instead of accepting two ownership changes.
    assign resident_select_ready =
        (ENABLE_DUAL_RESIDENT_READ_SELECT != 0) && rst_n &&
        !resident_select_active_q &&
        epoch_valid_q[resident_select_epoch] &&
        !wr_valid && !swap_valid &&
        !raw_valid_q && !cmd_valid_q &&
        !rd0_int_valid_q && !rd1_int_valid_q &&
        !rd0_rsp_valid && !rd1_rsp_valid;
    assign resident_select_fire =
        resident_select_valid && resident_select_ready;
    assign resident_release_ready =
        (ENABLE_DUAL_RESIDENT_READ_SELECT != 0) && rst_n &&
        resident_select_active_q &&
        !rd0_int_valid_q && !rd1_int_valid_q &&
        !rd0_rsp_valid && !rd1_rsp_valid;
    assign resident_release_fire =
        resident_release_valid && resident_release_ready;

    // The query has no handshake and therefore cannot add a READY path.  A
    // disabled feature, inactive epoch, or out-of-range position always
    // returns the conservative dense mask.  Once enabled and valid, only the
    // physically representable 32-channel groups are driven; upper bits are
    // exact zero because MAX_CHANNELS contains no corresponding channels.
    generate
        if ((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_BRAM_EVENT_SUPPORT != 0)) begin : g_support_bram
            logic [1:0] slot_write;
            wire [63:0] slots_read;
            logic query_valid_q, query_exact_q, query_epoch_q;
            wire [4:0] slot_tile = 5'(cmd_tile_q);
            wire [12:0] slot_write_address =
                {write_epoch_q, 8'(cmd_position_q), slot_tile[3:0]};
            wire [8:0] slot_read_address =
                {selected_read_epoch, 8'(support_query_position)};
            wire slot_write_enable = rst_n && process_fire &&
                ($unsigned(cmd_position_q) < EVENT_SUPPORT_POSITIONS);
            always_comb begin
                case (slot_tile[1:0])
                    2'd0, 2'd3: slot_write = {1'b0, (|cmd_data_q)};
                    2'd1: slot_write = {(|cmd_data_q[71:24]), (|cmd_data_q[23:0])};
                    default: slot_write = {(|cmd_data_q[71:48]), (|cmd_data_q[47:0])};
                endcase
            end
            for (genvar bank=0;bank<2;bank=bank+1) begin : g_bank
                v5_p24_support_bram_2w32r u_ram (
                    .clk(clk), .wr_en(slot_write_enable && slot_tile[4] == 1'(bank)),
                    .wr_addr(slot_write_address), .wr_data(slot_write),
                    .rd_en(rst_n), .rd_addr(slot_read_address),
                    .rd_data(slots_read[bank*32 +: 32])
                );
            end
            // [P24a:OR24,0][P24b:OR8,OR16][P24c:OR16,OR8][P24d:OR24,0]
            // reconstructs three exact canonical32 support bits per quartet.
            for (genvar group_i=0;group_i<SUPPORT_GROUP_COUNT;group_i=group_i+1) begin : g_group
                localparam integer FIRST = (group_i/3)*8 + ((group_i%3==0)?0:((group_i%3==1)?3:5));
                localparam integer SECOND = (group_i/3)*8 + ((group_i%3==0)?2:((group_i%3==1)?4:6));
                wire first_bit = (FIRST/2 < TILE_COUNT) ? slots_read[FIRST] : 1'b0;
                wire second_bit = (SECOND/2 < TILE_COUNT) ? slots_read[SECOND] : 1'b0;
                assign support_groups_e0[group_i] = first_bit | second_bit;
                assign support_groups_e1[group_i] = first_bit | second_bit;
            end
            always_ff @(posedge clk) begin
                if (!rst_n) begin
                    query_valid_q <= 1'b0;
                    query_exact_q <= 1'b0;
                    query_epoch_q <= 1'b0;
                end else begin
                    query_valid_q <= selected_read_valid &&
                        ($unsigned(support_query_position) < POSITIONS);
                    query_exact_q <= ($unsigned(support_query_position) < EVENT_SUPPORT_POSITIONS);
                    query_epoch_q <= selected_read_epoch;
                end
            end
            assign support_sync_valid = query_valid_q;
            assign support_sync_exact = query_exact_q;
            assign support_sync_epoch = query_epoch_q;
            // synthesis translate_off
            initial begin
                if (POSITIONS>256 || EVENT_SUPPORT_POSITIONS>256 || TILE_COUNT>32 || TILE_CHANNELS!=24)
                    $fatal(1,"Support BRAM requires <=256 positions, <=32 P24 tiles");
            end
            // synthesis translate_on
        end else if ((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_COMPACT_EVENT_SUPPORT != 0)) begin : g_support_fragments
            wire [2*SUPPORT_GROUP_COUNT-1:0] fragments_e0, fragments_e1;
            for (genvar st=0; st<TILE_COUNT; st=st+1) begin : g_tile
                // Four 24-channel records cover three 32-channel groups:
                // [24][8+16][16+8][24]. Each fragment has exactly one writer.
                localparam integer FRAGMENT_W = ((st%4==0)||(st%4==3)) ? 1 : 2;
                localparam integer FRAGMENT_BASE = (st/4)*6 +
                    ((st%4==0) ? 0 : ((st%4==1) ? 1 : ((st%4==2) ? 3 : 5)));
                wire [FRAGMENT_W-1:0] fragment_write;
                if ((st%4==0)||(st%4==3)) begin : g_full24
                    assign fragment_write = |cmd_data_q;
                end else if (st%4==1) begin : g_first8
                    assign fragment_write = {(|cmd_data_q[71:24]), (|cmd_data_q[23:0])};
                end else begin : g_first16
                    assign fragment_write = {(|cmd_data_q[71:48]), (|cmd_data_q[47:0])};
                end
                (* ram_style = "distributed" *)
                logic [FRAGMENT_W-1:0] epoch0 [0:EVENT_SUPPORT_POSITIONS-1];
                (* ram_style = "distributed" *)
                logic [FRAGMENT_W-1:0] epoch1 [0:EVENT_SUPPORT_POSITIONS-1];
                always_ff @(posedge clk) begin
                    if (rst_n && process_fire && cmd_tile_q == TILE_W'(st) &&
                        $unsigned(cmd_position_q) < EVENT_SUPPORT_POSITIONS) begin
                        if (write_epoch_q)
                            epoch1[cmd_position_q] <= fragment_write;
                        else
                            epoch0[cmd_position_q] <= fragment_write;
                    end
                end
                assign fragments_e0[FRAGMENT_BASE +: FRAGMENT_W] = epoch0[support_query_position];
                assign fragments_e1[FRAGMENT_BASE +: FRAGMENT_W] = epoch1[support_query_position];
            end
            for (genvar sg=0; sg<SUPPORT_GROUP_COUNT; sg=sg+1) begin : g_group
                assign support_groups_e0[sg] = |fragments_e0[sg*2 +: 2];
                assign support_groups_e1[sg] = |fragments_e1[sg*2 +: 2];
            end
        end else if (ENABLE_EXACT_EVENT_SUPPORT != 0) begin : g_support_record_banks
            wire [SUPPORT_CHUNK_COUNT-1:0] support_chunks_e0, support_chunks_e1;
            for (genvar st=0; st<TILE_COUNT; st=st+1) begin : g_tile
                (* ram_style = "distributed" *)
                logic [SUPPORT_CHUNKS_PER_RECORD-1:0] epoch0 [0:EVENT_SUPPORT_POSITIONS-1];
                (* ram_style = "distributed" *)
                logic [SUPPORT_CHUNKS_PER_RECORD-1:0] epoch1 [0:EVENT_SUPPORT_POSITIONS-1];
                always_ff @(posedge clk) begin
                    if (rst_n && process_fire && cmd_tile_q == TILE_W'(st) &&
                        $unsigned(cmd_position_q) < EVENT_SUPPORT_POSITIONS) begin
                        if (write_epoch_q)
                            epoch1[cmd_position_q] <= cmd_chunk_support;
                        else
                            epoch0[cmd_position_q] <= cmd_chunk_support;
                    end
                end
                assign support_chunks_e0[st*SUPPORT_CHUNKS_PER_RECORD +: SUPPORT_CHUNKS_PER_RECORD] =
                    epoch0[support_query_position];
                assign support_chunks_e1[st*SUPPORT_CHUNKS_PER_RECORD +: SUPPORT_CHUNKS_PER_RECORD] =
                    epoch1[support_query_position];
            end
            for (genvar sg=0; sg<SUPPORT_GROUP_COUNT; sg=sg+1) begin : g_group
                assign support_groups_e0[sg] = |support_chunks_e0[sg*4 +: 4];
                assign support_groups_e1[sg] = |support_chunks_e1[sg*4 +: 4];
            end
        end else begin : g_no_support_record_banks
            assign support_groups_e0 = '1;
            assign support_groups_e1 = '1;
        end
    endgenerate

    always_comb begin : query_exact_event_support
        support_query_mask = {MAX_SUPPORT_GROUPS{1'b1}};
        if ((ENABLE_EXACT_EVENT_SUPPORT != 0) && (ENABLE_BRAM_EVENT_SUPPORT != 0))
            support_query_valid = rst_n && selected_read_valid && support_sync_valid &&
                (support_sync_epoch == selected_read_epoch);
        else
            support_query_valid = rst_n && selected_read_valid &&
                ($unsigned(support_query_position) < POSITIONS);
        if ((ENABLE_EXACT_EVENT_SUPPORT != 0) && support_query_valid &&
            (((ENABLE_BRAM_EVENT_SUPPORT != 0) && support_sync_exact) ||
             ((ENABLE_BRAM_EVENT_SUPPORT == 0) &&
              ($unsigned(support_query_position) < EVENT_SUPPORT_POSITIONS)))) begin
            support_query_mask = '0;
            for (support_query_group_i=0; support_query_group_i<SUPPORT_GROUP_COUNT;
                 support_query_group_i=support_query_group_i+1) begin
                support_query_mask[support_query_group_i] = selected_read_epoch ?
                    support_groups_e1[support_query_group_i] :
                    support_groups_e0[support_query_group_i];
            end
        end
    end

    assign wr_ready = rst_n && !swap_valid &&
        !((ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
          resident_select_active_q);
    assign wr_fire = wr_valid && wr_ready;
    assign process_fire = rst_n && cmd_valid_q;

    assign swap_ready = rst_n && write_dirty_q &&
                        !((ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
                          (resident_select_active_q ||
                           resident_select_valid)) &&
                        !raw_valid_q && !cmd_valid_q &&
                        !rd0_int_valid_q && !rd1_int_valid_q &&
                        !rd0_rsp_valid && !rd1_rsp_valid;
    assign swap_fire = swap_valid && swap_ready;

    assign rd0_int_ready = !rd0_rsp_valid || rd0_rsp_ready;
    assign rd1_int_ready = !rd1_rsp_valid || rd1_rsp_ready;
    assign rd0_int_fire = rd0_int_valid_q && rd0_int_ready;
    assign rd1_int_fire = rd1_int_valid_q && rd1_int_ready;
    assign rd0_slot_available = !rd0_int_valid_q || rd0_int_ready;
    assign rd1_slot_available = !rd1_int_valid_q || rd1_int_ready;
    // A blocked internal capture owns its parity RAM output.  Once captured,
    // external response backpressure is isolated in ordinary registers.
    assign even_bank_stalled =
        (rd0_int_valid_q && !rd0_int_ready && !rd0_int_parity_q) ||
        (rd1_int_valid_q && !rd1_int_ready && !rd1_int_parity_q);
    assign odd_bank_stalled =
        (rd0_int_valid_q && !rd0_int_ready && rd0_int_parity_q) ||
        (rd1_int_valid_q && !rd1_int_ready && rd1_int_parity_q);

    function automatic logic physical_bank(input logic [ADDR_W-1:0] addr);
        // Shifting is also defined for the one-position, ADDR_W=5 instance.
        // row=addr>>1 retains every bit needed to undo this XOR, so there
        // are no aliases and the logical response address remains unchanged.
        physical_bank = addr[0] ^
            ((ENABLE_SPATIAL_BANK_XOR != 0) ? ((addr >> 5) & 1'b1) : 1'b0);
    endfunction

    assign rd0_req_parity = physical_bank(rd0_req_addr);
    assign rd1_req_parity = physical_bank(rd1_req_addr);
    assign rd0_bank_available = rd0_req_parity ?
                                !odd_bank_stalled : !even_bank_stalled;
    assign rd1_bank_available = rd1_req_parity ?
                                !odd_bank_stalled : !even_bank_stalled;
    assign same_parity_conflict = rd0_req_valid && rd1_req_valid &&
                                  (rd0_req_parity == rd1_req_parity);

    // Channel 0 is the deterministic winner of a same-parity request pair.
    // 261018: the !swap_valid fail-closed term is removed from the read ready
    // path.  The swap already requires a fully drained read side (swap_ready
    // checks !rd*_int_valid_q/!rd*_rsp_valid) and the shell only asserts a
    // swap when its providers and operators are idle, so a straggling read
    // accepted while a swap is pending merely delays the swap by its own
    // drain latency.  A RAM read captures its data before any epoch toggle
    // can occur, so the read is always served from the pre-swap epoch.
    // Removing the term takes the shell state decode out of the segment RAM
    // enables/addresses, which was the longest combinational cone here.
    assign rd0_req_ready = rst_n && selected_read_valid &&
        !((ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
          resident_release_valid) &&
        ($unsigned(rd0_req_addr) < RECORDS) && rd0_slot_available &&
        rd0_bank_available;
    assign rd1_req_ready = rst_n && selected_read_valid &&
        !((ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
          resident_release_valid) &&
        ($unsigned(rd1_req_addr) < RECORDS) && rd1_slot_available &&
        rd1_bank_available &&
        !(same_parity_conflict && rd0_req_ready);

    assign rd0_req_fire = rd0_req_valid && rd0_req_ready;
    assign rd1_req_fire = rd1_req_valid && rd1_req_ready;
    assign rd0_rsp_fire = rd0_rsp_valid && rd0_rsp_ready;
    assign rd1_rsp_fire = rd1_rsp_valid && rd1_rsp_ready;

    assign cmd_parity = physical_bank(cmd_addr_q);
    assign cmd_parity_row = PARITY_ADDR_W'(cmd_addr_q >> 1);
    assign cmd_segment =
        SEGMENT_W'(cmd_parity_row >> SEGMENT_OFFSET_W);
    assign cmd_offset = SEGMENT_OFFSET_W'(cmd_parity_row);

    assign rd0_req_row = PARITY_ADDR_W'(rd0_req_addr >> 1);
    assign rd0_req_segment =
        SEGMENT_W'(rd0_req_row >> SEGMENT_OFFSET_W);
    assign rd0_req_offset = SEGMENT_OFFSET_W'(rd0_req_row);
    assign rd1_req_row = PARITY_ADDR_W'(rd1_req_addr >> 1);
    assign rd1_req_segment =
        SEGMENT_W'(rd1_req_row >> SEGMENT_OFFSET_W);
    assign rd1_req_offset = SEGMENT_OFFSET_W'(rd1_req_row);

    assign even_read_fire =
        (rd0_req_fire && !rd0_req_parity) ||
        (rd1_req_fire && !rd1_req_parity);
    assign odd_read_fire =
        (rd0_req_fire && rd0_req_parity) ||
        (rd1_req_fire && rd1_req_parity);
    // An address is meaningful only when the parity bank actually reads.
    // Pick the eligible channel before the common bank/global acceptance
    // gates. If channel 1 fires on this bank, those gates are already true;
    // channel 0 wins exactly when it has a valid, in-range request and a slot.
    // This keeps the other channel's response READY off BRAM address pins.
    logic rd0_address_candidate;
    assign rd0_address_candidate = rd0_req_valid &&
        ($unsigned(rd0_req_addr) < RECORDS) && rd0_slot_available;
    assign even_read_segment =
        (rd0_address_candidate && !rd0_req_parity) ?
        rd0_req_segment : rd1_req_segment;
    assign even_read_offset =
        (rd0_address_candidate && !rd0_req_parity) ?
        rd0_req_offset : rd1_req_offset;
    assign odd_read_segment =
        (rd0_address_candidate && rd0_req_parity) ?
        rd0_req_segment : rd1_req_segment;
    assign odd_read_offset =
        (rd0_address_candidate && rd0_req_parity) ?
        rd0_req_offset : rd1_req_offset;
`ifdef V5_SIM_ASSERTS
    always @(posedge clk) if (rst_n) begin
        if (even_read_fire && {even_read_segment,even_read_offset} !==
            ((rd0_req_fire && !rd0_req_parity) ?
                {rd0_req_segment,rd0_req_offset} :
                {rd1_req_segment,rd1_req_offset}))
            $fatal(1,"ACTIVATION_EVEN_BANK_ADDRESS_OWNER_MISMATCH");
        if (odd_read_fire && {odd_read_segment,odd_read_offset} !==
            ((rd0_req_fire && rd0_req_parity) ?
                {rd0_req_segment,rd0_req_offset} :
                {rd1_req_segment,rd1_req_offset}))
            $fatal(1,"ACTIVATION_ODD_BANK_ADDRESS_OWNER_MISMATCH");
    end
`endif

    assign rd0_int_data = rd0_int_epoch_q ?
        (rd0_int_parity_q ?
         e1_odd_segment_q[rd0_int_segment_q] :
         e1_even_segment_q[rd0_int_segment_q]) :
        (rd0_int_parity_q ?
         e0_odd_segment_q[rd0_int_segment_q] :
         e0_even_segment_q[rd0_int_segment_q]);
    assign rd1_int_data = rd1_int_epoch_q ?
        (rd1_int_parity_q ?
         e1_odd_segment_q[rd1_int_segment_q] :
         e1_even_segment_q[rd1_int_segment_q]) :
        (rd1_int_parity_q ?
         e0_odd_segment_q[rd1_int_segment_q] :
         e0_even_segment_q[rd1_int_segment_q]);

    // Tail records are canonicalized before storage.  Inactive input lanes
    // may contain arbitrary values; the stored high lanes are always zero.
    always_comb begin
        packed_raw_data = '0;
        unique case (raw_valid_lanes_q)
            5'd8: packed_raw_data[8*3-1:0] = raw_data_q[8*3-1:0];
            5'd16: packed_raw_data[16*3-1:0] = raw_data_q[16*3-1:0];
            5'd24: packed_raw_data = raw_data_q;
            default: packed_raw_data = '0;
        endcase
    end

    // Support is derived from cmd_data_q, not the raw input.  Tail8/Tail16
    // poison in inactive lanes has already been canonicalized to zero at this
    // point, so a zero certificate is bit-exact.
    always_comb begin : prepare_exact_event_support_write
        for (support_prepare_chunk_i = 0;
             support_prepare_chunk_i < SUPPORT_CHUNKS_PER_RECORD;
             support_prepare_chunk_i = support_prepare_chunk_i + 1) begin
            cmd_chunk_support[support_prepare_chunk_i] =
                |cmd_data_q[
                    support_prepare_chunk_i*SUPPORT_CHUNK_CHANNELS*3 +:
                    SUPPORT_CHUNK_CHANNELS*3];
        end
    end

    always_comb begin : check_raw_contract
        raw_spikes_ok = 1'b1;
        for (raw_lane_i = 0; raw_lane_i < TILE_CHANNELS;
             raw_lane_i = raw_lane_i + 1) begin
            if ((raw_lane_i < raw_valid_lanes_q) &&
                (raw_data_q[raw_lane_i*3 +: 3] > 3'd4))
                raw_spikes_ok = 1'b0;
        end
        raw_contract_ok =
            ((raw_valid_lanes_q == 5'd8) ||
             (raw_valid_lanes_q == 5'd16) ||
             (raw_valid_lanes_q == 5'd24)) &&
            ($unsigned(raw_position_q) < POSITIONS) &&
            ($unsigned(raw_tile_q) < TILE_COUNT) && raw_spikes_ok;
    end

    genvar segment;
    generate
        for (segment = 0; segment < SEGMENTS;
             segment = segment + 1) begin : g_segment
            logic e0_even_wr;
            logic e0_odd_wr;
            logic e1_even_wr;
            logic e1_odd_wr;
            logic e0_even_rd;
            logic e0_odd_rd;
            logic e1_even_rd;
            logic e1_odd_rd;

            assign e0_even_wr = process_fire && !write_epoch_q &&
                !cmd_parity && (cmd_segment == SEGMENT_W'(segment));
            assign e0_odd_wr = process_fire && !write_epoch_q &&
                cmd_parity && (cmd_segment == SEGMENT_W'(segment));
            assign e1_even_wr = process_fire && write_epoch_q &&
                !cmd_parity && (cmd_segment == SEGMENT_W'(segment));
            assign e1_odd_wr = process_fire && write_epoch_q &&
                cmd_parity && (cmd_segment == SEGMENT_W'(segment));
            assign e0_even_rd = even_read_fire && !selected_read_epoch &&
                (even_read_segment == SEGMENT_W'(segment));
            assign e0_odd_rd = odd_read_fire && !selected_read_epoch &&
                (odd_read_segment == SEGMENT_W'(segment));
            assign e1_even_rd = even_read_fire && selected_read_epoch &&
                (even_read_segment == SEGMENT_W'(segment));
            assign e1_odd_rd = odd_read_fire && selected_read_epoch &&
                (odd_read_segment == SEGMENT_W'(segment));

            v5_p24_tiled_activation_sp_segment u_e0_even (
                .clk(clk), .en(e0_even_wr || e0_even_rd),
                .we(e0_even_wr),
                .addr(e0_even_wr ? cmd_offset : even_read_offset),
                .wr_data(cmd_data_q), .rd_data(e0_even_segment_q[segment])
            );
            v5_p24_tiled_activation_sp_segment u_e0_odd (
                .clk(clk), .en(e0_odd_wr || e0_odd_rd),
                .we(e0_odd_wr),
                .addr(e0_odd_wr ? cmd_offset : odd_read_offset),
                .wr_data(cmd_data_q), .rd_data(e0_odd_segment_q[segment])
            );
            v5_p24_tiled_activation_sp_segment u_e1_even (
                .clk(clk), .en(e1_even_wr || e1_even_rd),
                .we(e1_even_wr),
                .addr(e1_even_wr ? cmd_offset : even_read_offset),
                .wr_data(cmd_data_q), .rd_data(e1_even_segment_q[segment])
            );
            v5_p24_tiled_activation_sp_segment u_e1_odd (
                .clk(clk), .en(e1_odd_wr || e1_odd_rd),
                .we(e1_odd_wr),
                .addr(e1_odd_wr ? cmd_offset : odd_read_offset),
                .wr_data(cmd_data_q), .rd_data(e1_odd_segment_q[segment])
            );
        end
    endgenerate

    always_ff @(posedge clk) begin
        swap_done <= 1'b0;
        if (!rst_n) begin
            read_epoch_q <= 1'b1;
            write_epoch_q <= 1'b0;
            write_dirty_q <= 1'b0;
            epoch_valid_q <= 2'b00;
            resident_select_active_q <= 1'b0;
            resident_select_epoch_q <= 1'b0;
            active_valid <= 1'b0;
            raw_valid_q <= 1'b0;
            cmd_valid_q <= 1'b0;
            swap_done <= 1'b0;
            rd0_int_valid_q <= 1'b0;
            rd0_rsp_valid <= 1'b0;
            rd0_rsp_addr <= '0;
            rd0_rsp_data <= '0;
            rd1_int_valid_q <= 1'b0;
            rd1_rsp_valid <= 1'b0;
            rd1_rsp_addr <= '0;
            rd1_rsp_data <= '0;
        end else begin
            if (resident_select_fire) begin
                resident_select_active_q <= 1'b1;
                resident_select_epoch_q <= resident_select_epoch;
            end else if (resident_release_fire) begin
                resident_select_active_q <= 1'b0;
            end

            raw_valid_q <= wr_fire;
            if (wr_fire) begin
                epoch_valid_q[write_epoch_q] <= 1'b0;
                raw_position_q <= wr_position;
                raw_tile_q <= wr_tile;
                raw_valid_lanes_q <= wr_valid_lanes;
                raw_data_q <= wr_data;
            end

            cmd_valid_q <= raw_valid_q;
            if (raw_valid_q) begin
                cmd_addr_q <= ADDR_W'(
                    (ADDR_W'(raw_position_q) << 5) +
                    ADDR_W'(raw_tile_q));
                cmd_position_q <= raw_position_q;
                cmd_tile_q <= raw_tile_q;
                cmd_valid_lanes_q <= raw_valid_lanes_q;
                cmd_data_q <= packed_raw_data;
            end

            if (process_fire) begin
                write_dirty_q <= 1'b1;
            end

            if (swap_fire) begin
                epoch_valid_q[write_epoch_q] <= 1'b1;
                read_epoch_q <= write_epoch_q;
                write_epoch_q <= read_epoch_q;
                write_dirty_q <= 1'b0;
                active_valid <= 1'b1;
                swap_done <= 1'b1;
            end

            if (rd0_req_fire) begin
                rd0_int_valid_q <= 1'b1;
                rd0_int_addr_q <= rd0_req_addr;
                rd0_int_parity_q <= rd0_req_parity;
                rd0_int_segment_q <= rd0_req_segment;
                rd0_int_epoch_q <= selected_read_epoch;
            end else if (rd0_int_fire) begin
                rd0_int_valid_q <= 1'b0;
            end
            if (rd0_int_fire) begin
                rd0_rsp_valid <= 1'b1;
                rd0_rsp_addr <= rd0_int_addr_q;
                rd0_rsp_data <= rd0_int_data;
            end else if (rd0_rsp_fire) begin
                rd0_rsp_valid <= 1'b0;
            end

            if (rd1_req_fire) begin
                rd1_int_valid_q <= 1'b1;
                rd1_int_addr_q <= rd1_req_addr;
                rd1_int_parity_q <= rd1_req_parity;
                rd1_int_segment_q <= rd1_req_segment;
                rd1_int_epoch_q <= selected_read_epoch;
            end else if (rd1_int_fire) begin
                rd1_int_valid_q <= 1'b0;
            end
            if (rd1_int_fire) begin
                rd1_rsp_valid <= 1'b1;
                rd1_rsp_addr <= rd1_int_addr_q;
                rd1_rsp_data <= rd1_int_data;
            end else if (rd1_rsp_fire) begin
                rd1_rsp_valid <= 1'b0;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic rd0_stalled_q;
    logic [ADDR_W-1:0] rd0_hold_addr_q;
    logic [RECORD_W-1:0] rd0_hold_data_q;
    logic rd1_stalled_q;
    logic [ADDR_W-1:0] rd1_hold_addr_q;
    logic [RECORD_W-1:0] rd1_hold_data_q;

    initial begin
        if ((MAX_CHANNELS != 768) || (TILE_CHANNELS != 24) ||
            (TILE_COUNT != 32) || (RECORD_W != 72))
            $fatal(1,
                "P24 tiled activation geometry must be 768/24/32/72");
        if ((POSITIONS < 1) || (SEGMENTS < 1))
            $fatal(1, "P24 tiled activation invalid depth");
        if (EVENT_SUPPORT_POSITIONS < 1 || EVENT_SUPPORT_POSITIONS > POSITIONS)
            $fatal(1,"EVENT_SUPPORT_POSITIONS outside payload capacity");
        if ((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24 tiled activation invalid support parameter");
        if ((ENABLE_COMPACT_EVENT_SUPPORT != 0) &&
            (ENABLE_COMPACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24 tiled activation invalid compact support parameter");
        if ((ENABLE_SPATIAL_BANK_XOR != 0) &&
            (ENABLE_SPATIAL_BANK_XOR != 1))
            $fatal(1, "P24 tiled activation invalid spatial bank parameter");
        if ((ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
            (ENABLE_DUAL_RESIDENT_READ_SELECT != 1))
            $fatal(1,
                "P24 tiled activation invalid dual-resident parameter");
        if ((MAX_SUPPORT_GROUPS < SUPPORT_GROUP_COUNT) ||
            (SUPPORT_CHUNKS_PER_RECORD != 3) ||
            (SUPPORT_CHUNK_COUNT != TILE_COUNT*SUPPORT_CHUNKS_PER_RECORD))
            $fatal(1, "P24 tiled activation invalid support geometry");
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            rd0_stalled_q <= 1'b0;
            rd0_hold_addr_q <= '0;
            rd0_hold_data_q <= '0;
            rd1_stalled_q <= 1'b0;
            rd1_hold_addr_q <= '0;
            rd1_hold_data_q <= '0;
        end else begin
            if (read_epoch_q == write_epoch_q)
                $fatal(1, "P24 activation epoch ownership collapsed");
            if (raw_valid_q && !raw_contract_ok)
                $fatal(1,
                    "P24 activation invalid raw record pos=%0d tile=%0d lanes=%0d",
                    raw_position_q, raw_tile_q, raw_valid_lanes_q);
            if (process_fire &&
                (((cmd_valid_lanes_q == 5'd8) &&
                  (cmd_data_q[RECORD_W-1:8*3] != '0)) ||
                 ((cmd_valid_lanes_q == 5'd16) &&
                  (cmd_data_q[RECORD_W-1:16*3] != '0))))
                $fatal(1, "P24 activation tail high lanes are not zero");
            if (process_fire && (write_epoch_q == read_epoch_q))
                $fatal(1, "P24 activation write hit active epoch");
            if ((ENABLE_DUAL_RESIDENT_READ_SELECT != 0) &&
                resident_select_active_q &&
                (wr_fire || process_fire || swap_fire))
                $fatal(1,
                    "P24 activation mutation accepted during resident lease");
            if (resident_select_fire &&
                !epoch_valid_q[resident_select_epoch])
                $fatal(1,
                    "P24 activation selected unpublished resident epoch");
            if (swap_fire &&
                (raw_valid_q || cmd_valid_q ||
                 rd0_rsp_valid || rd1_rsp_valid))
                $fatal(1, "P24 activation swap with pending transaction");
            if (rd0_req_valid && selected_read_valid &&
                ($unsigned(rd0_req_addr) >= RECORDS))
                $fatal(1, "P24 activation read0 address out of range");
            if (rd1_req_valid && selected_read_valid &&
                ($unsigned(rd1_req_addr) >= RECORDS))
                $fatal(1, "P24 activation read1 address out of range");
            if (rd0_req_fire && rd1_req_fire &&
                (rd0_req_parity == rd1_req_parity))
                $fatal(1,
                    "P24 activation accepted two same-parity reads");

            if (rd0_stalled_q &&
                ((!rd0_rsp_valid) ||
                 (rd0_rsp_addr !== rd0_hold_addr_q) ||
                 (rd0_rsp_data !== rd0_hold_data_q)))
                $fatal(1,
                    "P24 activation read0 response changed while stalled");
            rd0_stalled_q <= rd0_rsp_valid && !rd0_rsp_ready;
            if (rd0_rsp_valid && !rd0_rsp_ready) begin
                rd0_hold_addr_q <= rd0_rsp_addr;
                rd0_hold_data_q <= rd0_rsp_data;
            end

            if (rd1_stalled_q &&
                ((!rd1_rsp_valid) ||
                 (rd1_rsp_addr !== rd1_hold_addr_q) ||
                 (rd1_rsp_data !== rd1_hold_data_q)))
                $fatal(1,
                    "P24 activation read1 response changed while stalled");
            rd1_stalled_q <= rd1_rsp_valid && !rd1_rsp_ready;
            if (rd1_rsp_valid && !rd1_rsp_ready) begin
                rd1_hold_addr_q <= rd1_rsp_addr;
                rd1_hold_data_q <= rd1_rsp_data;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
