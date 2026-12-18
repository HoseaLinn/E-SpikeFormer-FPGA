`timescale 1ns/1ps

// One collision-free support bank.  The memory contains one canonical
// eight-bit support word per resident pixel.  Port A accepts the completed
// write-time reduction of all native P24 records for that pixel; port B serves
// one K1/K3 mask lookup every cycle.  The geometry certificate guarantees
// that the nine taps of a 3x3 window select nine different banks.
module v5_p24_conv_exact_event_support_bank #(
    parameter integer DEPTH = 1024,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [7:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [7:0] rd_data_q
);
    (* ram_style = "block", ram_decomp = "power" *)
    logic [7:0] memory [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[wr_addr] <= wr_data;
        if (rd_en)
            rd_data_q <= memory[rd_addr];
    end
endmodule


// G2 Exact Event-Support Scheduling sidecar for the resident Conv provider.
//
// Native activation storage is P24 (24 three-bit spike codes per record),
// while the dense replay scheduler consumes flattened groups of 32 scalars.
// At load time this block OR-reduces each valid eight-channel chunk and packs
// the resulting canonical C32 support into one eight-bit word per pixel:
//
//   support[p][g] = OR_{c=32g..min(32g+31,C)-1} (spike[p][c] != 0)
//
// A K1 query selects one word.  A K3 query selects nine words through the
// certified bank mapping bank=(column+4*row) mod 16.  Dense C>=32 masks select
// one {tap,C32-group}; dense C16 masks OR two adjacent tap words because one
// flattened 32-scalar group spans two 16-channel taps.  Padding contributes
// exact zero.  Any in-image tap outside the resident stripe, incomplete load,
// unsupported profile, raw-memory mutation, or invalid certificate returns
// the in-range all-one mask (fail open), so the optimization cannot alter a
// mathematical result.
(* use_dsp = "no" *)
module v5_p24_conv_exact_event_support_sidecar #(
    parameter integer BANK_COUNT = 16,
    parameter integer BANK_DEPTH = 1024,
    parameter integer MAX_OUTPUT_POSITIONS = 12544,
    parameter integer MAX_GROUPS = 128,
    parameter integer MAX_CHANNELS = 256,
    parameter integer POS_W =
        (MAX_OUTPUT_POSITIONS <= 1) ? 1 : $clog2(MAX_OUTPUT_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_OUTPUT_POSITIONS <= 1) ? 1 :
        $clog2(MAX_OUTPUT_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer BANK_ADDR_W =
        (BANK_DEPTH <= 1) ? 1 : $clog2(BANK_DEPTH)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    // Configuration is accepted on the parent provider's cfg handshake.
    // reuse_support is legal only for another output-channel tile of the same
    // operator: source geometry and resident activation lifetime are unchanged.
    input  logic cfg_valid,
    input  logic cfg_reuse_support,
    input  logic [15:0] cfg_input_h,
    input  logic [15:0] cfg_input_w,
    input  logic [15:0] cfg_stored_row_base,
    input  logic [15:0] cfg_stored_row_count,
    input  logic [15:0] cfg_output_row_base,
    input  logic [15:0] cfg_output_h,
    input  logic [15:0] cfg_output_w,
    input  logic [POSITION_COUNT_W-1:0] cfg_position_count,
    input  logic [CHANNEL_W-1:0] cfg_input_channels,
    input  logic [GROUP_COUNT_W-1:0] cfg_group_count,
    input  logic [1:0] cfg_kernel_size,
    input  logic [1:0] cfg_stride,
    input  logic [1:0] cfg_padding,
    input  logic cfg_depthwise,

    // Exactly the parent provider's accepted native load stream.  Its contract
    // is address order {row,column,P24-channel-tile}; sequence violations do
    // not fault inference, but revoke the support certificate and fail open.
    input  logic load_fire,
    input  logic [15:0] load_row,
    input  logic [15:0] load_column,
    input  logic [CHANNEL_W-1:0] load_channel_tile,
    // Tail-masked activity for the three native eight-lane chunks.  The
    // parent registers this payload in write stage W1 so neither P24 data nor
    // channel-tile arithmetic can reach support BRAM DI in one cycle.
    input  logic [2:0] load_record_occupancy,

    // PhaseMorph raw physical writes do not carry logical row/column/channel
    // metadata.  Revoke the certificate until a later ordered logical load
    // rebuilds it instead of guessing an unsafe inverse mapping.
    input  logic raw_invalidate,

    input  logic group_mask_start,
    output logic group_mask_valid,
    input  logic group_mask_ready,
    output logic [POS_W-1:0] group_mask_position,
    output logic [MAX_GROUPS-1:0] group_mask_bits,

    output logic busy,
    output logic support_complete,
    output logic support_certificate_valid,
    output logic fault,
    output logic [63:0] masks_emitted,
    output logic [63:0] fallback_masks,
    output logic [63:0] support_words_written
);
    logic [15:0] input_h_q;
    logic [15:0] input_w_q;
    logic [15:0] stored_row_base_q;
    logic [15:0] stored_row_count_q;
    logic [15:0] output_row_base_q;
    logic [15:0] output_h_q;
    logic [15:0] output_w_q;
    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic [CHANNEL_W-1:0] input_channels_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    logic [2:0] kernel_side_q;
    logic [1:0] stride_q;
    logic [1:0] padding_q;
    logic depthwise_q;
    logic [4:0] records_per_pixel_q;
    logic [4:0] row_blocks_q;

    logic build_active_q;
    logic build_sequence_valid_q;
    logic [15:0] expected_load_row_q;
    logic [15:0] expected_load_column_q;
    logic [CHANNEL_W-1:0] expected_load_tile_q;
    logic [7:0] pixel_support_accum_q;

    logic run_active_q;
    logic run_exact_q;
    logic [POS_W-1:0] scan_position_q;
    logic [15:0] scan_output_row_q;
    logic [15:0] scan_output_column_q;

    logic response_valid_q;
    logic [POS_W-1:0] response_position_q;
    logic response_exact_q;
    logic response_unknown_q;
    logic [8:0] response_tap_valid_q;
    logic [3:0] response_tap_bank_q [0:8];
    logic mask_output_valid_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [POS_W-1:0] mask_output_position_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic [MAX_GROUPS-1:0] mask_output_bits_q;
    logic [MAX_GROUPS-1:0] response_mask_bits;

    logic [BANK_COUNT-1:0] support_bank_wr_en;
    logic [BANK_ADDR_W-1:0] support_bank_wr_addr [0:BANK_COUNT-1];
    logic [7:0] support_bank_wr_data [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] support_bank_rd_en;
    logic [BANK_ADDR_W-1:0] support_bank_rd_addr [0:BANK_COUNT-1];
    logic [7:0] support_bank_rd_data [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] query_bank_rd_en;
    logic [BANK_ADDR_W-1:0] query_bank_rd_addr [0:BANK_COUNT-1];

    logic query_addr_valid_q;
    logic [POS_W-1:0] query_addr_position_q;
    logic query_addr_exact_q;
    logic query_addr_unknown_q;
    logic [8:0] query_addr_tap_valid_q;
    logic [3:0] query_addr_tap_bank_q [0:8];
    // Elastic candidate lattice.  This stage owns every coordinate-derived
    // predicate and address before the bank planner, so scan row/column state
    // cannot feed a support RAM address register in the same cycle.
    logic candidate_valid_q;
    logic [POS_W-1:0] candidate_position_q;
    logic candidate_exact_q;
    logic [8:0] candidate_in_image_q;
    logic [8:0] candidate_resident_q;
    logic [8:0] candidate_bank_ok_q;
    logic [8:0] candidate_addr_ok_q;
    logic [3:0] candidate_bank_q [0:8];
    logic [BANK_ADDR_W-1:0] candidate_addr_q [0:8];
    logic response_slot_ready;
    logic mask_output_slot_ready;
    logic query_slot_ready;
    logic candidate_slot_ready;
    logic scan_issue;
    logic query_issue;
    logic query_issue_unknown;
    logic [8:0] query_tap_valid;
    logic [8:0] query_tap_enabled;
    logic [3:0] query_tap_bank [0:8];
    logic [BANK_ADDR_W-1:0] query_tap_addr [0:8];
    localparam integer QUERY_COORD_W = 19;
    localparam integer QUERY_ADDR_CALC_W =
        ((BANK_ADDR_W + 1) > 19) ? (BANK_ADDR_W + 1) : 19;
    logic signed [QUERY_COORD_W-1:0] query_origin_row;
    logic signed [QUERY_COORD_W-1:0] query_origin_column;
    logic signed [QUERY_COORD_W-1:0] query_candidate_row [0:8];
    logic signed [QUERY_COORD_W-1:0] query_candidate_column [0:8];
    logic [15:0] query_candidate_local_row [0:8];
    logic [8:0] query_candidate_in_image;
    logic [8:0] query_candidate_resident;
    logic [8:0] query_candidate_bank_ok;
    logic [8:0] query_candidate_addr_ok;
    logic [3:0] query_candidate_bank [0:8];
    logic [QUERY_ADDR_CALC_W-1:0]
        query_candidate_addr_wide [0:8];
    logic [BANK_ADDR_W-1:0] query_candidate_addr [0:8];
    logic [MAX_GROUPS-1:0] in_range_mask;
    logic current_profile_exact;
    logic fault_q;

    logic load_coordinates_match;
    logic load_is_last_tile;
    logic load_is_last_pixel;
    logic load_support_write;
    logic [7:0] load_record_support;
    logic [7:0] load_completed_support;
    logic [3:0] load_support_bank;
    logic [BANK_ADDR_W-1:0] load_support_addr;
    logic load_support_address_ok;

    function automatic [2:0] kernel_side_from_code(
        input logic [1:0] kernel_code
    );
        begin
            unique case (kernel_code)
                2'd1: kernel_side_from_code = 3'd1;
                2'd3: kernel_side_from_code = 3'd3;
                2'd2: kernel_side_from_code = 3'd7;
                default: kernel_side_from_code = 3'd0;
            endcase
        end
    endfunction

    function automatic [4:0] records_for_channels24(
        input integer channels
    );
        begin
            // Complete set of production/fail-open profiles.  A direct case
            // prevents a general divide-by-24 network from being rebuilt on
            // the C1 configuration boundary.
            unique case (channels)
                3, 16: records_for_channels24 = 5'd1;
                32:    records_for_channels24 = 5'd2;
                64:    records_for_channels24 = 5'd3;
                128:   records_for_channels24 = 5'd6;
                256:   records_for_channels24 = 5'd11;
                default: records_for_channels24 = 5'd0;
            endcase
        end
    endfunction

    function automatic [4:0] row_blocks_for_width(input integer width);
        begin
            row_blocks_for_width = 5'((width + 15) >> 4);
        end
    endfunction

    function automatic logic supported_channel_count(input integer channels);
        begin
            supported_channel_count = (channels == 16) ||
                (channels == 32) || (channels == 64) ||
                (channels == 128) || (channels == 256);
        end
    endfunction

    function automatic logic supported_row_blocks(input integer blocks);
        begin
            // Current exact Stage1/Stage2 dense K1/K3 geometries use widths
            // 112, 56 and 28.  Restricting the certificate to their bounded
            // shift/add address forms also guarantees zero DSP inference.
            supported_row_blocks = (blocks == 7) ||
                                   (blocks == 4) ||
                                   (blocks == 2);
        end
    endfunction

    function automatic logic support_capacity_fits(
        input integer row_count,
        input integer row_blocks
    );
        integer words_per_bank;
        begin
            unique case (row_blocks)
                2: words_per_bank = row_count << 1;
                4: words_per_bank = row_count << 2;
                7: words_per_bank = (row_count << 3) - row_count;
                default: words_per_bank = BANK_DEPTH + 1;
            endcase
            support_capacity_fits = words_per_bank <= BANK_DEPTH;
        end
    endfunction

    function automatic [BANK_ADDR_W-1:0] support_row_address(
        input integer local_row,
        input integer row_blocks
    );
        integer value;
        begin
            unique case (row_blocks)
                2: value = local_row << 1;
                4: value = local_row << 2;
                7: value = (local_row << 3) - local_row;
                default: value = 0;
            endcase
            support_row_address = BANK_ADDR_W'(value);
        end
    endfunction

    function automatic [3:0] support_bank_index(
        input integer row,
        input integer column
    );
        begin
            support_bank_index = 4'((column + (row << 2)) & 15);
        end
    endfunction

    // Query-side address helpers are deliberately fixed width.  The previous
    // integer implementation promoted every tap coordinate to a signed
    // implementation-sized value and allowed the kernel selector to enter a
    // long carry chain feeding the BRAM address ports.  Nineteen coordinate
    // bits cover a zero-extended 16-bit coordinate, stride two, padding and
    // the largest K3 tap offset without overflow.
    function automatic [QUERY_ADDR_CALC_W-1:0]
        support_query_row_address(
            input logic [15:0] local_row,
            input logic [4:0] row_blocks
        );
        logic [QUERY_ADDR_CALC_W-1:0] row_value;
        begin
            row_value = QUERY_ADDR_CALC_W'(local_row);
            unique case (row_blocks)
                5'd2: support_query_row_address = row_value << 1;
                5'd4: support_query_row_address = row_value << 2;
                5'd7: support_query_row_address =
                    (row_value << 3) - row_value;
                default: support_query_row_address = '0;
            endcase
        end
    endfunction

    function automatic [3:0] support_query_bank_index(
        input logic [15:0] row,
        input logic [15:0] column
    );
        begin
            // Four-bit addition implements modulo 16 exactly.
            support_query_bank_index =
                column[3:0] + {row[1:0], 2'b00};
        end
    endfunction

    function automatic [7:0] record_support_bits(
        input logic [2:0] record_occupancy,
        input logic [CHANNEL_W-1:0] channel_tile
    );
        begin
            record_support_bits = '0;
            // P24 records contain three C8 chunks while the canonical word
            // contains eight C32 groups.  This fixed mapping is the exact
            // floor((3*tile+chunk)/4) transform for tiles 0..10, expressed as
            // a carry-free case after the parent's W1 occupancy register.
            unique case (channel_tile)
                0: record_support_bits[0] = |record_occupancy;
                1: begin
                    record_support_bits[0] = record_occupancy[0];
                    record_support_bits[1] = |record_occupancy[2:1];
                end
                2: begin
                    record_support_bits[1] = |record_occupancy[1:0];
                    record_support_bits[2] = record_occupancy[2];
                end
                3: record_support_bits[2] = |record_occupancy;
                4: record_support_bits[3] = |record_occupancy;
                5: begin
                    record_support_bits[3] = record_occupancy[0];
                    record_support_bits[4] = |record_occupancy[2:1];
                end
                6: begin
                    record_support_bits[4] = |record_occupancy[1:0];
                    record_support_bits[5] = record_occupancy[2];
                end
                7: record_support_bits[5] = |record_occupancy;
                8: record_support_bits[6] = |record_occupancy;
                9: begin
                    record_support_bits[6] = record_occupancy[0];
                    record_support_bits[7] = |record_occupancy[2:1];
                end
                10: record_support_bits[7] = |record_occupancy[1:0];
                default: record_support_bits = '0;
            endcase
        end
    endfunction

    function automatic [GROUP_COUNT_W-1:0] expected_dense_groups(
        input integer channels,
        input integer kernel_side
    );
        integer reduction;
        begin
            if (kernel_side == 1)
                reduction = channels;
            else if (kernel_side == 3)
                reduction = (channels << 3) + channels;
            else
                reduction = 0;
            expected_dense_groups = GROUP_COUNT_W'((reduction + 31) >> 5);
        end
    endfunction

    assign load_record_support = record_support_bits(
        load_record_occupancy, load_channel_tile);
    assign load_completed_support = (load_channel_tile == 0) ?
        load_record_support : (pixel_support_accum_q | load_record_support);
    assign load_coordinates_match = build_active_q &&
        build_sequence_valid_q &&
        (load_row == expected_load_row_q) &&
        (load_column == expected_load_column_q) &&
        (load_channel_tile == expected_load_tile_q) &&
        (load_row >= stored_row_base_q) &&
        (load_row < stored_row_base_q + stored_row_count_q) &&
        (load_column < input_w_q);
    assign load_is_last_tile =
        (load_channel_tile + 1'b1 == records_per_pixel_q);
    assign load_is_last_pixel = load_is_last_tile &&
        (load_row + 1'b1 == stored_row_base_q + stored_row_count_q) &&
        (load_column + 1'b1 == input_w_q);
    assign load_support_bank = support_bank_index(load_row, load_column);
    assign load_support_addr = support_row_address(
        load_row - stored_row_base_q, row_blocks_q) +
        BANK_ADDR_W'(load_column >> 4);
    assign load_support_address_ok =
        (load_support_addr < BANK_DEPTH) && (load_support_bank < BANK_COUNT);
    assign load_support_write = load_fire && load_coordinates_match &&
        load_is_last_tile && load_support_address_ok;

    always_comb begin : support_write_route
        integer bank_index;
        support_bank_wr_en = '0;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            // Address/data are don't-care when WE is low.  Broadcasting the
            // common payload and decoding only the one-hot write enable avoids
            // replicating a data/address mux in front of every support BRAM.
            support_bank_wr_addr[bank_index] = load_support_addr;
            support_bank_wr_data[bank_index] = load_completed_support;
            support_bank_wr_en[bank_index] = load_support_write &&
                (load_support_bank == 4'(bank_index));
        end
    end

    assign current_profile_exact = support_complete &&
        support_certificate_valid && !depthwise_q &&
        supported_channel_count(input_channels_q) &&
        ((kernel_side_q == 1) || (kernel_side_q == 3)) &&
        supported_row_blocks(row_blocks_q) &&
        support_capacity_fits(stored_row_count_q, row_blocks_q) &&
        (group_count_q == expected_dense_groups(
            input_channels_q, kernel_side_q));

    always_comb begin : range_mask_build
        integer group_index;
        in_range_mask = '0;
        for (group_index = 0; group_index < MAX_GROUPS;
             group_index = group_index + 1)
            if (group_index < group_count_q)
                in_range_mask[group_index] = 1'b1;
    end

    // Three elastic slots cover candidate lattice, synchronous RAM request,
    // and response.  Backpressure propagates to the scan state without
    // reducing the steady-state one-query-per-cycle rate.
    assign mask_output_slot_ready = !mask_output_valid_q || group_mask_ready;
    assign response_slot_ready = !response_valid_q || mask_output_slot_ready;
    assign query_slot_ready = !query_addr_valid_q || response_slot_ready;
    assign candidate_slot_ready = !candidate_valid_q || query_slot_ready;
    assign scan_issue = run_active_q && candidate_slot_ready;
    assign query_issue = candidate_valid_q && query_slot_ready;

    // Build the complete nine-tap K3 lattice independently of kernel mode.
    // K1 later enables only tap zero, but its selector never enters this
    // coordinate/address cone.  This preserves the single-cycle query issue
    // rate while removing kernel_side_q from every BRAM address path.
    always_comb begin : support_query_candidates
        integer tap;

        if (stride_q == 2) begin
            query_origin_row =
                $signed({2'b00, scan_output_row_q, 1'b0});
            query_origin_column =
                $signed({2'b00, scan_output_column_q, 1'b0});
        end else begin
            query_origin_row = $signed({3'b000, scan_output_row_q});
            query_origin_column =
                $signed({3'b000, scan_output_column_q});
        end
        query_origin_row = query_origin_row -
            $signed({{(QUERY_COORD_W-2){1'b0}}, padding_q});
        query_origin_column = query_origin_column -
            $signed({{(QUERY_COORD_W-2){1'b0}}, padding_q});

        query_candidate_in_image = '0;
        query_candidate_resident = '0;
        query_candidate_bank_ok = '0;
        query_candidate_addr_ok = '0;
        for (tap = 0; tap < 9; tap = tap + 1) begin
            query_candidate_row[tap] = query_origin_row;
            query_candidate_column[tap] = query_origin_column;
            query_candidate_local_row[tap] = '0;
            query_candidate_bank[tap] = '0;
            query_candidate_addr_wide[tap] = '0;
            query_candidate_addr[tap] = '0;

            // Procedural tap is an elaboration-time constant after unrolling;
            // all datapath operands below remain explicitly nineteen bits.
            unique case (tap)
                0: begin
                    query_candidate_row[tap] = query_origin_row;
                    query_candidate_column[tap] = query_origin_column;
                end
                1: begin
                    query_candidate_row[tap] = query_origin_row;
                    query_candidate_column[tap] =
                        query_origin_column + 19'sd1;
                end
                2: begin
                    query_candidate_row[tap] = query_origin_row;
                    query_candidate_column[tap] =
                        query_origin_column + 19'sd2;
                end
                3: begin
                    query_candidate_row[tap] = query_origin_row + 19'sd1;
                    query_candidate_column[tap] = query_origin_column;
                end
                4: begin
                    query_candidate_row[tap] = query_origin_row + 19'sd1;
                    query_candidate_column[tap] =
                        query_origin_column + 19'sd1;
                end
                5: begin
                    query_candidate_row[tap] = query_origin_row + 19'sd1;
                    query_candidate_column[tap] =
                        query_origin_column + 19'sd2;
                end
                6: begin
                    query_candidate_row[tap] = query_origin_row + 19'sd2;
                    query_candidate_column[tap] = query_origin_column;
                end
                7: begin
                    query_candidate_row[tap] = query_origin_row + 19'sd2;
                    query_candidate_column[tap] =
                        query_origin_column + 19'sd1;
                end
                default: begin
                    query_candidate_row[tap] = query_origin_row + 19'sd2;
                    query_candidate_column[tap] =
                        query_origin_column + 19'sd2;
                end
            endcase

            if ((query_candidate_row[tap] >= 19'sd0) &&
                (query_candidate_row[tap] <
                    $signed({3'b000, input_h_q})) &&
                (query_candidate_column[tap] >= 19'sd0) &&
                (query_candidate_column[tap] <
                    $signed({3'b000, input_w_q}))) begin
                query_candidate_in_image[tap] = 1'b1;
                query_candidate_bank[tap] = support_query_bank_index(
                    query_candidate_row[tap][15:0],
                    query_candidate_column[tap][15:0]);
                query_candidate_bank_ok[tap] =
                    (query_candidate_bank[tap] < BANK_COUNT);
                if ((query_candidate_row[tap] >=
                        $signed({3'b000, stored_row_base_q})) &&
                    (query_candidate_row[tap] <
                        ($signed({3'b000, stored_row_base_q}) +
                         $signed({3'b000, stored_row_count_q})))) begin
                    query_candidate_resident[tap] = 1'b1;
                    query_candidate_local_row[tap] =
                        query_candidate_row[tap][15:0] -
                        stored_row_base_q;
                    query_candidate_addr_wide[tap] =
                        support_query_row_address(
                            query_candidate_local_row[tap], row_blocks_q) +
                        QUERY_ADDR_CALC_W'(
                            query_candidate_column[tap][15:4]);
                    query_candidate_addr_ok[tap] =
                        (query_candidate_addr_wide[tap] < BANK_DEPTH);
                    query_candidate_addr[tap] =
                        query_candidate_addr_wide[tap][BANK_ADDR_W-1:0];
                end
            end
        end
    end

    // One query issues all enabled K1/K3 taps in a cycle.  Padding is exact
    // zero; an in-image but nonresident/invalid tap revokes only this mask and
    // returns all ones.  Candidate addresses are routed for the full lattice
    // even when K1 disables taps 1..8, keeping the kernel selector out of the
    // BRAM address cone.  The certificate makes addressable K3 banks distinct.
    always_comb begin : support_query_plan
        integer tap;
        integer bank_index;

        query_issue_unknown = 1'b0;
        query_tap_valid = '0;
        query_tap_enabled = '0;
        query_bank_rd_en = '0;
        for (tap = 0; tap < 9; tap = tap + 1) begin
            query_tap_bank[tap] = '0;
            query_tap_addr[tap] = '0;
            query_tap_enabled[tap] =
                (kernel_side_q == 3) ||
                ((kernel_side_q == 1) && (tap == 0));
        end

        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            query_bank_rd_addr[bank_index] = '0;
            for (tap = 0; tap < 9; tap = tap + 1)
                if (candidate_in_image_q[tap] &&
                    candidate_resident_q[tap] &&
                    candidate_bank_ok_q[tap] &&
                    candidate_addr_ok_q[tap] &&
                    (candidate_bank_q[tap] == 4'(bank_index)))
                    query_bank_rd_addr[bank_index] =
                        candidate_addr_q[tap];
        end

        if (query_issue && candidate_exact_q) begin
            for (tap = 0; tap < 9; tap = tap + 1) begin
                if (query_tap_enabled[tap] &&
                    candidate_in_image_q[tap]) begin
                    if (!candidate_resident_q[tap] ||
                        !candidate_bank_ok_q[tap] ||
                        !candidate_addr_ok_q[tap]) begin
                        query_issue_unknown = 1'b1;
                    end else begin
                        query_tap_valid[tap] = 1'b1;
                        query_tap_bank[tap] = candidate_bank_q[tap];
                        query_tap_addr[tap] = candidate_addr_q[tap];
                        for (bank_index = 0; bank_index < BANK_COUNT;
                             bank_index = bank_index + 1)
                            if (candidate_bank_q[tap] ==
                                4'(bank_index))
                                query_bank_rd_en[bank_index] = 1'b1;
                    end
                end
            end
        end
    end

    always_comb begin : mask_response_assemble
        integer tap;
        integer group_index;
        integer selected_tap;
        integer selected_group;
        logic [7:0] tap_support [0:8];

        for (tap = 0; tap < 9; tap = tap + 1) begin
            tap_support[tap] = '0;
            if (response_tap_valid_q[tap])
                tap_support[tap] =
                    support_bank_rd_data[response_tap_bank_q[tap]];
        end

        response_mask_bits = in_range_mask;
        if (response_exact_q && !response_unknown_q) begin
            response_mask_bits = '0;
            if (kernel_side_q == 1) begin
                for (group_index = 0; group_index < 8;
                     group_index = group_index + 1)
                    if (group_index < group_count_q)
                        response_mask_bits[group_index] =
                            tap_support[0][group_index];
            end else if ((kernel_side_q == 3) &&
                         (input_channels_q == 16)) begin
                for (group_index = 0; group_index < 5;
                     group_index = group_index + 1)
                    if (group_index < group_count_q) begin
                        selected_tap = group_index << 1;
                        response_mask_bits[group_index] =
                            tap_support[selected_tap][0];
                        if (selected_tap + 1 < 9)
                            response_mask_bits[group_index] =
                                response_mask_bits[group_index] |
                                tap_support[selected_tap + 1][0];
                    end
            end else if (kernel_side_q == 3) begin
                for (group_index = 0; group_index < MAX_GROUPS;
                     group_index = group_index + 1)
                    if (group_index < group_count_q) begin
                        unique case (input_channels_q)
                            32: begin
                                selected_tap = group_index;
                                selected_group = 0;
                            end
                            64: begin
                                selected_tap = group_index >> 1;
                                selected_group = group_index & 1;
                            end
                            128: begin
                                selected_tap = group_index >> 2;
                                selected_group = group_index & 3;
                            end
                            256: begin
                                selected_tap = group_index >> 3;
                                selected_group = group_index & 7;
                            end
                            default: begin
                                selected_tap = 9;
                                selected_group = 8;
                            end
                        endcase
                        if ((selected_tap < 9) && (selected_group < 8))
                            response_mask_bits[group_index] =
                                tap_support[selected_tap][selected_group];
                    end
            end
        end
    end

    assign group_mask_valid = mask_output_valid_q;
    assign group_mask_position = mask_output_position_q;
    assign group_mask_bits = mask_output_bits_q;
    assign busy = run_active_q || candidate_valid_q || query_addr_valid_q ||
        response_valid_q || mask_output_valid_q;
    assign fault = fault_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            input_h_q <= '0;
            input_w_q <= '0;
            stored_row_base_q <= '0;
            stored_row_count_q <= '0;
            output_row_base_q <= '0;
            output_h_q <= '0;
            output_w_q <= '0;
            position_count_q <= '0;
            input_channels_q <= '0;
            group_count_q <= '0;
            kernel_side_q <= '0;
            stride_q <= '0;
            padding_q <= '0;
            depthwise_q <= 1'b0;
            records_per_pixel_q <= '0;
            row_blocks_q <= '0;
            build_active_q <= 1'b0;
            build_sequence_valid_q <= 1'b0;
            expected_load_row_q <= '0;
            expected_load_column_q <= '0;
            expected_load_tile_q <= '0;
            pixel_support_accum_q <= '0;
            support_complete <= 1'b0;
            support_certificate_valid <= 1'b0;
            run_active_q <= 1'b0;
            run_exact_q <= 1'b0;
            scan_position_q <= '0;
            scan_output_row_q <= '0;
            scan_output_column_q <= '0;
            // Candidate payload is guarded solely by candidate_valid_q and
            // is overwritten on every legal scan issue.  Leaving it
            // unreset avoids rebuilding a wide global-reset tree into the
            // new timing cut without making stale coordinates observable.
            candidate_valid_q <= 1'b0;
            query_addr_valid_q <= 1'b0;
            query_addr_position_q <= '0;
            query_addr_exact_q <= 1'b0;
            query_addr_unknown_q <= 1'b0;
            query_addr_tap_valid_q <= '0;
            response_valid_q <= 1'b0;
            response_position_q <= '0;
            response_exact_q <= 1'b0;
            response_unknown_q <= 1'b0;
            response_tap_valid_q <= '0;
            mask_output_valid_q <= 1'b0;
            fault_q <= 1'b0;
            masks_emitted <= '0;
            fallback_masks <= '0;
            support_words_written <= '0;
            support_bank_rd_en <= '0;
            for (integer bank_index = 0; bank_index < BANK_COUNT;
                 bank_index = bank_index + 1)
                support_bank_rd_addr[bank_index] <= '0;
            for (integer tap = 0; tap < 9; tap = tap + 1) begin
                query_addr_tap_bank_q[tap] <= '0;
                response_tap_bank_q[tap] <= '0;
            end
        end else begin
            if (cfg_valid) begin
                input_h_q <= cfg_input_h;
                input_w_q <= cfg_input_w;
                stored_row_base_q <= cfg_stored_row_base;
                stored_row_count_q <= cfg_stored_row_count;
                output_row_base_q <= cfg_output_row_base;
                output_h_q <= cfg_output_h;
                output_w_q <= cfg_output_w;
                position_count_q <= cfg_position_count;
                input_channels_q <= cfg_input_channels;
                group_count_q <= cfg_group_count;
                kernel_side_q <= kernel_side_from_code(cfg_kernel_size);
                stride_q <= cfg_stride;
                padding_q <= cfg_padding;
                depthwise_q <= cfg_depthwise;
                records_per_pixel_q <=
                    records_for_channels24(cfg_input_channels);
                row_blocks_q <= row_blocks_for_width(cfg_input_w);
                expected_load_row_q <= cfg_stored_row_base;
                expected_load_column_q <= '0;
                expected_load_tile_q <= '0;
                pixel_support_accum_q <= '0;
                build_sequence_valid_q <= 1'b1;
                if (cfg_reuse_support === 1'b1) begin
                    build_active_q <= 1'b0;
                    if (!support_complete ||
                        (cfg_input_h != input_h_q) ||
                        (cfg_input_w != input_w_q) ||
                        (cfg_stored_row_base != stored_row_base_q) ||
                        (cfg_stored_row_count != stored_row_count_q) ||
                        (cfg_input_channels != input_channels_q)) begin
                        support_complete <= 1'b0;
                        support_certificate_valid <= 1'b0;
                    end
                end else begin
                    build_active_q <= 1'b1;
                    support_complete <= 1'b0;
                    support_certificate_valid <= 1'b0;
                end
                masks_emitted <= '0;
                fallback_masks <= '0;
            end

            if (raw_invalidate) begin
                support_complete <= 1'b0;
                support_certificate_valid <= 1'b0;
                build_active_q <= 1'b0;
                build_sequence_valid_q <= 1'b0;
            end

            if (load_fire) begin
                if (!load_coordinates_match || !load_support_address_ok) begin
                    build_sequence_valid_q <= 1'b0;
                    support_complete <= 1'b0;
                    support_certificate_valid <= 1'b0;
                end else begin
                    pixel_support_accum_q <= load_completed_support;
                    if (load_support_write)
                        support_words_written <=
                            support_words_written + 64'd1;
                    if (load_is_last_tile) begin
                        expected_load_tile_q <= '0;
                        pixel_support_accum_q <= '0;
                        if (load_column + 1'b1 < input_w_q) begin
                            expected_load_column_q <=
                                expected_load_column_q + 1'b1;
                        end else begin
                            expected_load_column_q <= '0;
                            expected_load_row_q <= expected_load_row_q + 1'b1;
                        end
                        if (load_is_last_pixel) begin
                            build_active_q <= 1'b0;
                            support_complete <= 1'b1;
                            support_certificate_valid <= 1'b1;
                        end
                    end else begin
                        expected_load_tile_q <= expected_load_tile_q + 1'b1;
                    end
                end
            end

            if (group_mask_start) begin
                if (run_active_q || candidate_valid_q || query_addr_valid_q ||
                    response_valid_q || mask_output_valid_q ||
                    (position_count_q == 0)) begin
                    fault_q <= 1'b1;
                end else begin
                    run_active_q <= 1'b1;
                    run_exact_q <= current_profile_exact;
                    scan_position_q <= '0;
                    scan_output_row_q <= output_row_base_q;
                    scan_output_column_q <= '0;
                end
            end

            // Registered elastic output terminates the synchronous support
            // RAM decode before the shared-fabric group-mask queue.  Payload
            // has no reset; mask_output_valid_q is the sole validity state.
            if (mask_output_slot_ready) begin
                mask_output_valid_q <= response_valid_q;
                if (response_valid_q) begin
                    mask_output_position_q <= response_position_q;
                    mask_output_bits_q <= response_mask_bits;
                end
            end

            if (response_slot_ready) begin
                response_valid_q <= query_addr_valid_q;
                if (query_addr_valid_q) begin
                    response_position_q <= query_addr_position_q;
                    response_exact_q <= query_addr_exact_q;
                    response_unknown_q <= query_addr_unknown_q;
                    response_tap_valid_q <= query_addr_tap_valid_q;
                    for (integer tap = 0; tap < 9; tap = tap + 1)
                        response_tap_bank_q[tap] <=
                            query_addr_tap_bank_q[tap];
                end
            end

            if (query_slot_ready) begin
                query_addr_valid_q <= query_issue;
                if (query_issue) begin
                    query_addr_position_q <= candidate_position_q;
                    query_addr_exact_q <= candidate_exact_q;
                    query_addr_unknown_q <= query_issue_unknown;
                    query_addr_tap_valid_q <= query_tap_valid;
                    for (integer tap = 0; tap < 9; tap = tap + 1)
                        query_addr_tap_bank_q[tap] <= query_tap_bank[tap];
                    support_bank_rd_en <= query_bank_rd_en;
                    for (integer bank_index = 0;
                         bank_index < BANK_COUNT;
                         bank_index = bank_index + 1)
                        support_bank_rd_addr[bank_index] <=
                            query_bank_rd_addr[bank_index];

                end else begin
                    support_bank_rd_en <= '0;
                end
            end

            if (candidate_slot_ready) begin
                candidate_valid_q <= scan_issue;
                if (scan_issue) begin
                    candidate_position_q <= scan_position_q;
                    candidate_exact_q <= run_exact_q;
                    candidate_in_image_q <= query_candidate_in_image;
                    candidate_resident_q <= query_candidate_resident;
                    candidate_bank_ok_q <= query_candidate_bank_ok;
                    candidate_addr_ok_q <= query_candidate_addr_ok;
                    for (integer tap = 0; tap < 9; tap = tap + 1) begin
                        candidate_bank_q[tap] <=
                            query_candidate_bank[tap];
                        candidate_addr_q[tap] <=
                            query_candidate_addr[tap];
                    end

                    if (scan_position_q + 1'b1 >= position_count_q) begin
                        run_active_q <= 1'b0;
                    end else begin
                        scan_position_q <= scan_position_q + 1'b1;
                        if (scan_output_column_q + 1'b1 >= output_w_q) begin
                            scan_output_column_q <= '0;
                            scan_output_row_q <= scan_output_row_q + 1'b1;
                        end else begin
                            scan_output_column_q <=
                            scan_output_column_q + 1'b1;
                        end
                    end
                end
            end

            if (group_mask_valid && group_mask_ready) begin
                masks_emitted <= masks_emitted + 64'd1;
                if (!response_exact_q || response_unknown_q)
                    fallback_masks <= fallback_masks + 64'd1;
            end
        end
    end

    generate
        genvar bank;
        for (bank = 0; bank < BANK_COUNT; bank = bank + 1) begin : g_bank
            v5_p24_conv_exact_event_support_bank #(
                .DEPTH(BANK_DEPTH), .ADDR_W(BANK_ADDR_W)
            ) u_bank (
                .clk(clk),
                .wr_en(support_bank_wr_en[bank]),
                .wr_addr(support_bank_wr_addr[bank]),
                .wr_data(support_bank_wr_data[bank]),
                .rd_en(support_bank_rd_en[bank]),
                .rd_addr(support_bank_rd_addr[bank]),
                .rd_data_q(support_bank_rd_data[bank])
            );
        end
    endgenerate

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if (BANK_COUNT != 16)
            $fatal(1, "P24_CONV_G2_SUPPORT_BANK_COUNT");
        if (BANK_DEPTH < 784)
            $fatal(1, "P24_CONV_G2_SUPPORT_BANK_DEPTH");
        if (MAX_CHANNELS > 256)
            $fatal(1, "P24_CONV_G2_SUPPORT_CHANNEL_BOUND");
    end

    always_ff @(posedge clk) begin
        if (rst_n && !clear && query_issue && candidate_exact_q) begin
            for (integer tap_a = 0; tap_a < 9; tap_a = tap_a + 1)
                for (integer tap_b = tap_a + 1; tap_b < 9;
                     tap_b = tap_b + 1)
                    if (query_tap_valid[tap_a] &&
                        query_tap_valid[tap_b] &&
                        (query_tap_bank[tap_a] ==
                         query_tap_bank[tap_b]))
                        $fatal(1,
                            "P24_CONV_G2_SUPPORT_QUERY_BANK_COLLISION");
        end
        if (rst_n && !clear && load_fire && !build_active_q)
            $fatal(1, "P24_CONV_G2_SUPPORT_LOAD_WITHOUT_BUILD_LEASE");
        if (rst_n && !clear && load_support_write &&
            (|support_bank_rd_en))
            $fatal(1, "P24_CONV_G2_SUPPORT_READ_WRITE_LIFETIME_OVERLAP");
    end
    // synthesis translate_on
`endif
endmodule
