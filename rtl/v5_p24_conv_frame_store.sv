`timescale 1ns/1ps

// Compact P24 Conv output-frame store.
//
// One record is one spatial position x 24 contiguous output channels.  A
// layer writes results tile-major while the following layer reads the same
// frame record-major.  The address transform is local and bounded:
//
//   record = position * ceil(channels / 24) + output_tile
//
// Supported V5 Conv widths (16/32/64/128/256) map to 1/2/3/6/11 records per
// pixel.  No intermediate activation needs a DDR transaction.
module v5_p24_conv_frame_store #(
    parameter integer PE_COUNT = 24,
    parameter integer MAX_POSITIONS = 12544,
    parameter integer MAX_CHANNELS = 256,
    parameter integer MAX_RECORDS = 18816,
    parameter integer TILE_TAG_W = 16,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer RECORD_ADDR_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS),
    parameter integer RECORD_COUNT_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic frame_begin_valid,
    output logic frame_begin_ready,
    input  logic [POSITION_COUNT_W-1:0] frame_position_count,
    input  logic [CHANNEL_W-1:0] frame_channel_count,
    input  logic [RECORD_COUNT_W-1:0] frame_record_count,

    input  logic write_valid,
    output logic write_ready,
    input  logic [POS_W-1:0] write_position,
    input  logic [TILE_TAG_W-1:0] write_tile_tag,
    input  logic [PE_COUNT-1:0] write_pe_mask,
    input  logic [PE_COUNT*3-1:0] write_spike,

    input  logic read_req_valid,
    output logic read_req_ready,
    input  logic [RECORD_ADDR_W-1:0] read_req_addr,
    output logic read_rsp_valid,
    input  logic read_rsp_ready,
    output logic [RECORD_ADDR_W-1:0] read_rsp_addr,
    output logic [PE_COUNT*3-1:0] read_rsp_data,
    input  tri0  ext_read_rsp_ready,
    output logic read_req_ready_ext_rsp,

    // Exact BRAM-commit certificate for lifetime-resident consumers.  These
    // signals describe the write that commits on the current rising edge,
    // after both address and mask validation.  frame_committed_positions is
    // a contiguous prefix: pixel p is safe to consume only when the value is
    // greater than p.  It advances on the final record of each pixel only
    // after the store has observed the complete tile-major write schedule.
    output logic frame_commit_valid,
    output logic [POS_W-1:0] frame_commit_position,
    output logic [TILE_TAG_W-1:0] frame_commit_tile_tag,
    output logic [POSITION_COUNT_W-1:0] frame_committed_positions,
    output logic frame_commit_certificate_valid,

    output logic configured,
    output logic frame_complete,
    output logic fault,
    output logic [63:0] accepted_writes,
    output logic [63:0] accepted_reads
);
    localparam integer DATA_W = PE_COUNT * 3;
    localparam integer TILE_COUNT_W = 5;

    (* ram_style = "block", ram_decomp = "power", cascade_height = 1 *) logic [DATA_W-1:0] memory [0:MAX_RECORDS-1];

    logic configured_q;
    (* keep = "true", equivalent_register_removal = "no", max_fanout = 8, shreg_extract = "no" *)
    logic configured_read_en_q;
    logic complete_q;
    logic fault_q;
    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic [CHANNEL_W-1:0] channel_count_q;
    logic [RECORD_COUNT_W-1:0] record_count_q;
    logic [TILE_COUNT_W-1:0] records_per_pixel_q;
    logic [RECORD_COUNT_W-1:0] writes_q;

    logic read_rsp_valid_q;
    logic [RECORD_ADDR_W-1:0] read_rsp_addr_q;
    logic [DATA_W-1:0] read_rsp_data_q;

    // The physical BRAM read port is deliberately always active.  Semantic
    // request acceptance is carried by a separate one-cycle credit token, so
    // configured/fault and external READY can never become a RAM EN source.
    // The two-entry response FIFO absorbs a newly captured record when an
    // older response stalls without changing the accepted-request II=1.
    logic [RECORD_ADDR_W-1:0] read_physical_addr;
    logic [RECORD_ADDR_W-1:0] read_physical_addr_q;
    logic [DATA_W-1:0] read_physical_data_q;
    logic read_physical_valid_q;
    (* ram_style = "registers" *) logic [RECORD_ADDR_W-1:0] read_rsp_addr_fifo_q [0:1];
    (* ram_style = "registers" *) logic [DATA_W-1:0] read_rsp_data_fifo_q [0:1];
    logic read_rsp_rd_ptr_q;
    logic read_rsp_wr_ptr_q;
    logic [1:0] read_rsp_count_q;
    logic read_rsp_pop;
    logic [2:0] read_rsp_occupancy_after_promotion;
    logic read_response_credit;
    logic frame_begin_contract_ok;
    logic read_fault_event;

    logic frame_begin_fire;
    logic write_fire;
    logic read_req_fire;
    logic read_req_addr_ok;
    logic [TILE_COUNT_W-1:0] begin_records_per_pixel;
    // Keep the full position x profile product. The old narrower result
    // could wrap an invalid large geometry into a small accepted frame.
    localparam integer EXPECTED_RECORDS_W = POSITION_COUNT_W + TILE_COUNT_W;
    logic [EXPECTED_RECORDS_W-1:0] expected_records;

    // Raw write-command capture cuts the result FIFO pointer and global ready
    // path before any address arithmetic or mask validation.
    logic write_cmd_valid_q;
    logic [POS_W-1:0] write_cmd_position_q;
    logic [TILE_TAG_W-1:0] write_cmd_tile_tag_q;
    logic [PE_COUNT-1:0] write_cmd_pe_mask_q;
    logic [DATA_W-1:0] write_cmd_spike_q;
    logic [TILE_COUNT_W-1:0] write_cmd_tile;
    logic [RECORD_COUNT_W:0] write_cmd_address;
    logic [PE_COUNT-1:0] write_cmd_expected_mask;
    logic write_cmd_contract_ok;
    // The address/contract stage is intentionally separated from the BRAM
    // write stage.  Without this boundary, one write position fans through
    // the variable profile address adder, four contract comparisons, and all
    // inferred RAM EN pins in one cycle.  The registered commit remains II=1.
    logic write_commit_valid_q;
    logic write_commit_ok_q;
    logic [RECORD_ADDR_W-1:0] write_commit_addr_q;
    logic [DATA_W-1:0] write_commit_spike_q;
    logic [POS_W-1:0] write_commit_position_q;
    logic [TILE_TAG_W-1:0] write_commit_tile_tag_q;

    // The normal Conv schedule is tile-major: all positions of record 0,
    // then all positions of record 1, and so on.  Checking that order at the
    // actual memory commit point proves that records 0/1 are new before a
    // record-2 commit raises the corresponding pixel watermark.  A schedule
    // deviation revokes the certificate but does not perturb legacy frame
    // storage; the integration layer then takes the strict post-frame path.
    logic [POS_W-1:0] commit_schedule_position_q;
    logic [TILE_COUNT_W-1:0] commit_schedule_tile_q;
    logic [POSITION_COUNT_W-1:0] committed_positions_q;
    logic commit_certificate_valid_q;

    function automatic [TILE_COUNT_W-1:0] records_for_channels24(
        input integer channels
    );
        begin
            unique case (channels)
                16:  records_for_channels24 = TILE_COUNT_W'(1);
                32:  records_for_channels24 = TILE_COUNT_W'(2);
                64:  records_for_channels24 = TILE_COUNT_W'(3);
                128: records_for_channels24 = TILE_COUNT_W'(6);
                256: records_for_channels24 = TILE_COUNT_W'(11);
                default: records_for_channels24 = '0;
            endcase
        end
    endfunction

    function automatic integer position_record_base(
        input integer position,
        input integer records_per_pixel
    );
        begin
            unique case (records_per_pixel)
                1:  position_record_base = position;
                2:  position_record_base = position << 1;
                3:  position_record_base = (position << 1) + position;
                6:  position_record_base = (position << 2) +
                                                   (position << 1);
                11: position_record_base = (position << 3) +
                                           (position << 1) + position;
                default: position_record_base = 0;
            endcase
        end
    endfunction

    function automatic [PE_COUNT-1:0] low_mask(input integer count);
        integer index;
        begin
            low_mask = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                low_mask[index] = (index < count);
        end
    endfunction

    assign begin_records_per_pixel = records_for_channels24(
        frame_channel_count);
    wire [EXPECTED_RECORDS_W-1:0] frame_pos_ext_c =
        EXPECTED_RECORDS_W'(frame_position_count);
    always_comb begin
        unique case (frame_channel_count)
            16:  expected_records = frame_pos_ext_c;
            32:  expected_records = frame_pos_ext_c << 1;
            64:  expected_records = (frame_pos_ext_c << 1) + frame_pos_ext_c;
            128: expected_records = (frame_pos_ext_c << 2) +
                                    (frame_pos_ext_c << 1);
            256: expected_records = (frame_pos_ext_c << 3) +
                                    (frame_pos_ext_c << 1) + frame_pos_ext_c;
            default: expected_records = '0;
        endcase
    end
    assign frame_begin_contract_ok = (frame_position_count != 0) &&
        (frame_channel_count != 0) &&
        (begin_records_per_pixel != 0) &&
        (frame_record_count != 0) &&
        (frame_record_count <= MAX_RECORDS) &&
        (expected_records == frame_record_count);
    assign frame_begin_ready = rst_n && !clear && !read_rsp_valid_q &&
                               !read_physical_valid_q &&
                               !write_cmd_valid_q &&
                               !write_commit_valid_q;
    assign frame_begin_fire = frame_begin_valid && frame_begin_ready;

    // The low byte of the registered Core-generated tag is the output-tile
    // ordinal.  Address/mask work is now local to this command stage.
    assign write_cmd_tile =
        TILE_COUNT_W'(write_cmd_tile_tag_q[7:0]);
    assign write_cmd_address = position_record_base(
        write_cmd_position_q, records_per_pixel_q) + write_cmd_tile;
    always_comb begin
        if (write_cmd_tile + 1'b1 < records_per_pixel_q)
            write_cmd_expected_mask = {PE_COUNT{1'b1}};
        else begin
            unique case (channel_count_q)
                16:  write_cmd_expected_mask = low_mask(16);
                32:  write_cmd_expected_mask = low_mask(8);
                64:  write_cmd_expected_mask = low_mask(16);
                128: write_cmd_expected_mask = low_mask(8);
                256: write_cmd_expected_mask = low_mask(16);
                default: write_cmd_expected_mask = '0;
            endcase
        end
    end

    // An accepted configuration certifies the exact (non-truncated)
    // record_count = position_count * records_per_pixel <= MAX_RECORDS.
    // For position < position_count and tile < records_per_pixel:
    //   position*records_per_pixel + tile <= record_count - 1.
    // Thus the two local bounds imply the address bound, without routing
    // the profile address adder through another carry-chain comparator.
    assign write_cmd_contract_ok = configured_q && !complete_q &&
        !fault_q && (write_cmd_position_q < position_count_q) &&
        (write_cmd_tile < records_per_pixel_q) &&
        (write_cmd_pe_mask_q == write_cmd_expected_mask);
    assign write_ready = rst_n && !clear && configured_q && !complete_q &&
                         !fault_q;
    assign write_fire = write_valid && write_ready;

    // An accepted logical request reserves one of two local response slots.
    // The occupancy expression includes the BRAM result which will be
    // promoted on this edge and the response which may retire on this edge.
    // Leaving one slot after that promotion guarantees that a newly accepted
    // request can be captured on the following edge even if READY falls.
    assign read_req_addr_ok = read_req_addr < record_count_q;
    assign read_rsp_valid_q = (read_rsp_count_q != 0);
    assign read_rsp_addr_q = read_rsp_addr_fifo_q[read_rsp_rd_ptr_q];
    assign read_rsp_data_q = read_rsp_data_fifo_q[read_rsp_rd_ptr_q];
    assign read_rsp_pop = read_rsp_valid_q && read_rsp_ready;
    assign read_rsp_occupancy_after_promotion =
        {1'b0, read_rsp_count_q} +
        (read_physical_valid_q ? 3'd1 : 3'd0) -
        (read_rsp_pop ? 3'd1 : 3'd0);
    assign read_response_credit =
        (read_rsp_occupancy_after_promotion <= 3'd1);
    assign read_req_ready = rst_n && !clear && configured_q && !fault_q &&
                            read_response_credit;
    wire read_rsp_pop_ext_c = read_rsp_valid_q && ext_read_rsp_ready;
    wire [2:0] read_rsp_occ_ext_c =
        {1'b0, read_rsp_count_q} +
        (read_physical_valid_q ? 3'd1 : 3'd0) -
        (read_rsp_pop_ext_c ? 3'd1 : 3'd0);
    assign read_req_ready_ext_rsp = rst_n && !clear && configured_q && !fault_q &&
                                    (read_rsp_occ_ext_c <= 3'd1);
    assign read_req_fire = read_req_valid && read_req_ready;
    assign read_rsp_valid = read_rsp_valid_q;
    assign read_rsp_addr = read_rsp_addr_q;
    assign read_rsp_data = read_rsp_data_q;

    // Clamp only against the physical array bound.  This local address guard
    // avoids an out-of-range simulation access; it is not the logical
    // configured-frame check and does not gate the RAM clock enable.
`ifndef SYNTHESIS
    assign read_physical_addr = (read_req_addr < MAX_RECORDS) ?
                                read_req_addr : '0;
`else
    assign read_physical_addr = read_req_addr;
`endif

    assign read_fault_event = read_req_fire && !read_req_addr_ok;

    assign frame_commit_valid = write_commit_valid_q &&
                                write_commit_ok_q;
    assign frame_commit_position = write_commit_position_q;
    assign frame_commit_tile_tag = write_commit_tile_tag_q;
    assign frame_committed_positions = committed_positions_q;
    assign frame_commit_certificate_valid =
        commit_certificate_valid_q && configured_q && !fault_q;

    assign configured = configured_q;
    assign frame_complete = complete_q;
    assign fault = fault_q;

    // This is the only inferred BRAM read process.  There is intentionally no
    // reset, clear, valid, ready, configured or fault condition around the
    // array access.  Address and data are sampled together; the independent
    // credit token below decides whether that speculative sample may publish.
    always_ff @(posedge clk) begin : always_on_physical_bram_read
        if (configured_read_en_q && read_req_valid) begin
            read_physical_addr_q <= read_req_addr;
            read_physical_data_q <= memory[read_physical_addr];
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            configured_q <= 1'b0;
            configured_read_en_q <= 1'b0;
            complete_q <= 1'b0;
            fault_q <= 1'b0;
            position_count_q <= '0;
            channel_count_q <= '0;
            record_count_q <= '0;
            records_per_pixel_q <= '0;
            writes_q <= '0;
            write_cmd_valid_q <= 1'b0;
            write_commit_valid_q <= 1'b0;
            write_commit_position_q <= '0;
            write_commit_tile_tag_q <= '0;
            commit_schedule_position_q <= '0;
            commit_schedule_tile_q <= '0;
            committed_positions_q <= '0;
            commit_certificate_valid_q <= 1'b0;
            read_physical_valid_q <= 1'b0;
            read_rsp_rd_ptr_q <= 1'b0;
            read_rsp_wr_ptr_q <= 1'b0;
            read_rsp_count_q <= '0;
            accepted_writes <= '0;
            accepted_reads <= '0;
        end else begin
            // The physical sample taken on the previous edge is promoted only
            // when its semantic credit is live.  FIFO payload changes occur
            // only at the write pointer, so a held response remains stable.
            read_physical_valid_q <= read_req_fire && read_req_addr_ok;
            if (read_physical_valid_q) begin
                read_rsp_addr_fifo_q[read_rsp_wr_ptr_q] <=
                    read_physical_addr_q;
                read_rsp_data_fifo_q[read_rsp_wr_ptr_q] <=
                    read_physical_data_q;
                read_rsp_wr_ptr_q <= ~read_rsp_wr_ptr_q;
            end
            if (read_rsp_pop)
                read_rsp_rd_ptr_q <= ~read_rsp_rd_ptr_q;
            unique case ({read_physical_valid_q, read_rsp_pop})
                2'b10: read_rsp_count_q <= read_rsp_count_q + 1'b1;
                2'b01: read_rsp_count_q <= read_rsp_count_q - 1'b1;
                default: read_rsp_count_q <= read_rsp_count_q;
            endcase

            if (read_req_fire && read_req_addr_ok)
                accepted_reads <= accepted_reads + 64'd1;

            // This local command stage always retires in one cycle.  Capture
            // the next raw record concurrently to maintain one write/cycle.
            write_cmd_valid_q <= write_fire;
            if (write_fire) begin
                write_cmd_position_q <= write_position;
                write_cmd_tile_tag_q <= write_tile_tag;
                write_cmd_pe_mask_q <= write_pe_mask;
                write_cmd_spike_q <= write_spike;
            end

            // Address and mask validation terminate here.  Only the compact
            // registered commit packet is allowed to drive the BRAM write
            // port on the following cycle.
            write_commit_valid_q <= write_cmd_valid_q;
            if (write_cmd_valid_q) begin
                write_commit_ok_q <= write_cmd_contract_ok;
                write_commit_addr_q <=
                    write_cmd_address[RECORD_ADDR_W-1:0];
                write_commit_spike_q <= write_cmd_spike_q;
                write_commit_position_q <= write_cmd_position_q;
                write_commit_tile_tag_q <= write_cmd_tile_tag_q;
            end

            if (frame_begin_fire) begin
                configured_q <= 1'b0;
                configured_read_en_q <= 1'b0;
                complete_q <= 1'b0;
                fault_q <= 1'b0;
                position_count_q <= frame_position_count;
                channel_count_q <= frame_channel_count;
                record_count_q <= frame_record_count;
                records_per_pixel_q <= begin_records_per_pixel;
                writes_q <= '0;
                commit_schedule_position_q <= '0;
                commit_schedule_tile_q <= '0;
                committed_positions_q <= '0;
                commit_certificate_valid_q <= 1'b0;
                accepted_writes <= '0;
                accepted_reads <= '0;
                if (!frame_begin_contract_ok) begin
                    fault_q <= 1'b1;
                end else begin
                    configured_q <= 1'b1;
                    configured_read_en_q <= 1'b1;
                    commit_certificate_valid_q <= 1'b1;
                end
            end

            if (write_commit_valid_q) begin
                if (write_commit_ok_q) begin
                    memory[write_commit_addr_q] <= write_commit_spike_q;
                    writes_q <= writes_q + 1'b1;
                    accepted_writes <= accepted_writes + 64'd1;
                    if (writes_q + 1'b1 == record_count_q)
                        complete_q <= 1'b1;

                    if (commit_certificate_valid_q) begin
                        if ((TILE_COUNT_W'(
                                write_commit_tile_tag_q[7:0]) ==
                             commit_schedule_tile_q) &&
                            (write_commit_position_q ==
                             commit_schedule_position_q)) begin
                            if (commit_schedule_tile_q + 1'b1 ==
                                records_per_pixel_q)
                                committed_positions_q <=
                                    committed_positions_q + 1'b1;

                            if (commit_schedule_position_q + 1'b1 ==
                                position_count_q) begin
                                commit_schedule_position_q <= '0;
                                commit_schedule_tile_q <=
                                    commit_schedule_tile_q + 1'b1;
                            end else begin
                                commit_schedule_position_q <=
                                    commit_schedule_position_q + 1'b1;
                            end
                        end else begin
                            commit_certificate_valid_q <= 1'b0;
                        end
                    end
                end else begin
                    fault_q <= 1'b1;
                end
            end
            if (write_valid && configured_q && !write_ready) begin
                fault_q <= 1'b1;
            end

            if (read_fault_event) begin
                // Consume a malformed command exactly once and stop locally.
                // Its speculative physical read carries no credit and can
                // never enter the response FIFO.
                fault_q <= 1'b1;
            end

        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic [63:0] read_responses_retired_assert_q;
    always_ff @(posedge clk) if(rst_n&&!clear&&write_cmd_valid_q&&
        configured_q&&!complete_q&&!fault_q&&
        write_cmd_position_q<position_count_q&&write_cmd_tile<records_per_pixel_q)
        if(!(write_cmd_address<record_count_q))
            $fatal(1,"FRAME_LOCAL_BOUNDS_DID_NOT_IMPLY_ADDRESS_BOUND");

    always_ff @(posedge clk) begin
        if (!rst_n || clear || frame_begin_fire)
            read_responses_retired_assert_q <= 64'd0;
        else if (read_rsp_pop)
            read_responses_retired_assert_q <=
                read_responses_retired_assert_q + 64'd1;

        if (rst_n && !clear && write_fire &&
            (write_tile_tag[15:8] === 8'hxx))
            $fatal(1, "P24_CONV_FRAME_UNKNOWN_TAG");
        if (rst_n && !clear && complete_q &&
            (accepted_writes != record_count_q))
            $fatal(1, "P24_CONV_FRAME_COMPLETION_COUNT");
        if (rst_n && !clear && frame_commit_valid &&
            (write_commit_addr_q >= record_count_q))
            $fatal(1, "P24_CONV_FRAME_COMMIT_RANGE");
        if (rst_n && !clear && complete_q &&
            commit_certificate_valid_q &&
            (committed_positions_q != position_count_q))
            $fatal(1, "P24_CONV_FRAME_COMMIT_FRONTIER_INCOMPLETE");
        if (rst_n && !clear && (read_rsp_count_q > 2))
            $fatal(1, "P24_CONV_FRAME_READ_RESPONSE_FIFO_OVERFLOW");
        if (rst_n && !clear && read_physical_valid_q &&
            (read_rsp_count_q == 2) && !read_rsp_pop)
            $fatal(1, "P24_CONV_FRAME_READ_PROMOTION_WITHOUT_CREDIT");
        // Every accepted in-range request is exactly one response obligation.
        // Fault may block successors but cannot revoke an existing handshake;
        // only reset/clear may discard the local pipeline.
        if (rst_n && !clear && configured_q &&
            (accepted_reads != read_responses_retired_assert_q +
                               read_rsp_count_q +
                               (read_physical_valid_q ? 64'd1 : 64'd0)))
            $fatal(1, "P24_CONV_FRAME_READ_RESPONSE_CREDIT_IMBALANCE");
    end
    // synthesis translate_on
`endif
endmodule
