`timescale 1ns/1ps

// Exactly one 512x72 native P24 segment.  Keeping the segment depth explicit
// forces the legal RAMB36 SDP aspect ratio and avoids Vivado rounding a
// 2560x72 inferred array up to six blocks.
module v5_p24_conv_activation_segment512x72 (
    input  logic clk,
    input  logic rd_en,
    input  logic rd_output_ce,
    input  logic [8:0] rd_addr,
    output logic [71:0] rd_data_q,
    input  logic wr_en,
    input  logic [8:0] wr_addr,
    input  logic [71:0] wr_data
);
    (* ram_style = "block" *) logic [71:0] memory [0:511];
    logic [71:0] memory_data_q;

    always_ff @(posedge clk) begin
        if (rd_en)
            memory_data_q <= memory[rd_addr];
        // Vivado can absorb this CE-controlled second stage into the RAMB36
        // optional output register (DO_REG=1).  Freezing it when the elastic
        // bank metadata stalls preserves metadata/data alignment without an
        // external 16x72-bit skid register or data mux.
        if (rd_output_ce)
            rd_data_q <= memory_data_q;
        if (wr_en)
            memory[wr_addr] <= wr_data;
    end
endmodule


// One native P24 activation-record bank assembled from 512x72 segments.
module v5_p24_conv_activation_bank72 #(
    parameter integer DEPTH = 2560,
    parameter integer ENABLE_OCCUPANCY_METADATA = 1,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic rd_en,
    input  logic rd_output_ce,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [71:0] rd_data_q,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [71:0] wr_data,

    // Exact per-record activity metadata.  Each bit is the OR reduction of
    // eight adjacent 3-bit spike codes.  Two physical copies provide two
    // independent synchronous lookup ports without adding a read mux to the
    // native 72-bit activation path.
    input  logic occ_rd0_en,
    input  logic [ADDR_W-1:0] occ_rd0_addr,
    output logic [2:0] occ_rd0_data_q,
    input  logic occ_rd1_en,
    input  logic [ADDR_W-1:0] occ_rd1_addr,
    output logic [2:0] occ_rd1_data_q
);
    localparam integer SEGMENT_DEPTH = 512;
    localparam integer SEGMENT_COUNT =
        (DEPTH + SEGMENT_DEPTH - 1) / SEGMENT_DEPTH;
    localparam integer SEGMENT_W =
        (SEGMENT_COUNT <= 1) ? 1 : $clog2(SEGMENT_COUNT);

    logic [SEGMENT_W-1:0] rd_segment_q;
    logic [SEGMENT_W-1:0] rd_segment_qq;
    logic rd_segment_valid_q;
    logic [SEGMENT_W-1:0] rd_segment;
    logic [SEGMENT_W-1:0] wr_segment;
    logic [71:0] segment_rd_data [0:SEGMENT_COUNT-1];

    function automatic [2:0] record_occupancy(
        input logic [71:0] record
    );
        integer chunk;
        integer lane;
        logic nonzero;
        begin
            record_occupancy = '0;
            for (chunk = 0; chunk < 3; chunk = chunk + 1) begin
                nonzero = 1'b0;
                for (lane = 0; lane < 8; lane = lane + 1)
                    nonzero = nonzero |
                        (record[(chunk*8 + lane)*3 +: 3] != 3'd0);
                record_occupancy[chunk] = nonzero;
            end
        end
    endfunction

    assign rd_segment = SEGMENT_W'(rd_addr >> 9);
    assign wr_segment = SEGMENT_W'(wr_addr >> 9);

    always_ff @(posedge clk) begin
        // Keep the segment selector aligned with the two registered BRAM
        // data stages.  When the upper provider pipeline is backpressured,
        // rd_addr is allowed to return to an inactive/default bank address;
        // advancing the selector without a physical read would then select
        // a different segment than the held response data.
        if (rd_en)
            rd_segment_q <= rd_segment;
        // The selector is a one-entry elastic token aligned with the native
        // RAM output register.  During a provider stall, a single already-
        // issued read may update memory_data_q while both rd_data_q and the
        // selected segment remain frozen.  On release, the held selector and
        // data advance together; a simultaneous new read replaces the token.
        if (rd_output_ce) begin
            if (rd_segment_valid_q)
                rd_segment_qq <= rd_segment_q;
            rd_segment_valid_q <= rd_en;
        end else if (rd_en) begin
            rd_segment_valid_q <= 1'b1;
        end
    end

    always_comb begin
        rd_data_q = '0;
        for (integer select_i = 0; select_i < SEGMENT_COUNT;
             select_i = select_i + 1)
            if (rd_segment_qq == SEGMENT_W'(select_i))
                rd_data_q = segment_rd_data[select_i];
    end

    generate
        if (ENABLE_OCCUPANCY_METADATA != 0) begin : g_occupancy
            (* ram_style = "block" *)
            logic [2:0] occupancy_copy0 [0:DEPTH-1];
            (* ram_style = "block" *)
            logic [2:0] occupancy_copy1 [0:DEPTH-1];

            always_ff @(posedge clk) begin
                if (occ_rd0_en)
                    occ_rd0_data_q <= occupancy_copy0[occ_rd0_addr];
                if (occ_rd1_en)
                    occ_rd1_data_q <= occupancy_copy1[occ_rd1_addr];
                if (wr_en) begin
                    occupancy_copy0[wr_addr] <= record_occupancy(wr_data);
                    occupancy_copy1[wr_addr] <= record_occupancy(wr_data);
                end
            end
        end else begin : g_no_occupancy
            always_comb begin
                occ_rd0_data_q = '0;
                occ_rd1_data_q = '0;
            end
        end

        genvar segment;
        for (segment = 0; segment < SEGMENT_COUNT;
             segment = segment + 1) begin : g_segment
            v5_p24_conv_activation_segment512x72 u_segment (
                .clk(clk),
                .rd_en(rd_en &&
                       (rd_segment == SEGMENT_W'(segment))),
                .rd_output_ce(rd_output_ce),
                .rd_addr(rd_addr[8:0]),
                .rd_data_q(segment_rd_data[segment]),
                .wr_en(wr_en &&
                       (wr_segment == SEGMENT_W'(segment))),
                .wr_addr(wr_addr[8:0]),
                .wr_data(wr_data)
            );
        end
    endgenerate
endmodule


// Conflict-free sixteen-bank local Conv activation provider.
//
// Physical layout for one native 72-bit/P24 spatial/channel tile:
//   within     = column * ceil(channels/24) + channel_tile
//   bank       = (within + 7*global_row) mod 16
//   local_addr = (global_row-stored_row_base)*row_blocks + within/16
//   row_blocks = ceil(width*ceil(channels/24)/16)
//
// A logical request issues all unique physical reads in one cycle (at most
// twelve).  Context, row predecode, geometry planning, bank-indexed routing,
// optional RAMB36 output registers, slot data and response are separate
// elastic stages.  The sixteen physical banks are also the sixteen response
// slots: lane metadata carries a bank id directly, so no recursive slot
// allocation or post-plan 12x16 slot search is required.  The pipeline remains
// II=1 without response backpressure.
// No AXI/DDR request interface exists in this block.
module v5_p24_conv_banked_window_provider #(
    parameter bit EXCLUSIVE_LOAD_PHASE = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    // Horizontal integer F(2,3), opt-in and inert for legacy instances.
    parameter integer ENABLE_DUAL_POSITION = 0,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    // Replaces the legacy two-copy per-record occupancy scanner with the G2
    // canonical C32 event-support sidecar.  Zero is the frozen legacy ABI.
    parameter integer ENABLE_EXACT_EVENT_SUPPORT = 0,
    // Keep the old payload-RAM occupancy rescan only for the independently
    // selectable legacy zero-group experiment.  Production G2-off builds set
    // this to zero: a requested mask service then emits an all-in-range dense
    // mask, while the duplicated occupancy RAMs and their address scanner are
    // compile-time dead.  The default preserves direct-provider legacy tests.
    parameter integer ENABLE_LEGACY_OCCUPANCY_SCANNER = 1,
    // Enables the liveness-certified Stage1 stem lease.  Zero is the frozen
    // provider ABI: bank base is forced to zero and all raw ports are inert.
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    // G4 versioned residency uses the SDP payload RAM write port while the
    // current generation is being read.  The result stream is mapped with an
    // independent, explicitly supplied geometry/base and therefore never
    // aliases the active generation.  Zero preserves the frozen provider ABI.
    parameter integer ENABLE_VERSIONED_GENERATION_WRITE = 0,
    parameter integer ENABLE_GENERATION_GEOMETRY_PREDECODE = 0,
    // P94: build exact-support metadata from the same physical W2 retirements
    // as payload RAM.  Default zero preserves the frozen provider behavior.
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    // Depthwise requests carry this many private spatial taps for every PE.
    // Two preserves the frozen baseline; four is the production acceleration
    // candidate.  Dense requests and the native P24 record format are
    // unchanged in either mode.
    parameter integer DW_TAPS_PER_PE = 2,
    parameter integer BANK_COUNT = 16,
    // 2560 covers the largest current non-stem full-frame bank depth (2352)
    // while mapping to at most five 512x72 RAMB36 primitives per bank.
    parameter integer BANK_DEPTH = 2560,
    parameter integer MAX_INPUT_H = 224,
    parameter integer MAX_INPUT_W = 224,
    parameter integer MAX_CHANNELS = 256,
    parameter integer MAX_OUTPUT_POSITIONS = 12544,
    parameter integer MAX_GROUPS = 128,
    parameter integer MAX_RECORDS = 50176,
    parameter integer POS_W =
        (MAX_OUTPUT_POSITIONS <= 1) ? 1 :
        $clog2(MAX_OUTPUT_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_OUTPUT_POSITIONS <= 1) ? 1 :
        $clog2(MAX_OUTPUT_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer RECORD_COUNT_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS + 1),
    parameter integer BANK_ADDR_W =
        (BANK_DEPTH <= 1) ? 1 : $clog2(BANK_DEPTH),
    parameter bit USE_DEDICATED_DW25_CLEAR = 1'b0,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  tri0  clear_dw25_dedicated,
    input  tri0  clear_ready_dedicated,

    input  logic cfg_valid,
    output logic cfg_ready,
    input  logic [15:0] cfg_input_h,
    input  logic [15:0] cfg_input_w,
    input  logic [15:0] cfg_stored_row_base,
    input  logic [15:0] cfg_stored_row_count,
    input  logic [RECORD_COUNT_W-1:0] cfg_record_count,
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
    input  tri0  cfg_dual_position,
    input  logic cfg_winograd_f23,
    input  logic [CHANNEL_W-1:0] cfg_output_channel_base,
    input  logic [PE_COUNT-1:0] cfg_pe_mask,
    // Assert only when reconfiguring another output-channel tile of the same
    // operator.  A new operator/input lifetime must rebuild exact support.
    input  logic cfg_reuse_support,
    // Per-bank circular base used only by the phase-morph stripe lease.  The
    // admitted resident span is never larger than BANK_DEPTH, so one
    // conditional subtraction implements the complete modulo operation.
    input  logic [BANK_ADDR_W-1:0] cfg_bank_addr_base,

    // Lease-only physical access.  A full-frame C16 stem record is written
    // before provider configuration and later copied through this pipelined
    // raw read port.  The normal request pipeline remains available while the
    // lease is active; the owner must keep raw and normal reads mutually
    // exclusive.  Tags are opaque and return in request order.
    input  logic phase_raw_lease_active,
    input  logic phase_raw_wr_valid,
    output logic phase_raw_wr_ready,
    input  logic [3:0] phase_raw_wr_bank,
    input  logic [BANK_ADDR_W-1:0] phase_raw_wr_addr,
    input  logic [71:0] phase_raw_wr_data,
    output logic phase_raw_wr_commit,
    output logic phase_raw_wr_idle,
    input  logic phase_raw_rd_req_valid,
    output logic phase_raw_rd_req_ready,
    input  logic [3:0] phase_raw_rd_req_bank,
    input  logic [BANK_ADDR_W-1:0] phase_raw_rd_req_addr,
    input  logic [13:0] phase_raw_rd_req_tag,
    output logic phase_raw_rd_rsp_valid,
    input  logic phase_raw_rd_rsp_ready,
    output logic [13:0] phase_raw_rd_rsp_tag,
    output logic [71:0] phase_raw_rd_rsp_data,
    output logic phase_raw_rd_idle,

    // Full-record initialization path used when a new resident input tile or
    // halo stripe is loaded into this bank set.
    input  logic load_valid,
    input  tri0 load_phase_active,
    output logic load_ready,
    input  logic [15:0] load_row,
    input  logic [15:0] load_column,
    input  logic [CHANNEL_W-1:0] load_channel_tile,
    input  logic [71:0] load_data,

    // P24 result writeback.  The base must be P24-aligned.  Even P8/P16 tail
    // batches replace one complete 72-bit word (inactive lanes are written 0),
    // so the store never performs a masked or read/modify/write access.
    input  logic batch_write_valid,
    output logic batch_write_ready,
    input  logic [15:0] batch_write_row,
    input  logic [15:0] batch_write_column,
    input  logic [CHANNEL_W-1:0] batch_write_channel_base,
    input  logic [PE_COUNT-1:0] batch_write_pe_mask,
    input  logic [PE_COUNT*3-1:0] batch_write_spike,

    // Independent next-generation result writeback.  Unlike batch_write,
    // this port is legal while the normal request pipeline is active: the
    // activation banks are simple-dual-port memories and the caller proves
    // that generation_write_bank_addr_base selects a disjoint address set.
    input  logic generation_write_valid,
    output logic generation_write_ready,
    output logic generation_write_ready_run_mode,
    input  logic [15:0] generation_write_row,
    input  logic [15:0] generation_write_column,
    input  logic [CHANNEL_W-1:0] generation_write_channel_base,
    input  logic [PE_COUNT-1:0] generation_write_pe_mask,
    input  logic [PE_COUNT*3-1:0] generation_write_spike,
    input  logic [15:0] generation_write_row_base,
    input  logic [15:0] generation_write_row_count,
    input  tri0 generation_write_geometry_supported,
    input  logic [15:0] generation_write_width,
    input  logic [CHANNEL_W-1:0] generation_write_channels,
    input  logic [BANK_ADDR_W-1:0] generation_write_bank_addr_base,
    output logic generation_write_commit,
    output logic generation_write_idle,
    output logic support_ordinary_w2_commit,
    output logic support_g4_w2_commit,

    // P94 co-versioned support lifecycle.  The core is the sole tag owner.
    // Ordinary preload uses tile_major=0; G4 generation write uses 1.
    input  logic support_build_cfg_valid,
    output logic support_build_cfg_ready,
    input  logic support_build_cfg_bootstrap,
    input  logic support_build_cfg_tile_major,
    input  logic [7:0] support_build_parent_epoch,
    input  logic [7:0] support_build_parent_generation,
    input  logic support_build_parent_slot,
    input  logic [15:0] support_build_parent_sequence,
    input  logic [7:0] support_build_target_epoch,
    input  logic [7:0] support_build_target_generation,
    input  logic support_build_target_slot,
    input  logic [15:0] support_build_target_sequence,
    input  logic [15:0] support_build_input_h,
    input  logic [15:0] support_build_input_w,
    input  logic [15:0] support_build_stored_row_base,
    input  logic [15:0] support_build_stored_row_count,
    input  logic [CHANNEL_W-1:0] support_build_input_channels,
    input  logic [31:0] support_build_expected_payload_commits,
    output logic support_build_cfg_accepted,
    output logic support_build_cfg_rejected,
    input  logic support_payload_seal_valid,
    output logic support_payload_seal_accepted,
    output logic support_payload_seal_rejected,
    output logic support_sealed,
    output logic support_build_publishable,
    input  logic support_publish_valid,
    output logic support_publish_ready,
    output logic support_publish_accepted,
    output logic support_publish_rejected,
    output logic support_build_poisoned,
    input  logic cfg_bind_published_support,
    input  logic [7:0] cfg_payload_epoch,
    input  logic [7:0] cfg_payload_generation,
    input  logic cfg_payload_slot,
    input  logic [15:0] cfg_payload_sequence,
    output logic support_cfg_active_match,
    output logic support_active_valid,
    output logic [7:0] support_active_epoch,
    output logic [7:0] support_active_generation,
    output logic support_active_slot,
    output logic [15:0] support_active_sequence,
    output logic [63:0] support_payload_commits_accepted,
    output logic [63:0] support_payload_commits_rejected,
    output logic [63:0] support_physical_commits,
    output logic [63:0] support_generations_completed,
    output logic [63:0] support_payload_seals_accepted,
    output logic [63:0] support_payload_seals_rejected,
    output logic [63:0] support_publications_accepted,
    output logic [63:0] support_publications_rejected,
    output logic [63:0] support_poisoned_builds,
    output logic [63:0] support_dropped_w2_commits,
    output logic [63:0] support_exact_masks,
    output logic [63:0] support_fallback_masks,
    output logic support_group_mask_exact,

    // Exact dense-Conv group-mask stream.  One start pulse launches an
    // ordered background scan of every configured output position.  The
    // independent occupancy copies allow this service to run beside normal
    // activation reads.  Unsupported/RGB/depthwise profiles return an all-one
    // in-range mask so a downstream scheduler can only lose an optimization,
    // never skip required work.
    input  logic group_mask_start,
    output logic group_mask_valid,
    input  logic group_mask_ready,
    output logic [POS_W-1:0] group_mask_position,
    output logic [MAX_GROUPS-1:0] group_mask_bits,

    input  logic req_valid,
    output logic req_ready,
    input  logic [POS_W-1:0] req_position,
    input  logic [GROUP_ADDR_W-1:0] req_group,

    output logic rsp_valid,
    input  logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_ADDR_W-1:0] rsp_group,
    output logic [LANES*3-1:0] activation_rsp_spike,
    // Each five-bit lane is signed: differences -7..7, sum 0..14.
    output logic [LANES*6-1:0] activation_rsp_winograd_spike,
    output logic [4:0] activation_rsp_winograd_component,
    output logic [LANES-1:0] activation_rsp_lane_valid,
    output logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        activation_rsp_dw_spike,
    output logic [PE_COUNT*LANES-1:0]
        activation_rsp_pe_lane_valid,
    output logic rsp_depthwise,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] accepted_requests,
    output logic [63:0] retired_responses,
    output logic [63:0] physical_reads,
    output logic [63:0] bank_conflicts,
    output logic [63:0] loaded_records,
    output logic [63:0] batch_writes,
    output logic [63:0] batch_tail_writes,
    output logic [63:0] response_backpressure_cycles,
    output logic [63:0] accepted_ii1_pairs,
    output logic [4:0] max_parallel_reads,
    output logic [63:0] ddr_requests
);
    // In F23 builds, the second LANES maps hold the independently padded
    // second operand. Legacy elaborations retain exactly the original maps.
    localparam integer DENSE_MAPS =
        LANES * (((ENABLE_WINOGRAD_F23 != 0) || (ENABLE_DUAL_POSITION != 0)) ? 2 : 1);
    // A depthwise tap fetches one native P24 record shared by every PE.  The
    // admitted depthwise ABI aligns output_channel_base_q to a record boundary,
    // so PE p always consumes lane p of that record.  Carry one bank selector
    // per tap instead of one general {slot,lane} map per PE/tap pair.
    localparam integer DW_TAP_MAPS = (DW_TAPS_PER_PE==25) ? 1 : DW_TAPS_PER_PE;
    // These values are elaboration-time constants.  Keeping the divisions out
    // of expected_groups() is important: an integer temporary selected by the
    // run-time kernel code can otherwise make Vivado infer a general divider
    // for a value that is fixed by DW_TAPS_PER_PE in every bitstream.
    localparam integer DW_K3_TAPS_PER_GROUP =
        (DW_TAPS_PER_PE > 4) ? 4 : DW_TAPS_PER_PE;
    localparam integer DW_K3_GROUPS =
        (9 + DW_K3_TAPS_PER_GROUP - 1) / DW_K3_TAPS_PER_GROUP;
    localparam integer DW_K7_GROUPS =
        (49 + DW_TAPS_PER_PE - 1) / DW_TAPS_PER_PE;
    localparam integer MAX_REQUEST_RECORDS = (DW_TAPS_PER_PE == 16) ? 16 : 12;
    localparam integer BANK_READ_SLOTS = BANK_COUNT;
    localparam integer PHASE_RAW_FIFO_DEPTH = 16;
    localparam integer PHASE_RAW_FIFO_W = 4;
    localparam integer GROUP_MASK_FIFO_DEPTH = 4;
    localparam integer GROUP_MASK_FIFO_PTR_W = 2;

    logic configured_q;
    logic cfg_pending_q;
    logic cfg_capacity_pending_q;
    logic cfg_commit_pending_q;
    logic cfg_reuse_support_q;
    logic fault_q;
    logic all_requests_accepted_q;

    logic [15:0] input_h_q;
    logic [15:0] input_w_q;
    logic [15:0] stored_row_base_q;
    logic [15:0] stored_row_count_q;
    logic [15:0] output_row_base_q;
    logic [15:0] output_h_q;
    logic [15:0] output_w_q;
    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic [RECORD_COUNT_W-1:0] record_count_q;
    logic [CHANNEL_W-1:0] input_channels_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    logic [2:0] kernel_side_q;
    logic [1:0] stride_q;
    logic [1:0] padding_q;
    logic depthwise_q;
    logic winograd_f23_q;
    logic [POSITION_COUNT_W-1:0] request_position_step;
    logic [CHANNEL_W-1:0] output_channel_base_q;
    logic [PE_COUNT-1:0] pe_mask_q;
    logic [4:0] records_per_pixel_q;
    logic [15:0] row_blocks_q;
    logic [15:0] records_per_row_q;
    logic [5:0] kernel_taps_q;
    logic [13:0] reduction_count_q;
    logic mode_rgb_q;
    logic mode_c16_q;
    logic [1:0] pow2_group_shift_q;
    logic [20:0] kw_record_offset_q [0:6];

    logic [POS_W-1:0] expected_position_q;
    logic [GROUP_ADDR_W-1:0] expected_group_q;
    logic [15:0] expected_output_row_q;
    logic [15:0] expected_output_col_q;

    // Attempt12 timing pipeline.  Each stage is elastic and therefore keeps
    // II=1 when the response sink is ready while cleanly freezing under
    // backpressure:
    //   context -> row-coordinate -> row-address -> tap-decode ->
    //   column/native-offset -> record-address -> lane-map -> bank-index plan
    //   -> RAM -> slot -> response.
    logic context_valid_q;
    (* extract_reset = "no" *) logic [POS_W-1:0] context_position_q;
    (* extract_reset = "no" *) logic [GROUP_ADDR_W-1:0] context_group_q;
    (* extract_reset = "no" *) logic [15:0] context_output_row_q;
    (* extract_reset = "no" *) logic [15:0] context_output_col_q;
    (* extract_reset = "no" *) logic context_depthwise_q;
    (* extract_reset = "no" *) logic context_last_q;

    // Attempt8 row-coordinate stage.  It terminates stride/padding and
    // residency comparisons before any local-address multiplication.
    logic row_coordinate_valid_q;
    logic [POS_W-1:0] row_coordinate_position_q;
    logic [GROUP_ADDR_W-1:0] row_coordinate_group_q;
    logic [15:0] row_coordinate_output_col_q;
    logic row_coordinate_depthwise_q;
    logic row_coordinate_last_q;
    logic signed [17:0] row_coordinate_local_row_q;
    logic signed [17:0] row_coordinate_input_row_q [0:6];
    logic row_coordinate_in_image_q [0:6];
    logic row_coordinate_resident_q [0:6];
    logic [3:0] row_coordinate_skew_q [0:6];

    logic row_valid_q;
    logic [POS_W-1:0] row_position_q;
    (* max_fanout = 16 *) logic [GROUP_ADDR_W-1:0] row_group_q;
    logic [8:0] row_group_dm3_q;
    logic row_is_last_quad_q;
    logic [15:0] row_output_col_q;
    logic row_depthwise_q;
    logic row_last_q;
    logic signed [17:0] row_input_row_q [0:6];
    logic row_in_image_q [0:6];
    logic row_resident_q [0:6];
    logic [BANK_ADDR_W-1:0] row_base_q [0:6];
    logic [3:0] row_skew_q [0:6];
    logic [BANK_ADDR_W-1:0] row_offset_q [0:6];

    // Attempt12 level 1: decode group -> tap/kernel-row/kernel-column and the
    // native-P24 channel tile only.  Column bounds and native record offsets
    // are deliberately deferred to the following elastic stage.
    logic tap_decode_valid_q;
    logic tap_decode_depthwise_q;
    logic tap_decode_last_q;
    logic [POS_W-1:0] tap_decode_position_q;
    logic [GROUP_ADDR_W-1:0] tap_decode_group_q;
    logic signed [17:0] tap_decode_input_col_base_q;
    logic signed [20:0] tap_decode_column_record_base_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic tap_decode_slot_valid_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [2:0] tap_decode_slot_kh_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [2:0] tap_decode_slot_kw_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [4:0] tap_decode_slot_channel_tile_q
        [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic tap_decode_row_resident_q [0:6];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [BANK_ADDR_W-1:0] tap_decode_row_base_q [0:6];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [3:0] tap_decode_row_skew_q [0:6];

    // Attempt12 level 2: form input_col/pixel validity/native-P24 record
    // offsets only.  The selected row base/skew and all physical
    // address/fault/count arithmetic remain in the following elastic stage.
    logic record_decode_valid_q;
    logic record_decode_depthwise_q;
    logic record_decode_last_q;
    logic [POS_W-1:0] record_decode_position_q;
    logic [GROUP_ADDR_W-1:0] record_decode_group_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic record_decode_slot_valid_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [2:0] record_decode_slot_kh_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [20:0] record_decode_slot_within_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic record_decode_row_resident_q [0:6];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [BANK_ADDR_W-1:0] record_decode_row_base_q [0:6];
    // Both circular-address candidates cross the same existing register wall.
    // The next stage adds the within-row offset in parallel, then selects by
    // the signed wrapped candidate. No response latency is added.
    logic signed [BANK_ADDR_W:0] record_decode_row_minus_depth_q [0:6];
    wire [BANK_ADDR_W:0] decode_row_base_sum [0:6];
    wire [BANK_ADDR_W-1:0] decode_row_base_normalized [0:6];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [3:0] record_decode_row_skew_q [0:6];

    // Attempt12 level 3: physical record descriptors only.  Lane mapping is
    // deliberately deferred to the following elastic stage.
    logic record_plan_valid_q;
    logic record_plan_depthwise_q;
    logic record_plan_last_q;
    logic [POS_W-1:0] record_plan_position_q;
    logic [GROUP_ADDR_W-1:0] record_plan_group_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic record_plan_record_valid_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [3:0] record_plan_record_bank_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [BANK_ADDR_W-1:0]
        record_plan_record_addr_q [0:MAX_REQUEST_RECORDS-1];
    logic [4:0] record_plan_read_count_q;
    // Preserve one fault bit per physical-record candidate at the record-plan
    // wall.  A scalar assigned repeatedly inside the slot loop synthesizes as
    // a serial priority/OR chain; reducing this registered vector at the next
    // existing wall keeps the original D->RP->G pipeline latency and II=1.
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic [MAX_REQUEST_RECORDS-1:0]
        record_plan_address_fault_vec_q;

    // Geometry stage.  Logical record ordinals are registered before they are
    // translated to physical bank ids.  This register wall breaks the old
    // input_channels -> per-lane unique-slot allocation carry chain.
    logic geometry_valid_q;
    logic geometry_depthwise_q;
    logic geometry_last_q;
    logic [POS_W-1:0] geometry_position_q;
    logic [GROUP_ADDR_W-1:0] geometry_group_q;
    (* extract_reset = "no", extract_enable = "no" *)
    logic geometry_dense_map_valid_q [0:DENSE_MAPS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [3:0] geometry_dense_map_record_q [0:DENSE_MAPS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [4:0] geometry_dense_map_lane_q [0:DENSE_MAPS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic geometry_record_valid_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [3:0] geometry_record_bank_q [0:MAX_REQUEST_RECORDS-1];
    (* extract_reset = "no", extract_enable = "no" *)
    logic [BANK_ADDR_W-1:0]
        geometry_record_addr_q [0:MAX_REQUEST_RECORDS-1];
    logic [4:0] geometry_read_count_q;
    logic geometry_address_fault_q;

    logic plan_valid_q;
    logic plan_depthwise_q;
    logic plan_last_q;
    logic [POS_W-1:0] plan_position_q;
    logic [GROUP_ADDR_W-1:0] plan_group_q;
    logic plan_dense_map_valid_q [0:DENSE_MAPS-1];
    logic [3:0] plan_dense_map_slot_q [0:DENSE_MAPS-1];
    logic [4:0] plan_dense_map_lane_q [0:DENSE_MAPS-1];
    // Depthwise tap validity is payload state, not a control-enable tree.
    (* extract_reset = "no", extract_enable = "no" *)
    logic plan_dw_tap_valid_q [0:DW_TAP_MAPS-1];
    logic [3:0] plan_dw_tap_slot_q [0:DW_TAP_MAPS-1];
    logic plan_slot_valid_q [0:BANK_READ_SLOTS-1];
    logic [BANK_ADDR_W-1:0]
        plan_slot_addr_q [0:BANK_READ_SLOTS-1];
    logic [4:0] plan_read_count_q;
    logic plan_address_fault_q;
    logic plan_bank_conflict_q;

    logic read_pending_q;
    logic pending_depthwise_q;
    logic pending_last_q;
    logic [POS_W-1:0] pending_position_q;
    logic [GROUP_ADDR_W-1:0] pending_group_q;
    logic dense_map_valid_q [0:DENSE_MAPS-1];
    logic [3:0] dense_map_slot_q [0:DENSE_MAPS-1];
    logic [4:0] dense_map_lane_q [0:DENSE_MAPS-1];
    logic dw_tap_valid_q [0:DW_TAP_MAPS-1];
    logic [3:0] dw_tap_slot_q [0:DW_TAP_MAPS-1];

    logic bank_pending_q;
    logic bank_depthwise_q;
    logic bank_last_q;
    logic [POS_W-1:0] bank_position_q;
    logic [GROUP_ADDR_W-1:0] bank_group_q;
    logic bank_dense_map_valid_q [0:DENSE_MAPS-1];
    logic [3:0] bank_dense_map_slot_q [0:DENSE_MAPS-1];
    logic [4:0] bank_dense_map_lane_q [0:DENSE_MAPS-1];
    logic bank_dw_tap_valid_q [0:DW_TAP_MAPS-1];
    logic [3:0] bank_dw_tap_slot_q [0:DW_TAP_MAPS-1];

    logic slot_pending_q;
    logic slot_depthwise_q;
    logic slot_last_q;
    logic [POS_W-1:0] slot_position_q;
    logic [GROUP_ADDR_W-1:0] slot_group_q;
    logic slot_dense_map_valid_q [0:DENSE_MAPS-1];
    logic [3:0] slot_dense_map_slot_q [0:DENSE_MAPS-1];
    logic [4:0] slot_dense_map_lane_q [0:DENSE_MAPS-1];
    logic slot_dw_tap_valid_q [0:DW_TAP_MAPS-1];
    logic [3:0] slot_dw_tap_slot_q [0:DW_TAP_MAPS-1];
    // DW16 slots are already coloured by relative physical bank.  Rotate
    // the sixteen records together instead of synthesizing sixteen unrelated
    // 16:1 record selectors.  The origin travels with the elastic slot token.
    logic [3:0] bank_dw_rotation_origin;
    logic [3:0] slot_dw_rotation_origin_q;
    wire [BANK_COUNT*72-1:0] dw_rotation_stage [0:4];
    always_comb begin
        bank_dw_rotation_origin = '0;
        for (integer tap_i=DW_TAP_MAPS-1; tap_i>=0; tap_i=tap_i-1)
            if (bank_dw_tap_valid_q[tap_i])
                bank_dw_rotation_origin = bank_dw_tap_slot_q[tap_i] - 4'(tap_i);
    end
    generate
        if (DW_TAPS_PER_PE == 16) begin : g_dw16_rotation
            for (genvar bank_i=0;bank_i<16;bank_i=bank_i+1) begin : g_input
                assign dw_rotation_stage[0][bank_i*72+:72] = slot_record_data_q[bank_i];
            end
            for (genvar level_i=0;level_i<4;level_i=level_i+1) begin : g_level
                for (genvar bank_i=0;bank_i<16;bank_i=bank_i+1) begin : g_bank
                    assign dw_rotation_stage[level_i+1][bank_i*72+:72] =
                        slot_dw_rotation_origin_q[level_i] ?
                        dw_rotation_stage[level_i][((bank_i+(1<<level_i))%16)*72+:72] :
                        dw_rotation_stage[level_i][bank_i*72+:72];
                end
            end
        end else begin : g_no_dw16_rotation
            for(genvar level_i=0;level_i<5;level_i=level_i+1)
                assign dw_rotation_stage[level_i]='0;
        end
    endgenerate

    logic [71:0] slot_record_data_q [0:BANK_READ_SLOTS-1];

    // 2026-09-16: exact 2D column reuse. The otherwise unused high
    // position bit tags internal prefill tokens; these never leave the provider.
    // Mode is a descriptor invariant. Decode at the same edge that captures
    // group_count_q and winograd_f23_q, before it enters the hot transform path.
    (* max_fanout = 64 *) logic winograd_2d_q;
    logic dual_position_q;
    logic request_accept_base;
    logic request_accept_dw25_base;
    logic prefill_fire,prefill_done_q;
    logic [3:0] prefill_group_q;
    wire slot_prefill = winograd_2d_q && slot_position_q[POS_W-1];
    wire [2:0] slot_channel_block = slot_group_q & ((1<<pow2_group_shift_q)-1);
    wire [1:0] slot_vertical_component;
    (* ram_style="distributed" *) logic [LANES*5-1:0] column_b [0:7],column_a [0:7];
    logic [LANES*5-1:0] assembled_vertical;
    logic [191:0] c16_pair23_q;
    logic [LANES*6-1:0] assembled_main,assembled_residual,rsp_residual_q;
    logic assembled_more,rsp_saved_last_q;
    // 2026-09-16: separate the two-axis transform from range detection and
    // residual arithmetic. One elastic token preserves II=1 and protects
    // the column operands during backpressure; legacy modes bypass it.
    // Register the vertical transform before the horizontal transform.
    // The token includes prefill/column ownership and follows the same
    // elastic credit rule as factor_data; no column is overwritten on stall.
    logic vertical_valid_q,vertical_ready;
    (* shreg_extract="no" *) logic [LANES*5-1:0] vertical_data_q;
    logic [LANES-1:0] vertical_lane_valid_q;
    logic [POS_W-1:0] vertical_position_q;
    logic [GROUP_ADDR_W-1:0] vertical_group_q;
    logic [3:0] vertical_component_q;
    logic [2:0] vertical_channel_block_q;
    logic vertical_last_q,vertical_prefill_q;
    // R11. Cache the second tile of each complete pair at output base 0.
    // The first tile is stored near the consumers. Each replay consumes one
    // entry per group, independent of residual splits at the response port.
    wire cfg_pair_cache = ENABLE_WINOGRAD_F23 && cfg_winograd_f23 &&
        (cfg_position_count[2:0]==0) && ((cfg_group_count==8 && cfg_position_count<=4096) ||
        (cfg_group_count==16 && cfg_position_count<=2048) ||
        (cfg_group_count==32 && cfg_position_count<=1024));
    logic replay_pairs,save_pairs;
    logic [11:0] tile_rd,tile_wr;
    logic tile_pending;
    logic [POS_W-1:0] tile_pos;
    logic [GROUP_ADDR_W-1:0] tile_group;
    logic tile_last;
    localparam integer TILE_BITS=LANES*7+4;
    logic [TILE_BITS-1:0] right_read;
    logic factor_valid_q,factor_ready,slot_response_ready;
    (* shreg_extract="no" *) logic [LANES*6-1:0] factor_data_q;
    logic [POS_W-1:0] factor_position_q;
    logic [GROUP_ADDR_W-1:0] factor_group_q;
    logic [3:0] factor_component_q;
    logic factor_last_q;
    // 2026-09-17: horizontal and 2D transforms share this elastic cut.
    // Keep the exact padding mask with the token, including horizontal edges.
    logic [LANES-1:0] factor_lane_valid_q;
    logic [LANES*6-1:0] factor_main, factor_residual;
    logic [LANES-1:0] factor_more;
    wire response_token_valid = winograd_f23_q ? factor_valid_q : (slot_pending_q && !slot_prefill);

    // Two non-fall-through response slots terminate the external READY cone.
    // Upstream capacity depends only on registered occupancy. Last/depthwise
    // travel with the complete packet; quiescence includes queued responses.
    // The DW25 lane mask is the outer product of 24 PE bits and
    // 25 valid taps. Carry just these through both registered slots.
    localparam integer RESPONSE_MASK_W = DW_TAPS_PER_PE == 25 ? 49 : PE_COUNT*LANES;
    localparam integer RESPONSE_QUEUE_W = 2 + POS_W + GROUP_ADDR_W +
        LANES*3 + LANES*6 + 5 + LANES +
        PE_COUNT*DW_TAPS_PER_PE*3 + RESPONSE_MASK_W;
    (* ram_style="registers" *)
    logic [RESPONSE_QUEUE_W-1:0] response_queue_data [0:1];
    logic [1:0] response_queue_count_q;
    logic response_queue_read_q, response_queue_write_q;
    logic response_ingress_valid, response_ingress_ready;
    logic response_queue_push, response_queue_pop, response_head_last;
    typedef struct packed {
        logic last;
        logic depthwise;
        logic [POS_W-1:0] position;
        logic [GROUP_ADDR_W-1:0] group_index;
        logic [LANES*3-1:0] spike;
        logic [LANES*6-1:0] winograd_spike;
        logic [4:0] component;
        logic [LANES-1:0] lane_valid;
        logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] dw_spike;
        logic [RESPONSE_MASK_W-1:0] pe_lane_valid;
    } response_packet_t;
    response_packet_t response_ingress_payload;

    logic rsp_valid_q;
    logic rsp_last_q;
    logic [POS_W-1:0] rsp_position_q;
    logic [GROUP_ADDR_W-1:0] rsp_group_q;
    logic rsp_depthwise_q;
    logic [LANES*3-1:0] rsp_spike_q;
    logic [LANES*6-1:0] rsp_winograd_spike_q;
    logic [4:0] rsp_winograd_component_q;
    logic [LANES-1:0] rsp_lane_valid_q;
    logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] rsp_dw_spike_q;
    logic [PE_COUNT*LANES-1:0] rsp_dw_valid_q;

    logic [BANK_COUNT-1:0] req_bank_en;
    logic [BANK_ADDR_W-1:0] req_bank_addr [0:BANK_COUNT-1];

    // Combinational output of the tap-decode stage.  No input-column bound or
    // native record-offset arithmetic exists in this cone.
    logic request_tap_slot_valid [0:MAX_REQUEST_RECORDS-1];
    logic [2:0] request_tap_slot_kh [0:MAX_REQUEST_RECORDS-1];
    logic [2:0] request_tap_slot_kw [0:MAX_REQUEST_RECORDS-1];
    logic [4:0] request_tap_slot_channel_tile
        [0:MAX_REQUEST_RECORDS-1];
    logic signed [17:0] request_tap_input_col_base;
    logic signed [20:0] request_tap_column_record_base;

    // Combinational output of the record-decode stage.  These are logical
    // descriptors only: no row-base selection or physical address exists in
    // this cone.
    logic request_decode_slot_valid [0:MAX_REQUEST_RECORDS-1];
    logic [2:0] request_decode_slot_kh [0:MAX_REQUEST_RECORDS-1];
    logic [20:0] request_decode_slot_within [0:MAX_REQUEST_RECORDS-1];

    // Combinational output of the geometry planner.  Slot fields here are
    // logical record ordinals only; they are registered in geometry_*_q.
    logic request_dense_valid [0:DENSE_MAPS-1];
    logic [3:0] request_dense_slot [0:DENSE_MAPS-1];
    logic [4:0] request_dense_lane [0:DENSE_MAPS-1];
    logic request_slot_valid [0:MAX_REQUEST_RECORDS-1];
    logic [3:0] request_slot_bank [0:MAX_REQUEST_RECORDS-1];
    logic [BANK_ADDR_W-1:0]
        request_slot_addr [0:MAX_REQUEST_RECORDS-1];
    logic [MAX_REQUEST_RECORDS-1:0] request_count_valid;
    logic [4:0] request_record_count;
    logic [MAX_REQUEST_RECORDS-1:0] request_address_fault_vec;

    // Combinational output of the bank-index routing stage.  These sixteen
    // slots are the physical banks themselves.
    logic bank_request_dense_valid [0:DENSE_MAPS-1];
    logic [3:0] bank_request_dense_slot [0:DENSE_MAPS-1];
    logic [4:0] bank_request_dense_lane [0:DENSE_MAPS-1];
    logic bank_request_dw_tap_valid [0:DW_TAP_MAPS-1];
    logic [3:0] bank_request_dw_tap_slot [0:DW_TAP_MAPS-1];
    logic bank_request_slot_valid [0:BANK_READ_SLOTS-1];
    logic [BANK_ADDR_W-1:0]
        bank_request_slot_addr [0:BANK_READ_SLOTS-1];
    logic [71:0] slot_read_data [0:BANK_READ_SLOTS-1];
    logic [71:0] selected_dw_tap_record [0:DW_TAP_MAPS-1];
    logic [4:0] bank_request_read_count;
    logic bank_request_conflict;

    // Shared row-address predecode.  All 32 dense lanes select one of seven
    // consecutive kernel rows, so only the first row needs a dynamic
    // local_row*row_blocks product; later rows are a recurrence.  This avoids
    // duplicating the address multiplier once per logical lane.
    logic signed [17:0] window_input_row [0:6];
    logic window_row_in_image [0:6];
    logic window_row_resident [0:6];
    logic [BANK_ADDR_W-1:0] window_row_base [0:6];
    logic [3:0] window_row_skew [0:6];
    logic signed [17:0] coordinate_local_row;
    logic signed [17:0] coordinate_input_row [0:6];
    logic coordinate_row_in_image [0:6];
    logic coordinate_row_resident [0:6];
    logic [3:0] coordinate_row_skew [0:6];
    logic signed [31:0] row_base_product;

    logic [BANK_COUNT-1:0] bank_wr_en;
    logic [BANK_ADDR_W-1:0] bank_wr_addr [0:BANK_COUNT-1];
    logic [71:0] bank_wr_data [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] bank_rd_en;
    logic [BANK_ADDR_W-1:0] bank_rd_addr [0:BANK_COUNT-1];
    logic [71:0] bank_rd_data [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] bank_occ_rd0_en;
    logic [BANK_ADDR_W-1:0] bank_occ_rd0_addr [0:BANK_COUNT-1];
    logic [2:0] bank_occ_rd0_data [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] bank_occ_rd1_en;
    logic [BANK_ADDR_W-1:0] bank_occ_rd1_addr [0:BANK_COUNT-1];
    logic [2:0] bank_occ_rd1_data [0:BANK_COUNT-1];

    // The mask scanner consumes up to two P24 records from each physical bank
    // per cycle and retains one response position under construction.  The
    // issue cursor may already enter the next position while the previous last
    // round returns; tile-zero issue therefore reserves one mask-FIFO slot.
    logic group_mask_run_active_q;
    logic group_mask_profile_supported_q;
    logic group_mask_position_active_q;
    logic group_mask_issue_done_q;
    logic [POS_W-1:0] group_mask_scan_position_q;
    logic [15:0] group_mask_scan_output_row_q;
    logic [15:0] group_mask_scan_output_col_q;
    logic [4:0] group_mask_scan_tile_q;
    logic [MAX_GROUPS-1:0] group_mask_accum_q;
    logic group_mask_unknown_q;

    logic group_mask_issue_round;
    logic group_mask_issue_round_last;
    logic group_mask_issue_round_unknown;
    logic [BANK_COUNT-1:0] group_mask_issue0_valid;
    logic [BANK_ADDR_W-1:0]
        group_mask_issue0_addr [0:BANK_COUNT-1];
    logic [11:0] group_mask_issue0_flat_base [0:BANK_COUNT-1];
    logic [2:0] group_mask_issue0_chunk_valid [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] group_mask_issue1_valid;
    logic [BANK_ADDR_W-1:0]
        group_mask_issue1_addr [0:BANK_COUNT-1];
    logic [11:0] group_mask_issue1_flat_base [0:BANK_COUNT-1];
    logic [2:0] group_mask_issue1_chunk_valid [0:BANK_COUNT-1];

    logic group_mask_read_round_valid_q;
    logic group_mask_read_round_last_q;
    logic group_mask_read_round_unknown_q;
    logic [POS_W-1:0] group_mask_read_round_position_q;
    logic [BANK_COUNT-1:0] group_mask_read0_valid_q;
    logic [11:0] group_mask_read0_flat_base_q [0:BANK_COUNT-1];
    logic [2:0] group_mask_read0_chunk_valid_q [0:BANK_COUNT-1];
    logic [BANK_COUNT-1:0] group_mask_read1_valid_q;
    logic [11:0] group_mask_read1_flat_base_q [0:BANK_COUNT-1];
    logic [2:0] group_mask_read1_chunk_valid_q [0:BANK_COUNT-1];
    logic [MAX_GROUPS-1:0] group_mask_response_bits;
    logic group_mask_response_unknown;
    logic group_mask_response_last;

    logic [POS_W-1:0]
        group_mask_fifo_position [0:GROUP_MASK_FIFO_DEPTH-1];
    logic [MAX_GROUPS-1:0]
        group_mask_fifo_bits [0:GROUP_MASK_FIFO_DEPTH-1];
    logic [GROUP_MASK_FIFO_PTR_W-1:0] group_mask_fifo_wr_ptr_q;
    logic [GROUP_MASK_FIFO_PTR_W-1:0] group_mask_fifo_rd_ptr_q;
    logic [GROUP_MASK_FIFO_PTR_W:0] group_mask_fifo_count_q;
    logic group_mask_fifo_push;
    logic group_mask_fifo_pop;
    logic group_mask_fifo_space;
    logic group_mask_new_position_space;
    logic [POS_W-1:0] group_mask_fifo_push_position;
    logic [MAX_GROUPS-1:0] group_mask_fifo_push_bits;
    logic group_mask_scan_push;
    logic group_mask_fallback_push;
    logic [MAX_GROUPS-1:0] group_mask_in_range_bits;

    logic legacy_group_mask_start;
    logic legacy_group_mask_valid;
    logic [POS_W-1:0] legacy_group_mask_position;
    logic [MAX_GROUPS-1:0] legacy_group_mask_bits;
    logic exact_group_mask_valid;
    logic [POS_W-1:0] exact_group_mask_position;
    logic [MAX_GROUPS-1:0] exact_group_mask_bits;
    logic exact_group_mask_busy;
    logic exact_support_complete;
    logic exact_support_certificate_valid;
    logic exact_group_mask_fault;
    logic [63:0] exact_masks_emitted;
    logic [63:0] exact_fallback_masks;
    logic [63:0] exact_support_words_written;
    logic mask_service_busy;
    logic cv_group_mask_valid;
    logic [POS_W-1:0] cv_group_mask_position;
    logic [MAX_GROUPS-1:0] cv_group_mask_bits;
    logic cv_group_mask_exact;
    logic cv_group_mask_busy;
    logic cv_internal_fault;
    logic cv_payload_commit_ready;
    logic cv_payload_commit_accepted;
    logic cv_payload_commit_rejected;
    logic cv_support_physical_commit;
    logic [63:0] cv_masks_emitted;

    logic [BANK_ADDR_W-1:0] bank_addr_base_q;
    logic phase_raw_active;
    logic phase_raw_wr_cmd_valid_q;
    logic [3:0] phase_raw_wr_cmd_bank_q;
    logic [BANK_ADDR_W-1:0] phase_raw_wr_cmd_addr_q;
    logic [71:0] phase_raw_wr_cmd_data_q;
    logic phase_raw_wr_fire;
    logic phase_raw_wr_payload_capture;
    logic phase_raw_rd_req_fire;
    // Register the accepted raw-read command before it reaches the physical
    // RAM enable mux.  The old combinational path carried FIFO occupancy
    // (phase_raw_fifo_count_q) through ready/fire directly into RAMB36
    // ENARDEN.  A one-cycle issue register preserves request order and the
    // existing two-cycle response alignment while removing that global
    // elastic-FIFO count from the BRAM enable timing cone.
    (* KEEP = "TRUE" *) logic phase_raw_rd_issue_valid_q;
    logic [3:0] phase_raw_rd_issue_bank_q;
    logic [BANK_ADDR_W-1:0] phase_raw_rd_issue_addr_q;
    logic phase_raw_rd_pipe0_valid_q;
    logic [3:0] phase_raw_rd_pipe0_bank_q;
    logic [13:0] phase_raw_rd_pipe0_tag_q;
    logic phase_raw_rd_pipe1_valid_q;
    logic [3:0] phase_raw_rd_pipe1_bank_q;
    logic [13:0] phase_raw_rd_pipe1_tag_q;
    logic phase_raw_rd_pipe2_valid_q;
    (* max_fanout = 36 *) logic [3:0] phase_raw_rd_pipe2_bank_q;
    logic [13:0] phase_raw_rd_pipe2_tag_q;
    logic phase_raw_rd_pipe3_valid_q;
    logic [1:0] phase_raw_rd_pipe3_bank_hi_q;
    logic [13:0] phase_raw_rd_pipe3_tag_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [71:0] phase_raw_rd_quad_q [0:3];
    wire [71:0] phase_raw_rd_pipe3_data_c =
        phase_raw_rd_quad_q[phase_raw_rd_pipe3_bank_hi_q];
    // The response head is a registered 86-bit {tag,data} fall-through slot.
    // The array below is only the elastic backing store, so the raw FIFO
    // pointer never appears in the external response/certificate cone.
    (* KEEP = "TRUE" *) logic [85:0] phase_raw_rsp_head_q;
    logic phase_raw_rsp_head_valid_q;
    logic [71:0] phase_raw_fifo_data [0:PHASE_RAW_FIFO_DEPTH-1];
    logic [13:0] phase_raw_fifo_tag [0:PHASE_RAW_FIFO_DEPTH-1];
    logic [PHASE_RAW_FIFO_W-1:0] phase_raw_fifo_wr_ptr_q;
    logic [PHASE_RAW_FIFO_W-1:0] phase_raw_fifo_rd_ptr_q;
    logic [PHASE_RAW_FIFO_W:0] phase_raw_fifo_count_q;
    logic phase_raw_fifo_push;
    logic phase_raw_fifo_pop;
    logic phase_raw_head_slot_ready;
    logic phase_raw_fifo_bypass;
    logic phase_raw_fifo_backing_push;
    logic phase_raw_fifo_backing_pop;
    logic [PHASE_RAW_FIFO_W:0] phase_raw_reserved_slots;
    logic phase_raw_workspace_invalidate;

    // Independent II=1 write pipeline.  Raw load/batch commands are first
    // captured, then the bounded column/row products are registered in
    // parallel, and only a final registered physical bank/address command
    // drives RAMB36 write enable.  This prevents the old two-DSP/carry chain
    // from crossing directly from the interface boundary to WEBWE.
    logic write_cmd_valid_q;
    logic write_cmd_is_batch_q;
    logic write_cmd_is_generation_q;
    logic [15:0] write_cmd_row_q;
    // Register the row displacement at W0, separately from the W1
    // product and absolute-address limit. Keep the original 21-bit wrap
    // on illegal coordinates as well as the independent bounds check.
    (* use_dsp="no" *) logic [20:0] write_cmd_offset_q;
    logic [15:0] write_cmd_column_q;
    logic [CHANNEL_W-1:0] write_cmd_channel_tile_q;
    logic [CHANNEL_W-1:0] write_cmd_channel_base_q;
    logic [PE_COUNT-1:0] write_cmd_pe_mask_q;
    logic [71:0] write_cmd_data_q;
    logic [PE_COUNT-1:0] write_cmd_support_pe_mask_q;
    logic [7:0] write_cmd_support_epoch_q;
    logic [7:0] write_cmd_support_generation_q;
    logic write_cmd_support_slot_q;
    logic [15:0] write_cmd_support_sequence_q;
    logic [15:0] write_cmd_row_base_q;
    logic [15:0] write_cmd_row_count_q;
    logic [15:0] write_cmd_width_q;
    logic [CHANNEL_W-1:0] write_cmd_channels_q;
    logic [4:0] write_cmd_records_per_pixel_q;
    logic [15:0] write_cmd_row_blocks_q;
    logic [4:0] gen_records_per_pixel_pre_q;
    logic [15:0] gen_row_blocks_pre_q;
    logic [BANK_ADDR_W-1:0] write_cmd_bank_addr_base_q;
    logic write_cmd_coordinates_ok;
    logic [5:0] write_cmd_active_pes;
    logic [20:0] write_cmd_within;
    (* use_dsp = "no" *) logic [20:0] write_cmd_row_product;
    logic [3:0] write_cmd_row_skew;
    logic [71:0] write_accept_data;

    logic write_calc_valid_q;
    logic write_calc_coordinates_ok_q;
    logic write_calc_is_batch_q;
    logic write_calc_is_generation_q;
    logic [20:0] write_calc_within_q;
    (* use_dsp = "no" *) logic [20:0] write_calc_row_product_q;
    logic [3:0] write_calc_row_skew_q;
    logic [BANK_ADDR_W-1:0] write_calc_bank_addr_base_q;
    logic [71:0] write_calc_data_q;
    logic [15:0] write_calc_row_q;
    logic [15:0] write_calc_column_q;
    logic [CHANNEL_W-1:0] write_calc_channel_tile_q;
    logic [CHANNEL_W-1:0] write_calc_channel_base_q;
    logic [2:0] write_calc_record_occupancy_q;
    logic [PE_COUNT-1:0] write_calc_support_pe_mask_q;
    logic [7:0] write_calc_support_epoch_q;
    logic [7:0] write_calc_support_generation_q;
    logic write_calc_support_slot_q;
    logic [15:0] write_calc_support_sequence_q;
    logic [20:0] write_calc_selected_addr;
    logic [20:0] write_calc_selected_addr_based;
    // Retimed fault term: the W2 commit path only ORs this single flop, so the
    // address arithmetic and its compare leave the fault cone entirely.
    logic [21:0] write_cmd_addr_based_raw;
    logic write_calc_addr_overflow_q;
    logic [3:0] write_calc_selected_bank;

    logic write_commit_valid_q;
    logic write_commit_is_generation_q;
    logic write_commit_is_batch_q;
    logic [3:0] write_commit_bank_q;
    logic [BANK_ADDR_W-1:0] write_commit_addr_q;
    logic [71:0] write_commit_data_q;
    logic [15:0] write_commit_row_q;
    logic [15:0] write_commit_column_q;
    logic [CHANNEL_W-1:0] write_commit_channel_base_q;
    logic [PE_COUNT-1:0] write_commit_support_pe_mask_q;
    logic [7:0] write_commit_support_epoch_q;
    logic [7:0] write_commit_support_generation_q;
    logic write_commit_support_slot_q;
    logic [15:0] write_commit_support_sequence_q;
    logic cv_payload_commit_valid;

    logic latched_cfg_basic_ok;
    logic latched_cfg_basic_profile_ok;
    logic latched_cfg_basic_bounds_ok;
    logic latched_cfg_basic_mask_ok;
    logic latched_cfg_basic_wino_ok;
    logic registered_cfg_ok;
    logic [2:0] cfg_kernel_side;
    logic [4:0] cfg_records_per_pixel;
    logic [15:0] latched_row_blocks;
    logic [5:0] cfg_kernel_taps;
    logic [13:0] cfg_reduction_count;
    logic [GROUP_COUNT_W-1:0] latched_expected_groups;
    logic [POSITION_COUNT_W-1:0] latched_expected_positions;
    logic [RECORD_COUNT_W-1:0] latched_expected_records;
    logic [5:0] latched_active_pes;
    logic cfg_validation_basic_ok_q;
    logic cfg_validation_basic_profile_ok_q;
    logic cfg_validation_basic_bounds_ok_q;
    logic cfg_validation_basic_mask_ok_q;
    logic cfg_validation_basic_wino_ok_q;
    logic cfg_validation_capacity_ok_q;
    logic [GROUP_COUNT_W-1:0] cfg_validation_expected_groups_q;
    logic [POSITION_COUNT_W-1:0] cfg_validation_expected_positions_q;
    logic [RECORD_COUNT_W-1:0] cfg_validation_expected_records_q;
    logic [5:0] cfg_validation_active_pes_q;

    logic compute_pipeline_empty;
    logic write_pipeline_empty;
    logic pipeline_empty;
    logic response_stage_ready;
    logic slot_stage_ready;
    logic bank_stage_ready;
    logic read_stage_ready;
    logic plan_stage_ready;
    logic geometry_stage_ready;
    logic record_plan_stage_ready;
    logic record_decode_stage_ready;
    logic tap_decode_stage_ready;
    logic row_stage_ready;
    logic row_coordinate_stage_ready;
    logic context_stage_ready;
    logic req_fire;
    logic plan_fire;
    logic rsp_fire;
    logic load_fire;
    logic batch_write_fire;
    logic generation_write_fire;
    logic previous_req_fire_q;

    logic [LANES*3-1:0] assembled_spike;
    logic [LANES*3-1:0] assembled_odd_spike;
    logic [LANES*6-1:0] assembled_winograd_spike;
    // The legacy bypass must not enter the 2D clipping cone. Putting its mux
    // before clipping reconnects the transform and last-token logic across
    // the intended factor register in static timing. Select after clipping.
    assign assembled_main = winograd_f23_q ? factor_main :
        (dual_position_q ? {96'd0, assembled_odd_spike} : assembled_winograd_spike);
    assign assembled_residual = winograd_2d_q ? factor_residual : '0;
    assign assembled_more = winograd_2d_q && (|factor_more);
    logic [3:0] slot_winograd_component;
    logic [3:0] slot_winograd_component_q;
    logic [1:0] slot_vertical_component_q;
    (* shreg_extract = "no", max_fanout = 16 *)
    logic slot_vertical_sub_lo_q;
    (* shreg_extract = "no", max_fanout = 16 *)
    logic slot_vertical_sub_hi_q;
    wire bank_prefill_c = winograd_2d_q && bank_position_q[POS_W-1];
    wire [3:0] bank_winograd_component_c =
        ((ENABLE_F23_EXACT_EXTENSION != 0) && mode_c16_q) ?
        (winograd_2d_q ? 4'(bank_group_q<<1) : {2'b0,bank_group_q[0],1'b0}) :
        (winograd_2d_q ? 4'(bank_group_q >> pow2_group_shift_q) :
         {2'b0,2'(bank_group_q >> pow2_group_shift_q)});
    wire [1:0] bank_vertical_component_c = bank_prefill_c ? 2'd0 :
        (mode_c16_q ? (2'(bank_group_q>>1)+(bank_group_q[0] ? 2'd1 : 2'd0)) :
        (bank_winograd_component_c[1:0]==3 ?
         bank_winograd_component_c[3:2]+2'd1 : bank_winograd_component_c[3:2]));
    wire bank_vertical_sub_lo_c = !(winograd_2d_q ?
        (bank_vertical_component_c == 2'd1) :
        (((ENABLE_F23_EXACT_EXTENSION != 0) && mode_c16_q) ?
         1'b0 : (bank_winograd_component_c == 4'd1)));
    wire bank_vertical_sub_hi_c = !(winograd_2d_q ?
        (bank_vertical_component_c == 2'd1) :
        (((ENABLE_F23_EXACT_EXTENSION != 0) && mode_c16_q) ?
         (!bank_winograd_component_c[1]) : (bank_winograd_component_c == 4'd1)));
    assign slot_vertical_component = slot_vertical_component_q;
    logic [LANES-1:0] assembled_lane_valid;
    logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] assembled_dw_spike;
    logic [PE_COUNT*LANES-1:0] assembled_dw_valid;

    function automatic [2:0] kernel_side_from_code(
        input logic [1:0] code
    );
        begin
            unique case (code)
                2'd1: kernel_side_from_code = 3'd1;
                2'd3: kernel_side_from_code = 3'd3;
                2'd2: kernel_side_from_code = 3'd7;
                default: kernel_side_from_code = '0;
            endcase
        end
    endfunction

    function automatic logic contiguous_low_mask(
        input logic [PE_COUNT-1:0] mask
    );
        logic zero_seen;
        logic ok;
        integer index;
        begin
            zero_seen = 1'b0;
            ok = (mask != '0);
            for (index = 0; index < PE_COUNT; index = index + 1) begin
                if (!mask[index])
                    zero_seen = 1'b1;
                else if (zero_seen)
                    ok = 1'b0;
            end
            contiguous_low_mask = ok;
        end
    endfunction

    function automatic [PE_COUNT-1:0] support_mask_for_p24_tile(
        input integer channels,
        input integer channel_tile
    );
        integer lane;
        integer channel_base;
        begin
            support_mask_for_p24_tile = '0;
            if (PE_COUNT == 24) begin
                // The production P24 profiles are a finite whitelist.  Keep
                // this a literal decode so W0 support metadata has no dynamic
                // tile*PE_COUNT DSP/carry cone.
                unique case (channels)
                    3: begin
                        unique case (channel_tile)
                            0: support_mask_for_p24_tile = 24'h000007;
                            default: support_mask_for_p24_tile = '0;
                        endcase
                    end
                    16: begin
                        unique case (channel_tile)
                            0: support_mask_for_p24_tile = 24'h00ffff;
                            default: support_mask_for_p24_tile = '0;
                        endcase
                    end
                    32: begin
                        unique case (channel_tile)
                            0: support_mask_for_p24_tile = 24'hffffff;
                            1: support_mask_for_p24_tile = 24'h0000ff;
                            default: support_mask_for_p24_tile = '0;
                        endcase
                    end
                    64: begin
                        unique case (channel_tile)
                            0, 1: support_mask_for_p24_tile = 24'hffffff;
                            2: support_mask_for_p24_tile = 24'h00ffff;
                            default: support_mask_for_p24_tile = '0;
                        endcase
                    end
                    128: begin
                        unique case (channel_tile)
                            0, 1, 2, 3, 4:
                                support_mask_for_p24_tile = 24'hffffff;
                            5: support_mask_for_p24_tile = 24'h0000ff;
                            default: support_mask_for_p24_tile = '0;
                        endcase
                    end
                    256: begin
                        unique case (channel_tile)
                            0, 1, 2, 3, 4, 5, 6, 7, 8, 9:
                                support_mask_for_p24_tile = 24'hffffff;
                            10: support_mask_for_p24_tile = 24'h00ffff;
                            default: support_mask_for_p24_tile = '0;
                        endcase
                    end
                    default: support_mask_for_p24_tile = '0;
                endcase
            end else begin
                // Parameter-compatible fallback for non-P24 unit builds.
                channel_base = channel_tile * PE_COUNT;
                for (lane = 0; lane < PE_COUNT; lane = lane + 1)
                    if (channel_base + lane < channels)
                        support_mask_for_p24_tile[lane] = 1'b1;
            end
        end
    endfunction

    function automatic [2:0] masked_record_occupancy(
        input logic [71:0] record,
        input logic [PE_COUNT-1:0] valid_lanes
    );
        integer chunk;
        integer lane;
        begin
            masked_record_occupancy = '0;
            for (chunk = 0; chunk < 3; chunk = chunk + 1)
                for (lane = 0; lane < 8; lane = lane + 1)
                    if (valid_lanes[chunk*8 + lane] &&
                        (record[(chunk*8 + lane)*3 +: 3] != 3'd0))
                        masked_record_occupancy[chunk] = 1'b1;
        end
    endfunction

    function automatic [5:0] mask_popcount(
        input logic [PE_COUNT-1:0] mask
    );
        integer index;
        logic [5:0] value;
        begin
            value = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                value = value + mask[index];
            mask_popcount = value;
        end
    endfunction

    // Balanced population count for the fixed twelve-record request window.
    // The admitted geometry proof guarantees every resident address is below
    // BANK_DEPTH, so physical-read accounting depends only on the registered
    // descriptor/residency bits.  Keeping it independent of the parallel
    // row-base address adders removes their former path into the count flops.
    function automatic [4:0] request_popcount12(
        input logic [MAX_REQUEST_RECORDS-1:0] mask
    );
        logic [15:0] padded;
        logic [1:0] pairs [0:7];
        logic [2:0] quads [0:3];
        logic [3:0] octets [0:1];
        begin
            padded = 16'(mask);
            for (integer i=0; i<8; i=i+1)
                pairs[i] = {1'b0,padded[2*i]} + {1'b0,padded[2*i+1]};
            for (integer i=0; i<4; i=i+1)
                quads[i] = {1'b0,pairs[2*i]} + {1'b0,pairs[2*i+1]};
            for (integer i=0; i<2; i=i+1)
                octets[i] = {1'b0,quads[2*i]} + {1'b0,quads[2*i+1]};
            request_popcount12 = {1'b0,octets[0]} + {1'b0,octets[1]};
        end
    endfunction

    // Greedy colouring of the fixed 7x7 taps by their relative physical
    // bank. Slot s selects bank (spatial_origin + s) mod 16. Each group
    // therefore reads each bank at most once; unused slots are exact zero.
    function automatic integer dw16_coloured_tap(input integer channels,
        input integer group_index, input integer slot_index);
        logic [95:0] packed_taps;
        begin
            packed_taps = {16{6'd63}};
            case (channels)
                32: case (group_index)
                    0: packed_taps = 96'h2ce2862452041c3542341300;
                    1: packed_taps = 96'h69d65c6145d35929118d06cf;
                    2: packed_taps = 96'ha6ca2b9ea9a2961fe0fdffde;
                    3: packed_taps = 96'hffffffffffffff0feffeefed;
                    default: ;
                endcase
                64: case (group_index)
                    0: packed_taps = 96'h14e2445c80d61c25500463c0;
                    1: packed_taps = 96'h7584dc85236044c7da2de64a;
                    2: packed_taps = 96'h9e2ae6fea97f6e4a7f8e8fd4;
                    3: packed_taps = 96'hfffff0fffbfffeefffb7ffec;
                    default: ;
                endcase
                128: case (group_index)
                    0: packed_taps = 96'h2c52023502841c13062435c0;
                    1: packed_taps = 96'h94e6535a16de61254f694a11;
                    2: packed_taps = 96'hfdffdc9ea92fa6c9a08ddfe2;
                    3: packed_taps = 96'hff0fedfffffffffffffeefeb;
                    default: ;
                endcase
                default: ;
            endcase
            dw16_coloured_tap = integer'(packed_taps[slot_index*6+:6]);
        end
    endfunction

    // Bounded channel arithmetic for P24 tiles.  Explicit ranges avoid a
    // runtime divider/modulo in the synthesized request planner.
    function automatic [3:0] channel_tile24(input integer channel);
        begin
            if (channel < 24)       channel_tile24 = 4'd0;
            else if (channel < 48)  channel_tile24 = 4'd1;
            else if (channel < 72)  channel_tile24 = 4'd2;
            else if (channel < 96)  channel_tile24 = 4'd3;
            else if (channel < 120) channel_tile24 = 4'd4;
            else if (channel < 144) channel_tile24 = 4'd5;
            else if (channel < 168) channel_tile24 = 4'd6;
            else if (channel < 192) channel_tile24 = 4'd7;
            else if (channel < 216) channel_tile24 = 4'd8;
            else if (channel < 240) channel_tile24 = 4'd9;
            else                    channel_tile24 = 4'd10;
        end
    endfunction

    function automatic [4:0] channel_lane24(input integer channel);
        integer tile;
        begin
            tile = channel_tile24(channel);
            channel_lane24 = 5'(channel - tile*24);
        end
    endfunction

    function automatic [4:0] records_for_channels24(input integer channels);
        begin
            if (channels <= 0)       records_for_channels24 = 5'd0;
            else if (channels <= 24) records_for_channels24 = 5'd1;
            else if (channels <= 48) records_for_channels24 = 5'd2;
            else if (channels <= 72) records_for_channels24 = 5'd3;
            else if (channels <= 96) records_for_channels24 = 5'd4;
            else if (channels <= 120) records_for_channels24 = 5'd5;
            else if (channels <= 144) records_for_channels24 = 5'd6;
            else if (channels <= 168) records_for_channels24 = 5'd7;
            else if (channels <= 192) records_for_channels24 = 5'd8;
            else if (channels <= 216) records_for_channels24 = 5'd9;
            else if (channels <= 240) records_for_channels24 = 5'd10;
            else                      records_for_channels24 = 5'd11;
        end
    endfunction

    // All admitted Stage1/Stage2 geometries use one of these ten immutable
    // {width, input-channel} pairs.  Decode the physical row stride directly
    // instead of rebuilding ceil(width*ceil(channels/24)/16) from the live
    // configuration payload.  Besides removing an unnecessary multiplier,
    // this makes the C0 payload capture a hard register wall before any
    // run-time row-address state is derived.
    function automatic [15:0] row_blocks_for_profile(
        input integer width,
        input integer channels
    );
        begin
            row_blocks_for_profile = 16'd0;
            unique case (width)
                224: if (channels == 3)
                         row_blocks_for_profile = 16'd14;
                112: begin
                    unique case (channels)
                        16: row_blocks_for_profile = 16'd7;
                        32: row_blocks_for_profile = 16'd14;
                        64: row_blocks_for_profile = 16'd21;
                        default: row_blocks_for_profile = 16'd0;
                    endcase
                end
                56: begin
                    unique case (channels)
                        32:  row_blocks_for_profile = 16'd7;
                        64:  row_blocks_for_profile = 16'd11;
                        128: row_blocks_for_profile = 16'd21;
                        default: row_blocks_for_profile = 16'd0;
                    endcase
                end
                28: begin
                    unique case (channels)
                        64:  row_blocks_for_profile = 16'd6;
                        128: row_blocks_for_profile = 16'd11;
                        256: row_blocks_for_profile = 16'd20;
                        default: row_blocks_for_profile = 16'd0;
                    endcase
                end
                default: row_blocks_for_profile = 16'd0;
            endcase
        end
    endfunction

    // Exact logical records per admitted row.  Keeping this as the same
    // immutable profile lookup as row_blocks avoids the former chained
    //   stored_rows * input_width * records_per_pixel
    // DSP path.  C0 registers the lookup and C1 therefore contains only one
    // bounded multiply into cfg_validation_expected_records_q.
    function automatic [15:0] records_per_row_for_profile(
        input integer width,
        input integer channels
    );
        begin
            records_per_row_for_profile = 16'd0;
            unique case (width)
                224: if (channels == 3)
                         records_per_row_for_profile = 16'd224;
                112: begin
                    unique case (channels)
                        16: records_per_row_for_profile = 16'd112;
                        32: records_per_row_for_profile = 16'd224;
                        64: records_per_row_for_profile = 16'd336;
                        default: records_per_row_for_profile = 16'd0;
                    endcase
                end
                56: begin
                    unique case (channels)
                        32:  records_per_row_for_profile = 16'd112;
                        64:  records_per_row_for_profile = 16'd168;
                        128: records_per_row_for_profile = 16'd336;
                        default: records_per_row_for_profile = 16'd0;
                    endcase
                end
                28: begin
                    unique case (channels)
                        64:  records_per_row_for_profile = 16'd84;
                        128: records_per_row_for_profile = 16'd168;
                        256: records_per_row_for_profile = 16'd308;
                        default: records_per_row_for_profile = 16'd0;
                    endcase
                end
                default: records_per_row_for_profile = 16'd0;
            endcase
        end
    endfunction

    function automatic logic supported_channel_count(input integer channels);
        begin
            supported_channel_count = (channels == 3) ||
                (channels == 16) || (channels == 32) ||
                (channels == 64) || (channels == 128) ||
                (channels == 256);
        end
    endfunction

    // Attempt13 admits only Stage1/Stage2 operator profiles covered by the
    // exhaustive bank-conflict proof.  output_h/output_row_base and resident
    // row ranges may be striped, so the profile key uses the immutable input
    // frame shape and full output-row width.  The final C32/DW/K3 profile is a
    // verification profile used for P8 tail coverage and is enumerated by the
    // same proof script.
    function automatic logic proven_geometry_profile(
        input integer input_h,
        input integer input_w,
        input integer output_w,
        input integer channels,
        input integer kernel_side,
        input integer stride,
        input integer padding,
        input logic depthwise
    );
        logic profile_ok;
        begin
            profile_ok = 1'b0;
            if ((input_h == 224) && (input_w == 224) &&
                (output_w == 112)) begin
                profile_ok = !depthwise && (channels == 3) &&
                    (kernel_side == 7) && (stride == 2) && (padding == 3);
            end else if (((input_h == 112) || (input_h == 9) ||
                          (input_h == 23) || (input_h == 27) ||
                          (input_h == 28)) && (input_w == 112) &&
                         (output_w == 112)) begin
                // Stage1 replays the same five proven operators over bounded
                // halo-resident stripes.  Admit only the four heights emitted
                // by the locked stripe scheduler; all other partial heights
                // remain rejected by configuration validation.
                profile_ok =
                    (!depthwise && (channels == 16) &&
                     (kernel_side == 1) && (stride == 1) && (padding == 0)) ||
                    (depthwise && (channels == 32) &&
                     (kernel_side == 7) && (stride == 1) && (padding == 3)) ||
                    (!depthwise && (channels == 32) &&
                     (kernel_side == 1) && (stride == 1) && (padding == 0)) ||
                    (!depthwise && ((channels == 16) || (channels == 64)) &&
                     (kernel_side == 3) && (stride == 1) && (padding == 1));
            end else if ((input_h == 112) && (input_w == 112) &&
                         (output_w == 56)) begin
                profile_ok = !depthwise && (channels == 16) &&
                    (kernel_side == 3) && (stride == 2) && (padding == 1);
            end else if ((input_h == 56) && (input_w == 56) &&
                         (output_w == 56)) begin
                profile_ok =
                    (!depthwise && (channels == 32) &&
                     (kernel_side == 1) && (stride == 1) && (padding == 0)) ||
                    (depthwise && (channels == 64) &&
                     (kernel_side == 7) && (stride == 1) && (padding == 3)) ||
                    (!depthwise && (channels == 64) &&
                     (kernel_side == 1) && (stride == 1) && (padding == 0)) ||
                    (!depthwise && ((channels == 32) || (channels == 128)) &&
                     (kernel_side == 3) && (stride == 1) && (padding == 1)) ||
                    (depthwise && (channels == 32) &&
                     (kernel_side == 3) && (stride == 1) && (padding == 1));
            end else if ((input_h == 56) && (input_w == 56) &&
                         (output_w == 28)) begin
                profile_ok = !depthwise && (channels == 32) &&
                    (kernel_side == 3) && (stride == 2) && (padding == 1);
            end else if ((input_h == 28) && (input_w == 28) &&
                         (output_w == 28)) begin
                profile_ok =
                    (!depthwise && (channels == 64) &&
                     (kernel_side == 1) && (stride == 1) && (padding == 0)) ||
                    (depthwise && (channels == 128) &&
                     (kernel_side == 7) && (stride == 1) && (padding == 3)) ||
                    (!depthwise && (channels == 128) &&
                     (kernel_side == 1) && (stride == 1) && (padding == 0)) ||
                    (!depthwise && ((channels == 64) || (channels == 256)) &&
                     (kernel_side == 3) && (stride == 1) && (padding == 1));
            end
            proven_geometry_profile = profile_ok;
        end
    endfunction

    // {floor(lane/3), lane mod 3} for lane=0..31.  This small LUT is used
    // only by the RGB C=3 stem and removes a generic divider from the request
    // path.
    function automatic [5:0] lane_divmod3(input integer lane);
        begin
            unique case (lane)
                0: lane_divmod3=6'h00;  1: lane_divmod3=6'h01;
                2: lane_divmod3=6'h02;  3: lane_divmod3=6'h04;
                4: lane_divmod3=6'h05;  5: lane_divmod3=6'h06;
                6: lane_divmod3=6'h08;  7: lane_divmod3=6'h09;
                8: lane_divmod3=6'h0a;  9: lane_divmod3=6'h0c;
                10: lane_divmod3=6'h0d; 11: lane_divmod3=6'h0e;
                12: lane_divmod3=6'h10; 13: lane_divmod3=6'h11;
                14: lane_divmod3=6'h12; 15: lane_divmod3=6'h14;
                16: lane_divmod3=6'h15; 17: lane_divmod3=6'h16;
                18: lane_divmod3=6'h18; 19: lane_divmod3=6'h19;
                20: lane_divmod3=6'h1a; 21: lane_divmod3=6'h1c;
                22: lane_divmod3=6'h1d; 23: lane_divmod3=6'h1e;
                24: lane_divmod3=6'h20; 25: lane_divmod3=6'h21;
                26: lane_divmod3=6'h22; 27: lane_divmod3=6'h24;
                28: lane_divmod3=6'h25; 29: lane_divmod3=6'h26;
                30: lane_divmod3=6'h28; 31: lane_divmod3=6'h29;
                default: lane_divmod3 = '0;
            endcase
        end
    endfunction

    // {floor((group*32)/3), (group*32) mod 3}; RGB K7 has five groups.
    function automatic [8:0] rgb_group_divmod3(input integer group_index);
        begin
            unique case (group_index)
                0: rgb_group_divmod3 = 9'd0;    // q=0,  r=0
                1: rgb_group_divmod3 = 9'd42;   // q=10, r=2
                2: rgb_group_divmod3 = 9'd85;   // q=21, r=1
                3: rgb_group_divmod3 = 9'd128;  // q=32, r=0
                4: rgb_group_divmod3 = 9'd170;  // q=42, r=2
                default: rgb_group_divmod3 = '0;
            endcase
        end
    endfunction

    function automatic [2:0] kernel_row_decode(
        input integer tap,
        input integer kernel_side
    );
        begin
            if (kernel_side == 1)
                kernel_row_decode = 3'd0;
            else if (kernel_side == 3) begin
                if (tap < 3)      kernel_row_decode = 3'd0;
                else if (tap < 6) kernel_row_decode = 3'd1;
                else              kernel_row_decode = 3'd2;
            end else begin
                if (tap < 7)       kernel_row_decode = 3'd0;
                else if (tap < 14) kernel_row_decode = 3'd1;
                else if (tap < 21) kernel_row_decode = 3'd2;
                else if (tap < 28) kernel_row_decode = 3'd3;
                else if (tap < 35) kernel_row_decode = 3'd4;
                else if (tap < 42) kernel_row_decode = 3'd5;
                else               kernel_row_decode = 3'd6;
            end
        end
    endfunction

    function automatic [2:0] kernel_col_decode(
        input integer tap,
        input integer kernel_side
    );
        integer row;
        begin
            row = kernel_row_decode(tap, kernel_side);
            if (kernel_side == 1)
                kernel_col_decode = 3'(tap);
            else if (kernel_side == 3)
                kernel_col_decode = 3'(tap - ((row << 1) + row));
            else
                kernel_col_decode = 3'(tap - ((row << 3) - row));
        end
    endfunction

    function automatic integer pixel_record_base(
        input integer column,
        input integer records_per_pixel
    );
        begin
            unique case (records_per_pixel)
                1: pixel_record_base = column;
                2: pixel_record_base = column << 1;
                3: pixel_record_base = (column << 1) + column;
                4: pixel_record_base = column << 2;
                5: pixel_record_base = (column << 2) + column;
                6: pixel_record_base = (column << 2) + (column << 1);
                7: pixel_record_base = (column << 3) - column;
                8: pixel_record_base = column << 3;
                9: pixel_record_base = (column << 3) + column;
                10: pixel_record_base = (column << 3) + (column << 1);
                11: pixel_record_base = (column << 3) +
                    (column << 1) + column;
                default: pixel_record_base = 0;
            endcase
        end
    endfunction

    // Flattened dense reduction order is tap-major then channel-major.  All
    // supported channel counts are powers of two at or above sixteen, so this
    // bounded shift/add decoder avoids a run-time multiplier in the metadata
    // scanner.  Native P24 record tiles begin every 24 channels.
    function automatic [11:0] group_mask_flat_scalar_base(
        input integer tap,
        input integer channel_tile,
        input integer channels
    );
        integer tap_base;
        integer tile_base;
        begin
            unique case (channels)
                16:  tap_base = tap << 4;
                32:  tap_base = tap << 5;
                64:  tap_base = tap << 6;
                128: tap_base = tap << 7;
                256: tap_base = tap << 8;
                default: tap_base = 0;
            endcase
            tile_base = (channel_tile << 4) + (channel_tile << 3);
            group_mask_flat_scalar_base = 12'(tap_base + tile_base);
        end
    endfunction

    function automatic [GROUP_COUNT_W-1:0] expected_groups(
        input integer channels,
        input integer kernel_side,
        input logic depthwise
    );
        integer reduction;
        begin
            unique case (kernel_side)
                1: reduction = channels;
                3: reduction = (channels << 3) + channels;
                7: reduction = (channels << 5) +
                    (channels << 4) + channels;
                default: reduction = 0;
            endcase
            if (depthwise) begin
                // K7 can use eight conflict-free records on the 16-bank
                // row-skew geometry. K3 remains capped at four taps.
                unique case (kernel_side)
                    1: expected_groups = GROUP_COUNT_W'(1);
                    3: expected_groups = GROUP_COUNT_W'(DW_K3_GROUPS);
                    7: expected_groups = GROUP_COUNT_W'(DW_K7_GROUPS);
                    default: expected_groups = '0;
                endcase
            end else begin
                expected_groups = GROUP_COUNT_W'((reduction + 31) >> 5);
            end
        end
    endfunction

    // DW25 reads seven rows per prefetched column into a protected small
    // window. Existing dense/Winograd and all write/lease protocols remain.
    wire dw25_mode=(DW_TAPS_PER_PE==25) && depthwise_q;
    logic dw25_busy,dw25_fault,dw25_req_ready,dw25_rsp_valid,dw25_rsp_last;
    logic [POS_W-1:0] dw25_rsp_position;
    logic [GROUP_ADDR_W-1:0] dw25_rsp_group;
    logic [24*25*3-1:0] dw25_rsp_data;
    logic [24*32-1:0] dw25_rsp_mask;
    wire [48:0] dw25_mask_fields;
    logic [15:0] dw25_rd_en;
    logic [16*BANK_ADDR_W-1:0] dw25_rd_addr;
    wire [16*72-1:0] dw25_rd_data;
    logic [3:0] dw25_read_count;
    generate if(DW_TAPS_PER_PE==25)begin:g_dw25_window
        (* keep = "true", equivalent_register_removal = "no", max_fanout = 72, shreg_extract = "no" *)
        logic [15:0] dw25_rd_gate_q = 16'hffff;
        wire dw25_gate_active_c = dw25_mode &&
            (cfg_pending_q || cfg_capacity_pending_q || cfg_commit_pending_q || configured_q || dw25_busy);
        always_ff @(posedge clk) begin
            dw25_rd_gate_q <= {16{dw25_gate_active_c}};
        end
        for(genvar b=0;b<16;b=b+1)
            assign dw25_rd_data[b*72+:72]=bank_rd_data[b] & {72{dw25_rd_gate_q[b]}};
        v8_conv_dw25_window #(.ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),.POS_W(POS_W),.GROUP_W(GROUP_ADDR_W),
            .ADDR_W(BANK_ADDR_W),.BANK_DEPTH(BANK_DEPTH)) u_window(
            .clk(clk),.rst_n(rst_n),.clear(USE_DEDICATED_DW25_CLEAR ? clear_dw25_dedicated : clear),
            .start_valid(req_valid && request_accept_dw25_base && dw25_mode && !dw25_busy),
            .start_ready(),.cfg_input_h(input_h_q),.cfg_input_w(input_w_q),
            .cfg_stored_row_base(stored_row_base_q),.cfg_stored_row_count(stored_row_count_q),
            .cfg_output_row_base(output_row_base_q),.cfg_output_h(output_h_q),
            .cfg_output_w(output_w_q),.cfg_position_count((POS_W+1)'(position_count_q)),
            .cfg_input_channels(9'(input_channels_q)),
            .cfg_output_channel_base(9'(output_channel_base_q)),
            .cfg_bank_addr_base(bank_addr_base_q),.cfg_pe_mask(pe_mask_q),
            .req_valid(req_valid && request_accept_dw25_base && dw25_mode),
            .req_ready(dw25_req_ready),.req_position(req_position),.req_group(req_group),
            .rsp_valid(dw25_rsp_valid),.rsp_ready(response_ingress_ready && dw25_mode),
            .rsp_position(dw25_rsp_position),.rsp_group(dw25_rsp_group),
            .rsp_data(dw25_rsp_data),.rsp_mask(dw25_rsp_mask),.rsp_mask_fields(dw25_mask_fields),.rsp_last(dw25_rsp_last),
            .busy(dw25_busy),.done(),.fault(dw25_fault),
            .bank_rd_en(dw25_rd_en),.bank_rd_addr(dw25_rd_addr),
            .bank_rd_data(dw25_rd_data),.physical_read_count(dw25_read_count));
    end else begin:g_no_dw25_window
        assign dw25_busy=0;assign dw25_fault=0;assign dw25_req_ready=0;
        assign dw25_rsp_valid=0;assign dw25_rsp_last=0;
        assign dw25_rsp_position='0;assign dw25_rsp_group='0;
        assign dw25_rsp_data='0;assign dw25_rsp_mask='0;assign dw25_mask_fields='0;
        assign dw25_rd_en='0;assign dw25_rd_addr='0;assign dw25_read_count=0;
        assign dw25_rd_data='0;
    end endgenerate

    assign cfg_kernel_side = kernel_side_from_code(cfg_kernel_size);
    assign cfg_records_per_pixel = records_for_channels24(
        cfg_input_channels);
    assign latched_row_blocks = row_blocks_for_profile(
        input_w_q, input_channels_q);
    assign cfg_kernel_taps = (cfg_kernel_side == 7) ? 6'd49 :
                             (cfg_kernel_side == 3) ? 6'd9 : 6'd1;
    assign cfg_reduction_count = cfg_depthwise ?
        14'(cfg_kernel_taps) :
        ((cfg_kernel_side == 7) ?
            14'((cfg_input_channels << 5) +
                (cfg_input_channels << 4) + cfg_input_channels) :
         (cfg_kernel_side == 3) ?
            14'((cfg_input_channels << 3) + cfg_input_channels) :
            14'(cfg_input_channels));

    // Attempt15 keeps the external configuration boundary off every run-time
    // path and splits validation into two registered stages.  C1 evaluates
    // profile-independent bounds, captures the derived counts, and registers
    // the seven physical row offsets from the already-captured C0 payload.
    // C2 compares only registered values before committing configured/fault.
    assign latched_expected_positions = POSITION_COUNT_W'(
        output_h_q * output_w_q);
    assign latched_expected_records = RECORD_COUNT_W'(
        stored_row_count_q * records_per_row_q);
    assign latched_expected_groups = winograd_f23_q ?
        (winograd_2d_q ? GROUP_COUNT_W'(input_channels_q >> 1) :
        GROUP_COUNT_W'((input_channels_q >> 3) + (input_channels_q >> 2))) :
        expected_groups(input_channels_q, kernel_side_q, depthwise_q);
    assign latched_active_pes = mask_popcount(pe_mask_q);

    always_comb begin
        latched_cfg_basic_profile_ok = (BANK_COUNT == 16) && (LANES == 32) &&
                 (kernel_side_q != 0) &&
                 supported_channel_count(input_channels_q) &&
                 proven_geometry_profile(
                     input_h_q, input_w_q, output_w_q,
                     input_channels_q, kernel_side_q,
                     stride_q, padding_q, depthwise_q) &&
                 ((stride_q == 1) || (stride_q == 2));
        latched_cfg_basic_bounds_ok =
                 (input_h_q != 0) && (input_h_q <= MAX_INPUT_H) &&
                 (input_w_q != 0) && (input_w_q <= MAX_INPUT_W) &&
                 (stored_row_count_q != 0) &&
                 (stored_row_base_q + stored_row_count_q <= input_h_q) &&
                 (output_h_q != 0) && (output_w_q != 0);
        latched_cfg_basic_mask_ok =
                 (records_per_pixel_q != 0) &&
                 (bank_addr_base_q < BANK_DEPTH) &&
                 contiguous_low_mask(pe_mask_q);
        // The new bank-coloured mode admits only the production K7 DW
        // profiles. Legacy DW2/4/8 retain their existing K3 contract.
        if ((DW_TAPS_PER_PE >= 16) && depthwise_q)
            latched_cfg_basic_mask_ok = latched_cfg_basic_mask_ok &&
                                        (kernel_side_q == 7);
        latched_cfg_basic_wino_ok = !winograd_f23_q || (
                !depthwise_q && (kernel_side_q == 3) && (stride_q == 1) &&
                ((input_channels_q >= 32) ||
                 ((ENABLE_F23_EXACT_EXTENSION != 0) &&
                  (input_channels_q == 16))) && !output_w_q[0] &&
                (group_count_q <= 128) && (group_count_q <= MAX_GROUPS) &&
                (!winograd_2d_q || (!output_h_q[0] && (input_channels_q>=16) &&
                 (position_count_q < (1<<(POS_W-1))))));
        latched_cfg_basic_ok = latched_cfg_basic_profile_ok &&
                 latched_cfg_basic_bounds_ok &&
                 latched_cfg_basic_mask_ok &&
                 latched_cfg_basic_wino_ok &&
                 (!dual_position_q || (!depthwise_q && !winograd_f23_q &&
                  !mode_rgb_q && !output_w_q[0] && !position_count_q[0])) &&
                 (latched_row_blocks != 0);
    end

    always_comb begin
        registered_cfg_ok = cfg_validation_basic_ok_q &&
                 cfg_validation_capacity_ok_q &&
                 (position_count_q ==
                  cfg_validation_expected_positions_q) &&
                 (record_count_q == cfg_validation_expected_records_q) &&
                 (group_count_q == cfg_validation_expected_groups_q) &&
                 ((cfg_validation_active_pes_q == 8) ||
                  (cfg_validation_active_pes_q == 16) ||
                  (cfg_validation_active_pes_q == 24));
        if (depthwise_q)
            registered_cfg_ok = registered_cfg_ok &&
                (output_channel_base_q + cfg_validation_active_pes_q <=
                 input_channels_q) &&
                (channel_lane24(output_channel_base_q) == 0);
    end

    generate for (genvar row_base_lane=0; row_base_lane<7; row_base_lane++) begin : g_decode_base
        assign decode_row_base_sum[row_base_lane] =
            {1'b0,bank_addr_base_q} + {1'b0,tap_decode_row_base_q[row_base_lane]};
        assign decode_row_base_normalized[row_base_lane] =
            (decode_row_base_sum[row_base_lane] >= (BANK_ADDR_W+1)'(BANK_DEPTH)) ?
            BANK_ADDR_W'(decode_row_base_sum[row_base_lane] - (BANK_ADDR_W+1)'(BANK_DEPTH)) :
            BANK_ADDR_W'(decode_row_base_sum[row_base_lane]);
    end endgenerate

    assign compute_pipeline_empty = (response_queue_count_q == 0) &&
                                    !context_valid_q &&
                                    !row_coordinate_valid_q && !row_valid_q &&
                                    !tap_decode_valid_q &&
                                    !record_decode_valid_q &&
                                    !record_plan_valid_q && !geometry_valid_q &&
                                    !plan_valid_q &&
                                    !read_pending_q &&
                                    !bank_pending_q && !slot_pending_q &&
                                    !rsp_valid_q && !factor_valid_q && !vertical_valid_q && !dw25_busy;
    assign write_pipeline_empty = !write_cmd_valid_q &&
                                  !write_calc_valid_q &&
                                  !write_commit_valid_q;
    assign pipeline_empty = compute_pipeline_empty && write_pipeline_empty;
    assign legacy_group_mask_start =
        (ENABLE_EXACT_EVENT_SUPPORT == 0) &&
        (ENABLE_G2_G4_COVERSIONED_SUPPORT == 0) &&
        group_mask_start && !winograd_f23_q;
    assign mask_service_busy =
        (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) ?
        cv_group_mask_busy :
        ((ENABLE_EXACT_EVENT_SUPPORT != 0) ? exact_group_mask_busy :
        (group_mask_run_active_q || group_mask_position_active_q ||
         group_mask_read_round_valid_q || (group_mask_fifo_count_q != 0)));
    assign generation_write_idle = write_pipeline_empty;
    assign support_ordinary_w2_commit =
        rst_n && !clear &&
        (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
        cv_payload_commit_valid && !write_commit_is_generation_q;
    assign support_g4_w2_commit =
        rst_n && !clear &&
        (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
        cv_payload_commit_valid && write_commit_is_generation_q;
    assign phase_raw_active = (ENABLE_PHASE_MORPH_STEM != 0) &&
                              phase_raw_lease_active;
    // A held raw command closes normal write ingress.  The existing W0/W1/W2
    // stages drain first, then the raw command receives the single physical
    // write port.  The arbitration depends only on real pipeline occupancy,
    // never on a particular Stem implementation's output cadence.
    assign phase_raw_wr_ready = rst_n && !clear && phase_raw_active &&
        !phase_raw_wr_cmd_valid_q &&
        write_pipeline_empty && !cfg_valid &&
        ((ENABLE_EXACT_EVENT_SUPPORT != 0) ||
         (!group_mask_start && !mask_service_busy)) &&
        (phase_raw_wr_bank < BANK_COUNT) &&
        (phase_raw_wr_addr < BANK_DEPTH);
    assign phase_raw_wr_fire = phase_raw_wr_valid && phase_raw_wr_ready;
    // Payload-only form of phase_raw_wr_fire.  Removing solely the global
    // reset/clear terms is safe because phase_raw_wr_cmd_valid_q remains the
    // publication token and bank_wr_en remains explicitly reset/clear gated.
    assign phase_raw_wr_payload_capture = phase_raw_wr_valid &&
        phase_raw_active && !phase_raw_wr_cmd_valid_q &&
        write_pipeline_empty && !cfg_valid &&
        ((ENABLE_EXACT_EVENT_SUPPORT != 0) ||
         (!group_mask_start && !mask_service_busy)) &&
        (phase_raw_wr_bank < BANK_COUNT) &&
        (phase_raw_wr_addr < BANK_DEPTH);
    assign phase_raw_wr_commit = phase_raw_wr_cmd_valid_q;
    assign phase_raw_wr_idle = !phase_raw_wr_cmd_valid_q &&
                               !phase_raw_wr_valid;

    assign phase_raw_reserved_slots = phase_raw_fifo_count_q +
        (phase_raw_rsp_head_valid_q ? 1'b1 : 1'b0) +
        (phase_raw_rd_pipe0_valid_q ? 1'b1 : 1'b0) +
        (phase_raw_rd_pipe1_valid_q ? 1'b1 : 1'b0) +
        (phase_raw_rd_pipe2_valid_q ? 1'b1 : 1'b0) +
        (phase_raw_rd_pipe3_valid_q ? 1'b1 : 1'b0);
    assign phase_raw_rd_req_ready = rst_n && !clear && phase_raw_active &&
        !plan_valid_q && !geometry_valid_q &&
        (phase_raw_rd_req_bank < BANK_COUNT) &&
        (phase_raw_rd_req_addr < BANK_DEPTH) &&
        (phase_raw_reserved_slots < PHASE_RAW_FIFO_DEPTH);
    assign phase_raw_rd_req_fire = phase_raw_rd_req_valid &&
                                   phase_raw_rd_req_ready;
    assign phase_raw_fifo_push = phase_raw_rd_pipe3_valid_q;
    assign phase_raw_rd_rsp_valid = phase_raw_rsp_head_valid_q;
    assign phase_raw_rd_rsp_tag = phase_raw_rsp_head_q[85:72];
    assign phase_raw_rd_rsp_data = phase_raw_rsp_head_q[71:0];
    assign phase_raw_fifo_pop = phase_raw_rd_rsp_valid &&
                                phase_raw_rd_rsp_ready;
    assign phase_raw_head_slot_ready = !phase_raw_rsp_head_valid_q ||
                                       phase_raw_rd_rsp_ready;
    assign phase_raw_fifo_backing_pop = phase_raw_head_slot_ready &&
                                        (phase_raw_fifo_count_q != 0);
    assign phase_raw_fifo_bypass = phase_raw_head_slot_ready &&
                                   (phase_raw_fifo_count_q == 0) &&
                                   phase_raw_fifo_push;
    assign phase_raw_fifo_backing_push = phase_raw_fifo_push &&
                                         !phase_raw_fifo_bypass;
    assign phase_raw_rd_idle = !phase_raw_rd_req_valid &&
        !phase_raw_rd_pipe0_valid_q && !phase_raw_rd_pipe1_valid_q &&
        !phase_raw_rd_pipe2_valid_q && !phase_raw_rd_pipe3_valid_q &&
        !phase_raw_rsp_head_valid_q &&
        (phase_raw_fifo_count_q == 0);

    assign cfg_ready = rst_n && !clear && !configured_q && !cfg_pending_q &&
                       !cfg_capacity_pending_q && !cfg_commit_pending_q &&
                       pipeline_empty && !phase_raw_wr_cmd_valid_q &&
                       !phase_raw_rd_pipe0_valid_q &&
                       !phase_raw_rd_pipe1_valid_q &&
                       !phase_raw_rd_pipe2_valid_q &&
                       !phase_raw_rd_pipe3_valid_q &&
                       !phase_raw_rsp_head_valid_q &&
                       (phase_raw_fifo_count_q == 0) &&
                       !mask_service_busy && !fault_q;
    assign response_stage_ready = (!rsp_valid_q || response_ingress_ready) &&
                                  !(rsp_valid_q && rsp_winograd_component_q[4]);
    assign factor_ready = !factor_valid_q || response_stage_ready;
    assign vertical_ready = !vertical_valid_q || factor_ready;
    assign slot_response_ready = winograd_f23_q ? vertical_ready : response_stage_ready;
    assign slot_stage_ready = !slot_pending_q || slot_response_ready;
    assign bank_stage_ready = !bank_pending_q || slot_stage_ready;
    assign read_stage_ready = !read_pending_q || bank_stage_ready;
    assign plan_stage_ready = !plan_valid_q || read_stage_ready;
    assign geometry_stage_ready = !geometry_valid_q || plan_stage_ready;
    assign record_plan_stage_ready = !record_plan_valid_q ||
                                     geometry_stage_ready;
    assign record_decode_stage_ready = !record_decode_valid_q ||
                                       record_plan_stage_ready;
    assign tap_decode_stage_ready = !tap_decode_valid_q ||
                                    record_decode_stage_ready;
    assign row_stage_ready = !row_valid_q || tap_decode_stage_ready;
    assign row_coordinate_stage_ready = !row_coordinate_valid_q ||
                                        row_stage_ready;
    assign context_stage_ready = !context_valid_q ||
                                 row_coordinate_stage_ready;
    // In the Conv controller, loads are possible only in the registered
    // PRELOAD / PROMOTE phases. Block reads for that entire phase so the
    // upstream stream VALID and its reset cone never drive the read counters.
    wire load_blocks_read = EXCLUSIVE_LOAD_PHASE ? load_phase_active : load_valid;
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && !clear && EXCLUSIVE_LOAD_PHASE) begin
        if (load_valid && !load_phase_active) $fatal(1,"LOAD_OUTSIDE_LOAD_PHASE");
        if (req_valid && load_phase_active) $fatal(1,"READ_DURING_LOAD_PHASE");
    end
`endif
    wire request_accept_common_no_clear_c =
                       configured_q && !fault_q &&
                       !all_requests_accepted_q &&
                       (write_pipeline_empty ||
                        ((ENABLE_VERSIONED_GENERATION_WRITE != 0) &&
                         (!write_cmd_valid_q ||
                          write_cmd_is_generation_q) &&
                         (!write_calc_valid_q ||
                          write_calc_is_generation_q) &&
                         (!write_commit_valid_q ||
                          write_commit_is_generation_q))) &&
                       !load_blocks_read && !batch_write_valid &&
                       (req_position == expected_position_q) &&
                       (req_group >= expected_group_q) &&
                       (req_group < group_count_q);
    // DW25 never inserts a token into the legacy context pipeline; keeping
    // context_stage_ready out of request_accept_dw25_base isolates DW25 start
    // and req handshakes from the 11-stage legacy window backpressure chain.
    wire clear_ready_c = USE_DEDICATED_DW25_CLEAR ? clear_ready_dedicated : clear;
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && USE_DEDICATED_DW25_CLEAR) begin
        if ((clear_dw25_dedicated !== clear) || (clear_ready_dedicated !== clear))
            $fatal(1, "PROVIDER_DEDICATED_CLEAR_DRIFT");
    end
`endif
    assign request_accept_dw25_base = rst_n && !clear_ready_c && request_accept_common_no_clear_c;
    wire request_accept_no_clear_c =
                       request_accept_common_no_clear_c &&
                       (replay_pairs ? (!tile_pending || factor_ready) : (dw25_mode || context_stage_ready));
    assign request_accept_base = rst_n && !clear_ready_c && request_accept_no_clear_c;
`ifdef V5_SIM_ASSERTS
    // A configured DW25 generation starts only after all legacy tokens have
    // drained. Depthwise configs cannot enable F23 prefill. Check that the
    // removed dependency is identically true in every active DW25 cycle.
    always_ff @(posedge clk) if(rst_n&&!clear&&configured_q&&!fault_q&&dw25_mode)
        if(context_valid_q || !context_stage_ready || winograd_2d_q)
            $fatal(1,"DW25_LEGACY_READY_INVARIANT");
`endif
    assign req_ready = request_accept_base && (dw25_mode ? dw25_req_ready : (!winograd_2d_q || prefill_done_q || replay_pairs));
    assign prefill_fire = request_accept_base && req_valid && winograd_2d_q && !prefill_done_q && !replay_pairs;
    assign req_fire = req_valid && req_ready;
    // A raw command is issued at the physical bank boundary one cycle after
    // its handshake.  Hold a coincident normal plan for that beat so the
    // registered raw owner cannot collide with the shared BRAM read port.
    assign plan_fire = plan_valid_q && read_stage_ready &&
                       !phase_raw_rd_issue_valid_q;
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk)
        if (rst_n && !clear && phase_raw_rd_req_fire && (plan_valid_q || geometry_valid_q))
            $fatal(1, "PHASE_RAW_RD_OVERLAPS_ACTIVE_PLAN");
`endif
    assign rsp_fire = rsp_valid && rsp_ready;
    assign load_ready = rst_n && !clear_ready_c && configured_q && !fault_q &&
                        compute_pipeline_empty && !req_valid &&
                        !phase_raw_wr_valid &&
                        !group_mask_start && !mask_service_busy;
    assign load_fire = load_valid && load_ready;
    wire local_active_ok = rst_n && !clear_ready_c;
    assign batch_write_ready = local_active_ok && configured_q &&
                               !fault_q && compute_pipeline_empty &&
                               !req_valid && !load_valid &&
                               !phase_raw_wr_valid &&
                               !group_mask_start && !mask_service_busy;
    assign batch_write_fire = batch_write_valid && batch_write_ready;
    // The active-generation read pipeline and next-generation write pipeline
    // use independent RAM ports.  W0/W1/W2 are fully pipelined, so one result
    // record may be accepted every cycle without stopping request issue.
    wire generation_write_ready_run_mode_c =
        (ENABLE_VERSIONED_GENERATION_WRITE != 0) &&
        local_active_ok && !fault_q &&
        !phase_raw_wr_valid && !phase_raw_wr_cmd_valid_q &&
        (generation_write_row_count != 0) &&
        ((ENABLE_GENERATION_GEOMETRY_PREDECODE != 0) ?
         generation_write_geometry_supported :
         ((generation_write_width != 0) &&
          (records_for_channels24(generation_write_channels) != 0) &&
          (row_blocks_for_profile(generation_write_width,
                                 generation_write_channels) != 0))) &&
        (generation_write_bank_addr_base < BANK_DEPTH);
    assign generation_write_ready_run_mode = generation_write_ready_run_mode_c;
    assign generation_write_ready =
        generation_write_ready_run_mode_c &&
        !cfg_valid && !load_valid && !batch_write_valid;
`ifndef SYNTHESIS
    // This checks all active-clock cycles, not only accepted transactions.
    always @(posedge clk) if (rst_n && !clear &&
        (ENABLE_GENERATION_GEOMETRY_PREDECODE != 0)) begin
        if (generation_write_geometry_supported !==
            ((generation_write_width != 0) &&
             (records_for_channels24(generation_write_channels) != 0) &&
             (row_blocks_for_profile(generation_write_width,
                                    generation_write_channels) != 0)))
            $fatal(1,"GENERATION_GEOMETRY_METADATA_MISMATCH");
    end
`endif
    always_ff @(posedge clk) begin
        gen_records_per_pixel_pre_q <=
            records_for_channels24(generation_write_channels);
        gen_row_blocks_pre_q <=
            row_blocks_for_profile(generation_write_width,
                                   generation_write_channels);
    end
    assign generation_write_fire = generation_write_valid &&
                                   generation_write_ready;
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && !clear &&
        (ENABLE_GENERATION_GEOMETRY_PREDECODE != 0) &&
        generation_write_fire) begin
        if ((gen_records_per_pixel_pre_q !==
             records_for_channels24(generation_write_channels)) ||
            (gen_row_blocks_pre_q !==
             row_blocks_for_profile(generation_write_width,
                                    generation_write_channels)))
            $fatal(1, "GENERATION_GEOMETRY_PRE_REG_MISMATCH");
    end
`endif
    assign generation_write_commit = write_commit_valid_q &&
                                     write_commit_is_generation_q;
    assign cv_payload_commit_valid =
        (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
        write_commit_valid_q && !write_commit_is_batch_q;

    assign response_ingress_valid = dw25_mode ? dw25_rsp_valid : rsp_valid_q;
    // Keep clear/reset out of the 11-stage pipeline ready chain; every stage
    // valid token resets synchronously on !rst_n || clear, and queue admission
    // itself remains gated by rst_n && !clear.
    // Keep fault/freeze and external ready off BRAM ENARDEN. A second
    // registered slot absorbs one late stall without losing one-beat II.
    assign response_ingress_ready = (response_queue_count_q != 2);
    assign response_queue_push = rst_n && !clear &&
                                 response_ingress_valid && response_ingress_ready;
    assign rsp_valid = rst_n && !clear && (response_queue_count_q != 0);
    assign response_queue_pop = rsp_valid && rsp_ready;
    // Field assignments retain each public port's width for every supported
    // PE/tap configuration, including the fixed-width native DW25 engine.
    assign response_ingress_payload.last = dw25_mode ? dw25_rsp_last : rsp_last_q;
    assign response_ingress_payload.depthwise = dw25_mode ? 1'b1 : rsp_depthwise_q;
    assign response_ingress_payload.position = dw25_mode ? dw25_rsp_position : rsp_position_q;
    assign response_ingress_payload.group_index = dw25_mode ? dw25_rsp_group : rsp_group_q;
    assign response_ingress_payload.spike = dw25_mode ? '0 : rsp_spike_q;
    assign response_ingress_payload.winograd_spike =
        ((ENABLE_WINOGRAD_F23 != 0) || (ENABLE_DUAL_POSITION != 0)) ?
        rsp_winograd_spike_q : '0;
    assign response_ingress_payload.component =
        (ENABLE_WINOGRAD_F23 != 0) ? rsp_winograd_component_q : '0;
    assign response_ingress_payload.lane_valid = dw25_mode ? '0 : rsp_lane_valid_q;
    assign response_ingress_payload.dw_spike =
        (DW_TAPS_PER_PE == 25) ? dw25_rsp_data : rsp_dw_spike_q;
    assign response_ingress_payload.pe_lane_valid =
        (DW_TAPS_PER_PE == 25) ? RESPONSE_MASK_W'(dw25_mask_fields) :
                                 RESPONSE_MASK_W'(rsp_dw_valid_q);
    wire [RESPONSE_MASK_W-1:0] mask_head;
    generate if (DW_TAPS_PER_PE == 25) begin:g_dw25_mask
        for(genvar p=0;p<24;p++) begin:g_pe
            assign activation_rsp_pe_lane_valid[32*p+:32] =
                {7'b0,mask_head[24:0] & {25{mask_head[25+p]}}};
`ifdef V5_SIM_ASSERTS
            always_ff @(posedge clk) if (rst_n && !clear && dw25_rsp_valid && dw25_mode)
                assert(dw25_rsp_mask[32*p+:32] ===
                    {7'b0,dw25_mask_fields[24:0] & {25{dw25_mask_fields[25+p]}}})
                    else $fatal(1,"DW25_MASK_FACTORIZATION");
`endif
        end
    end else begin:g_full_mask
        assign activation_rsp_pe_lane_valid=mask_head;
    end endgenerate
    assign {response_head_last, rsp_depthwise, rsp_position, rsp_group,
        activation_rsp_spike, activation_rsp_winograd_spike,
        activation_rsp_winograd_component, activation_rsp_lane_valid,
        activation_rsp_dw_spike, mask_head} =
            response_queue_data[response_queue_read_q];
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            response_queue_count_q <= '0;
            response_queue_read_q <= 1'b0;
            response_queue_write_q <= 1'b0;
        end else begin
            case ({response_queue_push, response_queue_pop})
                2'b10: response_queue_count_q <= response_queue_count_q + 1'b1;
                2'b01: response_queue_count_q <= response_queue_count_q - 1'b1;
                default: response_queue_count_q <= response_queue_count_q;
            endcase
            if (response_queue_push)
                response_queue_write_q <= !response_queue_write_q;
            if (response_queue_pop)
                response_queue_read_q <= !response_queue_read_q;
        end
        if (response_queue_push)
            response_queue_data[response_queue_write_q] <= response_ingress_payload;
    end
`ifdef V5_SIM_ASSERTS
    always @(posedge clk) if (rst_n && !clear && (response_queue_count_q > 2))
        $fatal(1, "CONV_RESPONSE_QUEUE_OVERFLOW");
    wire [RESPONSE_QUEUE_W-1:0] sim_visible_packet=response_queue_data[response_queue_read_q];
    assert property (@(posedge clk) disable iff (!rst_n || clear)
        rsp_valid && !rsp_ready |=> rsp_valid && $stable(sim_visible_packet))
        else $fatal(1,"CONV_RESPONSE_UNSTABLE");
`endif
    assign request_position_step = winograd_f23_q ?
        (winograd_2d_q ? POSITION_COUNT_W'(4) : POSITION_COUNT_W'(2)) :
        (dual_position_q ? POSITION_COUNT_W'(2) : POSITION_COUNT_W'(1));
    assign slot_winograd_component = slot_winograd_component_q;
    assign busy = (response_queue_count_q != 0) || configured_q || cfg_pending_q ||
                  cfg_capacity_pending_q || cfg_commit_pending_q ||
                  context_valid_q ||
                  row_coordinate_valid_q || row_valid_q ||
                  tap_decode_valid_q || record_decode_valid_q ||
                  record_plan_valid_q || geometry_valid_q || plan_valid_q ||
                  read_pending_q || bank_pending_q || slot_pending_q ||
                  rsp_valid_q || factor_valid_q || vertical_valid_q || !write_pipeline_empty ||
                  mask_service_busy;
    assign fault = fault_q || dw25_fault ||
        ((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
         (ENABLE_G2_G4_COVERSIONED_SUPPORT == 0) &&
         exact_group_mask_fault);
    assign ddr_requests = 64'd0;

    always_comb begin : shared_row_coordinate
        integer row_index;
        integer first_input_row;
        integer row_value;

        first_input_row = ((stride_q == 2) ?
                           (context_output_row_q << 1) :
                           context_output_row_q) - padding_q;
        coordinate_local_row = 18'(
            first_input_row - stored_row_base_q);
        for (row_index = 0; row_index < 7;
             row_index = row_index + 1) begin
            row_value = first_input_row + row_index;
            coordinate_input_row[row_index] = 18'(row_value);
            coordinate_row_in_image[row_index] =
                (row_value >= 0) && (row_value < input_h_q);
            coordinate_row_resident[row_index] =
                (row_value >= stored_row_base_q) &&
                (row_value < stored_row_base_q + stored_row_count_q);
            coordinate_row_skew[row_index] =
                4'((row_value << 3) - row_value);
        end
    end

    // One shared local-row multiply feeds seven independent row-address
    // adders.  row_offset_q is prepared once at configuration time, so the
    // old DSP + six serial running_local_base additions cannot reappear.
    assign row_base_product =
        row_coordinate_local_row_q * $signed({1'b0, row_blocks_q});

    always_comb begin : shared_row_address
        integer row_index;
        for (row_index = 0; row_index < 7;
             row_index = row_index + 1) begin
            window_input_row[row_index] =
                row_coordinate_input_row_q[row_index];
            window_row_in_image[row_index] =
                row_coordinate_in_image_q[row_index];
            window_row_resident[row_index] =
                row_coordinate_resident_q[row_index];
            window_row_base[row_index] = BANK_ADDR_W'(
                row_base_product + row_offset_q[row_index]);
            window_row_skew[row_index] =
                row_coordinate_skew_q[row_index];
        end
    end

    // Attempt12 tap-decode stage.  It terminates all group-dependent tap,
    // kernel-row/kernel-column and channel-tile selection at a register wall.
    // The column base is computed in parallel and does not depend on group.
    always_comb begin : request_tap_decode
        integer flat_start;
        integer flat_end;
        integer tap;
        integer start_tap;
        integer start_tile;
        integer start_lane;
        integer channel_block;
        integer channel_tile;
        integer kh;
        integer kw;
        integer slot_index;
        integer output_col_stride;
        integer vertical_component;
        integer read_column;
        logic [8:0] group_dm3;
        logic tap_valid;
        logic [2:0] native_channel_block;
        logic [4:0] native_first_tile,native_second_tile;

        for (slot_index = 0; slot_index < MAX_REQUEST_RECORDS;
             slot_index = slot_index + 1) begin
            request_tap_slot_valid[slot_index] = 1'b0;
            request_tap_slot_kh[slot_index] = '0;
            request_tap_slot_kw[slot_index] = '0;
            request_tap_slot_channel_tile[slot_index] = '0;
        end
        output_col_stride = (stride_q == 2) ?
                            (row_output_col_q << 1) :
                            row_output_col_q;
        request_tap_input_col_base = 18'(
            output_col_stride - padding_q);
        request_tap_column_record_base = 21'(
            pixel_record_base(output_col_stride - padding_q,
                              records_per_pixel_q));
        flat_start = row_group_q << 5;
        flat_end = flat_start + 31;
        start_tap = 0;
        start_tile = 0;
        start_lane = 0;
        channel_block = 0;
        group_dm3 = row_group_dm3_q;
        vertical_component=0;read_column=0;

        if (configured_q && row_valid_q && !depthwise_q && mode_rgb_q) begin
            // RGB: each tap is one P24 record; a misaligned 32-lane group can
            // span twelve taps, so slots are consecutive taps.
            start_tap = group_dm3[8:2];
            for (slot_index = 0; slot_index < MAX_REQUEST_RECORDS;
                 slot_index = slot_index + 1) begin
                tap = start_tap + slot_index;
                kh = kernel_row_decode(tap, kernel_side_q);
                kw = kernel_col_decode(tap, kernel_side_q);
                tap_valid = (tap < kernel_taps_q) &&
                    (((tap << 1) + tap) <= flat_end) &&
                    row_in_image_q[kh];
                request_tap_slot_kh[slot_index] = 3'(kh);
                request_tap_slot_kw[slot_index] = 3'(kw);
                if (tap_valid) begin
                    request_tap_slot_valid[slot_index] = 1'b1;
                end
            end
        end else if (configured_q && row_valid_q && !depthwise_q &&
                     mode_c16_q) begin
            // C16 F23 packs components (0,1) or (2,3) in the two halves.
            // Four operand ordinals retain independent padding; repeated
            // columns coalesce to the same physical bank/address below.
            start_tap = row_group_q << 1;
            for (slot_index = 0;
                 slot_index < (((ENABLE_F23_EXACT_EXTENSION != 0) ||
                                (ENABLE_DUAL_POSITION != 0)) ? 4 : 2);
                 slot_index = slot_index + 1) begin
                tap = start_tap + (slot_index & 1);
                if (winograd_f23_q && (ENABLE_F23_EXACT_EXTENSION != 0)) begin
                    kh = row_group_q >> 1;
                    case (tap & 3)
                        0: kw = (slot_index < 2) ? 0 : 2;
                        1: kw = (slot_index < 2) ? 1 : 2;
                        2: kw = (slot_index < 2) ? 2 : 1;
                        default: kw = (slot_index < 2) ? 1 : 3;
                    endcase
                    tap_valid = (tap < 12) && row_in_image_q[kh];
                    if(winograd_2d_q) begin
                        vertical_component=integer'(row_group_q>>1);
                        read_column=row_group_q[0] ? (slot_index&1) : (2+(slot_index&1));
                        if(row_group_q[0]) vertical_component=(vertical_component+1)&3;
                        if(row_position_q[POS_W-1]) begin read_column=slot_index&1;vertical_component=0;end
                        case(vertical_component)
                            0:kh=(slot_index<2)?0:2;
                            1:kh=(slot_index<2)?1:2;
                            2:kh=(slot_index<2)?2:1;
                            3:kh=(slot_index<2)?1:3;
                        endcase
                        kw=read_column;
                        tap_valid=(row_group_q<8) && row_in_image_q[kh] &&
                            !((row_group_q==7) && row_is_last_quad_q);
                    end
                end else begin
                    kh = kernel_row_decode(tap, kernel_side_q);
                    kw = kernel_col_decode(tap, kernel_side_q) +
                         ((dual_position_q && (slot_index >= 2)) ? stride_q : 0);
                    tap_valid = ((slot_index < 2) || dual_position_q) &&
                        (tap < kernel_taps_q) &&
                        row_in_image_q[kh];
                end
                request_tap_slot_kh[slot_index] = 3'(kh);
                request_tap_slot_kw[slot_index] = 3'(kw);
                if (tap_valid) begin
                    request_tap_slot_valid[slot_index] = 1'b1;
                end
            end
        end else if (configured_q && row_valid_q && !depthwise_q) begin
            // C32/64/128/256: all 32 lanes share one tap and span exactly two
            // adjacent native P24 records.
            unique case (pow2_group_shift_q)
                2'd0: begin
                    tap = row_group_q;
                    channel_block = 0;
                end
                2'd1: begin
                    tap = row_group_q >> 1;
                    channel_block = row_group_q & 1;
                end
                2'd2: begin
                    tap = row_group_q >> 2;
                    channel_block = row_group_q & 3;
                end
                default: begin
                    tap = row_group_q >> 3;
                    channel_block = row_group_q & 7;
                end
            endcase
            // floor((block*32)/24) and (block*32)%24 for block=0..7.
            // The LUT removes eleven cascaded channel_tile24 comparisons from
            // every dense lane while preserving the native P24 mapping.
            unique case (channel_block)
                0: begin start_tile = 0; start_lane = 0;  end
                1: begin start_tile = 1; start_lane = 8;  end
                2: begin start_tile = 2; start_lane = 16; end
                3: begin start_tile = 4; start_lane = 0;  end
                4: begin start_tile = 5; start_lane = 8;  end
                5: begin start_tile = 6; start_lane = 16; end
                6: begin start_tile = 8; start_lane = 0;  end
                default: begin start_tile = 9; start_lane = 8; end
            endcase
            start_tap = tap;
            kh = winograd_f23_q ? (tap >> 2) :
                kernel_row_decode(tap, kernel_side_q);
            kw = kernel_col_decode(tap, kernel_side_q);
            tap_valid = (winograd_f23_q ? (tap < 12) :
                         (tap < kernel_taps_q)) && row_in_image_q[kh];
            // Record ordinals 0/1 are operand A, 2/3 operand B. Each
            // component shares a channel group and selects two spatial columns.
            // Components 1 and 2 read the same columns in opposite order.
            for (slot_index = 0;
                 slot_index < (((ENABLE_WINOGRAD_F23 != 0) ||
                                (ENABLE_DUAL_POSITION != 0)) ? 4 : 2);
                 slot_index = slot_index + 1) begin
                channel_tile = start_tile + (slot_index & 1);
                if (winograd_f23_q) begin
                    unique case (tap & 3)
                        0: kw = (slot_index < 2) ? 0 : 2;
                        1: kw = (slot_index < 2) ? 1 : 2;
                        2: kw = (slot_index < 2) ? 2 : 1;
                        default: kw = (slot_index < 2) ? 1 : 3;
                    endcase
                end else begin
                    kw = kernel_col_decode(tap, kernel_side_q) +
                         ((dual_position_q && (slot_index >= 2)) ? stride_q : 0);
                end
                if (winograd_2d_q) begin
                    vertical_component=(tap>>2);
                    case (tap & 3)
                        0:read_column=2;
                        1:read_column=1;
                        2:read_column=3;
                        3:begin read_column=0;vertical_component=(vertical_component+1)&3;end
                    endcase
                    if (row_position_q[POS_W-1]) begin read_column=0;vertical_component=0;end
                    case (vertical_component)
                        0:kh=(slot_index<2)?0:2;
                        1:kh=(slot_index<2)?1:2;
                        2:kh=(slot_index<2)?2:1;
                        3:kh=(slot_index<2)?1:3;
                    endcase
                    kw=read_column;
                    tap_valid=(tap<16) && row_in_image_q[kh] &&
                        !((tap==15) && row_is_last_quad_q);
                end
                request_tap_slot_kh[slot_index] = 3'(kh);
                request_tap_slot_kw[slot_index] = 3'(kw);
                if (tap_valid &&
                    ((slot_index < 2) || winograd_f23_q || dual_position_q)) begin
                    request_tap_slot_valid[slot_index] = 1'b1;
                end
            end
        end else if ((DW_TAPS_PER_PE != 25) && configured_q && row_valid_q) begin
            // Depthwise: K7 uses the configured width (up to eight), while K3
            // is capped at four taps. Unused/tail slots contribute exact zero.
            start_tap = ((kernel_side_q == 3) &&
                         (DW_TAPS_PER_PE > 4)) ? 4 : DW_TAPS_PER_PE;
            for (slot_index = 0; slot_index < DW_TAP_MAPS;
                 slot_index = slot_index + 1) begin
                // DW_TAPS_PER_PE is restricted to powers of two {2,4,8}.
                // Spell out the exact constant shifts so a run-time integer
                // multiply cannot remain on the group-to-tap critical path.
                // The only run-time choice is Geo-DW8's K3 cap: K3 advances
                // four taps/group while K7 advances eight taps/group.
                unique case (DW_TAPS_PER_PE)
                    2: tap = (integer'(row_group_q) << 1) + slot_index;
                    4: tap = (integer'(row_group_q) << 2) + slot_index;
                    default: begin
                        if (kernel_side_q == 3)
                            tap = (integer'(row_group_q) << 2) + slot_index;
                        else
                            tap = (integer'(row_group_q) << 3) + slot_index;
                    end
                endcase
                if ((DW_TAPS_PER_PE == 16) && (kernel_side_q == 7))
                    tap = dw16_coloured_tap(input_channels_q,
                        integer'(row_group_q), slot_index);
                kh = kernel_row_decode(tap, kernel_side_q);
                kw = kernel_col_decode(tap, kernel_side_q);
                tap_valid = (slot_index < start_tap) &&
                    (tap < kernel_taps_q) &&
                    row_in_image_q[kh];
                request_tap_slot_kh[slot_index] = 3'(kh);
                request_tap_slot_kw[slot_index] = 3'(kw);
                if (tap_valid) begin
                    request_tap_slot_valid[slot_index] = 1'b1;
                end
            end
        end

        // Channel payload is owned by slot_valid. The row/tap validity tree
        // must not enter the native channel-tile D path. Invalid slot data
        // may change; its valid token still prevents a physical RAM access.
        case (pow2_group_shift_q)
            0: native_channel_block=3'd0;
            1: native_channel_block={2'd0,row_group_q[0]};
            2: native_channel_block={1'd0,row_group_q[1:0]};
            default: native_channel_block=row_group_q[2:0];
        endcase
        case (native_channel_block)
            0: begin native_first_tile=0;native_second_tile=1;end
            1: begin native_first_tile=1;native_second_tile=2;end
            2: begin native_first_tile=2;native_second_tile=3;end
            3: begin native_first_tile=4;native_second_tile=5;end
            4: begin native_first_tile=5;native_second_tile=6;end
            5: begin native_first_tile=6;native_second_tile=7;end
            6: begin native_first_tile=8;native_second_tile=9;end
            default: begin native_first_tile=9;native_second_tile=10;end
        endcase
        if(!depthwise_q&&!mode_rgb_q&&!mode_c16_q)
            for(integer native_slot=0;native_slot<4;native_slot++)
                request_tap_slot_channel_tile[native_slot]=
                    native_slot[0]?native_second_tile:native_first_tile;
        else if ((DW_TAPS_PER_PE != 25) && depthwise_q)
            for(integer dw_slot=0;dw_slot<DW_TAP_MAPS;dw_slot++)
                request_tap_slot_channel_tile[dw_slot]=
                    5'(channel_tile24(output_channel_base_q));

    end

    // Attempt12 column/native-offset stage.  The group-dependent tap decode is
    // registered, so this cone contains only a small column add/bounds check
    // and two adds using configuration-time kw*records_per_pixel constants.
    always_comb begin : request_decode
        integer slot_index;
        integer kh;
        integer kw;
        integer input_col;
        integer within_row;

        for (slot_index = 0; slot_index < MAX_REQUEST_RECORDS;
             slot_index = slot_index + 1) begin
            request_decode_slot_valid[slot_index] = 1'b0;
            request_decode_slot_kh[slot_index] = '0;
            request_decode_slot_within[slot_index] = '0;
            kh = tap_decode_slot_kh_q[slot_index];
            kw = tap_decode_slot_kw_q[slot_index];
            input_col = tap_decode_input_col_base_q + kw;
            if (configured_q && tap_decode_valid_q &&
                tap_decode_slot_valid_q[slot_index] &&
                (kw >= 0) && (kw < 7) &&
                (input_col >= 0) && (input_col < input_w_q)) begin
                within_row = tap_decode_column_record_base_q +
                             kw_record_offset_q[kw] +
                             tap_decode_slot_channel_tile_q[slot_index];
                request_decode_slot_valid[slot_index] = 1'b1;
                request_decode_slot_kh[slot_index] = 3'(kh);
                request_decode_slot_within[slot_index] = 21'(within_row);
            end
        end
    end

    // Attempt12 record-address stage.  Registered decode descriptors select
    // one of seven registered row contexts, then form one bounded bank/address
    // pair per record.  Fault reduction and read counting terminate here and
    // cannot feed back into tap/column decoding.
    always_comb begin : request_plan
        integer slot_index;
        integer kh;
        integer within_row;
        integer selected_bank;
        localparam integer ADDRESS_SUM_W = ((BANK_ADDR_W > 17) ? BANK_ADDR_W : 17) + 1;
        logic [ADDRESS_SUM_W-1:0] selected_addr;
        logic signed [ADDRESS_SUM_W:0] wrapped_addr;

        request_count_valid = '0;
        request_record_count = '0;
        request_address_fault_vec = '0;
        for (slot_index = 0; slot_index < MAX_REQUEST_RECORDS;
             slot_index = slot_index + 1) begin
            request_slot_valid[slot_index] = 1'b0;
            request_slot_bank[slot_index] = '0;
            request_slot_addr[slot_index] = '0;
            if (configured_q && record_decode_valid_q &&
                record_decode_slot_valid_q[slot_index]) begin
                kh = record_decode_slot_kh_q[slot_index];
                within_row = record_decode_slot_within_q[slot_index];
                if ((kh < 0) || (kh >= 7) ||
                    !record_decode_row_resident_q[kh]) begin
                    request_address_fault_vec[slot_index] = 1'b1;
                end else begin
                    // A resident record is within BANK_DEPTH for every
                    // whitelisted configuration.  Count it before the
                    // independently retained defensive address check.
                    request_count_valid[slot_index] = 1'b1;
                    selected_bank =
                        (within_row + record_decode_row_skew_q[kh]) & 15;
                    // record_decode_row_base_q is already normalized against
                    // the active circular-bank base at the preceding register
                    // wall.  Only the bounded within-row term remains here.
                    selected_addr = ADDRESS_SUM_W'(record_decode_row_base_q[kh]) +
                                    ADDRESS_SUM_W'(within_row >> 4);
                    wrapped_addr = (ADDRESS_SUM_W+1)'($signed(record_decode_row_minus_depth_q[kh])) +
                                   $signed((ADDRESS_SUM_W+1)'(within_row >> 4));
                    // After one circular-bank subtraction, an address is
                    // still out of range exactly when the original sum is
                    // at least twice the depth. Check that sum directly so
                    // the fault path does not traverse the wrap subtractor.
`ifdef V5_SIM_ASSERTS
                    if (((selected_addr >= (64'd2 * BANK_DEPTH))) !==
                        (((selected_addr >= BANK_DEPTH) ?
                          (selected_addr - BANK_DEPTH) : selected_addr) >= BANK_DEPTH))
                        $fatal(1, "CONV_SINGLE_WRAP_FAULT_EQUIVALENCE");
                    if (wrapped_addr != ($signed({1'b0,selected_addr}) - BANK_DEPTH))
                        $fatal(1, "CONV_PARALLEL_WRAP_ADDRESS_EQUIVALENCE");
`endif
                    if (selected_addr >= (64'd2 * BANK_DEPTH)) begin
                        request_address_fault_vec[slot_index] = 1'b1;
                    end else begin
                        if (wrapped_addr >= 0)
                            selected_addr = ADDRESS_SUM_W'(wrapped_addr);
                        request_slot_valid[slot_index] = 1'b1;
                        request_slot_bank[slot_index] = 4'(selected_bank);
                        request_slot_addr[slot_index] =
                            BANK_ADDR_W'(selected_addr);
                    end
                end
            end
        end
        request_record_count = request_popcount12(request_count_valid);
    end

    // Attempt12 level 4: generate lane maps only from registered record
    // descriptors and group metadata.  No record address arithmetic exists in
    // this stage, so the old row_group -> address -> map chain is impossible.
    always_comb begin : request_lane_map
        integer flat;
        integer flat_start;
        integer tap;
        integer start_tap;
        integer channel;
        integer channel_block;
        integer start_lane;
        integer slot_index;
        integer remainder_sum;
        integer lane_index;
        logic [5:0] lane_dm3;
        logic [8:0] group_dm3;

        for (lane_index = 0; lane_index < DENSE_MAPS;
             lane_index = lane_index + 1) begin
            request_dense_valid[lane_index] = 1'b0;
            request_dense_slot[lane_index] = '0;
            request_dense_lane[lane_index] = '0;
        end
        flat_start = record_plan_group_q << 5;
        start_tap = 0;
        channel_block = 0;
        start_lane = 0;
        group_dm3 = rgb_group_divmod3(record_plan_group_q);

        if (record_plan_valid_q && !record_plan_depthwise_q && mode_rgb_q) begin
            start_tap = group_dm3[8:2];
            for (lane_index = 0; lane_index < LANES;
                 lane_index = lane_index + 1) begin
                flat = flat_start + lane_index;
                lane_dm3 = lane_divmod3(lane_index);
                remainder_sum = lane_dm3[1:0] + group_dm3[1:0];
                tap = lane_dm3[5:2] + group_dm3[8:2] +
                      ((remainder_sum >= 3) ? 1 : 0);
                channel = (remainder_sum >= 3) ?
                          remainder_sum - 3 : remainder_sum;
                slot_index = tap - start_tap;
                if ((flat < reduction_count_q) &&
                    (slot_index >= 0) &&
                    (slot_index < MAX_REQUEST_RECORDS) &&
                    record_plan_record_valid_q[slot_index]) begin
                    request_dense_valid[lane_index] = 1'b1;
                    request_dense_slot[lane_index] = 4'(slot_index);
                    request_dense_lane[lane_index] = 5'(channel);
                end
            end
        end else if (record_plan_valid_q && !record_plan_depthwise_q &&
                     mode_c16_q) begin
            for (lane_index = 0; lane_index < DENSE_MAPS;
                 lane_index = lane_index + 1) begin
                flat = flat_start + (lane_index & 31);
                slot_index = (lane_index & 31) >> 4;
                if ((winograd_f23_q && (ENABLE_F23_EXACT_EXTENSION != 0)) ||
                    dual_position_q)
                    slot_index = slot_index + ((lane_index >= LANES) ? 2 : 0);
                channel = lane_index & 15;
                if (((lane_index < LANES) ||
                     (winograd_f23_q && (ENABLE_F23_EXACT_EXTENSION != 0)) ||
                     dual_position_q) &&
                    (winograd_f23_q || (flat < reduction_count_q)) &&
                    record_plan_record_valid_q[slot_index]) begin
                    request_dense_valid[lane_index] = 1'b1;
                    request_dense_slot[lane_index] = 4'(slot_index);
                    request_dense_lane[lane_index] = 5'(channel);
                end
            end
        end else if (record_plan_valid_q && !record_plan_depthwise_q) begin
            unique case (pow2_group_shift_q)
                2'd0: channel_block = 0;
                2'd1: channel_block = record_plan_group_q & 1;
                2'd2: channel_block = record_plan_group_q & 3;
                default: channel_block = record_plan_group_q & 7;
            endcase
            unique case (channel_block)
                0, 3, 6: start_lane = 0;
                1, 4, 7: start_lane = 8;
                default: start_lane = 16;
            endcase
            for (lane_index = 0; lane_index < DENSE_MAPS;
                 lane_index = lane_index + 1) begin
                flat = flat_start + (lane_index & 31);
                remainder_sum = start_lane + (lane_index & 31);
                slot_index = ((remainder_sum >= 24) ? 1 : 0) +
                    ((lane_index >= LANES) ? 2 : 0);
                if (((lane_index < LANES) || winograd_f23_q || dual_position_q) &&
                    (winograd_f23_q || (flat < reduction_count_q)) &&
                    record_plan_record_valid_q[slot_index]) begin
                    request_dense_valid[lane_index] = 1'b1;
                    request_dense_slot[lane_index] = 4'(slot_index);
                    request_dense_lane[lane_index] = 5'(
                        (remainder_sum >= 24) ?
                        (remainder_sum - 24) : remainder_sum);
                end
            end
        end
    end

    // Translate registered logical record ordinals to physical-bank slots.
    // Each bank is one slot, so lane maps carry the bank id directly.  The
    // only priority network left here selects the first of at most twelve
    // registered descriptors for each bank; no synthesized conflict-comparison
    // or reduction network remains.
    always_comb begin : bank_index_plan
        integer bank_index;
        integer record_index;
        integer lane_index;
        integer tap_index;

        bank_request_read_count = geometry_read_count_q;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            bank_request_slot_valid[bank_index] = 1'b0;
            bank_request_slot_addr[bank_index] = '0;
            for (record_index = 0;
                 record_index < MAX_REQUEST_RECORDS;
                 record_index = record_index + 1) begin
                if (geometry_record_valid_q[record_index] &&
                    (geometry_record_bank_q[record_index] == bank_index)) begin
                    if (!bank_request_slot_valid[bank_index]) begin
                        bank_request_slot_valid[bank_index] = 1'b1;
                        bank_request_slot_addr[bank_index] =
                            geometry_record_addr_q[record_index];
                    end
                end
            end
        end

        for (lane_index = 0; lane_index < DENSE_MAPS;
             lane_index = lane_index + 1) begin
            record_index = geometry_dense_map_record_q[lane_index];
            bank_request_dense_valid[lane_index] =
                geometry_dense_map_valid_q[lane_index] &&
                (record_index < MAX_REQUEST_RECORDS) &&
                geometry_record_valid_q[record_index];
            bank_request_dense_slot[lane_index] =
                geometry_record_bank_q[record_index];
            bank_request_dense_lane[lane_index] =
                geometry_dense_map_lane_q[lane_index];
        end

        // Depthwise slot ordinal equals tap ordinal.  One physical-bank id is
        // therefore sufficient for all 24 lanes of a tap's P24 record.  K3's
        // upper DW8 slots remain invalid, as do tail and padded descriptors.
        for (tap_index = 0; tap_index < DW_TAP_MAPS;
             tap_index = tap_index + 1) begin
            bank_request_dw_tap_valid[tap_index] =
                geometry_valid_q && geometry_depthwise_q &&
                (tap_index < MAX_REQUEST_RECORDS) &&
                ((kernel_side_q != 3) ||
                 (tap_index < DW_K3_TAPS_PER_GROUP)) &&
                geometry_record_valid_q[tap_index];
            bank_request_dw_tap_slot[tap_index] =
                geometry_record_bank_q[tap_index];
        end
    end

    // Legacy geometries retain their existing exhaustive proof. F23 adds
    // four independently padded record candidates, so compare all six pairs
    // of their registered bank/address metadata before issuing any response.
    // This small parallel cone terminates at the existing plan register wall.
    // It disappears completely when ENABLE_WINOGRAD_F23 is zero.
    always_comb begin : f23_bank_conflict_check
        logic [5:0] conflicts;
        integer first_record;
        integer second_record;
        integer pair_index;
        conflicts = '0;
        pair_index = 0;
        if ((ENABLE_WINOGRAD_F23 != 0) && winograd_f23_q) begin
            for (first_record = 0; first_record < 4;
                 first_record = first_record + 1)
                for (second_record = first_record + 1; second_record < 4;
                     second_record = second_record + 1) begin
                    conflicts[pair_index] =
                        geometry_record_valid_q[first_record] &&
                        geometry_record_valid_q[second_record] &&
                        (geometry_record_bank_q[first_record] ==
                         geometry_record_bank_q[second_record]) &&
                        (geometry_record_addr_q[first_record] !=
                         geometry_record_addr_q[second_record]);
                    pair_index = pair_index + 1;
                end
        end
        bank_request_conflict = |conflicts;
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic sim_bank_request_conflict;
    always_comb begin : simulation_bank_conflict_invariant
        integer first_record;
        integer second_record;
        sim_bank_request_conflict = 1'b0;
        for (first_record = 0; first_record < MAX_REQUEST_RECORDS;
             first_record = first_record + 1)
            for (second_record = first_record + 1;
                 second_record < MAX_REQUEST_RECORDS;
                 second_record = second_record + 1)
                if (geometry_record_valid_q[first_record] &&
                    geometry_record_valid_q[second_record] &&
                    (geometry_record_bank_q[first_record] ==
                     geometry_record_bank_q[second_record]) &&
                    (geometry_record_addr_q[first_record] !=
                     geometry_record_addr_q[second_record]))
                    sim_bank_request_conflict = 1'b1;
    end
    // synthesis translate_on
`endif

    // The BRAM read ports are driven directly from registered bank slots.
    // No equality search or conflict reduction remains in this clock cone.
    always_comb begin : registered_bank_route
        integer bank_index;
        req_bank_en = '0;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            req_bank_en[bank_index] = plan_slot_valid_q[bank_index];
            req_bank_addr[bank_index] = plan_slot_addr_q[bank_index];
        end
    end

    // Raw-copy ownership is limited to the provider preload phase, when the
    // normal plan stage is quiescent.  Keeping the mux at the already
    // registered physical bank boundary avoids adding phase control to any
    // geometry or READY cone.
    always_comb begin : physical_bank_read_owner
        integer bank_index;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            bank_rd_en[bank_index] =
                (phase_raw_rd_issue_valid_q &&
                 (phase_raw_rd_issue_bank_q == bank_index)) ||
                (plan_fire && req_bank_en[bank_index]);
            bank_rd_addr[bank_index] = phase_raw_rd_issue_valid_q ?
                phase_raw_rd_issue_addr_q : req_bank_addr[bank_index];
            if(dw25_mode) begin
                bank_rd_en[bank_index]=dw25_rd_en[bank_index];
                bank_rd_addr[bank_index]=dw25_rd_addr[bank_index*BANK_ADDR_W+:BANK_ADDR_W];
            end
        end
    end

    // Background exact-mask scan.  K3 reads one native channel tile from all
    // nine taps per round; the proven bank mapping places at most two of those
    // records in any bank.  K1 reads all native channel tiles of its sole tap
    // in one round.  Consequently the scanner consumes ceil(Cin/24) rounds for
    // K3 and one round for K1, materially faster than dense payload issue.
    always_comb begin : group_mask_issue_plan
        integer bank_index;
        integer candidate;
        integer chunk;
        integer tap;
        integer channel_tile;
        integer kh;
        integer kw;
        integer input_row;
        integer input_col;
        integer within_row;
        integer selected_bank;
        integer selected_addr;
        integer channel_start;
        logic candidate_valid;
        logic row_in_image;
        logic row_resident;
        logic column_in_image;
        logic [2:0] chunk_valid;
        logic [11:0] flat_base;

        group_mask_issue_round = group_mask_position_active_q &&
            !group_mask_issue_done_q && group_mask_profile_supported_q &&
            ((group_mask_scan_tile_q != 0) ||
             group_mask_new_position_space);
        group_mask_issue_round_last = 1'b0;
        group_mask_issue_round_unknown = 1'b0;
        group_mask_issue0_valid = '0;
        group_mask_issue1_valid = '0;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            group_mask_issue0_addr[bank_index] = '0;
            group_mask_issue0_flat_base[bank_index] = '0;
            group_mask_issue0_chunk_valid[bank_index] = '0;
            group_mask_issue1_addr[bank_index] = '0;
            group_mask_issue1_flat_base[bank_index] = '0;
            group_mask_issue1_chunk_valid[bank_index] = '0;
        end

        if (group_mask_issue_round) begin
            group_mask_issue_round_last = (kernel_side_q == 1) ||
                (group_mask_scan_tile_q + 1'b1 >= records_per_pixel_q);
            // Eleven covers the C256 native-record count; a K3 round uses only
            // candidates zero through eight as spatial taps.
            for (candidate = 0; candidate < 11;
                 candidate = candidate + 1) begin
                if (kernel_side_q == 3) begin
                    tap = candidate;
                    channel_tile = group_mask_scan_tile_q;
                    candidate_valid = candidate < 9;
                end else begin
                    tap = 0;
                    channel_tile = candidate;
                    candidate_valid = candidate < records_per_pixel_q;
                end
                kh = kernel_row_decode(tap, kernel_side_q);
                kw = kernel_col_decode(tap, kernel_side_q);
                input_row = ((stride_q == 2) ?
                    (group_mask_scan_output_row_q << 1) :
                    group_mask_scan_output_row_q) + kh - padding_q;
                input_col = ((stride_q == 2) ?
                    (group_mask_scan_output_col_q << 1) :
                    group_mask_scan_output_col_q) + kw - padding_q;
                row_in_image = (input_row >= 0) &&
                    (input_row < input_h_q);
                row_resident = (input_row >= stored_row_base_q) &&
                    (input_row < stored_row_base_q + stored_row_count_q);
                column_in_image = (input_col >= 0) &&
                    (input_col < input_w_q);
                chunk_valid = '0;
                for (chunk = 0; chunk < 3; chunk = chunk + 1) begin
                    channel_start = channel_tile*24 + chunk*8;
                    chunk_valid[chunk] =
                        channel_start < input_channels_q;
                end
                flat_base = group_mask_flat_scalar_base(
                    tap, channel_tile, input_channels_q);

                if (candidate_valid && row_in_image && column_in_image) begin
                    if (!row_resident) begin
                        group_mask_issue_round_unknown = 1'b1;
                    end else begin
                        within_row = pixel_record_base(
                            input_col, records_per_pixel_q) + channel_tile;
                        selected_bank = (within_row +
                            ((input_row << 3) - input_row)) & 15;
                        selected_addr = bank_addr_base_q +
                            (input_row - stored_row_base_q) * row_blocks_q +
                            (within_row >> 4);
                        if (selected_addr >= BANK_DEPTH)
                            selected_addr = selected_addr - BANK_DEPTH;
                        if ((selected_bank < 0) ||
                            (selected_bank >= BANK_COUNT) ||
                            (selected_addr < 0) ||
                            (selected_addr >= BANK_DEPTH)) begin
                            group_mask_issue_round_unknown = 1'b1;
                        end else if (!group_mask_issue0_valid[
                                         selected_bank]) begin
                            group_mask_issue0_valid[selected_bank] = 1'b1;
                            group_mask_issue0_addr[selected_bank] =
                                BANK_ADDR_W'(selected_addr);
                            group_mask_issue0_flat_base[selected_bank] =
                                flat_base;
                            group_mask_issue0_chunk_valid[selected_bank] =
                                chunk_valid;
                        end else if (!group_mask_issue1_valid[
                                         selected_bank]) begin
                            group_mask_issue1_valid[selected_bank] = 1'b1;
                            group_mask_issue1_addr[selected_bank] =
                                BANK_ADDR_W'(selected_addr);
                            group_mask_issue1_flat_base[selected_bank] =
                                flat_base;
                            group_mask_issue1_chunk_valid[selected_bank] =
                                chunk_valid;
                        end else begin
                            // Fail open for correctness if a future geometry
                            // ever violates the proven two-reads-per-bank map.
                            group_mask_issue_round_unknown = 1'b1;
                        end
                    end
                end
            end
        end

        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            bank_occ_rd0_en[bank_index] =
                group_mask_issue0_valid[bank_index];
            bank_occ_rd0_addr[bank_index] =
                group_mask_issue0_addr[bank_index];
            bank_occ_rd1_en[bank_index] =
                group_mask_issue1_valid[bank_index];
            bank_occ_rd1_addr[bank_index] =
                group_mask_issue1_addr[bank_index];
        end
    end

    // Translate returned 8-channel occupancy chunks into the exact flattened
    // 32-scalar reduction groups.  P24 record boundaries are multiples of
    // eight channels, so no occupancy bit can straddle a logical group.
    always_comb begin : group_mask_response_assemble
        integer bank_index;
        integer chunk;
        integer scalar_index;
        integer group_index;
        group_mask_response_bits = '0;
        group_mask_response_unknown = group_mask_read_round_valid_q &&
            group_mask_read_round_unknown_q;
        group_mask_response_last = group_mask_read_round_valid_q &&
            group_mask_read_round_last_q;
        group_mask_in_range_bits = '0;
        for (group_index = 0; group_index < MAX_GROUPS;
             group_index = group_index + 1)
            if (group_index < group_count_q)
                group_mask_in_range_bits[group_index] = 1'b1;

        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            for (chunk = 0; chunk < 3; chunk = chunk + 1) begin
                scalar_index =
                    group_mask_read0_flat_base_q[bank_index] + chunk*8;
                group_index = scalar_index >> 5;
                if (group_mask_read_round_valid_q &&
                    group_mask_read0_valid_q[bank_index] &&
                    group_mask_read0_chunk_valid_q[bank_index][chunk] &&
                    bank_occ_rd0_data[bank_index][chunk] &&
                    (group_index < MAX_GROUPS) &&
                    (group_index < group_count_q))
                    group_mask_response_bits[group_index] = 1'b1;

                scalar_index =
                    group_mask_read1_flat_base_q[bank_index] + chunk*8;
                group_index = scalar_index >> 5;
                if (group_mask_read_round_valid_q &&
                    group_mask_read1_valid_q[bank_index] &&
                    group_mask_read1_chunk_valid_q[bank_index][chunk] &&
                    bank_occ_rd1_data[bank_index][chunk] &&
                    (group_index < MAX_GROUPS) &&
                    (group_index < group_count_q))
                    group_mask_response_bits[group_index] = 1'b1;
            end
        end
    end

    assign legacy_group_mask_valid = (group_mask_fifo_count_q != 0);
    assign legacy_group_mask_position =
        group_mask_fifo_position[group_mask_fifo_rd_ptr_q];
    assign legacy_group_mask_bits =
        group_mask_fifo_bits[group_mask_fifo_rd_ptr_q];
    assign group_mask_fifo_pop = legacy_group_mask_valid && group_mask_ready;
    assign group_mask_fifo_space =
        (group_mask_fifo_count_q < GROUP_MASK_FIFO_DEPTH) ||
        group_mask_fifo_pop;
    // A tile-zero issue reserves one queue entry for the position it starts.
    // On a boundary cycle the previous position can also be pushed, so use
    // post-push/post-pop occupancy.  This enables a bubble-free response/issue
    // overlap while remaining safe under arbitrary output backpressure.
    assign group_mask_new_position_space = group_mask_scan_push ?
        (group_mask_fifo_pop ?
            (group_mask_fifo_count_q < GROUP_MASK_FIFO_DEPTH) :
            (group_mask_fifo_count_q < GROUP_MASK_FIFO_DEPTH-1)) :
        group_mask_fifo_space;
    assign group_mask_scan_push = group_mask_profile_supported_q &&
        group_mask_response_last;
    assign group_mask_fallback_push = group_mask_run_active_q &&
        !group_mask_profile_supported_q &&
        !group_mask_position_active_q && group_mask_fifo_space;
    assign group_mask_fifo_push = group_mask_scan_push ||
                                  group_mask_fallback_push;
    assign group_mask_fifo_push_position = group_mask_scan_push ?
        group_mask_read_round_position_q : group_mask_scan_position_q;
    assign group_mask_fifo_push_bits = group_mask_scan_push ?
        ((group_mask_unknown_q || group_mask_response_unknown) ?
            group_mask_in_range_bits :
            (group_mask_accum_q | group_mask_response_bits)) :
        group_mask_in_range_bits;
    // Full-frame Stem capture occupies the leased raw prefix below the
    // current provider workspace.  Those future-row writes are disjoint from
    // the exact-support sidecar built for the active stripe and must not
    // invalidate it.  A raw write at/above the configured workspace base is
    // still conservatively treated as an alias.
    assign phase_raw_workspace_invalidate =
        phase_raw_wr_fire &&
        (phase_raw_wr_addr >= bank_addr_base_q);

    generate
        if (ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) begin : g_cv_support
            v5_p24_conv_coversioned_exact_event_support_sidecar #(
                .PE_COUNT(PE_COUNT),
                .BANK_COUNT(16),
                .BANK_DEPTH(1024),
                .MAX_OUTPUT_POSITIONS(MAX_OUTPUT_POSITIONS),
                .MAX_GROUPS(MAX_GROUPS),
                .MAX_CHANNELS(MAX_CHANNELS),
                .POS_W(POS_W),
                .POSITION_COUNT_W(POSITION_COUNT_W),
                .CHANNEL_W(CHANNEL_W),
                .GROUP_COUNT_W(GROUP_COUNT_W)
            ) u_coversioned_support (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .build_cfg_valid(support_build_cfg_valid &&
                    (ENABLE_EXACT_EVENT_SUPPORT != 0)),
                .build_cfg_ready(support_build_cfg_ready),
                .build_cfg_bootstrap(support_build_cfg_bootstrap),
                .build_cfg_tile_major(support_build_cfg_tile_major),
                .build_parent_epoch(support_build_parent_epoch),
                .build_parent_generation(support_build_parent_generation),
                .build_parent_slot(support_build_parent_slot),
                .build_parent_sequence(support_build_parent_sequence),
                .build_target_epoch(support_build_target_epoch),
                .build_target_generation(support_build_target_generation),
                .build_target_slot(support_build_target_slot),
                .build_target_sequence(support_build_target_sequence),
                .build_input_h(support_build_input_h),
                .build_input_w(support_build_input_w),
                .build_stored_row_base(support_build_stored_row_base),
                .build_stored_row_count(support_build_stored_row_count),
                .build_input_channels(support_build_input_channels),
                .build_expected_payload_commits(
                    support_build_expected_payload_commits),
                .build_cfg_accepted(support_build_cfg_accepted),
                .build_cfg_rejected(support_build_cfg_rejected),
                .payload_commit_valid(cv_payload_commit_valid &&
                    (ENABLE_EXACT_EVENT_SUPPORT != 0)),
                .payload_commit_ready(cv_payload_commit_ready),
                .payload_commit_epoch(write_commit_support_epoch_q),
                .payload_commit_generation(
                    write_commit_support_generation_q),
                .payload_commit_slot(write_commit_support_slot_q),
                .payload_commit_sequence(write_commit_support_sequence_q),
                .payload_commit_row(write_commit_row_q),
                .payload_commit_column(write_commit_column_q),
                .payload_commit_channel_base(write_commit_channel_base_q),
                .payload_commit_pe_mask(write_commit_support_pe_mask_q),
                .payload_commit_spike(write_commit_data_q),
                .payload_commit_accepted(cv_payload_commit_accepted),
                .payload_commit_rejected(cv_payload_commit_rejected),
                .support_physical_commit(cv_support_physical_commit),
                .payload_seal_valid(support_payload_seal_valid &&
                    (ENABLE_EXACT_EVENT_SUPPORT != 0)),
                .payload_seal_accepted(support_payload_seal_accepted),
                .payload_seal_rejected(support_payload_seal_rejected),
                .support_sealed(support_sealed),
                .build_publishable(support_build_publishable),
                .publish_valid(support_publish_valid &&
                    (ENABLE_EXACT_EVENT_SUPPORT != 0)),
                .publish_ready(support_publish_ready),
                .publish_accepted(support_publish_accepted),
                .publish_rejected(support_publish_rejected),
                .build_poisoned(support_build_poisoned),
                .query_cfg_valid(cfg_valid && cfg_ready),
                .query_cfg_bind_published_support(
                    cfg_bind_published_support),
                .query_payload_epoch(cfg_payload_epoch),
                .query_payload_generation(cfg_payload_generation),
                .query_payload_slot(cfg_payload_slot),
                .query_payload_sequence(cfg_payload_sequence),
                .query_input_h(cfg_input_h),
                .query_input_w(cfg_input_w),
                .query_stored_row_base(cfg_stored_row_base),
                .query_stored_row_count(cfg_stored_row_count),
                .query_input_channels(cfg_input_channels),
                .query_output_row_base(cfg_output_row_base),
                .query_output_h(cfg_output_h),
                .query_output_w(cfg_output_w),
                .query_position_count(cfg_position_count),
                .query_group_count(cfg_group_count),
                .query_kernel_size(cfg_kernel_size),
                .query_stride(cfg_stride),
                .query_padding(cfg_padding),
                .query_depthwise(cfg_depthwise),
                .query_cfg_active_match(support_cfg_active_match),
                .group_mask_start(group_mask_start && !winograd_f23_q),
                .group_mask_valid(cv_group_mask_valid),
                .group_mask_ready(group_mask_ready),
                .group_mask_position(cv_group_mask_position),
                .group_mask_bits(cv_group_mask_bits),
                .group_mask_exact(cv_group_mask_exact),
                .group_mask_busy(cv_group_mask_busy),
                .active_valid(support_active_valid),
                .active_epoch(support_active_epoch),
                .active_generation(support_active_generation),
                .active_slot(support_active_slot),
                .active_sequence(support_active_sequence),
                .internal_fault(cv_internal_fault),
                .accepted_payload_commits(
                    support_payload_commits_accepted),
                .rejected_payload_commits(
                    support_payload_commits_rejected),
                .physical_support_commits(support_physical_commits),
                .completed_support_generations(
                    support_generations_completed),
                .accepted_payload_seals(
                    support_payload_seals_accepted),
                .rejected_payload_seals(
                    support_payload_seals_rejected),
                .accepted_publications(
                    support_publications_accepted),
                .rejected_publications(
                    support_publications_rejected),
                .poisoned_builds(support_poisoned_builds),
                .dropped_w2_commits(support_dropped_w2_commits),
                .masks_emitted(cv_masks_emitted),
                .exact_masks(support_exact_masks),
                .fallback_masks(support_fallback_masks)
            );

            assign exact_group_mask_valid = 1'b0;
            assign exact_group_mask_position = '0;
            assign exact_group_mask_bits = '0;
            assign exact_group_mask_busy = 1'b0;
            assign exact_support_complete = 1'b0;
            assign exact_support_certificate_valid = 1'b0;
            assign exact_group_mask_fault = 1'b0;
            assign exact_masks_emitted = '0;
            assign exact_fallback_masks = '0;
            assign exact_support_words_written = '0;
            assign group_mask_valid = cv_group_mask_valid;
            assign group_mask_position = cv_group_mask_position;
            assign group_mask_bits = cv_group_mask_bits;
            assign support_group_mask_exact = cv_group_mask_exact;
        end else if (ENABLE_EXACT_EVENT_SUPPORT != 0) begin : g_exact_event_support
            v5_p24_conv_exact_event_support_sidecar #(
                .BANK_COUNT(16),
                .BANK_DEPTH(1024),
                .MAX_OUTPUT_POSITIONS(MAX_OUTPUT_POSITIONS),
                .MAX_GROUPS(MAX_GROUPS),
                .MAX_CHANNELS(MAX_CHANNELS),
                .POS_W(POS_W),
                .POSITION_COUNT_W(POSITION_COUNT_W),
                .CHANNEL_W(CHANNEL_W),
                .GROUP_COUNT_W(GROUP_COUNT_W)
            ) u_exact_event_support (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                // C0/C1 register wall: the sidecar never sees the live
                // operator-program payload selected by current_op.
                .cfg_valid(cfg_pending_q),
                .cfg_reuse_support(cfg_reuse_support_q),
                .cfg_input_h(input_h_q),
                .cfg_input_w(input_w_q),
                .cfg_stored_row_base(stored_row_base_q),
                .cfg_stored_row_count(stored_row_count_q),
                .cfg_output_row_base(output_row_base_q),
                .cfg_output_h(output_h_q),
                .cfg_output_w(output_w_q),
                .cfg_position_count(position_count_q),
                .cfg_input_channels(input_channels_q),
                .cfg_group_count(group_count_q),
                .cfg_kernel_size((kernel_side_q == 3'd7) ?
                                 2'd2 : kernel_side_q[1:0]),
                .cfg_stride(stride_q),
                .cfg_padding(padding_q),
                .cfg_depthwise(depthwise_q),
                // W1 register wall: tail-masked chunk occupancy, rather than
                // raw P24 data/tile arithmetic, feeds the support BRAM data.
                .load_fire(write_calc_valid_q &&
                           !write_calc_is_batch_q &&
                           !write_calc_is_generation_q),
                .load_row(write_calc_row_q),
                .load_column(write_calc_column_q),
                .load_channel_tile(write_calc_channel_tile_q),
                .load_record_occupancy(write_calc_record_occupancy_q),
                .raw_invalidate(phase_raw_workspace_invalidate),
                .group_mask_start(group_mask_start && !winograd_f23_q),
                .group_mask_valid(exact_group_mask_valid),
                .group_mask_ready(group_mask_ready),
                .group_mask_position(exact_group_mask_position),
                .group_mask_bits(exact_group_mask_bits),
                .busy(exact_group_mask_busy),
                .support_complete(exact_support_complete),
                .support_certificate_valid(
                    exact_support_certificate_valid),
                .fault(exact_group_mask_fault),
                .masks_emitted(exact_masks_emitted),
                .fallback_masks(exact_fallback_masks),
                .support_words_written(exact_support_words_written)
            );

            assign group_mask_valid = exact_group_mask_valid;
            assign group_mask_position = exact_group_mask_position;
            assign group_mask_bits = exact_group_mask_bits;
            assign cv_group_mask_valid = 1'b0;
            assign cv_group_mask_position = '0;
            assign cv_group_mask_bits = '0;
            assign cv_group_mask_exact = 1'b0;
            assign cv_group_mask_busy = 1'b0;
            assign cv_internal_fault = 1'b0;
            assign cv_payload_commit_ready = 1'b0;
            assign cv_payload_commit_accepted = 1'b0;
            assign cv_payload_commit_rejected = 1'b0;
            assign cv_support_physical_commit = 1'b0;
            assign cv_masks_emitted = '0;
            assign support_build_cfg_ready = 1'b0;
            assign support_build_cfg_accepted = 1'b0;
            assign support_build_cfg_rejected = 1'b0;
            assign support_payload_seal_accepted = 1'b0;
            assign support_payload_seal_rejected = 1'b0;
            assign support_sealed = 1'b0;
            assign support_build_publishable = 1'b0;
            assign support_publish_ready = 1'b0;
            assign support_publish_accepted = 1'b0;
            assign support_publish_rejected = 1'b0;
            assign support_build_poisoned = 1'b0;
            assign support_cfg_active_match = 1'b0;
            assign support_active_valid = 1'b0;
            assign support_active_epoch = '0;
            assign support_active_generation = '0;
            assign support_active_slot = 1'b0;
            assign support_active_sequence = '0;
            assign support_payload_commits_accepted = '0;
            assign support_payload_commits_rejected = '0;
            assign support_physical_commits = '0;
            assign support_generations_completed = '0;
            assign support_payload_seals_accepted = '0;
            assign support_payload_seals_rejected = '0;
            assign support_publications_accepted = '0;
            assign support_publications_rejected = '0;
            assign support_poisoned_builds = '0;
            assign support_dropped_w2_commits = '0;
            assign support_exact_masks = '0;
            assign support_fallback_masks = '0;
            assign support_group_mask_exact = 1'b0;
        end else begin : g_legacy_event_support
            assign exact_group_mask_valid = 1'b0;
            assign exact_group_mask_position = '0;
            assign exact_group_mask_bits = '0;
            assign exact_group_mask_busy = 1'b0;
            assign exact_support_complete = 1'b0;
            assign exact_support_certificate_valid = 1'b0;
            assign exact_group_mask_fault = 1'b0;
            assign exact_masks_emitted = '0;
            assign exact_fallback_masks = '0;
            assign exact_support_words_written = '0;
            assign group_mask_valid = legacy_group_mask_valid;
            assign group_mask_position = legacy_group_mask_position;
            assign group_mask_bits = legacy_group_mask_bits;
            assign cv_group_mask_valid = 1'b0;
            assign cv_group_mask_position = '0;
            assign cv_group_mask_bits = '0;
            assign cv_group_mask_exact = 1'b0;
            assign cv_group_mask_busy = 1'b0;
            assign cv_internal_fault = 1'b0;
            assign cv_payload_commit_ready = 1'b0;
            assign cv_payload_commit_accepted = 1'b0;
            assign cv_payload_commit_rejected = 1'b0;
            assign cv_support_physical_commit = 1'b0;
            assign cv_masks_emitted = '0;
            assign support_build_cfg_ready = 1'b0;
            assign support_build_cfg_accepted = 1'b0;
            assign support_build_cfg_rejected = 1'b0;
            assign support_payload_seal_accepted = 1'b0;
            assign support_payload_seal_rejected = 1'b0;
            assign support_sealed = 1'b0;
            assign support_build_publishable = 1'b0;
            assign support_publish_ready = 1'b0;
            assign support_publish_accepted = 1'b0;
            assign support_publish_rejected = 1'b0;
            assign support_build_poisoned = 1'b0;
            assign support_cfg_active_match = 1'b0;
            assign support_active_valid = 1'b0;
            assign support_active_epoch = '0;
            assign support_active_generation = '0;
            assign support_active_slot = 1'b0;
            assign support_active_sequence = '0;
            assign support_payload_commits_accepted = '0;
            assign support_payload_commits_rejected = '0;
            assign support_physical_commits = '0;
            assign support_generations_completed = '0;
            assign support_payload_seals_accepted = '0;
            assign support_payload_seals_rejected = '0;
            assign support_publications_accepted = '0;
            assign support_publications_rejected = '0;
            assign support_poisoned_builds = '0;
            assign support_dropped_w2_commits = '0;
            assign support_exact_masks = '0;
            assign support_fallback_masks = '0;
            assign support_group_mask_exact = 1'b0;
        end
    endgenerate

    // Write stage W0/W1 combinational preparation.  The two address terms
    // terminate in write_calc_* registers and therefore cannot form a DSP
    // cascade.  The bounded P24 column product is shift/add only.
    always_comb begin : write_calculation
        integer pe_index;
        write_accept_data = load_data;
        if (generation_write_fire) begin
            write_accept_data = '0;
            for (pe_index = 0; pe_index < PE_COUNT;
                 pe_index = pe_index + 1)
                if (generation_write_pe_mask[pe_index])
                    write_accept_data[pe_index*3 +: 3] =
                        generation_write_spike[pe_index*3 +: 3];
        end else if (batch_write_fire) begin
            write_accept_data = '0;
            for (pe_index = 0; pe_index < PE_COUNT;
                 pe_index = pe_index + 1)
                if (batch_write_pe_mask[pe_index])
                    write_accept_data[pe_index*3 +: 3] =
                        batch_write_spike[pe_index*3 +: 3];
        end

        if (PE_COUNT == 24) begin
            logic write_cmd_mask_legal_24;
            write_cmd_mask_legal_24 = 1'b1;
            unique case (write_cmd_pe_mask_q)
                24'h00_00ff: write_cmd_active_pes = 6'd8;
                24'h00_ffff: write_cmd_active_pes = 6'd16;
                24'hff_ffff: write_cmd_active_pes = 6'd24;
                default: begin
                    write_cmd_active_pes = 6'd0;
                    write_cmd_mask_legal_24 = 1'b0;
                end
            endcase
            write_cmd_coordinates_ok =
                (write_cmd_is_generation_q || configured_q) &&
                (write_cmd_row_q >= write_cmd_row_base_q) &&
                (write_cmd_row_q <
                 write_cmd_row_base_q + write_cmd_row_count_q) &&
                (write_cmd_column_q < write_cmd_width_q) &&
                (write_cmd_channel_tile_q <
                 write_cmd_records_per_pixel_q);
            if (write_cmd_is_batch_q || write_cmd_is_generation_q)
                write_cmd_coordinates_ok = write_cmd_coordinates_ok &&
                    write_cmd_mask_legal_24 &&
                    (channel_lane24(write_cmd_channel_base_q) == 0) &&
                    (write_cmd_channel_base_q + write_cmd_active_pes <=
                     write_cmd_channels_q);
        end else begin
            write_cmd_active_pes = mask_popcount(write_cmd_pe_mask_q);
            write_cmd_coordinates_ok =
                (write_cmd_is_generation_q || configured_q) &&
                (write_cmd_row_q >= write_cmd_row_base_q) &&
                (write_cmd_row_q <
                 write_cmd_row_base_q + write_cmd_row_count_q) &&
                (write_cmd_column_q < write_cmd_width_q) &&
                (write_cmd_channel_tile_q <
                 write_cmd_records_per_pixel_q);
            if (write_cmd_is_batch_q || write_cmd_is_generation_q)
                write_cmd_coordinates_ok = write_cmd_coordinates_ok &&
                    contiguous_low_mask(write_cmd_pe_mask_q) &&
                    ((write_cmd_active_pes == 8) ||
                     (write_cmd_active_pes == 16) ||
                     (write_cmd_active_pes == 24)) &&
                    (channel_lane24(write_cmd_channel_base_q) == 0) &&
                    (write_cmd_channel_base_q + write_cmd_active_pes <=
                     write_cmd_channels_q);
        end

        write_cmd_within = 21'(pixel_record_base(
            write_cmd_column_q, write_cmd_records_per_pixel_q) +
            write_cmd_channel_tile_q);
        write_cmd_row_product = 21'(write_cmd_offset_q * write_cmd_row_blocks_q);
        write_cmd_row_skew = 4'(
            (write_cmd_row_q << 3) - write_cmd_row_q);
        write_calc_selected_bank = 4'(
            write_calc_within_q + write_calc_row_skew_q);
        write_calc_selected_addr = write_calc_row_product_q +
                                   (write_calc_within_q >> 4);
        write_calc_selected_addr_based =
                                         write_calc_bank_addr_base_q +
                                         write_calc_selected_addr;
        if (write_calc_selected_addr_based >= BANK_DEPTH)
            write_calc_selected_addr_based =
                write_calc_selected_addr_based - BANK_DEPTH;
        write_cmd_addr_based_raw = 22'(write_cmd_bank_addr_base_q) +
            22'(write_cmd_row_product) + 22'(write_cmd_within >> 4);
    end

    // Candidate30: the global clear net is one of the longest nets on the die;
    // gating the RAMB36 write enable with it directly puts that net on the
    // WEBWE pin.  Register it once here instead, so the enable gate sees a
    // local copy and the long net terminates on a nearby flop.
    logic clear_wr_gate_q;
    always_ff @(posedge clk) begin
        if (!rst_n) clear_wr_gate_q <= 1'b1;
        else clear_wr_gate_q <= clear;
    end
    // W2 is already a physical command. The payload mux is evaluated before
    // the bank-local registers below, not on the shared RAM input bus.
    always_comb begin : write_commit_decode
        integer bank_index;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            bank_wr_en[bank_index] = rst_n && !clear_wr_gate_q &&
                ((phase_raw_wr_cmd_valid_q &&
                  (phase_raw_wr_cmd_bank_q == bank_index)) ||
                 (write_commit_valid_q &&
                  (write_commit_bank_q == bank_index)));
        end
    end

    // Assemble the pending request from the previous cycle's synchronous bank
    // outputs.  These wires are captured only when the response stage can move.
    always_comb begin : assemble_response
        integer lane_index;
        integer pe_index;
        integer slot_index;
        integer tap_index;
        logic signed [4:0] operand_a;
        logic signed [4:0] operand_b;
        logic vertical_subtract;
        logic [5:0] vertical_carry;
        logic signed [5:0] horizontal_a,horizontal_b;
        logic horizontal_subtract;
        logic [6:0] horizontal_carry;
        logic [71:0] f23_first_record [0:1];
        logic [71:0] f23_second_record [0:1];
        logic [95:0] f23_operand_vector [0:1];
        logic [47:0] c16_tap_record [0:1];
        logic [47:0] c16_odd_tap_record [0:1];
        logic [47:0] c16_win_record [0:3];
        logic [8:0] rgb_tap_record;
        logic dense_c32;
        integer operand_index;
        integer first_lane_index;
        integer last_lane_index;
        assembled_vertical='0;
        operand_a = '0;
        operand_b = '0;
        vertical_subtract=0;vertical_carry=0;horizontal_a=0;horizontal_b=0;horizontal_subtract=0;horizontal_carry=0;
        assembled_spike = '0;
        assembled_odd_spike = '0;
        assembled_lane_valid = '0;
        assembled_dw_spike = '0;
        assembled_dw_valid = '0;
        dense_c32 = !slot_depthwise_q && !mode_rgb_q && !mode_c16_q;
        rgb_tap_record = '0;
        c16_tap_record[0] = '0;
        c16_tap_record[1] = '0;
        c16_odd_tap_record[0] = '0;
        c16_odd_tap_record[1] = '0;
        for (slot_index = 0; slot_index < 4; slot_index = slot_index + 1)
            c16_win_record[slot_index] = '0;
        for (slot_index = 0; slot_index < BANK_READ_SLOTS;
             slot_index = slot_index + 1)
            slot_read_data[slot_index] = slot_record_data_q[slot_index];
        // Each admitted C32 dense group/F23 operand spans two
        // P24 records, starting at record lane 0, 8 or 16. Select each whole
        // record once, then use fixed wiring for the three alignments. This
        // avoids 64 independent bank-and-lane muxes in the transformed path.
        // Lanes 0 and 31 identify the first and second records respectively.
        for (operand_index = 0; operand_index < 2;
             operand_index = operand_index + 1) begin
            f23_first_record[operand_index] = '0;
            f23_second_record[operand_index] = '0;
            f23_operand_vector[operand_index] = '0;
            first_lane_index = operand_index * LANES;
            last_lane_index = first_lane_index + LANES - 1;
            if (((ENABLE_WINOGRAD_F23 != 0) && winograd_f23_q && !mode_c16_q) ||
                (((operand_index == 0) || dual_position_q) &&
                 !winograd_f23_q && dense_c32)) begin
                if (slot_dense_map_valid_q[first_lane_index])
                    f23_first_record[operand_index] =
                        slot_read_data[slot_dense_map_slot_q[first_lane_index]];
                if (slot_dense_map_valid_q[last_lane_index])
                    f23_second_record[operand_index] =
                        slot_read_data[slot_dense_map_slot_q[last_lane_index]];
                case (slot_dense_map_lane_q[first_lane_index])
                    5'd0: f23_operand_vector[operand_index] =
                        {f23_second_record[operand_index][23:0],
                         f23_first_record[operand_index]};
                    5'd8: f23_operand_vector[operand_index] =
                        {f23_second_record[operand_index][47:0],
                         f23_first_record[operand_index][71:24]};
                    5'd16: f23_operand_vector[operand_index] =
                        {f23_second_record[operand_index],
                         f23_first_record[operand_index][71:48]};
                    default: f23_operand_vector[operand_index] = '0;
                endcase
            end
        end
        // C16 groups contain two independently padded taps. Each tap owns
        // the low sixteen lanes of one native record, including a tail group
        // in K1/K3. Keep each half's existing lane-valid tokens unchanged.
        if (!winograd_f23_q && !slot_depthwise_q && mode_c16_q) begin
            for (operand_index = 0; operand_index < 2;
                 operand_index = operand_index + 1) begin
                if (slot_dense_map_valid_q[operand_index*16])
                    c16_tap_record[operand_index] = slot_read_data[
                        slot_dense_map_slot_q[operand_index*16]][47:0];
                if ((ENABLE_DUAL_POSITION != 0) && dual_position_q &&
                    slot_dense_map_valid_q[LANES + operand_index*16])
                    c16_odd_tap_record[operand_index] = slot_read_data[
                        slot_dense_map_slot_q[LANES + operand_index*16]][47:0];
            end
        end

        for (lane_index = 0; lane_index < LANES;
             lane_index = lane_index + 1)
            if (!winograd_f23_q && slot_dense_map_valid_q[lane_index]) begin
                // The admitted dense channel set is exactly RGB, C16 and
                // C32/64/128/256. RGB can select only lanes 0..2, so its bank
                // mux needs nine bits; no generic 24-lane fallback remains.
                if (mode_rgb_q) begin
                    rgb_tap_record = slot_read_data[
                        slot_dense_map_slot_q[lane_index]][8:0];
                    case (slot_dense_map_lane_q[lane_index])
                        5'd0: assembled_spike[lane_index*3 +: 3] =
                            rgb_tap_record[2:0];
                        5'd1: assembled_spike[lane_index*3 +: 3] =
                            rgb_tap_record[5:3];
                        5'd2: assembled_spike[lane_index*3 +: 3] =
                            rgb_tap_record[8:6];
                        default: assembled_spike[lane_index*3 +: 3] = '0;
                    endcase
                end else if (mode_c16_q)
                    assembled_spike[lane_index*3 +: 3] =
                        c16_tap_record[lane_index >> 4][
                            (lane_index & 15)*3 +: 3];
                else
                    assembled_spike[lane_index*3 +: 3] =
                        f23_operand_vector[0][lane_index*3 +: 3];
                assembled_lane_valid[lane_index] = 1'b1;
            end

        if ((ENABLE_DUAL_POSITION != 0) && !winograd_f23_q && dual_position_q) begin
            for (lane_index = 0; lane_index < LANES;
                 lane_index = lane_index + 1)
                if (slot_dense_map_valid_q[LANES + lane_index]) begin
                    if (mode_c16_q)
                        assembled_odd_spike[lane_index*3 +: 3] =
                            c16_odd_tap_record[lane_index >> 4][
                                (lane_index & 15)*3 +: 3];
                    else if (dense_c32)
                        assembled_odd_spike[lane_index*3 +: 3] =
                            f23_operand_vector[1][lane_index*3 +: 3];
                end
        end

        if ((ENABLE_WINOGRAD_F23 != 0) && winograd_f23_q) begin
            if ((ENABLE_F23_EXACT_EXTENSION != 0) && mode_c16_q) begin
                for (slot_index = 0; slot_index < 4; slot_index = slot_index + 1)
                    if (slot_dense_map_valid_q[slot_index*16])
                        c16_win_record[slot_index] = slot_read_data[
                            slot_dense_map_slot_q[slot_index*16]][47:0];
                for (operand_index = 0; operand_index < 2;
                     operand_index = operand_index + 1)
                    f23_operand_vector[operand_index] = {
                        c16_win_record[operand_index*2+1],
                        c16_win_record[operand_index*2]};
            end
            for (lane_index = 0; lane_index < LANES;
                 lane_index = lane_index + 1) begin
                operand_a = '0;
                operand_b = '0;
                if (slot_dense_map_valid_q[lane_index])
                    operand_a = $signed({2'b00,
                        f23_operand_vector[0][lane_index*3 +: 3]});
                if (slot_dense_map_valid_q[LANES + lane_index])
                    operand_b = $signed({2'b00,
                        f23_operand_vector[1][lane_index*3 +: 3]});
                // The two vertical samples share one add/sub carry chain.
                vertical_subtract = (lane_index < 16) ?
                    slot_vertical_sub_lo_q : slot_vertical_sub_hi_q;
                vertical_carry={operand_a,1'b1}+{operand_b^{5{vertical_subtract}},vertical_subtract};
                assembled_vertical[lane_index*5+:5]=vertical_carry[5:1];
                assembled_lane_valid[lane_index] = winograd_2d_q ||
                    slot_dense_map_valid_q[lane_index] ||
                    slot_dense_map_valid_q[LANES + lane_index];
            end
        end

        // Select one complete P24 record per tap.  The depthwise configuration
        // contract aligns output_channel_base_q to 24 channels, so the record
        // lane is exactly the PE index.  The nested loop below is consequently
        // a fixed bit transpose, not a 192-way run-time lane crossbar.
        for (tap_index = 0; tap_index < DW_TAP_MAPS;
             tap_index = tap_index + 1) begin
            selected_dw_tap_record[tap_index] = '0;
            if (slot_depthwise_q && slot_dw_tap_valid_q[tap_index]) begin
                if (DW_TAPS_PER_PE == 16)
                    selected_dw_tap_record[tap_index] =
                        dw_rotation_stage[4][tap_index*72+:72];
                else
                    selected_dw_tap_record[tap_index] =
                        slot_read_data[slot_dw_tap_slot_q[tap_index]];
            end
            for (pe_index = 0; pe_index < PE_COUNT;
                 pe_index = pe_index + 1) begin
                if (slot_depthwise_q &&
                    slot_dw_tap_valid_q[tap_index] && pe_mask_q[pe_index]) begin
                    assembled_dw_spike[
                        (pe_index*DW_TAPS_PER_PE + tap_index)*3 +: 3] =
                        selected_dw_tap_record[tap_index][pe_index*3 +: 3];
                    assembled_dw_valid[pe_index*LANES + tap_index] = 1'b1;
                end
            end
        end
    end

    generate
        genvar bank;
        for (bank = 0; bank < BANK_COUNT; bank = bank + 1) begin : g_bank
            // Retain the existing W2 retirement edge. Each bank captures its
            // own next command from W1 or the accepted raw lease, allowing
            // placement next to that bank's RAMs. Distinct bank enables keep
            // these registers from collapsing into one global payload driver.
            // Reset/clear invalidates the existing command tokens and gates
            // bank_wr_en; no payload reset or additional write latency is needed.
            always_ff @(posedge clk) begin
                if (phase_raw_wr_payload_capture &&
                    (phase_raw_wr_bank == bank)) begin
                    bank_wr_addr[bank] <= phase_raw_wr_addr;
                    bank_wr_data[bank] <= phase_raw_wr_data;
                end else if (write_calc_valid_q &&
                             (write_calc_selected_bank == bank)) begin
                    bank_wr_addr[bank] <=
                        BANK_ADDR_W'(write_calc_selected_addr_based);
                    bank_wr_data[bank] <= write_calc_data_q;
                end
            end
`ifdef V5_SIM_ASSERTS
            // Check the physical port on its actual write edge against the
            // original W2 contract, including simultaneous aborts and leases.
            always @(posedge clk) begin
                if (bank_wr_en[bank] &&
                    ({bank_wr_addr[bank], bank_wr_data[bank]} !==
                     (phase_raw_wr_cmd_valid_q ?
                      {phase_raw_wr_cmd_addr_q, phase_raw_wr_cmd_data_q} :
                      {write_commit_addr_q, write_commit_data_q})))
                    $fatal(1, "BANK_LOCAL_WRITE_COMMAND_MISMATCH bank=%0d", bank);
            end
`endif
            v5_p24_conv_activation_bank72 #(
                .DEPTH(BANK_DEPTH),
                .ENABLE_OCCUPANCY_METADATA(
                    (ENABLE_EXACT_EVENT_SUPPORT == 0) &&
                    (ENABLE_LEGACY_OCCUPANCY_SCANNER != 0)),
                .ADDR_W(BANK_ADDR_W)
            ) u_bank (
                .clk(clk),
                .rd_en(bank_rd_en[bank]),
                .rd_output_ce(dw25_mode || bank_stage_ready),
                .rd_addr(bank_rd_addr[bank]),
                .rd_data_q(bank_rd_data[bank]),
                .wr_en(bank_wr_en[bank]),
                .wr_addr(bank_wr_addr[bank]),
                .wr_data(bank_wr_data[bank]),
                .occ_rd0_en(bank_occ_rd0_en[bank]),
                .occ_rd0_addr(bank_occ_rd0_addr[bank]),
                .occ_rd0_data_q(bank_occ_rd0_data[bank]),
                .occ_rd1_en(bank_occ_rd1_en[bank]),
                .occ_rd1_addr(bank_occ_rd1_addr[bank]),
                .occ_rd1_data_q(bank_occ_rd1_data[bank])
            );
        end
    endgenerate

    // These five payload families are reachable only through their paired
    // valid/occupancy tokens.  Capture them in a reset-free process so the
    // global reset/clear tree cannot enter their D/CE/R pins.  A coincident
    // write on reset or clear is intentionally harmless: sequential_state
    // below invalidates phase_raw_wr_cmd_valid_q, rsp_valid_q and every
    // pipeline occupancy token on that same edge.
    always_ff @(posedge clk) begin
        if(!rst_n || clear || (cfg_valid && cfg_ready)) begin
            prefill_done_q<=1'b0;prefill_group_q<=0;
        end else if(prefill_fire) begin
            if(prefill_group_q==((1<<pow2_group_shift_q)-1)) prefill_done_q<=1'b1;
            else prefill_group_q<=prefill_group_q+1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) vertical_valid_q <= 1'b0;
        else if (vertical_ready)
            vertical_valid_q <= winograd_f23_q && slot_pending_q;
        if (vertical_ready && winograd_f23_q && slot_pending_q) begin
            vertical_data_q <= assembled_vertical;
            vertical_lane_valid_q <= assembled_lane_valid;
            vertical_position_q <= slot_position_q;
            vertical_group_q <= slot_group_q;
            vertical_component_q <= slot_winograd_component;
            vertical_channel_block_q <= slot_channel_block;
            vertical_last_q <= slot_last_q;
            vertical_prefill_q <= slot_prefill;
        end
    end

    // Read both column operands alongside the incoming vertical token.
    // A simultaneous retire to this block writes one of A or B. Forward
    // that value so back-to-back components see the post-retire contents.
    // C16 retains its independent lane packing and column-zero taps.
    logic [LANES*5-1:0] horizontal_a_q, horizontal_b_q;
    wire forward_column = vertical_valid_q && winograd_2d_q && !mode_c16_q &&
                          (slot_channel_block == vertical_channel_block_q);
    wire retire_b = vertical_prefill_q || vertical_component_q[0];
    always_ff @(posedge clk) begin
        if (vertical_ready && winograd_f23_q && slot_pending_q && winograd_2d_q && !mode_c16_q) begin
            horizontal_a_q <= (forward_column && !retire_b) ? vertical_data_q : column_a[slot_channel_block];
            horizontal_b_q <= (forward_column &&  retire_b) ? vertical_data_q : column_b[slot_channel_block];
        end
    end
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk)
        if (rst_n && !clear && vertical_valid_q && winograd_2d_q && !mode_c16_q &&
            (horizontal_a_q !== column_a[vertical_channel_block_q] ||
             horizontal_b_q !== column_b[vertical_channel_block_q]))
            $fatal(1, "R16P_HORIZONTAL_PREFETCH_MISMATCH");
`endif

    always_comb begin : horizontal_from_registered_vertical
        logic signed [5:0] operand_a,operand_b;
        logic subtract;
        logic [6:0] carry;
        assembled_winograd_spike='0;
        operand_a='0;operand_b='0;subtract=0;carry=0;
        for(integer lane=0;lane<LANES;lane=lane+1) begin
            assembled_winograd_spike[lane*6+:6]=6'($signed(vertical_data_q[lane*5+:5]));
            if(winograd_2d_q) begin
                operand_a=6'($signed(horizontal_b_q[lane*5+:5]));
                operand_b=6'($signed(horizontal_a_q[lane*5+:5]));
                subtract=1;
                case(vertical_component_q[1:0])
                    0:operand_b=6'($signed(vertical_data_q[lane*5+:5]));
                    1:begin operand_a=6'($signed(vertical_data_q[lane*5+:5]));subtract=0;end
                    2:begin operand_a=6'($signed(horizontal_a_q[lane*5+:5]));operand_b=6'($signed(horizontal_b_q[lane*5+:5]));end
                    default:begin end
                endcase
                carry={operand_a,1'b1}+{operand_b^{6{subtract}},subtract};
                assembled_winograd_spike[lane*6+:6]=carry[6:1];
            end
        end
        if(winograd_2d_q && mode_c16_q) begin
            if(vertical_group_q[0]) assembled_winograd_spike=c16_pair23_q;
            else for(integer lane=0;lane<16;lane=lane+1) begin
                assembled_winograd_spike[lane*6+:6]=6'($signed(column_b[0][lane*5+:5]))-6'($signed(vertical_data_q[lane*5+:5]));
                assembled_winograd_spike[(lane+16)*6+:6]=6'($signed(column_a[0][lane*5+:5]))+6'($signed(vertical_data_q[lane*5+:5]));
            end
        end
    end

    // The full-range shift-add PE accepts every exact 2D factor directly.
    always_comb begin : exact_factor_residual
        factor_main=factor_data_q;factor_residual='0;factor_more='0;
        for(integer l=0;l<LANES;l=l+1) begin
            if(($signed(factor_data_q[l*6+:6])==6'sd11) ||
               ($signed(factor_data_q[l*6+:6])==6'sd13)) begin
                factor_main[l*6+:6]=6'sd8;
                factor_residual[l*6+:6]=$signed(factor_data_q[l*6+:6])-6'sd8;
                factor_more[l]=1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin
        if(factor_ready && vertical_valid_q && winograd_2d_q) begin
            // Retiring a component ends the old column lifetime. A stalled
            // slot never overwrites either operand; prefill seeds B first.
            if(mode_c16_q) begin
                if(vertical_prefill_q || vertical_group_q[0]) begin
                    column_b[0][79:0]<=vertical_data_q[79:0];
                    column_a[0][79:0]<=vertical_data_q[159:80];
                end else for(integer l=0;l<16;l=l+1) begin
                    c16_pair23_q[l*6+:6] <=
                        6'($signed(vertical_data_q[l*5+:5]))-
                        6'($signed(column_a[0][l*5+:5]));
                    c16_pair23_q[(l+16)*6+:6] <=
                        6'($signed(column_a[0][l*5+:5]))-
                        6'($signed(vertical_data_q[(l+16)*5+:5]));
                end
            end else begin
                if(vertical_prefill_q || vertical_component_q[0])
                    column_b[vertical_channel_block_q]<=vertical_data_q;
                else column_a[vertical_channel_block_q]<=vertical_data_q;
            end
        end
    end

    // Cached F23 reads have their own elastic stage. The DW25 window
    // cannot backpressure this mutually exclusive request stream.
    wire replay_read = replay_pairs && req_valid && request_accept_base;
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && !clear && replay_pairs)
        if (dw25_mode || replay_read !== req_fire) $fatal(1,"CACHE_READ_DRIFT");
`endif
    wire cache_write = save_pairs && factor_valid_q && factor_ready && factor_position_q[2];
    v8_f23_right_tile_cache #(.BITS(TILE_BITS)) u_right_cache (
        .clk(clk),.wr_en(cache_write),.wr_addr(tile_wr),
        .wr_data({factor_component_q,factor_lane_valid_q,factor_data_q}),
        .rd_en(replay_read),.rd_addr(tile_rd),.rd_data(right_read));
`ifdef V5_SIM_ASSERTS
    logic [TILE_BITS-1:0] reference_cache[0:4095];
    logic [TILE_BITS-1:0] expected_tile;
    logic check_tile;
    always_ff @(posedge clk)begin
        if(cache_write)reference_cache[tile_wr]<={factor_component_q,factor_lane_valid_q,factor_data_q};
        if(replay_read)expected_tile<=reference_cache[tile_rd];
        if(check_tile && rst_n && !clear && right_read!==expected_tile)$fatal(1,"F23_CACHE_EQUIVALENCE");
        check_tile<=rst_n && !clear && replay_read;
    end
`endif
    always_ff @(posedge clk)begin
        if(!rst_n || clear || (cfg_valid && cfg_ready))begin
            replay_pairs<=rst_n && !clear && cfg_pair_cache && cfg_output_channel_base!=0;
            save_pairs<=rst_n && !clear && cfg_pair_cache && cfg_output_channel_base==0;
            tile_rd<=0;tile_wr<=0;tile_pending<=0;
        end else begin
            if(cache_write)tile_wr<=tile_wr+1'b1;
            if(factor_ready)tile_pending<=0;
            if(replay_read)begin
                tile_pending<=1;tile_rd<=tile_rd+1'b1;
                tile_pos<=req_position;tile_group<=req_group;
                tile_last<=(req_position==position_count_q-4 && req_group==group_count_q-1);
            end
        end
    end
    always_ff @(posedge clk) begin
        if(!rst_n || clear) factor_valid_q<=1'b0;
        else if(factor_ready)
            factor_valid_q<=replay_pairs ? tile_pending : vertical_valid_q && !vertical_prefill_q;
        if(factor_ready && replay_pairs && tile_pending)begin
            {factor_component_q,factor_lane_valid_q,factor_data_q}<=right_read;
            factor_position_q<=tile_pos;factor_group_q<=tile_group;factor_last_q<=tile_last;
        end
        if(factor_ready && vertical_valid_q && !vertical_prefill_q) begin
            factor_data_q<=assembled_winograd_spike;
            factor_lane_valid_q<=vertical_lane_valid_q;
            factor_position_q<=vertical_position_q;factor_group_q<=vertical_group_q;
            factor_component_q<=vertical_component_q;factor_last_q<=vertical_last_q;
        end
    end

    always_ff @(posedge clk) begin : reset_free_timing_payload
        integer payload_lane_index;
        // W1/W2 payloads are published only by their resettable valid tokens.
        // They may capture abandoned data on a clear edge; RAM write enables
        // remain reset/clear gated and no abandoned token survives that edge.
        if (write_cmd_valid_q)
            write_calc_data_q <= write_cmd_data_q;
        if (write_calc_valid_q)
            write_commit_data_q <= write_calc_data_q;
        // 26101302: the head token, backing count and read-pipeline tokens
        // still clear synchronously. The 86-bit payload is unobservable until
        // a fresh token publishes it. Capture without global reset/clear in
        // the CE cone, including on an abort edge; that edge clears validity.
        // FIFO priority and same-edge publication preserve latency and II=1.
        if (phase_raw_rd_pipe2_valid_q) begin
            phase_raw_rd_quad_q[0] <=
                bank_rd_data[{2'd0, phase_raw_rd_pipe2_bank_q[1:0]}];
            phase_raw_rd_quad_q[1] <=
                bank_rd_data[{2'd1, phase_raw_rd_pipe2_bank_q[1:0]}];
            phase_raw_rd_quad_q[2] <=
                bank_rd_data[{2'd2, phase_raw_rd_pipe2_bank_q[1:0]}];
            phase_raw_rd_quad_q[3] <=
                bank_rd_data[{2'd3, phase_raw_rd_pipe2_bank_q[1:0]}];
        end
        if (phase_raw_head_slot_ready) begin
            if (phase_raw_fifo_count_q != 0)
                phase_raw_rsp_head_q <= {
                    phase_raw_fifo_tag[phase_raw_fifo_rd_ptr_q],
                    phase_raw_fifo_data[phase_raw_fifo_rd_ptr_q]
                };
            else if (phase_raw_fifo_push)
                phase_raw_rsp_head_q <= {
                    phase_raw_rd_pipe3_tag_q,
                    phase_raw_rd_pipe3_data_c
                };
        end
        if (phase_raw_wr_payload_capture)
            phase_raw_wr_cmd_data_q <= phase_raw_wr_data;

        if (response_stage_ready && response_token_valid) begin
            rsp_dw_spike_q <= winograd_f23_q ? '0 : assembled_dw_spike;
            // Like the existing DW payload, the signed transform vector is
            // owned by rsp_valid_q; clear invalidates the token, not 160 data
            // reset pins. The arithmetic terminates at this response register.
            rsp_winograd_spike_q <= assembled_main;
            rsp_residual_q <= assembled_residual;
        end

        if (rsp_valid_q && response_ingress_ready && rsp_winograd_component_q[4])
            rsp_winograd_spike_q <= rsp_residual_q;

        if (plan_stage_ready && geometry_valid_q)
            for (payload_lane_index = 0;
                 payload_lane_index < BANK_READ_SLOTS;
                 payload_lane_index = payload_lane_index + 1)
                plan_slot_addr_q[payload_lane_index] <=
                    bank_request_slot_addr[payload_lane_index];

        if (geometry_stage_ready)
            for (payload_lane_index = 0;
                 payload_lane_index < DENSE_MAPS;
                 payload_lane_index = payload_lane_index + 1)
                geometry_dense_map_record_q[payload_lane_index] <=
                    request_dense_slot[payload_lane_index];

        if (row_stage_ready && row_coordinate_valid_q)
            for (payload_lane_index = 0; payload_lane_index < 7;
                 payload_lane_index = payload_lane_index + 1)
                row_base_q[payload_lane_index] <=
                    window_row_base[payload_lane_index];
    end

    wire provider_sync_reset = !rst_n || clear;
    wire prefill_slot_mode = winograd_2d_q && !prefill_done_q;

    always_ff @(posedge clk) begin : context_payload_no_reset
        if (context_stage_ready) begin
            context_position_q <= prefill_slot_mode ? POS_W'(1<<(POS_W-1)) : req_position;
            context_group_q <= prefill_slot_mode ? GROUP_ADDR_W'(prefill_group_q) : req_group;
            context_output_row_q <= expected_output_row_q;
            context_output_col_q <= expected_output_col_q;
            if (winograd_2d_q && !prefill_slot_mode &&
                (mode_c16_q ? (req_group==7) : ((req_group >> pow2_group_shift_q)==15))) begin
                if (expected_output_col_q==output_w_q-2) begin
                    context_output_col_q<=0;
                    context_output_row_q<=expected_output_row_q+2;
                end else context_output_col_q<=expected_output_col_q+2;
            end
            context_depthwise_q <= (DW_TAPS_PER_PE == 25) ?
                1'b0 : depthwise_q;
            context_last_q <= !prefill_slot_mode &&
                (req_position == position_count_q - request_position_step) &&
                (req_group == group_count_q - 1'b1);
        end
    end

    always_ff @(posedge clk) begin : sequential_state
        integer seq_lane_index;
        done <= 1'b0;
        if (provider_sync_reset) begin
            configured_q <= 1'b0;
            cfg_pending_q <= 1'b0;
            cfg_capacity_pending_q <= 1'b0;
            cfg_commit_pending_q <= 1'b0;
            cfg_reuse_support_q <= 1'b0;
            fault_q <= 1'b0;
            all_requests_accepted_q <= 1'b0;
            input_h_q <= '0;
            input_w_q <= '0;
            stored_row_base_q <= '0;
            stored_row_count_q <= '0;
            output_row_base_q <= '0;
            output_h_q <= '0;
            output_w_q <= '0;
            position_count_q <= '0;
            record_count_q <= '0;
            input_channels_q <= '0;
            group_count_q <= '0;
            kernel_side_q <= '0;
            stride_q <= '0;
            padding_q <= '0;
            depthwise_q <= 1'b0;
            dual_position_q <= 1'b0;
            winograd_f23_q <= 1'b0;
            winograd_2d_q <= 1'b0;
            output_channel_base_q <= '0;
            pe_mask_q <= '0;
            records_per_pixel_q <= '0;
            bank_addr_base_q <= '0;
            row_blocks_q <= '0;
            records_per_row_q <= '0;
            kernel_taps_q <= '0;
            reduction_count_q <= '0;
            mode_rgb_q <= 1'b0;
            mode_c16_q <= 1'b0;
            pow2_group_shift_q <= '0;
            cfg_validation_basic_ok_q <= 1'b0;
            cfg_validation_basic_profile_ok_q <= 1'b0;
            cfg_validation_basic_bounds_ok_q <= 1'b0;
            cfg_validation_basic_mask_ok_q <= 1'b0;
            cfg_validation_basic_wino_ok_q <= 1'b0;
            cfg_validation_capacity_ok_q <= 1'b0;
            cfg_validation_expected_groups_q <= '0;
            cfg_validation_expected_positions_q <= '0;
            cfg_validation_expected_records_q <= '0;
            cfg_validation_active_pes_q <= '0;
            expected_position_q <= '0;
            expected_group_q <= '0;
            expected_output_row_q <= '0;
            expected_output_col_q <= '0;
            context_valid_q <= 1'b0;
            row_coordinate_valid_q <= 1'b0;
            row_coordinate_position_q <= '0;
            row_coordinate_group_q <= '0;
            row_coordinate_output_col_q <= '0;
            row_coordinate_depthwise_q <= 1'b0;
            row_coordinate_last_q <= 1'b0;
            row_coordinate_local_row_q <= '0;
            row_valid_q <= 1'b0;
            row_position_q <= '0;
            row_group_q <= '0;
            row_group_dm3_q <= '0;
            row_is_last_quad_q <= 1'b0;
            row_output_col_q <= '0;
            row_depthwise_q <= 1'b0;
            row_last_q <= 1'b0;
            tap_decode_valid_q <= 1'b0;
            tap_decode_position_q <= '0;
            tap_decode_group_q <= '0;
            tap_decode_depthwise_q <= 1'b0;
            tap_decode_last_q <= 1'b0;
            tap_decode_input_col_base_q <= '0;
            tap_decode_column_record_base_q <= '0;
            record_decode_valid_q <= 1'b0;
            record_decode_position_q <= '0;
            record_decode_group_q <= '0;
            record_decode_depthwise_q <= 1'b0;
            record_decode_last_q <= 1'b0;
            record_plan_valid_q <= 1'b0;
            record_plan_position_q <= '0;
            record_plan_group_q <= '0;
            record_plan_depthwise_q <= 1'b0;
            record_plan_last_q <= 1'b0;
            record_plan_read_count_q <= '0;
            geometry_valid_q <= 1'b0;
            geometry_depthwise_q <= 1'b0;
            geometry_last_q <= 1'b0;
            geometry_position_q <= '0;
            geometry_group_q <= '0;
            geometry_read_count_q <= '0;
            geometry_address_fault_q <= 1'b0;
            plan_valid_q <= 1'b0;
            plan_depthwise_q <= 1'b0;
            plan_last_q <= 1'b0;
            plan_position_q <= '0;
            plan_group_q <= '0;
            plan_read_count_q <= '0;
            plan_address_fault_q <= 1'b0;
            plan_bank_conflict_q <= 1'b0;
            read_pending_q <= 1'b0;
            pending_depthwise_q <= 1'b0;
            pending_last_q <= 1'b0;
            pending_position_q <= '0;
            pending_group_q <= '0;
            bank_pending_q <= 1'b0;
            bank_depthwise_q <= 1'b0;
            bank_last_q <= 1'b0;
            bank_position_q <= '0;
            bank_group_q <= '0;
            slot_pending_q <= 1'b0;
            slot_depthwise_q <= 1'b0;
            slot_last_q <= 1'b0;
            slot_position_q <= '0;
            slot_group_q <= '0;
            rsp_valid_q <= 1'b0;
            rsp_last_q <= 1'b0;
            rsp_position_q <= '0;
            rsp_group_q <= '0;
            rsp_depthwise_q <= 1'b0;
            rsp_spike_q <= '0;
            rsp_winograd_component_q <= '0;
            rsp_lane_valid_q <= '0;
            rsp_dw_valid_q <= '0;
            write_cmd_valid_q <= 1'b0;
            write_cmd_is_batch_q <= 1'b0;
            write_cmd_is_generation_q <= 1'b0;
            write_cmd_row_q <= '0;
            write_cmd_column_q <= '0;
            write_cmd_channel_tile_q <= '0;
            write_cmd_channel_base_q <= '0;
            write_cmd_pe_mask_q <= '0;
            write_cmd_data_q <= '0;
            write_cmd_support_pe_mask_q <= '0;
            write_cmd_support_epoch_q <= '0;
            write_cmd_support_generation_q <= '0;
            write_cmd_support_slot_q <= 1'b0;
            write_cmd_support_sequence_q <= '0;
            write_cmd_row_base_q <= '0;
            write_cmd_row_count_q <= '0;
            write_cmd_width_q <= '0;
            write_cmd_channels_q <= '0;
            write_cmd_records_per_pixel_q <= '0;
            write_cmd_row_blocks_q <= '0;
            write_cmd_bank_addr_base_q <= '0;
            write_calc_valid_q <= 1'b0;
            write_calc_coordinates_ok_q <= 1'b0;
            write_calc_is_batch_q <= 1'b0;
            write_calc_is_generation_q <= 1'b0;
            write_calc_within_q <= '0;
            write_calc_row_product_q <= '0;
            write_calc_addr_overflow_q <= 1'b0;
            write_calc_row_skew_q <= '0;
            write_calc_bank_addr_base_q <= '0;
            write_calc_row_q <= '0;
            write_calc_column_q <= '0;
            write_calc_channel_tile_q <= '0;
            write_calc_channel_base_q <= '0;
            write_calc_record_occupancy_q <= '0;
            write_calc_support_pe_mask_q <= '0;
            write_calc_support_epoch_q <= '0;
            write_calc_support_generation_q <= '0;
            write_calc_support_slot_q <= 1'b0;
            write_calc_support_sequence_q <= '0;
            write_commit_valid_q <= 1'b0;
            write_commit_is_generation_q <= 1'b0;
            write_commit_is_batch_q <= 1'b0;
            write_commit_bank_q <= '0;
            write_commit_addr_q <= '0;
            write_commit_row_q <= '0;
            write_commit_column_q <= '0;
            write_commit_channel_base_q <= '0;
            write_commit_support_pe_mask_q <= '0;
            write_commit_support_epoch_q <= '0;
            write_commit_support_generation_q <= '0;
            write_commit_support_slot_q <= 1'b0;
            write_commit_support_sequence_q <= '0;
            phase_raw_wr_cmd_valid_q <= 1'b0;
            phase_raw_wr_cmd_bank_q <= '0;
            phase_raw_wr_cmd_addr_q <= '0;
            phase_raw_rd_issue_valid_q <= 1'b0;
            phase_raw_rd_issue_bank_q <= '0;
            phase_raw_rd_issue_addr_q <= '0;
            phase_raw_rd_pipe0_valid_q <= 1'b0;
            phase_raw_rd_pipe0_bank_q <= '0;
            phase_raw_rd_pipe0_tag_q <= '0;
            phase_raw_rd_pipe1_valid_q <= 1'b0;
            phase_raw_rd_pipe1_bank_q <= '0;
            phase_raw_rd_pipe1_tag_q <= '0;
            phase_raw_rd_pipe2_valid_q <= 1'b0;
            phase_raw_rd_pipe2_bank_q <= '0;
            phase_raw_rd_pipe2_tag_q <= '0;
            phase_raw_rd_pipe3_valid_q <= 1'b0;
            phase_raw_rd_pipe3_bank_hi_q <= '0;
            phase_raw_rd_pipe3_tag_q <= '0;
            phase_raw_rsp_head_valid_q <= 1'b0;
            phase_raw_fifo_wr_ptr_q <= '0;
            phase_raw_fifo_rd_ptr_q <= '0;
            phase_raw_fifo_count_q <= '0;
            group_mask_run_active_q <= 1'b0;
            group_mask_profile_supported_q <= 1'b0;
            group_mask_position_active_q <= 1'b0;
            group_mask_issue_done_q <= 1'b0;
            group_mask_scan_position_q <= '0;
            group_mask_scan_output_row_q <= '0;
            group_mask_scan_output_col_q <= '0;
            group_mask_scan_tile_q <= '0;
            group_mask_accum_q <= '0;
            group_mask_unknown_q <= 1'b0;
            group_mask_read_round_valid_q <= 1'b0;
            group_mask_read_round_last_q <= 1'b0;
            group_mask_read_round_unknown_q <= 1'b0;
            group_mask_read_round_position_q <= '0;
            group_mask_read0_valid_q <= '0;
            group_mask_read1_valid_q <= '0;
            group_mask_fifo_wr_ptr_q <= '0;
            group_mask_fifo_rd_ptr_q <= '0;
            group_mask_fifo_count_q <= '0;
            accepted_requests <= '0;
            retired_responses <= '0;
            physical_reads <= '0;
            bank_conflicts <= '0;
            loaded_records <= '0;
            batch_writes <= '0;
            batch_tail_writes <= '0;
            response_backpressure_cycles <= '0;
            accepted_ii1_pairs <= '0;
            max_parallel_reads <= '0;
            previous_req_fire_q <= 1'b0;
            for (seq_lane_index = 0; seq_lane_index < 7;
                 seq_lane_index = seq_lane_index + 1) begin
                row_offset_q[seq_lane_index] <= '0;
                kw_record_offset_q[seq_lane_index] <= '0;
            end
            for (seq_lane_index = 0; seq_lane_index < BANK_COUNT;
                 seq_lane_index = seq_lane_index + 1) begin
                group_mask_read0_flat_base_q[seq_lane_index] <= '0;
                group_mask_read0_chunk_valid_q[seq_lane_index] <= '0;
                group_mask_read1_flat_base_q[seq_lane_index] <= '0;
                group_mask_read1_chunk_valid_q[seq_lane_index] <= '0;
            end
            done <= 1'b0;
        end else begin
            if ((phase_raw_wr_cmd_valid_q && write_commit_valid_q) ||
                (phase_raw_rd_req_fire && plan_fire))
                fault_q <= 1'b1;

            // Occupancy lookup response metadata is one clock behind the
            // issue round, matching the synchronous duplicated memories.
            group_mask_read_round_valid_q <= group_mask_issue_round;
            group_mask_read_round_last_q <=
                group_mask_issue_round_last;
            group_mask_read_round_unknown_q <=
                group_mask_issue_round_unknown;
            if (group_mask_issue_round)
                group_mask_read_round_position_q <=
                    group_mask_scan_position_q;
            group_mask_read0_valid_q <= group_mask_issue0_valid;
            group_mask_read1_valid_q <= group_mask_issue1_valid;
            for (seq_lane_index = 0; seq_lane_index < BANK_COUNT;
                 seq_lane_index = seq_lane_index + 1) begin
                if (group_mask_issue0_valid[seq_lane_index]) begin
                    group_mask_read0_flat_base_q[seq_lane_index] <=
                        group_mask_issue0_flat_base[seq_lane_index];
                    group_mask_read0_chunk_valid_q[seq_lane_index] <=
                        group_mask_issue0_chunk_valid[seq_lane_index];
                end
                if (group_mask_issue1_valid[seq_lane_index]) begin
                    group_mask_read1_flat_base_q[seq_lane_index] <=
                        group_mask_issue1_flat_base[seq_lane_index];
                    group_mask_read1_chunk_valid_q[seq_lane_index] <=
                        group_mask_issue1_chunk_valid[seq_lane_index];
                end
            end

            if (group_mask_fifo_push) begin
                group_mask_fifo_position[group_mask_fifo_wr_ptr_q] <=
                    group_mask_fifo_push_position;
                group_mask_fifo_bits[group_mask_fifo_wr_ptr_q] <=
                    group_mask_fifo_push_bits;
                group_mask_fifo_wr_ptr_q <=
                    group_mask_fifo_wr_ptr_q + 1'b1;
            end
            if (group_mask_fifo_pop)
                group_mask_fifo_rd_ptr_q <=
                    group_mask_fifo_rd_ptr_q + 1'b1;
            unique case ({group_mask_fifo_push, group_mask_fifo_pop})
                2'b10: group_mask_fifo_count_q <=
                    group_mask_fifo_count_q + 1'b1;
                2'b01: group_mask_fifo_count_q <=
                    group_mask_fifo_count_q - 1'b1;
                default: group_mask_fifo_count_q <=
                    group_mask_fifo_count_q;
            endcase

            // The legacy support service encodes nine direct taps, not the
            // twelve F23 components. Reject misuse rather than publish a mask
            // that could silently suppress a transformed contribution.
            if ((winograd_f23_q || dual_position_q) && group_mask_start)
                fault_q <= 1'b1;

            if (legacy_group_mask_start) begin
                if (!configured_q || group_mask_run_active_q ||
                    group_mask_position_active_q ||
                    (group_mask_fifo_count_q != 0) ||
                    write_cmd_valid_q || write_calc_valid_q ||
                    write_commit_valid_q || phase_raw_wr_cmd_valid_q) begin
                    fault_q <= 1'b1;
                end else begin
                    group_mask_run_active_q <= 1'b1;
                    group_mask_profile_supported_q <=
                        (ENABLE_LEGACY_OCCUPANCY_SCANNER != 0) &&
                        !depthwise_q && !mode_rgb_q &&
                        ((kernel_side_q == 1) || (kernel_side_q == 3)) &&
                        ((input_channels_q == 16) ||
                         (input_channels_q == 32) ||
                         (input_channels_q == 64) ||
                         (input_channels_q == 128) ||
                         (input_channels_q == 256));
                    group_mask_position_active_q <=
                        (ENABLE_LEGACY_OCCUPANCY_SCANNER != 0) &&
                        !depthwise_q && !mode_rgb_q &&
                        ((kernel_side_q == 1) || (kernel_side_q == 3)) &&
                        ((input_channels_q == 16) ||
                         (input_channels_q == 32) ||
                         (input_channels_q == 64) ||
                         (input_channels_q == 128) ||
                         (input_channels_q == 256));
                    group_mask_issue_done_q <= 1'b0;
                    group_mask_scan_position_q <= '0;
                    group_mask_scan_output_row_q <= output_row_base_q;
                    group_mask_scan_output_col_q <= '0;
                    group_mask_scan_tile_q <= '0;
                    group_mask_accum_q <= '0;
                    group_mask_unknown_q <= 1'b0;
                end
            end else begin
                if (group_mask_issue_round) begin
                    if (group_mask_issue_round_last) begin
                        group_mask_scan_tile_q <= '0;
                        if (group_mask_scan_position_q ==
                                POS_W'(position_count_q - 1'b1)) begin
                            group_mask_issue_done_q <= 1'b1;
                            group_mask_position_active_q <= 1'b0;
                        end else begin
                            // Advance the issue cursor immediately.  During
                            // the following cycle this position can issue its
                            // first round while the preceding last round is
                            // returned and pushed into the mask FIFO.
                            group_mask_scan_position_q <=
                                group_mask_scan_position_q + 1'b1;
                            if (group_mask_scan_output_col_q ==
                                    output_w_q - 1'b1) begin
                                group_mask_scan_output_col_q <= '0;
                                group_mask_scan_output_row_q <=
                                    group_mask_scan_output_row_q + 1'b1;
                            end else begin
                                group_mask_scan_output_col_q <=
                                    group_mask_scan_output_col_q + 1'b1;
                            end
                        end
                    end else begin
                        group_mask_scan_tile_q <=
                            group_mask_scan_tile_q + 1'b1;
                    end
                end

                if (group_mask_read_round_valid_q &&
                    !group_mask_response_last) begin
                    group_mask_accum_q <= group_mask_accum_q |
                                          group_mask_response_bits;
                    group_mask_unknown_q <= group_mask_unknown_q |
                                            group_mask_response_unknown;
                end

                if (group_mask_fallback_push) begin
                    if (group_mask_scan_position_q ==
                            POS_W'(position_count_q - 1'b1)) begin
                        group_mask_run_active_q <= 1'b0;
                    end else begin
                        group_mask_scan_position_q <=
                            group_mask_scan_position_q + 1'b1;
                        if (group_mask_scan_output_col_q ==
                                output_w_q - 1'b1) begin
                            group_mask_scan_output_col_q <= '0;
                            group_mask_scan_output_row_q <=
                                group_mask_scan_output_row_q + 1'b1;
                        end else begin
                            group_mask_scan_output_col_q <=
                                group_mask_scan_output_col_q + 1'b1;
                        end
                    end
                end else if (group_mask_scan_push) begin
                    group_mask_accum_q <= '0;
                    group_mask_unknown_q <= 1'b0;
                    if (group_mask_read_round_position_q ==
                            POS_W'(position_count_q - 1'b1)) begin
                        group_mask_run_active_q <= 1'b0;
                    end
                end
            end
            // C3: compare only registered values and commit the accepted
            // configuration.  No run-time request/address/data state changes.
            if (cfg_commit_pending_q) begin
                cfg_commit_pending_q <= 1'b0;
                if (!registered_cfg_ok)
                    fault_q <= 1'b1;
                else
                    configured_q <= 1'b1;
            end

            // C2: capacity is the only remaining product.  Both operands were
            // registered by C0/C1, so the geometry/profile decode cannot be
            // concatenated with the DSP comparison cone.
            if (cfg_capacity_pending_q) begin
                cfg_capacity_pending_q <= 1'b0;
                cfg_commit_pending_q <= 1'b1;
                cfg_validation_basic_ok_q <=
                    cfg_validation_basic_profile_ok_q &&
                    cfg_validation_basic_bounds_ok_q &&
                    cfg_validation_basic_mask_ok_q &&
                    cfg_validation_basic_wino_ok_q &&
                    (row_blocks_q != 0);
                cfg_validation_capacity_ok_q <=
                    (stored_row_count_q * row_blocks_q <= BANK_DEPTH);
            end

            // C1: derive and register validation values from the payload that
            // C0 captured on the preceding handshake.  The row-stride decode
            // and profile comparisons terminate before the C2 capacity DSP.
            if (cfg_pending_q) begin
                cfg_pending_q <= 1'b0;
                cfg_capacity_pending_q <= 1'b1;
                row_blocks_q <= latched_row_blocks;
                row_offset_q[0] <= '0;
                row_offset_q[1] <= BANK_ADDR_W'(latched_row_blocks);
                row_offset_q[2] <= BANK_ADDR_W'(
                    latched_row_blocks << 1);
                row_offset_q[3] <= BANK_ADDR_W'(
                    (latched_row_blocks << 1) + latched_row_blocks);
                row_offset_q[4] <= BANK_ADDR_W'(
                    latched_row_blocks << 2);
                row_offset_q[5] <= BANK_ADDR_W'(
                    (latched_row_blocks << 2) + latched_row_blocks);
                row_offset_q[6] <= BANK_ADDR_W'(
                    (latched_row_blocks << 2) +
                    (latched_row_blocks << 1));
                cfg_validation_basic_profile_ok_q <=
                    latched_cfg_basic_profile_ok;
                cfg_validation_basic_bounds_ok_q <=
                    latched_cfg_basic_bounds_ok;
                cfg_validation_basic_mask_ok_q <=
                    latched_cfg_basic_mask_ok;
                cfg_validation_basic_wino_ok_q <=
                    latched_cfg_basic_wino_ok;
                cfg_validation_expected_groups_q <=
                    latched_expected_groups;
                cfg_validation_expected_positions_q <=
                    latched_expected_positions;
                cfg_validation_expected_records_q <=
                    latched_expected_records;
                cfg_validation_active_pes_q <= latched_active_pes;
            end

            // C0: atomically accept the payload, predecode layer constants and
            // clear all per-run counters independent of configuration validity.
            if (cfg_valid && cfg_ready) begin
                cfg_pending_q <= 1'b1;
                cfg_reuse_support_q <= cfg_reuse_support;
                all_requests_accepted_q <= 1'b0;
                input_h_q <= cfg_input_h;
                input_w_q <= cfg_input_w;
                stored_row_base_q <= cfg_stored_row_base;
                stored_row_count_q <= cfg_stored_row_count;
                output_row_base_q <= cfg_output_row_base;
                output_h_q <= cfg_output_h;
                output_w_q <= cfg_output_w;
                position_count_q <= cfg_position_count;
                record_count_q <= cfg_record_count;
                input_channels_q <= cfg_input_channels;
                group_count_q <= cfg_group_count;
                kernel_side_q <= cfg_kernel_side;
                stride_q <= cfg_stride;
                padding_q <= cfg_padding;
                depthwise_q <= cfg_depthwise;
                dual_position_q <= (ENABLE_DUAL_POSITION != 0) &&
                    cfg_dual_position && !cfg_depthwise &&
                    !((ENABLE_WINOGRAD_F23 != 0) && cfg_winograd_f23);
                winograd_f23_q <= (ENABLE_WINOGRAD_F23 != 0) ?
                    cfg_winograd_f23 : 1'b0;
                winograd_2d_q <= (ENABLE_WINOGRAD_F23 != 0) && cfg_winograd_f23 &&
                    ((cfg_group_count==8)||(cfg_group_count==16)||(cfg_group_count==32)||
                     (cfg_group_count==64)||(cfg_group_count==128));
                output_channel_base_q <= cfg_output_channel_base;
                pe_mask_q <= cfg_pe_mask;
                bank_addr_base_q <=
                    ((ENABLE_PHASE_MORPH_STEM != 0) ||
                     (ENABLE_VERSIONED_GENERATION_WRITE != 0)) ?
                    cfg_bank_addr_base : '0;
                records_per_pixel_q <= cfg_records_per_pixel;
                records_per_row_q <= records_per_row_for_profile(
                    cfg_input_w, cfg_input_channels);
                // C1 derives the physical row stride and its seven offsets
                // only from these C0 registers.  Do not feed the external
                // configuration payload directly into run-time address state.
                row_blocks_q <= '0;
                row_offset_q[0] <= '0;
                row_offset_q[1] <= '0;
                row_offset_q[2] <= '0;
                row_offset_q[3] <= '0;
                row_offset_q[4] <= '0;
                row_offset_q[5] <= '0;
                row_offset_q[6] <= '0;
                kw_record_offset_q[0] <= '0;
                kw_record_offset_q[1] <= 21'(cfg_records_per_pixel);
                kw_record_offset_q[2] <=
                    (21'(cfg_records_per_pixel) << 1);
                kw_record_offset_q[3] <=
                    (21'(cfg_records_per_pixel) << 1) +
                    21'(cfg_records_per_pixel);
                kw_record_offset_q[4] <=
                    (21'(cfg_records_per_pixel) << 2);
                kw_record_offset_q[5] <=
                    (21'(cfg_records_per_pixel) << 2) +
                    21'(cfg_records_per_pixel);
                kw_record_offset_q[6] <=
                    (21'(cfg_records_per_pixel) << 2) +
                    (21'(cfg_records_per_pixel) << 1);
                kernel_taps_q <= cfg_kernel_taps;
                reduction_count_q <= cfg_reduction_count;
                mode_rgb_q <= (cfg_input_channels == 3);
                mode_c16_q <= (cfg_input_channels == 16);
                unique case (cfg_input_channels)
                    32:  pow2_group_shift_q <= 2'd0;
                    64:  pow2_group_shift_q <= 2'd1;
                    128: pow2_group_shift_q <= 2'd2;
                    256: pow2_group_shift_q <= 2'd3;
                    default: pow2_group_shift_q <= 2'd0;
                endcase
                expected_position_q <= cfg_pair_cache && cfg_output_channel_base!=0 ? POS_W'(4) : '0;
                expected_group_q <= '0;
                expected_output_row_q <= cfg_output_row_base;
                expected_output_col_q <= '0;
                accepted_requests <= '0;
                retired_responses <= '0;
                physical_reads <= '0;
                bank_conflicts <= '0;
                loaded_records <= '0;
                batch_writes <= '0;
                batch_tail_writes <= '0;
                response_backpressure_cycles <= '0;
                accepted_ii1_pairs <= '0;
                max_parallel_reads <= '0;
                previous_req_fire_q <= 1'b0;
            end

            // Lease W0/W1: physical commands are already address-decoded by
            // the phase controller.  One register separates the stem packer
            // from RAMB36 WEBWE; the sparse stem cadence leaves ample credit.
            phase_raw_wr_cmd_valid_q <= phase_raw_wr_fire;
            if (phase_raw_wr_fire) begin
                phase_raw_wr_cmd_bank_q <= phase_raw_wr_bank;
                phase_raw_wr_cmd_addr_q <= phase_raw_wr_addr;
            end

            // The physical RAM issue is one registered beat after the
            // handshake.  The response pipeline below still observes the
            // same request at pipe0, so RAM data and pipe1 metadata remain
            // aligned while the FIFO-count ready cone stops at this flop.
            phase_raw_rd_issue_valid_q <= phase_raw_rd_req_fire;
            if (phase_raw_rd_req_fire) begin
                phase_raw_rd_issue_bank_q <= phase_raw_rd_req_bank;
                phase_raw_rd_issue_addr_q <= phase_raw_rd_req_addr;
            end

            // Native bank reads have a two-register latency.  The registered
            // physical issue boundary adds one cycle, so delay bank/tag
            // selection by three registers, then fall through into a
            // registered {tag,data} head backed by an elastic FIFO.  A first
            // response is visible on the same edge as the old array FIFO,
            // while the external cone no longer contains a pointer/RAMD32
            // read.  The head refills on every accepted response for II=1.
            phase_raw_rd_pipe3_valid_q <= phase_raw_rd_pipe2_valid_q;
            if (phase_raw_rd_pipe2_valid_q) begin
                phase_raw_rd_pipe3_bank_hi_q <= phase_raw_rd_pipe2_bank_q[3:2];
                phase_raw_rd_pipe3_tag_q <= phase_raw_rd_pipe2_tag_q;
            end
            phase_raw_rd_pipe2_valid_q <= phase_raw_rd_pipe1_valid_q;
            phase_raw_rd_pipe2_bank_q <= phase_raw_rd_pipe1_bank_q;
            phase_raw_rd_pipe2_tag_q <= phase_raw_rd_pipe1_tag_q;
            phase_raw_rd_pipe1_valid_q <= phase_raw_rd_pipe0_valid_q;
            phase_raw_rd_pipe1_bank_q <= phase_raw_rd_pipe0_bank_q;
            phase_raw_rd_pipe1_tag_q <= phase_raw_rd_pipe0_tag_q;
            phase_raw_rd_pipe0_valid_q <= phase_raw_rd_req_fire;
            if (phase_raw_rd_req_fire) begin
                phase_raw_rd_pipe0_bank_q <= phase_raw_rd_req_bank;
                phase_raw_rd_pipe0_tag_q <= phase_raw_rd_req_tag;
            end
            if (phase_raw_head_slot_ready) begin
                if (phase_raw_fifo_count_q != 0) begin
                    phase_raw_rsp_head_valid_q <= 1'b1;
                end else if (phase_raw_fifo_push) begin
                    phase_raw_rsp_head_valid_q <= 1'b1;
                end else begin
                    phase_raw_rsp_head_valid_q <= 1'b0;
                end
            end
            if (phase_raw_fifo_backing_push) begin
                phase_raw_fifo_data[phase_raw_fifo_wr_ptr_q] <=
                    phase_raw_rd_pipe3_data_c;
                phase_raw_fifo_tag[phase_raw_fifo_wr_ptr_q] <=
                    phase_raw_rd_pipe3_tag_q;
                phase_raw_fifo_wr_ptr_q <=
                    phase_raw_fifo_wr_ptr_q + 1'b1;
            end
            if (phase_raw_fifo_backing_pop)
                phase_raw_fifo_rd_ptr_q <=
                    phase_raw_fifo_rd_ptr_q + 1'b1;
            unique case ({phase_raw_fifo_backing_push,
                          phase_raw_fifo_backing_pop})
                2'b10: phase_raw_fifo_count_q <=
                    phase_raw_fifo_count_q + 1'b1;
                2'b01: phase_raw_fifo_count_q <=
                    phase_raw_fifo_count_q - 1'b1;
                default: phase_raw_fifo_count_q <=
                    phase_raw_fifo_count_q;
            endcase

            // W0: accept one full-record write command per cycle.  A G4
            // generation command carries its own immutable geometry/base;
            // normal load/batch traffic retains the configured geometry.
            write_cmd_valid_q <= load_fire || batch_write_fire ||
                                 generation_write_fire;
            if (load_fire || batch_write_fire || generation_write_fire) begin
                write_cmd_is_batch_q <= batch_write_fire;
                write_cmd_is_generation_q <= generation_write_fire;
                write_cmd_offset_q <= generation_write_fire ?
                    21'(generation_write_row) - 21'(generation_write_row_base) :
                    (batch_write_fire ?
                     21'(batch_write_row) - 21'(stored_row_base_q) :
                     21'(load_row) - 21'(stored_row_base_q));
                write_cmd_row_q <= generation_write_fire ?
                    generation_write_row :
                    (batch_write_fire ? batch_write_row : load_row);
                write_cmd_column_q <= generation_write_fire ?
                    generation_write_column :
                    (batch_write_fire ? batch_write_column : load_column);
                write_cmd_channel_tile_q <=
                    (generation_write_fire || batch_write_fire) ?
                    CHANNEL_W'(channel_tile24(
                        generation_write_fire ?
                        generation_write_channel_base :
                        batch_write_channel_base)) : load_channel_tile;
                write_cmd_channel_base_q <= generation_write_fire ?
                    generation_write_channel_base :
                    (batch_write_fire ? batch_write_channel_base : '0);
                write_cmd_pe_mask_q <= generation_write_fire ?
                    generation_write_pe_mask :
                    (batch_write_fire ? batch_write_pe_mask :
                     {PE_COUNT{1'b1}});
                write_cmd_data_q <= write_accept_data;
                write_cmd_support_pe_mask_q <= generation_write_fire ?
                    generation_write_pe_mask :
                    (batch_write_fire ? batch_write_pe_mask :
                     support_mask_for_p24_tile(
                         input_channels_q, integer'(load_channel_tile)));
                write_cmd_support_epoch_q <= support_build_target_epoch;
                write_cmd_support_generation_q <=
                    support_build_target_generation;
                write_cmd_support_slot_q <= support_build_target_slot;
                write_cmd_support_sequence_q <=
                    support_build_target_sequence;
                write_cmd_row_base_q <= generation_write_fire ?
                    generation_write_row_base : stored_row_base_q;
                write_cmd_row_count_q <= generation_write_fire ?
                    generation_write_row_count : stored_row_count_q;
                write_cmd_width_q <= generation_write_fire ?
                    generation_write_width : input_w_q;
                write_cmd_channels_q <= generation_write_fire ?
                    generation_write_channels : input_channels_q;
                write_cmd_records_per_pixel_q <= generation_write_fire ?
                    ((ENABLE_GENERATION_GEOMETRY_PREDECODE != 0) ?
                     gen_records_per_pixel_pre_q :
                     records_for_channels24(generation_write_channels)) :
                    records_per_pixel_q;
                write_cmd_row_blocks_q <= generation_write_fire ?
                    ((ENABLE_GENERATION_GEOMETRY_PREDECODE != 0) ?
                     gen_row_blocks_pre_q :
                     row_blocks_for_profile(generation_write_width,
                                            generation_write_channels)) :
                    row_blocks_q;
                write_cmd_bank_addr_base_q <= generation_write_fire ?
                    generation_write_bank_addr_base : bank_addr_base_q;
            end

`ifdef V5_SIM_ASSERTS
            if (write_cmd_valid_q && write_cmd_row_product !==
                21'((write_cmd_row_q - write_cmd_row_base_q) * write_cmd_row_blocks_q))
                $fatal(1,"CONV_ROW_PRODUCT_ALIGNMENT");
`endif
            // W1: register independent bounded column and row terms.
            write_calc_valid_q <= write_cmd_valid_q;
            if (write_cmd_valid_q) begin
                write_calc_coordinates_ok_q <=
                    write_cmd_coordinates_ok;
                write_calc_is_batch_q <= write_cmd_is_batch_q;
                write_calc_is_generation_q <=
                    write_cmd_is_generation_q;
                write_calc_within_q <= write_cmd_within;
                write_calc_row_product_q <= write_cmd_row_product;
                write_calc_addr_overflow_q <=
                    (write_cmd_addr_based_raw >= 22'(2 * BANK_DEPTH));
                write_calc_row_skew_q <= write_cmd_row_skew;
                write_calc_bank_addr_base_q <=
                    write_cmd_bank_addr_base_q;
                write_calc_row_q <= write_cmd_row_q;
                write_calc_column_q <= write_cmd_column_q;
                write_calc_channel_tile_q <= write_cmd_channel_tile_q;
                write_calc_channel_base_q <= write_cmd_channel_base_q;
                write_calc_record_occupancy_q <=
                    masked_record_occupancy(
                        write_cmd_data_q, write_cmd_support_pe_mask_q);
                if (!write_cmd_is_generation_q && !write_cmd_is_batch_q)
                    write_calc_channel_base_q <=
                        CHANNEL_W'(write_cmd_channel_tile_q * PE_COUNT);
                write_calc_support_pe_mask_q <=
                    write_cmd_support_pe_mask_q;
                write_calc_support_epoch_q <= write_cmd_support_epoch_q;
                write_calc_support_generation_q <=
                    write_cmd_support_generation_q;
                write_calc_support_slot_q <= write_cmd_support_slot_q;
                write_calc_support_sequence_q <=
                    write_cmd_support_sequence_q;
            end

            // W2: physical bank/address command.  Invalid commands retire as
            // a fault and never assert a RAMB36 write enable.
            write_commit_valid_q <= write_calc_valid_q &&
                write_calc_coordinates_ok_q &&
                (write_calc_selected_addr_based < BANK_DEPTH);
            write_commit_is_generation_q <= write_calc_valid_q &&
                                            write_calc_is_generation_q;
            write_commit_is_batch_q <= write_calc_valid_q &&
                                       write_calc_is_batch_q;
            if (write_calc_valid_q) begin
                write_commit_bank_q <= write_calc_selected_bank;
                write_commit_addr_q <=
                    BANK_ADDR_W'(write_calc_selected_addr_based);
                write_commit_row_q <= write_calc_row_q;
                write_commit_column_q <= write_calc_column_q;
                write_commit_channel_base_q <= write_calc_channel_base_q;
                write_commit_support_pe_mask_q <=
                    write_calc_support_pe_mask_q;
                write_commit_support_epoch_q <=
                    write_calc_support_epoch_q;
                write_commit_support_generation_q <=
                    write_calc_support_generation_q;
                write_commit_support_slot_q <= write_calc_support_slot_q;
                write_commit_support_sequence_q <=
                    write_calc_support_sequence_q;
                if (!write_calc_coordinates_ok_q ||
                    write_calc_addr_overflow_q)
                    fault_q <= 1'b1;
            end

            if (load_fire)
                loaded_records <= loaded_records + 64'd1;
            if (batch_write_fire) begin
                batch_writes <= batch_writes + 64'd1;
                if (batch_write_pe_mask != {PE_COUNT{1'b1}})
                    batch_tail_writes <= batch_tail_writes + 64'd1;
            end

            if (response_stage_ready) begin
                rsp_valid_q <= response_token_valid;
                if (response_token_valid) begin
                    rsp_position_q <= winograd_f23_q ? factor_position_q : slot_position_q;
                    rsp_group_q <= winograd_f23_q ? factor_group_q : slot_group_q;
                    rsp_depthwise_q <= winograd_f23_q ? 1'b0 : slot_depthwise_q;
                    rsp_last_q <= (winograd_f23_q ? factor_last_q : slot_last_q) && !assembled_more;
                    rsp_saved_last_q <= winograd_f23_q ? factor_last_q : slot_last_q;
                    rsp_spike_q <= winograd_f23_q ? '0 : assembled_spike;
                    rsp_winograd_component_q <= winograd_f23_q ?
                        {assembled_more,factor_component_q} : 5'd0;
                    rsp_lane_valid_q <= winograd_f23_q ? factor_lane_valid_q : assembled_lane_valid;
                    rsp_dw_valid_q <= winograd_f23_q ? '0 : assembled_dw_valid;
                end
            end

            if (rsp_valid_q && response_ingress_ready && rsp_winograd_component_q[4]) begin
                rsp_valid_q<=1'b1;
                rsp_winograd_component_q[4]<=1'b0;
                rsp_last_q<=rsp_saved_last_q;
            end

            if (slot_stage_ready) begin
                slot_pending_q <= bank_pending_q;
                if (bank_pending_q) begin
                    slot_position_q <= bank_position_q;
                    slot_group_q <= bank_group_q;
                    slot_winograd_component_q <= bank_winograd_component_c;
                    slot_vertical_component_q <= bank_vertical_component_c;
                    slot_vertical_sub_lo_q <= bank_vertical_sub_lo_c;
                    slot_vertical_sub_hi_q <= bank_vertical_sub_hi_c;
                    slot_depthwise_q <= bank_depthwise_q;
                    slot_dw_rotation_origin_q <= bank_dw_rotation_origin;
                    slot_last_q <= bank_last_q;
                    for (seq_lane_index = 0;
                         seq_lane_index < DENSE_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        slot_dense_map_valid_q[seq_lane_index] <=
                            bank_dense_map_valid_q[seq_lane_index];
                        slot_dense_map_slot_q[seq_lane_index] <=
                            bank_dense_map_slot_q[seq_lane_index];
                        slot_dense_map_lane_q[seq_lane_index] <=
                            bank_dense_map_lane_q[seq_lane_index];
                    end
                    for (seq_lane_index = 0;
                         seq_lane_index < DW_TAP_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        slot_dw_tap_valid_q[seq_lane_index] <=
                            bank_dw_tap_valid_q[seq_lane_index];
                        slot_dw_tap_slot_q[seq_lane_index] <=
                            bank_dw_tap_slot_q[seq_lane_index];
                    end
                    for (seq_lane_index = 0;
                         seq_lane_index < BANK_READ_SLOTS;
                         seq_lane_index = seq_lane_index + 1)
                        slot_record_data_q[seq_lane_index] <=
                            bank_rd_data[seq_lane_index];
                end
            end

            if (bank_stage_ready) begin
                bank_pending_q <= read_pending_q;
                if (read_pending_q) begin
                    bank_position_q <= pending_position_q;
                    bank_group_q <= pending_group_q;
                    bank_depthwise_q <= pending_depthwise_q;
                    bank_last_q <= pending_last_q;
                    for (seq_lane_index = 0;
                         seq_lane_index < DENSE_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        bank_dense_map_valid_q[seq_lane_index] <=
                            dense_map_valid_q[seq_lane_index];
                        bank_dense_map_slot_q[seq_lane_index] <=
                            dense_map_slot_q[seq_lane_index];
                        bank_dense_map_lane_q[seq_lane_index] <=
                            dense_map_lane_q[seq_lane_index];
                    end
                    for (seq_lane_index = 0;
                         seq_lane_index < DW_TAP_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        bank_dw_tap_valid_q[seq_lane_index] <=
                            dw_tap_valid_q[seq_lane_index];
                        bank_dw_tap_slot_q[seq_lane_index] <=
                            dw_tap_slot_q[seq_lane_index];
                    end
                end
            end

            if (read_stage_ready) begin
                read_pending_q <= plan_valid_q;
                if (plan_valid_q) begin
                    pending_position_q <= plan_position_q;
                    pending_group_q <= plan_group_q;
                    pending_depthwise_q <= plan_depthwise_q;
                    pending_last_q <= plan_last_q;
                    for (seq_lane_index = 0;
                         seq_lane_index < DENSE_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        dense_map_valid_q[seq_lane_index] <=
                            plan_dense_map_valid_q[seq_lane_index];
                        dense_map_slot_q[seq_lane_index] <=
                            plan_dense_map_slot_q[seq_lane_index];
                        dense_map_lane_q[seq_lane_index] <=
                            plan_dense_map_lane_q[seq_lane_index];
                    end
                    for (seq_lane_index = 0;
                         seq_lane_index < DW_TAP_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        dw_tap_valid_q[seq_lane_index] <=
                            plan_dw_tap_valid_q[seq_lane_index];
                        dw_tap_slot_q[seq_lane_index] <=
                            plan_dw_tap_slot_q[seq_lane_index];
                    end
                end
            end

            if (plan_stage_ready) begin
                plan_valid_q <= geometry_valid_q;
                if (geometry_valid_q) begin
                    plan_position_q <= geometry_position_q;
                    plan_group_q <= geometry_group_q;
                    plan_depthwise_q <= geometry_depthwise_q;
                    plan_last_q <= geometry_last_q;
                    plan_read_count_q <= bank_request_read_count;
                    plan_address_fault_q <= geometry_address_fault_q;
                    plan_bank_conflict_q <= bank_request_conflict;
                    for (seq_lane_index = 0;
                         seq_lane_index < DENSE_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        plan_dense_map_valid_q[seq_lane_index] <=
                            bank_request_dense_valid[seq_lane_index];
                        plan_dense_map_slot_q[seq_lane_index] <=
                            bank_request_dense_slot[seq_lane_index];
                        plan_dense_map_lane_q[seq_lane_index] <=
                            bank_request_dense_lane[seq_lane_index];
                    end
                    for (seq_lane_index = 0;
                         seq_lane_index < DW_TAP_MAPS;
                         seq_lane_index = seq_lane_index + 1) begin
                        plan_dw_tap_valid_q[seq_lane_index] <=
                            bank_request_dw_tap_valid[seq_lane_index];
                        plan_dw_tap_slot_q[seq_lane_index] <=
                            bank_request_dw_tap_slot[seq_lane_index];
                    end
                    for (seq_lane_index = 0;
                         seq_lane_index < BANK_READ_SLOTS;
                         seq_lane_index = seq_lane_index + 1) begin
                        plan_slot_valid_q[seq_lane_index] <=
                            bank_request_slot_valid[seq_lane_index];
                    end
                end
            end

            if (geometry_stage_ready) begin
                geometry_valid_q <= record_plan_valid_q;
                if (record_plan_valid_q) begin
                    geometry_position_q <= record_plan_position_q;
                    geometry_group_q <= record_plan_group_q;
                    geometry_depthwise_q <= record_plan_depthwise_q;
                    geometry_last_q <= record_plan_last_q;
                    geometry_read_count_q <= record_plan_read_count_q;
                    geometry_address_fault_q <=
                        |record_plan_address_fault_vec_q;
                end
                for (seq_lane_index = 0;
                     seq_lane_index < DENSE_MAPS;
                     seq_lane_index = seq_lane_index + 1) begin
                    geometry_dense_map_valid_q[seq_lane_index] <=
                        request_dense_valid[seq_lane_index];
                    geometry_dense_map_lane_q[seq_lane_index] <=
                        request_dense_lane[seq_lane_index];
                end
                for (seq_lane_index = 0;
                     seq_lane_index < MAX_REQUEST_RECORDS;
                     seq_lane_index = seq_lane_index + 1) begin
                    geometry_record_valid_q[seq_lane_index] <=
                        record_plan_record_valid_q[seq_lane_index];
                    geometry_record_bank_q[seq_lane_index] <=
                        record_plan_record_bank_q[seq_lane_index];
                    geometry_record_addr_q[seq_lane_index] <=
                        record_plan_record_addr_q[seq_lane_index];
                end
            end

            if (record_plan_stage_ready) begin
                record_plan_valid_q <= record_decode_valid_q;
                if (record_decode_valid_q) begin
                    record_plan_position_q <= record_decode_position_q;
                    record_plan_group_q <= record_decode_group_q;
                    record_plan_depthwise_q <= record_decode_depthwise_q;
                    record_plan_last_q <= record_decode_last_q;
                    record_plan_read_count_q <= request_record_count;
                end
                // Payload follows the record-plan valid token.  Updating on
                // every ready cycle writes zero for an invalid token while a
                // blocked stage retains the complete vector unchanged.
                record_plan_address_fault_vec_q <=
                    request_address_fault_vec;
                for (seq_lane_index = 0;
                     seq_lane_index < MAX_REQUEST_RECORDS;
                     seq_lane_index = seq_lane_index + 1) begin
                    record_plan_record_valid_q[seq_lane_index] <=
                        request_slot_valid[seq_lane_index];
                    record_plan_record_bank_q[seq_lane_index] <=
                        request_slot_bank[seq_lane_index];
                    record_plan_record_addr_q[seq_lane_index] <=
                        request_slot_addr[seq_lane_index];
                end
            end

            if (record_decode_stage_ready) begin
                record_decode_valid_q <= tap_decode_valid_q;
                if (tap_decode_valid_q) begin
                    record_decode_position_q <= tap_decode_position_q;
                    record_decode_group_q <= tap_decode_group_q;
                    record_decode_depthwise_q <= tap_decode_depthwise_q;
                    record_decode_last_q <= tap_decode_last_q;
                end
                for (seq_lane_index = 0;
                     seq_lane_index < MAX_REQUEST_RECORDS;
                     seq_lane_index = seq_lane_index + 1) begin
                    record_decode_slot_valid_q[seq_lane_index] <=
                        request_decode_slot_valid[seq_lane_index];
                    record_decode_slot_kh_q[seq_lane_index] <=
                        request_decode_slot_kh[seq_lane_index];
                    record_decode_slot_within_q[seq_lane_index] <=
                        request_decode_slot_within[seq_lane_index];
                end
                for (seq_lane_index = 0; seq_lane_index < 7;
                     seq_lane_index = seq_lane_index + 1) begin
                    record_decode_row_resident_q[seq_lane_index] <=
                        tap_decode_row_resident_q[seq_lane_index];
                    record_decode_row_base_q[seq_lane_index] <=
                        decode_row_base_normalized[seq_lane_index];
                    record_decode_row_minus_depth_q[seq_lane_index] <=
                        $signed({1'b0,decode_row_base_normalized[seq_lane_index]}) -
                        (BANK_ADDR_W+1)'(BANK_DEPTH);
                    record_decode_row_skew_q[seq_lane_index] <=
                        tap_decode_row_skew_q[seq_lane_index];
                end
            end

            if (tap_decode_stage_ready) begin
                tap_decode_valid_q <= row_valid_q;
                if (row_valid_q) begin
                    tap_decode_position_q <= row_position_q;
                    tap_decode_group_q <= row_group_q;
                    tap_decode_depthwise_q <= row_depthwise_q;
                    tap_decode_last_q <= row_last_q;
                    tap_decode_input_col_base_q <=
                        request_tap_input_col_base;
                    tap_decode_column_record_base_q <=
                        request_tap_column_record_base;
                end
                for (seq_lane_index = 0;
                     seq_lane_index < MAX_REQUEST_RECORDS;
                     seq_lane_index = seq_lane_index + 1) begin
                    tap_decode_slot_valid_q[seq_lane_index] <=
                        request_tap_slot_valid[seq_lane_index];
                    tap_decode_slot_kh_q[seq_lane_index] <=
                        request_tap_slot_kh[seq_lane_index];
                    tap_decode_slot_kw_q[seq_lane_index] <=
                        request_tap_slot_kw[seq_lane_index];
                    tap_decode_slot_channel_tile_q[seq_lane_index] <=
                        request_tap_slot_channel_tile[seq_lane_index];
                end
                for (seq_lane_index = 0; seq_lane_index < 7;
                     seq_lane_index = seq_lane_index + 1) begin
                    tap_decode_row_resident_q[seq_lane_index] <=
                        row_resident_q[seq_lane_index];
                    tap_decode_row_base_q[seq_lane_index] <=
                        row_base_q[seq_lane_index];
                    tap_decode_row_skew_q[seq_lane_index] <=
                        row_skew_q[seq_lane_index];
                end
            end

            if (row_stage_ready) begin
                row_valid_q <= row_coordinate_valid_q;
                if (row_coordinate_valid_q) begin
                    row_position_q <= row_coordinate_position_q;
                    row_group_q <= row_coordinate_group_q;
                    row_group_dm3_q <= rgb_group_divmod3(row_coordinate_group_q);
                    row_is_last_quad_q <= (row_coordinate_position_q == (position_count_q - 4));
                    row_output_col_q <= row_coordinate_output_col_q;
                    row_depthwise_q <= row_coordinate_depthwise_q;
                    row_last_q <= row_coordinate_last_q;
                    for (seq_lane_index = 0; seq_lane_index < 7;
                         seq_lane_index = seq_lane_index + 1) begin
                        row_input_row_q[seq_lane_index] <=
                            window_input_row[seq_lane_index];
                        row_in_image_q[seq_lane_index] <=
                            window_row_in_image[seq_lane_index];
                        row_resident_q[seq_lane_index] <=
                            window_row_resident[seq_lane_index];
                        row_skew_q[seq_lane_index] <=
                            window_row_skew[seq_lane_index];
                    end
                end
            end

            if (row_coordinate_stage_ready) begin
                row_coordinate_valid_q <= context_valid_q;
                if (context_valid_q) begin
                    row_coordinate_position_q <= context_position_q;
                    row_coordinate_group_q <= context_group_q;
                    row_coordinate_output_col_q <= context_output_col_q;
                    row_coordinate_depthwise_q <= context_depthwise_q;
                    row_coordinate_last_q <= context_last_q;
                    row_coordinate_local_row_q <= coordinate_local_row;
                    for (seq_lane_index = 0; seq_lane_index < 7;
                         seq_lane_index = seq_lane_index + 1) begin
                        row_coordinate_input_row_q[seq_lane_index] <=
                            coordinate_input_row[seq_lane_index];
                        row_coordinate_in_image_q[seq_lane_index] <=
                            coordinate_row_in_image[seq_lane_index];
                        row_coordinate_resident_q[seq_lane_index] <=
                            coordinate_row_resident[seq_lane_index];
                        row_coordinate_skew_q[seq_lane_index] <=
                            coordinate_row_skew[seq_lane_index];
                    end
                end
            end

            if (context_stage_ready) begin
                context_valid_q <= (!dw25_mode && !replay_pairs && req_fire) || prefill_fire;
            end

            if(dw25_mode) begin
                physical_reads <= physical_reads + dw25_read_count;
                if(dw25_read_count > max_parallel_reads) max_parallel_reads <= dw25_read_count;
            end
            if (plan_fire) begin
                physical_reads <= physical_reads + plan_read_count_q;
                if (plan_read_count_q > max_parallel_reads)
                    max_parallel_reads <= plan_read_count_q;
                if (plan_bank_conflict_q || plan_address_fault_q ||
                    (plan_read_count_q > MAX_REQUEST_RECORDS)) begin
                    fault_q <= 1'b1;
                    if (plan_bank_conflict_q)
                        bank_conflicts <= bank_conflicts + 64'd1;
                end
            end

`ifdef V5_SIM_ASSERTS
            // synthesis translate_off
            if (configured_q && row_valid_q) begin
                if (row_group_dm3_q !== rgb_group_divmod3(row_group_q))
                    $fatal(1, "PROVIDER_ROW_GROUP_DM3_DRIFT");
                if (winograd_2d_q &&
                    (row_is_last_quad_q !== (row_position_q == (position_count_q - 4))))
                    $fatal(1, "PROVIDER_ROW_LAST_QUAD_DRIFT");
            end
            // synthesis translate_on
`endif
            if (req_fire) begin
                accepted_requests <= accepted_requests + 64'd1;
                if (previous_req_fire_q)
                    accepted_ii1_pairs <= accepted_ii1_pairs + 64'd1;

                if ((req_position == position_count_q - request_position_step) &&
                    (req_group == group_count_q - 1'b1)) begin
                    all_requests_accepted_q <= 1'b1;
                end else if (req_group == group_count_q - 1'b1) begin
                    expected_group_q <= '0;
                    expected_position_q <= expected_position_q +
                        (replay_pairs ? POS_W'(8) : POS_W'(request_position_step));
                    if (expected_output_col_q == output_w_q -
                        (winograd_2d_q ? 16'd2 : 16'(request_position_step))) begin
                        expected_output_col_q <= '0;
                        expected_output_row_q <= expected_output_row_q + (winograd_2d_q ? 16'd2 : 16'd1);
                    end else begin
                        expected_output_col_q <= expected_output_col_q +
                            (winograd_2d_q ? 16'd2 : 16'(request_position_step));
                    end
                end else begin
                    expected_group_q <= req_group + 1'b1;
                end
            end
            previous_req_fire_q <= req_fire;

            if (rsp_valid && !rsp_ready)
                response_backpressure_cycles <=
                    response_backpressure_cycles + 64'd1;
            if (rsp_fire) begin
                retired_responses <= retired_responses + 64'd1;
                if (response_head_last) begin
                    configured_q <= 1'b0;
                    all_requests_accepted_q <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    integer sim_dw_identity_pe;
    integer sim_payload_index;
    logic [BANK_COUNT*72-1:0] sim_bank_rd_data_flat;

    always_comb begin : simulation_bank_data_flatten
        for (integer sim_bank_index = 0;
             sim_bank_index < BANK_COUNT;
             sim_bank_index = sim_bank_index + 1)
            sim_bank_rd_data_flat[sim_bank_index*72 +: 72] =
                bank_rd_data[sim_bank_index];
    end

    initial begin
        if ((ENABLE_WINOGRAD_F23 != 0) && (ENABLE_WINOGRAD_F23 != 1))
            $fatal(1, "P24_CONV_BANKED_WINOGRAD_PARAMETER");
        if ((DW_TAPS_PER_PE != 2) && (DW_TAPS_PER_PE != 4) &&
            (DW_TAPS_PER_PE != 8) && (DW_TAPS_PER_PE != 16) && (DW_TAPS_PER_PE != 25))
            $fatal(1, "P24_CONV_BANKED_DW_TAPS_PARAMETER");
        if ((DW_TAPS_PER_PE != 25) && (DW_TAPS_PER_PE > MAX_REQUEST_RECORDS))
            $fatal(1, "P24_CONV_BANKED_DW_TAPS_READ_BOUND");
        if (PE_COUNT > 24)
            $fatal(1, "P24_CONV_BANKED_DW_RECORD_LANE_BOUND");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24_CONV_BANKED_PHASE_MORPH_PARAMETER");
        if ((ENABLE_VERSIONED_GENERATION_WRITE != 0) &&
            (ENABLE_VERSIONED_GENERATION_WRITE != 1))
            $fatal(1,
                "P24_CONV_BANKED_VERSIONED_GENERATION_PARAMETER");
        if ((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24_CONV_BANKED_EXACT_SUPPORT_PARAMETER");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "P24_CONV_BANKED_COVERSION_SUPPORT_PARAMETER");
        if ((ENABLE_LEGACY_OCCUPANCY_SCANNER != 0) &&
            (ENABLE_LEGACY_OCCUPANCY_SCANNER != 1))
            $fatal(1, "P24_CONV_BANKED_LEGACY_OCCUPANCY_PARAMETER");
        if ((1 << GROUP_MASK_FIFO_PTR_W) != GROUP_MASK_FIFO_DEPTH)
            $fatal(1, "P24_CONV_BANKED_GROUP_MASK_FIFO_PARAMETER");
    end

    property p_bank_data_output_freeze;
        @(posedge clk) disable iff (!rst_n || clear)
            !bank_stage_ready |=> $stable(sim_bank_rd_data_flat);
    endproperty
    assert property (p_bank_data_output_freeze)
        else $fatal(1, "P24_CONV_BANKED_DATA_OUTPUT_CE_STABILITY");

    property p_phase_raw_response_stable;
        @(posedge clk) disable iff (!rst_n || clear)
            phase_raw_rd_rsp_valid && !phase_raw_rd_rsp_ready
            |=> phase_raw_rd_rsp_valid &&
                $stable(phase_raw_rd_rsp_tag) &&
                $stable(phase_raw_rd_rsp_data);
    endproperty
    assert property (p_phase_raw_response_stable)
        else $fatal(1, "P24_CONV_BANKED_PHASE_RAW_RESPONSE_STABILITY");

    always_ff @(posedge clk) begin
        if (rst_n && !clear && write_commit_valid_q &&
            $isunknown(write_commit_data_q))
            $fatal(1, "P24_CONV_BANKED_WRITE_COMMIT_PAYLOAD_UNKNOWN");
        if (rst_n && !clear && phase_raw_rsp_head_valid_q &&
            $isunknown(phase_raw_rsp_head_q))
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_HEAD_UNKNOWN");
        if (rst_n && !clear &&
            (phase_raw_wr_payload_capture !== phase_raw_wr_fire))
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_PAYLOAD_FIRE_MISMATCH");
        if (rst_n && !clear && phase_raw_wr_cmd_valid_q &&
            $isunknown(phase_raw_wr_cmd_data_q))
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_PAYLOAD_UNKNOWN");
        if (rst_n && !clear && rsp_valid_q &&
            $isunknown(rsp_dw_spike_q))
            $fatal(1, "P24_CONV_BANKED_RSP_DW_PAYLOAD_UNKNOWN");
        if (rst_n && !clear && plan_valid_q)
            for (sim_payload_index = 0;
                 sim_payload_index < BANK_READ_SLOTS;
                 sim_payload_index = sim_payload_index + 1)
                if (plan_slot_valid_q[sim_payload_index] &&
                    $isunknown(plan_slot_addr_q[sim_payload_index]))
                    $fatal(1, "P24_CONV_BANKED_PLAN_ADDR_UNKNOWN");
        if (rst_n && !clear && geometry_valid_q)
            for (sim_payload_index = 0;
                 sim_payload_index < DENSE_MAPS;
                 sim_payload_index = sim_payload_index + 1)
                if (geometry_dense_map_valid_q[sim_payload_index] &&
                    $isunknown(
                        geometry_dense_map_record_q[sim_payload_index]))
                    $fatal(1, "P24_CONV_BANKED_GEOMETRY_RECORD_UNKNOWN");
        if (rst_n && !clear && row_valid_q)
            for (sim_payload_index = 0; sim_payload_index < 7;
                 sim_payload_index = sim_payload_index + 1)
                if (row_resident_q[sim_payload_index] &&
                    $isunknown(row_base_q[sim_payload_index]))
                    $fatal(1, "P24_CONV_BANKED_ROW_BASE_UNKNOWN");

        if (rst_n && !clear &&
            (support_ordinary_w2_commit || support_g4_w2_commit) &&
            !$onehot(bank_wr_en))
            $fatal(1, "P94_W2_NOT_SAME_EDGE_AS_SINGLE_RAM_WRITE");
        if (rst_n && !clear && phase_raw_fifo_backing_push &&
            (phase_raw_fifo_count_q == PHASE_RAW_FIFO_DEPTH) &&
            !phase_raw_fifo_backing_pop)
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_FIFO_OVERFLOW");
        if (rst_n && !clear && !phase_raw_rsp_head_valid_q &&
            (phase_raw_fifo_count_q != 0))
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_HEAD_INVARIANT");
        if (rst_n && !clear &&
            (phase_raw_reserved_slots > PHASE_RAW_FIFO_DEPTH))
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_CREDIT_OVERFLOW");
        if (rst_n && !clear && phase_raw_rd_req_fire && plan_fire)
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_NORMAL_READ_COLLISION");
        if (rst_n && !clear && phase_raw_wr_cmd_valid_q &&
            write_commit_valid_q)
            $fatal(1, "P24_CONV_BANKED_PHASE_RAW_NORMAL_WRITE_COLLISION");
        if (rst_n && !clear && group_mask_fifo_push &&
            (group_mask_fifo_count_q == GROUP_MASK_FIFO_DEPTH) &&
            !group_mask_fifo_pop)
            $fatal(1, "P24_CONV_BANKED_GROUP_MASK_FIFO_OVERFLOW");
        if (rst_n && !clear && group_mask_scan_push &&
            !group_mask_fifo_space)
            $fatal(1, "P24_CONV_BANKED_GROUP_MASK_SLOT_INVARIANT");
        if (rst_n && !clear && (|bank_wr_en) &&
            (group_mask_issue_round || group_mask_read_round_valid_q) &&
            !((ENABLE_EXACT_EVENT_SUPPORT != 0) &&
              write_commit_valid_q && write_commit_is_generation_q))
            $fatal(1, "P24_CONV_BANKED_GROUP_MASK_WRITE_COLLISION");
        if (rst_n && !clear && geometry_valid_q && plan_stage_ready &&
            sim_bank_request_conflict)
            $fatal(1, "P24_CONV_BANKED_READ_CONFLICT_INVARIANT");
        if (rst_n && !clear && plan_fire && plan_read_count_q > MAX_REQUEST_RECORDS)
            $fatal(1, "P24_CONV_BANKED_READ_BOUND");
        if (rst_n && !clear && !bank_stage_ready && plan_fire &&
            read_pending_q)
            $fatal(1, "P24_CONV_BANKED_READ_STAGE_OVERFLOW_WHILE_FROZEN");
        if (rst_n && !clear && configured_q && depthwise_q) begin
            if ((PE_COUNT > 24) || !contiguous_low_mask(pe_mask_q) ||
                (channel_lane24(output_channel_base_q) != 0) ||
                (output_channel_base_q + mask_popcount(pe_mask_q) >
                 input_channels_q))
                $fatal(1, "P24_CONV_BANKED_DW_FIXED_TRANSPOSE_CONTRACT");
            for (sim_dw_identity_pe = 0;
                 sim_dw_identity_pe < PE_COUNT;
                 sim_dw_identity_pe = sim_dw_identity_pe + 1)
                if (pe_mask_q[sim_dw_identity_pe] &&
                    (channel_lane24(
                        output_channel_base_q + sim_dw_identity_pe) !=
                     sim_dw_identity_pe))
                    $fatal(1,
                        "P24_CONV_BANKED_DW_FIXED_TRANSPOSE_IDENTITY");
        end
        if (rst_n && !clear && batch_write_fire &&
            channel_lane24(batch_write_channel_base) != 0)
            $fatal(1, "P24_CONV_BANKED_BATCH_ALIGNMENT");
        if (rst_n && !clear && ddr_requests != 0)
            $fatal(1, "P24_CONV_BANKED_DDR_REQUEST_NONZERO");
    end
    // synthesis translate_on
`endif
endmodule

`timescale 1ns/1ps
// Exact K7 DW25 window. Native P24 column reads use seven distinct banks;
// protected column credits include physical read commands still in flight.
// Two row-major groups expose 49 taps without duplicating activation BRAM.
module v8_conv_dw25_window #(
    parameter integer TAPS=25,
    parameter integer POS_W=14,
    parameter integer GROUP_W=7,
    parameter integer ADDR_W=11,
    parameter integer BANK_DEPTH=1280,
    parameter integer COL_DEPTH=16,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0
)(
    input logic clk,rst_n,clear,
    input logic start_valid,
    output logic start_ready,
    input logic [15:0] cfg_input_h,cfg_input_w,
    input logic [15:0] cfg_stored_row_base,cfg_stored_row_count,
    input logic [15:0] cfg_output_row_base,cfg_output_h,cfg_output_w,
    input logic [POS_W:0] cfg_position_count,
    input logic [8:0] cfg_input_channels,cfg_output_channel_base,
    input logic [ADDR_W-1:0] cfg_bank_addr_base,
    input logic [23:0] cfg_pe_mask,
    input logic req_valid,
    output logic req_ready,
    input logic [POS_W-1:0] req_position,
    input logic [GROUP_W-1:0] req_group,
    output logic rsp_valid,
    input logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_W-1:0] rsp_group,
    output logic [24*TAPS*3-1:0] rsp_data,
    output logic [24*32-1:0] rsp_mask,
    output logic [48:0] rsp_mask_fields,
    output logic rsp_last,
    output logic busy,done,fault,
    output logic [15:0] bank_rd_en,
    output logic [16*ADDR_W-1:0] bank_rd_addr,
    input logic [16*72-1:0] bank_rd_data,
    output logic [3:0] physical_read_count
);
    localparam integer PTR_W=$clog2(COL_DEPTH);
    localparam integer CNT_W=$clog2(COL_DEPTH+1);
    logic [7:0] input_h_q,input_w_q,stored_base_q,stored_count_q;
    logic [7:0] output_base_q,output_h_q,output_w_q;
    logic [POS_W:0] positions_q;
    logic [2:0] tiles_q,channel_tile_q;
    // Factor 112/56/28 * cfg_output_h = (7 * cfg_output_h) << {4,3,2} so
    // cfg_input_w stays out of the subtractor carry chain and only selects the
    // final 1-bit equality predicate.
    wire [18:0] out_h_times7_c = (19'(cfg_output_h) << 3) - 19'(cfg_output_h);
    wire pos_match_112_c = (32'(cfg_position_count) == {9'd0, out_h_times7_c, 4'b0000});
    wire pos_match_56_c  = (32'(cfg_position_count) == {10'd0, out_h_times7_c, 3'b000});
    wire pos_match_28_c  = (32'(cfg_position_count) == {11'd0, out_h_times7_c, 2'b00});
    logic configured_positions_match_c;
    always_comb begin
        case(cfg_input_w)
            112: configured_positions_match_c = pos_match_112_c;
            56:  configured_positions_match_c = pos_match_56_c;
            28:  configured_positions_match_c = pos_match_28_c;
            default: configured_positions_match_c = (32'(cfg_position_count) == 32'd0);
        endcase
    end
    logic validation_pending_q,configuration_bad_q;
    wire configuration_bad = !((cfg_input_channels==32 && cfg_input_w==112 &&
                         (cfg_input_h==112 || cfg_input_h==23 || cfg_input_h==28 ||
                          cfg_input_h==27 || cfg_input_h==9)) ||
                     (cfg_input_channels==64 && cfg_input_w==56 && cfg_input_h==56) ||
                     (cfg_input_channels==128 && cfg_input_w==28 && cfg_input_h==28)) ||
                    cfg_output_w!=cfg_input_w ||
                    cfg_stored_row_base>cfg_input_h || cfg_stored_row_count>cfg_input_h ||
                    ({1'b0,cfg_stored_row_base}+{1'b0,cfg_stored_row_count}>{1'b0,cfg_input_h}) ||
                    cfg_output_h==0 || cfg_output_row_base+cfg_output_h>cfg_input_h ||
                    !configured_positions_match_c ||
        !((cfg_output_channel_base==0)||(cfg_output_channel_base==24)||
          (cfg_output_channel_base==48)||(cfg_output_channel_base==72)||
          (cfg_output_channel_base==96)||(cfg_output_channel_base==120));
`ifdef V5_SIM_ASSERTS
    logic [31:0] configured_positions_ref_c;
    always_comb begin
        case(cfg_input_w)
            112:configured_positions_ref_c=(32'(cfg_output_h)<<7)-(32'(cfg_output_h)<<4);
            56: configured_positions_ref_c=(32'(cfg_output_h)<<6)-(32'(cfg_output_h)<<3);
            28: configured_positions_ref_c=(32'(cfg_output_h)<<5)-(32'(cfg_output_h)<<2);
            default:configured_positions_ref_c=0;
        endcase
    end
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (configured_positions_match_c !== (32'(cfg_position_count) == configured_positions_ref_c))
            $fatal(1, "DW25_CONFIGURED_POSITIONS_MATCH_DRIFT");
    end
`endif
    // 2026-09-20: strength-reduced column address state. A column advances
    // by the channel-tile count; calculating col*tiles on every request
    // unnecessarily extended the routed address/fault cone to 19 levels.
    logic signed [15:0] column_offset_q,column_seed_q,column_seed;
    always_comb begin
        case(cfg_input_channels)
            32:column_seed=-16'sd6;
            64:column_seed=-16'sd9;
            default:column_seed=-16'sd18;
        endcase
        case(cfg_output_channel_base)
            24:column_seed=column_seed+16'sd1;
            48:column_seed=column_seed+16'sd2;
            72:column_seed=column_seed+16'sd3;
            96:column_seed=column_seed+16'sd4;
            120:column_seed=column_seed+16'sd5;
            default:;
        endcase
    end
    logic [3:0] row_blocks_q;
    logic [ADDR_W-1:0] bank_base_q;
    logic [23:0] pe_mask_q;
    logic [7:0] producer_row_q,producer_col_q;
    logic producer_done_q;
    logic [POS_W-1:0] next_position_q;
    logic next_group_q,all_requests_q;
    logic [7:0] consumer_col_q;
    logic [2:0] seed_q;
    logic window_ready_q;
    // No resets on payload RAM/registers. All accesses have valid ownership.
    (* ram_style="distributed" *) logic [510:0] column_fifo [0:COL_DEPTH-1];
    logic [PTR_W-1:0] write_ptr_q,read_ptr_q;
    logic [CNT_W-1:0] reserved_q,available_q;
    logic [503:0] window_col [0:6];
    logic [6:0] window_valid [0:6];
    // Group zero samples the current first 25 taps and protects the remaining
    // 24 taps. The next cycle can shift the window while group one consumes
    // this local snapshot, including during downstream backpressure.
    logic [24*(49-TAPS)*3-1:0] tail_data_q;
    logic [49-TAPS-1:0] tail_valid_q;
    logic advance_q;
    logic issue_column,pop_column,request_fire,response_space;
    logic [15:0] next_bank_en;
    logic [16*ADDR_W-1:0] next_bank_addr;
    logic [6:0] next_row_valid;
    logic [3:0] next_origin;
    logic command_bad;
    logic cmd_valid_q,ret0_valid_q,ret1_valid_q,ret2_valid_q;
    logic [6:0] cmd_rows_q,ret0_rows_q,ret1_rows_q,ret2_rows_q;
    (* max_fanout = 72 *) logic [3:0] cmd_origin_q,ret0_origin_q,ret1_origin_q;
    // 7 is its own inverse modulo 16. In the permuted bank space the
    // seven rows are consecutive, starting at (7 * origin) mod 16.
    // Each of four residue classes therefore needs at most two words.
    // Predecode in the command return pipe so the data mux remains 4:1.
    wire [3:0] perm_origin = 4'((ret0_origin_q << 3) - ret0_origin_q);
    (* max_fanout = 72 *) logic [1:0] select_group_q [0:7];
    (* max_fanout = 72 *) logic [1:0] select_lane_q [0:3];
    (* shreg_extract = "no" *) logic [8*72-1:0] ret2_rotate_q;
    wire [510:0] head_column=column_fifo[read_ptr_q];
    wire [8*72-1:0] selected_group;
    wire [7*72-1:0] selected_row;
    for(genvar g=0;g<8;g++) begin:g_dw_pair
        localparam integer R=g%4;
        wire [1:0] offset;
        if (R == 3) assign offset = 2'd0;
        else assign offset = (perm_origin[1:0] > 2'(R)) ? 2'd1 : 2'd0;
        always_ff @(posedge clk)
            select_group_q[g] <= perm_origin[3:2] + offset + 2'(g/4);
        wire [71:0] choices [0:3];
        for(genvar k=0;k<4;k++) begin:g_bank
            localparam integer B=((R+4*k)*7)%16;
            assign choices[k]=bank_rd_data[B*72+:72];
        end
        assign selected_group[g*72+:72]=choices[select_group_q[g]];
    end
    for(genvar r=0;r<4;r++) begin:g_dw_lane
        always_ff @(posedge clk)
            select_lane_q[r] <= 2'(r) - ret1_origin_q[1:0];
    end
    for(genvar j=0;j<7;j++) begin:g_dw_row
        wire [71:0] candidates [0:3];
        for(genvar k=0;k<4;k++) begin:g_candidate
            assign candidates[k]=ret2_rotate_q[((j/4)*4+k)*72+:72];
        end
        assign selected_row[j*72+:72]=candidates[select_lane_q[j%4]];
    end
`ifdef V5_SIM_ASSERTS
    // Independent direct-index reference, including inactive rows.
    logic [503:0] expected_row_q;
    always_ff @(posedge clk) begin
        if(ret1_valid_q)
            for(integer r=0;r<7;r++)
                expected_row_q[r*72+:72]<=bank_rd_data[((int'(ret1_origin_q)+r*7)%16)*72+:72];
        if(rst_n && !clear && ret2_valid_q && selected_row!==expected_row_q)
            $fatal(1,"R16Q_DW_BANK_ROTATION_MISMATCH");
    end
`endif
    logic [510:0] returned_column;
    always_comb begin
        returned_column='0;
        returned_column[510:504]=ret2_rows_q;
        // Apply the configuration-stable PE mask once per fetched column.
        // Every new window seeds seven current-generation columns before
        // publishing a response, so inactive PE payload bits remain exactly
        // zero even across a no-clear tile switch with a different tail mask.
        for(integer row=0;row<7;row=row+1)
            for(integer pe=0;pe<24;pe=pe+1)
                if(ret2_rows_q[row] && pe_mask_q[pe])
                    returned_column[row*72+pe*3+:3]=selected_row[row*72+pe*3+:3];
    end
    wire dw25_sync_reset = !rst_n || clear;
    assign start_ready=!dw25_sync_reset && !busy && !fault && !rsp_valid;
    assign response_space=!rsp_valid || rsp_ready;
    assign req_ready=busy && !validation_pending_q && !fault && !all_requests_q && window_ready_q &&
        response_space && (req_position==next_position_q) &&
        (req_group==GROUP_W'(next_group_q)) &&
        (next_group_q || consumer_col_q==output_w_q-1 || available_q!=0);
    assign request_fire=req_valid && req_ready;
    // The seed still consumes seven protected columns. Group-zero acceptance
    // reserves an already available next column; its registered advance pops
    // once on the next edge. Pre-split the 3577-pin window shift CE across 14
    // preserved LUT5 copies (2 logic levels, <=259 FFs/copy) for 300 MHz PnR.
    (* keep = "true" *) wire pop_avail_nz = (available_q != '0);
    (* keep = "true" *) wire pop_win_guard = rst_n && !clear && busy && !validation_pending_q && !fault;
    assign pop_column=busy && !validation_pending_q && !fault && pop_avail_nz &&
        ((!window_ready_q && !all_requests_q) || advance_q);
    // R7 coarse gate (ported from v8_plus R4 candidate 453aebb7).
    // Geometry issue, BRAM return and seven window shifts precede the
    // first accepted request, so protocol and BRAM state stay on clk while
    // the reset-free window/tail/response payload wakes on start or busy.
    wire dw25_payload_clk;
    generate if (ENABLE_R7_COARSE_CLOCK_GATING != 0) begin : g_payload_clock
        (* DONT_TOUCH = "TRUE" *) logic dw25_payload_clk_en_q = 1'b1;
        always_ff @(posedge clk) dw25_payload_clk_en_q <= !rst_n || clear || start_valid || busy;
        (* keep = "true", equivalent_register_removal = "no" *) logic dw25_payload_clk_en_neg_q = 1'b1;
        always_ff @(negedge clk) dw25_payload_clk_en_neg_q <= dw25_payload_clk_en_q;
`ifdef SYNTHESIS
        (* DONT_TOUCH = "TRUE" *)
        BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_dw25_payload (
            .I(clk), .CE(dw25_payload_clk_en_neg_q), .O(dw25_payload_clk)
        );
`elsif R7_SIM_BUFGCE
        assign dw25_payload_clk = clk & dw25_payload_clk_en_neg_q;
`else
        assign dw25_payload_clk = clk;
`endif
`ifdef V5_SIM_ASSERTS
        always_ff @(posedge clk) if (rst_n && !clear && (pop_column || request_fire) && !dw25_payload_clk_en_neg_q)
            $fatal(1,"R7_DW25_PAYLOAD_CLOCK_ASLEEP_ON_REQUEST");
`endif
    end else begin : g_original_payload_clock
        assign dw25_payload_clk = clk;
    end endgenerate
    wire [13:0] window_shift_ce;
    for (genvar wce_i = 0; wce_i < 14; wce_i = wce_i + 1) begin : g_win_shift_ce
`ifdef SYNTHESIS
        (* DONT_TOUCH = "true" *)
        LUT5 #(.INIT(32'h8888_0008)) u_win_shift_lut5 (
            .I0(pop_avail_nz),
            .I1(pop_win_guard),
            .I2(window_ready_q),
            .I3(all_requests_q),
            .I4(advance_q),
            .O(window_shift_ce[wce_i])
        );
`else
        assign window_shift_ce[wce_i] = !dw25_sync_reset && pop_column;
`endif
    end
    for (genvar wc = 0; wc < 7; wc = wc + 1) begin : g_window_col_shift
        wire [503:0] next_win_col = (wc == 6) ? head_column[503:0] : window_col[wc+1];
        wire [6:0]   next_win_val = (wc == 6) ? head_column[510:504] : window_valid[wc+1];
        always_ff @(posedge dw25_payload_clk) begin
            if (window_shift_ce[wc*2]) begin
                window_col[wc][251:0] <= next_win_col[251:0];
                window_valid[wc]      <= next_win_val;
            end
            if (window_shift_ce[wc*2 + 1]) begin
                window_col[wc][503:252] <= next_win_col[503:252];
            end
        end
    end
    assign issue_column=busy && !validation_pending_q && !fault && !producer_done_q &&
        (reserved_q<COL_DEPTH);
    // Seven requests occupy fixed relative banks 0,7,14,5,12,3,10.
    // A common 16x12-bit barrel maps them to physical banks. This avoids
    // seven run-time indexed writes, each inferring a wide priority mux.
    localparam integer COMMAND_W=ADDR_W+1;
    logic [16*COMMAND_W-1:0] relative_commands;
    wire [16*COMMAND_W-1:0] command_rotate[0:4];
    assign command_rotate[0]=relative_commands;
    for(genvar level=0;level<4;level=level+1)begin:g_command_rotate_level
        for(genvar bank=0;bank<16;bank=bank+1)begin:g_command_rotate_bank
            assign command_rotate[level+1][bank*COMMAND_W+:COMMAND_W]=next_origin[level] ?
                command_rotate[level][((bank+16-(1<<level))%16)*COMMAND_W+:COMMAND_W] :
                command_rotate[level][bank*COMMAND_W+:COMMAND_W];
        end
    end
    for(genvar bank=0;bank<16;bank=bank+1)begin:g_native_command
        assign next_bank_en[bank]=command_rotate[4][bank*COMMAND_W+ADDR_W];
        assign next_bank_addr[bank*ADDR_W+:ADDR_W]=command_rotate[4][bank*COMMAND_W+:ADDR_W];
    end
    // Geometry, row address, wrap and bank rotation are independent stages.
    // Reserve a column at geometry issue; each stage owns one credit until
    // the same immutable column reaches the original memory-return pipeline.
    logic geometry_valid_q,address_valid_q,wrap_valid_q;
    logic signed [10:0] geometry_relative_row[0:6];
    logic signed [15:0] geometry_within_q,address_before_q[0:6];
    logic [ADDR_W-1:0] geometry_base_q;
    logic [3:0] geometry_blocks_q,geometry_origin_q,address_origin_q,wrap_origin_q;
    logic [6:0] geometry_rows_q,geometry_bad_q,address_rows_q,address_bad_q,wrap_rows_q;
    logic [16*COMMAND_W-1:0] wrapped_commands_q;
    logic [6:0] geometry_rows,geometry_bad;
    logic signed [10:0] geometry_relative[0:6];
    logic [3:0] geometry_origin;
    always_comb begin:column_geometry
        logic signed [10:0] row0,row,col;
        row0=$signed({1'b0,output_base_q})+$signed({1'b0,producer_row_q})-11'sd3;
        col=$signed({1'b0,producer_col_q})-11'sd3;
        geometry_rows='0;geometry_bad='0;
        geometry_origin=4'(column_offset_q+(row0<<<3)-row0);
        for(integer kh=0;kh<7;kh++)begin
            row=row0+11'(kh);
            geometry_relative[kh]=row-$signed({1'b0,stored_base_q});
            geometry_rows[kh]=col>=0&&col<$signed({1'b0,input_w_q})&&row>=0&&row<$signed({1'b0,input_h_q});
            geometry_bad[kh]=geometry_rows[kh]&&(geometry_relative[kh]<0||geometry_relative[kh]>=$signed({1'b0,stored_count_q}));
        end
    end
    always_ff @(posedge clk)begin
        geometry_within_q<=column_offset_q;geometry_base_q<=bank_base_q;geometry_blocks_q<=row_blocks_q;
        geometry_rows_q<=geometry_rows;geometry_bad_q<=geometry_bad;geometry_origin_q<=geometry_origin;
        address_rows_q<=geometry_rows_q;address_bad_q<=geometry_bad_q;address_origin_q<=geometry_origin_q;
        wrap_rows_q<=address_rows_q;wrap_origin_q<=address_origin_q;
        wrapped_commands_q<='0;
        for(integer kh=0;kh<7;kh++)begin
            geometry_relative_row[kh]<=geometry_relative[kh];
            address_before_q[kh]<=$signed({1'b0,geometry_base_q})+
                (16'(geometry_relative_row[kh])<<<3)+(16'(geometry_relative_row[kh])<<<1)+
                ((geometry_blocks_q==14)?(16'(geometry_relative_row[kh])<<<2):16'(geometry_relative_row[kh]))+
                (geometry_within_q>>>4);
            if(address_rows_q[kh])
                wrapped_commands_q[((kh*7)%16)*COMMAND_W+:COMMAND_W]<=
                    {1'b1,ADDR_W'(address_before_q[kh]>=BANK_DEPTH?address_before_q[kh]-16'(BANK_DEPTH):address_before_q[kh])};
        end
        if(dw25_sync_reset)begin geometry_valid_q<=0;address_valid_q<=0;wrap_valid_q<=0;end
        else begin geometry_valid_q<=issue_column;address_valid_q<=geometry_valid_q;wrap_valid_q<=address_valid_q;end
    end
    always_comb begin
        relative_commands=wrapped_commands_q;next_origin=wrap_origin_q;next_row_valid=wrap_rows_q;
        command_bad=|address_bad_q;
        for(integer kh=0;kh<7;kh++)
            if(address_rows_q[kh]&&(address_before_q[kh]<0||address_before_q[kh]>=2*BANK_DEPTH))command_bad=1;
    end
    always_comb begin
        physical_read_count=0;
        for(integer k=0;k<16;k=k+1)
            physical_read_count=physical_read_count+{3'b0,bank_rd_en[k]};
    end
    always_ff @(posedge dw25_payload_clk) begin
        // Local state only drives this payload CE. It intentionally does not
        // depend on req_valid/req_ready/response_space; group-one stalls leave
        // the snapshot untouched. Invalid seed/reset payload is never read.
        if(!next_group_q) begin
            for(integer lane=0;lane<(49-TAPS);lane=lane+1)begin
                tail_valid_q[lane]<=window_valid[(lane+TAPS)%7][(lane+TAPS)/7];
                for(integer pe=0;pe<24;pe=pe+1)
                    tail_data_q[(pe*(49-TAPS)+lane)*3+:3]<=
                        window_col[(lane+TAPS)%7][((lane+TAPS)/7)*72+pe*3+:3];
            end
        end
    end
    always_ff @(posedge clk) begin
        done<=1'b0;
        if(ret1_valid_q)
            ret2_rotate_q<=selected_group;
        if(dw25_sync_reset) begin
            busy<=0;done<=0;fault<=0;rsp_valid<=0;rsp_last<=0;
            validation_pending_q<=0;configuration_bad_q<=0;
            producer_row_q<=0;producer_col_q<=0;producer_done_q<=0;
            column_offset_q<=0;column_seed_q<=0;
            next_position_q<=0;next_group_q<=0;all_requests_q<=0;
            consumer_col_q<=0;seed_q<=0;window_ready_q<=0;advance_q<=0;
            write_ptr_q<=0;read_ptr_q<=0;reserved_q<=0;available_q<=0;
            cmd_valid_q<=0;ret0_valid_q<=0;ret1_valid_q<=0;ret2_valid_q<=0;bank_rd_en<=0;
        end else begin
            if(validation_pending_q)begin
                validation_pending_q<=0;
                if(configuration_bad_q)fault<=1;
            end
            advance_q<=request_fire && !next_group_q &&
                consumer_col_q!=output_w_q-1;
            cmd_valid_q<=wrap_valid_q;
            bank_rd_en<=wrap_valid_q ? next_bank_en : 16'b0;
            if(address_valid_q && command_bad)fault<=1;
            if(wrap_valid_q)begin
                bank_rd_addr<=next_bank_addr;cmd_rows_q<=next_row_valid;cmd_origin_q<=next_origin;
            end
            if(issue_column) begin
                if(producer_col_q==output_w_q+5) begin
                    producer_col_q<=0;column_offset_q<=column_seed_q;
                    if(producer_row_q==output_h_q-1)producer_done_q<=1;
                    else producer_row_q<=producer_row_q+1'b1;
                end else begin
                    producer_col_q<=producer_col_q+1'b1;
                    column_offset_q<=column_offset_q+$signed({1'b0,tiles_q});
                end
            end
            ret0_valid_q<=cmd_valid_q;ret1_valid_q<=ret0_valid_q;ret2_valid_q<=ret1_valid_q;
            ret0_rows_q<=cmd_rows_q;ret1_rows_q<=ret0_rows_q;ret2_rows_q<=ret1_rows_q;
            ret0_origin_q<=cmd_origin_q;ret1_origin_q<=ret0_origin_q;
            case({issue_column,pop_column})
                2'b10:reserved_q<=reserved_q+1'b1;
                2'b01:reserved_q<=reserved_q-1'b1;
                default:;
            endcase
            case({ret2_valid_q,pop_column})
                2'b10:available_q<=available_q+1'b1;
                2'b01:available_q<=available_q-1'b1;
                default:;
            endcase
            if(ret2_valid_q) begin
                column_fifo[write_ptr_q]<=returned_column;
                write_ptr_q<=write_ptr_q+1'b1;
            end
            if(pop_column) begin
                read_ptr_q<=read_ptr_q+1'b1;
                if(!window_ready_q) begin
                    if(seed_q==6)begin window_ready_q<=1;seed_q<=0;end
                    else seed_q<=seed_q+1'b1;
                end
            end
            if(response_space)rsp_valid<=request_fire;
            if(rsp_valid && rsp_ready && rsp_last)begin busy<=0;done<=1;end
            if(request_fire) begin
                rsp_position<=req_position;rsp_group<=req_group;
                rsp_last<=next_group_q && next_position_q==positions_q-1;
                next_group_q<=!next_group_q;
                if(next_group_q)begin
                    next_position_q<=next_position_q+1'b1;
                    if(next_position_q==positions_q-1)all_requests_q<=1;
                    if(consumer_col_q==output_w_q-1)begin
                        consumer_col_q<=0;window_ready_q<=0;seed_q<=0;
                    end else consumer_col_q<=consumer_col_q+1'b1;
                end
            end
            if(start_valid && start_ready)begin
                busy<=1;producer_done_q<=0;producer_row_q<=0;producer_col_q<=0;
                column_seed_q<=column_seed;column_offset_q<=column_seed;
                next_position_q<=0;next_group_q<=0;all_requests_q<=0;
                consumer_col_q<=0;window_ready_q<=0;seed_q<=0;advance_q<=0;
                read_ptr_q<=0;write_ptr_q<=0;reserved_q<=0;available_q<=0;
                input_h_q<=8'(cfg_input_h);input_w_q<=8'(cfg_input_w);
                stored_base_q<=8'(cfg_stored_row_base);stored_count_q<=8'(cfg_stored_row_count);
                output_base_q<=8'(cfg_output_row_base);output_h_q<=8'(cfg_output_h);
                output_w_q<=8'(cfg_output_w);positions_q<=cfg_position_count;
                pe_mask_q<=cfg_pe_mask;bank_base_q<=cfg_bank_addr_base;
                case(cfg_input_channels)
                    32:begin tiles_q<=2;row_blocks_q<=14;end
                    64:begin tiles_q<=3;row_blocks_q<=11;end
                    128:begin tiles_q<=6;row_blocks_q<=11;end
                    default:begin tiles_q<=0;row_blocks_q<=0;end
                endcase
                // Configuration-only divide. Parent has already checked a
                // native P24 aligned channel base before admitting a request.
                case(cfg_output_channel_base)
                    0:channel_tile_q<=0;24:channel_tile_q<=1;
                    48:channel_tile_q<=2;72:channel_tile_q<=3;
                    96:channel_tile_q<=4;120:channel_tile_q<=5;
                    default:begin channel_tile_q<=0;end
                endcase
                validation_pending_q<=1'b1;
                configuration_bad_q<=configuration_bad;

            end
        end
    end
    // Payload ownership is rsp_valid. Capture whenever the output slot is
    // free, including idle/clear clocks; those values are unobservable while
    // rsp_valid is zero. A stalled valid response is never overwritten.
    // This removes request-order/configuration/clear logic from the wide
    // payload register enable/reset cones. Accepted response cycles and data
    // are unchanged because request_fire implies response_space.
    always_ff @(posedge dw25_payload_clk)begin
        if(response_space)begin
                // Keep the full mask as an independent simulation oracle.
                // Unused full-width logic is trimmed in synthesis.
                rsp_mask_fields[48:25]<=pe_mask_q;
                for(integer t=0;t<25;t++) begin
                    if (!next_group_q)
                        rsp_mask_fields[t]<=window_valid[t%7][t/7];
                    else if(t<24)
                        rsp_mask_fields[t]<=tail_valid_q[t];
                    else rsp_mask_fields[t]<=1'b0;
                end
                rsp_mask<='0;
                for(integer pe=0;pe<24;pe=pe+1)begin
                    for(integer lane=0;lane<TAPS;lane=lane+1)begin
                        if(!next_group_q)begin
                            rsp_data[(pe*TAPS+lane)*3+:3]<=window_col[lane%7][(lane/7)*72+pe*3+:3];
                            rsp_mask[pe*32+lane]<=pe_mask_q[pe] && window_valid[lane%7][lane/7];
                        end else if(lane<(49-TAPS))begin
                            rsp_data[(pe*TAPS+lane)*3+:3]<=tail_data_q[(pe*(49-TAPS)+lane)*3+:3];
                            rsp_mask[pe*32+lane]<=pe_mask_q[pe] && tail_valid_q[lane];
                        end else begin
                            rsp_data[(pe*TAPS+lane)*3+:3]<=0;rsp_mask[pe*32+lane]<=0;
                        end
                    end
                end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if(TAPS!=25 || (COL_DEPTH!=8 && COL_DEPTH!=16) || (BANK_DEPTH!=1280 && BANK_DEPTH!=2048))
            $fatal(1,"DW25_FIXED_STORAGE_CONTRACT");
    end
    assert property(@(posedge clk) disable iff(!rst_n || clear)
        rsp_valid && !rsp_ready |=> rsp_valid &&
        $stable({rsp_position,rsp_group,rsp_data,rsp_mask,rsp_last}));
    assert property(@(posedge clk) disable iff(!rst_n || clear)
        next_group_q && !request_fire |=> $stable({tail_data_q,tail_valid_q}));
    assert property(@(posedge clk) disable iff(!rst_n || clear)
        request_fire && !next_group_q && consumer_col_q!=output_w_q-1
        |=> advance_q);
    always @(posedge clk) if(rst_n && !clear)begin
        if(busy && !validation_pending_q && !fault &&
            $signed(column_offset_q)!=(integer'(producer_col_q)-3)*integer'(tiles_q)+integer'(channel_tile_q))
            $fatal(1,"DW25_COLUMN_OFFSET_RECURRENCE");
        if(advance_q && busy && !fault &&
            (!window_ready_q || !next_group_q || available_q==0 || !pop_column))
            $fatal(1,"DW25_REGISTERED_ADVANCE_OWNERSHIP");
        if(reserved_q>COL_DEPTH || available_q>reserved_q)
            $fatal(1,"DW25_COLUMN_CREDIT_BOUNDS");
        if(integer'(reserved_q)!=integer'(available_q)+
            integer'(geometry_valid_q)+integer'(address_valid_q)+integer'(wrap_valid_q)+
            integer'(cmd_valid_q)+integer'(ret0_valid_q)+integer'(ret1_valid_q)+integer'(ret2_valid_q))
            $fatal(1,"DW25_COLUMN_CREDIT_ACCOUNTING");
        if(ret2_valid_q && available_q==COL_DEPTH)
            $fatal(1,"DW25_COLUMN_OVERWRITE");
        if(rsp_valid && $isunknown({rsp_data,rsp_mask,rsp_position,rsp_group,rsp_last}))
            $fatal(1,"DW25_RESPONSE_UNKNOWN");
    end
    // synthesis translate_on
`endif
endmodule

// One 4096 x 9 simple dual-port RAM per slice, and one partial slice.
// Each word is still written and returned atomically with one read edge.
module v8_f23_right_tile_cache #(parameter integer BITS=228)(
    input wire clk,wr_en,rd_en,
    input wire [11:0] wr_addr,rd_addr,
    input wire [BITS-1:0] wr_data,output wire [BITS-1:0] rd_data);
    for(genvar k=0;k<(BITS+8)/9;k++) begin:g_slice
        localparam integer W=(BITS-k*9<9)?BITS-k*9:9;
        (* ram_style="block",ram_decomp="area",cascade_height=1 *)
        logic [W-1:0] memory [0:4095];
        logic [W-1:0] rd_q;
        always_ff @(posedge clk) begin
            if(wr_en)memory[wr_addr]<=wr_data[k*9+:W];
            if(rd_en)rd_q<=memory[rd_addr];
        end
        assign rd_data[k*9+:W]=rd_q;
    end
endmodule
