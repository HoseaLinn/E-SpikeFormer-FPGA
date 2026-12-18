`timescale 1ns/1ps

// One native 72-bit bank of the production signed12 Conv identity
// store.  A logical P24 record is split over four banks (24 lanes x 12 bits).
// Same-address read/write is explicitly write-first, matching the existing
// signed16 production store's residual replacement semantics.
module v5_p24_conv_q6_identity_signed12_bank72 #(
    parameter integer DEPTH = 6272,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [71:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [71:0] rd_data
);
    (* ram_style = "block", ram_decomp = "power", cascade_height = 1,
       rw_addr_collision = "yes" *)
    logic [71:0] memory [0:DEPTH-1];
    logic [71:0] ram_rd_data_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [3:0] collision_forward_rep_q;
    logic [71:0] collision_data_q;

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[wr_addr] <= wr_data;
        if (rd_en) begin
            ram_rd_data_q <= memory[rd_addr];
            // Hold this response selector across downstream backpressure;
            // only a new physical read may replace it.
            collision_forward_rep_q <= {4{wr_en && (wr_addr == rd_addr)}};
        end

        // Capture forwarding data on the write, not on every read.  A
        // collision necessarily has wr_en asserted on the same edge, so this
        // is write-first equivalent while removing rd_en from the CE of all
        // 72 forwarding-data flops in every physical bank.
        if (wr_en)
            collision_data_q <= wr_data;
    end

    generate
        for (genvar cg = 0; cg < 4; cg++) begin : g_col_mux
            assign rd_data[cg*18 +: 18] =
                collision_forward_rep_q[cg] ?
                collision_data_q[cg*18 +: 18] : ram_rd_data_q[cg*18 +: 18];
        end
    endgenerate
endmodule


// Production-intent dynamic-geometry P24 signed-Q6 identity store using a
// signed12 physical payload.  Its command/response interface, supported Conv
// geometries, write commit delay, read response timing, and write-first
// residual replacement rule match v5_p24_conv_q6_identity_store.
//
// The external datapath remains signed16.  Only valid lanes whose values are
// in [-2048, 2047] may be accepted.  An in-geometry write carrying any valid
// lane outside that range is rejected, raises sticky fault, and increments
// range_rejections.  It is never truncated into the signed12 memory.
module v5_p24_conv_q6_identity_store_signed12 #(
    parameter integer PE_COUNT = 24,
    parameter integer Q6_W = 16,
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    parameter integer MAX_POSITIONS = 3136,
    parameter integer MAX_CHANNELS = 64,
    parameter integer MAX_RECORDS = 6272,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer TILE_W = 2,
    parameter integer RECORD_ADDR_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS),
    parameter integer RECORD_COUNT_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS + 1),
    parameter bit USE_DEDICATED_ID_CLEAR = 1'b0,
    parameter bit FRAME_BEGIN_NO_CONCURRENT_WR = 1'b0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  tri0  clear_id_dedicated,

    input  logic frame_begin_valid,
    output logic frame_begin_ready,
    input  logic [POSITION_COUNT_W-1:0] frame_position_count,
    input  logic [CHANNEL_W-1:0] frame_channel_count,
    input  logic [RECORD_COUNT_W-1:0] frame_record_count,

    input  logic wr_valid,
    output logic wr_ready,
    input  logic [POS_W-1:0] wr_position,
    input  logic [TILE_W-1:0] wr_tile,
    input  logic [4:0] wr_valid_lanes,
    input  logic [PE_COUNT*Q6_W-1:0] wr_q6,
    output logic wr_idle,
    output logic wr_cmd_idle,
    output logic wr_commit,

    input  logic rd_req_valid,
    output logic rd_req_ready,
    output logic rd_req_ready_no_phase_arb,
    input  logic [POS_W-1:0] rd_req_position,
    input  logic [TILE_W-1:0] rd_req_tile,
    output logic rd_rsp_valid,
    input  logic rd_rsp_ready,
    output logic [POS_W-1:0] rd_rsp_position,
    output logic [TILE_W-1:0] rd_rsp_tile,
    output logic [PE_COUNT*Q6_W-1:0] rd_rsp_q6,

    output logic configured,
    output logic frame_complete,
    output logic fault,
    output logic [POSITION_COUNT_W-1:0] active_position_count,
    output logic [CHANNEL_W-1:0] active_channel_count,
    output logic [RECORD_COUNT_W-1:0] active_record_count,
    output logic [63:0] accepted_writes,
    output logic [63:0] accepted_reads,
    output logic [63:0] range_rejections,
    // Lease-only raw 288-bit view of the existing four 72-bit banks.  The
    // phase codec stores two 144-bit C16 positions in each physical address.
    input  logic phase_raw_lease_active,
    input  logic phase_raw_wr_valid,
    output logic phase_raw_wr_ready,
    input  logic [RECORD_ADDR_W-1:0] phase_raw_wr_addr,
    input  logic [PE_COUNT*12-1:0] phase_raw_wr_data,
    output logic phase_raw_wr_commit,
    output logic phase_raw_wr_idle,
    input  logic phase_raw_rd_req_valid,
    output logic phase_raw_rd_req_ready,
    input  logic [RECORD_ADDR_W-1:0] phase_raw_rd_req_addr,
    input  logic [13:0] phase_raw_rd_req_tag,
    output logic phase_raw_rd_rsp_valid,
    input  logic phase_raw_rd_rsp_ready,
    output logic [13:0] phase_raw_rd_rsp_tag,
    output logic [PE_COUNT*12-1:0] phase_raw_rd_rsp_data,
    output logic phase_raw_rd_idle
);
    localparam integer STORED_LANE_W = 12;
    localparam integer STORED_W = PE_COUNT * STORED_LANE_W;
    localparam integer BANK_W = 72;
    localparam integer BANKS = STORED_W / BANK_W;
    localparam integer PHASE_RAW_FIFO_DEPTH = 4;
    localparam integer PHASE_RAW_FIFO_W = 2;
    localparam integer NORMAL_RD_FIFO_DEPTH = 4;
    localparam integer NORMAL_RD_FIFO_W = 2;

    logic configured_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic complete_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic next_write_completes_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic fault_q;
    (* extract_enable = "no" *) logic [POSITION_COUNT_W-1:0] position_count_q;
    (* extract_enable = "no" *) logic [CHANNEL_W-1:0] channel_count_q;
    (* extract_enable = "no" *) logic [RECORD_COUNT_W-1:0] record_count_q;
    (* extract_enable = "no" *) logic [TILE_W-1:0] tile_count_q;
    // Keep the infrequent write-count hold mux local to these flops instead of
    // extracting a high-fanout CE driven by the global operator state cone.
    (* extract_reset = "no", extract_enable = "no" *)
    logic [RECORD_COUNT_W-1:0] writes_q;

    logic wr_cmd_valid_q;
    logic [RECORD_ADDR_W-1:0] wr_cmd_addr_q;
    logic [STORED_W-1:0] wr_cmd_q6_q;

    logic rd_pending_q;
    logic [POS_W-1:0] rd_pending_position_q;
    logic [TILE_W-1:0] rd_pending_tile_q;
    logic rd_rsp_valid_q;
    (* ram_style = "registers" *) logic [STORED_W-1:0]
        normal_rd_fifo_data [0:NORMAL_RD_FIFO_DEPTH-1];
    (* ram_style = "registers" *) logic [POS_W-1:0]
        normal_rd_fifo_pos [0:NORMAL_RD_FIFO_DEPTH-1];
    (* ram_style = "registers" *) logic [TILE_W-1:0]
        normal_rd_fifo_tile [0:NORMAL_RD_FIFO_DEPTH-1];
    logic [NORMAL_RD_FIFO_W-1:0] normal_rd_fifo_wr_ptr_q;
    logic [NORMAL_RD_FIFO_W-1:0] normal_rd_fifo_rd_ptr_q;
    (* shreg_extract = "no", max_fanout = 32 *)
    logic [NORMAL_RD_FIFO_W-1:0] normal_rd_fifo_out_ptr_q;
    logic [NORMAL_RD_FIFO_W:0] normal_rd_fifo_count_q;
    logic normal_rd_fifo_nonempty_q;
    logic [NORMAL_RD_FIFO_W:0] normal_rd_reserved_q;
    logic normal_rd_fifo_push;
    logic normal_rd_fifo_pop;
    logic normal_rd_fifo_accept;
    logic [STORED_W-1:0] normal_rd_head_packed_q6;

    logic [TILE_W-1:0] begin_tile_count;
    logic [RECORD_COUNT_W:0] begin_expected_records;
    logic [RECORD_ADDR_W-1:0] wr_addr;
    logic [RECORD_ADDR_W-1:0] rd_addr;
    logic [STORED_W-1:0] packed_wr_q6;
    logic [STORED_W-1:0] packed_rd_q6;
    logic [STORED_W-1:0] packed_rd_q6_normal;
    logic [STORED_W-1:0] packed_rd_q6_phase;
    logic [PE_COUNT*Q6_W-1:0] expanded_rd_q6;
    logic [BANK_W-1:0] bank_rd_data [0:BANKS-1];
    logic phase_raw_active;
    logic phase_raw_wr_cmd_valid_q;
    logic [RECORD_ADDR_W-1:0] phase_raw_wr_cmd_addr_q;
    logic [STORED_W-1:0] phase_raw_wr_cmd_data_q;
    logic phase_raw_wr_fire;
    logic phase_raw_rd_req_fire;
    logic phase_raw_rd_pipe_valid_q;
    logic [13:0] phase_raw_rd_pipe_tag_q;
    (* ram_style = "registers" *) logic [STORED_W-1:0]
        phase_raw_fifo_data [0:PHASE_RAW_FIFO_DEPTH-1];
    (* ram_style = "registers" *) logic [13:0] phase_raw_fifo_tag [0:PHASE_RAW_FIFO_DEPTH-1];
    logic [PHASE_RAW_FIFO_W-1:0] phase_raw_fifo_wr_ptr_q;
    logic [PHASE_RAW_FIFO_W-1:0] phase_raw_fifo_rd_ptr_q;
    logic [PHASE_RAW_FIFO_W:0] phase_raw_fifo_count_q;
    logic phase_raw_fifo_push;
    logic phase_raw_fifo_pop;
    logic phase_raw_fifo_accept;
    logic [PHASE_RAW_FIFO_W:0] phase_raw_reserved_slots;
    logic phase_raw_rd_eligible;
    logic physical_wr_en;
    logic [RECORD_ADDR_W-1:0] physical_wr_addr;
    logic [STORED_W-1:0] physical_wr_data;
    logic physical_rd_issue_valid_q;
    logic physical_rd_issue_phase_q;
    logic [RECORD_ADDR_W-1:0] physical_rd_issue_addr_q;
    // Bank-local physical address payload replicas.  All four capture the
    // same raw request source on the canonical issue edge; none is a delayed
    // copy of physical_rd_issue_addr_q.  Physical preservation keeps each
    // BRAM address route local without adding a controller pipeline stage.
    (* keep = "true", max_fanout = 8,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [RECORD_ADDR_W-1:0] physical_rd_issue_addr_bank0_q;
    (* keep = "true", max_fanout = 8,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [RECORD_ADDR_W-1:0] physical_rd_issue_addr_bank1_q;
    (* keep = "true", max_fanout = 8,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [RECORD_ADDR_W-1:0] physical_rd_issue_addr_bank2_q;
    (* keep = "true", max_fanout = 8,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [RECORD_ADDR_W-1:0] physical_rd_issue_addr_bank3_q;
    logic [RECORD_ADDR_W-1:0]
        physical_rd_issue_addr_by_bank [0:BANKS-1];
    logic [POS_W-1:0] physical_rd_issue_position_q;
    logic [TILE_W-1:0] physical_rd_issue_tile_q;
    logic [13:0] physical_rd_issue_tag_q;
    logic physical_rd_issue_ready;
    logic physical_rd_return_ready;
    logic normal_rd_return_ready;
    logic physical_rd_en;
    logic write_geometry_ok;
    logic write_range_ok;
    logic frame_begin_fire;
    logic wr_fire;
    logic rd_req_fire;
    logic rd_pipeline_ready;

    function automatic [TILE_W-1:0] tiles_for_channels(
        input integer channels
    );
        begin
            unique case (channels)
                16, 24: tiles_for_channels = TILE_W'(1);
                32, 48: tiles_for_channels = TILE_W'(2);
                64:     tiles_for_channels = TILE_W'(3);
                default: tiles_for_channels = '0;
            endcase
        end
    endfunction

    function automatic integer record_base(
        input integer position,
        input integer tile_count
    );
        begin
            unique case (tile_count)
                1: record_base = position;
                2: record_base = position << 1;
                3: record_base = (position << 1) + position;
                default: record_base = 0;
            endcase
        end
    endfunction

    wire wr_ready_clear_c = USE_DEDICATED_ID_CLEAR ? clear_id_dedicated : clear;

    assign begin_tile_count = tiles_for_channels(frame_channel_count);
    assign begin_expected_records =
        (RECORD_COUNT_W+1)'(record_base(frame_position_count, begin_tile_count));
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && frame_begin_valid) begin
        if (begin_expected_records !== (frame_position_count * begin_tile_count))
            $fatal(1, "ID12_BEGIN_EXPECTED_RECORDS_DRIFT");
    end
    // synthesis translate_on
`endif
    wire frame_begin_wr_idle_c = FRAME_BEGIN_NO_CONCURRENT_WR ? !wr_cmd_valid_q : wr_idle;
    assign frame_begin_ready = rst_n && !wr_ready_clear_c && frame_begin_wr_idle_c &&
                               !rd_pending_q && !normal_rd_fifo_nonempty_q &&
                               (normal_rd_reserved_q == 0) &&
                               !physical_rd_issue_valid_q &&
                               !phase_raw_wr_cmd_valid_q &&
                               !phase_raw_rd_pipe_valid_q &&
                               (phase_raw_fifo_count_q == 0);
    assign frame_begin_fire = frame_begin_valid && frame_begin_ready;

    assign wr_addr = RECORD_ADDR_W'(
        record_base(wr_position, tile_count_q) + wr_tile);
    assign rd_addr = RECORD_ADDR_W'(
        record_base(rd_req_position, tile_count_q) + rd_req_tile);

    always_comb begin : pack_signed12
        integer lane;
        logic signed [Q6_W-1:0] lane_value;
        packed_wr_q6 = '0;
        write_range_ok = 1'b1;
        for (lane = 0; lane < PE_COUNT; lane = lane + 1) begin
            lane_value = $signed(wr_q6[lane*Q6_W +: Q6_W]);
            if (lane < wr_valid_lanes) begin
                if (!((&lane_value[Q6_W-1:STORED_LANE_W-1]) ||
                      (~|lane_value[Q6_W-1:STORED_LANE_W-1])))
                    write_range_ok = 1'b0;
                packed_wr_q6[lane*STORED_LANE_W +: STORED_LANE_W] =
                    lane_value[STORED_LANE_W-1:0];
            end
        end
    end

    assign normal_rd_head_packed_q6 =
        normal_rd_fifo_data[normal_rd_fifo_out_ptr_q];

    always_comb begin : expand_signed12
        integer lane;
        expanded_rd_q6 = '0;
        for (lane = 0; lane < PE_COUNT; lane = lane + 1)
            expanded_rd_q6[lane*Q6_W +: Q6_W] =
                {{(Q6_W-STORED_LANE_W){
                    normal_rd_head_packed_q6[lane*STORED_LANE_W +
                                             STORED_LANE_W-1]}},
                 normal_rd_head_packed_q6[lane*STORED_LANE_W +:
                                          STORED_LANE_W]};
    end

    assign write_geometry_ok = configured_q && !fault_q &&
        (wr_position < position_count_q) &&
        (wr_tile < tile_count_q) &&
        ((wr_valid_lanes == 8) ||
         (wr_valid_lanes == 16) ||
         (wr_valid_lanes == 24));
    // READY reports only local command credit.  Geometry and signed12 range
    // checks terminate locally after the handshake, so the 384-bit write
    // packet cannot feed back into the shared Core result/CE control plane.
    // Invalid commands are consumed once, never committed, and sticky-fault.
    assign wr_ready = rst_n && !wr_ready_clear_c && configured_q && !fault_q &&
                      !phase_raw_wr_valid &&
                      !phase_raw_wr_cmd_valid_q;
    assign wr_fire = wr_valid && wr_ready;
    assign wr_cmd_idle = !wr_cmd_valid_q;
    assign wr_idle = !wr_cmd_valid_q && !wr_valid;
    assign wr_commit = rst_n && !clear && wr_cmd_valid_q;

    // 4-entry registered output FIFO + credit reservation decouples normal
    // BRAM reads from downstream rd_rsp_ready backpressure while keeping II=1.
    assign normal_rd_fifo_accept = !normal_rd_fifo_count_q[2];
    assign normal_rd_return_ready = normal_rd_fifo_accept;
    assign normal_rd_fifo_push = rd_pending_q && normal_rd_fifo_accept;
    assign normal_rd_fifo_pop = normal_rd_fifo_nonempty_q && rd_rsp_ready;
    assign rd_rsp_valid_q = normal_rd_fifo_nonempty_q;
    // Admission uses registered occupancy only.  Deliberately do not borrow
    // the slot popped in this same cycle: that look-ahead coupled response
    // metadata/ready through the raw FIFO and physical issue mux into every
    // BRAM enable.  A completely full FIFO therefore has one recovery bubble
    // after it first drains, while ordering and steady-state II remain intact.
    assign phase_raw_fifo_accept =
        (phase_raw_fifo_count_q < PHASE_RAW_FIFO_DEPTH);
    assign physical_rd_return_ready =
        (!rd_pending_q && !phase_raw_rd_pipe_valid_q) ||
        (rd_pending_q && !phase_raw_rd_pipe_valid_q &&
         normal_rd_return_ready) ||
        (!rd_pending_q && phase_raw_rd_pipe_valid_q &&
         phase_raw_fifo_accept);
    assign physical_rd_issue_ready = !physical_rd_issue_valid_q ||
                                     physical_rd_return_ready;
    assign rd_pipeline_ready = physical_rd_issue_ready;
    assign rd_req_ready_no_phase_arb = rst_n && !wr_ready_clear_c &&
        configured_q && !fault_q && !normal_rd_reserved_q[2] &&
        (rd_req_position < position_count_q) &&
        (rd_req_tile < tile_count_q) && rd_pipeline_ready;
    assign rd_req_ready = rd_req_ready_no_phase_arb &&
        !(phase_raw_rd_req_valid && phase_raw_rd_eligible);
    assign rd_req_fire = rd_req_valid && rd_req_ready;

    assign phase_raw_active = (ENABLE_PHASE_MORPH_STEM != 0) &&
                              phase_raw_lease_active;
    assign phase_raw_wr_ready = rst_n && !wr_ready_clear_c &&
        phase_raw_active &&
        !phase_raw_wr_cmd_valid_q &&
        !wr_cmd_valid_q &&
        (phase_raw_wr_addr < MAX_RECORDS);
    assign phase_raw_wr_fire = phase_raw_wr_valid &&
                               phase_raw_wr_ready;
    assign phase_raw_wr_commit = phase_raw_wr_cmd_valid_q;
    assign phase_raw_wr_idle = !phase_raw_wr_cmd_valid_q &&
                               !phase_raw_wr_valid;

    assign phase_raw_reserved_slots = phase_raw_fifo_count_q +
        (phase_raw_rd_pipe_valid_q ? 1'b1 : 1'b0) +
        ((physical_rd_issue_valid_q && physical_rd_issue_phase_q) ?
         1'b1 : 1'b0);
    assign phase_raw_rd_eligible = rst_n && !wr_ready_clear_c &&
        phase_raw_active &&
        (phase_raw_rd_req_addr < MAX_RECORDS) &&
        (phase_raw_reserved_slots < PHASE_RAW_FIFO_DEPTH);
    assign phase_raw_rd_req_ready = phase_raw_rd_eligible &&
                                    physical_rd_issue_ready;
    assign phase_raw_rd_req_fire = phase_raw_rd_req_valid &&
                                   phase_raw_rd_req_ready;
    assign phase_raw_fifo_push = phase_raw_rd_pipe_valid_q &&
                                 phase_raw_fifo_accept;
    assign phase_raw_rd_rsp_valid = (phase_raw_fifo_count_q != 0);
    assign phase_raw_rd_rsp_tag =
        phase_raw_fifo_tag[phase_raw_fifo_rd_ptr_q];
    assign phase_raw_rd_rsp_data =
        phase_raw_fifo_data[phase_raw_fifo_rd_ptr_q];
    assign phase_raw_rd_idle = !phase_raw_rd_req_valid &&
        !(physical_rd_issue_valid_q && physical_rd_issue_phase_q) &&
        !phase_raw_rd_pipe_valid_q && (phase_raw_fifo_count_q == 0);
    assign phase_raw_fifo_pop = phase_raw_rd_rsp_valid &&
                                phase_raw_rd_rsp_ready;

    assign physical_wr_en = phase_raw_wr_cmd_valid_q || wr_commit;
    assign physical_wr_addr = phase_raw_wr_cmd_valid_q ?
        phase_raw_wr_cmd_addr_q : wr_cmd_addr_q;
    assign physical_wr_data = phase_raw_wr_cmd_valid_q ?
        phase_raw_wr_cmd_data_q : wr_cmd_q6_q;
    assign physical_rd_en = physical_rd_issue_valid_q &&
                            physical_rd_return_ready;
    assign physical_rd_issue_addr_by_bank[0] =
        physical_rd_issue_addr_bank0_q;
    assign physical_rd_issue_addr_by_bank[1] =
        physical_rd_issue_addr_bank1_q;
    assign physical_rd_issue_addr_by_bank[2] =
        physical_rd_issue_addr_bank2_q;
    assign physical_rd_issue_addr_by_bank[3] =
        physical_rd_issue_addr_bank3_q;

    assign rd_rsp_valid = normal_rd_fifo_nonempty_q;
    assign rd_rsp_position = normal_rd_fifo_pos[normal_rd_fifo_out_ptr_q];
    assign rd_rsp_tile = normal_rd_fifo_tile[normal_rd_fifo_out_ptr_q];
    assign rd_rsp_q6 = expanded_rd_q6;
    assign configured = configured_q;
    assign frame_complete = complete_q;
    assign fault = fault_q;
    assign active_position_count = position_count_q;
    assign active_channel_count = channel_count_q;
    assign active_record_count = record_count_q;

    generate
        genvar bank;
        for (bank = 0; bank < BANKS; bank = bank + 1) begin : g_bank
            v5_p24_conv_q6_identity_signed12_bank72 #(
                .DEPTH(MAX_RECORDS), .ADDR_W(RECORD_ADDR_W)
            ) u_bank (
                .clk(clk),
                .wr_en(physical_wr_en),
                .wr_addr(physical_wr_addr),
                .wr_data(physical_wr_data[bank*BANK_W +: BANK_W]),
                .rd_en(physical_rd_en),
                .rd_addr(physical_rd_issue_addr_by_bank[bank]),
                .rd_data(bank_rd_data[bank])
            );
            assign packed_rd_q6[bank*BANK_W +: BANK_W] =
                bank_rd_data[bank];
        end
    endgenerate
    assign packed_rd_q6_normal = packed_rd_q6;
    assign packed_rd_q6_phase  = packed_rd_q6;

    // The command token advances every clock, so an unowned payload can
    // sample freely. On a commit edge the RAM sees the previous payload;
    // only the unchanged validated wr_cmd_valid_q publishes the new one.
    // Reset/clear and external pause/admission never enter these wide CEs.
    always_ff @(posedge clk) begin
        wr_cmd_addr_q <= wr_addr;
        wr_cmd_q6_q <= packed_wr_q6;
    end

    wire wr_ok_c = wr_fire && write_geometry_ok && write_range_ok;
    wire writes_plus2_eq_rec_c =
        ((writes_q + RECORD_COUNT_W'(2)) == record_count_q);
    wire next_write_completes_base_c = frame_begin_fire ?
        (frame_record_count == RECORD_COUNT_W'(1)) : next_write_completes_q;
    wire complete_base_c = (!frame_begin_fire) && complete_q;
    wire begin_fault_c = (frame_position_count == 0) ||
                         (begin_tile_count == 0) ||
                         (frame_record_count == 0) ||
                         (frame_record_count > MAX_RECORDS) ||
                         (begin_expected_records != frame_record_count);
    wire fault_base_c = frame_begin_fire ? begin_fault_c : fault_q;

    always_ff @(posedge clk) begin
        next_write_completes_q <= (!rst_n || clear) ? 1'b0 :
            (wr_ok_c ? writes_plus2_eq_rec_c : next_write_completes_base_c);
        complete_q <= (!rst_n || clear) ? 1'b0 :
            ((wr_ok_c && next_write_completes_q) ? 1'b1 : complete_base_c);
        fault_q <= (!rst_n || clear) ? 1'b0 :
            ((wr_fire && !wr_ok_c) ? 1'b1 : fault_base_c);
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            configured_q <= 1'b0;
            // complete_q / next_write_completes_q / fault_q driven in 1-LUT5 block
            position_count_q <= '0;
            channel_count_q <= '0;
            record_count_q <= '0;
            tile_count_q <= '0;
            writes_q <= '0;
            wr_cmd_valid_q <= 1'b0;
            physical_rd_issue_valid_q <= 1'b0;
            physical_rd_issue_phase_q <= 1'b0;
            physical_rd_issue_addr_q <= '0;
            physical_rd_issue_position_q <= '0;
            physical_rd_issue_tile_q <= '0;
            physical_rd_issue_tag_q <= '0;
            rd_pending_q <= 1'b0;
            rd_pending_position_q <= '0;
            rd_pending_tile_q <= '0;
            normal_rd_fifo_wr_ptr_q <= '0;
            normal_rd_fifo_rd_ptr_q <= '0;
            normal_rd_fifo_out_ptr_q <= '0;
            normal_rd_fifo_count_q <= '0;
            normal_rd_fifo_nonempty_q <= 1'b0;
            normal_rd_reserved_q <= '0;
            normal_rd_fifo_data[0] <= '0;
            normal_rd_fifo_pos[0] <= '0;
            normal_rd_fifo_tile[0] <= '0;
            phase_raw_wr_cmd_valid_q <= 1'b0;
            phase_raw_wr_cmd_addr_q <= '0;
            phase_raw_wr_cmd_data_q <= '0;
            phase_raw_rd_pipe_valid_q <= 1'b0;
            phase_raw_rd_pipe_tag_q <= '0;
            phase_raw_fifo_wr_ptr_q <= '0;
            phase_raw_fifo_rd_ptr_q <= '0;
            phase_raw_fifo_count_q <= '0;
            accepted_writes <= '0;
            accepted_reads <= '0;
            range_rejections <= '0;
        end else begin
            phase_raw_wr_cmd_valid_q <= phase_raw_wr_fire;
            if (phase_raw_wr_fire) begin
                phase_raw_wr_cmd_addr_q <= phase_raw_wr_addr;
                phase_raw_wr_cmd_data_q <= phase_raw_wr_data;
            end

            // Phase-raw wins only when it is both valid and locally eligible.
            // Normal traffic otherwise uses the same one-entry issue cut.
            if (physical_rd_issue_ready) begin
                physical_rd_issue_valid_q <=
                    phase_raw_rd_req_fire || rd_req_fire;
                physical_rd_issue_phase_q <= phase_raw_rd_req_fire;
                if (phase_raw_rd_req_fire) begin
                    physical_rd_issue_addr_q <= phase_raw_rd_req_addr;
                    physical_rd_issue_addr_bank0_q <=
                        phase_raw_rd_req_addr;
                    physical_rd_issue_addr_bank1_q <=
                        phase_raw_rd_req_addr;
                    physical_rd_issue_addr_bank2_q <=
                        phase_raw_rd_req_addr;
                    physical_rd_issue_addr_bank3_q <=
                        phase_raw_rd_req_addr;
                    physical_rd_issue_tag_q <= phase_raw_rd_req_tag;
                end else if (rd_req_fire) begin
                    physical_rd_issue_addr_q <= rd_addr;
                    physical_rd_issue_addr_bank0_q <= rd_addr;
                    physical_rd_issue_addr_bank1_q <= rd_addr;
                    physical_rd_issue_addr_bank2_q <= rd_addr;
                    physical_rd_issue_addr_bank3_q <= rd_addr;
                    physical_rd_issue_position_q <= rd_req_position;
                    physical_rd_issue_tile_q <= rd_req_tile;
                end
            end

            // Advance the registered issue into the synchronous BRAM only
            // when the current BRAM return can advance with its metadata.
            if (physical_rd_return_ready) begin
                rd_pending_q <= physical_rd_en &&
                                !physical_rd_issue_phase_q;
                phase_raw_rd_pipe_valid_q <= physical_rd_en &&
                                             physical_rd_issue_phase_q;
                if (physical_rd_en && physical_rd_issue_phase_q) begin
                    phase_raw_rd_pipe_tag_q <= physical_rd_issue_tag_q;
                end else if (physical_rd_en) begin
                    rd_pending_position_q <=
                        physical_rd_issue_position_q;
                    rd_pending_tile_q <= physical_rd_issue_tile_q;
                end
            end
            if (phase_raw_fifo_push) begin
                phase_raw_fifo_data[phase_raw_fifo_wr_ptr_q] <=
                    packed_rd_q6_phase;
                phase_raw_fifo_tag[phase_raw_fifo_wr_ptr_q] <=
                    phase_raw_rd_pipe_tag_q;
                phase_raw_fifo_wr_ptr_q <=
                    phase_raw_fifo_wr_ptr_q + 1'b1;
            end
            if (phase_raw_fifo_pop)
                phase_raw_fifo_rd_ptr_q <=
                    phase_raw_fifo_rd_ptr_q + 1'b1;
            unique case ({phase_raw_fifo_push, phase_raw_fifo_pop})
                2'b10: phase_raw_fifo_count_q <=
                    phase_raw_fifo_count_q + 1'b1;
                2'b01: phase_raw_fifo_count_q <=
                    phase_raw_fifo_count_q - 1'b1;
                default: phase_raw_fifo_count_q <=
                    phase_raw_fifo_count_q;
            endcase

            if (frame_begin_fire) begin
                configured_q <= !begin_fault_c;
                position_count_q <= frame_position_count;
                channel_count_q <= frame_channel_count;
                record_count_q <= frame_record_count;
                tile_count_q <= begin_tile_count;
                writes_q <= '0;
                accepted_writes <= '0;
                accepted_reads <= '0;
            end

            wr_cmd_valid_q <= wr_ok_c;
            if (wr_fire) begin
                if (wr_ok_c) begin
                    writes_q <= writes_q + 1'b1;
                    accepted_writes <= accepted_writes + 64'd1;
                end else if (write_geometry_ok && !write_range_ok) begin
                    range_rejections <= range_rejections + 64'd1;
                end
            end

            if (normal_rd_fifo_push) begin
                normal_rd_fifo_data[normal_rd_fifo_wr_ptr_q] <=
                    packed_rd_q6_normal;
                normal_rd_fifo_pos[normal_rd_fifo_wr_ptr_q] <=
                    rd_pending_position_q;
                normal_rd_fifo_tile[normal_rd_fifo_wr_ptr_q] <=
                    rd_pending_tile_q;
                normal_rd_fifo_wr_ptr_q <=
                    normal_rd_fifo_wr_ptr_q + 1'b1;
            end
            if (normal_rd_fifo_pop)
                normal_rd_fifo_rd_ptr_q <=
                    normal_rd_fifo_rd_ptr_q + 1'b1;
            if (normal_rd_fifo_push && !normal_rd_fifo_nonempty_q)
                normal_rd_fifo_out_ptr_q <= normal_rd_fifo_wr_ptr_q;
            else if (normal_rd_fifo_pop &&
                     ((normal_rd_fifo_count_q != 3'd1) ||
                      normal_rd_fifo_push))
                normal_rd_fifo_out_ptr_q <=
                    normal_rd_fifo_rd_ptr_q + 1'b1;
            unique case ({normal_rd_fifo_push, normal_rd_fifo_pop})
                2'b10: begin
                    normal_rd_fifo_count_q <=
                        normal_rd_fifo_count_q + 1'b1;
                    normal_rd_fifo_nonempty_q <= 1'b1;
                end
                2'b01: begin
                    normal_rd_fifo_count_q <=
                        normal_rd_fifo_count_q - 1'b1;
                    normal_rd_fifo_nonempty_q <=
                        (normal_rd_fifo_count_q != 3'd1);
                end
                default: begin
                    normal_rd_fifo_count_q <=
                        normal_rd_fifo_count_q;
                end
            endcase
            unique case ({rd_req_fire, normal_rd_fifo_pop})
                2'b10: normal_rd_reserved_q <=
                    normal_rd_reserved_q + 1'b1;
                2'b01: normal_rd_reserved_q <=
                    normal_rd_reserved_q - 1'b1;
                default: normal_rd_reserved_q <=
                    normal_rd_reserved_q;
            endcase

            if (rd_req_fire)
                accepted_reads <= accepted_reads + 64'd1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic held_rsp_q;
    logic [POS_W-1:0] held_position_q;
    logic [TILE_W-1:0] held_tile_q;
    logic [PE_COUNT*Q6_W-1:0] held_q6_q;
    initial begin
        if ((PE_COUNT != 24) || (Q6_W != 16) ||
            (STORED_W != 288) || (BANKS != 4))
            $fatal(1, "P24_CONV_IDENTITY_SIGNED12_STATIC_CONTRACT");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24_CONV_IDENTITY_PHASE_MORPH_PARAMETER");
    end
    always_ff @(posedge clk) begin
        if (rst_n && (wr_ready_clear_c !== clear))
            $fatal(1, "SIGNED12_IDENTITY_DEDICATED_CLEAR_DRIFT");
        if (rst_n && !clear && FRAME_BEGIN_NO_CONCURRENT_WR &&
            frame_begin_valid && wr_valid)
            $fatal(1, "SIGNED12_IDENTITY_FRAME_BEGIN_CONCURRENT_WR_DRIFT");
        if (rst_n && !clear && configured_q && !fault_q &&
            (next_write_completes_q !== ((writes_q + 1'b1) == record_count_q)))
            $fatal(1, "SIGNED12_IDENTITY_NEXT_WRITE_COMPLETES_DRIFT");
        if (!rst_n || clear) begin
            held_rsp_q <= 1'b0;
        end else begin
            if (configured_q && !fault_q && wr_valid &&
                (wr_position < position_count_q) &&
                (wr_tile < tile_count_q) &&
                !(wr_addr < record_count_q))
                $fatal(1, "SIGNED12_IDENTITY_WR_ADDR_BOUND_INVARIANT");
            if (configured_q && !fault_q && rd_req_valid &&
                (rd_req_position < position_count_q) &&
                (rd_req_tile < tile_count_q) &&
                !(rd_addr < record_count_q))
                $fatal(1, "SIGNED12_IDENTITY_RD_ADDR_BOUND_INVARIANT");
            if (phase_raw_wr_cmd_valid_q && wr_commit)
                $fatal(1, "SIGNED12_IDENTITY_RAW_NORMAL_WRITE_COLLISION");
            if (phase_raw_rd_req_fire && rd_req_fire)
                $fatal(1, "SIGNED12_IDENTITY_RAW_NORMAL_READ_COLLISION");
            if (rd_pending_q && phase_raw_rd_pipe_valid_q)
                $fatal(1, "SIGNED12_IDENTITY_RETURN_KIND_COLLISION");
            if (physical_rd_issue_valid_q) begin
                if ($isunknown({physical_rd_issue_addr_q,
                                physical_rd_issue_addr_bank0_q,
                                physical_rd_issue_addr_bank1_q,
                                physical_rd_issue_addr_bank2_q,
                                physical_rd_issue_addr_bank3_q}))
                    $fatal(1,
                        "SIGNED12_IDENTITY_BANK_LOCAL_READ_ADDR_UNKNOWN");
                if ((physical_rd_issue_addr_bank0_q !==
                     physical_rd_issue_addr_q) ||
                    (physical_rd_issue_addr_bank1_q !==
                     physical_rd_issue_addr_q) ||
                    (physical_rd_issue_addr_bank2_q !==
                     physical_rd_issue_addr_q) ||
                    (physical_rd_issue_addr_bank3_q !==
                     physical_rd_issue_addr_q))
                    $fatal(1,
                        "SIGNED12_IDENTITY_BANK_LOCAL_READ_ADDR_MISMATCH");
            end
            if (phase_raw_fifo_push &&
                (phase_raw_fifo_count_q == PHASE_RAW_FIFO_DEPTH) &&
                !phase_raw_fifo_pop)
                $fatal(1, "SIGNED12_IDENTITY_RAW_FIFO_OVERFLOW");
            if (normal_rd_fifo_nonempty_q !== (normal_rd_fifo_count_q != 0))
                $fatal(1, "SIGNED12_IDENTITY_NORMAL_FIFO_NONEMPTY_DRIFT");
            if (normal_rd_fifo_nonempty_q &&
                (normal_rd_fifo_out_ptr_q !== normal_rd_fifo_rd_ptr_q))
                $fatal(1, "SIGNED12_IDENTITY_NORMAL_OUT_PTR_DRIFT");
            if (rd_pending_q && !normal_rd_fifo_accept)
                $fatal(1, "SIGNED12_IDENTITY_NORMAL_FIFO_STALL_OVERFLOW");
            if (normal_rd_reserved_q !==
                (normal_rd_fifo_count_q +
                 (rd_pending_q ? 3'd1 : 3'd0) +
                 ((physical_rd_issue_valid_q && !physical_rd_issue_phase_q) ?
                  3'd1 : 3'd0)))
                $fatal(1, "SIGNED12_IDENTITY_NORMAL_CREDIT_DRIFT");
            if (held_rsp_q &&
                ((!rd_rsp_valid) ||
                 (rd_rsp_position !== held_position_q) ||
                 (rd_rsp_tile !== held_tile_q) ||
                 (rd_rsp_q6 !== held_q6_q)))
                $fatal(1, "SIGNED12_IDENTITY_RESPONSE_UNSTABLE");
            held_rsp_q <= rd_rsp_valid && !rd_rsp_ready;
            if (rd_rsp_valid && !rd_rsp_ready) begin
                held_position_q <= rd_rsp_position;
                held_tile_q <= rd_rsp_tile;
                held_q6_q <= rd_rsp_q6;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
