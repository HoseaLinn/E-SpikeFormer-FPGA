`timescale 1ns/1ps

// One 72-bit packed-spike RAM for a single Stage1 stem stripe.
module v5_p24_stem_stripe_spike_ram #(
    parameter integer DEPTH = 3136,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [71:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [71:0] rd_data_q
);
    (* ram_style = "block" *)
    logic [71:0] memory [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[wr_addr] <= wr_data;
        if (rd_en)
            rd_data_q <= memory[rd_addr];
    end
endmodule


// Four 16-bit lanes share each 64-bit Q6 RAM word.  Four banks hold the
// sixteen valid stem channels; P24 identity lanes 16..23 are generated as 0.
module v5_p24_stem_stripe_q6_bank #(
    parameter integer DEPTH = 3136,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [1:0] wr_lane,
    input  logic [15:0] wr_data,
    input  logic wr_full_en,
    input  logic [63:0] wr_full_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [63:0] rd_data_q
);
    (* ram_style = "block" *)
    logic [63:0] memory [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (wr_full_en || wr_en) begin
            if (wr_full_en || (wr_lane == 2'd0))
                memory[wr_addr][15:0] <= wr_full_en ? wr_full_data[15:0] : wr_data;
            if (wr_full_en || (wr_lane == 2'd1))
                memory[wr_addr][31:16] <= wr_full_en ? wr_full_data[31:16] : wr_data;
            if (wr_full_en || (wr_lane == 2'd2))
                memory[wr_addr][47:32] <= wr_full_en ? wr_full_data[47:32] : wr_data;
            if (wr_full_en || (wr_lane == 2'd3))
                memory[wr_addr][63:48] <= wr_full_en ? wr_full_data[63:48] : wr_data;
        end
        if (rd_en)
            rd_data_q <= memory[rd_addr];
    end
endmodule


// Resident bridge between v5_conv_stem16_snn_core and the P24 Conv preload
// boundary.  The stem has two independent, non-backpressurable result ports:
//   * one packed 96-bit spike record per global output position;
//   * sixteen scalar signed32 Q6 trace values per position, lanes 0..15.
//
// This module checks those ordered contracts, converts global stem positions
// into stripe-local positions, and keeps both representations on chip.  After
// a successful commit, two independent ready/valid read pipelines expose:
//   * one local row/column addressed P24 spike record (upper 24 bits zero);
//   * one local-position addressed P24 signed16 identity record with exactly
//     sixteen valid lanes and zero padding in lanes 16..23.
module v5_p24_stem_stripe_buffer #(
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    parameter integer GLOBAL_ROWS = 112,
    parameter integer STRIPE_WIDTH = 112,
    parameter integer MAX_STRIPE_ROWS = 28,
    parameter integer MAX_POSITIONS =
        MAX_STRIPE_ROWS * STRIPE_WIDTH,
    parameter integer GLOBAL_POSITIONS = GLOBAL_ROWS * STRIPE_WIDTH,
    parameter integer GLOBAL_ROW_W =
        (GLOBAL_ROWS <= 1) ? 1 : $clog2(GLOBAL_ROWS),
    parameter integer ROW_COUNT_W =
        (MAX_STRIPE_ROWS <= 1) ? 1 : $clog2(MAX_STRIPE_ROWS + 1),
    parameter integer LOCAL_ROW_W =
        (MAX_STRIPE_ROWS <= 1) ? 1 : $clog2(MAX_STRIPE_ROWS),
    parameter integer COLUMN_W =
        (STRIPE_WIDTH <= 1) ? 1 : $clog2(STRIPE_WIDTH),
    parameter integer GLOBAL_POS_W =
        (GLOBAL_POSITIONS <= 1) ? 1 : $clog2(GLOBAL_POSITIONS),
    parameter integer LOCAL_POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer Q6_COUNT_W =
        (MAX_POSITIONS*16 <= 1) ? 1 :
        $clog2(MAX_POSITIONS*16 + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic frame_begin_valid,
    output logic frame_begin_ready,
    output logic frame_begin_done,
    input  logic [GLOBAL_ROW_W-1:0] frame_global_row_start,
    input  logic [ROW_COUNT_W-1:0] frame_row_count,

    // Direct connection to the stem packed-spike port.  There is no ready.
    input  logic stem_spike_valid,
    input  logic [GLOBAL_POS_W-1:0] stem_spike_position,
    input  logic [95:0] stem_spike_data,

    // Direct connection to the stem serialized legacy-result port.  There is
    // no ready.  The stem's signed10-saturated Q6 value is sign-extended in
    // signed32; the exact low signed16 representation is stored.
    input  logic stem_q6_valid,
    input  logic [GLOBAL_POS_W-1:0] stem_q6_position,
    input  logic [3:0] stem_q6_channel,
    input  logic signed [31:0] stem_q6_value,

    input  logic frame_commit_valid,
    output logic frame_commit_ready,
    output logic configured,
    output logic capture_active,
    output logic frame_complete,
    output logic fault,
    output logic [GLOBAL_ROW_W-1:0] active_global_row_start,
    output logic [ROW_COUNT_W-1:0] active_row_count,
    output logic [POSITION_COUNT_W-1:0] active_position_count,

    // Independent packed-spike read port, addressed in stripe-local rows.
    input  logic spike_rd_req_valid,
    output logic spike_rd_req_ready,
    input  logic [LOCAL_ROW_W-1:0] spike_rd_req_row,
    input  logic [COLUMN_W-1:0] spike_rd_req_column,
    output logic spike_rd_rsp_valid,
    input  logic spike_rd_rsp_ready,
    output logic [LOCAL_ROW_W-1:0] spike_rd_rsp_row,
    output logic [COLUMN_W-1:0] spike_rd_rsp_column,
    output logic [71:0] spike_rd_rsp_data,

    // Independent identity read port, directly shaped for P24 Conv preload.
    input  logic identity_rd_req_valid,
    output logic identity_rd_req_ready,
    input  logic [LOCAL_POS_W-1:0] identity_rd_req_position,
    output logic identity_rd_rsp_valid,
    input  logic identity_rd_rsp_ready,
    output logic [LOCAL_POS_W-1:0] identity_rd_rsp_position,
    output logic [1:0] identity_rd_rsp_tile,
    output logic [4:0] identity_rd_rsp_valid_lanes,
    output logic [383:0] identity_rd_rsp_q6,

    // Phase-morph lease view.  The spike RAM becomes a 72-bit per-position
    // spill/certificate store; the four Q6 banks become a 256-bit C16
    // temporary residual store between stripe operators 19 and 21.
    input  logic phase_frame_begin_valid,
    output logic phase_frame_begin_ready,
    output logic phase_frame_begin_done,
    input  logic [GLOBAL_ROW_W-1:0] phase_global_row_start,
    input  logic [ROW_COUNT_W-1:0] phase_row_count,
    // The spill remains full-stripe, while the op19 temporary residual may be
    // compacted to the exact radius-two support interval.
    input  logic [ROW_COUNT_W-1:0] phase_temp_row_count,
    input  logic [3:0] phase_epoch,
    input  logic phase_spill_wr_valid,
    output logic phase_spill_wr_ready,
    input  logic [LOCAL_POS_W-1:0] phase_spill_wr_position,
    input  logic [71:0] phase_spill_wr_data,
    input  logic phase_spill_commit,
    output logic phase_spill_complete,
    input  logic phase_spill_rd_req_valid,
    output logic phase_spill_rd_req_ready,
    input  logic [LOCAL_POS_W-1:0] phase_spill_rd_req_position,
    output logic phase_spill_rd_rsp_valid,
    input  logic phase_spill_rd_rsp_ready,
    output logic [LOCAL_POS_W-1:0] phase_spill_rd_rsp_position,
    output logic [71:0] phase_spill_rd_rsp_data,
    input  logic phase_temp_wr_valid,
    output logic phase_temp_wr_ready,
    input  logic [LOCAL_POS_W-1:0] phase_temp_wr_position,
    input  logic [255:0] phase_temp_wr_q6,
    output logic phase_temp_complete,
    input  logic phase_temp_rd_req_valid,
    output logic phase_temp_rd_req_ready,
    input  logic [LOCAL_POS_W-1:0] phase_temp_rd_req_position,
    output logic phase_temp_rd_rsp_valid,
    input  logic phase_temp_rd_rsp_ready,
    output logic [LOCAL_POS_W-1:0] phase_temp_rd_rsp_position,
    output logic [255:0] phase_temp_rd_rsp_q6,
    output logic phase_fault,
    output logic phase_quiescent,

    output logic [63:0] accepted_spike_writes,
    output logic [63:0] accepted_q6_writes,
    output logic [63:0] spike_read_requests,
    output logic [63:0] spike_read_responses,
    output logic [63:0] identity_read_requests,
    output logic [63:0] identity_read_responses
);
    localparam integer Q6_BANKS = 4;

    logic configured_q;
    logic complete_q;
    logic fault_q;
    logic [GLOBAL_ROW_W-1:0] global_row_start_q;
    logic [ROW_COUNT_W-1:0] row_count_q;
    logic [POSITION_COUNT_W-1:0] position_count_q;
    logic [GLOBAL_POS_W-1:0] global_position_base_q;
    logic [POSITION_COUNT_W-1:0] spike_writes_q;
    logic [Q6_COUNT_W-1:0] q6_writes_q;
    logic [Q6_COUNT_W-1:0] expected_q6_writes_q;

    logic [POSITION_COUNT_W:0] begin_position_count;
    logic [GLOBAL_POS_W:0] begin_global_position_base;
    logic begin_geometry_ok;
    logic frame_begin_fire;
    logic frame_commit_fire;
    logic spike_capture_legal;
    logic q6_capture_legal;
    logic spike_wr_en;
    logic q6_wr_en;
    logic [LOCAL_POS_W-1:0] spike_wr_addr;
    logic [LOCAL_POS_W-1:0] q6_wr_addr;
    logic [1:0] q6_wr_bank;
    logic [1:0] q6_wr_lane;

    logic spike_req_fire;
    logic [LOCAL_POS_W:0] spike_req_address_calc;
    logic [LOCAL_POS_W-1:0] spike_req_address;
    logic spike_rd_pending_q;
    logic [LOCAL_ROW_W-1:0] spike_pending_row_q;
    logic [COLUMN_W-1:0] spike_pending_column_q;
    logic spike_rsp_valid_q;
    logic [LOCAL_ROW_W-1:0] spike_rsp_row_q;
    logic [COLUMN_W-1:0] spike_rsp_column_q;
    logic [71:0] spike_rsp_data_q;
    logic [71:0] spike_ram_rd_data;
    logic spike_pipeline_ready;

    logic identity_req_fire;
    logic identity_rd_pending_q;
    logic [LOCAL_POS_W-1:0] identity_pending_position_q;
    logic identity_rsp_valid_q;
    logic [LOCAL_POS_W-1:0] identity_rsp_position_q;
    logic [383:0] identity_rsp_q6_q;
    logic [63:0] q6_bank_rd_data [0:Q6_BANKS-1];
    logic [255:0] q6_valid_lane_vector;
    logic identity_pipeline_ready;

    logic [GLOBAL_POS_W:0] expected_spike_position;
    logic [GLOBAL_POS_W:0] expected_q6_position;
    logic [3:0] expected_q6_channel;
    logic q6_value_fits_signed16;
    logic read_ports_quiescent;

    logic phase_active;
    logic phase_configured_q;
    logic phase_fault_q;
    logic [3:0] phase_epoch_q;
    logic [GLOBAL_ROW_W-1:0] phase_global_row_start_q;
    logic [ROW_COUNT_W-1:0] phase_row_count_q;
    logic [POSITION_COUNT_W-1:0] phase_position_count_q;
    logic [POSITION_COUNT_W-1:0] phase_temp_position_count_q;
    logic [POSITION_COUNT_W-1:0] phase_spill_writes_q;
    logic [POSITION_COUNT_W-1:0] phase_temp_writes_q;
    logic phase_spill_complete_q;
    logic phase_temp_complete_q;
    logic phase_frame_begin_fire;
    logic phase_spill_wr_fire;
    logic phase_spill_rd_req_fire;
    logic phase_temp_wr_fire;
    logic phase_temp_wr_contract_ok;
    logic phase_temp_wr_commit;
    logic [Q6_BANKS-1:0] phase_temp_bank_pending;
    logic phase_temp_write_pending;
    assign phase_temp_write_pending = |phase_temp_bank_pending;
    logic phase_temp_rd_req_fire;
    logic phase_spill_rd_pending_q;
    logic [LOCAL_POS_W-1:0] phase_spill_pending_position_q;
    logic phase_spill_rsp_valid_q;
    (* ram_style = "registers" *)
    logic [LOCAL_POS_W-1:0] phase_spill_fifo_pos_q [0:3];
    (* ram_style = "registers" *)
    logic [71:0] phase_spill_fifo_data_q [0:3];
    logic [1:0] phase_spill_wr_ptr_q;
    logic [1:0] phase_spill_rd_ptr_q;
    (* shreg_extract = "no", max_fanout = 32 *)
    logic [1:0] phase_spill_out_ptr_q;
    logic [2:0] phase_spill_fifo_count_q;
    logic [2:0] phase_spill_reserved_q;
    logic phase_spill_fifo_push;
    logic phase_spill_rsp_pop;
    logic phase_temp_rd_pending_q;
    logic [LOCAL_POS_W-1:0] phase_temp_pending_position_q;
    logic phase_temp_rsp_valid_q;
    logic [LOCAL_POS_W-1:0] phase_temp_rsp_position_q;
    logic [255:0] phase_temp_rsp_q6_q;
    // Two-entry registered-credit command queue isolates the phase-temporary
    // RAM port from the response/join ready loop in the Conv core.
    (* extract_reset = "no" *)
    logic [LOCAL_POS_W-1:0] phase_temp_cmd_position_q [0:1];
    logic phase_temp_cmd_wr_ptr_q;
    logic phase_temp_cmd_rd_ptr_q;
    logic [1:0] phase_temp_cmd_count_q;
    logic phase_temp_cmd_push;
    logic phase_temp_cmd_pop;
    logic phase_temp_rsp_pop;
    logic [1:0] phase_temp_pipe_count_q;
    logic phase_temp_issue_credit_q;
    logic phase_temp_response_slot_ready;
    logic phase_spill_pipeline_ready;
    logic phase_temp_pipeline_ready;
    logic spike_ram_phase_wr_en;
    logic [LOCAL_POS_W-1:0] spike_ram_wr_addr;
    logic [71:0] spike_ram_wr_data;
    logic spike_ram_rd_en;
    logic [LOCAL_POS_W-1:0] spike_ram_rd_addr;
    logic q6_ram_rd_en;
    logic [LOCAL_POS_W-1:0] q6_ram_rd_addr;
    logic [LOCAL_POS_W-1:0] q6_ram_wr_addr;
    logic [POSITION_COUNT_W:0] phase_begin_position_count;
    logic [POSITION_COUNT_W:0] phase_begin_temp_position_count;
    logic phase_begin_geometry_ok;
    logic [GLOBAL_POS_W:0] phase_spill_global_position;
    logic phase_spill_certificate_ok;

    function automatic integer row_base(input integer row_value);
        begin
            // 112 = 128 - 16; no divider or general multiplier is required.
            row_base = (row_value << 7) - (row_value << 4);
        end
    endfunction

    assign begin_position_count = row_base(frame_row_count);
    assign begin_global_position_base =
        row_base(frame_global_row_start);
    assign begin_geometry_ok =
        (frame_row_count != 0) &&
        (frame_row_count <= MAX_STRIPE_ROWS) &&
        (({1'b0, frame_global_row_start} + frame_row_count) <=
            GLOBAL_ROWS) &&
        (begin_position_count <= MAX_POSITIONS);

    assign read_ports_quiescent =
        !spike_rd_pending_q && !spike_rsp_valid_q &&
        !identity_rd_pending_q && !identity_rsp_valid_q;
    assign phase_active = (ENABLE_PHASE_MORPH_STEM != 0);
    assign frame_begin_ready = rst_n && !clear && !phase_active && !fault_q &&
        (!configured_q || complete_q) && read_ports_quiescent;
    assign frame_begin_fire = frame_begin_valid && frame_begin_ready;
    assign frame_commit_ready = rst_n && !clear && !phase_active && !fault_q &&
        configured_q && !complete_q;
    assign frame_commit_fire = frame_commit_valid && frame_commit_ready;

    assign configured = configured_q && !phase_active;
    assign capture_active = configured_q && !complete_q && !fault_q &&
                            !phase_active;
    assign frame_complete = complete_q && !fault_q && !phase_active;
    assign fault = fault_q && !phase_active;
    assign active_global_row_start = global_row_start_q;
    assign active_row_count = row_count_q;
    assign active_position_count = position_count_q;

    assign expected_spike_position =
        global_position_base_q + spike_writes_q;
    assign expected_q6_position =
        global_position_base_q + (q6_writes_q >> 4);
    assign expected_q6_channel = q6_writes_q[3:0];
    assign q6_value_fits_signed16 =
        (stem_q6_value[31:15] == {17{stem_q6_value[15]}});

    assign spike_capture_legal = capture_active &&
        (spike_writes_q < position_count_q) &&
        (stem_spike_position == expected_spike_position) &&
        (stem_spike_data[95:48] == 0);
    assign q6_capture_legal = capture_active &&
        (q6_writes_q < expected_q6_writes_q) &&
        (stem_q6_position == expected_q6_position) &&
        (stem_q6_channel == expected_q6_channel) &&
        q6_value_fits_signed16;
    assign spike_wr_en = !phase_active && stem_spike_valid &&
                         spike_capture_legal;
    assign q6_wr_en = !phase_active && stem_q6_valid && q6_capture_legal;
    assign spike_wr_addr = LOCAL_POS_W'(spike_writes_q);
    assign q6_wr_addr = LOCAL_POS_W'(q6_writes_q >> 4);
    assign q6_wr_bank = stem_q6_channel[3:2];
    assign q6_wr_lane = stem_q6_channel[1:0];

    assign spike_req_address_calc =
        row_base(spike_rd_req_row) + spike_rd_req_column;
    assign spike_req_address = LOCAL_POS_W'(spike_req_address_calc);
    assign spike_pipeline_ready = !spike_rd_pending_q ||
        (!spike_rsp_valid_q || spike_rd_rsp_ready);
    assign spike_rd_req_ready = rst_n && !clear && !phase_active &&
        complete_q && !fault_q &&
        (spike_rd_req_row < row_count_q) &&
        (spike_rd_req_column < STRIPE_WIDTH) &&
        (spike_req_address_calc < position_count_q) &&
        spike_pipeline_ready;
    assign spike_req_fire = spike_rd_req_valid && spike_rd_req_ready;
    assign spike_rd_rsp_valid = spike_rsp_valid_q && !fault_q &&
                                !phase_active;
    assign spike_rd_rsp_row = spike_rsp_row_q;
    assign spike_rd_rsp_column = spike_rsp_column_q;
    assign spike_rd_rsp_data = spike_rsp_data_q;

    assign identity_pipeline_ready = !identity_rd_pending_q ||
        (!identity_rsp_valid_q || identity_rd_rsp_ready);
    assign identity_rd_req_ready = rst_n && !clear && !phase_active &&
        complete_q &&
        !fault_q && (identity_rd_req_position < position_count_q) &&
        identity_pipeline_ready;
    assign identity_req_fire =
        identity_rd_req_valid && identity_rd_req_ready;
    assign identity_rd_rsp_valid = identity_rsp_valid_q && !fault_q &&
                                   !phase_active;
    assign identity_rd_rsp_position = identity_rsp_position_q;
    assign identity_rd_rsp_tile = 2'd0;
    assign identity_rd_rsp_valid_lanes = 5'd16;
    assign identity_rd_rsp_q6 = identity_rsp_q6_q;

    assign phase_begin_position_count = row_base(phase_row_count);
    assign phase_begin_temp_position_count =
        row_base(phase_temp_row_count);
    assign phase_begin_geometry_ok =
        (phase_row_count != 0) &&
        (phase_row_count <= MAX_STRIPE_ROWS) &&
        (phase_temp_row_count != 0) &&
        (phase_temp_row_count <= phase_row_count) &&
        (({1'b0, phase_global_row_start} + phase_row_count) <=
         GLOBAL_ROWS) &&
        (phase_begin_position_count <= MAX_POSITIONS) &&
        (phase_begin_temp_position_count <= MAX_POSITIONS);
    assign phase_frame_begin_ready = rst_n && !clear && phase_active &&
        !phase_fault_q && !phase_spill_rd_pending_q &&
        !phase_spill_rsp_valid_q && !phase_temp_rd_pending_q &&
        !phase_temp_rsp_valid_q && (phase_temp_cmd_count_q == 0) &&
        !phase_temp_write_pending;
    assign phase_frame_begin_fire = phase_frame_begin_valid &&
                                    phase_frame_begin_ready;
    assign phase_spill_wr_ready = rst_n && !clear && phase_active &&
        phase_configured_q && !phase_fault_q && !phase_spill_complete_q &&
        (phase_spill_writes_q < phase_position_count_q) &&
        (phase_spill_wr_position ==
         LOCAL_POS_W'(phase_spill_writes_q));
    assign phase_spill_wr_fire = phase_spill_wr_valid &&
                                 phase_spill_wr_ready;
    assign phase_spill_global_position =
        row_base(phase_global_row_start_q) + phase_spill_wr_position;
    assign phase_spill_certificate_ok =
        (phase_spill_wr_data[71:68] == phase_epoch_q) &&
        (phase_spill_wr_data[67:65] == 3'b111) &&
        (phase_spill_wr_data[64] == phase_spill_global_position[0]);
    assign phase_spill_complete = phase_spill_complete_q &&
                                  !phase_fault_q;
    // 4-entry registered output FIFO + credit reservation severs downstream
    // phase_spill_rd_rsp_ready from phase_spill_rd_req_ready while keeping II=1.
    assign phase_spill_pipeline_ready = !phase_spill_reserved_q[2];
    assign phase_spill_rd_req_ready = rst_n && !clear && phase_active &&
        phase_spill_complete_q && !phase_fault_q &&
        (phase_spill_rd_req_position < phase_position_count_q) &&
        phase_spill_pipeline_ready;
    assign phase_spill_rd_req_fire = phase_spill_rd_req_valid &&
                                     phase_spill_rd_req_ready;
    assign phase_spill_fifo_push = phase_spill_rd_pending_q;
    assign phase_spill_rd_rsp_valid = phase_spill_rsp_valid_q &&
                                      !phase_fault_q;
    assign phase_spill_rsp_pop = phase_spill_rd_rsp_valid &&
                                 phase_spill_rd_rsp_ready;
    assign phase_spill_rd_rsp_position =
        phase_spill_fifo_pos_q[phase_spill_out_ptr_q];
    assign phase_spill_rd_rsp_data =
        phase_spill_fifo_data_q[phase_spill_out_ptr_q];

    assign phase_temp_wr_ready = rst_n && !clear && phase_active &&
        phase_spill_complete_q && !phase_fault_q && !phase_temp_complete_q;
    // Positive validated geometry establishes count < limit at begin. Every
    // ordered commit advances count once and the final commit sets complete
    // on that same edge. Fault/clear/begin cannot expose an exhausted credit.
    // Thus complete_q already owns the capacity test; keep the wide counter
    // comparison out of the producer's READY/control cone.
    assign phase_temp_wr_contract_ok =
        (phase_temp_wr_position == LOCAL_POS_W'(phase_temp_writes_q));
    assign phase_temp_wr_fire = phase_temp_wr_valid && phase_temp_wr_ready;
    assign phase_temp_wr_commit =
        phase_temp_wr_fire && phase_temp_wr_contract_ok;
    // Accepted completion is private until the last bank write has drained.
    assign phase_temp_complete = phase_temp_complete_q && !phase_fault_q &&
                                 !phase_temp_write_pending;
    assign phase_temp_response_slot_ready = !phase_temp_rsp_valid_q ||
                                             phase_temp_rd_rsp_ready;
    assign phase_temp_pipeline_ready = phase_temp_issue_credit_q;
    assign phase_temp_rd_req_ready = rst_n && !clear && phase_active &&
        phase_temp_complete_q && !phase_fault_q &&
        !phase_temp_write_pending && (phase_temp_rd_req_position < phase_temp_position_count_q) &&
        (phase_temp_cmd_count_q != 2);
    assign phase_temp_cmd_push = phase_temp_rd_req_valid &&
                                 phase_temp_rd_req_ready;
    assign phase_temp_rd_req_fire = (phase_temp_cmd_count_q != 0) &&
                                    phase_temp_issue_credit_q;
    assign phase_temp_cmd_pop = phase_temp_rd_req_fire;
    assign phase_temp_rd_rsp_valid = phase_temp_rsp_valid_q &&
                                     !phase_fault_q;
    assign phase_temp_rd_rsp_position = phase_temp_rsp_position_q;
    assign phase_temp_rd_rsp_q6 = phase_temp_rsp_q6_q;
    assign phase_temp_rsp_pop = phase_temp_rsp_valid_q &&
                                phase_temp_rd_rsp_ready;
    assign phase_fault = phase_fault_q;
    assign phase_quiescent = !phase_spill_rd_pending_q &&
        !phase_spill_rsp_valid_q && !phase_temp_rd_pending_q &&
        !phase_temp_rsp_valid_q && !phase_spill_wr_valid &&
        !phase_temp_wr_valid && (phase_temp_cmd_count_q == 0) &&
        !phase_temp_write_pending;

    assign spike_ram_phase_wr_en = phase_spill_wr_fire;
    assign spike_ram_wr_addr = phase_active ?
        phase_spill_wr_position : spike_wr_addr;
    assign spike_ram_wr_data = spike_ram_phase_wr_en ?
        phase_spill_wr_data : {24'd0, stem_spike_data[47:0]};
    assign spike_ram_rd_en = phase_spill_rd_req_fire || spike_req_fire;
    assign spike_ram_rd_addr = phase_active ?
        phase_spill_rd_req_position : spike_req_address;
    // The Q6 BRAM output register is payload only. Keep reset and frame
    // clear on the valid tokens, off REGCEB. Each accepted read overwrites
    // the payload before it can be observed. Do not overwrite during stalls.
    always_ff @(posedge clk) begin
        if (phase_temp_rd_pending_q && phase_temp_response_slot_ready)
            phase_temp_rsp_q6_q <= q6_valid_lane_vector;
        if (identity_rd_pending_q && (!identity_rsp_valid_q || identity_rd_rsp_ready))
            identity_rsp_q6_q <= {128'd0, q6_valid_lane_vector};
    end
`ifdef V5_SIM_ASSERTS
    assert property (@(posedge clk) disable iff (!rst_n || clear || frame_begin_fire)
        identity_rd_rsp_valid && !identity_rd_rsp_ready |=>
           identity_rd_rsp_valid && $stable(identity_rsp_q6_q))
        else $fatal(1,"Q6_IDENTITY_STALL");
    assert property (@(posedge clk) disable iff (!rst_n || clear || phase_fault_q || !phase_active)
        phase_temp_rd_rsp_valid && !phase_temp_rd_rsp_ready |=>
            phase_temp_rd_rsp_valid && $stable(phase_temp_rsp_q6_q))
        else $fatal(1,"Q6_TEMP_STALL");
`endif
    assign q6_ram_rd_en = phase_temp_rd_req_fire || identity_req_fire;
    // phase_active is layer-stable.  Address selection therefore never
    // depends on response ready or same-cycle command admission.
    assign q6_ram_rd_addr = phase_active ?
        phase_temp_cmd_position_q[phase_temp_cmd_rd_ptr_q] :
        identity_rd_req_position;
    assign q6_ram_wr_addr = phase_temp_wr_commit ?
        phase_temp_wr_position : q6_wr_addr;

    v5_p24_stem_stripe_spike_ram #(
        .DEPTH(MAX_POSITIONS), .ADDR_W(LOCAL_POS_W)
    ) u_spike_ram (
        .clk(clk), .wr_en(spike_wr_en || spike_ram_phase_wr_en),
        .wr_addr(spike_ram_wr_addr), .wr_data(spike_ram_wr_data),
        .rd_en(spike_ram_rd_en), .rd_addr(spike_ram_rd_addr),
        .rd_data_q(spike_ram_rd_data)
    );

    generate
        genvar q6_bank;
        for (q6_bank = 0; q6_bank < Q6_BANKS;
             q6_bank = q6_bank + 1) begin : g_q6_bank
            wire bank_full_wr_en;
            wire [LOCAL_POS_W-1:0] bank_wr_addr;
            wire [63:0] bank_full_wr_data;
            if (ENABLE_PHASE_MORPH_STEM != 0) begin : g_phase_write_pipe
                // Preserve one local token/address per physical bank. Payload
                // is captured speculatively; only the valid token is reset.
                (* keep = "true", dont_touch = "true" *) logic valid_q;
                (* keep = "true", dont_touch = "true" *)
                logic [LOCAL_POS_W-1:0] position_q;
                logic [63:0] data_q;
                always_ff @(posedge clk) begin
                    position_q <= phase_temp_wr_position;
                    data_q <= phase_temp_wr_q6[q6_bank*64 +: 64];
                    if (!rst_n || clear || phase_frame_begin_fire)
                        valid_q <= 1'b0;
                    else
                        valid_q <= phase_temp_wr_commit;
                end
                assign phase_temp_bank_pending[q6_bank] = valid_q;
                assign bank_full_wr_en = valid_q;
                assign bank_wr_addr = position_q;
                assign bank_full_wr_data = data_q;
            end else begin : g_scalar_write_direct
                // phase_active is an elaboration constant, not a runtime
                // ownership signal. Legacy scalar writes retain their cycle.
                assign phase_temp_bank_pending[q6_bank] = 1'b0;
                assign bank_full_wr_en = phase_temp_wr_commit;
                assign bank_wr_addr = q6_ram_wr_addr;
                assign bank_full_wr_data = phase_temp_wr_q6[q6_bank*64 +: 64];
            end
            v5_p24_stem_stripe_q6_bank #(
                .DEPTH(MAX_POSITIONS), .ADDR_W(LOCAL_POS_W)
            ) u_q6_bank (
                .clk(clk),
                .wr_en(q6_wr_en && (q6_wr_bank == q6_bank)),
                .wr_addr(bank_wr_addr), .wr_lane(q6_wr_lane),
                .wr_data(stem_q6_value[15:0]),
                .wr_full_en(bank_full_wr_en),
                .wr_full_data(bank_full_wr_data),
                .rd_en(q6_ram_rd_en), .rd_addr(q6_ram_rd_addr),
                .rd_data_q(q6_bank_rd_data[q6_bank])
            );
            assign q6_valid_lane_vector[q6_bank*64 +: 64] =
                q6_bank_rd_data[q6_bank];
        end
    endgenerate

    // Phase-morph control is intentionally independent of the legacy stripe
    // capture counters.  Only the physical RAM ports above are shared.
    always_ff @(posedge clk) begin
        phase_frame_begin_done <= 1'b0;
        if (!rst_n || clear) begin
            phase_configured_q <= 1'b0;
            phase_fault_q <= 1'b0;
            phase_epoch_q <= '0;
            phase_global_row_start_q <= '0;
            phase_row_count_q <= '0;
            phase_position_count_q <= '0;
            phase_temp_position_count_q <= '0;
            phase_spill_writes_q <= '0;
            phase_temp_writes_q <= '0;
            phase_spill_complete_q <= 1'b0;
            phase_temp_complete_q <= 1'b0;
            phase_frame_begin_done <= 1'b0;
            phase_spill_rd_pending_q <= 1'b0;
            phase_spill_pending_position_q <= '0;
            phase_spill_rsp_valid_q <= 1'b0;
            phase_spill_wr_ptr_q <= 2'd0;
            phase_spill_rd_ptr_q <= 2'd0;
            phase_spill_out_ptr_q <= 2'd0;
            phase_spill_fifo_count_q <= 3'd0;
            phase_spill_reserved_q <= 3'd0;
            phase_spill_fifo_pos_q[0] <= '0;
            phase_spill_fifo_data_q[0] <= '0;
            phase_temp_rd_pending_q <= 1'b0;
            phase_temp_pending_position_q <= '0;
            phase_temp_rsp_valid_q <= 1'b0;
            phase_temp_rsp_position_q <= '0;
            phase_temp_cmd_wr_ptr_q <= 1'b0;
            phase_temp_cmd_rd_ptr_q <= 1'b0;
            phase_temp_cmd_count_q <= '0;
            phase_temp_pipe_count_q <= '0;
            phase_temp_issue_credit_q <= 1'b1;
        end else begin
            if (phase_frame_begin_fire) begin
                phase_frame_begin_done <= 1'b1;
                phase_configured_q <= phase_begin_geometry_ok;
                phase_fault_q <= !phase_begin_geometry_ok;
                phase_epoch_q <= phase_epoch;
                phase_global_row_start_q <= phase_global_row_start;
                phase_row_count_q <= phase_row_count;
                phase_position_count_q <=
                    POSITION_COUNT_W'(phase_begin_position_count);
                phase_temp_position_count_q <=
                    POSITION_COUNT_W'(phase_begin_temp_position_count);
                phase_spill_writes_q <= '0;
                phase_temp_writes_q <= '0;
                phase_spill_complete_q <= 1'b0;
                phase_temp_complete_q <= 1'b0;
                phase_spill_rd_pending_q <= 1'b0;
                phase_spill_rsp_valid_q <= 1'b0;
                phase_spill_wr_ptr_q <= 2'd0;
                phase_spill_rd_ptr_q <= 2'd0;
                phase_spill_out_ptr_q <= 2'd0;
                phase_spill_fifo_count_q <= 3'd0;
                phase_spill_reserved_q <= 3'd0;
                phase_temp_rd_pending_q <= 1'b0;
                phase_temp_rsp_valid_q <= 1'b0;
                phase_temp_cmd_wr_ptr_q <= 1'b0;
                phase_temp_cmd_rd_ptr_q <= 1'b0;
                phase_temp_cmd_count_q <= '0;
                phase_temp_pipe_count_q <= '0;
                phase_temp_issue_credit_q <= 1'b1;
            end else begin
                if (phase_spill_wr_fire) begin
                    phase_spill_writes_q <= phase_spill_writes_q + 1'b1;
                    if (!phase_spill_certificate_ok)
                        phase_fault_q <= 1'b1;
                end else if (phase_active && phase_configured_q &&
                             phase_spill_wr_valid)
                    phase_fault_q <= 1'b1;

                if (phase_spill_commit) begin
                    if (phase_configured_q && !phase_fault_q &&
                        (phase_spill_writes_q ==
                         phase_position_count_q))
                        phase_spill_complete_q <= 1'b1;
                    else
                        phase_fault_q <= 1'b1;
                end

                if (phase_temp_wr_commit) begin
                    phase_temp_writes_q <= phase_temp_writes_q + 1'b1;
                    if (phase_temp_writes_q + 1'b1 ==
                        phase_temp_position_count_q)
                        phase_temp_complete_q <= 1'b1;
                end else if (phase_temp_wr_fire) begin
                    // READY represents capacity only.  A malformed ordered
                    // position is consumed into a sticky fault but can never
                    // write RAM or advance the committed position ledger.
                    phase_fault_q <= 1'b1;
                end else if (phase_active && phase_spill_complete_q &&
                             !phase_temp_complete_q &&
                             phase_temp_wr_valid)
                    phase_fault_q <= 1'b1;

                if (phase_spill_fifo_push) begin
                    phase_spill_fifo_pos_q[phase_spill_wr_ptr_q] <=
                        phase_spill_pending_position_q;
                    phase_spill_fifo_data_q[phase_spill_wr_ptr_q] <=
                        spike_ram_rd_data;
                    phase_spill_wr_ptr_q <= phase_spill_wr_ptr_q + 2'd1;
                end
                if (phase_spill_rsp_pop)
                    phase_spill_rd_ptr_q <= phase_spill_rd_ptr_q + 2'd1;
                if (phase_spill_fifo_push && !phase_spill_rsp_valid_q)
                    phase_spill_out_ptr_q <= phase_spill_wr_ptr_q;
                else if (phase_spill_rsp_pop)
                    phase_spill_out_ptr_q <=
                        ((phase_spill_fifo_count_q == 3'd1) &&
                         !phase_spill_fifo_push) ?
                        2'd0 : (phase_spill_rd_ptr_q + 2'd1);
                unique case ({phase_spill_fifo_push, phase_spill_rsp_pop})
                    2'b10: begin
                        phase_spill_fifo_count_q <=
                            phase_spill_fifo_count_q + 3'd1;
                        phase_spill_rsp_valid_q <= 1'b1;
                    end
                    2'b01: begin
                        phase_spill_fifo_count_q <=
                            phase_spill_fifo_count_q - 3'd1;
                        phase_spill_rsp_valid_q <=
                            (phase_spill_fifo_count_q != 3'd1);
                    end
                    default: begin end
                endcase
                unique case ({phase_spill_rd_req_fire, phase_spill_rsp_pop})
                    2'b10: phase_spill_reserved_q <=
                        phase_spill_reserved_q + 3'd1;
                    2'b01: phase_spill_reserved_q <=
                        phase_spill_reserved_q - 3'd1;
                    default: begin end
                endcase
                phase_spill_rd_pending_q <= phase_spill_rd_req_fire;
                if (phase_spill_rd_req_fire)
                    phase_spill_pending_position_q <=
                        phase_spill_rd_req_position;

                if (phase_temp_response_slot_ready) begin
                    phase_temp_rsp_valid_q <= phase_temp_rd_pending_q;
                    if (phase_temp_rd_pending_q) begin
                        phase_temp_rsp_position_q <=
                            phase_temp_pending_position_q;
                    end
                end
                if (!phase_temp_rd_pending_q ||
                    phase_temp_response_slot_ready) begin
                    phase_temp_rd_pending_q <=
                        phase_temp_rd_req_fire;
                    if (phase_temp_rd_req_fire)
                        phase_temp_pending_position_q <=
                            phase_temp_cmd_position_q[
                                phase_temp_cmd_rd_ptr_q];
                end

                if (phase_temp_cmd_push) begin
                    phase_temp_cmd_position_q[phase_temp_cmd_wr_ptr_q] <=
                        phase_temp_rd_req_position;
                    phase_temp_cmd_wr_ptr_q <= ~phase_temp_cmd_wr_ptr_q;
                end
                if (phase_temp_cmd_pop)
                    phase_temp_cmd_rd_ptr_q <= ~phase_temp_cmd_rd_ptr_q;
                unique case ({phase_temp_cmd_push, phase_temp_cmd_pop})
                    2'b10: phase_temp_cmd_count_q <=
                        phase_temp_cmd_count_q + 1'b1;
                    2'b01: phase_temp_cmd_count_q <=
                        phase_temp_cmd_count_q - 1'b1;
                    default: phase_temp_cmd_count_q <=
                        phase_temp_cmd_count_q;
                endcase

                // Registered credit is derived only at this clock boundary;
                // a full response pipeline that drains exposes a new credit
                // on the following cycle.
                unique case ({phase_temp_rd_req_fire,
                              phase_temp_rsp_pop})
                    2'b10: begin
                        phase_temp_pipe_count_q <=
                            phase_temp_pipe_count_q + 1'b1;
                        phase_temp_issue_credit_q <=
                            ((phase_temp_pipe_count_q + 1'b1) != 2);
                    end
                    2'b01: begin
                        phase_temp_pipe_count_q <=
                            phase_temp_pipe_count_q - 1'b1;
                        phase_temp_issue_credit_q <= 1'b1;
                    end
                    default: begin
                        phase_temp_pipe_count_q <=
                            phase_temp_pipe_count_q;
                        phase_temp_issue_credit_q <=
                            (phase_temp_pipe_count_q != 2);
                    end
                endcase
            end
        end
    end

    always_ff @(posedge clk) begin
        frame_begin_done <= 1'b0;
        if (!rst_n || clear) begin
            configured_q <= 1'b0;
            complete_q <= 1'b0;
            fault_q <= 1'b0;
            global_row_start_q <= '0;
            row_count_q <= '0;
            position_count_q <= '0;
            global_position_base_q <= '0;
            spike_writes_q <= '0;
            q6_writes_q <= '0;
            expected_q6_writes_q <= '0;
            frame_begin_done <= 1'b0;
            accepted_spike_writes <= '0;
            accepted_q6_writes <= '0;
            spike_read_requests <= '0;
            spike_read_responses <= '0;
            identity_read_requests <= '0;
            identity_read_responses <= '0;
        end else begin
            if (frame_begin_fire) begin
                frame_begin_done <= 1'b1;
                configured_q <= 1'b0;
                complete_q <= 1'b0;
                global_row_start_q <= frame_global_row_start;
                row_count_q <= frame_row_count;
                position_count_q <=
                    POSITION_COUNT_W'(begin_position_count);
                global_position_base_q <=
                    GLOBAL_POS_W'(begin_global_position_base);
                spike_writes_q <= '0;
                q6_writes_q <= '0;
                expected_q6_writes_q <=
                    Q6_COUNT_W'(begin_position_count) << 4;
                accepted_spike_writes <= '0;
                accepted_q6_writes <= '0;
                spike_read_requests <= '0;
                spike_read_responses <= '0;
                identity_read_requests <= '0;
                identity_read_responses <= '0;
                if (begin_geometry_ok)
                    configured_q <= 1'b1;
                else
                    fault_q <= 1'b1;
            end

            if (!phase_active && stem_spike_valid) begin
                if (spike_capture_legal) begin
                    spike_writes_q <= spike_writes_q + 1'b1;
                    accepted_spike_writes <=
                        accepted_spike_writes + 64'd1;
                end else begin
                    fault_q <= 1'b1;
                end
            end
            if (!phase_active && stem_q6_valid) begin
                if (q6_capture_legal) begin
                    q6_writes_q <= q6_writes_q + 1'b1;
                    accepted_q6_writes <= accepted_q6_writes + 64'd1;
                end else begin
                    fault_q <= 1'b1;
                end
            end

            if (frame_commit_fire) begin
                // The stem asserts done in the same cycle as serialized lane
                // 15 of the final position.  A supervisor may therefore use
                // done directly as commit; include legal writes accepted on
                // this edge in the completeness decision.
                if ((spike_writes_q + (spike_wr_en ? 1 : 0) ==
                        position_count_q) &&
                    (q6_writes_q + (q6_wr_en ? 1 : 0) ==
                        expected_q6_writes_q)) begin
                    complete_q <= 1'b1;
                end else begin
                    fault_q <= 1'b1;
                end
            end

            if (spike_req_fire)
                spike_read_requests <= spike_read_requests + 64'd1;
            if (spike_rd_rsp_valid && spike_rd_rsp_ready)
                spike_read_responses <= spike_read_responses + 64'd1;
            if (identity_req_fire)
                identity_read_requests <= identity_read_requests + 64'd1;
            if (identity_rd_rsp_valid && identity_rd_rsp_ready)
                identity_read_responses <= identity_read_responses + 64'd1;

            // Coordinates outside the committed geometry are protocol errors,
            // rather than indefinitely backpressured requests.
            if (complete_q && !fault_q && spike_rd_req_valid &&
                ((spike_rd_req_row >= row_count_q) ||
                 (spike_rd_req_column >= STRIPE_WIDTH) ||
                 (spike_req_address_calc >= position_count_q)))
                fault_q <= 1'b1;
            if (complete_q && !fault_q && identity_rd_req_valid &&
                (identity_rd_req_position >= position_count_q))
                fault_q <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || frame_begin_fire) begin
            spike_rd_pending_q <= 1'b0;
            spike_rsp_valid_q <= 1'b0;
            spike_pending_row_q <= '0;
            spike_pending_column_q <= '0;
            spike_rsp_row_q <= '0;
            spike_rsp_column_q <= '0;
            spike_rsp_data_q <= '0;
        end else begin
            if (!spike_rsp_valid_q || spike_rd_rsp_ready) begin
                spike_rsp_valid_q <= spike_rd_pending_q;
                if (spike_rd_pending_q) begin
                    spike_rsp_row_q <= spike_pending_row_q;
                    spike_rsp_column_q <= spike_pending_column_q;
                    spike_rsp_data_q <= spike_ram_rd_data;
                end
            end
            if (spike_pipeline_ready) begin
                spike_rd_pending_q <= spike_req_fire;
                if (spike_req_fire) begin
                    spike_pending_row_q <= spike_rd_req_row;
                    spike_pending_column_q <= spike_rd_req_column;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || frame_begin_fire) begin
            identity_rd_pending_q <= 1'b0;
            identity_rsp_valid_q <= 1'b0;
            identity_pending_position_q <= '0;
            identity_rsp_position_q <= '0;
        end else begin
            if (!identity_rsp_valid_q || identity_rd_rsp_ready) begin
                identity_rsp_valid_q <= identity_rd_pending_q;
                if (identity_rd_pending_q) begin
                    identity_rsp_position_q <=
                        identity_pending_position_q;
                end
            end
            if (identity_pipeline_ready) begin
                identity_rd_pending_q <= identity_req_fire;
                if (identity_req_fire)
                    identity_pending_position_q <=
                        identity_rd_req_position;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((GLOBAL_ROWS != 112) || (STRIPE_WIDTH != 112) ||
            (MAX_STRIPE_ROWS != 28) || (MAX_POSITIONS != 3136))
            $fatal(1, "P24_STEM_STRIPE_BUFFER_STATIC_CONTRACT");
    end

    property phase_temp_bad_position_faults_p;
        @(posedge clk) disable iff (!rst_n || clear)
        phase_temp_wr_fire && !phase_temp_wr_contract_ok
        |=> phase_fault_q;
    endproperty
    assert property (phase_temp_bad_position_faults_p)
        else $fatal(1, "P24_STEM_PHASE_TEMP_BAD_POSITION_NOT_FAULTED");

    property phase_temp_bad_position_never_commits_p;
        @(posedge clk) disable iff (!rst_n || clear)
        phase_temp_wr_fire && !phase_temp_wr_contract_ok
        |-> !phase_temp_wr_commit;
    endproperty
    assert property (phase_temp_bad_position_never_commits_p)
        else $fatal(1, "P24_STEM_PHASE_TEMP_BAD_POSITION_COMMITTED");

    property phase_temp_commit_contract_p;
        @(posedge clk) disable iff (!rst_n || clear)
        phase_temp_wr_commit |-> phase_temp_wr_contract_ok;
    endproperty
    assert property (phase_temp_commit_contract_p)
        else $fatal(1, "P24_STEM_PHASE_TEMP_COMMIT_WITHOUT_CONTRACT");

    always_ff @(posedge clk) if (rst_n && !clear && phase_temp_wr_ready)
        if (!(phase_temp_writes_q < phase_temp_position_count_q))
            $fatal(1, "P24_STEM_TEMP_CAPACITY_INVARIANT");

    property phase_temp_public_completion_drained_p;
        @(posedge clk) disable iff (!rst_n || clear)
        phase_temp_complete |-> !phase_temp_write_pending;
    endproperty
    assert property (phase_temp_public_completion_drained_p)
        else $fatal(1, "P24_STEM_PHASE_WRITE_NOT_DRAINED");

    property phase_temp_banks_atomic_p;
        @(posedge clk) disable iff (!rst_n || clear)
        (phase_temp_bank_pending == '0) || (&phase_temp_bank_pending);
    endproperty
    assert property (phase_temp_banks_atomic_p)
        else $fatal(1, "P24_STEM_PHASE_WRITE_BANK_TOKEN_MISMATCH");

    logic held_spike_rsp_q;
    logic [LOCAL_ROW_W-1:0] held_spike_row_q;
    logic [COLUMN_W-1:0] held_spike_column_q;
    logic [71:0] held_spike_data_q;
    logic held_identity_rsp_q;
    logic [LOCAL_POS_W-1:0] held_identity_position_q;
    logic [383:0] held_identity_q6_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            held_spike_rsp_q <= 1'b0;
            held_identity_rsp_q <= 1'b0;
        end else begin
            if (held_spike_rsp_q &&
                ((!spike_rd_rsp_valid) ||
                 (spike_rd_rsp_row !== held_spike_row_q) ||
                 (spike_rd_rsp_column !== held_spike_column_q) ||
                 (spike_rd_rsp_data !== held_spike_data_q)))
                $fatal(1, "P24_STEM_STRIPE_SPIKE_RESPONSE_UNSTABLE");
            held_spike_rsp_q <= spike_rd_rsp_valid &&
                                !spike_rd_rsp_ready;
            if (spike_rd_rsp_valid && !spike_rd_rsp_ready) begin
                held_spike_row_q <= spike_rd_rsp_row;
                held_spike_column_q <= spike_rd_rsp_column;
                held_spike_data_q <= spike_rd_rsp_data;
            end

            if (held_identity_rsp_q &&
                ((!identity_rd_rsp_valid) ||
                 (identity_rd_rsp_position !==
                    held_identity_position_q) ||
                 (identity_rd_rsp_q6 !== held_identity_q6_q)))
                $fatal(1, "P24_STEM_STRIPE_IDENTITY_RESPONSE_UNSTABLE");
            held_identity_rsp_q <= identity_rd_rsp_valid &&
                                   !identity_rd_rsp_ready;
            if (identity_rd_rsp_valid && !identity_rd_rsp_ready) begin
                held_identity_position_q <= identity_rd_rsp_position;
                held_identity_q6_q <= identity_rd_rsp_q6;
            end

            if (identity_rd_rsp_valid &&
                ((identity_rd_rsp_tile != 0) ||
                 (identity_rd_rsp_valid_lanes != 16) ||
                 (identity_rd_rsp_q6[383:256] != 0)))
                $fatal(1, "P24_STEM_STRIPE_IDENTITY_PADDING_CONTRACT");
            if (phase_active && !phase_fault_q) begin
                if (phase_spill_rsp_valid_q !== (phase_spill_fifo_count_q != 0))
                    $fatal(1, "P24_STEM_PHASE_SPILL_FIFO_NONEMPTY_DRIFT");
                if (phase_spill_rsp_valid_q &&
                    (phase_spill_out_ptr_q !== phase_spill_rd_ptr_q))
                    $fatal(1, "P24_STEM_PHASE_SPILL_OUT_PTR_DRIFT");
                if (phase_spill_reserved_q !==
                    (phase_spill_fifo_count_q + phase_spill_rd_pending_q))
                    $fatal(1, "P24_STEM_PHASE_SPILL_CREDIT_MISMATCH");
                if (phase_spill_reserved_q > 3'd4)
                    $fatal(1, "P24_STEM_PHASE_SPILL_CREDIT_OVERFLOW");
            end
            if (frame_complete &&
                ((!configured) || fault ||
                 (accepted_spike_writes != active_position_count) ||
                 (accepted_q6_writes !=
                    (64'(active_position_count) << 4))))
                $fatal(1, "P24_STEM_STRIPE_COMPLETE_ACCOUNTING");
        end
    end
    // synthesis translate_on
`endif
endmodule
