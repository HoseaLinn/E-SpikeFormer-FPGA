`timescale 1ns/1ps

// Production-intent resident Stem preloader for the P24 logical dual-Core.
//
// The external side is the production logical 64-byte read-client contract:
// exactly one command may be outstanding and every accepted command returns
// one non-backpressurable 512-bit response.  The resident side directly
// drives the three preload ports of v5_p24_dual_core_fullchain.
//
// DDR record layout is deliberately explicit and checked before a record is
// exposed to the resident memories:
//   image        : 3,136 records, 16 * unsigned30, upper 32 bits zero;
//   Stem weights :    49 records, 16 * signed30,   upper 32 bits zero;
//   Stem biases  :     2 records,  8 * signed48,  upper 128 bits zero.
//
// Two record slots decouple the 16/8-cycle resident writes from DDR response
// latency.  There is still only one physical DDR request outstanding.  A
// first (cold) run loads image plus static Stem parameters.  Later (warm)
// runs load only the image; static_loaded survives soft clear and is removed
// only by the hard reset rst_n.
module v5_p24_stem_ddr_preloader #(
    parameter logic [63:0] STEM_WEIGHT_BASE_ADDR =
        64'h0000_0000_1f04_0000,
    parameter logic [63:0] STEM_BIAS_BASE_ADDR =
        64'h0000_0000_1f04_1000,
    parameter integer IMAGE_RECORDS = 3136,
    parameter integer STEM_WEIGHT_RECORDS = 49,
    parameter integer STEM_BIAS_RECORDS = 2,
    parameter integer ENABLE_IMAGE_BURST = 0
)(
    input  logic clk,
    input  logic rst_n,

    input  logic clear,
    output logic clear_ready,
    input  logic start_valid,
    output logic start_ready,
    input  logic [63:0] image_base_addr,

    output logic busy,
    output logic done,
    output logic fault,
    output logic static_loaded,
    output logic cold_load_active,

    // Production logical 64-byte read client.  Responses have no ready.
    output logic rd_cmd_valid,
    input  logic rd_cmd_ready,
    output logic [63:0] rd_cmd_addr,
    output logic [15:0] rd_cmd_bytes,
    input  logic rd_rsp_valid,
    input  logic [511:0] rd_rsp_data,
    input  logic rd_rsp_error,

    // Resident Stem image port: 50,176 unsigned30 pixels.
    output logic stem_image_wr_valid,
    input  logic stem_image_wr_ready,
    output logic [15:0] stem_image_wr_addr,
    output logic [29:0] stem_image_wr_data,

    // Resident Stem weight port: 784 signed30 coefficients.
    output logic stem_weight_wr_valid,
    input  logic stem_weight_wr_ready,
    output logic [9:0] stem_weight_wr_addr,
    output logic [29:0] stem_weight_wr_data,

    // Resident Stem bias port: 16 signed48 values.
    output logic stem_bias_wr_valid,
    input  logic stem_bias_wr_ready,
    output logic [3:0] stem_bias_wr_addr,
    output logic signed [47:0] stem_bias_wr_data,

    // Per-run evidence counters.  They are cleared by start or soft clear.
    output logic [63:0] preload_cycles,
    output logic [63:0] ddr_commands,
    output logic [63:0] ddr_responses,
    output logic [63:0] image_records_loaded,
    output logic [63:0] stem_weight_records_loaded,
    output logic [63:0] stem_bias_records_loaded,
    output logic [63:0] image_words_written,
    output logic [63:0] stem_weight_words_written,
    output logic [63:0] stem_bias_values_written,
    output logic rd_outstanding
);
    localparam logic [1:0] PH_IMAGE  = 2'd0;
    localparam logic [1:0] PH_WEIGHT = 2'd1;
    localparam logic [1:0] PH_BIAS   = 2'd2;

    localparam logic [1:0] BUF_EMPTY    = 2'd0;
    localparam logic [1:0] BUF_RESERVED = 2'd1;
    localparam logic [1:0] BUF_FULL     = 2'd2;

    typedef enum logic [1:0] {
        S_IDLE,
        S_RUN,
        S_FAULT
    } state_t;

    localparam int B_PRE_IDLE  = 0;
    localparam int B_PRE_RUN   = 1;
    localparam int B_PRE_FAULT = 2;
    localparam logic [2:0] OH_PRE_IDLE = 3'b001;

    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [2:0] state_oh_q;
    logic [2:0] state_oh_d;
    state_t state_q;
    logic fault_q;
    logic done_q;
    logic static_loaded_q;
    logic cold_load_q;
    logic [63:0] image_base_q;

    logic [1:0] issue_phase_q;
    logic [11:0] issue_record_q;
    logic all_commands_issued_q;

    logic [1:0] buffer_state_q [0:1];
    logic [1:0] buffer_phase_q [0:1];
    logic [11:0] buffer_record_q [0:1];
    logic [511:0] buffer_data_q [0:1];
    logic issue_pointer_q;
    logic consume_pointer_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic consume_pointer_ctrl_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic run_nofault_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [1:0] slot_empty_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [1:0] slot_any_full_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [1:0] slot_img_full_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [1:0] slot_wgt_full_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic [1:0] slot_bias_full_q;
    logic response_pointer_q;
    logic outstanding_q;
    logic [3:0] unpack_index_q;

    // The non-backpressurable DDR response is captured into its already
    // RESERVED slot before any result of the 512-bit layout check is allowed
    // to affect global control.  These registers form the local validation
    // boundary: a valid response can commit in parallel with issue of the
    // next command, while a registered reject suppresses that issue.
    logic response_validation_pending_q;
    logic response_validation_has_slot_q;
    logic response_validation_pointer_q;
    logic [1:0] response_validation_phase_q;
    logic response_validation_transport_error_q;
    logic response_validation_layout_ok_q;
    // Collapse the complete response certificate at the capture boundary.
    // The following-cycle commit FSM consumes this one local bit instead of
    // rebuilding a path from slot ownership, RRESP and the 512-bit layout
    // check into its state-register enables.
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic response_validation_reject_q;
    logic response_validation_reject;

    logic [1:0] consume_buffer_state;
    logic [1:0] consume_phase;
    logic [11:0] consume_record;
    logic [511:0] consume_data;
    logic consume_full;
    logic unpack_valid;
    logic unpack_ready;
    logic unpack_fire;
    logic final_unpack_fire;

    logic command_fire;
    logic clear_fire;
    logic response_layout_ok_now;
    logic response_fault_event;

    logic legacy_clear_ready, legacy_start_ready, legacy_busy, legacy_done;
    logic legacy_fault, legacy_static_loaded, legacy_cold_load_active;
    logic legacy_rd_cmd_valid;
    logic [63:0] legacy_rd_cmd_addr;
    logic [15:0] legacy_rd_cmd_bytes;
    logic legacy_stem_image_wr_valid;
    logic [15:0] legacy_stem_image_wr_addr;
    logic [29:0] legacy_stem_image_wr_data;
    logic legacy_stem_weight_wr_valid;
    logic [9:0] legacy_stem_weight_wr_addr;
    logic [29:0] legacy_stem_weight_wr_data;
    logic legacy_stem_bias_wr_valid;
    logic [3:0] legacy_stem_bias_wr_addr;
    logic signed [47:0] legacy_stem_bias_wr_data;
    logic [63:0] legacy_preload_cycles, legacy_ddr_commands, legacy_ddr_responses;
    logic [63:0] legacy_image_records_loaded, legacy_stem_weight_records_loaded;
    logic [63:0] legacy_stem_bias_records_loaded, legacy_image_words_written;
    logic [63:0] legacy_stem_weight_words_written, legacy_stem_bias_values_written;
    logic legacy_rd_outstanding;

    logic burst_clear_ready, burst_start_ready, burst_busy, burst_done;
    logic burst_fault, burst_static_loaded, burst_cold_load_active;
    logic burst_rd_cmd_valid;
    logic [63:0] burst_rd_cmd_addr;
    logic [15:0] burst_rd_cmd_bytes;
    logic burst_stem_image_wr_valid;
    logic [15:0] burst_stem_image_wr_addr;
    logic [29:0] burst_stem_image_wr_data;
    logic burst_stem_weight_wr_valid;
    logic [9:0] burst_stem_weight_wr_addr;
    logic [29:0] burst_stem_weight_wr_data;
    logic burst_stem_bias_wr_valid;
    logic [3:0] burst_stem_bias_wr_addr;
    logic signed [47:0] burst_stem_bias_wr_data;
    logic [63:0] burst_preload_cycles, burst_ddr_commands, burst_ddr_responses;
    logic [63:0] burst_image_records_loaded, burst_stem_weight_records_loaded;
    logic [63:0] burst_stem_bias_records_loaded, burst_image_words_written;
    logic [63:0] burst_stem_weight_words_written, burst_stem_bias_values_written;
    logic burst_rd_outstanding;

    assign clear_ready = (ENABLE_IMAGE_BURST != 0) ? burst_clear_ready : legacy_clear_ready;
    assign start_ready = (ENABLE_IMAGE_BURST != 0) ? burst_start_ready : legacy_start_ready;
    assign busy = (ENABLE_IMAGE_BURST != 0) ? burst_busy : legacy_busy;
    assign done = (ENABLE_IMAGE_BURST != 0) ? burst_done : legacy_done;
    assign fault = (ENABLE_IMAGE_BURST != 0) ? burst_fault : legacy_fault;
    assign static_loaded = (ENABLE_IMAGE_BURST != 0) ? burst_static_loaded : legacy_static_loaded;
    assign cold_load_active = (ENABLE_IMAGE_BURST != 0) ? burst_cold_load_active : legacy_cold_load_active;
    assign rd_cmd_valid = (ENABLE_IMAGE_BURST != 0) ? burst_rd_cmd_valid : legacy_rd_cmd_valid;
    assign rd_cmd_addr = (ENABLE_IMAGE_BURST != 0) ? burst_rd_cmd_addr : legacy_rd_cmd_addr;
    assign rd_cmd_bytes = (ENABLE_IMAGE_BURST != 0) ? burst_rd_cmd_bytes : legacy_rd_cmd_bytes;
    assign stem_image_wr_valid = (ENABLE_IMAGE_BURST != 0) ? burst_stem_image_wr_valid : legacy_stem_image_wr_valid;
    assign stem_image_wr_addr = (ENABLE_IMAGE_BURST != 0) ? burst_stem_image_wr_addr : legacy_stem_image_wr_addr;
    assign stem_image_wr_data = (ENABLE_IMAGE_BURST != 0) ? burst_stem_image_wr_data : legacy_stem_image_wr_data;
    assign stem_weight_wr_valid = (ENABLE_IMAGE_BURST != 0) ? burst_stem_weight_wr_valid : legacy_stem_weight_wr_valid;
    assign stem_weight_wr_addr = (ENABLE_IMAGE_BURST != 0) ? burst_stem_weight_wr_addr : legacy_stem_weight_wr_addr;
    assign stem_weight_wr_data = (ENABLE_IMAGE_BURST != 0) ? burst_stem_weight_wr_data : legacy_stem_weight_wr_data;
    assign stem_bias_wr_valid = (ENABLE_IMAGE_BURST != 0) ? burst_stem_bias_wr_valid : legacy_stem_bias_wr_valid;
    assign stem_bias_wr_addr = (ENABLE_IMAGE_BURST != 0) ? burst_stem_bias_wr_addr : legacy_stem_bias_wr_addr;
    assign stem_bias_wr_data = (ENABLE_IMAGE_BURST != 0) ? burst_stem_bias_wr_data : legacy_stem_bias_wr_data;
    assign preload_cycles = (ENABLE_IMAGE_BURST != 0) ? burst_preload_cycles : legacy_preload_cycles;
    assign ddr_commands = (ENABLE_IMAGE_BURST != 0) ? burst_ddr_commands : legacy_ddr_commands;
    assign ddr_responses = (ENABLE_IMAGE_BURST != 0) ? burst_ddr_responses : legacy_ddr_responses;
    assign image_records_loaded = (ENABLE_IMAGE_BURST != 0) ? burst_image_records_loaded : legacy_image_records_loaded;
    assign stem_weight_records_loaded = (ENABLE_IMAGE_BURST != 0) ? burst_stem_weight_records_loaded : legacy_stem_weight_records_loaded;
    assign stem_bias_records_loaded = (ENABLE_IMAGE_BURST != 0) ? burst_stem_bias_records_loaded : legacy_stem_bias_records_loaded;
    assign image_words_written = (ENABLE_IMAGE_BURST != 0) ? burst_image_words_written : legacy_image_words_written;
    assign stem_weight_words_written = (ENABLE_IMAGE_BURST != 0) ? burst_stem_weight_words_written : legacy_stem_weight_words_written;
    assign stem_bias_values_written = (ENABLE_IMAGE_BURST != 0) ? burst_stem_bias_values_written : legacy_stem_bias_values_written;
    assign rd_outstanding = (ENABLE_IMAGE_BURST != 0) ? burst_rd_outstanding : legacy_rd_outstanding;

    generate
    if (ENABLE_IMAGE_BURST == 0) begin : g_legacy_single_record

    assign response_validation_reject = response_validation_reject_q;

    always_comb begin
        state_q = S_FAULT;
        case (1'b1)
            state_oh_q[B_PRE_IDLE]:  state_q = S_IDLE;
            state_oh_q[B_PRE_RUN]:   state_q = S_RUN;
            state_oh_q[B_PRE_FAULT]: state_q = S_FAULT;
            default:                 state_q = S_FAULT;
        endcase
    end

    assign legacy_clear_ready = rst_n && !outstanding_q &&
                                !response_validation_pending_q;
    assign clear_fire = clear && legacy_clear_ready;
    assign legacy_start_ready = rst_n && !clear && state_oh_q[B_PRE_IDLE] &&
                                !fault_q && !outstanding_q &&
                                !response_validation_pending_q &&
                                (&slot_empty_q);

    assign legacy_busy = state_oh_q[B_PRE_RUN];
    assign legacy_done = done_q;
    assign legacy_fault = fault_q;
    assign legacy_static_loaded = static_loaded_q;
    assign legacy_cold_load_active = state_oh_q[B_PRE_RUN] && cold_load_q;
    assign legacy_rd_outstanding = outstanding_q;

    wire issue_slot_empty_c = issue_pointer_q ? slot_empty_q[1] : slot_empty_q[0];
    assign legacy_rd_cmd_bytes = 16'd64;
    assign legacy_rd_cmd_valid = run_nofault_q && !clear &&
                                 !response_validation_reject_q &&
                                 !all_commands_issued_q && !outstanding_q &&
                                 issue_slot_empty_c;
    assign command_fire = legacy_rd_cmd_valid && rd_cmd_ready;

    always_comb begin
        legacy_rd_cmd_addr = 64'd0;
        unique case (issue_phase_q)
            PH_IMAGE:
                legacy_rd_cmd_addr = image_base_q +
                                     (64'(issue_record_q) << 6);
            PH_WEIGHT:
                legacy_rd_cmd_addr = STEM_WEIGHT_BASE_ADDR +
                                     (64'(issue_record_q) << 6);
            PH_BIAS:
                legacy_rd_cmd_addr = STEM_BIAS_BASE_ADDR +
                                     (64'(issue_record_q) << 6);
            default:
                legacy_rd_cmd_addr = 64'd0;
        endcase
    end

    always_comb begin
        response_layout_ok_now = 1'b0;
        if (outstanding_q) begin
            unique case (buffer_phase_q[response_pointer_q])
                PH_IMAGE,
                PH_WEIGHT: response_layout_ok_now =
                    (rd_rsp_data[511:480] == 32'd0);
                PH_BIAS: response_layout_ok_now =
                    (rd_rsp_data[511:384] == 128'd0);
                default: response_layout_ok_now = 1'b0;
            endcase
        end
    end

    always_comb begin
        if (consume_pointer_q) begin
            consume_buffer_state = buffer_state_q[1];
            consume_phase = buffer_phase_q[1];
            consume_record = buffer_record_q[1];
            consume_data = buffer_data_q[1];
        end else begin
            consume_buffer_state = buffer_state_q[0];
            consume_phase = buffer_phase_q[0];
            consume_record = buffer_record_q[0];
            consume_data = buffer_data_q[0];
        end
    end

    assign consume_full = consume_pointer_ctrl_q ? slot_any_full_q[1] : slot_any_full_q[0];
    wire slot_img_sel  = consume_pointer_ctrl_q ? slot_img_full_q[1]  : slot_img_full_q[0];
    wire slot_wgt_sel  = consume_pointer_ctrl_q ? slot_wgt_full_q[1]  : slot_wgt_full_q[0];
    wire slot_bias_sel = consume_pointer_ctrl_q ? slot_bias_full_q[1] : slot_bias_full_q[0];
    wire unpack_img_nc  = run_nofault_q && !response_validation_reject_q && slot_img_sel;
    wire unpack_wgt_nc  = run_nofault_q && !response_validation_reject_q && slot_wgt_sel;
    wire unpack_bias_nc = run_nofault_q && !response_validation_reject_q && slot_bias_sel;
    assign unpack_valid = run_nofault_q && !response_validation_reject_q && consume_full && !clear;

    always_comb begin
        legacy_stem_image_wr_valid = unpack_img_nc && !clear;
        legacy_stem_image_wr_addr = 16'd0;
        legacy_stem_image_wr_data = 30'd0;
        legacy_stem_weight_wr_valid = unpack_wgt_nc && !clear;
        legacy_stem_weight_wr_addr = 10'd0;
        legacy_stem_weight_wr_data = 30'd0;
        legacy_stem_bias_wr_valid = unpack_bias_nc && !clear;
        legacy_stem_bias_wr_addr = 4'd0;
        legacy_stem_bias_wr_data = 48'sd0;
        unpack_ready = 1'b0;

        unique case (consume_phase)
            PH_IMAGE: begin
                legacy_stem_image_wr_addr =
                    {consume_record, 4'b0000} + 16'(unpack_index_q);
                legacy_stem_image_wr_data =
                    consume_data[unpack_index_q*30 +: 30];
                unpack_ready = stem_image_wr_ready;
            end
            PH_WEIGHT: begin
                legacy_stem_weight_wr_addr =
                    10'((consume_record << 4) + unpack_index_q);
                legacy_stem_weight_wr_data =
                    consume_data[unpack_index_q*30 +: 30];
                unpack_ready = stem_weight_wr_ready;
            end
            PH_BIAS: begin
                legacy_stem_bias_wr_addr =
                    4'((consume_record << 3) + unpack_index_q);
                legacy_stem_bias_wr_data =
                    $signed(consume_data[unpack_index_q*48 +: 48]);
                unpack_ready = stem_bias_wr_ready;
            end
            default: begin
            end
        endcase
    end

    assign unpack_fire = unpack_valid && unpack_ready;
    assign final_unpack_fire = unpack_fire &&
        ((!cold_load_q && (consume_phase == PH_IMAGE) &&
          (consume_record == IMAGE_RECORDS-1) &&
          (unpack_index_q == 4'd15)) ||
         (cold_load_q && (consume_phase == PH_BIAS) &&
          (consume_record == STEM_BIAS_RECORDS-1) &&
          (unpack_index_q == 4'd7)));

    always_comb begin
        state_oh_d = state_oh_q;
        if (clear_fire) begin
            state_oh_d = OH_PRE_IDLE;
        end else begin
            if (start_valid && legacy_start_ready)
                state_oh_d = 3'b010;
            if (command_fire &&
                (issue_phase_q != PH_IMAGE) &&
                (issue_phase_q != PH_WEIGHT) &&
                (issue_phase_q != PH_BIAS))
                state_oh_d = 3'b100;
            if (response_validation_pending_q &&
                (response_validation_reject ||
                 ((response_validation_phase_q != PH_IMAGE) &&
                  (response_validation_phase_q != PH_WEIGHT) &&
                  (response_validation_phase_q != PH_BIAS))))
                state_oh_d = 3'b100;
            if (final_unpack_fire)
                state_oh_d = 3'b001;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n)
            state_oh_q <= OH_PRE_IDLE;
        else
            state_oh_q <= state_oh_d;
    end

    always_ff @(posedge clk) begin
        done_q <= 1'b0;
        response_fault_event <= 1'b0;

        if (!rst_n) begin
            fault_q <= 1'b0;
            run_nofault_q <= 1'b0;
            done_q <= 1'b0;
            static_loaded_q <= 1'b0;
            cold_load_q <= 1'b0;
            image_base_q <= 64'h0000_0000_1f00_0000;
            issue_phase_q <= PH_IMAGE;
            issue_record_q <= 12'd0;
            all_commands_issued_q <= 1'b0;
            buffer_state_q[0] <= BUF_EMPTY;
            buffer_state_q[1] <= BUF_EMPTY;
            slot_empty_q <= 2'b11;
            slot_any_full_q <= 2'b00;
            slot_img_full_q <= 2'b00;
            slot_wgt_full_q <= 2'b00;
            slot_bias_full_q <= 2'b00;
            buffer_phase_q[0] <= PH_IMAGE;
            buffer_phase_q[1] <= PH_IMAGE;
            buffer_record_q[0] <= 12'd0;
            buffer_record_q[1] <= 12'd0;
            buffer_data_q[0] <= 512'd0;
            buffer_data_q[1] <= 512'd0;
            issue_pointer_q <= 1'b0;
            consume_pointer_q <= 1'b0;
            consume_pointer_ctrl_q <= 1'b0;
            response_pointer_q <= 1'b0;
            outstanding_q <= 1'b0;
            unpack_index_q <= 4'd0;
            response_validation_pending_q <= 1'b0;
            response_validation_has_slot_q <= 1'b0;
            response_validation_pointer_q <= 1'b0;
            response_validation_phase_q <= PH_IMAGE;
            response_validation_transport_error_q <= 1'b0;
            response_validation_layout_ok_q <= 1'b0;
            response_validation_reject_q <= 1'b0;
            response_fault_event <= 1'b0;
            legacy_preload_cycles <= 64'd0;
            legacy_ddr_commands <= 64'd0;
            legacy_ddr_responses <= 64'd0;
            legacy_image_records_loaded <= 64'd0;
            legacy_stem_weight_records_loaded <= 64'd0;
            legacy_stem_bias_records_loaded <= 64'd0;
            legacy_image_words_written <= 64'd0;
            legacy_stem_weight_words_written <= 64'd0;
            legacy_stem_bias_values_written <= 64'd0;
        end else if (clear_fire) begin
            fault_q <= 1'b0;
            run_nofault_q <= 1'b0;
            cold_load_q <= 1'b0;
            issue_phase_q <= PH_IMAGE;
            issue_record_q <= 12'd0;
            all_commands_issued_q <= 1'b0;
            buffer_state_q[0] <= BUF_EMPTY;
            buffer_state_q[1] <= BUF_EMPTY;
            slot_empty_q <= 2'b11;
            slot_any_full_q <= 2'b00;
            slot_img_full_q <= 2'b00;
            slot_wgt_full_q <= 2'b00;
            slot_bias_full_q <= 2'b00;
            issue_pointer_q <= 1'b0;
            consume_pointer_q <= 1'b0;
            consume_pointer_ctrl_q <= 1'b0;
            response_pointer_q <= 1'b0;
            outstanding_q <= 1'b0;
            unpack_index_q <= 4'd0;
            response_validation_pending_q <= 1'b0;
            response_validation_has_slot_q <= 1'b0;
            response_validation_pointer_q <= 1'b0;
            response_validation_phase_q <= PH_IMAGE;
            response_validation_transport_error_q <= 1'b0;
            response_validation_layout_ok_q <= 1'b0;
            response_validation_reject_q <= 1'b0;
            response_fault_event <= 1'b0;
            legacy_preload_cycles <= 64'd0;
            legacy_ddr_commands <= 64'd0;
            legacy_ddr_responses <= 64'd0;
            legacy_image_records_loaded <= 64'd0;
            legacy_stem_weight_records_loaded <= 64'd0;
            legacy_stem_bias_records_loaded <= 64'd0;
            legacy_image_words_written <= 64'd0;
            legacy_stem_weight_words_written <= 64'd0;
            legacy_stem_bias_values_written <= 64'd0;
        end else begin
            if (state_oh_q[B_PRE_RUN] && !clear)
                legacy_preload_cycles <= legacy_preload_cycles + 64'd1;

            if (start_valid && legacy_start_ready) begin
                fault_q <= 1'b0;
                run_nofault_q <= 1'b1;
                cold_load_q <= !static_loaded_q;
                image_base_q <= image_base_addr;
                issue_phase_q <= PH_IMAGE;
                issue_record_q <= 12'd0;
                all_commands_issued_q <= 1'b0;
                buffer_state_q[0] <= BUF_EMPTY;
                buffer_state_q[1] <= BUF_EMPTY;
                slot_empty_q <= 2'b11;
                slot_any_full_q <= 2'b00;
                slot_img_full_q <= 2'b00;
                slot_wgt_full_q <= 2'b00;
                slot_bias_full_q <= 2'b00;
                issue_pointer_q <= 1'b0;
                consume_pointer_q <= 1'b0;
                consume_pointer_ctrl_q <= 1'b0;
                response_pointer_q <= 1'b0;
                outstanding_q <= 1'b0;
                unpack_index_q <= 4'd0;
                response_validation_pending_q <= 1'b0;
                response_validation_has_slot_q <= 1'b0;
                response_validation_pointer_q <= 1'b0;
                response_validation_phase_q <= PH_IMAGE;
                response_validation_transport_error_q <= 1'b0;
                response_validation_layout_ok_q <= 1'b0;
                response_validation_reject_q <= 1'b0;
                legacy_preload_cycles <= 64'd0;
                legacy_ddr_commands <= 64'd0;
                legacy_ddr_responses <= 64'd0;
                legacy_image_records_loaded <= 64'd0;
                legacy_stem_weight_records_loaded <= 64'd0;
                legacy_stem_bias_records_loaded <= 64'd0;
                legacy_image_words_written <= 64'd0;
                legacy_stem_weight_words_written <= 64'd0;
                legacy_stem_bias_values_written <= 64'd0;
            end

            if (command_fire) begin
                buffer_state_q[issue_pointer_q] <= BUF_RESERVED;
                slot_empty_q[issue_pointer_q] <= 1'b0;
                slot_any_full_q[issue_pointer_q] <= 1'b0;
                slot_img_full_q[issue_pointer_q] <= 1'b0;
                slot_wgt_full_q[issue_pointer_q] <= 1'b0;
                slot_bias_full_q[issue_pointer_q] <= 1'b0;
                buffer_phase_q[issue_pointer_q] <= issue_phase_q;
                buffer_record_q[issue_pointer_q] <= issue_record_q;
                response_pointer_q <= issue_pointer_q;
                issue_pointer_q <= !issue_pointer_q;
                outstanding_q <= 1'b1;
                legacy_ddr_commands <= legacy_ddr_commands + 64'd1;

                unique case (issue_phase_q)
                    PH_IMAGE: begin
                        if (issue_record_q == IMAGE_RECORDS-1) begin
                            if (cold_load_q) begin
                                issue_phase_q <= PH_WEIGHT;
                                issue_record_q <= 12'd0;
                            end else begin
                                all_commands_issued_q <= 1'b1;
                            end
                        end else begin
                            issue_record_q <= issue_record_q + 12'd1;
                        end
                    end
                    PH_WEIGHT: begin
                        if (issue_record_q == STEM_WEIGHT_RECORDS-1) begin
                            issue_phase_q <= PH_BIAS;
                            issue_record_q <= 12'd0;
                        end else begin
                            issue_record_q <= issue_record_q + 12'd1;
                        end
                    end
                    PH_BIAS: begin
                        if (issue_record_q == STEM_BIAS_RECORDS-1)
                            all_commands_issued_q <= 1'b1;
                        else
                            issue_record_q <= issue_record_q + 12'd1;
                    end
                    default: begin
                        fault_q <= 1'b1;
                        run_nofault_q <= 1'b0;
                    end
                endcase
            end

            // Validation commit is deliberately one clock after response
            // capture.  Only these local, registered flags can drive the
            // slot state, counters, issue gate, or sticky global fault.
            if (response_validation_pending_q) begin
                response_validation_pending_q <= 1'b0;
                response_validation_reject_q <= 1'b0;
                if (response_validation_reject) begin
                    response_fault_event <= 1'b1;
                    fault_q <= 1'b1;
                    run_nofault_q <= 1'b0;
                    if (response_validation_has_slot_q) begin
                        buffer_state_q[
                            response_validation_pointer_q] <= BUF_EMPTY;
                        slot_empty_q[response_validation_pointer_q] <= 1'b1;
                        slot_any_full_q[response_validation_pointer_q] <= 1'b0;
                        slot_img_full_q[response_validation_pointer_q] <= 1'b0;
                        slot_wgt_full_q[response_validation_pointer_q] <= 1'b0;
                        slot_bias_full_q[response_validation_pointer_q] <= 1'b0;
                    end
                end else begin
                    buffer_state_q[
                        response_validation_pointer_q] <= BUF_FULL;
                    slot_empty_q[response_validation_pointer_q] <= 1'b0;
                    slot_any_full_q[response_validation_pointer_q] <= 1'b1;
                    slot_img_full_q[response_validation_pointer_q] <=
                        (buffer_phase_q[response_validation_pointer_q] == PH_IMAGE);
                    slot_wgt_full_q[response_validation_pointer_q] <=
                        (buffer_phase_q[response_validation_pointer_q] == PH_WEIGHT);
                    slot_bias_full_q[response_validation_pointer_q] <=
                        (buffer_phase_q[response_validation_pointer_q] == PH_BIAS);
                    unique case (response_validation_phase_q)
                        PH_IMAGE:
                            legacy_image_records_loaded <=
                                legacy_image_records_loaded + 64'd1;
                        PH_WEIGHT:
                            legacy_stem_weight_records_loaded <=
                                legacy_stem_weight_records_loaded + 64'd1;
                        PH_BIAS:
                            legacy_stem_bias_records_loaded <=
                                legacy_stem_bias_records_loaded + 64'd1;
                        default: begin
                            response_fault_event <= 1'b1;
                            fault_q <= 1'b1;
                            run_nofault_q <= 1'b0;
                            buffer_state_q[
                                response_validation_pointer_q] <= BUF_EMPTY;
                            slot_empty_q[response_validation_pointer_q] <= 1'b1;
                            slot_any_full_q[response_validation_pointer_q] <= 1'b0;
                            slot_img_full_q[response_validation_pointer_q] <= 1'b0;
                            slot_wgt_full_q[response_validation_pointer_q] <= 1'b0;
                            slot_bias_full_q[response_validation_pointer_q] <= 1'b0;
                        end
                    endcase
                end
            end

            // Response capture owns the only 512-bit data/layout cone.  The
            // destination remains RESERVED until the commit block above runs
            // on the following clock.  An unsolicited response is captured
            // as a registered protocol reject without touching either slot.
            if (rd_rsp_valid) begin
                response_validation_pending_q <= 1'b1;
                response_validation_has_slot_q <= outstanding_q;
                response_validation_pointer_q <= response_pointer_q;
                response_validation_phase_q <=
                    outstanding_q ?
                    buffer_phase_q[response_pointer_q] : PH_IMAGE;
                response_validation_transport_error_q <=
                    !outstanding_q || rd_rsp_error;
                response_validation_layout_ok_q <=
                    outstanding_q && response_layout_ok_now;
                response_validation_reject_q <= !outstanding_q ||
                    rd_rsp_error || !response_layout_ok_now;

                if (outstanding_q) begin
                    outstanding_q <= 1'b0;
                    legacy_ddr_responses <= legacy_ddr_responses + 64'd1;
                    buffer_data_q[response_pointer_q] <= rd_rsp_data;
                end
            end

            if (unpack_fire) begin
                unique case (consume_phase)
                    PH_IMAGE:
                        legacy_image_words_written <=
                            legacy_image_words_written + 64'd1;
                    PH_WEIGHT:
                        legacy_stem_weight_words_written <=
                            legacy_stem_weight_words_written + 64'd1;
                    PH_BIAS:
                        legacy_stem_bias_values_written <=
                            legacy_stem_bias_values_written + 64'd1;
                    default: begin
                    end
                endcase

                if (((consume_phase == PH_BIAS) &&
                     (unpack_index_q == 4'd7)) ||
                    ((consume_phase != PH_BIAS) &&
                     (unpack_index_q == 4'd15))) begin
                    buffer_state_q[consume_pointer_q] <= BUF_EMPTY;
                    slot_empty_q[consume_pointer_q] <= 1'b1;
                    slot_any_full_q[consume_pointer_q] <= 1'b0;
                    slot_img_full_q[consume_pointer_q] <= 1'b0;
                    slot_wgt_full_q[consume_pointer_q] <= 1'b0;
                    slot_bias_full_q[consume_pointer_q] <= 1'b0;
                    consume_pointer_q <= !consume_pointer_q;
                    consume_pointer_ctrl_q <= !consume_pointer_q;
                    unpack_index_q <= 4'd0;
                end else begin
                    unpack_index_q <= unpack_index_q + 4'd1;
                end

                if (final_unpack_fire) begin
                    run_nofault_q <= 1'b0;
                    done_q <= 1'b1;
                    if (cold_load_q)
                        static_loaded_q <= 1'b1;
                    cold_load_q <= 1'b0;
                end
            end

        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    wire ref_unpack_nc = (state_q == S_RUN) &&
        (consume_buffer_state == BUF_FULL) && !fault_q &&
        !(response_validation_pending_q && response_validation_reject_q);
    always_ff @(posedge clk) begin
        if (rst_n) begin
            if (!$onehot(state_oh_q))
                $fatal(1, "STEM_PRELOADER_STATE_NOT_ONEHOT");
            if ((slot_empty_q[0] !== (buffer_state_q[0] == BUF_EMPTY)) ||
                (slot_empty_q[1] !== (buffer_state_q[1] == BUF_EMPTY)))
                $fatal(1, "STEM_PRELOADER_SLOT_EMPTY_MISMATCH");
            if (consume_pointer_ctrl_q !== consume_pointer_q)
                $fatal(1, "STEM_PRELOADER_PTR_REPLICA_MISMATCH");
            if (run_nofault_q !== ((state_q == S_RUN) && !fault_q))
                $fatal(1, "STEM_PRELOADER_RUN_NOFAULT_MISMATCH");
            if (response_validation_reject !==
                (response_validation_pending_q && response_validation_reject_q))
                $fatal(1, "STEM_PRELOADER_REJECT_SHADOW_MISMATCH");
            if (legacy_stem_image_wr_valid !== (ref_unpack_nc && (consume_phase == PH_IMAGE) && !clear))
                $fatal(1, "STEM_PRELOADER_IMG_WR_VALID_MISMATCH");
            if (legacy_stem_weight_wr_valid !== (ref_unpack_nc && (consume_phase == PH_WEIGHT) && !clear))
                $fatal(1, "STEM_PRELOADER_WGT_WR_VALID_MISMATCH");
            if (legacy_stem_bias_wr_valid !== (ref_unpack_nc && (consume_phase == PH_BIAS) && !clear))
                $fatal(1, "STEM_PRELOADER_BIAS_WR_VALID_MISMATCH");
        end
    end
    // synthesis translate_on
`endif

`ifdef V5_SIM_ASSERTS
    logic stalled_command_q;
    logic [63:0] stalled_address_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear_fire || fault_q) begin
            stalled_command_q <= 1'b0;
            stalled_address_q <= 64'd0;
        end else begin
            if (stalled_command_q) begin
                assert (legacy_rd_cmd_valid && (legacy_rd_cmd_addr == stalled_address_q))
                    else $error("Stem preloader changed a stalled command");
            end
            stalled_command_q <= legacy_rd_cmd_valid && !rd_cmd_ready;
            stalled_address_q <= legacy_rd_cmd_addr;

            if (legacy_rd_cmd_valid) begin
                assert (legacy_rd_cmd_bytes == 16'd64)
                    else $error("Stem preloader command is not 64 bytes");
                assert (legacy_rd_cmd_addr[5:0] == 6'd0)
                    else $error("Stem preloader command is not aligned");
            end
            assert (!((legacy_stem_image_wr_valid && legacy_stem_weight_wr_valid) ||
                      (legacy_stem_image_wr_valid && legacy_stem_bias_wr_valid) ||
                      (legacy_stem_weight_wr_valid && legacy_stem_bias_wr_valid)))
                else $error("Stem preloader drove multiple resident ports");
            if (response_validation_pending_q &&
                response_validation_has_slot_q) begin
                assert (buffer_state_q[
                            response_validation_pointer_q] == BUF_RESERVED)
                    else $error(
                        "Stem response validation lost its reserved slot");
            end
            if (rd_rsp_valid && outstanding_q) begin
                assert (buffer_state_q[response_pointer_q] == BUF_RESERVED)
                    else $error(
                        "Stem response did not target a reserved slot");
            end
        end
    end
`endif
    end else begin : g_image_burst
        (* extract_enable = "no", shreg_extract = "no",
           equivalent_register_removal = "no" *)
        logic [2:0] b_state_oh_q;
        logic [2:0] b_state_oh_d;
        state_t b_state_q;
        logic b_fault_q;
        logic b_done_q;
        logic b_static_loaded_q;
        logic b_cold_load_q;
        logic b_run_nofault_q;
        logic [63:0] b_image_base_q;
        logic [63:0] b_issue_addr_q;

        logic [1:0] b_issue_phase_q;
        logic [11:0] b_issue_record_q;
        logic b_all_commands_issued_q;
        logic b_outstanding_q;
        logic [3:0] b_outstanding_recs_q;
        logic b_cmd_prep_valid_q;
        logic [3:0] b_cmd_prep_recs_q;
        logic [15:0] b_cmd_prep_bytes_q;

        logic [1:0] b_rsp_phase_q;
        logic [11:0] b_rsp_record_q;
        logic b_rsp_stage_valid_q;
        logic [511:0] b_rsp_stage_data_q;
        logic b_rsp_stage_err_q;
        logic b_rsp_stage_layout_ok_q;
        logic [1:0] b_rsp_stage_phase_q;

        (* ram_style = "distributed" *)
        logic [511:0] b_fifo_mem [0:15];
        logic [3:0] b_wr_ptr_q;
        logic [3:0] b_rd_ptr_q;
        logic [4:0] b_fifo_count_q;
        logic [4:0] b_reserved_slots_q;

        logic b_active_rec_valid_q;
        logic [511:0] b_active_rec_data_q;
        logic [1:0] b_consume_phase_q;
        logic [11:0] b_consume_record_q;
        logic [1:0] b_next_consume_phase_q;
        logic [11:0] b_next_consume_record_q;
        logic [3:0] b_unpack_index_q;
        logic b_unpack_done_q;

        logic [7:0] b_rsp_cap_en_grp_c;
        logic [7:0] b_active_rec_load_grp_c;

        logic [1:0] b_out_count_q;
        logic [1:0] b_out_count_next;
        logic b_out_valid_q;
        (* shreg_extract = "no", max_fanout = 16 *) logic b_out_ready_q;
        logic [1:0] b_head_phase_q, b_tail_phase_q;
        logic [15:0] b_head_addr_q, b_tail_addr_q;
        logic [47:0] b_head_data_q, b_tail_data_q;
        logic b_head_final_q, b_tail_final_q;
        logic [15:0] b_unpack_addr_c;
        logic [47:0] b_unpack_data_c;
        logic b_final_unpack_c;
        logic b_out_public_valid;
        logic b_out_downstream_ready;
        logic b_out_pop;
        logic b_out_final_pop;
        logic b_fault_event_c;

        logic [3:0] b_burst_recs_c;
        logic [6:0] b_recs_to_4kb_c;
        logic [11:0] b_recs_rem_c;
        logic [3:0] b_max8_c;
        logic b_space_ok_c;
        logic b_command_fire;
        logic b_clear_fire;
        logic b_rsp_layout_ok_now;
        logic b_fifo_push_c;
        logic b_unpack_valid;
        logic b_unpack_ready;
        logic b_unpack_fire;
        logic b_rec_last_unpack_fire;
        logic b_final_unpack_fire;
        logic b_active_rec_load_c;

        always_comb begin
            b_state_q = S_FAULT;
            case (1'b1)
                b_state_oh_q[B_PRE_IDLE]:  b_state_q = S_IDLE;
                b_state_oh_q[B_PRE_RUN]:   b_state_q = S_RUN;
                b_state_oh_q[B_PRE_FAULT]: b_state_q = S_FAULT;
                default:                   b_state_q = S_FAULT;
            endcase
        end

        assign burst_clear_ready = rst_n && !b_outstanding_q && !b_rsp_stage_valid_q;
        assign b_clear_fire = clear && burst_clear_ready;
        assign burst_start_ready = rst_n && !clear && b_state_oh_q[B_PRE_IDLE] &&
                                   !b_fault_q && !b_outstanding_q &&
                                   !b_rsp_stage_valid_q &&
                                   (b_fifo_count_q == 5'd0) &&
                                   !b_active_rec_valid_q &&
                                   !b_out_valid_q;

        assign burst_busy = b_state_oh_q[B_PRE_RUN];
        assign burst_done = b_done_q;
        assign burst_fault = b_fault_q;
        assign burst_static_loaded = b_static_loaded_q;
        assign burst_cold_load_active = b_state_oh_q[B_PRE_RUN] && b_cold_load_q;
        assign burst_rd_outstanding = b_outstanding_q || b_rsp_stage_valid_q;

        always_comb begin
            burst_rd_cmd_addr = b_issue_addr_q;

            b_recs_to_4kb_c = 7'd64 - {1'b0, burst_rd_cmd_addr[11:6]};
            b_recs_rem_c = 12'(IMAGE_RECORDS) - b_issue_record_q;
            b_max8_c = (b_recs_rem_c >= 12'd8) ? 4'd8 : b_recs_rem_c[3:0];
            if (b_issue_phase_q == PH_IMAGE) begin
                if (b_recs_to_4kb_c >= 7'd8)
                    b_burst_recs_c = b_max8_c;
                else if (b_recs_to_4kb_c[3:0] < b_max8_c)
                    b_burst_recs_c = b_recs_to_4kb_c[3:0];
                else
                    b_burst_recs_c = b_max8_c;
            end else begin
                b_burst_recs_c = 4'd1;
            end

            b_space_ok_c = (b_issue_phase_q == PH_IMAGE) ?
                           (b_reserved_slots_q <= 5'd8) :
                           (b_reserved_slots_q <= 5'd15);
        end

        assign burst_rd_cmd_bytes = b_cmd_prep_bytes_q;
        assign burst_rd_cmd_valid = b_run_nofault_q && !clear &&
                                    b_cmd_prep_valid_q &&
                                    !b_rsp_stage_valid_q &&
                                    !b_all_commands_issued_q &&
                                    !b_outstanding_q && b_space_ok_c;
        assign b_command_fire = burst_rd_cmd_valid && rd_cmd_ready;

        always_comb begin
            b_rsp_layout_ok_now = 1'b0;
            if (b_outstanding_q) begin
                unique case (b_rsp_phase_q)
                    PH_IMAGE,
                    PH_WEIGHT: b_rsp_layout_ok_now =
                        (rd_rsp_data[511:480] == 32'd0);
                    PH_BIAS: b_rsp_layout_ok_now =
                        (rd_rsp_data[511:384] == 128'd0);
                    default: b_rsp_layout_ok_now = 1'b0;
                endcase
            end
        end

        assign b_fifo_push_c = b_run_nofault_q && b_rsp_stage_valid_q &&
                               !(b_rsp_stage_err_q || !b_rsp_stage_layout_ok_q);

        assign b_unpack_valid = b_run_nofault_q && b_active_rec_valid_q && !clear;
        assign b_unpack_ready = b_out_ready_q;

        always_comb begin
            b_unpack_addr_c = 16'd0;
            b_unpack_data_c = 48'd0;
            unique case (b_consume_phase_q)
                PH_IMAGE: begin
                    b_unpack_addr_c =
                        {b_consume_record_q, 4'b0000} + 16'(b_unpack_index_q);
                    b_unpack_data_c =
                        {18'd0, b_active_rec_data_q[b_unpack_index_q*30 +: 30]};
                end
                PH_WEIGHT: begin
                    b_unpack_addr_c =
                        {6'd0, 10'((b_consume_record_q << 4) + b_unpack_index_q)};
                    b_unpack_data_c =
                        {18'd0, b_active_rec_data_q[b_unpack_index_q*30 +: 30]};
                end
                PH_BIAS: begin
                    b_unpack_addr_c =
                        {12'd0, 4'((b_consume_record_q << 3) + b_unpack_index_q)};
                    b_unpack_data_c =
                        b_active_rec_data_q[b_unpack_index_q*48 +: 48];
                end
                default: begin
                end
            endcase
        end

        assign b_final_unpack_c =
            (((b_consume_phase_q == PH_BIAS) && (b_unpack_index_q == 4'd7)) ||
             ((b_consume_phase_q != PH_BIAS) && (b_unpack_index_q == 4'd15))) &&
            ((!b_cold_load_q && (b_consume_phase_q == PH_IMAGE) &&
              (b_consume_record_q == IMAGE_RECORDS-1)) ||
             (b_cold_load_q && (b_consume_phase_q == PH_BIAS) &&
              (b_consume_record_q == STEM_BIAS_RECORDS-1)));

        assign b_unpack_fire = b_unpack_valid && b_unpack_ready;
        assign b_rec_last_unpack_fire = b_unpack_fire &&
            (((b_consume_phase_q == PH_BIAS) && (b_unpack_index_q == 4'd7)) ||
             ((b_consume_phase_q != PH_BIAS) && (b_unpack_index_q == 4'd15)));
        assign b_final_unpack_fire = b_unpack_fire && b_final_unpack_c;
        assign b_active_rec_load_c = b_run_nofault_q && !clear &&
            !b_unpack_done_q && (b_fifo_count_q != 5'd0) &&
            (!b_active_rec_valid_q || (b_rec_last_unpack_fire && !b_final_unpack_fire));

        always_comb begin
            b_rsp_cap_en_grp_c = {8{rd_rsp_valid}};
            b_active_rec_load_grp_c = {8{b_active_rec_load_c}};
        end

        assign b_out_public_valid = b_out_valid_q && b_run_nofault_q && !clear;

        always_comb begin
            burst_stem_image_wr_valid = b_out_public_valid && (b_head_phase_q == PH_IMAGE);
            burst_stem_image_wr_addr = (b_head_phase_q == PH_IMAGE) ? b_head_addr_q : 16'd0;
            burst_stem_image_wr_data = (b_head_phase_q == PH_IMAGE) ? b_head_data_q[29:0] : 30'd0;
            burst_stem_weight_wr_valid = b_out_public_valid && (b_head_phase_q == PH_WEIGHT);
            burst_stem_weight_wr_addr = (b_head_phase_q == PH_WEIGHT) ? b_head_addr_q[9:0] : 10'd0;
            burst_stem_weight_wr_data = (b_head_phase_q == PH_WEIGHT) ? b_head_data_q[29:0] : 30'd0;
            burst_stem_bias_wr_valid = b_out_public_valid && (b_head_phase_q == PH_BIAS);
            burst_stem_bias_wr_addr = (b_head_phase_q == PH_BIAS) ? b_head_addr_q[3:0] : 4'd0;
            burst_stem_bias_wr_data = (b_head_phase_q == PH_BIAS) ? $signed(b_head_data_q) : 48'sd0;
            b_out_downstream_ready = 1'b0;
            unique case (b_head_phase_q)
                PH_IMAGE:  b_out_downstream_ready = stem_image_wr_ready;
                PH_WEIGHT: b_out_downstream_ready = stem_weight_wr_ready;
                PH_BIAS:   b_out_downstream_ready = stem_bias_wr_ready;
                default:   b_out_downstream_ready = 1'b0;
            endcase
        end

        assign b_out_pop = b_out_public_valid && b_out_downstream_ready;
        assign b_out_final_pop = b_out_pop && b_head_final_q;

        always_comb begin
            b_out_count_next = b_out_count_q;
            unique case ({b_unpack_fire, b_out_pop})
                2'b10: b_out_count_next = b_out_count_q + 2'd1;
                2'b01: b_out_count_next = b_out_count_q - 2'd1;
                default: b_out_count_next = b_out_count_q;
            endcase
        end

        assign b_fault_event_c =
            (b_command_fire &&
             (b_issue_phase_q != PH_IMAGE) &&
             (b_issue_phase_q != PH_WEIGHT) &&
             (b_issue_phase_q != PH_BIAS)) ||
            (b_rsp_stage_valid_q &&
             (b_rsp_stage_err_q || !b_rsp_stage_layout_ok_q ||
              ((b_rsp_stage_phase_q != PH_IMAGE) &&
               (b_rsp_stage_phase_q != PH_WEIGHT) &&
               (b_rsp_stage_phase_q != PH_BIAS))));

        always_comb begin
            b_state_oh_d = b_state_oh_q;
            if (b_clear_fire) begin
                b_state_oh_d = OH_PRE_IDLE;
            end else begin
                if (start_valid && burst_start_ready)
                    b_state_oh_d = 3'b010;
                if (b_out_final_pop)
                    b_state_oh_d = 3'b001;
                if (b_fault_event_c)
                    b_state_oh_d = 3'b100;
            end
        end

        always_ff @(posedge clk) begin
            for (int rg = 0; rg < 8; rg++) begin
                if (b_rsp_cap_en_grp_c[rg])
                    b_rsp_stage_data_q[rg*64 +: 64] <= rd_rsp_data[rg*64 +: 64];
                if (b_active_rec_load_grp_c[rg])
                    b_active_rec_data_q[rg*64 +: 64] <=
                        b_fifo_mem[b_rd_ptr_q][rg*64 +: 64];
            end
            if (b_out_ready_q) begin
                b_tail_phase_q <= b_consume_phase_q;
                b_tail_addr_q <= b_unpack_addr_c;
                b_tail_data_q <= b_unpack_data_c;
                b_tail_final_q <= b_final_unpack_c;
            end
            unique case (b_out_count_q)
                2'd0: begin
                    b_head_phase_q <= b_consume_phase_q;
                    b_head_addr_q <= b_unpack_addr_c;
                    b_head_data_q <= b_unpack_data_c;
                    b_head_final_q <= b_final_unpack_c;
                end
                2'd1: begin
                    if (b_out_pop) begin
                        b_head_phase_q <= b_consume_phase_q;
                        b_head_addr_q <= b_unpack_addr_c;
                        b_head_data_q <= b_unpack_data_c;
                        b_head_final_q <= b_final_unpack_c;
                    end
                end
                2'd2: begin
                    if (b_out_pop) begin
                        b_head_phase_q <= b_tail_phase_q;
                        b_head_addr_q <= b_tail_addr_q;
                        b_head_data_q <= b_tail_data_q;
                        b_head_final_q <= b_tail_final_q;
                    end
                end
                default: begin
                end
            endcase
        end

        always_ff @(posedge clk) begin
            if (!rst_n)
                b_state_oh_q <= OH_PRE_IDLE;
            else
                b_state_oh_q <= b_state_oh_d;
        end

        always_ff @(posedge clk) begin
            b_done_q <= 1'b0;

            if (!rst_n) begin
                b_fault_q <= 1'b0;
                b_run_nofault_q <= 1'b0;
                b_done_q <= 1'b0;
                b_static_loaded_q <= 1'b0;
                b_cold_load_q <= 1'b0;
                b_image_base_q <= 64'h0000_0000_1f00_0000;
                b_issue_addr_q <= 64'h0000_0000_1f00_0000;
                b_issue_phase_q <= PH_IMAGE;
                b_issue_record_q <= 12'd0;
                b_all_commands_issued_q <= 1'b0;
                b_outstanding_q <= 1'b0;
                b_outstanding_recs_q <= 4'd0;
                b_cmd_prep_valid_q <= 1'b0;
                b_cmd_prep_recs_q <= 4'd0;
                b_cmd_prep_bytes_q <= 16'd0;
                b_rsp_phase_q <= PH_IMAGE;
                b_rsp_record_q <= 12'd0;
                b_rsp_stage_valid_q <= 1'b0;
                b_rsp_stage_err_q <= 1'b0;
                b_rsp_stage_layout_ok_q <= 1'b0;
                b_rsp_stage_phase_q <= PH_IMAGE;
                b_wr_ptr_q <= 4'd0;
                b_rd_ptr_q <= 4'd0;
                b_fifo_count_q <= 5'd0;
                b_reserved_slots_q <= 5'd0;
                b_active_rec_valid_q <= 1'b0;
                b_consume_phase_q <= PH_IMAGE;
                b_consume_record_q <= 12'd0;
                b_next_consume_phase_q <= PH_IMAGE;
                b_next_consume_record_q <= 12'd0;
                b_unpack_index_q <= 4'd0;
                b_unpack_done_q <= 1'b0;
                b_out_count_q <= 2'd0;
                b_out_valid_q <= 1'b0;
                b_out_ready_q <= 1'b1;
                burst_preload_cycles <= 64'd0;
                burst_ddr_commands <= 64'd0;
                burst_ddr_responses <= 64'd0;
                burst_image_records_loaded <= 64'd0;
                burst_stem_weight_records_loaded <= 64'd0;
                burst_stem_bias_records_loaded <= 64'd0;
                burst_image_words_written <= 64'd0;
                burst_stem_weight_words_written <= 64'd0;
                burst_stem_bias_values_written <= 64'd0;
            end else if (b_clear_fire) begin
                b_fault_q <= 1'b0;
                b_run_nofault_q <= 1'b0;
                b_cold_load_q <= 1'b0;
                b_issue_addr_q <= b_image_base_q;
                b_issue_phase_q <= PH_IMAGE;
                b_issue_record_q <= 12'd0;
                b_all_commands_issued_q <= 1'b0;
                b_outstanding_q <= 1'b0;
                b_outstanding_recs_q <= 4'd0;
                b_cmd_prep_valid_q <= 1'b0;
                b_cmd_prep_recs_q <= 4'd0;
                b_cmd_prep_bytes_q <= 16'd0;
                b_rsp_phase_q <= PH_IMAGE;
                b_rsp_record_q <= 12'd0;
                b_rsp_stage_valid_q <= 1'b0;
                b_rsp_stage_err_q <= 1'b0;
                b_rsp_stage_layout_ok_q <= 1'b0;
                b_rsp_stage_phase_q <= PH_IMAGE;
                b_wr_ptr_q <= 4'd0;
                b_rd_ptr_q <= 4'd0;
                b_fifo_count_q <= 5'd0;
                b_reserved_slots_q <= 5'd0;
                b_active_rec_valid_q <= 1'b0;
                b_consume_phase_q <= PH_IMAGE;
                b_consume_record_q <= 12'd0;
                b_next_consume_phase_q <= PH_IMAGE;
                b_next_consume_record_q <= 12'd0;
                b_unpack_index_q <= 4'd0;
                b_unpack_done_q <= 1'b0;
                b_out_count_q <= 2'd0;
                b_out_valid_q <= 1'b0;
                b_out_ready_q <= 1'b1;
                burst_preload_cycles <= 64'd0;
                burst_ddr_commands <= 64'd0;
                burst_ddr_responses <= 64'd0;
                burst_image_records_loaded <= 64'd0;
                burst_stem_weight_records_loaded <= 64'd0;
                burst_stem_bias_records_loaded <= 64'd0;
                burst_image_words_written <= 64'd0;
                burst_stem_weight_words_written <= 64'd0;
                burst_stem_bias_values_written <= 64'd0;
            end else begin
                if (b_state_oh_q[B_PRE_RUN] && !clear)
                    burst_preload_cycles <= burst_preload_cycles + 64'd1;

                if (start_valid && burst_start_ready) begin
                    b_fault_q <= 1'b0;
                    b_run_nofault_q <= 1'b1;
                    b_cold_load_q <= !b_static_loaded_q;
                    b_image_base_q <= image_base_addr;
                    b_issue_addr_q <= image_base_addr;
                    b_issue_phase_q <= PH_IMAGE;
                    b_issue_record_q <= 12'd0;
                    b_all_commands_issued_q <= 1'b0;
                    b_outstanding_q <= 1'b0;
                    b_outstanding_recs_q <= 4'd0;
                    b_cmd_prep_valid_q <= 1'b0;
                    b_cmd_prep_recs_q <= 4'd0;
                    b_cmd_prep_bytes_q <= 16'd0;
                    b_rsp_phase_q <= PH_IMAGE;
                    b_rsp_record_q <= 12'd0;
                    b_rsp_stage_valid_q <= 1'b0;
                    b_rsp_stage_err_q <= 1'b0;
                    b_rsp_stage_layout_ok_q <= 1'b0;
                    b_rsp_stage_phase_q <= PH_IMAGE;
                    b_wr_ptr_q <= 4'd0;
                    b_rd_ptr_q <= 4'd0;
                    b_fifo_count_q <= 5'd0;
                    b_reserved_slots_q <= 5'd0;
                    b_active_rec_valid_q <= 1'b0;
                    b_consume_phase_q <= PH_IMAGE;
                    b_consume_record_q <= 12'd0;
                    b_next_consume_phase_q <= PH_IMAGE;
                    b_next_consume_record_q <= 12'd0;
                    b_unpack_index_q <= 4'd0;
                    b_unpack_done_q <= 1'b0;
                    b_out_count_q <= 2'd0;
                    b_out_valid_q <= 1'b0;
                    b_out_ready_q <= 1'b1;
                    burst_preload_cycles <= 64'd0;
                    burst_ddr_commands <= 64'd0;
                    burst_ddr_responses <= 64'd0;
                    burst_image_records_loaded <= 64'd0;
                    burst_stem_weight_records_loaded <= 64'd0;
                    burst_stem_bias_records_loaded <= 64'd0;
                    burst_image_words_written <= 64'd0;
                    burst_stem_weight_words_written <= 64'd0;
                    burst_stem_bias_values_written <= 64'd0;
                end else begin
                    if (b_command_fire || b_fault_event_c) begin
                        b_cmd_prep_valid_q <= 1'b0;
                    end else if (b_run_nofault_q && !b_all_commands_issued_q &&
                                 !b_cmd_prep_valid_q) begin
                        b_cmd_prep_valid_q <= 1'b1;
                        b_cmd_prep_recs_q <= b_burst_recs_c;
                        b_cmd_prep_bytes_q <= {6'd0, b_burst_recs_c, 6'd0};
                    end

                    if (b_fault_event_c) begin
                        b_out_count_q <= 2'd0;
                        b_out_valid_q <= 1'b0;
                        b_out_ready_q <= 1'b1;
                    end else begin
                        b_out_count_q <= b_out_count_next;
                        b_out_valid_q <= (b_out_count_next != 2'd0);
                        b_out_ready_q <= (b_out_count_next != 2'd2);
                    end
                end

                if (b_command_fire) begin
                    b_outstanding_q <= 1'b1;
                    b_outstanding_recs_q <= b_cmd_prep_recs_q;
                    burst_ddr_commands <= burst_ddr_commands + 64'd1;

                    unique case (b_issue_phase_q)
                        PH_IMAGE: begin
                            if ((b_issue_record_q + {8'd0, b_cmd_prep_recs_q}) ==
                                12'(IMAGE_RECORDS)) begin
                                if (b_cold_load_q) begin
                                    b_issue_phase_q <= PH_WEIGHT;
                                    b_issue_record_q <= 12'd0;
                                    b_issue_addr_q <= STEM_WEIGHT_BASE_ADDR;
                                end else begin
                                    b_all_commands_issued_q <= 1'b1;
                                end
                            end else begin
                                b_issue_record_q <=
                                    b_issue_record_q + {8'd0, b_cmd_prep_recs_q};
                                b_issue_addr_q <=
                                    b_issue_addr_q + {54'd0, b_cmd_prep_recs_q, 6'd0};
                            end
                        end
                        PH_WEIGHT: begin
                            if (b_issue_record_q == 12'(STEM_WEIGHT_RECORDS-1)) begin
                                b_issue_phase_q <= PH_BIAS;
                                b_issue_record_q <= 12'd0;
                                b_issue_addr_q <= STEM_BIAS_BASE_ADDR;
                            end else begin
                                b_issue_record_q <= b_issue_record_q + 12'd1;
                                b_issue_addr_q <= b_issue_addr_q + 64'd64;
                            end
                        end
                        PH_BIAS: begin
                            if (b_issue_record_q == 12'(STEM_BIAS_RECORDS-1))
                                b_all_commands_issued_q <= 1'b1;
                            else begin
                                b_issue_record_q <= b_issue_record_q + 12'd1;
                                b_issue_addr_q <= b_issue_addr_q + 64'd64;
                            end
                        end
                        default: begin
                            b_fault_q <= 1'b1;
                            b_run_nofault_q <= 1'b0;
                        end
                    endcase
                end

                if (rd_rsp_valid) begin
                    b_rsp_stage_valid_q <= 1'b1;
                    b_rsp_stage_err_q <= rd_rsp_error || !b_outstanding_q;
                    b_rsp_stage_layout_ok_q <= b_outstanding_q && b_rsp_layout_ok_now;
                    b_rsp_stage_phase_q <= b_outstanding_q ? b_rsp_phase_q : PH_IMAGE;

                    if (b_outstanding_q) begin
                        if ((b_outstanding_recs_q == 4'd1) || rd_rsp_error) begin
                            b_outstanding_q <= 1'b0;
                            b_outstanding_recs_q <= 4'd0;
                        end else begin
                            b_outstanding_recs_q <= b_outstanding_recs_q - 4'd1;
                        end

                        unique case (b_rsp_phase_q)
                            PH_IMAGE: begin
                                if (b_rsp_record_q == 12'(IMAGE_RECORDS-1)) begin
                                    if (b_cold_load_q) begin
                                        b_rsp_phase_q <= PH_WEIGHT;
                                        b_rsp_record_q <= 12'd0;
                                    end
                                end else begin
                                    b_rsp_record_q <= b_rsp_record_q + 12'd1;
                                end
                            end
                            PH_WEIGHT: begin
                                if (b_rsp_record_q == 12'(STEM_WEIGHT_RECORDS-1)) begin
                                    b_rsp_phase_q <= PH_BIAS;
                                    b_rsp_record_q <= 12'd0;
                                end else begin
                                    b_rsp_record_q <= b_rsp_record_q + 12'd1;
                                end
                            end
                            PH_BIAS: begin
                                if (b_rsp_record_q != 12'(STEM_BIAS_RECORDS-1))
                                    b_rsp_record_q <= b_rsp_record_q + 12'd1;
                            end
                            default: begin end
                        endcase
                    end
                end else if (b_rsp_stage_valid_q) begin
                    b_rsp_stage_valid_q <= 1'b0;
                end

                if (b_rsp_stage_valid_q) begin
                    if (b_rsp_stage_err_q || !b_rsp_stage_layout_ok_q) begin
                        b_fault_q <= 1'b1;
                        b_run_nofault_q <= 1'b0;
                    end else if (b_run_nofault_q) begin
                        b_fifo_mem[b_wr_ptr_q] <= b_rsp_stage_data_q;
                        b_wr_ptr_q <= b_wr_ptr_q + 4'd1;
                        burst_ddr_responses <= burst_ddr_responses + 64'd1;
                        unique case (b_rsp_stage_phase_q)
                            PH_IMAGE:
                                burst_image_records_loaded <=
                                    burst_image_records_loaded + 64'd1;
                            PH_WEIGHT:
                                burst_stem_weight_records_loaded <=
                                    burst_stem_weight_records_loaded + 64'd1;
                            PH_BIAS:
                                burst_stem_bias_records_loaded <=
                                    burst_stem_bias_records_loaded + 64'd1;
                            default: begin
                                b_fault_q <= 1'b1;
                                b_run_nofault_q <= 1'b0;
                            end
                        endcase
                    end
                end

                b_fifo_count_q <= b_fifo_count_q +
                                  (b_fifo_push_c ? 5'd1 : 5'd0) -
                                  (b_active_rec_load_c ? 5'd1 : 5'd0);
                b_reserved_slots_q <= b_reserved_slots_q +
                                      (b_command_fire ? {1'b0, b_cmd_prep_recs_q} : 5'd0) -
                                      (b_active_rec_load_c ? 5'd1 : 5'd0);

                if (b_active_rec_load_c) begin
                    b_active_rec_valid_q <= 1'b1;
                    b_rd_ptr_q <= b_rd_ptr_q + 4'd1;
                    b_consume_phase_q <= b_next_consume_phase_q;
                    b_consume_record_q <= b_next_consume_record_q;
                    unique case (b_next_consume_phase_q)
                        PH_IMAGE: begin
                            if (b_next_consume_record_q == 12'(IMAGE_RECORDS-1)) begin
                                if (b_cold_load_q) begin
                                    b_next_consume_phase_q <= PH_WEIGHT;
                                    b_next_consume_record_q <= 12'd0;
                                end
                            end else begin
                                b_next_consume_record_q <=
                                    b_next_consume_record_q + 12'd1;
                            end
                        end
                        PH_WEIGHT: begin
                            if (b_next_consume_record_q ==
                                12'(STEM_WEIGHT_RECORDS-1)) begin
                                b_next_consume_phase_q <= PH_BIAS;
                                b_next_consume_record_q <= 12'd0;
                            end else begin
                                b_next_consume_record_q <=
                                    b_next_consume_record_q + 12'd1;
                            end
                        end
                        PH_BIAS: begin
                            if (b_next_consume_record_q !=
                                12'(STEM_BIAS_RECORDS-1))
                                b_next_consume_record_q <=
                                    b_next_consume_record_q + 12'd1;
                        end
                        default: begin end
                    endcase
                end else if (b_rec_last_unpack_fire) begin
                    b_active_rec_valid_q <= 1'b0;
                end

                if (b_unpack_fire) begin
                    if (b_rec_last_unpack_fire)
                        b_unpack_index_q <= 4'd0;
                    else
                        b_unpack_index_q <= b_unpack_index_q + 4'd1;

                    if (b_final_unpack_fire)
                        b_unpack_done_q <= 1'b1;
                end

                if (b_out_pop) begin
                    unique case (b_head_phase_q)
                        PH_IMAGE:
                            burst_image_words_written <=
                                burst_image_words_written + 64'd1;
                        PH_WEIGHT:
                            burst_stem_weight_words_written <=
                                burst_stem_weight_words_written + 64'd1;
                        PH_BIAS:
                            burst_stem_bias_values_written <=
                                burst_stem_bias_values_written + 64'd1;
                        default: begin end
                    endcase

                    if (b_out_final_pop && !b_fault_event_c) begin
                        b_run_nofault_q <= 1'b0;
                        b_done_q <= 1'b1;
                        if (b_cold_load_q)
                            b_static_loaded_q <= 1'b1;
                        b_cold_load_q <= 1'b0;
                    end
                end
            end
        end
    end
    endgenerate
endmodule
