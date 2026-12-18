`timescale 1ns/1ps

// Fixed production sequencer for the complete P24 Stage1/Stage2 Conv path.
//
// The sequencer deliberately contains no arithmetic datapath and no DDR
// activation interface.  It coordinates seven resident Stage1_1 halo
// stripes, assembles their unique C16 spike rows on chip, and then replays
// the assembled frame through the seventeen Stage1_2/Stage2 descriptors.
// All spike and identity transfers use the local-buffer handshakes exposed
// by the surrounding v5_p24_conv_stage12_chain wrapper.
module v5_p24_conv_stage12_supervisor #(
    parameter integer PE_COUNT = 24,
    parameter integer FRAME_ROWS = 112,
    parameter integer FRAME_COLUMNS = 112,
    parameter integer FRAME_POSITIONS = FRAME_ROWS * FRAME_COLUMNS,
    parameter integer FINAL_RECORDS = 2352,
    parameter integer POS_W = 14,
    parameter integer RECORD_COUNT_W = 15,
    parameter integer FIFO_DEPTH = 8,
    parameter integer FIFO_PTR_W = $clog2(FIFO_DEPTH),
    // Default-off compatibility gate.  Disabled elaborations follow the
    // frozen seven-Stem/identity-preload state sequence exactly.
    parameter integer ENABLE_PHASE_MORPH_STEM = 0,
    // RSHR phase one: derive the minimum exact row support for the remaining
    // Stage1_1 operators from the live stripe crop geometry.  This gate is
    // deliberately independent and defaults to the retained full-height path.
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    // Default-off producer/consumer overlap.  The phase path may leave the
    // Stem run state once both leased memories physically commit every row
    // required by the active RSHR stripe.
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic start_valid,
    output logic start_ready,
    output logic busy,
    output logic done,
    output logic fault,
    output logic [5:0] chain_state,
    output logic [2:0] active_stripe,
    output logic execution_stripe_mode,
    output logic final_output_available,

    output logic [6:0] schedule_stem_row_start,
    output logic [5:0] schedule_tile_row_count,
    output logic [5:0] schedule_crop_row_start,
    output logic [6:0] schedule_global_row_start,
    output logic [5:0] schedule_output_row_count,
    output logic [5:0] schedule_support_r2_row_start,
    output logic [5:0] schedule_support_r2_row_count,
    output logic [5:0] schedule_support_r1_row_start,
    output logic [5:0] schedule_support_r1_row_count,

    output logic assembly_frame_clear,
    input  logic assembly_frame_complete,

    output logic stripe_frame_begin_valid,
    input  logic stripe_frame_begin_ready,
    input  logic stripe_frame_begin_done,
    output logic stripe_frame_commit_valid,
    input  logic stripe_frame_commit_ready,
    input  logic stripe_frame_complete,
    input  logic stripe_frame_fault,

    output logic stem_start,
    input  logic stem_busy,
    input  logic stem_done,

    // Full-frame Stem phase-morph lease.  The chain owns all memory muxes;
    // this sequencer only proves ownership, ordering and copy completion.
    output logic phase_lease_active,
    output logic [3:0] phase_epoch,
    output logic phase_packer_begin_valid,
    input  logic phase_packer_begin_ready,
    input  logic phase_capture_complete,
    input  logic phase_capture_fault,
    input  logic phase_row_commit_valid,
    input  logic [3:0] phase_row_commit_epoch,
    input  logic [7:0] phase_committed_row_count,

    output logic phase_stripe_begin_valid,
    input  logic phase_stripe_begin_ready,
    input  logic phase_stripe_begin_done,

    output logic phase_provider_raw_rd_req_valid,
    input  logic phase_provider_raw_rd_req_ready,
    output logic [3:0] phase_provider_raw_rd_req_bank,
    output logic [10:0] phase_provider_raw_rd_req_addr,
    output logic [13:0] phase_provider_raw_rd_req_tag,
    input  logic phase_provider_raw_rd_rsp_valid,
    output logic phase_provider_raw_rd_rsp_ready,
    input  logic [13:0] phase_provider_raw_rd_rsp_tag,
    input  logic [71:0] phase_provider_raw_rd_rsp_data,

    output logic phase_spill_wr_valid,
    input  logic phase_spill_wr_ready,
    output logic [11:0] phase_spill_wr_position,
    output logic [71:0] phase_spill_wr_data,
    output logic phase_spill_commit,
    input  logic phase_spill_complete,
    input  logic phase_fault,
    input  logic phase_quiescent,

    output logic phase_raw_wr_quiesce,
    input  logic phase_raw_clear_safe,
    output logic core_clear,
    output logic descriptor_start_valid,
    input  logic descriptor_start_ready,
    output logic descriptor_stripe_mode,
    output logic [5:0] descriptor_stripe_h,
    input  logic descriptor_done,
    input  logic descriptor_fault,

    output logic identity_begin_valid,
    input  logic identity_begin_ready,
    input  logic identity_begin_done,
    output logic [13:0] identity_position_count,
    output logic [8:0] identity_channel_count,
    output logic [RECORD_COUNT_W-1:0] identity_record_count,
    output logic stripe_identity_req_valid,
    input  logic stripe_identity_req_ready,
    output logic [11:0] stripe_identity_req_position,
    input  logic stripe_identity_rsp_valid,
    output logic stripe_identity_rsp_ready,
    input  logic [11:0] stripe_identity_rsp_position,
    input  logic [1:0] stripe_identity_rsp_tile,
    input  logic [4:0] stripe_identity_rsp_valid_lanes,
    input  logic [PE_COUNT*16-1:0] stripe_identity_rsp_q6,
    output logic core_identity_wr_valid,
    input  logic core_identity_wr_ready,
    output logic [POS_W-1:0] core_identity_wr_position,
    output logic [1:0] core_identity_wr_tile,
    output logic [4:0] core_identity_wr_valid_lanes,
    output logic [PE_COUNT*16-1:0] core_identity_wr_q6,
    output logic core_identity_commit,
    input  logic core_identity_complete,

    output logic core_input_prepare_valid,
    input  logic core_input_prepare_ready,
    input  logic core_input_prepare_done,
    output logic stripe_spike_req_valid,
    input  logic stripe_spike_req_ready,
    output logic [4:0] stripe_spike_req_row,
    output logic [6:0] stripe_spike_req_column,
    input  logic stripe_spike_rsp_valid,
    output logic stripe_spike_rsp_ready,
    input  logic [4:0] stripe_spike_rsp_row,
    input  logic [6:0] stripe_spike_rsp_column,
    input  logic [PE_COUNT*3-1:0] stripe_spike_rsp_data,

    output logic assembly_load_rd_en,
    output logic [13:0] assembly_load_rd_global_pos,
    input  logic assembly_load_valid,
    input  logic [13:0] assembly_load_global_pos,
    input  logic [95:0] assembly_load_data96,

    output logic core_input_load_valid,
    input  logic core_input_load_ready,
    output logic [15:0] core_input_load_row,
    output logic [15:0] core_input_load_column,
    output logic [8:0] core_input_load_channel_tile,
    output logic [PE_COUNT*3-1:0] core_input_load_data,
    output logic core_input_load_commit,

    output logic core_start_valid,
    input  logic core_start_ready,
    input  logic core_done,
    input  logic core_fault,
    input  logic core_output_frame_complete,
    input  logic [RECORD_COUNT_W-1:0] core_output_frame_records,

    output logic crop_start_valid,
    input  logic crop_start_ready,
    output logic [5:0] crop_tile_h,
    output logic [5:0] crop_row_start,
    output logic [6:0] crop_global_row_start,
    output logic [5:0] crop_output_row_count,
    input  logic crop_done,
    input  logic crop_fault,

    input  logic weight_remap_fault,
    output logic stem_run_completed_pulse,
    output logic core_run_completed_pulse,
    output logic crop_run_completed_pulse,
    output logic [63:0] total_cycles,
    output logic [63:0] identity_records_loaded,
    output logic [63:0] spike_records_loaded,
    output logic [63:0] assembled_records_loaded
);
    typedef enum logic [5:0] {
        C_IDLE                = 6'd0,
        C_FRAME_CLEAR         = 6'd1,
        C_STRIPE_CORE_CLEAR   = 6'd2,
        C_STRIPE_FRAME_BEGIN  = 6'd3,
        C_STEM_START          = 6'd4,
        C_STEM_RUN            = 6'd5,
        C_STRIPE_DESC_START   = 6'd6,
        C_STRIPE_DESC_WAIT    = 6'd7,
        C_IDENTITY_BEGIN      = 6'd8,
        C_IDENTITY_LOAD       = 6'd9,
        C_IDENTITY_COMMIT     = 6'd10,
        C_IDENTITY_WAIT       = 6'd11,
        C_STRIPE_PREP_START   = 6'd12,
        C_STRIPE_PREP_WAIT    = 6'd13,
        C_STRIPE_SPIKE_LOAD   = 6'd14,
        C_STRIPE_SPIKE_COMMIT = 6'd15,
        C_STRIPE_CORE_START   = 6'd16,
        C_STRIPE_CORE_RUN     = 6'd17,
        C_CROP_START          = 6'd18,
        C_CROP_RUN            = 6'd19,
        C_NEXT_STRIPE         = 6'd20,
        C_NORMAL_CORE_CLEAR   = 6'd21,
        C_NORMAL_DESC_START   = 6'd22,
        C_NORMAL_DESC_WAIT    = 6'd23,
        C_NORMAL_PREP_START   = 6'd24,
        C_NORMAL_PREP_WAIT    = 6'd25,
        C_ASSEMBLY_LOAD       = 6'd26,
        C_ASSEMBLY_COMMIT     = 6'd27,
        C_NORMAL_CORE_START   = 6'd28,
        C_NORMAL_CORE_RUN     = 6'd29,
        C_NORMAL_WAIT_FRAME   = 6'd30,
        C_DONE                = 6'd31,
        C_STRIPE_FRAME_WAIT   = 6'd32,
        C_IDENTITY_DRAIN      = 6'd33,
        C_PHASE_CORE_CLEAR    = 6'd34,
        C_PHASE_LEASE_ACQUIRE = 6'd35,
        C_PHASE_STEM_START    = 6'd36,
        C_PHASE_STEM_RUN      = 6'd37,
        C_PHASE_STEM_DRAIN    = 6'd38,
        C_PHASE_STRIPE_BEGIN  = 6'd39,
        C_PHASE_STRIPE_WAIT   = 6'd40,
        C_PHASE_COPY_LOAD     = 6'd41,
        C_PHASE_COPY_DRAIN    = 6'd42,
        C_PHASE_LEASE_RELEASE = 6'd43,
        C_PHASE_WAIT_ROWS     = 6'd44,
        C_PHASE_RAW_QUIESCE   = 6'd45,
        C_PHASE_STREAM_CLEAR  = 6'd46,
        C_PHASE_CLEAR_APPLIED = 6'd47,
        C_FAULT               = 6'd63
    } chain_state_t;

    (* fsm_encoding = "one_hot", max_fanout = 32 *) chain_state_t state_q;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 24 *)
    logic execution_stripe_mode_q;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 24 *)
    logic phase_lease_active_q;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 16 *)
    logic phase_raw_wr_quiesce_q;
    logic fault_q;
    logic final_available_q;
    logic [2:0] stripe_q;
    logic schedule_valid;
    logic [13:0] stripe_positions;
    // Freeze the accepted stripe geometry before it can enter any resident
    // provider/Core control cone.  The live schedule remains available for
    // the pre-begin row-readiness decision and for the public descriptor
    // outputs, but every post-begin consumer uses this register wall.
    logic [13:0] stripe_positions_q;
    logic [6:0] stripe_stem_row_start_q;
    logic [5:0] stripe_tile_row_count_q;

    logic [13:0] identity_issue_q;
    logic [13:0] identity_retire_q;
    localparam integer IDENTITY_FIFO_DEPTH = 2;
    logic identity_fifo_wr_ptr_q;
    logic identity_fifo_rd_ptr_q;
    logic [1:0] identity_fifo_count_q;
    logic [POS_W-1:0]
        identity_fifo_position [0:IDENTITY_FIFO_DEPTH-1];
    logic [1:0] identity_fifo_tile [0:IDENTITY_FIFO_DEPTH-1];
    logic [4:0]
        identity_fifo_valid_lanes [0:IDENTITY_FIFO_DEPTH-1];
    logic [PE_COUNT*16-1:0]
        identity_fifo_q6 [0:IDENTITY_FIFO_DEPTH-1];
    logic identity_fifo_space;
    logic identity_fifo_push;
    logic identity_fifo_pop;
    logic [13:0] spike_issue_q;
    logic [13:0] spike_retire_q;
    logic [4:0] spike_issue_row_q;
    logic [6:0] spike_issue_column_q;
    // Native provider layout advances by seven records per image row.  Keep
    // that row base as a registered cursor so the phase-copy request never
    // rebuilds (stripe_row + issue_row) * 7 on a BRAM address/enable path.
    logic [10:0] phase_source_row_record_base_q;
    logic [4:0] spike_retire_row_q;
    logic [6:0] spike_retire_column_q;

    logic [3:0] phase_epoch_q;
    logic [10:0] phase_source_bank_sum;
    logic phase_rsp_request_exists;
    logic phase_rsp_certificate_ok;
    logic phase_rsp_protocol_fault;
    logic phase_raw_req_fire;
    logic phase_raw_rsp_fire;
    logic phase_stripe_done_seen_q;
    logic phase_spill_commit_issued_q;
    logic stem_done_seen_q;
    logic [7:0] phase_required_committed_rows;
    logic phase_rows_ready;
    // A raw clear is allowed only after a complete cycle in the quiesce
    // state has observed every streaming endpoint idle.  Qualifying the
    // certificate with state_q prevents a stale idle value from the entry
    // edge while cutting the live endpoint/FIFO cone out of state_q/CE.
    logic phase_raw_clear_safe_q;
    logic [4:0] phase_quiesce_cycles_q;

    logic [14:0] normal_issue_q;
    logic [14:0] normal_retire_q;
    logic [13:0] normal_response_position_q;
    logic [6:0] normal_response_row_q;
    logic [6:0] normal_response_column_q;

    logic [15:0] normal_fifo_row [0:FIFO_DEPTH-1];
    logic [15:0] normal_fifo_column [0:FIFO_DEPTH-1];
    logic [PE_COUNT*3-1:0] normal_fifo_data [0:FIFO_DEPTH-1];
    logic [FIFO_PTR_W-1:0] normal_fifo_wr_ptr_q;
    logic [FIFO_PTR_W-1:0] normal_fifo_rd_ptr_q;
    logic [FIFO_PTR_W:0] normal_fifo_count_q;

    logic start_fire;
    logic descriptor_start_fire;
    logic identity_begin_fire;
    logic identity_req_fire;
    logic identity_rsp_fire;
    logic prepare_fire;
    logic spike_req_fire;
    logic spike_rsp_fire;
    logic core_start_fire;
    logic crop_start_fire;
    logic normal_fifo_push;
    logic normal_fifo_pop;
    logic [15:0] normal_outstanding;
    logic component_fault;
    integer support_r2_start_i;
    integer support_r2_end_i;
    integer support_r1_start_i;
    integer support_r1_end_i;

    function automatic integer row_base112(input integer row_value);
        row_base112 = (row_value << 6) + (row_value << 5) +
                      (row_value << 4);
    endfunction

    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", extract_enable = "no" *)
    logic sup_is_stripe_spike_load_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", extract_enable = "no" *)
    logic sup_is_assembly_load_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", extract_enable = "no" *)
    logic sup_phase_copy_live_q;

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if (PE_COUNT != 24)
            $error("v5_p24_conv_stage12_supervisor requires PE_COUNT=24");
        if ((FRAME_ROWS != 112) || (FRAME_COLUMNS != 112) ||
            (FRAME_POSITIONS != 12544))
            $error("v5_p24_conv_stage12_supervisor fixed frame mismatch");
        if ((FIFO_DEPTH < 4) || ((FIFO_DEPTH & (FIFO_DEPTH-1)) != 0))
            $error("v5_p24_conv_stage12_supervisor FIFO must be power-of-two >=4");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $error("v5_p24_conv_stage12_supervisor phase gate must be 0/1");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $error("v5_p24_conv_stage12_supervisor RSHR gate must be 0/1");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_PHASE_MORPH_STEM == 0))
            $error("v5_p24_conv_stage12_supervisor RSHR requires phase morph");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 1))
            $error("v5_p24_conv_stage12_supervisor row stream gate must be 0/1");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            ((ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION == 0)))
            $error("v5_p24_conv_stage12_supervisor row stream requires phase RSHR");
    end
    // synthesis translate_on
`endif

    v5_stage1_stripe_schedule u_schedule (
        .stripe_index(stripe_q),
        .stripe_valid(schedule_valid),
        .local_row_start(schedule_stem_row_start),
        .tile_row_count(schedule_tile_row_count),
        .crop_row_start(schedule_crop_row_start),
        .global_row_start(schedule_global_row_start),
        .output_row_count(schedule_output_row_count)
    );

    // Exact backward support for op18/op19 (radius two from the final crop)
    // and op20/op21 input (radius one).  These intervals are generated from
    // the selected schedule entry; no per-stripe support table is encoded.
    always_comb begin
        support_r2_start_i =
            (integer'(schedule_crop_row_start) > 2) ?
            integer'(schedule_crop_row_start) - 2 : 0;
        support_r2_end_i = integer'(schedule_crop_row_start) +
                           integer'(schedule_output_row_count) + 2;
        if (support_r2_end_i > integer'(schedule_tile_row_count))
            support_r2_end_i = integer'(schedule_tile_row_count);

        support_r1_start_i =
            (integer'(schedule_crop_row_start) > 1) ?
            integer'(schedule_crop_row_start) - 1 : 0;
        support_r1_end_i = integer'(schedule_crop_row_start) +
                           integer'(schedule_output_row_count) + 1;
        if (support_r1_end_i > integer'(schedule_tile_row_count))
            support_r1_end_i = integer'(schedule_tile_row_count);

        schedule_support_r2_row_start = 6'(support_r2_start_i);
        schedule_support_r2_row_count =
            6'(support_r2_end_i - support_r2_start_i);
        schedule_support_r1_row_start = 6'(support_r1_start_i);
        schedule_support_r1_row_count =
            6'(support_r1_end_i - support_r1_start_i);
    end

    assign stripe_positions = 14'(row_base112(schedule_tile_row_count));
    assign phase_required_committed_rows =
        {1'b0, schedule_stem_row_start} +
        {2'b00, schedule_tile_row_count};
    logic stripe_committed_rows_ge_req;
    always_comb begin
        unique case (stripe_q)
            3'd0: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd23);
            3'd1: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd41);
            3'd2: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd59);
            3'd3: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd77);
            3'd4: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd95);
            3'd5: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd112);
            3'd6: stripe_committed_rows_ge_req = (phase_committed_row_count >= 8'd112);
            default: stripe_committed_rows_ge_req = 1'b1;
        endcase
    end
    assign phase_rows_ready =
        phase_row_commit_valid &&
        (phase_row_commit_epoch == phase_epoch_q) &&
        stripe_committed_rows_ge_req;
    assign start_ready = (state_q == C_IDLE) && !fault_q;
    assign start_fire = start_valid && start_ready;
    assign busy = (state_q != C_IDLE) && (state_q != C_DONE) &&
                  (state_q != C_FAULT);
    assign fault = fault_q;
    always_comb begin
        unique case (state_q)
            C_IDLE:                chain_state = 6'd0;
            C_FRAME_CLEAR:         chain_state = 6'd1;
            C_STRIPE_CORE_CLEAR:   chain_state = 6'd2;
            C_STRIPE_FRAME_BEGIN:  chain_state = 6'd3;
            C_STEM_START:          chain_state = 6'd4;
            C_STEM_RUN:            chain_state = 6'd5;
            C_STRIPE_DESC_START:   chain_state = 6'd6;
            C_STRIPE_DESC_WAIT:    chain_state = 6'd7;
            C_IDENTITY_BEGIN:      chain_state = 6'd8;
            C_IDENTITY_LOAD:       chain_state = 6'd9;
            C_IDENTITY_COMMIT:     chain_state = 6'd10;
            C_IDENTITY_WAIT:       chain_state = 6'd11;
            C_STRIPE_PREP_START:   chain_state = 6'd12;
            C_STRIPE_PREP_WAIT:    chain_state = 6'd13;
            C_STRIPE_SPIKE_LOAD:   chain_state = 6'd14;
            C_STRIPE_SPIKE_COMMIT: chain_state = 6'd15;
            C_STRIPE_CORE_START:   chain_state = 6'd16;
            C_STRIPE_CORE_RUN:     chain_state = 6'd17;
            C_CROP_START:          chain_state = 6'd18;
            C_CROP_RUN:            chain_state = 6'd19;
            C_NEXT_STRIPE:         chain_state = 6'd20;
            C_NORMAL_CORE_CLEAR:   chain_state = 6'd21;
            C_NORMAL_DESC_START:   chain_state = 6'd22;
            C_NORMAL_DESC_WAIT:    chain_state = 6'd23;
            C_NORMAL_PREP_START:   chain_state = 6'd24;
            C_NORMAL_PREP_WAIT:    chain_state = 6'd25;
            C_ASSEMBLY_LOAD:       chain_state = 6'd26;
            C_ASSEMBLY_COMMIT:     chain_state = 6'd27;
            C_NORMAL_CORE_START:   chain_state = 6'd28;
            C_NORMAL_CORE_RUN:     chain_state = 6'd29;
            C_NORMAL_WAIT_FRAME:   chain_state = 6'd30;
            C_DONE:                chain_state = 6'd31;
            C_STRIPE_FRAME_WAIT:   chain_state = 6'd32;
            C_IDENTITY_DRAIN:      chain_state = 6'd33;
            C_PHASE_CORE_CLEAR:    chain_state = 6'd34;
            C_PHASE_LEASE_ACQUIRE: chain_state = 6'd35;
            C_PHASE_STEM_START:    chain_state = 6'd36;
            C_PHASE_STEM_RUN:      chain_state = 6'd37;
            C_PHASE_STEM_DRAIN:    chain_state = 6'd38;
            C_PHASE_STRIPE_BEGIN:  chain_state = 6'd39;
            C_PHASE_STRIPE_WAIT:   chain_state = 6'd40;
            C_PHASE_COPY_LOAD:     chain_state = 6'd41;
            C_PHASE_COPY_DRAIN:    chain_state = 6'd42;
            C_PHASE_LEASE_RELEASE: chain_state = 6'd43;
            C_PHASE_WAIT_ROWS:     chain_state = 6'd44;
            C_PHASE_RAW_QUIESCE:   chain_state = 6'd45;
            C_PHASE_STREAM_CLEAR:  chain_state = 6'd46;
            C_PHASE_CLEAR_APPLIED: chain_state = 6'd47;
            default:               chain_state = 6'd63;
        endcase
    end
    assign active_stripe = stripe_q;
    assign final_output_available = final_available_q;
    // Keep phase ownership explicit; C_STRIPE_FRAME_WAIT intentionally uses
    // a spare encoding above the normal states and must still select the
    // stripe descriptor/weight-remap domain.
    assign execution_stripe_mode = execution_stripe_mode_q;

    assign phase_epoch = phase_epoch_q;
    assign phase_source_bank_sum =
        11'(spike_issue_column_q) + phase_source_row_record_base_q;
    // The provider contract has two registered native-read stages followed by
    // an elastic response FIFO.  A response therefore cannot correspond to a
    // request accepted on the current edge.  Rely only on the registered
    // issue/retire scoreboard; the former same-cycle bypass coupled the raw
    // request address/READY cone directly into preload data and Core commit
    // control without representing a physically reachable transaction.
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    integer phase_copy_a_retired=0,phase_copy_b_retired=0;
    wire execution_stripe_mode_comb =
        ((state_q == C_STRIPE_CORE_CLEAR) ||
         (state_q == C_STRIPE_FRAME_BEGIN) ||
         (state_q == C_STEM_START) ||
         (state_q == C_STEM_RUN) ||
         (state_q == C_STRIPE_DESC_START) ||
         (state_q == C_STRIPE_DESC_WAIT) ||
         (state_q == C_IDENTITY_BEGIN) ||
         (state_q == C_IDENTITY_LOAD) ||
         (state_q == C_IDENTITY_COMMIT) ||
         (state_q == C_IDENTITY_WAIT) ||
         (state_q == C_STRIPE_PREP_START) ||
         (state_q == C_STRIPE_PREP_WAIT) ||
         (state_q == C_STRIPE_SPIKE_LOAD) ||
         (state_q == C_STRIPE_SPIKE_COMMIT) ||
         (state_q == C_STRIPE_CORE_START) ||
         (state_q == C_STRIPE_CORE_RUN) ||
         (state_q == C_CROP_START) ||
         (state_q == C_CROP_RUN) ||
         (state_q == C_NEXT_STRIPE) ||
         (state_q == C_STRIPE_FRAME_WAIT) ||
         (state_q == C_IDENTITY_DRAIN) ||
         (state_q == C_PHASE_STRIPE_BEGIN) ||
         (state_q == C_PHASE_STRIPE_WAIT) ||
         (state_q == C_PHASE_COPY_LOAD) ||
         (state_q == C_PHASE_COPY_DRAIN) ||
         (state_q == C_PHASE_WAIT_ROWS) ||
         (state_q == C_PHASE_RAW_QUIESCE) ||
         (state_q == C_PHASE_STREAM_CLEAR) ||
         (state_q == C_PHASE_CLEAR_APPLIED) ||
         (state_q == C_PHASE_LEASE_RELEASE));
    wire phase_lease_active_comb =
        (ENABLE_PHASE_MORPH_STEM != 0) &&
        ((state_q == C_PHASE_LEASE_ACQUIRE) ||
         (state_q == C_PHASE_STEM_START) ||
         (state_q == C_PHASE_STEM_RUN) ||
         (state_q == C_PHASE_STEM_DRAIN) ||
         ((state_q == C_STRIPE_CORE_CLEAR) ||
         (state_q == C_STRIPE_FRAME_BEGIN) ||
         (state_q == C_STEM_START) ||
         (state_q == C_STEM_RUN) ||
         (state_q == C_STRIPE_DESC_START) ||
         (state_q == C_STRIPE_DESC_WAIT) ||
         (state_q == C_IDENTITY_BEGIN) ||
         (state_q == C_IDENTITY_LOAD) ||
         (state_q == C_IDENTITY_COMMIT) ||
         (state_q == C_IDENTITY_WAIT) ||
         (state_q == C_STRIPE_PREP_START) ||
         (state_q == C_STRIPE_PREP_WAIT) ||
         (state_q == C_STRIPE_SPIKE_LOAD) ||
         (state_q == C_STRIPE_SPIKE_COMMIT) ||
         (state_q == C_STRIPE_CORE_START) ||
         (state_q == C_STRIPE_CORE_RUN) ||
         (state_q == C_CROP_START) ||
         (state_q == C_CROP_RUN) ||
         (state_q == C_NEXT_STRIPE)) ||
         (state_q == C_PHASE_STRIPE_BEGIN) ||
         (state_q == C_PHASE_STRIPE_WAIT) ||
         (state_q == C_PHASE_COPY_LOAD) ||
         (state_q == C_PHASE_COPY_DRAIN) ||
         (state_q == C_PHASE_WAIT_ROWS) ||
         (state_q == C_PHASE_RAW_QUIESCE) ||
         (state_q == C_PHASE_STREAM_CLEAR) ||
         (state_q == C_PHASE_CLEAR_APPLIED) ||
         (state_q == C_PHASE_LEASE_RELEASE));
    wire phase_raw_wr_quiesce_comb =
        (state_q == C_PHASE_CORE_CLEAR) ||
        (state_q == C_PHASE_LEASE_ACQUIRE) ||
        (state_q == C_PHASE_RAW_QUIESCE) ||
        (state_q == C_PHASE_STREAM_CLEAR) ||
        (state_q == C_PHASE_CLEAR_APPLIED);
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (execution_stripe_mode_q !== execution_stripe_mode_comb)
            $fatal(1, "C12_EXEC_STRIPE_MODE_DRIFT");
        if (phase_lease_active_q !== phase_lease_active_comb)
            $fatal(1, "C12_PHASE_LEASE_ACTIVE_DRIFT");
        if (phase_raw_wr_quiesce_q !== phase_raw_wr_quiesce_comb)
            $fatal(1, "C12_PHASE_RAW_WR_QUIESCE_DRIFT");
        if (sup_is_stripe_spike_load_q !== (state_q == C_STRIPE_SPIKE_LOAD))
            $fatal(1, "C12_STRIPE_SPIKE_LOAD_FLAG_DRIFT");
        if (sup_is_assembly_load_q !== (state_q == C_ASSEMBLY_LOAD))
            $fatal(1, "C12_ASSEMBLY_LOAD_FLAG_DRIFT");
        if (sup_phase_copy_live_q !== ((ENABLE_PHASE_MORPH_STEM != 0) &&
            ((state_q == C_PHASE_COPY_LOAD) || (state_q == C_PHASE_COPY_DRAIN))))
            $fatal(1, "C12_PHASE_COPY_LIVE_FLAG_DRIFT");
        if (stripe_committed_rows_ge_req !==
            (phase_committed_row_count >= phase_required_committed_rows))
            $fatal(1, "C12_STRIPE_ROWS_GE_REQ_DRIFT");
    end
    // synthesis translate_on
`endif
    // Capture a validated response once, then deliver it independently to
    // both destinations. Local FIFO credits replace the 15-level response
    // certificate -> Conv READY -> spill BRAM write-enable feedback path.
    // Architectural commit remains atomic: neither destination can be
    // committed or released until BOTH copies and their write tails drain.
    wire phase_copy_live = (ENABLE_PHASE_MORPH_STEM != 0) &&
        sup_phase_copy_live_q;
    wire phase_copy_in_ready,phase_copy_a_valid,phase_copy_b_valid,phase_copy_idle;
    wire [95:0] phase_copy_a_data,phase_copy_b_data;
    v8_stage12_phase_credit_fork #(.DATA_W(96),.DEPTH(4)) u_phase_copy_credit (
        .clk(clk),.rst_n(rst_n),.clear(clear || !phase_copy_live),
        .in_valid((state_q == C_PHASE_COPY_LOAD) && phase_provider_raw_rd_rsp_valid && phase_rsp_certificate_ok),
        .in_ready(phase_copy_in_ready),
        .in_data({spike_retire_row_q,spike_retire_column_q,
                  phase_provider_raw_rd_rsp_tag[11:0],phase_provider_raw_rd_rsp_data}),
        .a_valid(phase_copy_a_valid),.a_ready(core_input_load_ready && phase_copy_live),.a_data(phase_copy_a_data),
        .b_valid(phase_copy_b_valid),.b_ready(phase_spill_wr_ready && phase_copy_live),.b_data(phase_copy_b_data),
        .quiescent(phase_copy_idle));

    assign phase_rsp_request_exists =
        (spike_retire_q < spike_issue_q);
    assign phase_rsp_certificate_ok =
        phase_rsp_request_exists &&
        (phase_provider_raw_rd_rsp_tag == spike_retire_q) &&
        (phase_provider_raw_rd_rsp_tag < stripe_positions_q) &&
        (phase_provider_raw_rd_rsp_data[71:64] ==
         {phase_epoch_q, 3'b111,
          phase_provider_raw_rd_rsp_tag[0]});
    assign phase_rsp_protocol_fault =
        (ENABLE_PHASE_MORPH_STEM != 0) &&
        (state_q == C_PHASE_COPY_LOAD) &&
        phase_provider_raw_rd_rsp_valid &&
        !phase_rsp_certificate_ok;

    assign component_fault =
        (((ENABLE_PHASE_MORPH_STEM == 0) && stripe_frame_fault) ||
         descriptor_fault || crop_fault || weight_remap_fault ||
         (phase_lease_active && (phase_capture_fault || phase_fault)) ||
         phase_rsp_protocol_fault ||
         (((state_q != C_STRIPE_CORE_CLEAR) &&
           (state_q != C_NORMAL_CORE_CLEAR) &&
           (state_q != C_PHASE_CORE_CLEAR) &&
           (state_q != C_PHASE_STREAM_CLEAR) &&
           (state_q != C_PHASE_CLEAR_APPLIED)) && core_fault));

    assign descriptor_start_fire = descriptor_start_valid &&
                                   descriptor_start_ready;
    assign identity_begin_fire = identity_begin_valid &&
                                 identity_begin_ready;
    assign identity_req_fire = stripe_identity_req_valid &&
                               stripe_identity_req_ready;
    assign identity_fifo_space =
        (identity_fifo_count_q < IDENTITY_FIFO_DEPTH);
    assign identity_fifo_push = (state_q == C_IDENTITY_LOAD) &&
        stripe_identity_rsp_valid && stripe_identity_rsp_ready;
    assign identity_fifo_pop =
        ((state_q == C_IDENTITY_LOAD) ||
         (state_q == C_IDENTITY_DRAIN)) &&
        core_identity_wr_valid && core_identity_wr_ready;
    assign identity_rsp_fire = identity_fifo_push;
    assign prepare_fire = core_input_prepare_valid &&
                          core_input_prepare_ready;
    assign spike_req_fire = stripe_spike_req_valid &&
                            stripe_spike_req_ready;
    assign spike_rsp_fire = stripe_spike_rsp_valid &&
                            stripe_spike_rsp_ready;
    assign phase_raw_req_fire = phase_provider_raw_rd_req_valid &&
                                phase_provider_raw_rd_req_ready;
    assign phase_raw_rsp_fire = phase_provider_raw_rd_rsp_valid &&
                                phase_provider_raw_rd_rsp_ready;
    assign core_start_fire = core_start_valid && core_start_ready;
    assign crop_start_fire = crop_start_valid && crop_start_ready;

    assign normal_outstanding = normal_issue_q - normal_retire_q;
    assign normal_fifo_push = (state_q == C_ASSEMBLY_LOAD) &&
                              assembly_load_valid;
    assign normal_fifo_pop = (state_q == C_ASSEMBLY_LOAD) &&
                             (normal_fifo_count_q != 0) &&
                             core_input_load_ready;

    assign core_input_load_valid = phase_copy_live ? phase_copy_a_valid :
        (sup_is_stripe_spike_load_q ? stripe_spike_rsp_valid :
         (sup_is_assembly_load_q && (normal_fifo_count_q != 0)));

    always_comb begin
        assembly_frame_clear = 1'b0;
        stripe_frame_begin_valid = 1'b0;
        stripe_frame_commit_valid = 1'b0;
        stem_start = 1'b0;
        phase_lease_active = phase_lease_active_q;
        phase_packer_begin_valid = 1'b0;
        phase_stripe_begin_valid = 1'b0;
        phase_provider_raw_rd_req_valid = 1'b0;
        phase_provider_raw_rd_req_bank =
            phase_source_bank_sum[3:0];
        phase_provider_raw_rd_req_addr =
            phase_source_row_record_base_q +
            (11'(spike_issue_column_q) >> 4);
        phase_provider_raw_rd_req_tag = spike_issue_q;
        phase_provider_raw_rd_rsp_ready = 1'b0;
        phase_spill_wr_valid = 1'b0;
        phase_spill_wr_position =
            phase_provider_raw_rd_rsp_tag[11:0];
        phase_spill_wr_data = phase_provider_raw_rd_rsp_data;
        phase_spill_commit = 1'b0;
        phase_raw_wr_quiesce = phase_raw_wr_quiesce_q;
        core_clear = 1'b0;
        descriptor_start_valid = 1'b0;
        descriptor_stripe_mode = 1'b1;
        descriptor_stripe_h = stripe_tile_row_count_q;

        identity_begin_valid = 1'b0;
        identity_position_count = stripe_positions_q;
        identity_channel_count = 9'd16;
        identity_record_count = RECORD_COUNT_W'(stripe_positions_q);
        stripe_identity_req_valid = 1'b0;
        stripe_identity_req_position = identity_issue_q[11:0];
        stripe_identity_rsp_ready = 1'b0;
        core_identity_wr_valid = 1'b0;
        core_identity_wr_position =
            identity_fifo_position[identity_fifo_rd_ptr_q];
        core_identity_wr_tile =
            identity_fifo_tile[identity_fifo_rd_ptr_q];
        core_identity_wr_valid_lanes =
            identity_fifo_valid_lanes[identity_fifo_rd_ptr_q];
        core_identity_wr_q6 =
            identity_fifo_q6[identity_fifo_rd_ptr_q];
        core_identity_commit = 1'b0;

        core_input_prepare_valid = 1'b0;
        stripe_spike_req_valid = 1'b0;
        stripe_spike_req_row = spike_issue_row_q;
        stripe_spike_req_column = spike_issue_column_q;
        stripe_spike_rsp_ready = 1'b0;
        assembly_load_rd_en = 1'b0;
        assembly_load_rd_global_pos = normal_issue_q[13:0];

        core_input_load_row = 16'd0;
        core_input_load_column = 16'd0;
        core_input_load_channel_tile = 9'd0;
        core_input_load_data = '0;
        core_input_load_commit = 1'b0;
        core_start_valid = 1'b0;

        crop_start_valid = 1'b0;
        crop_tile_h =
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) ?
            schedule_output_row_count : schedule_tile_row_count;
        crop_row_start =
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) ?
            6'd0 : schedule_crop_row_start;
        crop_global_row_start = schedule_global_row_start;
        crop_output_row_count = schedule_output_row_count;

        stem_run_completed_pulse = 1'b0;
        core_run_completed_pulse = 1'b0;
        crop_run_completed_pulse = 1'b0;

        unique case (state_q)
            C_FRAME_CLEAR:
                assembly_frame_clear = 1'b1;
            C_STRIPE_CORE_CLEAR, C_NORMAL_CORE_CLEAR:
                core_clear = 1'b1;
            // A phase restart has a one-cycle registered local-clear tail in
            // the surrounding chain.  Hold both raw writers quiescent on the
            // request cycle and while the new lease/begin handshake is
            // accepted so a stale previous-epoch completion certificate can
            // never overlap a live write with that delayed clear.
            C_PHASE_CORE_CLEAR: begin
                core_clear = 1'b1;
            end
            C_PHASE_RAW_QUIESCE,
            C_PHASE_CLEAR_APPLIED: begin
            end
            C_PHASE_STREAM_CLEAR: begin
                core_clear = 1'b1;
            end
            C_PHASE_LEASE_ACQUIRE: begin
                phase_packer_begin_valid = 1'b1;
            end
            C_PHASE_STEM_START:
                stem_start = 1'b1;
            C_PHASE_STEM_RUN:
                stem_run_completed_pulse =
                    (ENABLE_STEM_STAGE1_ROW_STREAMING == 0) &&
                    stem_done;
            C_PHASE_STRIPE_BEGIN:
                phase_stripe_begin_valid = 1'b1;
            C_PHASE_COPY_LOAD: begin
                phase_provider_raw_rd_req_valid = (spike_issue_q < stripe_positions_q);
                phase_provider_raw_rd_rsp_ready = phase_copy_in_ready;
            end
            C_PHASE_COPY_DRAIN:
                phase_spill_commit = phase_copy_idle;
            C_STRIPE_FRAME_BEGIN:
                stripe_frame_begin_valid = 1'b1;
            C_STEM_START:
                stem_start = 1'b1;
            C_STEM_RUN: begin
                stripe_frame_commit_valid = stem_done;
                stem_run_completed_pulse = stem_done &&
                                           stripe_frame_commit_ready;
            end
            C_STRIPE_DESC_START: begin
                descriptor_start_valid = 1'b1;
                descriptor_stripe_mode = 1'b1;
            end
            C_IDENTITY_BEGIN:
                // Phase-morph enters PREP directly from DESC_WAIT and never
                // enters legacy IDENTITY_BEGIN. Make that compile-time
                // contract explicit so unused identity READY cannot feed
                // the production state-register enable through 18 LUT levels.
                identity_begin_valid = (ENABLE_PHASE_MORPH_STEM == 0);
            C_IDENTITY_LOAD: begin
                stripe_identity_req_valid =
                    (identity_issue_q < stripe_positions_q);
                // A two-entry registered credit boundary keeps the Core's
                // address/range READY cone out of the Stage1/2 supervisor.
                // Once primed, simultaneous push/pop sustains one record per
                // cycle without a combinational READY return path.
                stripe_identity_rsp_ready = identity_fifo_space;
                core_identity_wr_valid = (identity_fifo_count_q != 0);
            end
            C_IDENTITY_DRAIN:
                core_identity_wr_valid = (identity_fifo_count_q != 0);
            C_IDENTITY_COMMIT:
                core_identity_commit = 1'b1;
            C_STRIPE_PREP_START, C_NORMAL_PREP_START:
                core_input_prepare_valid = 1'b1;
            C_STRIPE_SPIKE_LOAD: begin
                stripe_spike_req_valid =
                    (spike_issue_q < stripe_positions_q);
                stripe_spike_rsp_ready = core_input_load_ready;
                core_input_load_row = {11'd0, stripe_spike_rsp_row};
                core_input_load_column =
                    {9'd0, stripe_spike_rsp_column};
                core_input_load_data = stripe_spike_rsp_data;
            end
            C_STRIPE_SPIKE_COMMIT, C_ASSEMBLY_COMMIT:
                core_input_load_commit = 1'b1;
            C_STRIPE_CORE_START, C_NORMAL_CORE_START:
                core_start_valid = 1'b1;
            C_STRIPE_CORE_RUN, C_NORMAL_CORE_RUN:
                core_run_completed_pulse = core_done;
            C_CROP_START:
                crop_start_valid = 1'b1;
            C_CROP_RUN:
                crop_run_completed_pulse = crop_done;
            C_NORMAL_DESC_START: begin
                descriptor_start_valid = 1'b1;
                descriptor_stripe_mode = 1'b0;
                descriptor_stripe_h = 6'd28;
            end
            C_ASSEMBLY_LOAD: begin
                assembly_load_rd_en =
                    (normal_issue_q < FRAME_POSITIONS) &&
                    (normal_outstanding < FIFO_DEPTH);
                core_input_load_row = normal_fifo_row[
                    normal_fifo_rd_ptr_q];
                core_input_load_column = normal_fifo_column[
                    normal_fifo_rd_ptr_q];
                core_input_load_data = normal_fifo_data[
                    normal_fifo_rd_ptr_q];
            end
            default: begin
            end
        endcase
        if (phase_copy_live) begin
            core_input_load_row = {11'd0,phase_copy_a_data[95:91]};
            core_input_load_column = {9'd0,phase_copy_a_data[90:84]};
            core_input_load_channel_tile = 9'd0;
            core_input_load_data = {24'd0,phase_copy_a_data[47:0]};
            phase_spill_wr_valid = phase_copy_b_valid;
            phase_spill_wr_position = phase_copy_b_data[83:72];
            phase_spill_wr_data = phase_copy_b_data[71:0];
        end
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            phase_lease_active && stem_done && !stem_done_seen_q)
            stem_run_completed_pulse = 1'b1;
    end

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n || clear) begin
            begin state_q <= C_IDLE; execution_stripe_mode_q <= 1'b0; phase_lease_active_q <= 1'b0; phase_raw_wr_quiesce_q <= 1'b0; end
            fault_q <= 1'b0;
            final_available_q <= 1'b0;
            stripe_q <= '0;
            stripe_positions_q <= '0;
            stripe_stem_row_start_q <= '0;
            stripe_tile_row_count_q <= '0;
            identity_issue_q <= '0;
            identity_retire_q <= '0;
            identity_fifo_wr_ptr_q <= 1'b0;
            identity_fifo_rd_ptr_q <= 1'b0;
            identity_fifo_count_q <= '0;
            spike_issue_q <= '0;
            spike_retire_q <= '0;
            spike_issue_row_q <= '0;
            spike_issue_column_q <= '0;
            phase_source_row_record_base_q <= '0;
            spike_retire_row_q <= '0;
            spike_retire_column_q <= '0;
            phase_epoch_q <= '0;
            phase_stripe_done_seen_q <= 1'b0;
            phase_spill_commit_issued_q <= 1'b0;
            stem_done_seen_q <= 1'b0;
            phase_raw_clear_safe_q <= 1'b0;
            phase_quiesce_cycles_q <= '0;
            normal_issue_q <= '0;
            normal_retire_q <= '0;
            normal_response_position_q <= '0;
            normal_response_row_q <= '0;
            normal_response_column_q <= '0;
            normal_fifo_wr_ptr_q <= '0;
            normal_fifo_rd_ptr_q <= '0;
            normal_fifo_count_q <= '0;
            total_cycles <= '0;
            identity_records_loaded <= '0;
            spike_records_loaded <= '0;
            assembled_records_loaded <= '0;
            done <= 1'b0;
        end else begin
            if (state_q != C_PHASE_RAW_QUIESCE)
                phase_raw_clear_safe_q <= 1'b0;
            else
                phase_raw_clear_safe_q <= phase_raw_clear_safe;

            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                phase_lease_active && stem_done)
                stem_done_seen_q <= 1'b1;
            if ((state_q == C_PHASE_RAW_QUIESCE) ||
                (state_q == C_PHASE_STREAM_CLEAR) ||
                (state_q == C_PHASE_CLEAR_APPLIED))
                phase_quiesce_cycles_q <= phase_quiesce_cycles_q + 1'b1;
            else
                phase_quiesce_cycles_q <= '0;

            if ((state_q != C_IDLE) && (state_q != C_DONE) &&
                (state_q != C_FAULT))
                total_cycles <= total_cycles + 64'd1;

            if (identity_fifo_push) begin
                identity_fifo_position[identity_fifo_wr_ptr_q] <=
                    POS_W'(stripe_identity_rsp_position);
                identity_fifo_tile[identity_fifo_wr_ptr_q] <=
                    stripe_identity_rsp_tile;
                identity_fifo_valid_lanes[identity_fifo_wr_ptr_q] <=
                    stripe_identity_rsp_valid_lanes;
                identity_fifo_q6[identity_fifo_wr_ptr_q] <=
                    stripe_identity_rsp_q6;
                identity_fifo_wr_ptr_q <=
                    identity_fifo_wr_ptr_q + 1'b1;
            end
            if (identity_fifo_pop)
                identity_fifo_rd_ptr_q <=
                    identity_fifo_rd_ptr_q + 1'b1;
            unique case ({identity_fifo_push, identity_fifo_pop})
                2'b10: identity_fifo_count_q <=
                    identity_fifo_count_q + 1'b1;
                2'b01: identity_fifo_count_q <=
                    identity_fifo_count_q - 1'b1;
                default: identity_fifo_count_q <= identity_fifo_count_q;
            endcase

            if (component_fault) begin
                fault_q <= 1'b1;
                state_q <= C_FAULT;
                execution_stripe_mode_q <= 1'b0;
                phase_lease_active_q <= 1'b0;
                phase_raw_wr_quiesce_q <= 1'b0;
            end else begin
                unique case (state_q)
                    C_IDLE: begin
                        if (start_fire) begin
                            final_available_q <= 1'b0;
                            stripe_q <= 3'd0;
                            total_cycles <= '0;
                            identity_records_loaded <= '0;
                            spike_records_loaded <= '0;
                            assembled_records_loaded <= '0;
                            stem_done_seen_q <= 1'b0;
                            if (ENABLE_PHASE_MORPH_STEM != 0)
                                phase_epoch_q <= phase_epoch_q + 1'b1;
                            state_q <= C_FRAME_CLEAR;
                        end
                    end
                    C_FRAME_CLEAR: begin
                        if (ENABLE_PHASE_MORPH_STEM != 0) begin
                            state_q <= C_PHASE_CORE_CLEAR;
                            phase_raw_wr_quiesce_q <= 1'b1;
                        end else begin
                            state_q <= C_STRIPE_CORE_CLEAR;
                            execution_stripe_mode_q <= 1'b1;
                        end
                    end
                    C_PHASE_CORE_CLEAR: begin
                        identity_issue_q <= '0;
                        identity_retire_q <= '0;
                        identity_fifo_wr_ptr_q <= 1'b0;
                        identity_fifo_rd_ptr_q <= 1'b0;
                        identity_fifo_count_q <= '0;
                        spike_issue_q <= '0;
                        spike_retire_q <= '0;
                        spike_issue_row_q <= '0;
                        spike_issue_column_q <= '0;
                        spike_retire_row_q <= '0;
                        spike_retire_column_q <= '0;
                        phase_stripe_done_seen_q <= 1'b0;
                        phase_spill_commit_issued_q <= 1'b0;
                        state_q <= C_PHASE_LEASE_ACQUIRE;
                        phase_lease_active_q <= (ENABLE_PHASE_MORPH_STEM != 0);
                    end
                    C_PHASE_LEASE_ACQUIRE: begin
                        if (phase_packer_begin_valid &&
                            phase_packer_begin_ready) begin
                            state_q <= C_PHASE_STEM_START;
                            phase_raw_wr_quiesce_q <= 1'b0;
                        end
                    end
                    C_PHASE_STEM_START:
                        state_q <= C_PHASE_STEM_RUN;
                    C_PHASE_STEM_RUN: begin
                        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                            phase_rows_ready) begin
                            state_q <= C_PHASE_STRIPE_BEGIN;
                            execution_stripe_mode_q <= 1'b1;
                        end else if ((ENABLE_STEM_STAGE1_ROW_STREAMING == 0) &&
                                 stem_done) begin
                            state_q <= C_PHASE_STEM_DRAIN;
                        end
                    end
                    C_PHASE_STEM_DRAIN: begin
                        if (phase_capture_complete &&
                            ((ENABLE_STEM_STAGE1_ROW_STREAMING == 0) ||
                             stem_done_seen_q || stem_done)) begin
                            execution_stripe_mode_q <= 1'b1;
                            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                                (stripe_q == 3'd6))
                                state_q <= C_PHASE_LEASE_RELEASE;
                            else
                                state_q <= C_STRIPE_CORE_CLEAR;
                        end
                    end
                    C_PHASE_WAIT_ROWS: begin
                        if (phase_rows_ready) begin
                            state_q <= C_PHASE_RAW_QUIESCE;
                            phase_raw_wr_quiesce_q <= 1'b1;
                        end
                    end
                    C_PHASE_RAW_QUIESCE: begin
                        if (phase_raw_clear_safe_q)
                            state_q <= C_PHASE_STREAM_CLEAR;
                    end
                    C_PHASE_STREAM_CLEAR: begin
                        identity_issue_q <= '0;
                        identity_retire_q <= '0;
                        identity_fifo_wr_ptr_q <= 1'b0;
                        identity_fifo_rd_ptr_q <= 1'b0;
                        identity_fifo_count_q <= '0;
                        spike_issue_q <= '0;
                        spike_retire_q <= '0;
                        spike_issue_row_q <= '0;
                        spike_issue_column_q <= '0;
                        spike_retire_row_q <= '0;
                        spike_retire_column_q <= '0;
                        phase_stripe_done_seen_q <= 1'b0;
                        phase_spill_commit_issued_q <= 1'b0;
                        state_q <= C_PHASE_CLEAR_APPLIED;
                    end
                    C_PHASE_CLEAR_APPLIED: begin
                        state_q <= C_PHASE_STRIPE_BEGIN;
                        phase_raw_wr_quiesce_q <= 1'b0;
                    end
                    C_STRIPE_CORE_CLEAR: begin
                        identity_issue_q <= '0;
                        identity_retire_q <= '0;
                        identity_fifo_wr_ptr_q <= 1'b0;
                        identity_fifo_rd_ptr_q <= 1'b0;
                        identity_fifo_count_q <= '0;
                        spike_issue_q <= '0;
                        spike_retire_q <= '0;
                        spike_issue_row_q <= '0;
                        spike_issue_column_q <= '0;
                        spike_retire_row_q <= '0;
                        spike_retire_column_q <= '0;
                        phase_stripe_done_seen_q <= 1'b0;
                        phase_spill_commit_issued_q <= 1'b0;
                        if (ENABLE_PHASE_MORPH_STEM != 0)
                            state_q <= C_PHASE_STRIPE_BEGIN;
                        else
                            state_q <= C_STRIPE_FRAME_BEGIN;
                    end
                    C_PHASE_STRIPE_BEGIN: begin
                        if (!schedule_valid) begin
                            fault_q <= 1'b1;
                            state_q <= C_FAULT;
                            execution_stripe_mode_q <= 1'b0;
                            phase_lease_active_q <= 1'b0;
                        end else if (phase_stripe_begin_done &&
                                     !(phase_stripe_begin_valid &&
                                       phase_stripe_begin_ready)) begin
                            // A same-cycle done is legal only when the begin
                            // command is accepted on that same edge.
                            fault_q <= 1'b1;
                            state_q <= C_FAULT;
                            execution_stripe_mode_q <= 1'b0;
                            phase_lease_active_q <= 1'b0;
                        end else if (phase_stripe_begin_valid &&
                                     phase_stripe_begin_ready) begin
                            stripe_positions_q <= stripe_positions;
                            stripe_stem_row_start_q <=
                                schedule_stem_row_start;
                            phase_source_row_record_base_q <=
                                11'(schedule_stem_row_start) * 11'd7;
                            stripe_tile_row_count_q <=
                                schedule_tile_row_count;
                            phase_stripe_done_seen_q <=
                                phase_stripe_begin_done;
                            state_q <= C_PHASE_STRIPE_WAIT;
                        end
                    end
                    C_PHASE_STRIPE_WAIT: begin
                        if (phase_stripe_begin_done ||
                            phase_stripe_done_seen_q) begin
                            phase_stripe_done_seen_q <= 1'b0;
                            // begin_done certifies that the per-stripe spill
                            // completion flag was cleared; otherwise an old
                            // stripe could satisfy COPY_DRAIN spuriously.
                            if (phase_spill_complete) begin
                                fault_q <= 1'b1;
                                state_q <= C_FAULT;
                                execution_stripe_mode_q <= 1'b0;
                                phase_lease_active_q <= 1'b0;
                            end else begin
                                state_q <= C_STRIPE_DESC_START;
                            end
                        end
                    end
                    C_STRIPE_FRAME_BEGIN: begin
                        if (!schedule_valid) begin
                            fault_q <= 1'b1;
                            state_q <= C_FAULT;
                            execution_stripe_mode_q <= 1'b0;
                        end else if (stripe_frame_begin_valid &&
                                     stripe_frame_begin_ready) begin
                            stripe_positions_q <= stripe_positions;
                            stripe_stem_row_start_q <=
                                schedule_stem_row_start;
                            stripe_tile_row_count_q <=
                                schedule_tile_row_count;
                            // frame_begin_ready accepts the command; the
                            // resident stripe store owns completion.  Do not
                            // start Stem until its begin_done acknowledgement
                            // arrives (it may legally coincide with accept).
                            if (stripe_frame_begin_done)
                                state_q <= C_STEM_START;
                            else
                                state_q <= C_STRIPE_FRAME_WAIT;
                        end
                    end
                    C_STRIPE_FRAME_WAIT: begin
                        if (stripe_frame_begin_done)
                            state_q <= C_STEM_START;
                    end
                    C_STEM_START:
                        state_q <= C_STEM_RUN;
                    C_STEM_RUN: begin
                        if (stem_done && !stripe_frame_commit_ready) begin
                            fault_q <= 1'b1;
                            state_q <= C_FAULT;
                            execution_stripe_mode_q <= 1'b0;
                        end else if (stem_done &&
                                     stripe_frame_commit_ready) begin
                            state_q <= C_STRIPE_DESC_START;
                        end
                    end
                    C_STRIPE_DESC_START: begin
                        if (descriptor_start_fire)
                            state_q <= C_STRIPE_DESC_WAIT;
                    end
                    C_STRIPE_DESC_WAIT: begin
                        if (descriptor_done) begin
                            if (ENABLE_PHASE_MORPH_STEM != 0) begin
                                state_q <= C_STRIPE_PREP_START;
                            end else if (!stripe_frame_complete) begin
                                fault_q <= 1'b1;
                                state_q <= C_FAULT;
                                execution_stripe_mode_q <= 1'b0;
                            end else begin
                                identity_issue_q <= '0;
                                identity_retire_q <= '0;
                                state_q <= C_IDENTITY_BEGIN;
                            end
                        end
                    end
                    C_IDENTITY_BEGIN: begin
                        if (identity_begin_fire)
                            state_q <= C_IDENTITY_LOAD;
                    end
                    C_IDENTITY_LOAD: begin
                        if (identity_req_fire)
                            identity_issue_q <= identity_issue_q + 1'b1;
                        if (identity_rsp_fire) begin
                            identity_retire_q <= identity_retire_q + 1'b1;
                            identity_records_loaded <=
                                identity_records_loaded + 64'd1;
                            if (identity_retire_q + 1'b1 ==
                                stripe_positions_q)
                                // The identity store accepts the final
                                // record into a one-cycle write command
                                // register.  Leave one explicit drain cycle
                                // before presenting preload_commit; otherwise
                                // the core correctly rejects commit while
                                // wr_idle is still low.
                                state_q <= C_IDENTITY_DRAIN;
                        end
                    end
                    C_IDENTITY_DRAIN: begin
                        // The final FIFO pop is followed by the identity
                        // store's registered write-command commit.  Waiting
                        // until registered FIFO occupancy reaches zero leaves
                        // exactly that drain cycle before commit is asserted.
                        if (identity_fifo_count_q == 0)
                            state_q <= C_IDENTITY_COMMIT;
                    end
                    C_IDENTITY_COMMIT:
                        state_q <= C_IDENTITY_WAIT;
                    C_IDENTITY_WAIT: begin
                        if (core_identity_complete)
                            state_q <= C_STRIPE_PREP_START;
                    end
                    C_STRIPE_PREP_START: begin
                        if (prepare_fire)
                            state_q <= C_STRIPE_PREP_WAIT;
                    end
                    C_STRIPE_PREP_WAIT: begin
                        if (core_input_prepare_done) begin
                            spike_issue_q <= '0;
                            spike_retire_q <= '0;
                            spike_issue_row_q <= '0;
                            spike_issue_column_q <= '0;
                            phase_source_row_record_base_q <=
                                11'(stripe_stem_row_start_q) * 11'd7;
                            spike_retire_row_q <= '0;
                            spike_retire_column_q <= '0;
                            if (ENABLE_PHASE_MORPH_STEM != 0)
                                state_q <= C_PHASE_COPY_LOAD;
                            else
                                state_q <= C_STRIPE_SPIKE_LOAD;
                        end
                    end
                    C_PHASE_COPY_LOAD: begin
                        if (phase_raw_req_fire) begin
                            spike_issue_q <= spike_issue_q + 1'b1;
                            if (spike_issue_column_q == 7'd111) begin
                                spike_issue_column_q <= '0;
                                spike_issue_row_q <=
                                    spike_issue_row_q + 1'b1;
                                phase_source_row_record_base_q <=
                                    phase_source_row_record_base_q + 11'd7;
                            end else begin
                                spike_issue_column_q <=
                                    spike_issue_column_q + 1'b1;
                            end
                        end
                        if (phase_raw_rsp_fire) begin
                            spike_retire_q <= spike_retire_q + 1'b1;
                            spike_records_loaded <=
                                spike_records_loaded + 64'd1;
                            if (spike_retire_column_q == 7'd111) begin
                                spike_retire_column_q <= '0;
                                spike_retire_row_q <=
                                    spike_retire_row_q + 1'b1;
                            end else begin
                                spike_retire_column_q <=
                                    spike_retire_column_q + 1'b1;
                            end
                            if (spike_retire_q + 1'b1 ==
                                stripe_positions_q)
                                state_q <= C_PHASE_COPY_DRAIN;
                        end
                    end
                    C_PHASE_COPY_DRAIN: begin
                        // Hold commit as a level request.  Never consume a
                        // completion until commit has been presented for one
                        // complete clock, ruling out a residual high flag.
                        if (!phase_spill_commit_issued_q && phase_copy_idle)
                            phase_spill_commit_issued_q <= 1'b1;
                        else if (phase_spill_commit_issued_q && phase_spill_complete)
                            state_q <= C_STRIPE_SPIKE_COMMIT;
                    end
                    C_STRIPE_SPIKE_LOAD: begin
                        if (spike_req_fire) begin
                            spike_issue_q <= spike_issue_q + 1'b1;
                            if (spike_issue_column_q == 7'd111) begin
                                spike_issue_column_q <= '0;
                                spike_issue_row_q <=
                                    spike_issue_row_q + 1'b1;
                            end else begin
                                spike_issue_column_q <=
                                    spike_issue_column_q + 1'b1;
                            end
                        end
                        if (spike_rsp_fire) begin
                            spike_retire_q <= spike_retire_q + 1'b1;
                            spike_records_loaded <=
                                spike_records_loaded + 64'd1;
                            if (spike_retire_q + 1'b1 ==
                                stripe_positions_q)
                                state_q <= C_STRIPE_SPIKE_COMMIT;
                        end
                    end
                    C_STRIPE_SPIKE_COMMIT:
                        state_q <= C_STRIPE_CORE_START;
                    C_STRIPE_CORE_START: begin
                        if (core_start_fire)
                            state_q <= C_STRIPE_CORE_RUN;
                    end
                    C_STRIPE_CORE_RUN: begin
                        if (core_done) begin
                            if (!core_output_frame_complete) begin
                                fault_q <= 1'b1;
                                state_q <= C_FAULT;
                                execution_stripe_mode_q <= 1'b0;
                                phase_lease_active_q <= 1'b0;
                            end else begin
                                state_q <= C_CROP_START;
                            end
                        end
                    end
                    C_CROP_START: begin
                        if (crop_start_fire)
                            state_q <= C_CROP_RUN;
                    end
                    C_CROP_RUN: begin
                        if (crop_done)
                            state_q <= C_NEXT_STRIPE;
                    end
                    C_NEXT_STRIPE: begin
                        if (stripe_q == 3'd6) begin
                            if (!assembly_frame_complete) begin
                                fault_q <= 1'b1;
                                state_q <= C_FAULT;
                                execution_stripe_mode_q <= 1'b0;
                                phase_lease_active_q <= 1'b0;
                            end else begin
                                if (ENABLE_STEM_STAGE1_ROW_STREAMING != 0) begin
                                    if (phase_capture_complete &&
                                        stem_done_seen_q) begin
                                        state_q <= C_PHASE_LEASE_RELEASE;
                                    end else begin
                                        state_q <= C_PHASE_STEM_DRAIN;
                                        execution_stripe_mode_q <= 1'b0;
                                    end
                                end else if (ENABLE_PHASE_MORPH_STEM != 0) begin
                                    state_q <= C_PHASE_LEASE_RELEASE;
                                end else begin
                                    state_q <= C_NORMAL_CORE_CLEAR;
                                    execution_stripe_mode_q <= 1'b0;
                                end
                            end
                        end else begin
                            stripe_q <= stripe_q + 1'b1;
                            if (ENABLE_STEM_STAGE1_ROW_STREAMING != 0)
                                state_q <= C_PHASE_WAIT_ROWS;
                            else
                                state_q <= C_STRIPE_CORE_CLEAR;
                        end
                    end
                    C_PHASE_LEASE_RELEASE: begin
                        if (phase_quiescent) begin
                            state_q <= C_NORMAL_CORE_CLEAR;
                            execution_stripe_mode_q <= 1'b0;
                            phase_lease_active_q <= 1'b0;
                        end
                    end
                    C_NORMAL_CORE_CLEAR:
                        state_q <= C_NORMAL_DESC_START;
                    C_NORMAL_DESC_START: begin
                        if (descriptor_start_fire)
                            state_q <= C_NORMAL_DESC_WAIT;
                    end
                    C_NORMAL_DESC_WAIT: begin
                        if (descriptor_done)
                            state_q <= C_NORMAL_PREP_START;
                    end
                    C_NORMAL_PREP_START: begin
                        if (prepare_fire)
                            state_q <= C_NORMAL_PREP_WAIT;
                    end
                    C_NORMAL_PREP_WAIT: begin
                        if (core_input_prepare_done) begin
                            normal_issue_q <= '0;
                            normal_retire_q <= '0;
                            normal_response_position_q <= '0;
                            normal_response_row_q <= '0;
                            normal_response_column_q <= '0;
                            normal_fifo_wr_ptr_q <= '0;
                            normal_fifo_rd_ptr_q <= '0;
                            normal_fifo_count_q <= '0;
                            state_q <= C_ASSEMBLY_LOAD;
                        end
                    end
                    C_ASSEMBLY_LOAD: begin
                        if (assembly_load_rd_en)
                            normal_issue_q <= normal_issue_q + 1'b1;

                        if (normal_fifo_push) begin
                            normal_fifo_row[normal_fifo_wr_ptr_q] <=
                                {9'd0, normal_response_row_q};
                            normal_fifo_column[normal_fifo_wr_ptr_q] <=
                                {9'd0, normal_response_column_q};
                            normal_fifo_data[normal_fifo_wr_ptr_q] <=
                                assembly_load_data96[PE_COUNT*3-1:0];
                            normal_fifo_wr_ptr_q <=
                                normal_fifo_wr_ptr_q + 1'b1;
                            normal_response_position_q <=
                                normal_response_position_q + 1'b1;
                            if (normal_response_column_q == 7'd111) begin
                                normal_response_column_q <= '0;
                                normal_response_row_q <=
                                    normal_response_row_q + 1'b1;
                            end else begin
                                normal_response_column_q <=
                                    normal_response_column_q + 1'b1;
                            end
                        end

                        if (normal_fifo_pop) begin
                            normal_fifo_rd_ptr_q <=
                                normal_fifo_rd_ptr_q + 1'b1;
                            normal_retire_q <= normal_retire_q + 1'b1;
                            assembled_records_loaded <=
                                assembled_records_loaded + 64'd1;
                            if (normal_retire_q + 1'b1 ==
                                FRAME_POSITIONS)
                                state_q <= C_ASSEMBLY_COMMIT;
                        end

                        unique case ({normal_fifo_push, normal_fifo_pop})
                            2'b10: normal_fifo_count_q <=
                                normal_fifo_count_q + 1'b1;
                            2'b01: normal_fifo_count_q <=
                                normal_fifo_count_q - 1'b1;
                            default: begin
                            end
                        endcase
                    end
                    C_ASSEMBLY_COMMIT:
                        state_q <= C_NORMAL_CORE_START;
                    C_NORMAL_CORE_START: begin
                        if (core_start_fire)
                            state_q <= C_NORMAL_CORE_RUN;
                    end
                    C_NORMAL_CORE_RUN: begin
                        if (core_done)
                            state_q <= C_NORMAL_WAIT_FRAME;
                    end
                    C_NORMAL_WAIT_FRAME: begin
                        if (core_output_frame_complete) begin
                            if (core_output_frame_records != FINAL_RECORDS) begin
                                fault_q <= 1'b1;
                                state_q <= C_FAULT;
                            end else begin
                                final_available_q <= 1'b1;
                                state_q <= C_DONE;
                            end
                        end
                    end
                    C_DONE: begin
                        done <= 1'b1;
                        state_q <= C_IDLE;
                    end
                    C_FAULT: begin
                        fault_q <= 1'b1;
                    end
                    default: begin
                        fault_q <= 1'b1;
                        state_q <= C_FAULT;
                        execution_stripe_mode_q <= 1'b0;
                        phase_lease_active_q <= 1'b0;
                        phase_raw_wr_quiesce_q <= 1'b0;
                    end
                endcase
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || component_fault) begin
            sup_is_stripe_spike_load_q <= 1'b0;
            sup_is_assembly_load_q <= 1'b0;
            sup_phase_copy_live_q <= 1'b0;
        end else begin
            sup_is_stripe_spike_load_q <= sup_is_stripe_spike_load_q ?
                !(spike_rsp_fire && (spike_retire_q + 1'b1 == stripe_positions_q)) :
                ((ENABLE_PHASE_MORPH_STEM == 0) &&
                 (state_q == C_STRIPE_PREP_WAIT) &&
                 core_input_prepare_done);
            sup_is_assembly_load_q <= sup_is_assembly_load_q ?
                !(normal_fifo_pop && (normal_retire_q == 15'(FRAME_POSITIONS - 1))) :
                ((state_q == C_NORMAL_PREP_WAIT) && core_input_prepare_done);
            sup_phase_copy_live_q <= sup_phase_copy_live_q ?
                !((state_q == C_PHASE_COPY_DRAIN) &&
                  phase_spill_commit_issued_q && phase_spill_complete) :
                ((ENABLE_PHASE_MORPH_STEM != 0) &&
                 (state_q == C_STRIPE_PREP_WAIT) &&
                 core_input_prepare_done);
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear &&
            (ENABLE_PHASE_MORPH_STEM == 0) &&
            stripe_frame_begin_done &&
            (state_q != C_STRIPE_FRAME_BEGIN) &&
            (state_q != C_STRIPE_FRAME_WAIT))
            $fatal(1, "P24_STAGE12_UNEXPECTED_STRIPE_BEGIN_DONE");
        if (rst_n && !clear &&
            (ENABLE_PHASE_MORPH_STEM == 0) && identity_begin_done &&
            (state_q != C_IDENTITY_LOAD) &&
            (state_q != C_IDENTITY_BEGIN))
            $fatal(1, "P24_STAGE12_UNEXPECTED_IDENTITY_BEGIN_DONE");
        if (rst_n && !clear && stem_start && stem_busy)
            $fatal(1, "P24_STAGE12_STEM_START_WHILE_BUSY");
        if (rst_n && !clear && normal_fifo_push &&
            (normal_fifo_count_q == FIFO_DEPTH) && !normal_fifo_pop)
            $fatal(1, "P24_STAGE12_ASSEMBLY_FIFO_OVERFLOW");
        if (rst_n && !clear && assembly_load_valid &&
            (assembly_load_global_pos != normal_response_position_q))
            $fatal(1,
                "P24_STAGE12_ASSEMBLY_ORDER got=%0d expected=%0d",
                assembly_load_global_pos, normal_response_position_q);
        if (rst_n && !clear && (state_q == C_ASSEMBLY_LOAD) &&
            core_input_load_valid && core_input_load_ready &&
            (core_input_load_channel_tile != 0))
            $fatal(1, "P24_STAGE12_ASSEMBLY_TILE_NONZERO");
        if (rst_n && !clear &&
            (ENABLE_PHASE_MORPH_STEM == 0) &&
            (phase_lease_active || phase_packer_begin_valid ||
             phase_stripe_begin_valid ||
             phase_provider_raw_rd_req_valid ||
             phase_provider_raw_rd_rsp_ready ||
             phase_spill_wr_valid || phase_spill_commit ||
             phase_raw_wr_quiesce))
            $fatal(1, "P24_STAGE12_PHASE_OUTPUT_ACTIVE_WHEN_DISABLED");
        if (rst_n && !clear &&
            (ENABLE_PHASE_MORPH_STEM != 0)) begin
            if (phase_stripe_begin_done &&
                (state_q != C_PHASE_STRIPE_BEGIN) &&
                (state_q != C_PHASE_STRIPE_WAIT))
                $fatal(1, "P24_STAGE12_UNEXPECTED_PHASE_STRIPE_DONE");
            if ((stripe_frame_begin_valid ||
                 stripe_frame_commit_valid || identity_begin_valid ||
                 stripe_identity_req_valid || core_identity_wr_valid ||
                 core_identity_commit) && phase_lease_active)
                $fatal(1, "P24_STAGE12_LEGACY_PRELOAD_DURING_PHASE_LEASE");
            if ((phase_packer_begin_valid ||
                 phase_stripe_begin_valid ||
                 phase_provider_raw_rd_req_valid ||
                 phase_provider_raw_rd_rsp_ready ||
                 phase_spill_wr_valid || phase_spill_commit) &&
                !phase_lease_active)
                $fatal(1, "P24_STAGE12_PHASE_COMMAND_WITHOUT_LEASE");
            if (phase_spill_commit &&
                (!phase_copy_idle || phase_copy_a_retired != stripe_positions_q ||
                 phase_copy_b_retired != stripe_positions_q))
                $fatal(1, "P24_STAGE12_PHASE_COPY_COMMIT_BEFORE_BOTH_DESTINATIONS");
            if (phase_provider_raw_rd_rsp_valid &&
                !(spike_retire_q < spike_issue_q))
                $fatal(1,
                    "P24_STAGE12_PHASE_RESPONSE_WITHOUT_REGISTERED_REQUEST issue=%0d retire=%0d tag=%0d",
                    spike_issue_q, spike_retire_q,
                    phase_provider_raw_rd_rsp_tag);
            if (phase_copy_live &&
                core_input_load_valid &&
                (core_input_load_data[71:48] != 24'd0))
                $fatal(1, "P24_STAGE12_PHASE_METADATA_ENTERED_ACTIVATION");
            if (phase_provider_raw_rd_req_valid &&
                ((phase_provider_raw_rd_req_tag != spike_issue_q) ||
                 (phase_provider_raw_rd_req_bank !=
                  phase_source_bank_sum[3:0]) ||
                 (phase_provider_raw_rd_req_addr !=
                  (phase_source_row_record_base_q +
                   (11'(spike_issue_column_q) >> 4)))))
                $fatal(1, "P24_STAGE12_PHASE_SOURCE_ADDRESS_MISMATCH");
            if (phase_raw_rsp_fire && phase_rsp_certificate_ok && !phase_copy_in_ready)
                $fatal(1, "P24_STAGE12_PHASE_RESPONSE_LOST_BEFORE_FIFO");
            if (phase_copy_live &&
                ((phase_copy_a_retired > spike_retire_q) ||
                 (phase_copy_b_retired > spike_retire_q)))
                $fatal(1, "P24_STAGE12_PHASE_COPY_DUPLICATED_RESPONSE");
            if ((state_q == C_PHASE_COPY_DRAIN) &&
                ((spike_issue_q != stripe_positions_q) ||
                 (spike_retire_q != stripe_positions_q)))
                $fatal(1,
                    "P24_STAGE12_PHASE_COPY_COVERAGE issue=%0d retire=%0d expected=%0d",
                    spike_issue_q, spike_retire_q, stripe_positions_q);
            if ((state_q == C_PHASE_LEASE_RELEASE) &&
                ((stripe_q != 3'd6) || !assembly_frame_complete))
                $fatal(1, "P24_STAGE12_PHASE_EARLY_LEASE_RELEASE");
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                (state_q == C_PHASE_LEASE_RELEASE) &&
                (!phase_capture_complete || !stem_done_seen_q))
                $fatal(1, "P24_STAGE12_ROW_STREAM_EARLY_CAPTURE_RELEASE");
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                ((state_q == C_PHASE_STRIPE_BEGIN) ||
                 (state_q == C_STRIPE_DESC_START) ||
                 (state_q == C_STRIPE_CORE_START) ||
                 (state_q == C_STRIPE_CORE_RUN)) &&
                !phase_rows_ready)
                $fatal(1, "P24_STAGE12_ROW_STREAM_STRIPE_BEFORE_COMMIT");
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                (state_q == C_PHASE_STREAM_CLEAR) &&
                !phase_raw_clear_safe)
                $fatal(1, "P24_STAGE12_ROW_STREAM_CLEAR_NOT_QUIESCENT");
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
                (phase_quiesce_cycles_q >= 5'd21))
                $fatal(1, "P24_STAGE12_ROW_STREAM_QUIESCE_EXCEEDED_CADENCE");
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING == 0) &&
                ((state_q == C_PHASE_WAIT_ROWS) ||
                 (state_q == C_PHASE_RAW_QUIESCE) ||
                 (state_q == C_PHASE_STREAM_CLEAR) ||
                 (state_q == C_PHASE_CLEAR_APPLIED)))
                $fatal(1, "P24_STAGE12_ROW_STREAM_STATE_WHEN_DISABLED");
            // Restart quiesce is a phase-lease lifecycle contract rather than
            // a row-stream-only state.  In a non-streaming phase profile it
            // is legal only on the clear request and its registered delivery
            // / packer-begin cycle; any other assertion remains a fault.
            if ((ENABLE_STEM_STAGE1_ROW_STREAMING == 0) &&
                phase_raw_wr_quiesce &&
                (state_q != C_PHASE_CORE_CLEAR) &&
                (state_q != C_PHASE_LEASE_ACQUIRE))
                $fatal(1, "P24_STAGE12_PHASE_RESTART_QUIESCE_STATE");
            if (schedule_valid &&
                ((schedule_support_r2_row_start +
                  schedule_support_r2_row_count) >
                 schedule_tile_row_count))
                $fatal(1, "P24_STAGE12_RSHR_R2_RANGE");
            if (schedule_valid &&
                ((schedule_support_r1_row_start +
                  schedule_support_r1_row_count) >
                 schedule_tile_row_count))
                $fatal(1, "P24_STAGE12_RSHR_R1_RANGE");
            if (schedule_valid &&
                ((schedule_support_r2_row_start >
                  schedule_support_r1_row_start) ||
                 ((schedule_support_r2_row_start +
                   schedule_support_r2_row_count) <
                  (schedule_support_r1_row_start +
                   schedule_support_r1_row_count)) ||
                 (schedule_support_r1_row_start >
                  schedule_crop_row_start) ||
                 ((schedule_support_r1_row_start +
                   schedule_support_r1_row_count) <
                  (schedule_crop_row_start +
                   schedule_output_row_count))))
                $fatal(1, "P24_STAGE12_RSHR_SUPPORT_NESTING");
        end
        if (rst_n && !clear && done) begin
            if (((ENABLE_PHASE_MORPH_STEM == 0) &&
                 (identity_records_loaded != 64'd19152)) ||
                ((ENABLE_PHASE_MORPH_STEM != 0) &&
                 (identity_records_loaded != 64'd0)) ||
                (spike_records_loaded != 64'd19152) ||
                (assembled_records_loaded != 64'd12544))
                $fatal(1,
                    "P24_STAGE12_PRELOAD_COUNTS id=%0d spike=%0d assembly=%0d",
                    identity_records_loaded, spike_records_loaded,
                    assembled_records_loaded);
        end
    end
    // synthesis translate_on
`endif

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always @(posedge clk) begin
        if(!rst_n || clear || !phase_copy_live) begin
            phase_copy_a_retired<=0;phase_copy_b_retired<=0;
        end else begin
            if(core_input_load_valid && core_input_load_ready)phase_copy_a_retired<=phase_copy_a_retired+1;
            if(phase_spill_wr_valid && phase_spill_wr_ready)phase_copy_b_retired<=phase_copy_b_retired+1;
        end
    end
    // synthesis translate_on
`endif
endmodule

module v8_stage12_phase_credit_fork #(
 parameter integer DATA_W=96,DEPTH=4,
 parameter integer PTR_W=$clog2(DEPTH),COUNT_W=$clog2(DEPTH+1)
)(input logic clk,rst_n,clear,
 input logic in_valid,output wire in_ready,input logic[DATA_W-1:0] in_data,
 output wire a_valid,input logic a_ready,output wire[DATA_W-1:0] a_data,
 output wire b_valid,input logic b_ready,output wire[DATA_W-1:0] b_data,
 output wire quiescent);
 (* ram_style="distributed" *) logic[DATA_W-1:0] payload[0:DEPTH-1];
 logic[PTR_W-1:0] wp,ar,br;
 logic[COUNT_W-1:0] ac,bc;
 wire live=rst_n&&!clear;
 assign in_ready=live&&(ac<DEPTH)&&(bc<DEPTH);
 assign a_valid=live&&(ac!=0);assign b_valid=live&&(bc!=0);
 assign a_data=payload[ar];assign b_data=payload[br];
 assign quiescent=(ac==0)&&(bc==0);
 wire push=in_valid&&in_ready,ap=a_valid&&a_ready,bp=b_valid&&b_ready;
 always_ff @(posedge clk)begin
  if(push)payload[wp]<=in_data;
  if(!rst_n||clear)begin wp<=0;ar<=0;br<=0;ac<=0;bc<=0;end
  else begin
   if(push)wp<=wp+1'b1;if(ap)ar<=ar+1'b1;if(bp)br<=br+1'b1;
   case({push,ap})2'b10:ac<=ac+1'b1;2'b01:ac<=ac-1'b1;default:;endcase
   case({push,bp})2'b10:bc<=bc+1'b1;2'b01:bc<=bc-1'b1;default:;endcase
  end
 end
 initial if(DEPTH<2 || (DEPTH&(DEPTH-1))!=0)$fatal(1,"FORK_DEPTH_POWER_OF_TWO");
endmodule
