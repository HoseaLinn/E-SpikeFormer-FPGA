`timescale 1ns/1ps

// Production default-off op05 P24+P8 exact result-ordering contract.
//
// This file contains the control/ABI part of the op05 P24+P8/E32 vertical
// slice.  It does not claim that the production shared fabric already owns a
// dual-resident 32-output weight bank.  The four modules below make the
// production integration boundary explicit:
//
//   1. exact descriptor/residency eligibility with default-closed enable,
//   2. a two-phase probe/commit mode controller with pre-start fallback, and
//   3. a bit-preserving E32-to-legacy-P24 result serializer.
//
// The production-intent arithmetic split reuses the existing P24 main array
// and adds only one exact signed-10 P8 tail array.  Both arrays consume the same
// accepted dense activation/G2 event.  The earlier full-E32 canary remains an
// arithmetic feasibility proof, not the intended production topology.


module v5_op05_p24p8_e32_exact_eligibility #(
    // Default zero is intentional.  Merely instantiating this module cannot
    // select the experimental path.
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    parameter integer POSITION_COUNT_W = 14,
    parameter integer CHANNEL_W = 9,
    parameter integer OUTPUT_W = 10,
    parameter integer GROUP_COUNT_W = 7,
    parameter integer RECORD_COUNT_W = 15,
    parameter integer TILE_TAG_W = 16
)(
    input  logic runtime_enable,
    input  logic normal_fullframe_invocation,
    input  logic [4:0] logical_op,

    input  logic [15:0] input_h,
    input  logic [15:0] input_w,
    input  logic [15:0] stored_row_base,
    input  logic [15:0] stored_row_count,
    input  logic [RECORD_COUNT_W-1:0] input_record_count,
    input  logic [15:0] output_row_base,
    input  logic [15:0] output_h,
    input  logic [15:0] output_w,
    input  logic [POSITION_COUNT_W-1:0] position_count,
    input  logic [CHANNEL_W-1:0] input_channels,
    input  logic [GROUP_COUNT_W-1:0] group_count,
    input  logic [1:0] kernel_size,
    input  logic [1:0] stride,
    input  logic [1:0] padding,
    input  logic depthwise,
    input  logic [OUTPUT_W-1:0] output_channels,
    input  logic [RECORD_COUNT_W-1:0] output_record_count,
    input  logic [5:0] output_shift,
    input  logic residual_add,
    input  logic save_identity,

    // These are future main-P24/tail-P8 context certificates.  Main remains in
    // the current production P24 bank; the missing resource is an 8-row tail
    // sidecar that can remain resident at the same epoch.
    input  logic main_tail_context_ready,
    input  logic main_resident_valid,
    input  logic tail_resident_valid,
    input  logic [OUTPUT_W-1:0] main_output_base,
    input  logic [OUTPUT_W-1:0] tail_output_base,
    input  logic [5:0] main_output_count,
    input  logic [5:0] tail_output_count,
    input  logic [GROUP_COUNT_W-1:0] main_group_count,
    input  logic [GROUP_COUNT_W-1:0] tail_group_count,
    input  logic [TILE_TAG_W-1:0] main_tile_tag,
    input  logic [TILE_TAG_W-1:0] tail_tile_tag,
    input  logic main_epoch,
    input  logic tail_epoch,
    input  logic main_weight_format_signed10,
    input  logic tail_weight_format_signed10,
    input  logic exact_arithmetic_contract_valid,
    input  logic exact_weight_payload_certificate_valid,
    input  logic tail_spool_ready,
    input  logic result_path_quiescent,
    input  logic g2_enabled,
    input  logic g2_support_certificate_valid,

    // descriptor_candidate is evaluated before the experimental weight probe.
    // eligible additionally requires both resident fragments and certificates.
    output logic descriptor_candidate,
    output logic eligible,
    output logic [19:0] reject_reasons
);
    localparam integer R_COMPILE_DISABLED  = 0;
    localparam integer R_RUNTIME_DISABLED  = 1;
    localparam integer R_INVOCATION_OR_OP  = 2;
    localparam integer R_INPUT_GEOMETRY    = 3;
    localparam integer R_INPUT_SHAPE       = 4;
    localparam integer R_OUTPUT_GEOMETRY   = 5;
    localparam integer R_POSITION_COUNT    = 6;
    localparam integer R_KERNEL_GEOMETRY   = 7;
    localparam integer R_OUTPUT_SHAPE      = 8;
    localparam integer R_POSTPROCESS       = 9;
    localparam integer R_WEIGHT_CONTEXT    = 10;
    localparam integer R_MAIN_RESIDENCY    = 11;
    localparam integer R_TAIL_RESIDENCY    = 12;
    localparam integer R_FRAGMENT_GEOMETRY = 13;
    localparam integer R_FRAGMENT_METADATA = 14;
    localparam integer R_FRAGMENT_EPOCH    = 15;
    localparam integer R_WEIGHT_FORMAT     = 16;
    localparam integer R_EXACT_CERTIFICATE = 17;
    localparam integer R_RESULT_PATH       = 18;
    localparam integer R_G2_CERTIFICATE    = 19;

    logic [19:0] descriptor_reject_reasons;

    always_comb begin
        reject_reasons = '0;

        reject_reasons[R_COMPILE_DISABLED] =
            (ENABLE_OP05_P24P8_E32 == 0);
        reject_reasons[R_RUNTIME_DISABLED] = !runtime_enable;
        reject_reasons[R_INVOCATION_OR_OP] =
            !normal_fullframe_invocation || (logical_op != 5'd5);
        reject_reasons[R_INPUT_GEOMETRY] =
            (input_h != 16'd56) ||
            (input_w != 16'd56) ||
            (stored_row_base != 16'd0) ||
            (stored_row_count != 16'd56);
        reject_reasons[R_INPUT_SHAPE] =
            (input_channels != CHANNEL_W'(128)) ||
            (input_record_count != RECORD_COUNT_W'(18816)) ||
            (group_count != GROUP_COUNT_W'(36));
        reject_reasons[R_OUTPUT_GEOMETRY] =
            (output_row_base != 16'd0) ||
            (output_h != 16'd56) ||
            (output_w != 16'd56);
        reject_reasons[R_POSITION_COUNT] =
            (position_count != POSITION_COUNT_W'(3136));
        reject_reasons[R_KERNEL_GEOMETRY] =
            (kernel_size != 2'd3) ||
            (stride != 2'd1) ||
            (padding != 2'd1) ||
            depthwise;
        reject_reasons[R_OUTPUT_SHAPE] =
            (output_channels != OUTPUT_W'(32)) ||
            (output_record_count != RECORD_COUNT_W'(6272));
        reject_reasons[R_POSTPROCESS] =
            (output_shift != 6'd2) ||
            !residual_add ||
            save_identity;

        reject_reasons[R_WEIGHT_CONTEXT] = !main_tail_context_ready;
        reject_reasons[R_MAIN_RESIDENCY] = !main_resident_valid;
        reject_reasons[R_TAIL_RESIDENCY] = !tail_resident_valid;
        reject_reasons[R_FRAGMENT_GEOMETRY] =
            (main_output_base != OUTPUT_W'(0)) ||
            (main_output_count != 6'd24) ||
            (tail_output_base != OUTPUT_W'(24)) ||
            (tail_output_count != 6'd8);
        reject_reasons[R_FRAGMENT_METADATA] =
            (main_group_count != GROUP_COUNT_W'(36)) ||
            (tail_group_count != GROUP_COUNT_W'(36)) ||
            (main_tile_tag != TILE_TAG_W'(16'h0500)) ||
            (tail_tile_tag != TILE_TAG_W'(16'h0501));
        reject_reasons[R_FRAGMENT_EPOCH] = (main_epoch != tail_epoch);
        reject_reasons[R_WEIGHT_FORMAT] =
            !main_weight_format_signed10 ||
            !tail_weight_format_signed10;
        reject_reasons[R_EXACT_CERTIFICATE] =
            !exact_arithmetic_contract_valid ||
            !exact_weight_payload_certificate_valid;
        reject_reasons[R_RESULT_PATH] =
            !tail_spool_ready || !result_path_quiescent;
        reject_reasons[R_G2_CERTIFICATE] =
            g2_enabled && !g2_support_certificate_valid;
    end

    always_comb begin
        descriptor_reject_reasons = reject_reasons;
        descriptor_reject_reasons[R_WEIGHT_CONTEXT] = 1'b0;
        descriptor_reject_reasons[R_MAIN_RESIDENCY] = 1'b0;
        descriptor_reject_reasons[R_TAIL_RESIDENCY] = 1'b0;
        descriptor_reject_reasons[R_FRAGMENT_GEOMETRY] = 1'b0;
        descriptor_reject_reasons[R_FRAGMENT_METADATA] = 1'b0;
        descriptor_reject_reasons[R_FRAGMENT_EPOCH] = 1'b0;
        descriptor_reject_reasons[R_WEIGHT_FORMAT] = 1'b0;
        descriptor_reject_reasons[R_EXACT_CERTIFICATE] = 1'b0;
        descriptor_reject_reasons[R_RESULT_PATH] = 1'b0;
        descriptor_reject_reasons[R_G2_CERTIFICATE] = 1'b0;
    end

    assign descriptor_candidate = !(|descriptor_reject_reasons);
    assign eligible = !(|reject_reasons);

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (ENABLE_OP05_P24P8_E32 != 1))
            $fatal(1, "OP05_E32_ENABLE_PARAMETER_NOT_BOOLEAN");
        if ((POSITION_COUNT_W < 12) || (CHANNEL_W < 8) ||
            (OUTPUT_W < 6) || (GROUP_COUNT_W < 6) ||
            (RECORD_COUNT_W < 15) || (TILE_TAG_W != 16))
            $fatal(1, "OP05_E32_ELIGIBILITY_WIDTH_CONTRACT");
    end
    // synthesis translate_on
`endif
endmodule


// Resource-feasible production result broker.  The P24 main result and the
// signed10 P8 tail result for one position are captured independently, then
// emitted as two ordinary legacy-P24 packets in MAIN -> TAIL order.  This lets
// the existing result/identity join perform the exact residual and threshold
// operation for both fragments.  The Conv Core writes MAIN directly and
// stores only the 8x3-bit postprocessed TAIL spike until tile-major drain.
module v5_op05_p24_p8_legacy_fragment_interleaver #(
    parameter integer MAIN_PE_COUNT = 24,
    parameter integer TAIL_PE_COUNT = 8,
    parameter integer BW_ACC = 48,
    parameter integer OP05_POSITIONS = 3136,
    parameter integer POS_W = 14,
    parameter integer OUTPUT_W = 10,
    parameter integer TILE_TAG_W = 16
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic fault_abort_clear,

    input  logic main_valid,
    output logic main_ready,
    input  logic [POS_W-1:0] main_position,
    input  logic [OUTPUT_W-1:0] main_output_base,
    input  logic [TILE_TAG_W-1:0] main_tile_tag,
    input  logic [MAIN_PE_COUNT-1:0] main_pe_mask,
    input  logic [MAIN_PE_COUNT*BW_ACC-1:0] main_acc,
    input  logic main_epoch,

    input  logic tail_valid,
    output logic tail_ready,
    input  logic [POS_W-1:0] tail_position,
    input  logic [OUTPUT_W-1:0] tail_output_base,
    input  logic [TILE_TAG_W-1:0] tail_tile_tag,
    input  logic [TAIL_PE_COUNT-1:0] tail_pe_mask,
    input  logic [TAIL_PE_COUNT*BW_ACC-1:0] tail_acc,
    input  logic tail_epoch,

    output logic out_valid,
    input  logic out_ready,
    output logic [POS_W-1:0] out_position,
    output logic [OUTPUT_W-1:0] out_output_base,
    output logic [TILE_TAG_W-1:0] out_tile_tag,
    output logic [MAIN_PE_COUNT-1:0] out_pe_mask,
    output logic [MAIN_PE_COUNT*BW_ACC-1:0] out_acc,
    output logic frame_done,
    output logic quiescent,
    output logic fault
);
    logic main_slot_valid_q;
    logic [POS_W-1:0] main_slot_position_q;
    logic [MAIN_PE_COUNT*BW_ACC-1:0] main_slot_acc_q;
    logic main_slot_epoch_q;
    logic tail_slot_valid_q;
    logic [POS_W-1:0] tail_slot_position_q;
    logic [TAIL_PE_COUNT*BW_ACC-1:0] tail_slot_acc_q;
    logic tail_slot_epoch_q;
    logic emit_tail_q;
    logic [POS_W-1:0] expected_position_q;
    logic fault_q;
    logic main_fire;
    logic tail_fire;
    logic out_fire;
    logic main_contract_ok;
    logic tail_contract_ok;
    logic pair_contract_ok;

    assign main_contract_ok =
        (main_position < POS_W'(OP05_POSITIONS)) &&
        (main_output_base == OUTPUT_W'(0)) &&
        (main_tile_tag == TILE_TAG_W'(16'h0500)) &&
        (main_pe_mask == {MAIN_PE_COUNT{1'b1}});
    assign tail_contract_ok =
        (tail_position < POS_W'(OP05_POSITIONS)) &&
        (tail_output_base == OUTPUT_W'(24)) &&
        (tail_tile_tag == TILE_TAG_W'(16'h0501)) &&
        (tail_pe_mask == {TAIL_PE_COUNT{1'b1}});
    assign pair_contract_ok =
        (main_slot_position_q == tail_slot_position_q) &&
        (main_slot_position_q == expected_position_q) &&
        (main_slot_epoch_q == tail_slot_epoch_q);

    // A pair remains resident until both fragments have retired.  The next
    // pair is admitted after the TAIL handshake; two output clocks per
    // position are far below op05's 36-group compute interval.
    assign main_ready = rst_n && !clear && !fault_q &&
                        !main_slot_valid_q;
    assign tail_ready = rst_n && !clear && !fault_q &&
                        !tail_slot_valid_q;
    assign main_fire = main_valid && main_ready;
    assign tail_fire = tail_valid && tail_ready;
    assign out_valid = main_slot_valid_q && tail_slot_valid_q &&
                       pair_contract_ok && !fault_q;
    assign out_fire = out_valid && out_ready;

    always_comb begin
        out_position = main_slot_position_q;
        out_output_base = OUTPUT_W'(0);
        out_tile_tag = TILE_TAG_W'(16'h0500);
        out_pe_mask = {MAIN_PE_COUNT{1'b1}};
        out_acc = main_slot_acc_q;
        if (emit_tail_q) begin
            out_position = tail_slot_position_q;
            out_output_base = OUTPUT_W'(24);
            out_tile_tag = TILE_TAG_W'(16'h0501);
            out_pe_mask = {{(MAIN_PE_COUNT-TAIL_PE_COUNT){1'b0}},
                           {TAIL_PE_COUNT{1'b1}}};
            out_acc = '0;
            out_acc[0 +: TAIL_PE_COUNT*BW_ACC] = tail_slot_acc_q;
        end
    end

    assign quiescent = !main_slot_valid_q && !tail_slot_valid_q &&
                       !emit_tail_q && (expected_position_q == '0) &&
                       !fault_q;
    assign fault = fault_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            main_slot_valid_q <= 1'b0;
            tail_slot_valid_q <= 1'b0;
            emit_tail_q <= 1'b0;
            expected_position_q <= '0;
            frame_done <= 1'b0;
            fault_q <= 1'b0;
        end else begin
            frame_done <= 1'b0;

            if (main_fire) begin
                // Payload storage follows the handshake alone.  Contract
                // failure controls only valid/fault, so pointer-derived
                // position/mask checks cannot become CEs on all 1152 wide
                // accumulator bits.
                main_slot_position_q <= main_position;
                main_slot_acc_q <= main_acc;
                main_slot_epoch_q <= main_epoch;
                if (!main_contract_ok)
                    fault_q <= 1'b1;
                else
                    main_slot_valid_q <= 1'b1;
            end
            if (tail_fire) begin
                tail_slot_position_q <= tail_position;
                tail_slot_acc_q <= tail_acc;
                tail_slot_epoch_q <= tail_epoch;
                if (!tail_contract_ok)
                    fault_q <= 1'b1;
                else
                    tail_slot_valid_q <= 1'b1;
            end

            if (main_slot_valid_q && tail_slot_valid_q &&
                !pair_contract_ok)
                fault_q <= 1'b1;

            if (out_fire) begin
                if (!emit_tail_q) begin
                    emit_tail_q <= 1'b1;
                end else begin
                    main_slot_valid_q <= 1'b0;
                    tail_slot_valid_q <= 1'b0;
                    emit_tail_q <= 1'b0;
                    if (expected_position_q + 1'b1 ==
                        POS_W'(OP05_POSITIONS)) begin
                        expected_position_q <= '0;
                        frame_done <= 1'b1;
                    end else begin
                        expected_position_q <=
                            expected_position_q + 1'b1;
                    end
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((MAIN_PE_COUNT != 24) || (TAIL_PE_COUNT != 8) ||
            (BW_ACC != 48) || (OP05_POSITIONS != 3136) ||
            (POS_W < 12) || (OUTPUT_W < 5) || (TILE_TAG_W != 16))
            $fatal(1, "OP05_FRAGMENT_INTERLEAVER_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (rst_n && !clear && !fault_abort_clear) begin
            if (main_fire && !main_contract_ok)
                $fatal(1, "OP05_FRAGMENT_MAIN_CONTRACT");
            if (tail_fire && !tail_contract_ok)
                $fatal(1, "OP05_FRAGMENT_TAIL_CONTRACT");
            if (out_valid && !pair_contract_ok)
                $fatal(1, "OP05_FRAGMENT_PAIR_CONTRACT");
        end
    end
    // synthesis translate_on
`endif
endmodule


// Two-phase selection:
//
//   descriptor candidate -> probe/load main P24 plus tail P8 weight contexts
//                        -> final resident certificate -> E32 start
//   any pre-start reject -> cancel experimental bank -> legacy start
//
// Once an E32 start is accepted, an E32 fault is terminal.  It is never
// converted into a mid-run legacy retry, because activation/result side effects
// may already have escaped.
module v5_op05_p24p8_e32_mode_controller (
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic fault_abort_clear,

    input  logic op_begin_valid,
    output logic op_begin_ready,
    input  logic descriptor_candidate,

    output logic probe_start_valid,
    input  logic probe_start_ready,
    input  logic probe_done,
    input  logic probe_reject,
    input  logic probe_fault,
    input  logic final_eligible,
    output logic probe_cancel,

    output logic legacy_start_valid,
    input  logic legacy_start_ready,
    input  logic legacy_done,
    input  logic legacy_fault,

    output logic e32_start_valid,
    input  logic e32_start_ready,
    input  logic e32_done,
    input  logic e32_fault,

    output logic active,
    output logic run_legacy_mode,
    output logic run_e32_mode,
    output logic fallback_selected,
    output logic op_done,
    output logic fault,
    output logic [63:0] e32_selected_ops,
    output logic [63:0] fallback_ops
);
    typedef enum logic [3:0] {
        C_IDLE,
        C_PROBE_START,
        C_PROBE_WAIT,
        C_LEGACY_START,
        C_LEGACY_RUN,
        C_E32_START,
        C_E32_RUN,
        C_FAULT
    } control_state_t;

    control_state_t state_q;
    logic fallback_q;
    logic fault_q;

    assign op_begin_ready = rst_n && !clear && !fault_q &&
                            (state_q == C_IDLE);
    assign probe_start_valid = (state_q == C_PROBE_START);
    assign legacy_start_valid = (state_q == C_LEGACY_START);
    assign e32_start_valid = (state_q == C_E32_START);
    assign probe_cancel =
        (state_q == C_PROBE_WAIT) && probe_done &&
        (probe_reject || !final_eligible);

    assign active = (state_q != C_IDLE) && (state_q != C_FAULT);
    assign run_legacy_mode =
        (state_q == C_LEGACY_START) || (state_q == C_LEGACY_RUN);
    assign run_e32_mode =
        (state_q == C_E32_START) || (state_q == C_E32_RUN);
    assign fallback_selected = fallback_q;
    assign fault = fault_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            state_q <= C_IDLE;
            fallback_q <= 1'b0;
            fault_q <= 1'b0;
            op_done <= 1'b0;
            e32_selected_ops <= '0;
            fallback_ops <= '0;
        end else begin
            op_done <= 1'b0;

            unique case (state_q)
                C_IDLE: begin
                    fallback_q <= 1'b0;
                    if (op_begin_valid && op_begin_ready) begin
                        if (descriptor_candidate) begin
                            state_q <= C_PROBE_START;
                        end else begin
                            fallback_q <= 1'b1;
                            fallback_ops <= fallback_ops + 64'd1;
                            state_q <= C_LEGACY_START;
                        end
                    end
                end

                C_PROBE_START: begin
                    if (probe_start_valid && probe_start_ready)
                        state_q <= C_PROBE_WAIT;
                end

                C_PROBE_WAIT: begin
                    if (probe_fault) begin
                        // A transport/protocol fault is not a certificate
                        // rejection and must never be hidden by a fallback.
                        fault_q <= 1'b1;
                        state_q <= C_FAULT;
                    end else if (probe_done) begin
                        if (final_eligible && !probe_reject) begin
                            e32_selected_ops <= e32_selected_ops + 64'd1;
                            state_q <= C_E32_START;
                        end else begin
                            fallback_q <= 1'b1;
                            fallback_ops <= fallback_ops + 64'd1;
                            state_q <= C_LEGACY_START;
                        end
                    end
                end

                C_LEGACY_START: begin
                    if (legacy_start_valid && legacy_start_ready)
                        state_q <= C_LEGACY_RUN;
                end

                C_LEGACY_RUN: begin
                    if (legacy_fault) begin
                        fault_q <= 1'b1;
                        state_q <= C_FAULT;
                    end else if (legacy_done) begin
                        op_done <= 1'b1;
                        state_q <= C_IDLE;
                    end
                end

                C_E32_START: begin
                    if (e32_start_valid && e32_start_ready)
                        state_q <= C_E32_RUN;
                end

                C_E32_RUN: begin
                    if (e32_fault) begin
                        // Deliberately no fallback after E32 start.
                        fault_q <= 1'b1;
                        state_q <= C_FAULT;
                    end else if (e32_done) begin
                        op_done <= 1'b1;
                        state_q <= C_IDLE;
                    end
                end

                C_FAULT: begin
                    fault_q <= 1'b1;
                end

                default: begin
                    fault_q <= 1'b1;
                    state_q <= C_FAULT;
                end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && !fault_abort_clear) begin
            if (run_legacy_mode && run_e32_mode)
                $fatal(1, "OP05_E32_BOTH_MODES_SELECTED");
            if ((state_q == C_E32_RUN) && fallback_q)
                $fatal(1, "OP05_E32_FALLBACK_CHANGED_AFTER_START");
            if ((state_q == C_PROBE_WAIT) && probe_done &&
                final_eligible && !probe_reject && probe_fault)
                $fatal(1, "OP05_E32_PROBE_DONE_AND_FAULT");
        end
    end
    // synthesis translate_on
`endif
endmodule


// Elastic result join for the production-intent physical split:
//
//   existing P24 main array  +  new exact P8 tail array  -> logical E32 result
//
// The two engines share one accepted activation/G2 event but may have different
// fixed arithmetic latencies.  Independent one-entry slots absorb that skew.
// A result is released only when position, run epoch and the complete legacy
// fragment metadata agree.  Either source can replace its consumed slot on the
// same edge, so the join supports one logical E32 result per cycle.
module v5_op05_p24_p8_atomic_result_join #(
    parameter integer MAIN_PE_COUNT = 24,
    parameter integer TAIL_PE_COUNT = 8,
    parameter integer BW_ACC = 48,
    parameter integer POS_W = 14,
    parameter integer OUTPUT_W = 10,
    parameter integer TILE_TAG_W = 16
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic fault_abort_clear,

    input  logic main_valid,
    output logic main_ready,
    input  logic [POS_W-1:0] main_position,
    input  logic [OUTPUT_W-1:0] main_output_base,
    input  logic [TILE_TAG_W-1:0] main_tile_tag,
    input  logic [MAIN_PE_COUNT-1:0] main_pe_mask,
    input  logic [MAIN_PE_COUNT*BW_ACC-1:0] main_acc,
    input  logic main_epoch,

    input  logic tail_valid,
    output logic tail_ready,
    input  logic [POS_W-1:0] tail_position,
    input  logic [OUTPUT_W-1:0] tail_output_base,
    input  logic [TILE_TAG_W-1:0] tail_tile_tag,
    input  logic [TAIL_PE_COUNT-1:0] tail_pe_mask,
    input  logic [TAIL_PE_COUNT*BW_ACC-1:0] tail_acc,
    input  logic tail_epoch,

    output logic out_valid,
    input  logic out_ready,
    output logic [POS_W-1:0] out_position,
    output logic [OUTPUT_W-1:0] out_output_base,
    output logic [TILE_TAG_W-1:0] out_tile_tag,
    output logic [MAIN_PE_COUNT+TAIL_PE_COUNT-1:0] out_pe_mask,
    output logic [(MAIN_PE_COUNT+TAIL_PE_COUNT)*BW_ACC-1:0] out_acc,
    output logic out_epoch,

    output logic quiescent,
    output logic fault,
    output logic [63:0] joined_results,
    output logic [63:0] main_skew_wait_cycles,
    output logic [63:0] tail_skew_wait_cycles,
    output logic [63:0] output_backpressure_cycles
);
    logic main_slot_valid_q;
    logic [POS_W-1:0] main_slot_position_q;
    logic [MAIN_PE_COUNT*BW_ACC-1:0] main_slot_acc_q;
    logic main_slot_epoch_q;

    logic tail_slot_valid_q;
    logic [POS_W-1:0] tail_slot_position_q;
    logic [TAIL_PE_COUNT*BW_ACC-1:0] tail_slot_acc_q;
    logic tail_slot_epoch_q;

    logic main_input_contract_ok;
    logic tail_input_contract_ok;
    logic pair_metadata_ok;
    logic join_fire;
    logic main_fire;
    logic tail_fire;
    logic fault_q;

    assign main_input_contract_ok =
        (main_position < POS_W'(3136)) &&
        (main_output_base == OUTPUT_W'(0)) &&
        (main_tile_tag == TILE_TAG_W'(16'h0500)) &&
        (main_pe_mask == {MAIN_PE_COUNT{1'b1}});
    assign tail_input_contract_ok =
        (tail_position < POS_W'(3136)) &&
        (tail_output_base == OUTPUT_W'(24)) &&
        (tail_tile_tag == TILE_TAG_W'(16'h0501)) &&
        (tail_pe_mask == {TAIL_PE_COUNT{1'b1}});

    assign pair_metadata_ok =
        (main_slot_position_q == tail_slot_position_q) &&
        (main_slot_epoch_q == tail_slot_epoch_q);
    assign out_valid = main_slot_valid_q && tail_slot_valid_q &&
                       pair_metadata_ok && !fault_q;
    assign join_fire = out_valid && out_ready;
    assign main_ready = rst_n && !clear && !fault_q &&
                        (!main_slot_valid_q || join_fire);
    assign tail_ready = rst_n && !clear && !fault_q &&
                        (!tail_slot_valid_q || join_fire);
    assign main_fire = main_valid && main_ready;
    assign tail_fire = tail_valid && tail_ready;

    assign out_position = main_slot_position_q;
    assign out_output_base = OUTPUT_W'(0);
    assign out_tile_tag = TILE_TAG_W'(16'h0500);
    assign out_pe_mask = {
        {TAIL_PE_COUNT{1'b1}}, {MAIN_PE_COUNT{1'b1}}
    };
    assign out_acc = {tail_slot_acc_q, main_slot_acc_q};
    assign out_epoch = main_slot_epoch_q;
    assign quiescent = !main_slot_valid_q && !tail_slot_valid_q && !fault_q;
    assign fault = fault_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            main_slot_valid_q <= 1'b0;
            tail_slot_valid_q <= 1'b0;
            fault_q <= 1'b0;
            joined_results <= '0;
            main_skew_wait_cycles <= '0;
            tail_skew_wait_cycles <= '0;
            output_backpressure_cycles <= '0;
        end else begin
            if (join_fire) begin
                main_slot_valid_q <= 1'b0;
                tail_slot_valid_q <= 1'b0;
                joined_results <= joined_results + 64'd1;
            end

            if (main_fire) begin
                if (!main_input_contract_ok) begin
                    fault_q <= 1'b1;
                end else begin
                    main_slot_valid_q <= 1'b1;
                    main_slot_position_q <= main_position;
                    main_slot_acc_q <= main_acc;
                    main_slot_epoch_q <= main_epoch;
                end
            end

            if (tail_fire) begin
                if (!tail_input_contract_ok) begin
                    fault_q <= 1'b1;
                end else begin
                    tail_slot_valid_q <= 1'b1;
                    tail_slot_position_q <= tail_position;
                    tail_slot_acc_q <= tail_acc;
                    tail_slot_epoch_q <= tail_epoch;
                end
            end

            if (main_slot_valid_q && !tail_slot_valid_q)
                tail_skew_wait_cycles <= tail_skew_wait_cycles + 64'd1;
            if (tail_slot_valid_q && !main_slot_valid_q)
                main_skew_wait_cycles <= main_skew_wait_cycles + 64'd1;
            if (out_valid && !out_ready)
                output_backpressure_cycles <=
                    output_backpressure_cycles + 64'd1;

            if (main_slot_valid_q && tail_slot_valid_q &&
                !pair_metadata_ok)
                fault_q <= 1'b1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic held_out_q;
    logic [POS_W-1:0] held_position_q;
    logic [(MAIN_PE_COUNT+TAIL_PE_COUNT)*BW_ACC-1:0] held_acc_q;
    logic held_epoch_q;

    initial begin
        if ((MAIN_PE_COUNT != 24) || (TAIL_PE_COUNT != 8) ||
            (BW_ACC != 48) || (POS_W < 12) ||
            (OUTPUT_W < 5) || (TILE_TAG_W != 16))
            $fatal(1, "OP05_P24_P8_JOIN_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            held_out_q <= 1'b0;
        end else begin
            if (main_fire && !main_input_contract_ok)
                $error("OP05_P24_P8_JOIN_MAIN_CONTRACT_REJECT");
            if (tail_fire && !tail_input_contract_ok)
                $error("OP05_P24_P8_JOIN_TAIL_CONTRACT_REJECT");
            if (held_out_q &&
                ((!out_valid) ||
                 (out_position !== held_position_q) ||
                 (out_acc !== held_acc_q) ||
                 (out_epoch !== held_epoch_q)))
                $fatal(1, "OP05_P24_P8_JOIN_CHANGED_WHILE_STALLED");

            held_out_q <= out_valid && !out_ready;
            if (out_valid && !out_ready) begin
                held_position_q <= out_position;
                held_acc_q <= out_acc;
                held_epoch_q <= out_epoch;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule


// Converts native 32-lane op05 results into the exact global tile-major ABI
// consumed by the current P24 result_identity_join and frame_store:
//
//   first:  position 0..3135, base=0,  tile=0, tag=16'h0500, lanes 0..23
//   then:   position 0..3135, base=24, tile=1, tag=16'h0501, E32 lanes
//           24..31 moved to legacy lanes 0..7.
//
// E32 naturally produces both output fragments per position.  The legacy core
// instead completes every position of tile0 before starting tile1.  A full
// 3136x8x48 tail accumulator RAM is therefore not optional if the old temporal
// ABI is to remain exact.  Main packets use an elastic slot and may accept one
// native E32 result per cycle; tail packets drain after the final main packet.
module v5_op05_e32_to_legacy_p24_result_serializer #(
    parameter integer E32_PE_COUNT = 32,
    parameter integer LEGACY_PE_COUNT = 24,
    parameter integer BW_ACC = 48,
    parameter integer OP05_POSITIONS = 3136,
    parameter integer POS_W = 14,
    parameter integer OUTPUT_W = 10,
    parameter integer TILE_TAG_W = 16
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic fault_abort_clear,

    input  logic in_valid,
    output logic in_ready,
    input  logic [POS_W-1:0] in_position,
    input  logic [OUTPUT_W-1:0] in_output_base,
    input  logic [TILE_TAG_W-1:0] in_tile_tag,
    input  logic [E32_PE_COUNT-1:0] in_pe_mask,
    input  logic [E32_PE_COUNT*BW_ACC-1:0] in_acc,

    output logic out_valid,
    input  logic out_ready,
    output logic [POS_W-1:0] out_position,
    output logic [OUTPUT_W-1:0] out_output_base,
    output logic [3:0] out_output_tile,
    output logic [TILE_TAG_W-1:0] out_tile_tag,
    output logic [LEGACY_PE_COUNT-1:0] out_pe_mask,
    output logic [LEGACY_PE_COUNT*BW_ACC-1:0] out_acc,
    output logic out_packet_last,

    output logic main_packet_fire,
    output logic tail_packet_fire,
    output logic native_result_retire,
    output logic frame_done,
    output logic quiescent,
    output logic fault,
    output logic [63:0] accepted_native_results,
    output logic [63:0] emitted_legacy_packets
);
    typedef enum logic [1:0] {
        S_CAPTURE_MAIN,
        S_DRAIN_TAIL,
        S_FAULT
    } serializer_state_t;

    serializer_state_t state_q;
    (* ram_style = "block" *)
    logic [8*BW_ACC-1:0] tail_acc_memory [0:OP05_POSITIONS-1];

    logic [POS_W-1:0] capture_position_q;
    logic capture_complete_q;
    logic main_valid_q;
    logic [POS_W-1:0] main_position_q;
    logic [LEGACY_PE_COUNT*BW_ACC-1:0] main_acc_q;

    logic [POS_W-1:0] tail_read_issue_position_q;
    logic tail_read_valid_q;
    logic [POS_W-1:0] tail_read_position_q;
    logic [8*BW_ACC-1:0] tail_read_acc_q;

    logic fault_q;
    logic input_contract_ok;
    logic input_fire;
    logic output_fire;
    logic main_slot_ready;
    logic tail_read_slot_ready;
    logic tail_read_issue;

    assign input_contract_ok =
        (in_position == capture_position_q) &&
        (in_position < POS_W'(OP05_POSITIONS)) &&
        (in_output_base == OUTPUT_W'(0)) &&
        (in_tile_tag == TILE_TAG_W'(16'h0500)) &&
        (in_pe_mask == {E32_PE_COUNT{1'b1}});

    assign main_slot_ready = !main_valid_q || out_ready;
    assign in_ready = rst_n && !clear && !fault_q &&
                      (state_q == S_CAPTURE_MAIN) &&
                      !capture_complete_q && main_slot_ready;
    assign input_fire = in_valid && in_ready;
    assign out_valid = !fault_q &&
        (((state_q == S_CAPTURE_MAIN) && main_valid_q) ||
         ((state_q == S_DRAIN_TAIL) && tail_read_valid_q));
    assign output_fire = out_valid && out_ready;
    assign main_packet_fire =
        output_fire && (state_q == S_CAPTURE_MAIN);
    assign tail_packet_fire =
        output_fire && (state_q == S_DRAIN_TAIL);
    assign native_result_retire = input_fire && input_contract_ok;
    assign quiescent = (state_q == S_CAPTURE_MAIN) &&
        (capture_position_q == '0) && !capture_complete_q &&
        !main_valid_q && !fault_q;
    assign fault = fault_q;

    assign tail_read_slot_ready = !tail_read_valid_q || out_ready;
    assign tail_read_issue = (state_q == S_DRAIN_TAIL) &&
        (tail_read_issue_position_q < POS_W'(OP05_POSITIONS)) &&
        tail_read_slot_ready;

    always_comb begin
        out_position = '0;
        out_output_base = '0;
        out_output_tile = '0;
        out_tile_tag = TILE_TAG_W'(16'h0500);
        out_pe_mask = '0;
        out_acc = '0;
        out_packet_last = 1'b0;

        if (state_q == S_CAPTURE_MAIN) begin
            out_position = main_position_q;
            out_output_base = OUTPUT_W'(0);
            out_output_tile = 4'd0;
            out_tile_tag = TILE_TAG_W'(16'h0500);
            out_pe_mask = {LEGACY_PE_COUNT{1'b1}};
            out_acc = main_acc_q;
        end else if (state_q == S_DRAIN_TAIL) begin
            out_position = tail_read_position_q;
            out_output_base = OUTPUT_W'(24);
            out_output_tile = 4'd1;
            out_tile_tag = TILE_TAG_W'(16'h0501);
            out_pe_mask = {{(LEGACY_PE_COUNT-8){1'b0}}, 8'hff};
            out_acc[0 +: 8*BW_ACC] = tail_read_acc_q;
            out_packet_last = 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            state_q <= S_CAPTURE_MAIN;
            capture_position_q <= '0;
            capture_complete_q <= 1'b0;
            main_valid_q <= 1'b0;
            tail_read_issue_position_q <= '0;
            tail_read_valid_q <= 1'b0;
            fault_q <= 1'b0;
            frame_done <= 1'b0;
            accepted_native_results <= '0;
            emitted_legacy_packets <= '0;
        end else begin
            frame_done <= 1'b0;

            unique case (state_q)
                S_CAPTURE_MAIN: begin
                    if (main_valid_q && out_ready)
                        main_valid_q <= 1'b0;

                    if (input_fire) begin
                        if (!input_contract_ok) begin
                            fault_q <= 1'b1;
                            state_q <= S_FAULT;
                        end else begin
                            main_valid_q <= 1'b1;
                            main_position_q <= in_position;
                            main_acc_q <= in_acc[
                                0 +: LEGACY_PE_COUNT*BW_ACC];
                            tail_acc_memory[capture_position_q] <= in_acc[
                                LEGACY_PE_COUNT*BW_ACC +: 8*BW_ACC];
                            accepted_native_results <=
                                accepted_native_results + 64'd1;
                            if (capture_position_q + 1'b1 ==
                                POS_W'(OP05_POSITIONS)) begin
                                capture_complete_q <= 1'b1;
                            end else begin
                                capture_position_q <=
                                    capture_position_q + 1'b1;
                            end
                        end
                    end

                    if (main_packet_fire)
                        emitted_legacy_packets <=
                            emitted_legacy_packets + 64'd1;

                    // All native results are resident.  Wait until the final
                    // main packet is accepted before issuing tail RAM reads.
                    if (capture_complete_q &&
                        (!main_valid_q || main_packet_fire)) begin
                        tail_read_issue_position_q <= '0;
                        tail_read_valid_q <= 1'b0;
                        state_q <= S_DRAIN_TAIL;
                    end
                end

                S_DRAIN_TAIL: begin
                    if (tail_read_slot_ready) begin
                        tail_read_valid_q <= tail_read_issue;
                        if (tail_read_issue) begin
                            tail_read_acc_q <= tail_acc_memory[
                                tail_read_issue_position_q];
                            tail_read_position_q <=
                                tail_read_issue_position_q;
                            tail_read_issue_position_q <=
                                tail_read_issue_position_q + 1'b1;
                        end
                    end

                    if (tail_packet_fire) begin
                        emitted_legacy_packets <=
                            emitted_legacy_packets + 64'd1;
                        if (tail_read_position_q + 1'b1 ==
                            POS_W'(OP05_POSITIONS)) begin
                            capture_position_q <= '0;
                            capture_complete_q <= 1'b0;
                            main_valid_q <= 1'b0;
                            tail_read_issue_position_q <= '0;
                            tail_read_valid_q <= 1'b0;
                            frame_done <= 1'b1;
                            state_q <= S_CAPTURE_MAIN;
                        end
                    end
                end

                S_FAULT: begin
                    fault_q <= 1'b1;
                end

                default: begin
                    fault_q <= 1'b1;
                    state_q <= S_FAULT;
                end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic output_hold_q;
    logic [POS_W-1:0] held_position_q;
    logic [OUTPUT_W-1:0] held_output_base_q;
    logic [3:0] held_output_tile_q;
    logic [TILE_TAG_W-1:0] held_tile_tag_q;
    logic [LEGACY_PE_COUNT-1:0] held_pe_mask_q;
    logic [LEGACY_PE_COUNT*BW_ACC-1:0] held_acc_q;

    initial begin
        if ((E32_PE_COUNT != 32) || (LEGACY_PE_COUNT != 24) ||
            (BW_ACC != 48) || (OP05_POSITIONS != 3136) ||
            (POS_W < 12) ||
            (OUTPUT_W < 5) || (TILE_TAG_W != 16))
            $fatal(1, "OP05_E32_SERIALIZER_STATIC_CONTRACT");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_abort_clear) begin
            output_hold_q <= 1'b0;
        end else begin
            if (in_valid && in_ready && !input_contract_ok)
                $error("OP05_E32_SERIALIZER_INPUT_CONTRACT_REJECT");
            if ((state_q == S_CAPTURE_MAIN) && main_valid_q &&
                (main_position_q >= capture_position_q) &&
                !capture_complete_q)
                $fatal(1, "OP05_E32_SERIALIZER_MAIN_POSITION_ORDER");
            if ((state_q == S_DRAIN_TAIL) && tail_read_valid_q &&
                (out_output_tile != 4'd1))
                $fatal(1, "OP05_E32_SERIALIZER_TAIL_TILE_ORDER");
            if (output_hold_q &&
                ((!out_valid) ||
                 (out_position !== held_position_q) ||
                 (out_output_base !== held_output_base_q) ||
                 (out_output_tile !== held_output_tile_q) ||
                 (out_tile_tag !== held_tile_tag_q) ||
                 (out_pe_mask !== held_pe_mask_q) ||
                 (out_acc !== held_acc_q)))
                $fatal(1, "OP05_E32_SERIALIZER_OUTPUT_CHANGED_WHILE_STALLED");

            output_hold_q <= out_valid && !out_ready;
            if (out_valid && !out_ready) begin
                held_position_q <= out_position;
                held_output_base_q <= out_output_base;
                held_output_tile_q <= out_output_tile;
                held_tile_tag_q <= out_tile_tag;
                held_pe_mask_q <= out_pe_mask;
                held_acc_q <= out_acc;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
