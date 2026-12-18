`timescale 1ns/1ps

// Inference-level control plane for the logical dual-Core V5 architecture.
//
// The resident Stage2-to-Stage3 handoff may overlap the certified lifetime
// tail of the Conv-Based SNN Core.  The Transformer-Based SNN Core still
// starts strictly after Conv releases the shared compute fabric.  This module
// has no activation-DDR interface: the handoff command is for the local
// P24/P32 repacker.
//
// total_cycles stops when the hardware result becomes available.  JTAG/host
// result backpressure is intentionally excluded from inference performance.
module v5_p24_dual_core_inference_supervisor #(
    parameter integer ENABLE_LIFETIME_RESIDENT_COSCHED = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic start_valid,
    output logic start_ready,
    // Optional coarse-command sideband.  tri0/tri1 defaults preserve the
    // legacy unconnected ABI as FRONT with an expected result.
    input  tri0 [2:0] start_kind,
    input  tri0 start_context,
    input  tri0 [3:0] start_tag,
    input  tri0 [7:0] start_generation,
    input  tri1 start_expect_result,

    output logic conv_start_valid,
    input  logic conv_start_ready,
    input  logic conv_done,
    input  logic conv_fault,

    output logic handoff_start_valid,
    input  logic handoff_start_ready,
    // Persistent certificate/lease from the final Conv frame.  It may arm
    // the resident repacker during S_CONV_RUN, but Transformer execution is
    // still prohibited until conv_done releases the shared compute fabric.
    input  logic handoff_early_ready,
    input  logic handoff_done,
    input  logic handoff_fault,

    // Local P3/context restore is a control child and never acquires either
    // shared compute owner.
    output logic restore_start_valid,
    input  tri0 restore_start_ready,
    input  tri0 restore_done,
    input  tri0 restore_fault,

    output logic transformer_start_valid,
    input  logic transformer_start_ready,
    input  logic transformer_done,
    input  logic transformer_fault,
    input  logic transformer_top1_valid,
    input  logic [9:0] transformer_top1_index,
    input  logic signed [31:0] transformer_top1_logit_q6,

    output logic result_valid,
    input  logic result_ready,
    output logic [9:0] result_top1_index,
    output logic signed [31:0] result_top1_logit_q6,

    output logic busy,
    // Command completion is a held ready/valid token.  An unconnected ready
    // is pulled high for the historical one-cycle legacy completion.
    output logic done,
    input  tri1 done_ready,
    output logic [2:0] done_kind,
    output logic done_context,
    output logic [3:0] done_tag,
    output logic [7:0] done_generation,
    output logic fault,
    output logic [3:0] state,
    output logic [63:0] total_cycles,
    output logic [63:0] conv_cycles,
    output logic [63:0] handoff_cycles,
    output logic [63:0] transformer_cycles,
    output logic [63:0] restore_cycles,
    output logic [63:0] handoff_overlap_cycles,
    output logic [63:0] handoff_early_starts
);
    typedef enum logic [3:0] {
        S_IDLE              = 4'd0,
        S_CONV_START        = 4'd1,
        S_CONV_RUN          = 4'd2,
        S_HANDOFF_START     = 4'd3,
        S_HANDOFF_RUN       = 4'd4,
        S_TRANSFORMER_START = 4'd5,
        S_TRANSFORMER_RUN   = 4'd6,
        S_WAIT_TOP1         = 4'd7,
        S_RESULT            = 4'd8,
        S_RESTORE_START     = 4'd9,
        S_RESTORE_RUN       = 4'd10,
        S_DONE              = 4'd11,
        S_FAULT             = 4'd15
    } state_t;

    localparam logic [2:0] K_FRONT   = 3'd0;
    localparam logic [2:0] K_P4      = 3'd1;
    localparam logic [2:0] K_SUFFIX  = 3'd2;
    localparam logic [2:0] K_RESTORE = 3'd3;

    localparam int B_INF_IDLE              = 0;
    localparam int B_INF_CONV_START        = 1;
    localparam int B_INF_CONV_RUN          = 2;
    localparam int B_INF_HANDOFF_START     = 3;
    localparam int B_INF_HANDOFF_RUN       = 4;
    localparam int B_INF_TRANSFORMER_START = 5;
    localparam int B_INF_TRANSFORMER_RUN   = 6;
    localparam int B_INF_WAIT_TOP1         = 7;
    localparam int B_INF_RESULT            = 8;
    localparam int B_INF_RESTORE_START     = 9;
    localparam int B_INF_RESTORE_RUN       = 10;
    localparam int B_INF_DONE              = 11;
    localparam int B_INF_FAULT             = 12;
    localparam logic [12:0] OH_INF_IDLE = 13'h0001;

    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 16 *)
    logic [12:0] state_oh_q;
    logic [12:0] state_oh_d;
    state_t state_q;
    logic fault_q;
    logic top1_seen_q;
    logic [9:0] top1_index_q;
    logic signed [31:0] top1_logit_q;
    logic handoff_started_q;
    logic handoff_done_seen_q;
    logic conv_done_seen_q;
    logic [2:0] command_kind_q;
    logic command_context_q;
    logic [3:0] command_tag_q;
    logic [7:0] command_generation_q;
    logic command_expect_result_q;

    logic start_fire;
    logic start_kind_legal;
    logic handoff_start_fire;
    logic handoff_started_now;
    logic handoff_done_now;
    logic result_fire;
    logic restore_start_fire;
    logic done_fire;
    logic component_fault;
    logic count_conv;
    logic count_handoff;
    logic count_transformer;
    logic count_restore;

    assign component_fault = conv_fault || handoff_fault ||
                             transformer_fault || restore_fault;
    assign start_kind_legal = (start_kind == K_FRONT) ||
        (start_kind == K_P4) || (start_kind == K_SUFFIX) ||
        (start_kind == K_RESTORE);
    always_comb begin
        state_q = S_FAULT;
        case (1'b1)
            state_oh_q[B_INF_IDLE]:              state_q = S_IDLE;
            state_oh_q[B_INF_CONV_START]:        state_q = S_CONV_START;
            state_oh_q[B_INF_CONV_RUN]:          state_q = S_CONV_RUN;
            state_oh_q[B_INF_HANDOFF_START]:     state_q = S_HANDOFF_START;
            state_oh_q[B_INF_HANDOFF_RUN]:       state_q = S_HANDOFF_RUN;
            state_oh_q[B_INF_TRANSFORMER_START]: state_q = S_TRANSFORMER_START;
            state_oh_q[B_INF_TRANSFORMER_RUN]:   state_q = S_TRANSFORMER_RUN;
            state_oh_q[B_INF_WAIT_TOP1]:         state_q = S_WAIT_TOP1;
            state_oh_q[B_INF_RESULT]:            state_q = S_RESULT;
            state_oh_q[B_INF_RESTORE_START]:     state_q = S_RESTORE_START;
            state_oh_q[B_INF_RESTORE_RUN]:       state_q = S_RESTORE_RUN;
            state_oh_q[B_INF_DONE]:              state_q = S_DONE;
            state_oh_q[B_INF_FAULT]:             state_q = S_FAULT;
            default:                             state_q = S_FAULT;
        endcase
    end

    assign start_ready = state_oh_q[B_INF_IDLE] && !fault_q &&
                         !component_fault;
    assign start_fire = start_valid && start_ready;

    assign conv_start_valid = state_oh_q[B_INF_CONV_START] && !fault_q;
    assign handoff_start_valid = !fault_q &&
        (state_oh_q[B_INF_HANDOFF_START] ||
         (((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
            state_oh_q[B_INF_CONV_RUN] && !handoff_started_q) &&
          // Revalidate the live commit certificate/watermark on every cycle
          // while the command is stalled.  A previously observed certificate
          // must not authorize a later early start after it is revoked.
          handoff_early_ready));
    assign handoff_start_fire = handoff_start_valid && handoff_start_ready;
    assign handoff_started_now = handoff_started_q || handoff_start_fire;
    assign handoff_done_now = handoff_done_seen_q ||
                              (handoff_done && handoff_started_now);
    assign transformer_start_valid =
        state_oh_q[B_INF_TRANSFORMER_START] && !fault_q;
    assign restore_start_valid =
        state_oh_q[B_INF_RESTORE_START] && !fault_q;
    assign restore_start_fire = restore_start_valid && restore_start_ready;

    assign result_valid = state_oh_q[B_INF_RESULT] && !fault_q;
    assign result_fire = result_valid && result_ready;
    assign result_top1_index = top1_index_q;
    assign result_top1_logit_q6 = top1_logit_q;

    assign done = state_oh_q[B_INF_DONE] && !fault_q;
    assign done_fire = done && done_ready;
    assign done_kind = command_kind_q;
    assign done_context = command_context_q;
    assign done_tag = command_tag_q;
    assign done_generation = command_generation_q;

    assign busy = !state_oh_q[B_INF_IDLE] && !state_oh_q[B_INF_FAULT];
    assign fault = fault_q || state_oh_q[B_INF_FAULT];
    assign state = state_q;

    assign count_conv = state_oh_q[B_INF_CONV_START] ||
                        state_oh_q[B_INF_CONV_RUN];
    assign count_handoff = state_oh_q[B_INF_HANDOFF_START] ||
                           state_oh_q[B_INF_HANDOFF_RUN];
    assign count_transformer =
        state_oh_q[B_INF_TRANSFORMER_START] ||
        state_oh_q[B_INF_TRANSFORMER_RUN] ||
        state_oh_q[B_INF_WAIT_TOP1];
    assign count_restore = state_oh_q[B_INF_RESTORE_START] ||
                           state_oh_q[B_INF_RESTORE_RUN];

    always_comb begin
        state_oh_d = state_oh_q;
        if (clear) begin
            state_oh_d = OH_INF_IDLE;
        end else begin
            case (1'b1)
                state_oh_q[B_INF_IDLE]: begin
                    if (start_fire) begin
                        if (!start_kind_legal ||
                            ((start_kind == K_RESTORE) &&
                             start_expect_result)) begin
                            state_oh_d = 13'b1 << B_INF_FAULT;
                        end else begin
                            unique case (start_kind)
                                K_FRONT:
                                    state_oh_d = 13'b1 << B_INF_CONV_START;
                                K_P4,
                                K_SUFFIX:
                                    state_oh_d =
                                        13'b1 << B_INF_TRANSFORMER_START;
                                K_RESTORE:
                                    state_oh_d = 13'b1 << B_INF_RESTORE_START;
                                default:
                                    state_oh_d = 13'b1 << B_INF_FAULT;
                            endcase
                        end
                    end
                end
                state_oh_q[B_INF_CONV_START]: begin
                    if (conv_start_valid && conv_start_ready)
                        state_oh_d = 13'b1 << B_INF_CONV_RUN;
                end
                state_oh_q[B_INF_CONV_RUN]: begin
                    if (conv_done) begin
                        if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                            handoff_done_now)
                            state_oh_d = 13'b1 << B_INF_TRANSFORMER_START;
                        else if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                                 handoff_started_now)
                            state_oh_d = 13'b1 << B_INF_HANDOFF_RUN;
                        else
                            state_oh_d = 13'b1 << B_INF_HANDOFF_START;
                    end
                end
                state_oh_q[B_INF_HANDOFF_START]: begin
                    if (handoff_start_fire) begin
                        if (handoff_done_now)
                            state_oh_d = 13'b1 << B_INF_TRANSFORMER_START;
                        else
                            state_oh_d = 13'b1 << B_INF_HANDOFF_RUN;
                    end
                end
                state_oh_q[B_INF_HANDOFF_RUN]: begin
                    if (handoff_done_now)
                        state_oh_d = 13'b1 << B_INF_TRANSFORMER_START;
                end
                state_oh_q[B_INF_TRANSFORMER_START]: begin
                    if (transformer_start_valid && transformer_start_ready)
                        state_oh_d = 13'b1 << B_INF_TRANSFORMER_RUN;
                end
                state_oh_q[B_INF_TRANSFORMER_RUN]: begin
                    if (transformer_done) begin
                        if (!command_expect_result_q)
                            state_oh_d = 13'b1 << B_INF_DONE;
                        else if (top1_seen_q || transformer_top1_valid)
                            state_oh_d = 13'b1 << B_INF_RESULT;
                        else
                            state_oh_d = 13'b1 << B_INF_WAIT_TOP1;
                    end
                end
                state_oh_q[B_INF_WAIT_TOP1]: begin
                    if (top1_seen_q || transformer_top1_valid)
                        state_oh_d = 13'b1 << B_INF_RESULT;
                end
                state_oh_q[B_INF_RESULT]: begin
                    if (result_fire)
                        state_oh_d = 13'b1 << B_INF_DONE;
                end
                state_oh_q[B_INF_RESTORE_START]: begin
                    if (restore_start_fire) begin
                        if (restore_done)
                            state_oh_d = 13'b1 << B_INF_DONE;
                        else
                            state_oh_d = 13'b1 << B_INF_RESTORE_RUN;
                    end
                end
                state_oh_q[B_INF_RESTORE_RUN]: begin
                    if (restore_done)
                        state_oh_d = 13'b1 << B_INF_DONE;
                end
                state_oh_q[B_INF_DONE]: begin
                    if (done_fire)
                        state_oh_d = OH_INF_IDLE;
                end
                state_oh_q[B_INF_FAULT]: begin
                    state_oh_d = 13'b1 << B_INF_FAULT;
                end
                default: begin
                    state_oh_d = 13'b1 << B_INF_FAULT;
                end
            endcase

            if (!state_oh_q[B_INF_IDLE] && !state_oh_q[B_INF_RESULT] &&
                !state_oh_q[B_INF_DONE] && component_fault)
                state_oh_d = 13'b1 << B_INF_FAULT;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n)
            state_oh_q <= OH_INF_IDLE;
        else
            state_oh_q <= state_oh_d;
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            fault_q <= 1'b0;
            top1_seen_q <= 1'b0;
            top1_index_q <= '0;
            top1_logit_q <= '0;
            handoff_started_q <= 1'b0;
            handoff_done_seen_q <= 1'b0;
            conv_done_seen_q <= 1'b0;
            command_kind_q <= K_FRONT;
            command_context_q <= 1'b0;
            command_tag_q <= '0;
            command_generation_q <= '0;
            command_expect_result_q <= 1'b1;
            total_cycles <= '0;
            conv_cycles <= '0;
            handoff_cycles <= '0;
            transformer_cycles <= '0;
            restore_cycles <= '0;
            handoff_overlap_cycles <= '0;
            handoff_early_starts <= '0;
        end else begin
            if (count_conv) begin
                total_cycles <= total_cycles + 64'd1;
                conv_cycles <= conv_cycles + 64'd1;
            end else if (count_handoff) begin
                total_cycles <= total_cycles + 64'd1;
                handoff_cycles <= handoff_cycles + 64'd1;
            end else if (count_transformer) begin
                total_cycles <= total_cycles + 64'd1;
                transformer_cycles <= transformer_cycles + 64'd1;
            end else if (count_restore) begin
                total_cycles <= total_cycles + 64'd1;
                restore_cycles <= restore_cycles + 64'd1;
            end

            if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                state_oh_q[B_INF_CONV_RUN] && handoff_started_q &&
                !handoff_done_seen_q)
                handoff_overlap_cycles <=
                    handoff_overlap_cycles + 64'd1;

            if (handoff_start_fire) begin
                handoff_started_q <= 1'b1;
                if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                    state_oh_q[B_INF_CONV_RUN])
                    handoff_early_starts <= handoff_early_starts + 64'd1;
            end
            if (handoff_done && handoff_started_now)
                handoff_done_seen_q <= 1'b1;
            if (state_oh_q[B_INF_CONV_RUN] && conv_done)
                conv_done_seen_q <= 1'b1;

            if ((state_oh_q[B_INF_TRANSFORMER_START] ||
                 state_oh_q[B_INF_TRANSFORMER_RUN] ||
                 state_oh_q[B_INF_WAIT_TOP1]) &&
                transformer_top1_valid) begin
                top1_seen_q <= 1'b1;
                top1_index_q <= transformer_top1_index;
                top1_logit_q <= transformer_top1_logit_q6;
            end

            if (state_oh_q[B_INF_IDLE] && start_fire) begin
                top1_seen_q <= 1'b0;
                top1_index_q <= '0;
                top1_logit_q <= '0;
                handoff_started_q <= 1'b0;
                handoff_done_seen_q <= 1'b0;
                conv_done_seen_q <= 1'b0;
                command_kind_q <= start_kind;
                command_context_q <= start_context;
                command_tag_q <= start_tag;
                command_generation_q <= start_generation;
                command_expect_result_q <= start_expect_result;
                total_cycles <= '0;
                conv_cycles <= '0;
                handoff_cycles <= '0;
                transformer_cycles <= '0;
                restore_cycles <= '0;
                handoff_overlap_cycles <= '0;
                handoff_early_starts <= '0;
                if (!start_kind_legal ||
                    ((start_kind == K_RESTORE) && start_expect_result))
                    fault_q <= 1'b1;
            end

            if (!(|state_oh_q))
                fault_q <= 1'b1;

            // A child error is terminal for the current inference.  clear is
            // the only recovery operation, so a partially computed frame can
            // never be consumed as a valid result.
            if (!state_oh_q[B_INF_IDLE] && !state_oh_q[B_INF_RESULT] &&
                !state_oh_q[B_INF_DONE] &&
                component_fault) begin
                fault_q <= 1'b1;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic done_stalled_q;
    logic [15:0] done_held_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            done_stalled_q <= 1'b0;
            done_held_q <= '0;
        end else begin
            if (!$onehot(state_oh_q))
                $fatal(1, "V5_DUAL_CORE_STATE_NOT_ONEHOT");
            if ((conv_start_valid + handoff_start_valid +
                 transformer_start_valid + restore_start_valid) > 1)
                $fatal(1, "V5_DUAL_CORE_OVERLAPPING_COMMANDS");
            if (result_valid && !top1_seen_q)
                $fatal(1, "V5_DUAL_CORE_RESULT_WITHOUT_TOP1");
            if (((state_q == S_RESULT) || (state_q == S_DONE)) &&
                (total_cycles != conv_cycles + handoff_cycles +
                                 transformer_cycles + restore_cycles))
                $fatal(1, "V5_DUAL_CORE_CYCLE_ACCOUNTING_MISMATCH");
            if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                (command_kind_q == K_FRONT) &&
                transformer_start_valid && !conv_done_seen_q)
                $fatal(1, "V5_DUAL_CORE_TRANSFORMER_BEFORE_CONV_RELEASE");
            if ((command_kind_q == K_RESTORE) &&
                (conv_start_valid || handoff_start_valid ||
                 transformer_start_valid))
                $fatal(1, "V5_DUAL_CORE_RESTORE_TOUCHED_COMPUTE");
            if (done_stalled_q &&
                ({done_kind, done_context, done_tag, done_generation} !==
                 done_held_q))
                $fatal(1, "V5_DUAL_CORE_DONE_METADATA_UNSTABLE");
            if (done && result_valid)
                $fatal(1, "V5_DUAL_CORE_DONE_RESULT_OVERLAP");
            if ((ENABLE_LIFETIME_RESIDENT_COSCHED == 0) &&
                ((handoff_overlap_cycles != 0) ||
                 (handoff_early_starts != 0)))
                $fatal(1, "V5_DUAL_CORE_G3_DISABLED_TELEMETRY");
            done_stalled_q <= done && !done_ready;
            if (done && !done_ready)
                done_held_q <= {
                    done_kind, done_context, done_tag, done_generation
                };
        end
    end
    // synthesis translate_on
`endif
endmodule
