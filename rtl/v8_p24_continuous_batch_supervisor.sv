// Spikformer V8 continuous multi-image scheduler.
//
// Two physical activation contexts are reused in ping-pong order while a
// single shared P24 fabric remains mutually exclusive.  Each image executes:
//
//   LOAD -> FRONT(P0..P3) -> Q(P4) -> K(P5) -> V(P6) -> SUFFIX(P7..P83)
//
// Before SUFFIX(i), LOAD(i+1) fills the opposite context.  SUFFIX(i) marks
// command_prestart_next so the production pipeline may run the independent
// Stem of image i+1 while Transformer i owns its private datapath.  Once that
// Stem releases its input context, a sticky background request may launch
// LOAD(i+2) without disturbing the SUFFIX/FRONT foreground FSM.  FRONT(i+1)
// then adopts the prestarted Conv child.  A two-entry result FIFO decouples
// ordered result retirement from dispatch of the next image.
`timescale 1ns/1ps

module v8_p24_continuous_batch_supervisor #(
    parameter integer GENERATION_W = 8,
    parameter integer IMAGE_INDEX_W = 8,
    parameter integer MAX_IMAGES = 16,
    parameter integer TOP5_CLASS_W = 10,
    parameter integer TOP5_SCORE_W = 32,
    // Launch LOAD(i+1) immediately after FRONT(i), then overlap the transfer
    // with Q/K/V.  SUFFIX(i) is fenced only when that background transfer has
    // not completed.  Disable only for cycle-exact legacy/P82 comparisons.
    parameter integer ENABLE_EARLY_LOAD_OVERLAP = 1,
    // Once LOAD(i+1) has retired, launch its private Conv/Stem prefix at the
    // earliest following Q/K/V command boundary instead of waiting for
    // SUFFIX(i).  The decision is captured only when the preceding command
    // retires, so a stalled command payload cannot change underneath VALID.
    // P82 compatibility always retains the historical SUFFIX-only schedule.
    parameter integer ENABLE_EARLY_CONV_PRESTART = 0,
    // M2a uses this gate to preserve the fixed P82 result-to-FRONT barrier.
    // The production real-Q6 gate, not this parameter alone, proves cycle-exact
    // equivalence.  General campaigns leave it disabled so the result FIFO may
    // decouple retirement from the next FRONT dispatch.
    parameter integer P82_N2_COMPAT = 0,
    parameter integer ENABLE_INTER_IMAGE_PIPELINE = 1
) (
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    output logic clear_ready,

    input  logic campaign_start_valid,
    output logic campaign_start_ready,
    input  logic [GENERATION_W-1:0] campaign_start_generation,
    input  logic [IMAGE_INDEX_W-1:0] campaign_start_image_count,

    output logic campaign_busy,
    output logic campaign_compute_done,
    output logic campaign_done,
    output logic [GENERATION_W-1:0] active_generation,
    output logic [IMAGE_INDEX_W-1:0] active_image_count,
    output logic [IMAGE_INDEX_W-1:0] active_image_index,
    output logic active_context,

    // A prestarted Stem releases its resident input context before the parent
    // SUFFIX command completes.  The event is generation/identity qualified;
    // no ready is required because a legal event is converted into a sticky
    // background LOAD request until the load endpoint accepts it.
    input  logic prestarted_stem_release_valid,
    input  logic [GENERATION_W-1:0] prestarted_stem_release_generation,
    input  logic [IMAGE_INDEX_W-1:0] prestarted_stem_release_image_index,
    input  logic prestarted_stem_release_context,

    output logic load_valid,
    input  logic load_ready,
    output logic [GENERATION_W-1:0] load_generation,
    output logic [3:0] load_tag,
    output logic [IMAGE_INDEX_W-1:0] load_image_index,
    output logic load_context,

    input  logic load_done_valid,
    output logic load_done_ready,
    input  logic [GENERATION_W-1:0] load_done_generation,
    input  logic [3:0] load_done_tag,
    input  logic [IMAGE_INDEX_W-1:0] load_done_image_index,
    input  logic load_done_context,
    input  logic load_done_fault,

    output logic command_valid,
    input  logic command_ready,
    output logic [GENERATION_W-1:0] command_generation,
    output logic [3:0] command_tag,
    output logic [2:0] command_kind,
    output logic [IMAGE_INDEX_W-1:0] command_image_index,
    output logic command_context,
    output logic [1:0] command_context_mask,
    output logic [6:0] command_first_program,
    output logic [6:0] command_last_program,
    output logic [7:0] command_logical_count,
    output logic [1:0] command_p3_source,
    output logic command_expect_result,
    output logic command_pair,
    output logic command_prestart_next,
    // High while a FRONT command of image >= 1 is executing and the next image is already on chip.
    // The pipeline starts the next Conv child after the hand-over and reports it here.
    output logic front_prestart_permit,
    input  logic front_prestart_fire,
    output logic command_next_context,
    output logic command_adopt_prestarted,

    input  logic command_done_valid,
    output logic command_done_ready,
    input  logic [GENERATION_W-1:0] command_done_generation,
    input  logic [3:0] command_done_tag,
    input  logic [IMAGE_INDEX_W-1:0] command_done_image_index,
    input  logic command_done_context,
    input  logic [7:0] command_done_logical_count,
    input  logic command_done_result_valid,
    input  logic command_done_result_context,
    input  logic [5*TOP5_CLASS_W-1:0] command_done_top5_classes,
    input  logic [5*TOP5_SCORE_W-1:0] command_done_top5_scores,
    input  logic command_done_fault,

    output logic result_valid,
    input  logic result_ready,
    output logic [GENERATION_W-1:0] result_generation,
    output logic [3:0] result_tag,
    output logic [IMAGE_INDEX_W-1:0] result_image_index,
    output logic result_context,
    output logic [5*TOP5_CLASS_W-1:0] result_top5_classes,
    output logic [5*TOP5_SCORE_W-1:0] result_top5_scores,

    output logic protocol_fault,
    output logic [7:0] fault_code,
    output logic [2:0] state,
    output logic [2:0] active_phase,
    (* extract_enable = "no" *) output logic [15:0] logical_retires,
    (* extract_enable = "no" *) output logic [IMAGE_INDEX_W-1:0] physical_load_launches,
    (* extract_enable = "no" *) output logic [IMAGE_INDEX_W-1:0] physical_load_completions,
    output logic [7:0] physical_command_launches,
    (* extract_enable = "no" *) output logic [7:0] physical_command_completions,
    output logic [7:0] p4_launches,
    (* extract_enable = "no" *) output logic [7:0] p4_completions,
    (* extract_enable = "no" *) output logic [IMAGE_INDEX_W-1:0] results_emitted,
    output logic [1:0] result_fifo_level,
    output logic [31:0] rejected_campaign_starts,
    output logic [31:0] rejected_load_completions,
    output logic [31:0] rejected_command_completions,
    output logic [31:0] early_prestart_commands,
    output logic [31:0] suffix_prestart_commands,
    output logic [63:0] scheduler_cycles
);
    localparam logic [2:0] K_FRONT  = 3'd0;
    localparam logic [2:0] K_P4     = 3'd1;
    localparam logic [2:0] K_SUFFIX = 3'd2;

    localparam logic [2:0] S_IDLE       = 3'd0;
    localparam logic [2:0] S_LOAD_ISSUE = 3'd1;
    localparam logic [2:0] S_LOAD_WAIT  = 3'd2;
    localparam logic [2:0] S_CMD_ISSUE  = 3'd3;
    localparam logic [2:0] S_CMD_WAIT   = 3'd4;
    localparam logic [2:0] S_DRAIN      = 3'd5;
    localparam logic [2:0] S_LOAD_FENCE = 3'd6;
    localparam logic [2:0] S_FAULT      = 3'd7;

    localparam logic [2:0] PH_LOAD_CURRENT = 3'd0;
    localparam logic [2:0] PH_FRONT        = 3'd1;
    localparam logic [2:0] PH_Q            = 3'd2;
    localparam logic [2:0] PH_K            = 3'd3;
    localparam logic [2:0] PH_V            = 3'd4;
    localparam logic [2:0] PH_LOAD_NEXT    = 3'd5;
    localparam logic [2:0] PH_SUFFIX       = 3'd6;

    localparam logic [7:0] FAULT_NONE               = 8'h00;
    localparam logic [7:0] FAULT_GENERATION         = 8'h01;
    localparam logic [7:0] FAULT_IMAGE_COUNT        = 8'h02;
    localparam logic [7:0] FAULT_START_WHILE_BUSY   = 8'h03;
    localparam logic [7:0] FAULT_LOAD_COMPLETION    = 8'h04;
    localparam logic [7:0] FAULT_COMMAND_COMPLETION = 8'h05;
    localparam logic [7:0] FAULT_ENGINE             = 8'h06;
    localparam logic [7:0] FAULT_RETIRE_COUNT       = 8'h07;
    localparam logic [7:0] FAULT_RESULT             = 8'h08;
    localparam logic [7:0] FAULT_ACCOUNTING         = 8'h09;
    localparam logic [7:0] FAULT_COMPLETION_COLLIDE = 8'h0a;

    localparam int B_CBS_IDLE       = 0;
    localparam int B_CBS_LOAD_ISSUE = 1;
    localparam int B_CBS_LOAD_WAIT  = 2;
    localparam int B_CBS_CMD_ISSUE  = 3;
    localparam int B_CBS_CMD_WAIT   = 4;
    localparam int B_CBS_DRAIN      = 5;
    localparam int B_CBS_LOAD_FENCE = 6;
    localparam int B_CBS_FAULT      = 7;
    localparam logic [7:0] OH_CBS_IDLE = 8'h01;

    localparam int B_CPH_LOAD_CURRENT = 0;
    localparam int B_CPH_FRONT        = 1;
    localparam int B_CPH_Q            = 2;
    localparam int B_CPH_K            = 3;
    localparam int B_CPH_V            = 4;
    localparam int B_CPH_LOAD_NEXT    = 5;
    localparam int B_CPH_SUFFIX       = 6;
    localparam logic [6:0] OH_CPH_LOAD_CURRENT = 7'h01;

    (* keep = "true", extract_reset = "no", extract_enable = "no",
       shreg_extract = "no", equivalent_register_removal = "no" *)
    logic [7:0] state_oh_q;
    logic [7:0] state_oh_d;
    (* keep = "true", extract_reset = "no", extract_enable = "no",
       shreg_extract = "no", equivalent_register_removal = "no" *)
    logic [6:0] phase_oh_q;
    logic [6:0] phase_oh_d;
    logic [2:0] state_q;
    logic [2:0] phase_q;
    (* extract_enable = "no" *) logic [7:0] physical_command_launches_q;
    (* extract_enable = "no" *) logic [7:0] p4_launches_q;
    logic campaign_done_q;
    logic campaign_compute_done_q;
    logic generation_initialized_q;
    logic [GENERATION_W-1:0] generation_q;
    logic [IMAGE_INDEX_W-1:0] image_count_q;
    logic [IMAGE_INDEX_W-1:0] image_index_q;
    (* shreg_extract = "no", equivalent_register_removal = "no", max_fanout = 16 *)
    logic has_next_image_q;
    logic context_q;
    logic early_load_issue_q;
    logic early_load_outstanding_q;
    logic early_prestart_eligible_q;
    logic prestart_issued_q;

    logic result_wr_ptr_q;
    logic result_rd_ptr_q;
    logic [1:0] result_count_q;
    logic [GENERATION_W-1:0] result_generation_q [0:1];
    logic [3:0] result_tag_q [0:1];
    logic [IMAGE_INDEX_W-1:0] result_image_index_q [0:1];
    logic result_context_q [0:1];
    logic [5*TOP5_CLASS_W-1:0] result_classes_q [0:1];
    logic [5*TOP5_SCORE_W-1:0] result_scores_q [0:1];

    // One-entry, no-bypass completion relay.  Every owner payload bit is
    // captured here before identity checking, fault handling, accounting, FSM
    // advance, or result-FIFO write.  Besides cutting the shared-owner Top5
    // cone, the registered token guarantees that local completion cannot
    // precede the owner's VALID/READY release edge.
    logic command_done_stage_valid_q;
    logic [GENERATION_W-1:0] command_done_stage_generation_q;
    logic command_done_stage_gen_match_q;
    logic [3:0] command_done_stage_tag_q;
    logic [IMAGE_INDEX_W-1:0] command_done_stage_image_index_q;
    logic command_done_stage_context_q;
    logic [7:0] command_done_stage_logical_count_q;
    logic command_done_stage_result_valid_q;
    logic command_done_stage_result_context_q;
    logic [5*TOP5_CLASS_W-1:0] command_done_stage_top5_classes_q;
    logic [5*TOP5_SCORE_W-1:0] command_done_stage_top5_scores_q;
    logic command_done_stage_fault_q;

    logic [15:0] expected_logical_q;
    logic [7:0] expected_commands_q;
    logic [7:0] expected_p4_q;

    logic start_generation_legal_c;
    logic start_count_legal_c;
    logic start_fire_c;
    logic load_fire_c;
    logic load_done_fire_c;
    logic load_done_match_c;
    logic command_fire_c;
    logic command_done_capture_c;
    logic command_done_fire_c;
    logic command_done_match_c;
    logic command_result_match_c;
    logic command_done_token_fault_c;
    logic command_done_local_capacity_c;
    logic command_done_replace_c;
    logic result_fire_c;
    logic result_push_c;
    logic result_space_c;
    logic has_next_image_c;
    logic load_phase_legal_c;
    logic command_phase_legal_c;
    logic [IMAGE_INDEX_W-1:0] selected_load_index_c;
    logic selected_load_context_c;
    logic [IMAGE_INDEX_W-1:0] expected_load_done_index_c;
    logic expected_load_done_context_c;
    logic [3:0] expected_load_done_tag_c;
    logic load_completion_expected_c;
    logic background_load_fire_c;
    logic next_image_load_launched_after_fire_c;
    logic next_image_load_completed_c;
    logic early_prestart_enabled_c;
    logic release_valid_1_c;
    logic release_window_c;
    logic release_order_match_c;
    logic release_requests_load_c;
    logic expected_accounting_c;
    logic compat_prior_result_retired_c;

    always_comb begin
        state_q = S_FAULT;
        (* parallel_case *) case (1'b1)
            state_oh_q[B_CBS_IDLE]:       state_q = S_IDLE;
            state_oh_q[B_CBS_LOAD_ISSUE]: state_q = S_LOAD_ISSUE;
            state_oh_q[B_CBS_LOAD_WAIT]:  state_q = S_LOAD_WAIT;
            state_oh_q[B_CBS_CMD_ISSUE]:  state_q = S_CMD_ISSUE;
            state_oh_q[B_CBS_CMD_WAIT]:   state_q = S_CMD_WAIT;
            state_oh_q[B_CBS_DRAIN]:      state_q = S_DRAIN;
            state_oh_q[B_CBS_LOAD_FENCE]: state_q = S_LOAD_FENCE;
            state_oh_q[B_CBS_FAULT]:      state_q = S_FAULT;
            default:                      state_q = S_FAULT;
        endcase
    end

    always_comb begin
        phase_q = 3'd7;
        (* parallel_case *) case (1'b1)
            phase_oh_q[B_CPH_LOAD_CURRENT]: phase_q = PH_LOAD_CURRENT;
            phase_oh_q[B_CPH_FRONT]:        phase_q = PH_FRONT;
            phase_oh_q[B_CPH_Q]:            phase_q = PH_Q;
            phase_oh_q[B_CPH_K]:            phase_q = PH_K;
            phase_oh_q[B_CPH_V]:            phase_q = PH_V;
            phase_oh_q[B_CPH_LOAD_NEXT]:    phase_q = PH_LOAD_NEXT;
            phase_oh_q[B_CPH_SUFFIX]:       phase_q = PH_SUFFIX;
            default:                        phase_q = 3'd7;
        endcase
    end

    assign physical_command_launches = physical_command_launches_q;
    assign p4_launches = p4_launches_q;

    wire local_active_ok = rst_n && !clear;
    wire [IMAGE_INDEX_W-1:0] next_image_index_p1_c = image_index_q + IMAGE_INDEX_W'(1);
    wire final_result_retiring_c = ((results_emitted + IMAGE_INDEX_W'(1)) == image_count_q);
    assign clear_ready = rst_n;
    assign state = state_q;
    assign active_phase = phase_q;
    assign campaign_busy = !state_oh_q[B_CBS_IDLE];
    assign campaign_compute_done = campaign_compute_done_q;
    assign campaign_done = local_active_ok && campaign_done_q;
    assign active_generation = generation_q;
    assign active_image_count = image_count_q;
    assign active_image_index = image_index_q;
    assign active_context = context_q;
    assign result_fifo_level = result_count_q;

    assign start_generation_legal_c =
        (campaign_start_generation != {GENERATION_W{1'b0}}) &&
        (!generation_initialized_q ||
         (campaign_start_generation ==
            ((&generation_q) ? {{(GENERATION_W-1){1'b0}}, 1'b1} :
                                 generation_q + 1'b1)));
    assign start_count_legal_c =
        (campaign_start_image_count != {IMAGE_INDEX_W{1'b0}}) &&
        (campaign_start_image_count <= MAX_IMAGES);
    assign campaign_start_ready = local_active_ok &&
        state_oh_q[B_CBS_IDLE] && !protocol_fault &&
        start_generation_legal_c && start_count_legal_c &&
        !load_done_valid && !command_done_valid &&
        !command_done_stage_valid_q;
    assign start_fire_c = campaign_start_valid && campaign_start_ready;

    assign has_next_image_c = has_next_image_q;
    assign load_phase_legal_c =
        phase_oh_q[B_CPH_LOAD_CURRENT] || phase_oh_q[B_CPH_LOAD_NEXT];

    // LOAD identities are an ordered physical stream, independent of the
    // foreground phase.  This makes a stalled lookahead descriptor stable
    // while SUFFIX retires and FRONT adopts the prestarted child.
    assign selected_load_index_c = IMAGE_INDEX_W'(physical_load_launches);
    assign selected_load_context_c = physical_load_launches[0];
    assign expected_load_done_index_c =
        IMAGE_INDEX_W'(physical_load_completions);
    assign expected_load_done_context_c = physical_load_completions[0];
    assign expected_load_done_tag_c = expected_load_done_context_c ?
        4'd5 : 4'd0;
    assign load_completion_expected_c =
        physical_load_completions < physical_load_launches;

    // A load numbered i+1 is present once the launch count is greater than
    // its zero-based image index.  Include a load accepted on this edge so a
    // simultaneous FRONT completion cannot enqueue the same descriptor twice.
    assign next_image_load_launched_after_fire_c =
        (physical_load_launches > next_image_index_p1_c) ||
        (load_fire_c && (physical_load_launches == next_image_index_p1_c));
    assign next_image_load_completed_c =
        physical_load_completions > next_image_index_p1_c;
    // P82_N2_COMPAT is also enabled in the general production wrapper.  Its
    // cycle lock applies only to the frozen two-image campaign, not to N>=3
    // continuous campaigns that explicitly enable this experiment.
    assign early_prestart_enabled_c =
        (ENABLE_INTER_IMAGE_PIPELINE != 0) &&
        (ENABLE_EARLY_CONV_PRESTART != 0) &&
        !((P82_N2_COMPAT != 0) &&
          (image_count_q == IMAGE_INDEX_W'(2)));

    // Treat an unconnected integration port as inactive in four-state RTL
    // simulation.  Synthesis sees the same ordinary one-bit qualification.
    assign release_valid_1_c =
        (prestarted_stem_release_valid === 1'b1);
    assign release_window_c =
        ((phase_oh_q[B_CPH_SUFFIX] && has_next_image_c &&
          (state_oh_q[B_CBS_CMD_ISSUE] || state_oh_q[B_CBS_CMD_WAIT])) ||
         (phase_oh_q[B_CPH_FRONT] && (image_index_q != 0) &&
          (state_oh_q[B_CBS_CMD_ISSUE] || state_oh_q[B_CBS_CMD_WAIT])));
    assign release_order_match_c =
        (physical_load_launches != 0) &&
        (prestarted_stem_release_generation == generation_q) &&
        (prestarted_stem_release_image_index ==
         (physical_load_launches - IMAGE_INDEX_W'(1))) &&
        (prestarted_stem_release_context == ~physical_load_launches[0]);
    assign release_requests_load_c =
        (ENABLE_INTER_IMAGE_PIPELINE != 0) &&
        (ENABLE_EARLY_LOAD_OVERLAP != 0) && release_valid_1_c &&
        release_window_c && release_order_match_c &&
        (physical_load_launches < image_count_q) &&
        (physical_load_launches == physical_load_completions) &&
        !early_load_issue_q && !early_load_outstanding_q;

    assign load_valid = local_active_ok && !protocol_fault &&
        ((state_oh_q[B_CBS_LOAD_ISSUE] && load_phase_legal_c) ||
         early_load_issue_q);
    assign load_generation = generation_q;
    assign load_tag = selected_load_context_c ? 4'd5 : 4'd0;
    assign load_image_index = selected_load_index_c;
    assign load_context = selected_load_context_c;
    assign load_fire_c = load_valid && load_ready;
    assign background_load_fire_c = load_fire_c && early_load_issue_q;
    // Completion channels are intentionally serialized at this narrow
    // scheduler boundary.  Command completion wins first; an accepting
    // command launch also wins over a simultaneously presented LOAD
    // completion.  A stalled command keeps VALID/payload stable while the LOAD
    // completion retires without changing its foreground state.
    assign load_done_ready = local_active_ok &&
        !state_oh_q[B_CBS_FAULT] && !start_fire_c && !command_done_valid &&
        !command_done_stage_valid_q && !command_fire_c;
    assign load_done_fire_c = load_done_valid && load_done_ready;
    assign load_done_match_c =
        load_completion_expected_c &&
        (load_done_generation == generation_q) &&
        (load_done_tag == expected_load_done_tag_c) &&
        (load_done_image_index == expected_load_done_index_c) &&
        (load_done_context == expected_load_done_context_c);

    always_comb begin
        command_kind = K_FRONT;
        command_tag = context_q ? 4'd7 : 4'd1;
        command_first_program = 7'd0;
        command_last_program = 7'd3;
        command_logical_count = 8'd4;
        command_p3_source = 2'b00;
        command_expect_result = 1'b0;
        command_pair = 1'b0;
        command_prestart_next = 1'b0;
        command_next_context = ~context_q;
        command_adopt_prestarted = (ENABLE_INTER_IMAGE_PIPELINE != 0) && (image_index_q != 0);
        (* parallel_case *) case (1'b1)
            phase_oh_q[B_CPH_FRONT]: begin end
            phase_oh_q[B_CPH_Q]: begin
                command_kind = K_P4;
                command_tag = context_q ? 4'd8 : 4'd2;
                command_first_program = 7'd4;
                command_last_program = 7'd4;
                command_logical_count = 8'd1;
                command_p3_source = context_q ? 2'b10 : 2'b01;
                command_adopt_prestarted = 1'b0;
                command_prestart_next = has_next_image_c &&
                    early_prestart_eligible_q && !prestart_issued_q;
            end
            phase_oh_q[B_CPH_K]: begin
                command_kind = K_P4;
                command_tag = context_q ? 4'd9 : 4'd3;
                command_first_program = 7'd5;
                command_last_program = 7'd5;
                command_logical_count = 8'd1;
                command_p3_source = context_q ? 2'b10 : 2'b01;
                command_adopt_prestarted = 1'b0;
                command_prestart_next = has_next_image_c &&
                    early_prestart_eligible_q && !prestart_issued_q;
            end
            phase_oh_q[B_CPH_V]: begin
                command_kind = K_P4;
                command_tag = context_q ? 4'd10 : 4'd4;
                command_first_program = 7'd6;
                command_last_program = 7'd6;
                command_logical_count = 8'd1;
                command_p3_source = context_q ? 2'b10 : 2'b01;
                command_adopt_prestarted = 1'b0;
                command_prestart_next = has_next_image_c &&
                    early_prestart_eligible_q && !prestart_issued_q;
            end
            phase_oh_q[B_CPH_SUFFIX]: begin
                command_kind = K_SUFFIX;
                command_tag = context_q ? 4'd11 : 4'd6;
                command_first_program = 7'd7;
                command_last_program = 7'd83;
                command_logical_count = 8'd77;
                command_expect_result = 1'b1;
                command_prestart_next = (ENABLE_INTER_IMAGE_PIPELINE != 0) && has_next_image_c &&
                    !prestart_issued_q;
                command_adopt_prestarted = 1'b0;
            end
            default: begin
                command_first_program = 7'd0;
                command_last_program = 7'd0;
                command_logical_count = 8'd0;
                command_adopt_prestarted = 1'b0;
            end
        endcase
    end

    always_ff @(posedge clk)
        front_prestart_permit <= rst_n && !clear && !protocol_fault && early_prestart_enabled_c &&
            phase_oh_q[B_CPH_FRONT] && state_oh_q[B_CBS_CMD_WAIT] && (image_index_q != 0) &&
            has_next_image_c && next_image_load_completed_c && !prestart_issued_q && !front_prestart_fire;

    assign command_phase_legal_c =
        phase_oh_q[B_CPH_FRONT] || phase_oh_q[B_CPH_Q] ||
        phase_oh_q[B_CPH_K] || phase_oh_q[B_CPH_V] ||
        phase_oh_q[B_CPH_SUFFIX];

    assign compat_prior_result_retired_c =
        (P82_N2_COMPAT == 0) ||
        (image_count_q != IMAGE_INDEX_W'(2)) ||
        !phase_oh_q[B_CPH_FRONT] || (image_index_q == 0) ||
        (results_emitted >= image_index_q);

    assign command_valid = rst_n && !clear && !protocol_fault &&
        state_oh_q[B_CBS_CMD_ISSUE] && command_phase_legal_c &&
        compat_prior_result_retired_c;
    assign command_generation = generation_q;
    assign command_image_index = image_index_q;
    assign command_context = context_q;
    assign command_context_mask = context_q ? 2'b10 : 2'b01;
    assign command_fire_c = command_valid && command_ready;

    assign result_valid = rst_n && !clear && !protocol_fault &&
        (result_count_q != 0);
    assign result_generation = result_generation_q[result_rd_ptr_q];
    assign result_tag = result_tag_q[result_rd_ptr_q];
    assign result_image_index = result_image_index_q[result_rd_ptr_q];
    assign result_context = result_context_q[result_rd_ptr_q];
    assign result_top5_classes = result_classes_q[result_rd_ptr_q];
    assign result_top5_scores = result_scores_q[result_rd_ptr_q];
    assign result_fire_c = result_valid && result_ready;
    assign result_space_c = (result_count_q != 2) || result_fire_c;

    // The upstream owner sees only the one-entry relay's elastic capacity.
    // There is deliberately no combinational payload bypass: an accepted
    // token is first consumed on a later cycle.  A known-bad resident token
    // may fault locally but cannot enable same-cycle refill across that fault
    // boundary.
    assign command_done_token_fault_c = command_done_stage_valid_q &&
        (!command_done_match_c || command_done_stage_fault_q ||
         !command_result_match_c);
    assign command_done_local_capacity_c =
        command_done_token_fault_c || !phase_oh_q[B_CPH_SUFFIX] ||
        result_space_c;
    assign command_done_fire_c = rst_n && !clear &&
        !state_oh_q[B_CBS_FAULT] && !start_fire_c &&
        command_done_stage_valid_q && command_done_local_capacity_c;
    assign command_done_replace_c = command_done_fire_c &&
        !command_done_token_fault_c;
    assign command_done_ready = rst_n && !clear && !protocol_fault &&
        (!command_done_stage_valid_q || command_done_replace_c);
    assign command_done_capture_c = command_done_valid &&
        command_done_ready;
    assign command_done_match_c =
        state_oh_q[B_CBS_CMD_WAIT] &&
        command_done_stage_gen_match_q &&
        (command_done_stage_tag_q == command_tag) &&
        (command_done_stage_image_index_q == image_index_q) &&
        (command_done_stage_context_q == context_q) &&
        (command_done_stage_logical_count_q == command_logical_count);
    assign command_result_match_c =
        (command_done_stage_result_valid_q == command_expect_result) &&
        (!command_expect_result ||
         (command_done_stage_result_context_q == context_q));
    assign result_push_c = command_done_fire_c && command_done_match_c &&
        command_result_match_c && !command_done_stage_fault_q &&
        phase_oh_q[B_CPH_SUFFIX];

    // The write pointer always addresses an unowned slot unless full.
    // On a full FIFO that slot is reusable only at pop. The validated
    // result_push_c remains the sole publisher of a captured payload.
    wire score_capture = command_done_stage_valid_q && phase_oh_q[B_CPH_SUFFIX] &&
        (result_count_q!=2 || (result_ready && !protocol_fault));
    always_ff @(posedge clk) if (score_capture) begin
        result_classes_q[result_wr_ptr_q] <= command_done_stage_top5_classes_q;
        result_scores_q[result_wr_ptr_q] <= command_done_stage_top5_scores_q;
    end
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n && !clear && !protocol_fault) begin
        if (result_push_c && !score_capture) $fatal(1, "SCORE_CAPTURE_MISSING");
        if (score_capture && result_count_q!=0 && result_wr_ptr_q==result_rd_ptr_q &&
            !result_fire_c) $fatal(1, "SCORE_CAPTURE_OVERWRITE");
    end
`endif

    assign expected_accounting_c =
        (logical_retires == expected_logical_q) &&
        (physical_load_launches == image_count_q) &&
        (physical_load_completions == image_count_q) &&
        (physical_command_launches == expected_commands_q) &&
        (physical_command_completions == expected_commands_q) &&
        (p4_launches == expected_p4_q) &&
        (p4_completions == expected_p4_q);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            command_done_stage_gen_match_q <= 1'b1;
        end else if (clear || protocol_fault) begin
            command_done_stage_gen_match_q <= (generation_q == '0);
        end else if (command_done_capture_c) begin
            command_done_stage_gen_match_q <=
                (command_done_generation == generation_q);
        end else if (start_fire_c) begin
            command_done_stage_gen_match_q <=
                (command_done_stage_generation_q == campaign_start_generation);
        end
        if (!rst_n || clear || protocol_fault) begin
            command_done_stage_valid_q <= 1'b0;
            command_done_stage_generation_q <= '0;
            command_done_stage_tag_q <= '0;
            command_done_stage_image_index_q <= '0;
            command_done_stage_context_q <= 1'b0;
            command_done_stage_logical_count_q <= '0;
            command_done_stage_result_valid_q <= 1'b0;
            command_done_stage_result_context_q <= 1'b0;
            command_done_stage_top5_classes_q <= '0;
            command_done_stage_top5_scores_q <= '0;
            command_done_stage_fault_q <= 1'b0;
        end else begin
            unique case ({command_done_capture_c, command_done_fire_c})
                2'b10: command_done_stage_valid_q <= 1'b1;
                2'b01: command_done_stage_valid_q <= 1'b0;
                2'b11: command_done_stage_valid_q <= 1'b1;
                default: begin end
            endcase
            if (command_done_capture_c) begin
                command_done_stage_generation_q <= command_done_generation;
                command_done_stage_tag_q <= command_done_tag;
                command_done_stage_image_index_q <=
                    command_done_image_index;
                command_done_stage_context_q <= command_done_context;
                command_done_stage_logical_count_q <=
                    command_done_logical_count;
                command_done_stage_result_valid_q <=
                    command_done_result_valid;
                command_done_stage_result_context_q <=
                    command_done_result_context;
                command_done_stage_top5_classes_q <=
                    command_done_top5_classes;
                command_done_stage_top5_scores_q <=
                    command_done_top5_scores;
                command_done_stage_fault_q <= command_done_fault;
            end
        end
    end

    wire cmd_launch_inc_c = !clear &&
        !(load_done_fire_c && command_done_fire_c) &&
        !(state_oh_q[B_CBS_IDLE] && campaign_start_valid &&
          (!start_generation_legal_c || !start_count_legal_c)) &&
        !load_done_fire_c && !command_done_fire_c &&
        state_oh_q[B_CBS_CMD_ISSUE] && command_phase_legal_c &&
        command_fire_c;
    wire cmd_launch_clr_c = clear ||
        (!(load_done_fire_c && command_done_fire_c) &&
         !(state_oh_q[B_CBS_IDLE] && campaign_start_valid &&
           (!start_generation_legal_c || !start_count_legal_c)) &&
         !load_done_fire_c && !command_done_fire_c &&
         state_oh_q[B_CBS_IDLE] && start_fire_c);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            physical_command_launches_q <= 8'd0;
            p4_launches_q <= 8'd0;
        end else begin
            physical_command_launches_q <= cmd_launch_clr_c ? 8'd0 :
                (cmd_launch_inc_c ?
                    (physical_command_launches_q + 8'd1) :
                    physical_command_launches_q);
            p4_launches_q <= cmd_launch_clr_c ? 8'd0 :
                ((cmd_launch_inc_c && (command_kind == K_P4)) ?
                    (p4_launches_q + 8'd1) :
                    p4_launches_q);
        end
    end

    always_comb begin
        state_oh_d = state_oh_q;
        phase_oh_d = phase_oh_q;
        if (clear) begin
            state_oh_d = OH_CBS_IDLE;
            phase_oh_d = OH_CPH_LOAD_CURRENT;
        end else if (state_oh_q[B_CBS_IDLE] && campaign_start_valid &&
                     !start_generation_legal_c) begin
            state_oh_d = 8'b1 << B_CBS_FAULT;
        end else if (state_oh_q[B_CBS_IDLE] && campaign_start_valid &&
                     !start_count_legal_c) begin
            state_oh_d = 8'b1 << B_CBS_FAULT;
        end else if (command_done_fire_c) begin
            if (!command_done_match_c || command_done_stage_fault_q ||
                !command_result_match_c) begin
                state_oh_d = 8'b1 << B_CBS_FAULT;
            end else begin
                (* parallel_case *) case (1'b1)
                    phase_oh_q[B_CPH_FRONT]: begin
                        state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                        phase_oh_d = 7'b1 << B_CPH_Q;
                    end
                    phase_oh_q[B_CPH_Q]: begin
                        state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                        phase_oh_d = 7'b1 << B_CPH_K;
                    end
                    phase_oh_q[B_CPH_K]: begin
                        state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                        phase_oh_d = 7'b1 << B_CPH_V;
                    end
                    phase_oh_q[B_CPH_V]: begin
                        if ((ENABLE_INTER_IMAGE_PIPELINE != 0) && has_next_image_c) begin
                            if (ENABLE_EARLY_LOAD_OVERLAP != 0) begin
                                if (next_image_load_completed_c) begin
                                    state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                                    phase_oh_d = 7'b1 << B_CPH_SUFFIX;
                                end else begin
                                    state_oh_d = 8'b1 << B_CBS_LOAD_FENCE;
                                    phase_oh_d = 7'b1 << B_CPH_SUFFIX;
                                end
                            end else begin
                                state_oh_d = 8'b1 << B_CBS_LOAD_ISSUE;
                                phase_oh_d = 7'b1 << B_CPH_LOAD_NEXT;
                            end
                        end else begin
                            state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                            phase_oh_d = 7'b1 << B_CPH_SUFFIX;
                        end
                    end
                    phase_oh_q[B_CPH_SUFFIX]: begin
                        if (has_next_image_c) begin
                            if (ENABLE_INTER_IMAGE_PIPELINE != 0) begin
                                state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                                phase_oh_d = 7'b1 << B_CPH_FRONT;
                            end else begin
                                state_oh_d = 8'b1 << B_CBS_LOAD_ISSUE;
                                phase_oh_d = 7'b1 << B_CPH_LOAD_CURRENT;
                            end
                        end else begin
                            state_oh_d = 8'b1 << B_CBS_DRAIN;
                        end
                    end
                    default: begin
                        state_oh_d = 8'b1 << B_CBS_FAULT;
                    end
                endcase
            end
        end else if (load_done_fire_c) begin
            if (!load_done_match_c || load_done_fault) begin
                state_oh_d = 8'b1 << B_CBS_FAULT;
            end else if (state_oh_q[B_CBS_LOAD_FENCE]) begin
                state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                phase_oh_d = 7'b1 << B_CPH_SUFFIX;
            end else if (state_oh_q[B_CBS_LOAD_WAIT]) begin
                state_oh_d = 8'b1 << B_CBS_CMD_ISSUE;
                phase_oh_d = phase_oh_q[B_CPH_LOAD_NEXT] ?
                    (7'b1 << B_CPH_SUFFIX) : (7'b1 << B_CPH_FRONT);
            end
        end else begin
            (* parallel_case *) case (1'b1)
                state_oh_q[B_CBS_IDLE]: begin
                    if (start_fire_c) begin
                        state_oh_d = 8'b1 << B_CBS_LOAD_ISSUE;
                        phase_oh_d = OH_CPH_LOAD_CURRENT;
                    end
                end
                state_oh_q[B_CBS_LOAD_ISSUE]: begin
                    if (!load_phase_legal_c)
                        state_oh_d = 8'b1 << B_CBS_FAULT;
                    else if (load_fire_c && !background_load_fire_c)
                        state_oh_d = 8'b1 << B_CBS_LOAD_WAIT;
                end
                state_oh_q[B_CBS_CMD_ISSUE]: begin
                    if (!command_phase_legal_c)
                        state_oh_d = 8'b1 << B_CBS_FAULT;
                    else if (command_fire_c)
                        state_oh_d = 8'b1 << B_CBS_CMD_WAIT;
                end
                state_oh_q[B_CBS_LOAD_WAIT],
                state_oh_q[B_CBS_CMD_WAIT],
                state_oh_q[B_CBS_LOAD_FENCE]: begin end
                state_oh_q[B_CBS_DRAIN]: begin
                    if (result_fire_c && final_result_retiring_c) begin
                        if (expected_accounting_c)
                            state_oh_d = OH_CBS_IDLE;
                        else
                            state_oh_d = 8'b1 << B_CBS_FAULT;
                    end
                end
                state_oh_q[B_CBS_FAULT]: begin end
                default: state_oh_d = 8'b1 << B_CBS_FAULT;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        state_oh_q <= (!rst_n) ? OH_CBS_IDLE : state_oh_d;
        phase_oh_q <= (!rst_n) ? OH_CPH_LOAD_CURRENT : phase_oh_d;
    end
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if (rst_n) begin
        if (command_done_stage_gen_match_q !==
            (command_done_stage_generation_q == generation_q))
            $fatal(1, "CBS_STAGE_GEN_MATCH_DRIFT");
    end
`endif

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            campaign_done_q <= 1'b0;
            campaign_compute_done_q <= 1'b0;
            generation_initialized_q <= 1'b0;
            generation_q <= '0;
            image_count_q <= '0;
            image_index_q <= '0;
            has_next_image_q <= 1'b0;
            context_q <= 1'b0;
            early_load_issue_q <= 1'b0;
            early_load_outstanding_q <= 1'b0;
            early_prestart_eligible_q <= 1'b0;
            prestart_issued_q <= 1'b0;
            protocol_fault <= 1'b0;
            fault_code <= FAULT_NONE;
            logical_retires <= '0;
            physical_load_launches <= '0;
            physical_load_completions <= '0;
            physical_command_completions <= '0;
            p4_completions <= '0;
            results_emitted <= '0;
            result_wr_ptr_q <= 1'b0;
            result_rd_ptr_q <= 1'b0;
            result_count_q <= 2'd0;
            expected_logical_q <= 16'd0;
            expected_commands_q <= 8'd0;
            expected_p4_q <= 8'd0;
            rejected_campaign_starts <= 32'd0;
            rejected_load_completions <= 32'd0;
            rejected_command_completions <= 32'd0;
            early_prestart_commands <= 32'd0;
            suffix_prestart_commands <= 32'd0;
            scheduler_cycles <= 64'd0;
            for (integer slot = 0; slot < 2; slot = slot + 1) begin
                result_generation_q[slot] <= '0;
                result_tag_q[slot] <= '0;
                result_image_index_q[slot] <= '0;
                result_context_q[slot] <= 1'b0;
            end
        end else if (clear) begin
            // Generation history and rejected-event counters are lifetime
            // diagnostics and intentionally survive synchronous recovery.
            campaign_done_q <= 1'b0;
            campaign_compute_done_q <= 1'b0;
            image_count_q <= '0;
            image_index_q <= '0;
            has_next_image_q <= 1'b0;
            context_q <= 1'b0;
            early_load_issue_q <= 1'b0;
            early_load_outstanding_q <= 1'b0;
            early_prestart_eligible_q <= 1'b0;
            prestart_issued_q <= 1'b0;
            protocol_fault <= 1'b0;
            fault_code <= FAULT_NONE;
            logical_retires <= '0;
            physical_load_launches <= '0;
            physical_load_completions <= '0;
            physical_command_completions <= '0;
            p4_completions <= '0;
            results_emitted <= '0;
            result_wr_ptr_q <= 1'b0;
            result_rd_ptr_q <= 1'b0;
            result_count_q <= 2'd0;
            early_prestart_commands <= 32'd0;
            suffix_prestart_commands <= 32'd0;
            scheduler_cycles <= 64'd0;
        end else begin
            campaign_done_q <= 1'b0;
            if (!state_oh_q[B_CBS_IDLE] && !state_oh_q[B_CBS_FAULT])
                scheduler_cycles <= scheduler_cycles + 64'd1;

            // Background issuance is orthogonal to the foreground FSM.  A
            // legal Stem-release event becomes sticky, may remain asserted
            // across SUFFIX/FRONT state transitions, and is retired only by
            // the physical LOAD handshake.
            if (release_requests_load_c)
                early_load_issue_q <= 1'b1;
            if (load_fire_c) begin
                physical_load_launches <= physical_load_launches + IMAGE_INDEX_W'(1);
                if (background_load_fire_c) begin
                    early_load_issue_q <= 1'b0;
                    early_load_outstanding_q <= 1'b1;
                end
            end
            if (front_prestart_fire) begin
                prestart_issued_q <= 1'b1;
                early_prestart_commands <= early_prestart_commands + 32'd1;
            end
            if (command_fire_c && command_prestart_next) begin
                prestart_issued_q <= 1'b1;
                if (phase_oh_q[B_CPH_SUFFIX])
                    suffix_prestart_commands <=
                        suffix_prestart_commands + 32'd1;
                else
                    early_prestart_commands <=
                        early_prestart_commands + 32'd1;
            end

            unique case ({result_push_c, result_fire_c})
                2'b10: result_count_q <= result_count_q + 2'd1;
                2'b01: result_count_q <= result_count_q - 2'd1;
                default: begin end
            endcase
            if (result_push_c) begin
                result_generation_q[result_wr_ptr_q] <=
                    command_done_stage_generation_q;
                result_tag_q[result_wr_ptr_q] <= command_done_stage_tag_q;
                result_image_index_q[result_wr_ptr_q] <=
                    command_done_stage_image_index_q;
                result_context_q[result_wr_ptr_q] <=
                    command_done_stage_result_context_q;
                result_wr_ptr_q <= ~result_wr_ptr_q;
            end
            if (result_fire_c) begin
                results_emitted <= results_emitted + IMAGE_INDEX_W'(1);
                result_rd_ptr_q <= ~result_rd_ptr_q;
            end

            if (state_oh_q[B_CBS_IDLE] && campaign_start_valid &&
                !start_generation_legal_c) begin
                protocol_fault <= 1'b1;
                fault_code <= FAULT_GENERATION;
                rejected_campaign_starts <=
                    rejected_campaign_starts + 32'd1;
            end else if (state_oh_q[B_CBS_IDLE] && campaign_start_valid &&
                         !start_count_legal_c) begin
                protocol_fault <= 1'b1;
                fault_code <= FAULT_IMAGE_COUNT;
                rejected_campaign_starts <=
                    rejected_campaign_starts + 32'd1;
            end else if (command_done_fire_c) begin
                if (!command_done_match_c) begin
                    protocol_fault <= 1'b1;
                    fault_code <= FAULT_COMMAND_COMPLETION;
                    rejected_command_completions <=
                        rejected_command_completions + 32'd1;
                end else if (command_done_stage_fault_q) begin
                    protocol_fault <= 1'b1;
                    fault_code <= FAULT_ENGINE;
                    rejected_command_completions <=
                        rejected_command_completions + 32'd1;
                end else if (!command_result_match_c) begin
                    protocol_fault <= 1'b1;
                    fault_code <= FAULT_RESULT;
                    rejected_command_completions <=
                        rejected_command_completions + 32'd1;
                end else begin
                    physical_command_completions <=
                        physical_command_completions + 8'd1;
                    logical_retires <= logical_retires +
                                       16'(command_done_stage_logical_count_q);
                    if (command_kind == K_P4)
                        p4_completions <= p4_completions + 8'd1;
                    (* parallel_case *) case (1'b1)
                        phase_oh_q[B_CPH_FRONT]: begin
                            if ((ENABLE_INTER_IMAGE_PIPELINE != 0) && (ENABLE_EARLY_LOAD_OVERLAP != 0) &&
                                has_next_image_c &&
                                !next_image_load_launched_after_fire_c)
                                early_load_issue_q <= 1'b1;
                            early_prestart_eligible_q <=
                                early_prestart_enabled_c &&
                                has_next_image_c &&
                                next_image_load_completed_c;
                        end
                        phase_oh_q[B_CPH_Q],
                        phase_oh_q[B_CPH_K]: begin
                            early_prestart_eligible_q <=
                                early_prestart_enabled_c &&
                                has_next_image_c &&
                                next_image_load_completed_c;
                        end
                        phase_oh_q[B_CPH_V]: begin
                            early_prestart_eligible_q <= 1'b0;
                        end
                        phase_oh_q[B_CPH_SUFFIX]: begin
                            if (has_next_image_c) begin
                                image_index_q <= image_index_q + 1'b1;
                                has_next_image_q <=
                                    ((({1'b0, image_index_q} + 2'd2) <
                                      {1'b0, image_count_q}));
                                context_q <= ~context_q;
                                prestart_issued_q <= 1'b0;
                                early_prestart_eligible_q <= 1'b0;
                            end else begin
                                campaign_compute_done_q <= 1'b1;
                            end
                        end
                        default: begin
                            protocol_fault <= 1'b1;
                            fault_code <= FAULT_ACCOUNTING;
                        end
                    endcase
                end
            end else if (load_done_fire_c) begin
                if (!load_done_match_c) begin
                    protocol_fault <= 1'b1;
                    fault_code <= FAULT_LOAD_COMPLETION;
                    rejected_load_completions <=
                        rejected_load_completions + 32'd1;
                end else if (load_done_fault) begin
                    protocol_fault <= 1'b1;
                    fault_code <= FAULT_ENGINE;
                    rejected_load_completions <=
                        rejected_load_completions + 32'd1;
                end else begin
                    physical_load_completions <=
                        physical_load_completions + IMAGE_INDEX_W'(1);
                    if (early_load_outstanding_q)
                        early_load_outstanding_q <= 1'b0;
                end
            end else begin
                (* parallel_case *) case (1'b1)
                    state_oh_q[B_CBS_IDLE]: begin
                        if (start_fire_c) begin
                            campaign_compute_done_q <= 1'b0;
                            generation_initialized_q <= 1'b1;
                            generation_q <= campaign_start_generation;
                            image_count_q <= campaign_start_image_count;
                            image_index_q <= '0;
                            has_next_image_q <=
                                (campaign_start_image_count >
                                 IMAGE_INDEX_W'(1));
                            context_q <= 1'b0;
                            early_load_issue_q <= 1'b0;
                            early_load_outstanding_q <= 1'b0;
                            early_prestart_eligible_q <= 1'b0;
                            prestart_issued_q <= 1'b0;
                            protocol_fault <= 1'b0;
                            fault_code <= FAULT_NONE;
                            logical_retires <= '0;
                            physical_load_launches <= '0;
                            physical_load_completions <= '0;
                            physical_command_completions <= '0;
                            p4_completions <= '0;
                            results_emitted <= '0;
                            early_prestart_commands <= 32'd0;
                            suffix_prestart_commands <= 32'd0;
                            result_wr_ptr_q <= 1'b0;
                            result_rd_ptr_q <= 1'b0;
                            result_count_q <= 2'd0;
                            expected_commands_q <=
                                (8'(campaign_start_image_count) << 2) +
                                 8'(campaign_start_image_count);
                            expected_p4_q <=
                                (8'(campaign_start_image_count) << 1) +
                                 8'(campaign_start_image_count);
                            expected_logical_q <=
                                (16'(campaign_start_image_count) << 6) +
                                (16'(campaign_start_image_count) << 4) +
                                (16'(campaign_start_image_count) << 2);
                            scheduler_cycles <= 64'd0;
                        end
                    end
                    state_oh_q[B_CBS_LOAD_ISSUE]: begin
                        if (!load_phase_legal_c) begin
                            protocol_fault <= 1'b1;
                            fault_code <= FAULT_ACCOUNTING;
                        end
                    end
                    state_oh_q[B_CBS_CMD_ISSUE]: begin
                        if (!command_phase_legal_c) begin
                            protocol_fault <= 1'b1;
                            fault_code <= FAULT_ACCOUNTING;
                        end
                    end
                    state_oh_q[B_CBS_LOAD_WAIT],
                    state_oh_q[B_CBS_CMD_WAIT],
                    state_oh_q[B_CBS_LOAD_FENCE]: begin end
                    state_oh_q[B_CBS_DRAIN]: begin
                        if (result_fire_c && final_result_retiring_c) begin
                            if (expected_accounting_c) begin
                                campaign_done_q <= 1'b1;
                            end else begin
                                protocol_fault <= 1'b1;
                                fault_code <= FAULT_ACCOUNTING;
                            end
                        end
                    end
                    state_oh_q[B_CBS_FAULT]: begin end
                    default: begin
                        protocol_fault <= 1'b1;
                        fault_code <= FAULT_ACCOUNTING;
                    end
                endcase
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) begin
        if (rst_n && (!$onehot(state_oh_q) || !$onehot(phase_oh_q)))
            $fatal(1, "V8_CONTINUOUS_STATE_PHASE_NOT_ONEHOT");
        if (rst_n && !clear &&
            (has_next_image_c !==
             (({1'b0, image_index_q} + 1'b1) < {1'b0, image_count_q})))
            $fatal(1, "V8_CONTINUOUS_HAS_NEXT_IMAGE_DRIFT");
    end
    logic load_stalled_q;
    logic command_stalled_q;
    logic command_done_stage_stalled_q;
    logic result_stalled_q;
    logic [GENERATION_W+IMAGE_INDEX_W+4:0] load_stall_payload_q;
    logic [GENERATION_W+IMAGE_INDEX_W+38:0] command_stall_payload_q;
    logic [GENERATION_W+IMAGE_INDEX_W+5*TOP5_CLASS_W+
           5*TOP5_SCORE_W+15:0] command_done_stage_stall_payload_q;
    logic [GENERATION_W+IMAGE_INDEX_W+4+
           5*TOP5_CLASS_W+5*TOP5_SCORE_W:0] result_stall_payload_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || protocol_fault) begin
            load_stalled_q <= 1'b0;
            command_stalled_q <= 1'b0;
            command_done_stage_stalled_q <= 1'b0;
            result_stalled_q <= 1'b0;
            load_stall_payload_q <= '0;
            command_stall_payload_q <= '0;
            command_done_stage_stall_payload_q <= '0;
            result_stall_payload_q <= '0;
        end else begin
            if (result_count_q > 2)
                $fatal(1, "V8_CONTINUOUS_RESULT_FIFO_OVERFLOW");
            if (physical_load_completions > physical_load_launches)
                $fatal(1, "V8_CONTINUOUS_LOAD_COMPLETION_OVERRUN");
            if (early_load_issue_q && early_load_outstanding_q)
                $fatal(1, "V8_CONTINUOUS_BACKGROUND_LOAD_DOUBLE_STATE");
            if ((ENABLE_EARLY_LOAD_OVERLAP == 0) &&
                (early_load_issue_q || early_load_outstanding_q))
                $fatal(1, "V8_CONTINUOUS_LEGACY_BACKGROUND_LOAD_ACTIVE");
            if (load_valid &&
                (physical_load_launches >= image_count_q))
                $fatal(1, "V8_CONTINUOUS_DUPLICATE_LOAD_DESCRIPTOR");
            if (background_load_fire_c && (state_q == S_LOAD_ISSUE))
                $fatal(1, "V8_CONTINUOUS_LOAD_SOURCE_COLLISION");
            if (command_valid &&
                !((phase_q == PH_FRONT) || (phase_q == PH_Q) ||
                  (phase_q == PH_K) || (phase_q == PH_V) ||
                  (phase_q == PH_SUFFIX)))
                $fatal(1, "V8_CONTINUOUS_ILLEGAL_COMMAND_PHASE");
            if (command_prestart_next &&
                (!has_next_image_c || prestart_issued_q ||
                 !((phase_q == PH_Q) || (phase_q == PH_K) ||
                   (phase_q == PH_V) || (phase_q == PH_SUFFIX))))
                $fatal(1, "V8_CONTINUOUS_ILLEGAL_PRESTART");
            if (command_prestart_next && (phase_q != PH_SUFFIX) &&
                (!early_prestart_enabled_c ||
                 !early_prestart_eligible_q ||
                 !next_image_load_completed_c))
                $fatal(1, "V8_CONTINUOUS_UNCERTIFIED_EARLY_PRESTART");
            if (prestart_issued_q && command_prestart_next)
                $fatal(1, "V8_CONTINUOUS_DUPLICATE_BOUNDARY_PRESTART");
            if (command_adopt_prestarted &&
                ((phase_q != PH_FRONT) || (image_index_q == 0)))
                $fatal(1, "V8_CONTINUOUS_ILLEGAL_ADOPTION");
            if ((P82_N2_COMPAT != 0) &&
                (image_count_q == IMAGE_INDEX_W'(2)) && command_fire_c &&
                (phase_q == PH_FRONT) && (image_index_q != 0) &&
                (results_emitted < image_index_q))
                $fatal(1, "V8_CONTINUOUS_P82_COMPAT_FRONT_BEFORE_RESULT");
            if ((P82_N2_COMPAT != 0) &&
                (image_count_q == IMAGE_INDEX_W'(2)) && result_fire_c &&
                command_fire_c && (phase_q == PH_FRONT))
                $fatal(1, "V8_CONTINUOUS_P82_COMPAT_RESULT_FRONT_COLLISION");
            if (command_done_fire_c && !command_done_stage_valid_q)
                $fatal(1, "V8_CONTINUOUS_COMPLETION_BEFORE_OWNER_RELEASE");
            if (command_done_token_fault_c && command_done_ready)
                $fatal(1, "V8_CONTINUOUS_FAULT_TOKEN_REFILL_BYPASS");
            if (command_done_capture_c && command_done_stage_valid_q &&
                !command_done_replace_c)
                $fatal(1, "V8_CONTINUOUS_RELAY_OVERWRITE");

            if (load_stalled_q &&
                (!load_valid ||
                 ({load_generation, load_tag, load_image_index,
                   load_context} !== load_stall_payload_q)))
                $fatal(1, "V8_CONTINUOUS_LOAD_CHANGED_WHILE_STALLED");
            if (command_stalled_q &&
                (!command_valid ||
                 ({command_generation, command_tag, command_kind,
                   command_image_index, command_context,
                   command_context_mask, command_first_program,
                   command_last_program, command_logical_count,
                   command_p3_source, command_expect_result, command_pair,
                   command_prestart_next, command_next_context,
                   command_adopt_prestarted} !==
                  command_stall_payload_q)))
                $fatal(1, "V8_CONTINUOUS_COMMAND_CHANGED_WHILE_STALLED");
            if (command_done_stage_stalled_q &&
                (!command_done_stage_valid_q ||
                 ({command_done_stage_generation_q,
                   command_done_stage_tag_q,
                   command_done_stage_image_index_q,
                   command_done_stage_context_q,
                   command_done_stage_logical_count_q,
                   command_done_stage_result_valid_q,
                   command_done_stage_result_context_q,
                   command_done_stage_top5_classes_q,
                   command_done_stage_top5_scores_q,
                   command_done_stage_fault_q} !==
                  command_done_stage_stall_payload_q)))
                $fatal(1, "V8_CONTINUOUS_COMPLETION_RELAY_CHANGED_WHILE_STALLED");
            if (result_stalled_q &&
                (!result_valid ||
                 ({result_generation, result_tag, result_image_index,
                   result_context, result_top5_classes,
                   result_top5_scores} !== result_stall_payload_q)))
                $fatal(1, "V8_CONTINUOUS_RESULT_CHANGED_WHILE_STALLED");

            load_stalled_q <= load_valid && !load_ready;
            command_stalled_q <= command_valid && !command_ready;
            command_done_stage_stalled_q <=
                command_done_stage_valid_q && !command_done_fire_c;
            result_stalled_q <= result_valid && !result_ready;
            if (load_valid && !load_ready)
                load_stall_payload_q <=
                    {load_generation, load_tag, load_image_index,
                     load_context};
            if (command_valid && !command_ready)
                command_stall_payload_q <=
                    {command_generation, command_tag, command_kind,
                     command_image_index, command_context,
                     command_context_mask, command_first_program,
                     command_last_program, command_logical_count,
                     command_p3_source, command_expect_result, command_pair,
                     command_prestart_next, command_next_context,
                     command_adopt_prestarted};
            if (command_done_stage_valid_q && !command_done_fire_c)
                command_done_stage_stall_payload_q <=
                    {command_done_stage_generation_q,
                     command_done_stage_tag_q,
                     command_done_stage_image_index_q,
                     command_done_stage_context_q,
                     command_done_stage_logical_count_q,
                     command_done_stage_result_valid_q,
                     command_done_stage_result_context_q,
                     command_done_stage_top5_classes_q,
                     command_done_stage_top5_scores_q,
                     command_done_stage_fault_q};
            if (result_valid && !result_ready)
                result_stall_payload_q <=
                    {result_generation, result_tag, result_image_index,
                     result_context, result_top5_classes,
                     result_top5_scores};
        end
    end
`endif

    initial begin
        if ((MAX_IMAGES < 1) ||
            (64'(MAX_IMAGES) >= ((64'd1 << IMAGE_INDEX_W) - 64'd1)))
            $fatal(1, "V8_CONTINUOUS_MAX_IMAGES_PARAMETER");
        if ((P82_N2_COMPAT != 0) && (P82_N2_COMPAT != 1))
            $fatal(1, "V8_CONTINUOUS_P82_COMPAT_PARAMETER");
        if ((ENABLE_EARLY_LOAD_OVERLAP != 0) &&
            (ENABLE_EARLY_LOAD_OVERLAP != 1))
            $fatal(1, "V8_CONTINUOUS_EARLY_LOAD_PARAMETER");
        if ((ENABLE_EARLY_CONV_PRESTART != 0) &&
            (ENABLE_EARLY_CONV_PRESTART != 1))
            $fatal(1, "V8_CONTINUOUS_EARLY_PRESTART_PARAMETER");
    end
endmodule
