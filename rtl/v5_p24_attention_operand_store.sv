`timescale 1ns/1ps

// Explicit synchronous simple-dual-port bank.  Keeping each logical bank in
// its own instance prevents a dynamic unpacked-array index from turning the
// banked Q/K stores into an apparent multi-read-port register file.
module v5_p24_attention_operand_sdp_bank #(
    parameter integer DATA_W = 72,
    parameter integer DEPTH = 196,
    parameter integer ADDR_W = 8,
    parameter bit USE_LUTRAM = 1'b0
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [DATA_W-1:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [DATA_W-1:0] rd_data
);
    generate
        if (USE_LUTRAM) begin : g_dist
            (* ram_style = "distributed" *) logic [DATA_W-1:0] mem [0:DEPTH-1];
            wire [DATA_W-1:0] rd_data_async = mem[rd_addr];
            always_ff @(posedge clk) begin
                if (wr_en)
                    mem[wr_addr] <= wr_data;
                if (rd_en)
                    rd_data <= rd_data_async;
            end
        end else begin : g_bram
            (* ram_style = "block" *) logic [DATA_W-1:0] mem [0:DEPTH-1];
            always_ff @(posedge clk) begin
                if (wr_en)
                    mem[wr_addr] <= wr_data;
                if (rd_en)
                    rd_data <= mem[rd_addr];
            end
        end
    endgenerate
endmodule

// Resident Q/K/V operand store for P24 projection batches and A=4 attention.
//
// Projection output arrives tile-major/position-inner as one P24/P8 batch.
// Q is retained as eight independent 24-channel x 196-position tile banks.
// K and V are packed online into 32-token groups.  The baseline serializes a
// 24-entry flush buffer at every group boundary.  The optional lifetime-
// resident co-schedule keeps the main load state active and drains the frozen
// flush buffer in the background while the next group is assembled.  No
// scalar DDR spill or full-frame promotion copy exists in either mode.
//
// Attention read organization follows the intended four-reducer schedule:
//   * one Q row (dk=16/24) is shared by four Q*context reductions;
//   * four consecutive/aligned K channels are read from four banks;
//   * one V token group is shared by four K^T*V reductions.
module v5_p24_attention_operand_store #(
    parameter integer A = 4,
    parameter integer PE_COUNT = 24,
    parameter integer POSITIONS = 196,
    parameter integer MAX_QK_CHANNELS = 192,
    parameter integer MAX_V_CHANNELS = 768,
    parameter integer TOKEN_GROUPS = 7,
    parameter integer Q_TILES = 8,
    parameter integer POS_W = 8,
    parameter integer CHANNEL_W = 10,
    // Exact joint-support scheduling can be compiled out for the dense
    // ablation.  When enabled, one seven-bit token-group certificate is
    // generated while each packed K/V channel is committed.
    parameter integer ENABLE_JOINT_SUPPORT = 1,
    // Default-off production ablation.  Zero preserves the original blocking
    // S_FLUSH protocol.  One overlaps the independent flush_data_q drain with
    // subsequent group_work_q assembly without changing packed data or
    // certificate publication order.
    parameter integer ENABLE_LIFETIME_RESIDENT_COSCHED = 0,
    // Timing ablation for the attention request boundary.  Zero preserves the
    // historical certificate lookup from the K/V request address.  One uses
    // independent producer-cursor addresses, allowing the BRAM request address
    // itself to be registered without delaying next-request support lookup.
    parameter integer ENABLE_DECOUPLED_SUPPORT_QUERY = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    // mode: 0=Q, 1=K, 2=V.  Frozen legal geometries are
    // (Q/K 128, dk16, dv64), (Q/K 192, dk24, dv96),
    // (V 512, dk16, dv64), and (V 768, dk24, dv96).
    input  logic load_begin_valid,
    output logic load_begin_ready,
    input  logic [1:0] load_mode,
    input  logic [CHANNEL_W-1:0] load_channels,
    input  logic [4:0] load_dk,
    input  logic [6:0] load_dv,
    // Q residency sideband.  count=1 targets context_slot only; count=2 is
    // legal only from slot zero and atomically publishes both Q contexts.
    // K/V remain single-copy and therefore require count=1.
    input  logic load_context_slot,
    input  logic [1:0] load_context_count,
    input  logic [7:0] load_generation,

    input  logic load_batch_valid,
    output logic load_batch_ready,
    input  logic load_batch_context,
    input  logic [POS_W-1:0] load_batch_position,
    input  logic [CHANNEL_W-1:0] load_batch_output_base,
    input  logic [PE_COUNT-1:0] load_batch_pe_mask,
    input  logic [PE_COUNT*3-1:0] load_batch_spike,

    output logic load_busy,
    output logic load_done,
    output logic fault,
    output logic q_valid,
    output logic [1:0] q_sealed,
    // Context zero occupies each low packed slice.
    output logic [2*CHANNEL_W-1:0] q_context_channels,
    output logic [2*5-1:0] q_context_dk,
    output logic [2*8-1:0] q_context_generation,
    output logic k_valid,
    output logic v_valid,

    // One Q row per request.  rsp_data is zero-extended to dk=24 and the
    // lane mask identifies the legal dk=16/24 low lanes.
    input  logic q_req_valid,
    input  logic q_read_window,
    output logic q_req_ready,
    input  logic q_req_context_slot,
    input  logic [7:0] q_req_generation,
    input  logic [2:0] q_req_head,
    input  logic [POS_W-1:0] q_req_position,
    input  logic [4:0] q_req_dk,
    output logic q_rsp_valid,
    input  logic q_rsp_ready,
    output logic [PE_COUNT*3-1:0] q_rsp_data,
    output logic [PE_COUNT-1:0] q_rsp_lane_valid,

    // Four aligned K channels for one token group.
    input  logic k_req_valid,
    output logic k_req_ready,
    input  logic [8:0] k_req_channel_base,
    input  logic [2:0] k_req_group,
    output logic k_rsp_valid,
    input  logic k_rsp_ready,
    output logic [A*32*3-1:0] k_rsp_data,

    input  logic v_req_valid,
    output logic v_req_ready,
    input  logic [CHANNEL_W-1:0] v_req_channel,
    input  logic [2:0] v_req_group,
    output logic v_rsp_valid,
    input  logic v_rsp_ready,
    output logic [32*3-1:0] v_rsp_data,

    // Asynchronous certificate query for the current four-channel K row and
    // V channel.  A bit is one iff at least one of the 32 (last group: four)
    // MultiSpike codes is nonzero.  k_group_support is the union across the
    // four aligned K channels, so the attention core can form the exact
    // product-support mask with one AND.
    input  logic [8:0] support_k_channel_base,
    input  logic [CHANNEL_W-1:0] support_v_channel,
    output logic [TOKEN_GROUPS-1:0] k_group_support,
    output logic [TOKEN_GROUPS-1:0] v_group_support,

    output logic [63:0] load_cycles,
    output logic [63:0] batches_accepted,
    output logic [63:0] batches_dequeued,
    output logic [63:0] batches_processed,
    output logic [63:0] scalars_accepted,
    output logic [63:0] packed_groups_written,
    output logic [63:0] load_backpressure_cycles,
    output logic [63:0] background_flush_cycles,
    output logic [63:0] flush_accept_overlap_cycles,
    output logic [63:0] flush_dequeue_overlap_cycles,
    output logic [63:0] flush_true_commit_overlap_cycles,
    // Backward-compatible telemetry name.  It now means true K/V commit
    // overlap, not merely ingress acceptance overlap.
    output logic [63:0] flush_overlap_cycles,
    output logic [63:0] flush_boundary_wait_cycles,
    output logic [63:0] flush_boundary_conflict_episodes,
    output logic [63:0] flush_boundary_conflict_resolutions,
    output logic [63:0] flush_boundary_conflict_progress_cycles,
    output logic [63:0] flush_boundary_conflict_unsafe_events,
    output logic [63:0] final_flush_wait_cycles,
    output logic [63:0] flush_collision_attempts,
    output logic [63:0] q_rows_read,
    output logic [63:0] k_vector_reads,
    output logic [63:0] v_group_reads,
    output logic [63:0] legacy_ddr_requests
);
    localparam logic [1:0] MODE_Q = 2'd0;
    localparam logic [1:0] MODE_K = 2'd1;
    localparam logic [1:0] MODE_V = 2'd2;
    localparam integer LOG_A = $clog2(A);
    localparam integer K_BANK_DEPTH =
        (MAX_QK_CHANNELS / A) * TOKEN_GROUPS;
    localparam integer V_DEPTH = MAX_V_CHANNELS * TOKEN_GROUPS;

    typedef enum logic [2:0] {
        S_IDLE,
        S_BEGIN,
        S_LOAD,
        S_FLUSH,
        S_FAULT
    } state_t;
    localparam int B_IDLE  = 0;
    localparam int B_BEGIN = 1;
    localparam int B_LOAD  = 2;
    localparam int B_FLUSH = 3;
    localparam int B_FAULT = 4;
    localparam logic [4:0] OH_IDLE  = 5'b00001;
    localparam logic [4:0] OH_BEGIN = 5'b00010;
    localparam logic [4:0] OH_LOAD  = 5'b00100;
    localparam logic [4:0] OH_FLUSH = 5'b01000;
    localparam logic [4:0] OH_FAULT = 5'b10000;
    (* extract_enable = "no", shreg_extract = "no",
       equivalent_register_removal = "no" *)
    logic [4:0] state_oh_q;
    logic [4:0] state_oh_d;
    state_t state_q;

    always_comb begin
        unique case (1'b1)
            state_oh_q[B_IDLE]:  state_q = S_IDLE;
            state_oh_q[B_BEGIN]: state_q = S_BEGIN;
            state_oh_q[B_LOAD]:  state_q = S_LOAD;
            state_oh_q[B_FLUSH]: state_q = S_FLUSH;
            default:             state_q = S_FAULT;
        endcase
    end

    (* ram_style = "block" *) logic [32*3-1:0]
        v_group_mem [0:V_DEPTH-1];

    // These certificate arrays are deliberately not reset.  Every legal K/V
    // load overwrites all seven groups before k_valid_q or v_valid_q is
    // asserted.  K support is accumulated directly at the four-channel row
    // granularity consumed by the reducer.  This turns the runtime query into
    // one asynchronous read instead of a four-read-port union and keeps the
    // certificate cone compact enough for the production clock target.
    (* ram_style = "distributed" *) logic [TOKEN_GROUPS-1:0]
        k_joint_support_mem [0:(MAX_QK_CHANNELS/A)-1];
    (* ram_style = "distributed" *) logic [TOKEN_GROUPS-1:0]
        v_support_mem [0:MAX_V_CHANNELS-1];

    logic fault_q;
    logic [1:0] q_sealed_q;
    logic [CHANNEL_W-1:0] q_context_channels_q [0:1];
    logic [4:0] q_context_dk_q [0:1];
    logic [7:0] q_context_generation_q [0:1];
    logic [1:0] load_context_mask_q;
    logic [7:0] load_generation_q;
    logic k_valid_q;
    logic v_valid_q;
    logic [CHANNEL_W-1:0] k_channels_q;
    logic [CHANNEL_W-1:0] v_channels_q;
    (* keep = "true", max_fanout = 16 *) logic [1:0] mode_q;
    // Same-next-state physical token for the active Q load.  Keeping this
    // local replica prevents the mode-dependent batch metadata mux from
    // feeding both per-context acceptance cursors.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 16, shreg_extract = "no" *)
    logic q_load_active_q;
    logic [CHANNEL_W-1:0] channels_q;
    logic [4:0] dk_q;
    logic [6:0] dv_q;
    logic [5:0] tile_count_q;
    logic [5:0] expected_tile_q;
    logic [POS_W-1:0] expected_position_q;
    logic [5:0] active_outputs_q;
    // All frozen legal P24 geometries have either a full 24-lane tail or an
    // eight-lane tail.  Capture that one-bit geometry fact at load admission
    // so the hot acceptance path does not rebuild channels - tile*24.
    logic tail_is_eight_q;
    logic all_batches_accepted_q;

    // Two-entry elastic ingress.  Validation is recorded as payload metadata;
    // neither load_batch_ready nor a RAM write enable depends on the live
    // geometry/spike-validation cone.
    logic ingress_wr_ptr_q;
    logic ingress_rd_ptr_q;
    logic [1:0] ingress_count_q;
    logic [POS_W-1:0] ingress_position_mem [0:1];
    logic [CHANNEL_W-1:0] ingress_output_base_mem [0:1];
    logic [PE_COUNT-1:0] ingress_pe_mask_mem [0:1];
    logic [PE_COUNT*3-1:0] ingress_spike_mem [0:1];
    logic [5:0] ingress_tile_mem [0:1];
    logic [5:0] ingress_active_outputs_mem [0:1];
    logic ingress_boundary_mem [0:1];
    logic ingress_final_mem [0:1];
    // Two bits are protocol metadata, not a memory.  Keeping them as flops
    // prevents Vivado from mapping the pair onto a remote RAMD32 data input
    // driven by the full weighted-batch metadata checker.
    (* ram_style = "registers", extract_enable = "no" *)
    logic ingress_fault_mem [0:1];
    logic ingress_context_mem [0:1];
    logic [5:0] accept_tile_q;
    logic [POS_W-1:0] accept_position_q;
    logic [5:0] q_accept_tile_q [0:1];
    logic [POS_W-1:0] q_accept_position_q [0:1];
    logic [1:0] q_accept_complete_q;
    logic [1:0] q_accept_step;
    logic q_accept_fire;
    logic [5:0] q_accept_tile_next [0:1];
    logic [POS_W-1:0] q_accept_position_next [0:1];
    logic [1:0] q_accept_final;
    logic [1:0] q_accept_terminal_event;
    logic accept_all_q;
    logic ingress_push;
    logic ingress_pop;

    logic commit_valid_q;
    logic commit_fault_q;
    logic [POS_W-1:0] commit_position_q;
    logic [CHANNEL_W-1:0] commit_output_base_q;
    logic [PE_COUNT-1:0] commit_pe_mask_q;
    logic [PE_COUNT*3-1:0] commit_spike_q;
    logic [5:0] commit_tile_q;
    logic [5:0] commit_active_outputs_q;
    logic commit_boundary_q;
    logic commit_final_q;
    logic commit_context_q;
    logic [1:0] q_commit_complete_q;
    logic commit_needs_flush;
    logic commit_blocks_pop;

    logic [32*3-1:0] group_work_q [0:PE_COUNT-1];
    logic [32*3-1:0] flush_data_q [0:PE_COUNT-1];
    // Pre-indexed head registers cut the 24:1 flush_data_q mux and cross-store
    // routing wire out of the K RAMB18 and V RAMB36 DINADIN cones (0 cycles).
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 8, shreg_extract = "no" *)
    logic [32*3-1:0] flush_head_k_q;
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 8, shreg_extract = "no" *)
    logic [32*3-1:0] flush_head_v_q;
    (* max_fanout = 16 *) logic [5:0] flush_cursor_q;
    // The support-certificate LUTRAMs span the full operand store and should
    // not share their address source with the payload BRAM write network.
    // Maintain an equivalent, placement-independent cursor for that cone.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 8, shreg_extract = "no" *)
    logic [5:0] flush_support_cursor_q;
    logic [5:0] flush_count_q;
    logic [CHANNEL_W-1:0] flush_output_base_q;
    logic [2:0] flush_group_q;
    logic [1:0] flush_mode_q;
    logic flush_active_q;
    logic flush_engine_active;
    logic commit_boundary_wait;
    logic flush_start;
    logic commit_process_fire;
    logic kv_work_commit_fire;
    logic boundary_capture_fire;
    logic boundary_conflict;
    logic flush_work_commit;
    logic flush_accept_overlap;
    logic flush_dequeue_overlap;
    logic flush_true_commit_overlap;
    logic kv_read_write_collision;
    logic boundary_conflict_unsafe;
    logic boundary_conflict_prev_q;

    // A successful load-begin is accepted through a long cross-layer ready
    // cone.  Capture that event into explicit local replicas before it reaches
    // the 24x96-bit K/V work array.  On the following cycle the first input
    // batch can only enter the two-entry FIFO; it cannot yet dequeue or commit,
    // so this registered initialization preserves the visible protocol and II.
    // Index PE_COUNT is the metadata/cursor replica; indices 0..PE_COUNT-1 are
    // kept distinct so each lane drives only its own 96-bit work register.
    logic load_begin_accept;
    logic begin_geometry_ok;
    logic begin_context_ok;
    logic [1:0] begin_context_mask;
    logic [5:0] begin_tile_count;
    // An accepted command is owned here before it fans out to load setup.
    // S_BEGIN blocks operand requests/batches until the token retires.
    logic begin_geometry_ok_q;
    logic [1:0] begin_mode_q, begin_context_mask_q;
    logic [1:0] begin_withdraw_q_mask_q;
    logic begin_withdraw_k_q;
    logic begin_withdraw_v_q;
    logic [CHANNEL_W-1:0] begin_channels_q;
    logic [4:0] begin_dk_q;
    logic [6:0] begin_dv_q;
    logic [7:0] begin_generation_q;
    logic [5:0] begin_tile_count_q;
    always_ff @(posedge clk) begin
        if (load_begin_valid && load_begin_ready) begin
            begin_geometry_ok_q <= begin_geometry_ok;
            begin_mode_q <= load_mode;
            begin_withdraw_q_mask_q <= (begin_geometry_ok && (load_mode == MODE_Q)) ?
                begin_context_mask : 2'b00;
            begin_withdraw_k_q <= begin_geometry_ok && (load_mode == MODE_K);
            begin_withdraw_v_q <= begin_geometry_ok && (load_mode != MODE_K);
            begin_channels_q <= load_channels;
            begin_dk_q <= load_dk;
            begin_dv_q <= load_dv;
            begin_context_mask_q <= begin_context_mask;
            begin_generation_q <= load_generation;
            begin_tile_count_q <= begin_tile_count;
        end
    end

    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 96, shreg_extract = "no" *)
    logic [PE_COUNT:0] load_begin_init_replica_q;

    logic batch_context_known;
    logic batch_context_targeted;
    logic [5:0] batch_expected_tile;
    logic [POS_W-1:0] batch_expected_position;
    logic [5:0] expected_active_outputs;
    logic [PE_COUNT-1:0] expected_mask;
    logic batch_metadata_ok;
    logic batch_spikes_ok;
    logic batch_fire;
    // Registered ingress wall between the weighted producer and the
    // per-context Q acceptance cursors.  The existing two-entry FIFO remains
    // the architectural queue; this elastic token only prevents producer FSM
    // state from driving both cursor banks and their completion logic in the
    // same cycle.  Consume-and-replace preserves an II of one.
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic batch_stage_valid_q;
    logic batch_stage_sink_ready;
    logic load_batch_accept;
    logic batch_stage_context_q;
    logic [POS_W-1:0] batch_stage_position_q;
    logic [CHANNEL_W-1:0] batch_stage_output_base_q;
    logic [PE_COUNT-1:0] batch_stage_pe_mask_q;
    logic [PE_COUNT*3-1:0] batch_stage_spike_q;
    logic token_group_boundary;
    logic scalar_final_q;
    logic [1:0] q_final_q;
    logic final_batch;
    logic [CHANNEL_W-1:0] flush_channel;
    logic [CHANNEL_W-1:0] flush_support_channel;
    logic [8:0] flush_k_row;
    logic [12:0] flush_v_row;

    logic [PE_COUNT*3-1:0] q_bank_rd_q [0:Q_TILES-1];
    logic [Q_TILES-1:0] q_bank_wr_en;
    logic q_req_fire;
    logic q_req_metadata_ok;
    logic k_req_fire;
    logic v_req_fire;
    logic q_pending_q;
    logic k_pending_q;
    logic v_pending_q;
    logic [2:0] q_pending_head_q;
    logic [4:0] q_pending_dk_q;
    logic q_rsp_slot_ready;
    logic k_rsp_slot_ready;
    logic v_rsp_slot_ready;
    logic q_pending_ready;
    logic k_pending_ready;
    logic v_pending_ready;
    logic [PE_COUNT*3-1:0] q_assembled_data_comb;
    logic [PE_COUNT-1:0] q_assembled_lane_valid_comb;
    logic [32*3-1:0] k_bank_rd_q [0:A-1];
    logic [71:0] k_bank_rd_lo_q [0:A-1];
    logic [23:0] k_bank_rd_hi_q [0:A-1];
    logic [A-1:0] k_bank_wr_en;
    logic [8:0] k_read_row;
    logic [8:0] support_k_channel_base_selected;
    logic [CHANNEL_W-1:0] support_v_channel_selected;
    logic [32*3-1:0] v_rd_q;

    integer lane_i;
    integer batch_lane_i;
    integer context_i;
    integer flush_lane_i;

    function automatic [PE_COUNT-1:0] low_mask(
        input logic [5:0] count
    );
        integer index;
        begin
            low_mask = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                low_mask[index] = index < count;
        end
    endfunction

    function automatic [5:0] outputs_for_tile(
        input logic [CHANNEL_W-1:0] channels,
        input logic [5:0] tile
    );
        logic [CHANNEL_W:0] consumed;
        logic [CHANNEL_W:0] remaining;
        begin
            consumed = (CHANNEL_W+1)'(tile * PE_COUNT);
            remaining = {1'b0, channels} - consumed;
            if (remaining >= PE_COUNT)
                outputs_for_tile = PE_COUNT;
            else
                outputs_for_tile = 6'(remaining);
        end
    endfunction

    function automatic [2:0] channel_tile24(
        input integer channel
    );
        begin
            if (channel < 24) channel_tile24 = 0;
            else if (channel < 48) channel_tile24 = 1;
            else if (channel < 72) channel_tile24 = 2;
            else if (channel < 96) channel_tile24 = 3;
            else if (channel < 120) channel_tile24 = 4;
            else if (channel < 144) channel_tile24 = 5;
            else if (channel < 168) channel_tile24 = 6;
            else channel_tile24 = 7;
        end
    endfunction

    // Each Q context owns an independent producer cursor.  Its physical next
    // state depends only on that context's current cursor and the immutable
    // load geometry; it never reads batch_expected_* or mode_q.  A malformed
    // targeted batch may move this unpublished cursor and overwrite only the
    // active unsealed context speculatively, but its ordered FIFO fault record
    // cannot publish a seal; clear reinitializes both cursors before a later
    // complete reload replaces every row and republishes that context.
    always_comb begin : q_accept_cursor_next_state
        integer q_context_index;
        for (q_context_index = 0; q_context_index < 2;
             q_context_index = q_context_index + 1) begin
            q_accept_tile_next[q_context_index] =
                q_accept_tile_q[q_context_index];
            q_accept_position_next[q_context_index] =
                q_accept_position_q[q_context_index];
            q_accept_final[q_context_index] =
                q_final_q[q_context_index];
            if (!q_accept_final[q_context_index]) begin
                if (q_accept_position_q[q_context_index] ==
                    POSITIONS - 1) begin
                    q_accept_position_next[q_context_index] = '0;
                    q_accept_tile_next[q_context_index] =
                        q_accept_tile_q[q_context_index] + 1'b1;
                end else begin
                    q_accept_position_next[q_context_index] =
                        q_accept_position_q[q_context_index] + 1'b1;
                end
            end
        end
    end

    always_comb begin : q_accept_cursor_step_decode
        q_accept_step = 2'b00;
        if (q_accept_fire) begin
            unique case (batch_stage_context_q)
                1'b0: q_accept_step[0] = load_context_mask_q[0] &&
                    !q_accept_complete_q[0];
                1'b1: q_accept_step[1] = load_context_mask_q[1] &&
                    !q_accept_complete_q[1];
                default: q_accept_step = 2'b00;
            endcase
        end
    end

    assign q_accept_terminal_event = q_accept_step & q_accept_final;

    // Under q_load_active_q, commit_needs_flush and boundary_wait are both
    // identically zero.  Spell out that Q-specialized FIFO-capacity next state
    // locally so the accepted-batch cursor does not read mode_q through the
    // generic commit_blocks_pop -> ingress_pop -> load_batch_ready cone.
    // The translate-off contract below proves this local fire remains exactly
    // the registered ingress_push handshake on every Q-load cycle.
    always_comb begin : q_accept_local_fire_decode
        q_accept_fire = batch_fire && q_load_active_q;
    end

    always_comb begin
        begin_geometry_ok = 1'b0;
        begin_context_ok = 1'b0;
        begin_context_mask = '0;
        begin_tile_count = '0;
        unique case (load_mode)
            MODE_Q, MODE_K: begin
                if ((load_channels == 10'd128) &&
                    (load_dk == 5'd16) && (load_dv == 7'd64)) begin
                    begin_geometry_ok = 1'b1;
                    begin_tile_count = 6'd6;
                end else if ((load_channels == 10'd192) &&
                             (load_dk == 5'd24) &&
                             (load_dv == 7'd96)) begin
                    begin_geometry_ok = 1'b1;
                    begin_tile_count = 6'd8;
                end
            end
            MODE_V: begin
                if ((load_channels == 10'd512) &&
                    (load_dk == 5'd16) && (load_dv == 7'd64)) begin
                    begin_geometry_ok = 1'b1;
                    begin_tile_count = 6'd22;
                end else if ((load_channels == 10'd768) &&
                             (load_dk == 5'd24) &&
                             (load_dv == 7'd96)) begin
                    begin_geometry_ok = 1'b1;
                    begin_tile_count = 6'd32;
                end
            end
            default: begin end
        endcase

        // A two-context operation is a Q-only operation and must start at
        // context zero.  It is the atomic P4 publication and therefore may
        // only target two previously unsealed contexts.  A later count=1 Q
        // command is a sequential suffix update: it may replace one sealed
        // context only when the generation is unchanged, while the other
        // context remains published and readable.
        unique case (load_context_count)
            2'd1: begin
                unique case (load_context_slot)
                    1'b0: begin_context_mask = 2'b01;
                    1'b1: begin_context_mask = 2'b10;
                    default: begin_context_mask = 2'b00;
                endcase
                begin_context_ok = (begin_context_mask != 0);
            end
            2'd2: begin
                if (load_context_slot === 1'b0) begin
                    begin_context_mask = 2'b11;
                    begin_context_ok = (load_mode == MODE_Q);
                end
            end
            default: begin end
        endcase
        if (load_mode == MODE_Q) begin
            if (load_context_count == 2'd2) begin
                begin_context_ok = begin_context_ok &&
                    ((q_sealed_q & begin_context_mask) == 2'b00);
            end else begin
                unique case (load_context_slot)
                    1'b0: begin_context_ok = begin_context_ok &&
                        (!q_sealed_q[0] ||
                         (q_context_generation_q[0] === load_generation));
                    1'b1: begin_context_ok = begin_context_ok &&
                        (!q_sealed_q[1] ||
                         (q_context_generation_q[1] === load_generation));
                    default: begin_context_ok = 1'b0;
                endcase
            end
        end else
            begin_context_ok = begin_context_ok &&
                (load_context_count == 2'd1);
        begin_geometry_ok = begin_geometry_ok && begin_context_ok;

        // Q count=2 accepts either context on every cycle, while each context
        // advances its own tile/position cursor.  K/V retain the historical
        // scalar cursor and are merely checked against their single tag.
        batch_context_known = 1'b1;
        batch_context_targeted = 1'b0;
        batch_expected_tile = accept_tile_q;
        batch_expected_position = accept_position_q;
        unique case (batch_stage_context_q)
            1'b0: begin
                batch_context_targeted = load_context_mask_q[0] &&
                    ((mode_q != MODE_Q) || !q_accept_complete_q[0]);
                if (mode_q == MODE_Q) begin
                    batch_expected_tile = q_accept_tile_q[0];
                    batch_expected_position = q_accept_position_q[0];
                end
            end
            1'b1: begin
                batch_context_targeted = load_context_mask_q[1] &&
                    ((mode_q != MODE_Q) || !q_accept_complete_q[1]);
                if (mode_q == MODE_Q) begin
                    batch_expected_tile = q_accept_tile_q[1];
                    batch_expected_position = q_accept_position_q[1];
                end
            end
            default: begin
                batch_context_known = 1'b0;
                batch_context_targeted = 1'b0;
                batch_expected_tile = '0;
                batch_expected_position = '0;
            end
        endcase

        expected_active_outputs =
            (tail_is_eight_q &&
             (batch_expected_tile == tile_count_q - 1'b1)) ?
            6'd8 : 6'(PE_COUNT);
        expected_mask = low_mask(expected_active_outputs);
        batch_spikes_ok = 1'b1;
        for (batch_lane_i = 0; batch_lane_i < PE_COUNT;
             batch_lane_i = batch_lane_i + 1)
            if (expected_mask[batch_lane_i] &&
                (batch_stage_spike_q[batch_lane_i*3 +: 3] > 3'd4))
                batch_spikes_ok = 1'b0;
        batch_metadata_ok =
            batch_context_known && batch_context_targeted &&
            (batch_stage_position_q == batch_expected_position) &&
            (batch_stage_output_base_q ==
             CHANNEL_W'(batch_expected_tile * PE_COUNT)) &&
            (batch_stage_pe_mask_q == expected_mask) && batch_spikes_ok;
        token_group_boundary = (batch_expected_position[4:0] == 5'd31) ||
                               (batch_expected_position == POSITIONS - 1);
        final_batch = (mode_q == MODE_Q) ?
            (batch_stage_context_q ? q_final_q[1] : q_final_q[0]) :
            scalar_final_q;
    end

    assign fault = fault_q;
    // The accepted command withdraws publication immediately, before local
    // initialization. Peer Q contexts remain visible for a suffix load.
    wire begin_owned = state_oh_q[B_BEGIN] && begin_geometry_ok_q;
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no", max_fanout = 8 *)
    logic state_is_begin_pub_q;
    wire [1:0] visible_q_sealed = {
        q_sealed_q[1] && !(state_is_begin_pub_q && begin_withdraw_q_mask_q[1]),
        q_sealed_q[0] && !(state_is_begin_pub_q && begin_withdraw_q_mask_q[0])
    };
    assign q_valid = |visible_q_sealed;
    assign q_sealed = visible_q_sealed;
    assign q_context_channels = {
        q_context_channels_q[1], q_context_channels_q[0]
    };
    assign q_context_dk = {q_context_dk_q[1], q_context_dk_q[0]};
    assign q_context_generation = {
        q_context_generation_q[1], q_context_generation_q[0]
    };
    assign k_valid = k_valid_q && !(state_is_begin_pub_q && begin_withdraw_k_q);
    assign v_valid = v_valid_q && !(state_is_begin_pub_q && begin_withdraw_v_q);
    assign load_busy = state_oh_q[B_BEGIN] ||
        state_oh_q[B_LOAD] || state_oh_q[B_FLUSH];
    assign load_begin_ready = rst_n && !clear && !fault_q &&
        state_oh_q[B_IDLE] &&
        ((ENABLE_LIFETIME_RESIDENT_COSCHED == 0) || !flush_active_q) &&
        !q_req_valid && !k_req_valid && !v_req_valid &&
        !q_rsp_valid && !q_pending_q &&
        !k_rsp_valid && !k_pending_q &&
        !v_rsp_valid && !v_pending_q && !batch_stage_valid_q;
    assign load_begin_accept =
        state_oh_q[B_BEGIN] && begin_geometry_ok_q;
    assign commit_needs_flush = commit_valid_q &&
        (mode_q != MODE_Q) && commit_boundary_q;
    assign commit_boundary_wait =
        (ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
        commit_needs_flush && flush_active_q;
    assign commit_blocks_pop = commit_valid_q &&
        (commit_final_q || commit_fault_q ||
         ((ENABLE_LIFETIME_RESIDENT_COSCHED == 0) ?
          commit_needs_flush : commit_boundary_wait));
    assign ingress_pop = state_oh_q[B_LOAD] &&
        (ingress_count_q != 0) && !commit_blocks_pop;
    assign batch_stage_sink_ready = (state_oh_q[B_LOAD] || state_oh_q[B_FLUSH]) && !fault_q &&
        !accept_all_q &&
        ((ingress_count_q < 2) || ingress_pop);
    // Do not consume-and-replace the final staged token.  This preserves the
    // historical contract that a producer cannot slip an extra record behind
    // the final batch before accept_all_q becomes visible.
    assign load_batch_ready = rst_n && !clear &&
        (state_oh_q[B_LOAD] || state_oh_q[B_FLUSH]) && !fault_q &&
        !accept_all_q &&
        (!batch_stage_valid_q ||
         // If both ingress slots are full reserve any released slot
         // for the staged token. Reopen admission on the next count.
         // Cuts the mode/flush -> commit -> pop -> data enable path.
         ((ingress_count_q < 2) && !final_batch));
    assign load_batch_accept = load_batch_valid && load_batch_ready;
    assign batch_fire = batch_stage_valid_q && batch_stage_sink_ready;
    assign ingress_push = batch_fire;
    assign legacy_ddr_requests = 64'd0;

    // In baseline mode this is exactly the original S_FLUSH write window.  In
    // co-scheduled mode the FSM remains in S_LOAD and this independent flag
    // owns the packed K/V write port for at most PE_COUNT cycles.
    assign flush_engine_active =
        (ENABLE_LIFETIME_RESIDENT_COSCHED == 0) ?
        state_oh_q[B_FLUSH] :
        (state_oh_q[B_LOAD] && flush_active_q);
    assign flush_start = commit_needs_flush && !commit_fault_q &&
        !commit_boundary_wait;

    // Three distinct progress planes are kept deliberately separate:
    // ingress acceptance, FIFO dequeue, and architectural work commit.  The
    // final one is the only event that proves useful computation overlapped a
    // packed-memory flush; acceptance alone can otherwise hide FIFO bubbles.
    assign commit_process_fire = state_oh_q[B_LOAD] && commit_valid_q &&
        !commit_fault_q && !commit_boundary_wait;
    assign kv_work_commit_fire = commit_process_fire && (mode_q != MODE_Q);
    assign boundary_capture_fire = kv_work_commit_fire && commit_boundary_q;
    assign boundary_conflict = commit_boundary_wait && !commit_fault_q;
    assign flush_work_commit = flush_engine_active;
    assign flush_accept_overlap = flush_work_commit && batch_fire;
    assign flush_dequeue_overlap = flush_work_commit && ingress_pop;
    assign flush_true_commit_overlap =
        flush_work_commit && kv_work_commit_fire;

    // Requests are legal only in S_IDLE, whereas K/V writes are legal only in
    // the flush window.  Keep the explicit predicate both as telemetry input
    // and as a simulation contract so a future state-machine edit cannot turn
    // a same-bank read/write into a silent read-during-write dependency.
    assign kv_read_write_collision = flush_work_commit &&
        (((flush_mode_q == MODE_K) && k_req_fire) ||
         ((flush_mode_q == MODE_V) && v_req_fire));
    assign boundary_conflict_unsafe = boundary_conflict &&
        (!flush_work_commit || ingress_pop || commit_process_fire ||
         boundary_capture_fire || flush_start);

    assign flush_channel = flush_output_base_q + flush_cursor_q;
    assign flush_support_channel =
        flush_output_base_q + flush_support_cursor_q;
    assign flush_k_row = 9'(
        ((flush_channel >> LOG_A) << 3) - (flush_channel >> LOG_A) +
        flush_group_q);
    assign flush_v_row = 13'(
        (13'(flush_channel) << 3) - 13'(flush_channel) +
        13'(flush_group_q));

    assign q_rsp_slot_ready = !q_rsp_valid || q_rsp_ready;
    assign k_rsp_slot_ready = !k_rsp_valid || k_rsp_ready;
    assign v_rsp_slot_ready = !v_rsp_valid || v_rsp_ready;
    assign q_pending_ready = !q_pending_q || q_rsp_slot_ready;
    assign k_pending_ready = !k_pending_q || k_rsp_slot_ready;
    assign v_pending_ready = !v_pending_q || v_rsp_slot_ready;

    // An addressed Q request must match the sealed generation and geometry.
    // q_req_metadata_ok deliberately excludes transport backpressure/state so
    // a well-formed request may wait, while stale or unsealed requests fault.
    always_comb begin
        q_req_metadata_ok = 1'b0;
        unique case (q_req_context_slot)
            1'b0: q_req_metadata_ok = visible_q_sealed[0] &&
                (q_req_generation === q_context_generation_q[0]) &&
                (q_req_dk === q_context_dk_q[0]);
            1'b1: q_req_metadata_ok = visible_q_sealed[1] &&
                (q_req_generation === q_context_generation_q[1]) &&
                (q_req_dk === q_context_dk_q[1]);
            default: q_req_metadata_ok = 1'b0;
        endcase
        q_req_metadata_ok = q_req_metadata_ok &&
            ((q_req_head < 8) === 1'b1) &&
            ((q_req_position < POSITIONS) === 1'b1);
    end

    assign q_req_ready = rst_n && !clear && !fault_q &&
        state_oh_q[B_IDLE] && !load_begin_valid &&
        q_pending_ready && q_req_metadata_ok;
    assign k_req_ready = rst_n && !clear && k_valid_q && !fault_q &&
        state_oh_q[B_IDLE] && !load_begin_valid && k_pending_ready &&
        (k_req_channel_base[LOG_A-1:0] == 0) &&
        ({1'b0, k_req_channel_base} + CHANNEL_W'(A-1) < k_channels_q) &&
        (k_req_group < TOKEN_GROUPS);
    assign v_req_ready = rst_n && !clear && v_valid_q && !fault_q &&
        state_oh_q[B_IDLE] && !load_begin_valid && v_pending_ready &&
        (v_req_channel < v_channels_q) &&
        (v_req_group < TOKEN_GROUPS);
    assign q_req_fire = q_req_valid && q_req_ready;
    assign k_req_fire = k_req_valid && k_req_ready;
    assign v_req_fire = v_req_valid && v_req_ready;
    assign k_read_row = 9'(
        ((k_req_channel_base >> LOG_A) << 3) -
        (k_req_channel_base >> LOG_A) + k_req_group);
    assign support_k_channel_base_selected =
        (ENABLE_DECOUPLED_SUPPORT_QUERY != 0) ?
        support_k_channel_base : k_req_channel_base;
    assign support_v_channel_selected =
        (ENABLE_DECOUPLED_SUPPORT_QUERY != 0) ?
        support_v_channel : v_req_channel;

    // The certificate lookup is independent of the BRAM request group.  It is
    // therefore available before the first K/V request of a context slice and
    // can drive a compact group cursor without a speculative memory access.
    always_comb begin
        if (ENABLE_JOINT_SUPPORT == 0) begin
            k_group_support = {TOKEN_GROUPS{1'b1}};
            v_group_support = {TOKEN_GROUPS{1'b1}};
        end else begin
            k_group_support = '0;
            v_group_support = '0;
            if (k_valid_q &&
                ({1'b0, support_k_channel_base_selected} + CHANNEL_W'(A-1) <
                 k_channels_q))
                k_group_support =
                    k_joint_support_mem[
                        support_k_channel_base_selected >> LOG_A];
            if (v_valid_q &&
                (support_v_channel_selected < v_channels_q))
                v_group_support =
                    v_support_mem[support_v_channel_selected];
        end
    end

    // Each row is 24 spikes. Dk=24 occupies one bank. Dk=16
    // crosses a row boundary on heads 1, 4 and 7 only. The BRAM
    // output may be overwritten only when q_pending_ready.
    logic [7:0] q_read_mask;
    always_comb begin
        if (q_req_dk == 5'd24) q_read_mask = 8'b1 << q_req_head;
        else case (q_req_head)
            0: q_read_mask=8'h01;
            1: q_read_mask=8'h03;
            2: q_read_mask=8'h02;
            3: q_read_mask=8'h04;
            4: q_read_mask=8'h0c;
            5: q_read_mask=8'h08;
            6: q_read_mask=8'h10;
            default: q_read_mask=8'h30;
        endcase
    end
    wire [7:0] q_read_en = {8{q_read_window && q_req_ready}} & q_read_mask;
`ifdef V5_SIM_ASSERTS
    longint unsigned checked_q_requests=0,checked_q_banks=0;
    always_ff @(posedge clk) if (rst_n && !clear) begin
        checked_q_banks<=checked_q_banks+$countones(q_read_en);
        if (q_req_fire) begin
            checked_q_requests<=checked_q_requests+1;
            for(integer i=0;i<8;i++) begin
                if(q_read_en[i] !== ((int'(q_req_head)*int'(q_req_dk)<(i+1)*24) &&
                     ((int'(q_req_head)+1)*int'(q_req_dk)>i*24)))
                    $fatal(1,"Q_READ_MASK");
            end
        end
        if (!q_pending_ready && |q_read_en) $fatal(1,"Q_READ_STALL");
    end
    final $display("Q_BANK_READS req=%0d enabled=%0d old=%0d",checked_q_requests,checked_q_banks,checked_q_requests*8);
`endif
    genvar operand_bank_g;
    generate
        for (operand_bank_g = 0; operand_bank_g < Q_TILES;
             operand_bank_g = operand_bank_g + 1) begin : g_q_bank
            assign q_bank_wr_en[operand_bank_g] = commit_valid_q &&
                (mode_q == MODE_Q) &&
                (commit_tile_q == 6'(operand_bank_g));
            v5_p24_attention_operand_sdp_bank #(
                .DATA_W(PE_COUNT*3),
                // 72 x 512 is one RAMB36-class geometry.  Folding the context
                // bit into the address doubles logical residency without
                // increasing the expected eight physical Q banks.
                .DEPTH(1 << (POS_W+1)),
                .ADDR_W(POS_W+1)
            ) u_q_bank (
                .clk(clk),
                .wr_en(q_bank_wr_en[operand_bank_g]),
                .wr_addr({commit_context_q, commit_position_q}),
                .wr_data(commit_spike_q),
                .rd_en(q_read_en[operand_bank_g]),
                .rd_addr({q_req_context_slot, q_req_position}),
                .rd_data(q_bank_rd_q[operand_bank_g])
            );
        end

        for (operand_bank_g = 0; operand_bank_g < A;
             operand_bank_g = operand_bank_g + 1) begin : g_k_bank
            assign k_bank_wr_en[operand_bank_g] =
                flush_engine_active && (flush_mode_q == MODE_K) &&
                (flush_channel[LOG_A-1:0] == LOG_A'(operand_bank_g));
            v5_p24_attention_operand_sdp_bank #(
                .DATA_W(72),
                .DEPTH(K_BANK_DEPTH),
                .ADDR_W(9),
                .USE_LUTRAM((A > 4) && (operand_bank_g >= 6))
            ) u_k_bank_lo (
                .clk(clk),
                .wr_en(k_bank_wr_en[operand_bank_g]),
                .wr_addr(flush_k_row),
                .wr_data(flush_head_k_q[71:0]),
                .rd_en(k_req_fire),
                .rd_addr(k_read_row),
                .rd_data(k_bank_rd_lo_q[operand_bank_g])
            );
            v5_p24_attention_operand_sdp_bank #(
                .DATA_W(24),
                .DEPTH(K_BANK_DEPTH),
                .ADDR_W(9),
                .USE_LUTRAM(A > 4)
            ) u_k_bank_hi (
                .clk(clk),
                .wr_en(k_bank_wr_en[operand_bank_g]),
                .wr_addr(flush_k_row),
                .wr_data(flush_head_k_q[95:72]),
                .rd_en(k_req_fire),
                .rd_addr(k_read_row),
                .rd_data(k_bank_rd_hi_q[operand_bank_g])
            );
            assign k_bank_rd_q[operand_bank_g] = {
                k_bank_rd_hi_q[operand_bank_g],
                k_bank_rd_lo_q[operand_bank_g]
            };
        end
    endgenerate

    // Q assembly is predecoded from the registered request.  The following
    // result is captured into the elastic response register, so no BRAM data
    // output or dynamic bank-select cone reaches an interface port directly.
    always_comb begin
        q_assembled_data_comb = '0;
        q_assembled_lane_valid_comb =
            low_mask({1'b0, q_pending_dk_q});
        if (q_pending_dk_q == 5'd24) begin
            unique case (q_pending_head_q)
                3'd0: q_assembled_data_comb = q_bank_rd_q[0];
                3'd1: q_assembled_data_comb = q_bank_rd_q[1];
                3'd2: q_assembled_data_comb = q_bank_rd_q[2];
                3'd3: q_assembled_data_comb = q_bank_rd_q[3];
                3'd4: q_assembled_data_comb = q_bank_rd_q[4];
                3'd5: q_assembled_data_comb = q_bank_rd_q[5];
                3'd6: q_assembled_data_comb = q_bank_rd_q[6];
                3'd7: q_assembled_data_comb = q_bank_rd_q[7];
                default: q_assembled_data_comb = '0;
            endcase
        end else if (q_pending_dk_q == 5'd16) begin
            unique case (q_pending_head_q)
                3'd0: q_assembled_data_comb[47:0] =
                    q_bank_rd_q[0][47:0];
                3'd1: q_assembled_data_comb[47:0] =
                    {q_bank_rd_q[1][23:0], q_bank_rd_q[0][71:48]};
                3'd2: q_assembled_data_comb[47:0] =
                    q_bank_rd_q[1][71:24];
                3'd3: q_assembled_data_comb[47:0] =
                    q_bank_rd_q[2][47:0];
                3'd4: q_assembled_data_comb[47:0] =
                    {q_bank_rd_q[3][23:0], q_bank_rd_q[2][71:48]};
                3'd5: q_assembled_data_comb[47:0] =
                    q_bank_rd_q[3][71:24];
                3'd6: q_assembled_data_comb[47:0] =
                    q_bank_rd_q[4][47:0];
                3'd7: q_assembled_data_comb[47:0] =
                    {q_bank_rd_q[5][23:0], q_bank_rd_q[4][71:48]};
                default: q_assembled_data_comb[47:0] = '0;
            endcase
        end else begin
            q_assembled_lane_valid_comb = '0;
        end
    end

    // The frozen K/V group payload and its drain metadata are guarded by
    // flush_active_q.  A global clear removes that visibility token, and the
    // next accepted load reinitializes the work/cursor state before any new
    // group can become active.  Keep the wide flush payload registers out of
    // both hard-reset and global-clear domains; only their independently
    // reset occupancy/metadata controls are architectural.
    // The ordering of the three independent update clauses matches their
    // former ordering in the main sequential process.
    always_ff @(posedge clk) begin : p_flush_payload_and_metadata
        // flush_data_q is payload guarded exclusively by flush_active_q.
        // Capture it on the same accepted boundary edge irrespective of a
        // coincident reset; reset/clear removes the active/control token, so
        // such an edge can never expose stale or newly captured payload.  By
        // keeping this write outside the reset branch, the board soft-reset
        // pulse no longer reaches the 24x96-bit payload bank.
        if (commit_valid_q && !commit_fault_q &&
            !commit_boundary_wait && (mode_q != MODE_Q) &&
            commit_boundary_q) begin
            for (flush_lane_i = 0; flush_lane_i < PE_COUNT;
                 flush_lane_i = flush_lane_i + 1) begin
                flush_data_q[flush_lane_i] <=
                    group_work_q[flush_lane_i];
                flush_data_q[flush_lane_i][
                    commit_position_q[4:0]*3 +: 3] <=
                    commit_spike_q[flush_lane_i*3 +: 3];
            end
            flush_head_k_q <= group_work_q[0];
            flush_head_k_q[commit_position_q[4:0]*3 +: 3] <=
                commit_spike_q[2:0];
            flush_head_v_q <= group_work_q[0];
            flush_head_v_q[commit_position_q[4:0]*3 +: 3] <=
                commit_spike_q[2:0];
        end else if (flush_engine_active &&
                     (flush_cursor_q != flush_count_q - 1'b1)) begin
            flush_head_k_q <= flush_data_q[flush_cursor_q + 1'b1];
            flush_head_v_q <= flush_data_q[flush_cursor_q + 1'b1];
        end

        if (!rst_n) begin
            load_begin_init_replica_q <= '0;
            flush_cursor_q <= '0;
            flush_support_cursor_q <= '0;
            flush_count_q <= '0;
            flush_output_base_q <= '0;
            flush_group_q <= '0;
            flush_mode_q <= '0;
            for (flush_lane_i = 0; flush_lane_i < PE_COUNT;
                 flush_lane_i = flush_lane_i + 1) begin
                group_work_q[flush_lane_i] <= '0;
            end
        end else begin
            load_begin_init_replica_q <=
                {(PE_COUNT + 1){load_begin_accept}};

            if (load_begin_init_replica_q[PE_COUNT]) begin
                flush_cursor_q <= '0;
                flush_support_cursor_q <= '0;
                flush_count_q <= '0;
            end
            for (flush_lane_i = 0; flush_lane_i < PE_COUNT;
                 flush_lane_i = flush_lane_i + 1)
                if (load_begin_init_replica_q[flush_lane_i])
                    group_work_q[flush_lane_i] <= '0;

            if (commit_valid_q && !commit_fault_q &&
                !commit_boundary_wait) begin
                if ((mode_q != MODE_Q) && commit_boundary_q) begin
                    for (flush_lane_i = 0; flush_lane_i < PE_COUNT;
                         flush_lane_i = flush_lane_i + 1) begin
                        group_work_q[flush_lane_i] <= '0;
                    end
                    flush_cursor_q <= '0;
                    flush_support_cursor_q <= '0;
                    flush_count_q <= commit_active_outputs_q;
                    flush_output_base_q <= commit_output_base_q;
                    flush_group_q <= commit_position_q >> 5;
                    flush_mode_q <= mode_q;
                end else if (mode_q != MODE_Q) begin
                    for (flush_lane_i = 0; flush_lane_i < PE_COUNT;
                         flush_lane_i = flush_lane_i + 1)
                        if (commit_pe_mask_q[flush_lane_i])
                            group_work_q[flush_lane_i][
                                commit_position_q[4:0]*3 +: 3] <=
                                commit_spike_q[flush_lane_i*3 +: 3];
                end
            end

            if (flush_engine_active &&
                (flush_cursor_q != flush_count_q - 1'b1)) begin
                flush_cursor_q <= flush_cursor_q + 1'b1;
                flush_support_cursor_q <= flush_support_cursor_q + 1'b1;
            end
        end
    end

    always_comb begin
        state_oh_d = state_oh_q;
        if (clear) begin
            state_oh_d = OH_IDLE;
        end else begin
            if (q_req_valid && !q_req_metadata_ok)
                state_oh_d = OH_FAULT;
            if (load_begin_valid && load_begin_ready)
                state_oh_d = OH_BEGIN;
            if (state_oh_q[B_BEGIN])
                state_oh_d = begin_geometry_ok_q ? OH_LOAD : OH_FAULT;
            if (commit_valid_q) begin
                if (commit_fault_q) begin
                    state_oh_d = OH_FAULT;
                end else if (!commit_boundary_wait) begin
                    if ((mode_q != MODE_Q) && commit_boundary_q &&
                        (ENABLE_LIFETIME_RESIDENT_COSCHED == 0))
                        state_oh_d = OH_FLUSH;
                    if (commit_final_q && (mode_q == MODE_Q) &&
                        ((q_commit_complete_q |
                          (commit_context_q ? 2'b10 : 2'b01)) == 2'b11))
                        state_oh_d = OH_IDLE;
                end
            end
            if (flush_engine_active &&
                (flush_cursor_q == flush_count_q - 1'b1)) begin
                if (all_batches_accepted_q)
                    state_oh_d = OH_IDLE;
                else if (ENABLE_LIFETIME_RESIDENT_COSCHED == 0)
                    state_oh_d = OH_LOAD;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state_oh_q <= OH_IDLE;
            state_is_begin_pub_q <= 1'b0;
        end else begin
            state_oh_q <= state_oh_d;
            state_is_begin_pub_q <= state_oh_d[B_BEGIN];
        end
    end

    always_ff @(posedge clk) begin
        load_done <= 1'b0;

        if (!rst_n || clear) begin
            fault_q <= 1'b0;
            q_sealed_q <= 2'b00;
            load_context_mask_q <= 2'b00;
            load_generation_q <= '0;
            k_valid_q <= 1'b0;
            v_valid_q <= 1'b0;
            k_channels_q <= '0;
            v_channels_q <= '0;
            for (context_i = 0; context_i < 2;
                 context_i = context_i + 1) begin
                q_context_channels_q[context_i] <= '0;
                q_context_dk_q[context_i] <= '0;
                q_context_generation_q[context_i] <= '0;
                q_accept_tile_q[context_i] <= '0;
                q_accept_position_q[context_i] <= '0;
            end
            mode_q <= '0;
            q_load_active_q <= 1'b0;
            channels_q <= '0;
            dk_q <= '0;
            dv_q <= '0;
            tile_count_q <= '0;
            expected_tile_q <= '0;
            expected_position_q <= '0;
            active_outputs_q <= '0;
            tail_is_eight_q <= 1'b0;
            all_batches_accepted_q <= 1'b0;

            ingress_wr_ptr_q <= 1'b0;
            ingress_rd_ptr_q <= 1'b0;
            ingress_count_q <= '0;
            accept_tile_q <= '0;
            accept_position_q <= '0;
            scalar_final_q <= 1'b0;
            q_final_q <= 2'b00;
            q_accept_complete_q <= 2'b00;
            accept_all_q <= 1'b0;
            batch_stage_valid_q <= 1'b0;
            batch_stage_context_q <= 1'b0;
            batch_stage_position_q <= '0;
            batch_stage_output_base_q <= '0;
            batch_stage_pe_mask_q <= '0;
            batch_stage_spike_q <= '0;
            commit_valid_q <= 1'b0;
            commit_fault_q <= 1'b0;
            commit_position_q <= '0;
            commit_output_base_q <= '0;
            commit_pe_mask_q <= '0;
            commit_spike_q <= '0;
            commit_tile_q <= '0;
            commit_active_outputs_q <= '0;
            commit_boundary_q <= 1'b0;
            commit_final_q <= 1'b0;
            commit_context_q <= 1'b0;
            q_commit_complete_q <= 2'b00;

            flush_active_q <= 1'b0;

            q_rsp_valid <= 1'b0;
            q_rsp_data <= '0;
            q_rsp_lane_valid <= '0;
            q_pending_q <= 1'b0;
            q_pending_head_q <= '0;
            q_pending_dk_q <= '0;
            k_rsp_valid <= 1'b0;
            k_rsp_data <= '0;
            k_pending_q <= 1'b0;
            v_rsp_valid <= 1'b0;
            v_rsp_data <= '0;
            v_pending_q <= 1'b0;
            v_rd_q <= '0;

            load_cycles <= '0;
            batches_accepted <= '0;
            batches_dequeued <= '0;
            batches_processed <= '0;
            scalars_accepted <= '0;
            packed_groups_written <= '0;
            load_backpressure_cycles <= '0;
            background_flush_cycles <= '0;
            flush_accept_overlap_cycles <= '0;
            flush_dequeue_overlap_cycles <= '0;
            flush_true_commit_overlap_cycles <= '0;
            flush_overlap_cycles <= '0;
            flush_boundary_wait_cycles <= '0;
            flush_boundary_conflict_episodes <= '0;
            flush_boundary_conflict_resolutions <= '0;
            flush_boundary_conflict_progress_cycles <= '0;
            flush_boundary_conflict_unsafe_events <= '0;
            final_flush_wait_cycles <= '0;
            flush_collision_attempts <= '0;
            boundary_conflict_prev_q <= 1'b0;
            q_rows_read <= '0;
            k_vector_reads <= '0;
            v_group_reads <= '0;
        end else begin
            // One-entry elastic transport.  Internal consumption may replace
            // the held token on the same edge; a final token deliberately
            // clears without replacement as qualified by load_batch_ready.
            unique case ({load_batch_accept, batch_fire})
                2'b10, 2'b11: begin
                    batch_stage_valid_q <= 1'b1;
                    batch_stage_context_q <= load_batch_context;
                    batch_stage_position_q <= load_batch_position;
                    batch_stage_output_base_q <= load_batch_output_base;
                    batch_stage_pe_mask_q <= load_batch_pe_mask;
                    batch_stage_spike_q <= load_batch_spike;
                end
                2'b01: batch_stage_valid_q <= 1'b0;
                default: batch_stage_valid_q <= batch_stage_valid_q;
            endcase

            // Elastic BRAM response boundaries.  A pending response may fill
            // an empty/still-consuming output slot while the next request is
            // accepted, preserving one request per cycle after warm-up.
            if (q_rsp_slot_ready) begin
                q_rsp_valid <= q_pending_q;
                if (q_pending_q) begin
                    q_rsp_data <= q_assembled_data_comb;
                    q_rsp_lane_valid <= q_assembled_lane_valid_comb;
                end
            end
            if (q_pending_ready) begin
                q_pending_q <= q_req_fire;
                if (q_req_fire) begin
                    q_pending_head_q <= q_req_head;
                    q_pending_dk_q <= q_req_dk;
                end
            end

            if (k_rsp_slot_ready) begin
                k_rsp_valid <= k_pending_q;
                if (k_pending_q)
                    for (integer bank=0;bank<A;bank++)
                        k_rsp_data[bank*96+:96] <= k_bank_rd_q[bank];
            end
            if (k_pending_ready)
                k_pending_q <= k_req_fire;

            if (v_rsp_slot_ready) begin
                v_rsp_valid <= v_pending_q;
                if (v_pending_q)
                    v_rsp_data <= v_rd_q;
            end
            if (v_pending_ready)
                v_pending_q <= v_req_fire;

            if (q_req_fire)
                q_rows_read <= q_rows_read + 64'd1;
            if (k_req_fire)
                k_vector_reads <= k_vector_reads + 64'd1;
            if (v_req_fire) begin
                v_rd_q <= v_group_mem[
                    (13'(v_req_channel) << 3) - 13'(v_req_channel) +
                    13'(v_req_group)];
                v_group_reads <= v_group_reads + 64'd1;
            end

            // Transport backpressure may hold a valid, correctly tagged
            // request.  Metadata errors are different: stale generation,
            // unsealed context, bad geometry, or unknown context fail closed.
            if (q_req_valid && !q_req_metadata_ok) begin
                fault_q <= 1'b1;
                q_pending_q <= 1'b0;
                q_rsp_valid <= 1'b0;
            end

            // READY/VALID is a held-valid endpoint: transport stalls are not
            // protocol faults.  Geometry is sampled and rejected only on an
            // actual handshake, so an upstream timing register may hold VALID
            // while this store drains a response or returns to IDLE.
            if (state_oh_q[B_BEGIN]) begin
                if (!begin_geometry_ok_q) begin
                    fault_q <= 1'b1;
                end else begin
                    // Withdraw only the target publication while its next Q
                    // image is being written.  For a count=1 suffix update,
                    // the peer context remains sealed throughout; count=2
                    // starts with both contexts unsealed by contract.
                    if (begin_mode_q == MODE_Q)
                        q_sealed_q <= q_sealed_q & ~begin_context_mask_q;
                    mode_q <= begin_mode_q;
                    q_load_active_q <= (begin_mode_q == MODE_Q);
                    channels_q <= begin_channels_q;
                    dk_q <= begin_dk_q;
                    dv_q <= begin_dv_q;
                    load_context_mask_q <= begin_context_mask_q;
                    load_generation_q <= begin_generation_q;
                    tile_count_q <= begin_tile_count_q;
                    expected_tile_q <= '0;
                    expected_position_q <= '0;
                    active_outputs_q <= outputs_for_tile(begin_channels_q, 0);
                    tail_is_eight_q <= (begin_channels_q == 10'd128) ||
                                       (begin_channels_q == 10'd512);
                    all_batches_accepted_q <= 1'b0;

                    ingress_wr_ptr_q <= 1'b0;
                    ingress_rd_ptr_q <= 1'b0;
                    ingress_count_q <= '0;
                    accept_tile_q <= '0;
                    accept_position_q <= '0;
                    scalar_final_q <= (begin_tile_count_q == 6'd1) &&
                                      (POSITIONS == 1);
                    q_final_q <= {2{(begin_tile_count_q == 6'd1) &&
                                    (POSITIONS == 1)}};
                    q_accept_complete_q <= ~begin_context_mask_q;
                    q_commit_complete_q <= ~begin_context_mask_q;
                    for (context_i = 0; context_i < 2;
                         context_i = context_i + 1) begin
                        q_accept_tile_q[context_i] <= '0;
                        q_accept_position_q[context_i] <= '0;
                    end
                    accept_all_q <= 1'b0;
                    commit_valid_q <= 1'b0;
                    // Fault is owned by the commit-valid token. An admitted
                    // load has no queued commit; its first ingress-pop captures
                    // fresh validation metadata. Resetting this inactive bit
                    // here feeds the long load-begin READY cone into its R pin.
                    // Hard reset/global clear still initialize the bit above.


                    flush_active_q <= 1'b0;
                    if (begin_mode_q == MODE_K)
                        k_valid_q <= 1'b0;
                    else
                        v_valid_q <= 1'b0;
                    load_cycles <= '0;
                    batches_accepted <= '0;
                    batches_dequeued <= '0;
                    batches_processed <= '0;
                    scalars_accepted <= '0;
                    packed_groups_written <= '0;
                    load_backpressure_cycles <= '0;
                    background_flush_cycles <= '0;
                    flush_accept_overlap_cycles <= '0;
                    flush_dequeue_overlap_cycles <= '0;
                    flush_true_commit_overlap_cycles <= '0;
                    flush_overlap_cycles <= '0;
                    flush_boundary_wait_cycles <= '0;
                    flush_boundary_conflict_episodes <= '0;
                    flush_boundary_conflict_resolutions <= '0;
                    flush_boundary_conflict_progress_cycles <= '0;
                    flush_boundary_conflict_unsafe_events <= '0;
                    final_flush_wait_cycles <= '0;
                    flush_collision_attempts <= '0;
                    boundary_conflict_prev_q <= 1'b0;
                end
            end

            if (load_busy && !state_oh_q[B_BEGIN])
                load_cycles <= load_cycles + 64'd1;
            if (load_batch_valid && !load_batch_ready &&
                !state_oh_q[B_IDLE] && !state_oh_q[B_BEGIN])
                load_backpressure_cycles <=
                    load_backpressure_cycles + 64'd1;
            if (ENABLE_LIFETIME_RESIDENT_COSCHED != 0) begin
                boundary_conflict_prev_q <= boundary_conflict;
                if (flush_work_commit)
                    background_flush_cycles <=
                        background_flush_cycles + 64'd1;
                if (flush_accept_overlap)
                    flush_accept_overlap_cycles <=
                        flush_accept_overlap_cycles + 64'd1;
                if (flush_dequeue_overlap)
                    flush_dequeue_overlap_cycles <=
                        flush_dequeue_overlap_cycles + 64'd1;
                if (flush_true_commit_overlap) begin
                    flush_true_commit_overlap_cycles <=
                        flush_true_commit_overlap_cycles + 64'd1;
                    flush_overlap_cycles <= flush_overlap_cycles + 64'd1;
                end
                if (boundary_conflict) begin
                    flush_boundary_wait_cycles <=
                        flush_boundary_wait_cycles + 64'd1;
                    if (flush_work_commit)
                        flush_boundary_conflict_progress_cycles <=
                            flush_boundary_conflict_progress_cycles + 64'd1;
                end
                if (boundary_conflict && !boundary_conflict_prev_q)
                    flush_boundary_conflict_episodes <=
                        flush_boundary_conflict_episodes + 64'd1;
                if (!boundary_conflict && boundary_conflict_prev_q)
                    flush_boundary_conflict_resolutions <=
                        flush_boundary_conflict_resolutions + 64'd1;
                if (boundary_conflict_unsafe || kv_read_write_collision) begin
                    flush_boundary_conflict_unsafe_events <=
                        flush_boundary_conflict_unsafe_events + 64'd1;
                    flush_collision_attempts <=
                        flush_collision_attempts + 64'd1;
                end
                if (all_batches_accepted_q && flush_active_q)
                    final_flush_wait_cycles <=
                        final_flush_wait_cycles + 64'd1;
            end

            // The Q cursor update is intentionally outside the generic
            // ingress_push clause.  q_accept_fire is cycle-identical for an
            // active Q load (asserted below), but its specialized capacity
            // cone has no mode_q/batch_expected_* readback for synthesis to
            // retain on these cursor endpoints.
            if (q_accept_step[0]) begin
                q_accept_tile_q[0] <= q_accept_tile_next[0];
                q_accept_position_q[0] <= q_accept_position_next[0];
                q_final_q[0] <=
                    (q_accept_tile_next[0] == tile_count_q - 1'b1) &&
                    (q_accept_position_next[0] == POSITIONS - 1);
            end
            if (q_accept_step[1]) begin
                q_accept_tile_q[1] <= q_accept_tile_next[1];
                q_accept_position_q[1] <= q_accept_position_next[1];
                q_final_q[1] <=
                    (q_accept_tile_next[1] == tile_count_q - 1'b1) &&
                    (q_accept_position_next[1] == POSITIONS - 1);
            end

            // Acceptance only consumes FIFO credit.  All expensive checks are
            // sampled into ingress_fault_mem and acted on by the commit stage.
            if (ingress_push) begin
                ingress_position_mem[ingress_wr_ptr_q] <=
                    batch_stage_position_q;
                ingress_output_base_mem[ingress_wr_ptr_q] <=
                    batch_stage_output_base_q;
                ingress_pe_mask_mem[ingress_wr_ptr_q] <=
                    batch_stage_pe_mask_q;
                ingress_spike_mem[ingress_wr_ptr_q] <=
                    batch_stage_spike_q;
                ingress_tile_mem[ingress_wr_ptr_q] <= batch_expected_tile;
                ingress_active_outputs_mem[ingress_wr_ptr_q] <=
                    expected_active_outputs;
                ingress_boundary_mem[ingress_wr_ptr_q] <=
                    token_group_boundary;
                ingress_final_mem[ingress_wr_ptr_q] <= final_batch;
                ingress_fault_mem[ingress_wr_ptr_q] <= !batch_metadata_ok;
                // A malformed/non-target record is never allowed to address a
                // different, already-sealed context.  It is redirected into
                // the active unsealed target before the delayed fault retires.
                ingress_context_mem[ingress_wr_ptr_q] <=
                    batch_context_targeted ? batch_stage_context_q :
                    (load_context_mask_q[0] ? 1'b0 : 1'b1);
                ingress_wr_ptr_q <= ~ingress_wr_ptr_q;

                batches_accepted <= batches_accepted + 64'd1;
                scalars_accepted <= scalars_accepted +
                                    expected_active_outputs;
                if (q_load_active_q) begin
                    // Acceptance capacity follows the local cursor terminal
                    // event, not the expensive metadata checker.  A malformed
                    // terminal record is still queued with commit_fault_q and
                    // can never seal/publish, but it also cannot admit an
                    // extra record behind the terminal slot.
                    q_accept_complete_q <= q_accept_complete_q |
                                           q_accept_terminal_event;
                    if ((q_accept_complete_q |
                         q_accept_terminal_event) == 2'b11)
                        accept_all_q <= 1'b1;
                end else if (mode_q != MODE_Q) begin
                    if (final_batch) begin
                        accept_all_q <= 1'b1;
                    end else if (accept_position_q == POSITIONS - 1) begin
                        accept_position_q <= '0;
                        accept_tile_q <= accept_tile_q + 1'b1;
                        scalar_final_q <=
                            ((accept_tile_q + 1'b1) == tile_count_q - 1'b1) &&
                            (POSITIONS == 1);
                    end else begin
                        accept_position_q <= accept_position_q + 1'b1;
                        scalar_final_q <=
                            (accept_tile_q == tile_count_q - 1'b1) &&
                            ((accept_position_q + 1'b1) == POSITIONS - 1);
                    end
                end
            end

            if (ingress_pop)
                batches_dequeued <= batches_dequeued + 64'd1;
            if (commit_process_fire)
                batches_processed <= batches_processed + 64'd1;

            if (commit_boundary_wait) begin
                // Hold the final four-token boundary (or any future short
                // group) until the previous frozen group has drained.  The
                // payload is neither overwritten nor retired while held.
                commit_valid_q <= commit_valid_q;
            end else if (ingress_pop) begin
                commit_valid_q <= 1'b1;
                commit_position_q <=
                    ingress_position_mem[ingress_rd_ptr_q];
                commit_output_base_q <=
                    ingress_output_base_mem[ingress_rd_ptr_q];
                commit_pe_mask_q <=
                    ingress_pe_mask_mem[ingress_rd_ptr_q];
                commit_spike_q <= ingress_spike_mem[ingress_rd_ptr_q];
                commit_tile_q <= ingress_tile_mem[ingress_rd_ptr_q];
                commit_active_outputs_q <=
                    ingress_active_outputs_mem[ingress_rd_ptr_q];
                commit_boundary_q <=
                    ingress_boundary_mem[ingress_rd_ptr_q];
                commit_final_q <= ingress_final_mem[ingress_rd_ptr_q];
                commit_fault_q <= ingress_fault_mem[ingress_rd_ptr_q];
                commit_context_q <= ingress_context_mem[ingress_rd_ptr_q];
                ingress_rd_ptr_q <= ~ingress_rd_ptr_q;
            end else begin
                commit_valid_q <= 1'b0;
            end

            unique case ({ingress_push, ingress_pop})
                2'b10: ingress_count_q <= ingress_count_q + 1'b1;
                2'b01: ingress_count_q <= ingress_count_q - 1'b1;
                default: begin end
            endcase

            // Registered commit stage.  Q RAM write enables are generated
            // only from this fixed bank/tile payload; validation merely
            // records a fault and is deliberately absent from the WE cone.
            if (commit_valid_q) begin
                if (commit_fault_q) begin
                    fault_q <= 1'b1;
                    flush_active_q <= 1'b0;
                end else if (commit_boundary_wait) begin
                    // The held commit is processed on the first cycle after
                    // flush_active_q clears.  No expected-position state or
                    // work buffer is advanced in this wait branch.
                end else begin
                    if ((mode_q != MODE_Q) && commit_boundary_q) begin
                        flush_active_q <= 1'b1;
                    end

                    if (commit_final_q) begin
                        if (mode_q == MODE_Q) begin
                            if (commit_context_q == 1'b0)
                                q_commit_complete_q[0] <= 1'b1;
                            else
                                q_commit_complete_q[1] <= 1'b1;
                            if ((q_commit_complete_q |
                                 (commit_context_q ? 2'b10 : 2'b01)) ==
                                2'b11) begin
                                all_batches_accepted_q <= 1'b1;
                                q_sealed_q <= q_sealed_q |
                                    load_context_mask_q;
                                for (context_i = 0; context_i < 2;
                                     context_i = context_i + 1)
                                    if (load_context_mask_q[context_i]) begin
                                        q_context_channels_q[context_i] <=
                                            channels_q;
                                        q_context_dk_q[context_i] <= dk_q;
                                        q_context_generation_q[context_i] <=
                                            load_generation_q;
                                    end
                                load_done <= 1'b1;
                            end
                        end else begin
                            all_batches_accepted_q <= 1'b1;
                        end
                    end else if (commit_position_q == POSITIONS - 1) begin
                        expected_position_q <= '0;
                        expected_tile_q <= commit_tile_q + 1'b1;
                        active_outputs_q <= outputs_for_tile(
                            channels_q, commit_tile_q + 1'b1);
                    end else begin
                        expected_position_q <= commit_position_q + 1'b1;
                        expected_tile_q <= commit_tile_q;
                        active_outputs_q <= commit_active_outputs_q;
                    end
                end
            end

            if (flush_engine_active) begin
                if (flush_mode_q == MODE_V)
                    v_group_mem[flush_v_row] <=
                        flush_head_v_q;
                if (ENABLE_JOINT_SUPPORT != 0) begin
                    if (flush_mode_q == MODE_K) begin
                        // The four aligned K channels are flushed in order.
                        // Channel zero initializes the joint bit and the next
                        // three channels OR their exact support into it.
                        if (flush_support_channel[LOG_A-1:0] == 0)
                            k_joint_support_mem[
                                flush_support_channel >> LOG_A][flush_group_q] <=
                                |flush_data_q[flush_support_cursor_q];
                        else
                            k_joint_support_mem[
                                flush_support_channel >> LOG_A][flush_group_q] <=
                                k_joint_support_mem[
                                    flush_support_channel >> LOG_A][flush_group_q] |
                                |flush_data_q[flush_support_cursor_q];
                    end
                    else if (flush_mode_q == MODE_V)
                        v_support_mem[flush_support_channel][flush_group_q] <=
                            |flush_data_q[flush_support_cursor_q];
                end
                packed_groups_written <= packed_groups_written + 64'd1;
                if (flush_cursor_q == flush_count_q - 1'b1) begin
                    flush_active_q <= 1'b0;
                    if (all_batches_accepted_q) begin
                        if (flush_mode_q == MODE_K) begin
                            k_valid_q <= 1'b1;
                            k_channels_q <= channels_q;
                        end else begin
                            v_valid_q <= 1'b1;
                            v_channels_q <= channels_q;
                        end
                        load_done <= 1'b1;
                    end
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    state_t ref_state_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            ref_state_q <= S_IDLE;
        end else begin
            if (q_req_valid && !q_req_metadata_ok)
                ref_state_q <= S_FAULT;
            if (load_begin_valid && load_begin_ready)
                ref_state_q <= S_BEGIN;
            if (ref_state_q == S_BEGIN)
                ref_state_q <= begin_geometry_ok_q ? S_LOAD : S_FAULT;
            if (commit_valid_q) begin
                if (commit_fault_q) begin
                    ref_state_q <= S_FAULT;
                end else if (!commit_boundary_wait) begin
                    if ((mode_q != MODE_Q) && commit_boundary_q &&
                        (ENABLE_LIFETIME_RESIDENT_COSCHED == 0))
                        ref_state_q <= S_FLUSH;
                    if (commit_final_q && (mode_q == MODE_Q) &&
                        ((q_commit_complete_q |
                          (commit_context_q ? 2'b10 : 2'b01)) == 2'b11))
                        ref_state_q <= S_IDLE;
                end
            end
            if (flush_engine_active &&
                (flush_cursor_q == flush_count_q - 1'b1)) begin
                if (all_batches_accepted_q)
                    ref_state_q <= S_IDLE;
                else if (ENABLE_LIFETIME_RESIDENT_COSCHED == 0)
                    ref_state_q <= S_LOAD;
            end
            if (!$onehot(state_oh_q) || (state_q !== ref_state_q))
                $fatal(1, "P24_ATTN_OPERAND_STORE_ONEHOT_FSM_DRIFT");
            if (visible_q_sealed !==
                (q_sealed_q & ~((begin_owned && begin_mode_q == MODE_Q) ?
                                begin_context_mask_q : 2'b00)))
                $fatal(1, "P24_ATTN_OPERAND_STORE_VISIBLE_Q_DRIFT");
        end
    end
    // synthesis translate_on
    assert property (@(posedge clk) disable iff (!rst_n || clear)
        (state_q == S_BEGIN) |-> (!load_begin_ready && !load_batch_ready &&
        !q_req_ready && !k_req_ready && !v_req_ready && !ingress_pop &&
        !commit_process_fire && !flush_engine_active))
        else $fatal(1, "P24_ATTN_PENDING_COMMAND_NOT_ISOLATED");
    assert property (@(posedge clk) disable iff (!rst_n || clear)
        (state_q == S_BEGIN && begin_geometry_ok_q) |=>
        (clear || state_q == S_LOAD))
        else $fatal(1, "P24_ATTN_PENDING_COMMAND_NOT_INITIALIZED");

    // synthesis translate_off
    logic q_stalled_q;
    logic [PE_COUNT*3+PE_COUNT-1:0] q_held_q;
    logic k_stalled_q;
    logic [A*32*3-1:0] k_held_q;
    logic v_stalled_q;
    logic [32*3-1:0] v_held_q;
    logic k_valid_prev_q;
    logic v_valid_prev_q;
    logic boundary_conflict_prev_assert_q;
    logic [5:0] boundary_conflict_age_q;
    logic [POS_W-1:0] conflict_position_held_q;
    logic [CHANNEL_W-1:0] conflict_output_base_held_q;
    logic [PE_COUNT-1:0] conflict_pe_mask_held_q;
    logic [PE_COUNT*3-1:0] conflict_spike_held_q;
    logic [5:0] conflict_tile_held_q;
    logic [5:0] conflict_active_outputs_held_q;
    logic conflict_boundary_held_q;
    logic conflict_final_held_q;
    logic conflict_fault_held_q;
    logic [5:0] conflict_expected_tile_held_q;
    logic [POS_W-1:0] conflict_expected_position_held_q;
    logic [5:0] conflict_expected_outputs_held_q;
    logic [32*3-1:0] conflict_group_work_held_q [0:PE_COUNT-1];
    logic flush_active_prev_assert_q;
    logic [5:0] flush_cursor_prev_assert_q;
    logic [5:0] flush_count_held_q;
    logic [CHANNEL_W-1:0] flush_output_base_held_q;
    logic [2:0] flush_group_held_q;
    logic [1:0] flush_mode_held_q;
    logic [32*3-1:0] flush_data_held_q [0:PE_COUNT-1];
    // Verification-only fourth member of the LRCS flush partition.  A
    // production projection stream may contain legal gaps between committed
    // K/V batches.  The frozen flush buffer continues to drain during those
    // cycles even though there is no true commit, boundary hold, or final
    // publication wait to overlap.  Keeping this as a translate-off shadow
    // preserves complete accounting without synthesizing another 64-bit
    // telemetry counter into the already resource-constrained design.
    logic [63:0] flush_pipeline_gap_assert_q;
    logic flush_pipeline_gap_assert;
    logic [1:0] q_accept_step_prev_assert_q;
    logic [POS_W-1:0] q_accept_position_prev_assert_q [0:1];
    logic [5:0] q_accept_tile_prev_assert_q [0:1];
    logic [1:0] q_accept_final_prev_assert_q;
    integer assert_lane_i;
    integer assert_context_i;
    assign flush_pipeline_gap_assert = flush_work_commit &&
        !kv_work_commit_fire && !boundary_conflict &&
        !all_batches_accepted_q;
    initial begin
        if (((A != 4) && (A != 8)) || (PE_COUNT != 24) || (POSITIONS != 196) ||
            (MAX_QK_CHANNELS != 192) || (MAX_V_CHANNELS != 768) ||
            (TOKEN_GROUPS != 7) || (Q_TILES != 8) ||
            ((ENABLE_DECOUPLED_SUPPORT_QUERY != 0) &&
             (ENABLE_DECOUPLED_SUPPORT_QUERY != 1)))
            $fatal(1, "P24_ATTN_OPERAND_STORE_STATIC_CONTRACT");
    end
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            q_stalled_q <= 1'b0;
            k_stalled_q <= 1'b0;
            v_stalled_q <= 1'b0;
            k_valid_prev_q <= 1'b0;
            v_valid_prev_q <= 1'b0;
            boundary_conflict_prev_assert_q <= 1'b0;
            boundary_conflict_age_q <= '0;
            conflict_position_held_q <= '0;
            conflict_output_base_held_q <= '0;
            conflict_pe_mask_held_q <= '0;
            conflict_spike_held_q <= '0;
            conflict_tile_held_q <= '0;
            conflict_active_outputs_held_q <= '0;
            conflict_boundary_held_q <= 1'b0;
            conflict_final_held_q <= 1'b0;
            conflict_fault_held_q <= 1'b0;
            conflict_expected_tile_held_q <= '0;
            conflict_expected_position_held_q <= '0;
            conflict_expected_outputs_held_q <= '0;
            flush_active_prev_assert_q <= 1'b0;
            flush_cursor_prev_assert_q <= '0;
            flush_count_held_q <= '0;
            flush_output_base_held_q <= '0;
            flush_group_held_q <= '0;
            flush_mode_held_q <= '0;
            flush_pipeline_gap_assert_q <= '0;
            q_accept_step_prev_assert_q <= 2'b00;
            q_accept_final_prev_assert_q <= 2'b00;
            q_held_q <= '0;
            k_held_q <= '0;
            v_held_q <= '0;
            for (assert_lane_i = 0; assert_lane_i < PE_COUNT;
                 assert_lane_i = assert_lane_i + 1) begin
                conflict_group_work_held_q[assert_lane_i] <= '0;
                flush_data_held_q[assert_lane_i] <= '0;
            end
            for (assert_context_i = 0; assert_context_i < 2;
                 assert_context_i = assert_context_i + 1) begin
                q_accept_position_prev_assert_q[assert_context_i] <= '0;
                q_accept_tile_prev_assert_q[assert_context_i] <= '0;
            end
        end else begin
            if ((state_q == S_LOAD) &&
                (q_load_active_q !== (mode_q == MODE_Q)))
                $fatal(1, "P24_ATTN_Q_LOAD_TOKEN_MODE_MISMATCH");
            if (q_load_active_q &&
                (q_accept_fire !== ingress_push))
                $fatal(1, "P24_ATTN_Q_ACCEPT_LOCAL_FIRE_MISMATCH");
            if (batch_fire &&
                (expected_active_outputs !==
                 outputs_for_tile(channels_q, batch_expected_tile)))
                $fatal(1,
                    "P24_ATTN_ACCEPT_TAIL_GEOMETRY_MISMATCH");
            if (q_accept_step == 2'b11)
                $fatal(1, "P24_ATTN_Q_ACCEPT_CONTEXT_STEP_NOT_ONEHOT");
            for (assert_context_i = 0; assert_context_i < 2;
                 assert_context_i = assert_context_i + 1) begin
                if (q_accept_step_prev_assert_q[assert_context_i]) begin
                    if (q_accept_final_prev_assert_q[assert_context_i]) begin
                        if ((q_accept_position_q[assert_context_i] !==
                             q_accept_position_prev_assert_q[
                                 assert_context_i]) ||
                            (q_accept_tile_q[assert_context_i] !==
                             q_accept_tile_prev_assert_q[
                                 assert_context_i]))
                            $fatal(1,
                                "P24_ATTN_Q_ACCEPT_FINAL_CURSOR_MOVED ctx=%0d",
                                assert_context_i);
                    end else if (q_accept_position_prev_assert_q[
                                     assert_context_i] == POSITIONS - 1) begin
                        if ((q_accept_position_q[assert_context_i] !== '0) ||
                            (q_accept_tile_q[assert_context_i] !==
                             (q_accept_tile_prev_assert_q[
                                  assert_context_i] + 1'b1)))
                            $fatal(1,
                                "P24_ATTN_Q_ACCEPT_CURSOR_WRAP_MISMATCH ctx=%0d",
                                assert_context_i);
                    end else if (
                        (q_accept_position_q[assert_context_i] !==
                         (q_accept_position_prev_assert_q[
                              assert_context_i] + 1'b1)) ||
                        (q_accept_tile_q[assert_context_i] !==
                         q_accept_tile_prev_assert_q[assert_context_i])) begin
                        $fatal(1,
                            "P24_ATTN_Q_ACCEPT_CURSOR_STEP_MISMATCH ctx=%0d",
                            assert_context_i);
                    end

                    if ((q_accept_position_q[1-assert_context_i] !==
                         q_accept_position_prev_assert_q[
                             1-assert_context_i]) ||
                        (q_accept_tile_q[1-assert_context_i] !==
                         q_accept_tile_prev_assert_q[
                             1-assert_context_i]))
                        $fatal(1,
                            "P24_ATTN_Q_ACCEPT_CONTEXT_CROSSTALK ctx=%0d",
                            assert_context_i);
                end
            end

            if ((|load_begin_init_replica_q) &&
                (ingress_pop || commit_process_fire ||
                 flush_engine_active))
                $fatal(1,
                    "P24_ATTN_LOAD_BEGIN_INIT_OVERLAPPED_ACTIVE_WORK");
            if ((load_begin_init_replica_q != '0) &&
                (load_begin_init_replica_q != {(PE_COUNT + 1){1'b1}}))
                $fatal(1, "P24_ATTN_LOAD_BEGIN_INIT_REPLICA_MISMATCH");
            if (flush_support_cursor_q !== flush_cursor_q)
                $fatal(1, "P24_ATTN_FLUSH_SUPPORT_CURSOR_MISMATCH");
            if (load_begin_accept)
                flush_pipeline_gap_assert_q <= '0;
            else if ((ENABLE_LIFETIME_RESIDENT_COSCHED != 0) &&
                     flush_pipeline_gap_assert)
                flush_pipeline_gap_assert_q <=
                    flush_pipeline_gap_assert_q + 64'd1;
            if (q_stalled_q &&
                ({q_rsp_data, q_rsp_lane_valid} !== q_held_q))
                $fatal(1, "P24_ATTN_Q_STALL_UNSTABLE");
            if (k_stalled_q && (k_rsp_data !== k_held_q))
                $fatal(1, "P24_ATTN_K_STALL_UNSTABLE");
            if (v_stalled_q && (v_rsp_data !== v_held_q))
                $fatal(1, "P24_ATTN_V_STALL_UNSTABLE");
            if (ENABLE_LIFETIME_RESIDENT_COSCHED != 0) begin
                if (state_q == S_FLUSH)
                    $fatal(1, "P24_ATTN_LRCS_ENTERED_BLOCKING_FLUSH");
                if (flush_start && flush_active_q)
                    $fatal(1, "P24_ATTN_LRCS_FLUSH_BUFFER_COLLISION");
                if (flush_active_q &&
                    ((flush_count_q == 0) || (flush_count_q > PE_COUNT)))
                    $fatal(1, "P24_ATTN_LRCS_FLUSH_COUNT_RANGE");
                if ((mode_q == MODE_Q) &&
                    (flush_active_q || flush_engine_active || flush_start))
                    $fatal(1, "P24_ATTN_LRCS_Q_ENTERED_FLUSH");
                if (kv_read_write_collision)
                    $fatal(1, "P24_ATTN_LRCS_KV_READ_WRITE_COLLISION");
                if (boundary_conflict_unsafe)
                    $fatal(1, "P24_ATTN_LRCS_BOUNDARY_UNSAFE_ACTION");
                if (boundary_conflict && !flush_engine_active)
                    $fatal(1, "P24_ATTN_LRCS_CONFLICT_WITHOUT_PROGRESS");
                if (boundary_conflict &&
                    (boundary_conflict_age_q >= PE_COUNT))
                    $fatal(1, "P24_ATTN_LRCS_CONFLICT_EXCEEDED_PE_COUNT");

                // A boundary conflict is an intentional, bounded hold.  It
                // must not retire the commit, mutate its payload, advance the
                // logical assembler, or alter any group_work_q lane while the
                // older frozen group continues to drain.
                if (boundary_conflict_prev_assert_q) begin
                    if ((commit_position_q !== conflict_position_held_q) ||
                        (commit_output_base_q !==
                         conflict_output_base_held_q) ||
                        (commit_pe_mask_q !== conflict_pe_mask_held_q) ||
                        (commit_spike_q !== conflict_spike_held_q) ||
                        (commit_tile_q !== conflict_tile_held_q) ||
                        (commit_active_outputs_q !==
                         conflict_active_outputs_held_q) ||
                        (commit_boundary_q !== conflict_boundary_held_q) ||
                        (commit_final_q !== conflict_final_held_q) ||
                        (commit_fault_q !== conflict_fault_held_q) ||
                        (expected_tile_q !==
                         conflict_expected_tile_held_q) ||
                        (expected_position_q !==
                         conflict_expected_position_held_q) ||
                        (active_outputs_q !==
                         conflict_expected_outputs_held_q))
                        $fatal(1,
                            "P24_ATTN_LRCS_BOUNDARY_PAYLOAD_OR_STATE_MOVED");
                    for (assert_lane_i = 0; assert_lane_i < PE_COUNT;
                         assert_lane_i = assert_lane_i + 1)
                        if (group_work_q[assert_lane_i] !==
                            conflict_group_work_held_q[assert_lane_i])
                            $fatal(1,
                                "P24_ATTN_LRCS_BOUNDARY_GROUP_WORK_MOVED lane=%0d",
                                assert_lane_i);
                end

                // Once a frozen group is visible as active, all metadata and
                // packed payload lanes remain immutable.  Only the cursor may
                // advance, exactly once per cycle, until the last lane clears
                // the active flag.
                if (flush_active_prev_assert_q) begin
                    if ((flush_count_q !== flush_count_held_q) ||
                        (flush_output_base_q !==
                         flush_output_base_held_q) ||
                        (flush_group_q !== flush_group_held_q) ||
                        (flush_mode_q !== flush_mode_held_q))
                        $fatal(1, "P24_ATTN_LRCS_FLUSH_METADATA_MOVED");
                    for (assert_lane_i = 0; assert_lane_i < PE_COUNT;
                         assert_lane_i = assert_lane_i + 1)
                        if (flush_data_q[assert_lane_i] !==
                            flush_data_held_q[assert_lane_i])
                            $fatal(1,
                                "P24_ATTN_LRCS_FLUSH_DATA_MOVED lane=%0d",
                                assert_lane_i);
                    if (flush_active_q) begin
                        if (flush_cursor_q !==
                            (flush_cursor_prev_assert_q + 1'b1))
                            $fatal(1,
                                "P24_ATTN_LRCS_FLUSH_CURSOR_NO_PROGRESS");
                    end else if (flush_cursor_prev_assert_q !==
                                 (flush_count_held_q - 1'b1)) begin
                        $fatal(1, "P24_ATTN_LRCS_FLUSH_EARLY_CLEAR");
                    end
                end
                if (flush_engine_active &&
                    ((flush_head_k_q !== flush_data_q[flush_cursor_q]) ||
                     (flush_head_v_q !== flush_data_q[flush_cursor_q])))
                    $fatal(1, "P24_ATTN_FLUSH_HEAD_MISMATCH");
                if ((!k_valid_prev_q && k_valid_q) &&
                    (flush_active_q || !all_batches_accepted_q))
                    $fatal(1, "P24_ATTN_LRCS_K_EARLY_PUBLISH");
                if ((!v_valid_prev_q && v_valid_q) &&
                    (flush_active_q || !all_batches_accepted_q))
                    $fatal(1, "P24_ATTN_LRCS_V_EARLY_PUBLISH");
                if (load_done && (mode_q != MODE_Q) &&
                    (flush_active_q || (state_q != S_IDLE)))
                    $fatal(1, "P24_ATTN_LRCS_DONE_BEFORE_FINAL_FLUSH");
                if (load_done &&
                    ((batches_accepted != batches_dequeued) ||
                     (batches_accepted != batches_processed)))
                    $fatal(1,
                        "P24_ATTN_LRCS_ACCEPT_DEQUEUE_PROCESS_MISMATCH");
                if (load_done && (mode_q == MODE_Q) &&
                    ((background_flush_cycles != 0) ||
                     (flush_accept_overlap_cycles != 0) ||
                     (flush_dequeue_overlap_cycles != 0) ||
                     (flush_true_commit_overlap_cycles != 0) ||
                     (flush_pipeline_gap_assert_q != 0) ||
                     (flush_boundary_wait_cycles != 0) ||
                     (flush_boundary_conflict_episodes != 0) ||
                     (flush_boundary_conflict_resolutions != 0) ||
                     (flush_boundary_conflict_progress_cycles != 0) ||
                     (final_flush_wait_cycles != 0)))
                    $fatal(1, "P24_ATTN_LRCS_Q_FLUSH_TELEMETRY_NONZERO");
                if (load_done && (mode_q != MODE_Q) &&
                    ((background_flush_cycles != packed_groups_written) ||
                     (background_flush_cycles !=
                      flush_true_commit_overlap_cycles +
                      flush_pipeline_gap_assert_q +
                      flush_boundary_wait_cycles +
                      final_flush_wait_cycles) ||
                     (flush_boundary_wait_cycles !=
                      flush_boundary_conflict_progress_cycles) ||
                     (flush_boundary_conflict_episodes !=
                      flush_boundary_conflict_resolutions) ||
                     (flush_true_commit_overlap_cycles !=
                      flush_overlap_cycles) ||
                     (flush_boundary_conflict_unsafe_events != 0) ||
                     (flush_collision_attempts != 0)))
                    $fatal(1,
                        "P24_ATTN_LRCS_FLUSH_ACCOUNTING_GAP background=%0d packed=%0d true=%0d pipeline_gap=%0d boundary=%0d final=%0d episodes=%0d resolutions=%0d unsafe=%0d collisions=%0d",
                        background_flush_cycles, packed_groups_written,
                        flush_true_commit_overlap_cycles,
                        flush_pipeline_gap_assert_q,
                        flush_boundary_wait_cycles,
                        final_flush_wait_cycles,
                        flush_boundary_conflict_episodes,
                        flush_boundary_conflict_resolutions,
                        flush_boundary_conflict_unsafe_events,
                        flush_collision_attempts);
            end
            q_stalled_q <= q_rsp_valid && !q_rsp_ready;
            k_stalled_q <= k_rsp_valid && !k_rsp_ready;
            v_stalled_q <= v_rsp_valid && !v_rsp_ready;
            q_accept_step_prev_assert_q <= q_accept_step;
            q_accept_final_prev_assert_q <= q_accept_final;
            for (assert_context_i = 0; assert_context_i < 2;
                 assert_context_i = assert_context_i + 1) begin
                q_accept_position_prev_assert_q[assert_context_i] <=
                    q_accept_position_q[assert_context_i];
                q_accept_tile_prev_assert_q[assert_context_i] <=
                    q_accept_tile_q[assert_context_i];
            end
            k_valid_prev_q <= k_valid_q;
            v_valid_prev_q <= v_valid_q;
            boundary_conflict_prev_assert_q <= boundary_conflict;
            if (boundary_conflict)
                boundary_conflict_age_q <= boundary_conflict_age_q + 1'b1;
            else
                boundary_conflict_age_q <= '0;
            if (boundary_conflict) begin
                conflict_position_held_q <= commit_position_q;
                conflict_output_base_held_q <= commit_output_base_q;
                conflict_pe_mask_held_q <= commit_pe_mask_q;
                conflict_spike_held_q <= commit_spike_q;
                conflict_tile_held_q <= commit_tile_q;
                conflict_active_outputs_held_q <= commit_active_outputs_q;
                conflict_boundary_held_q <= commit_boundary_q;
                conflict_final_held_q <= commit_final_q;
                conflict_fault_held_q <= commit_fault_q;
                conflict_expected_tile_held_q <= expected_tile_q;
                conflict_expected_position_held_q <= expected_position_q;
                conflict_expected_outputs_held_q <= active_outputs_q;
                for (assert_lane_i = 0; assert_lane_i < PE_COUNT;
                     assert_lane_i = assert_lane_i + 1)
                    conflict_group_work_held_q[assert_lane_i] <=
                        group_work_q[assert_lane_i];
            end
            flush_active_prev_assert_q <= flush_active_q;
            flush_cursor_prev_assert_q <= flush_cursor_q;
            if (flush_active_q) begin
                flush_count_held_q <= flush_count_q;
                flush_output_base_held_q <= flush_output_base_q;
                flush_group_held_q <= flush_group_q;
                flush_mode_held_q <= flush_mode_q;
                for (assert_lane_i = 0; assert_lane_i < PE_COUNT;
                     assert_lane_i = assert_lane_i + 1)
                    flush_data_held_q[assert_lane_i] <=
                        flush_data_q[assert_lane_i];
            end
            if (q_rsp_valid && !q_rsp_ready)
                q_held_q <= {q_rsp_data, q_rsp_lane_valid};
            if (k_rsp_valid && !k_rsp_ready)
                k_held_q <= k_rsp_data;
            if (v_rsp_valid && !v_rsp_ready)
                v_held_q <= v_rsp_data;
            if ((state_q == S_LOAD) && !accept_all_q) begin
                if ((mode_q != MODE_Q) &&
                    (scalar_final_q !==
                     ((accept_tile_q == tile_count_q - 1'b1) &&
                      (accept_position_q == POSITIONS - 1))))
                    $fatal(1, "OPERAND_STORE_SCALAR_FINAL_Q_MISMATCH");
                if ((mode_q == MODE_Q) && !q_accept_complete_q[0] &&
                    (q_final_q[0] !==
                     ((q_accept_tile_q[0] == tile_count_q - 1'b1) &&
                      (q_accept_position_q[0] == POSITIONS - 1))))
                    $fatal(1, "OPERAND_STORE_Q0_FINAL_Q_MISMATCH");
                if ((mode_q == MODE_Q) && !q_accept_complete_q[1] &&
                    (q_final_q[1] !==
                     ((q_accept_tile_q[1] == tile_count_q - 1'b1) &&
                      (q_accept_position_q[1] == POSITIONS - 1))))
                    $fatal(1, "OPERAND_STORE_Q1_FINAL_Q_MISMATCH");
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
