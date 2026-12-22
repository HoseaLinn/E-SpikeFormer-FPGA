`timescale 1ns/1ps

// Ordered P24 accumulator/identity join and batch post-processing front end.
//
// A two-entry input queue accepts complete result batches from the local
// replay operator.  Residual batches atomically issue one ordered vector read
// to v5_p24_q6_identity_store; bypass batches issue no read and inject zero
// identity.  The queue head may enter the shared batch postprocessor only
// when its matching identity response is present.  Position/tile are checked
// in hardware before consumption, while a second metadata queue verifies that
// position/output-base/output-tile/tag/mask survive post-processing unchanged.
//
// clear cancels local/postprocess work and converts all already-issued
// identity requests into a drain count.  Stale ordered responses are consumed
// before new work is accepted, so a clear never leaves an unowned response.
// rst_n is expected to reset this module and the identity store together.
module v5_p24_result_identity_join #(
    parameter integer PE_COUNT = 24,
    parameter integer BW_ACC = 48,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_OUTPUTS = 1000,
    parameter integer TILE_TAG_W = 16,
    parameter integer IDENTITY_TILES = 8,
    parameter integer INPUT_FIFO_DEPTH = 2,
    parameter integer TRACK_FIFO_DEPTH = 8,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter integer OUTPUT_TILE_COUNT =
        (MAX_OUTPUTS + PE_COUNT - 1) / PE_COUNT,
    parameter integer OUTPUT_TILE_W =
        (OUTPUT_TILE_COUNT <= 1) ? 1 : $clog2(OUTPUT_TILE_COUNT),
    parameter integer IDENTITY_TILE_W =
        (IDENTITY_TILES <= 1) ? 1 : $clog2(IDENTITY_TILES),
    parameter bit USE_DEDICATED_JOIN_CLEAR = 1'b0,
    parameter bit ENABLE_R7_POSTPROCESS_HOLD = 1'b0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  tri0  clear_join_dedicated,

    // Directly compatible with v5_p24_local_replay_operator result batches.
    input  logic result_valid,
    output logic result_ready,
    input  logic [POS_W-1:0] result_position,
    input  logic [OUTPUT_W-1:0] result_output_base,
    input  logic [OUTPUT_TILE_W-1:0] result_output_tile,
    input  logic [TILE_TAG_W-1:0] result_tile_tag,
    input  logic [PE_COUNT-1:0] result_pe_mask,
    input  logic [PE_COUNT*BW_ACC-1:0] result_acc,
    input  logic [5:0] cfg_output_shift,
    input  logic cfg_residual_add,

    // Ordered vector-read connection to v5_p24_q6_identity_store.
    output logic identity_rd_req_valid,
    input  logic identity_rd_req_ready,
    output logic [POS_W-1:0] identity_rd_req_position,
    output logic [IDENTITY_TILE_W-1:0] identity_rd_req_tile,
    input  logic identity_rd_rsp_valid,
    output logic identity_rd_rsp_ready,
    input  logic [POS_W-1:0] identity_rd_rsp_position,
    input  logic [IDENTITY_TILE_W-1:0] identity_rd_rsp_tile,
    input  logic [PE_COUNT*16-1:0] identity_rd_rsp_q6,

    // Fully quantized P24/P16/P8 output batch.
    output logic out_valid,
    input  logic out_ready,
    output logic [PE_COUNT*32-1:0] out_value_q6,
    output logic [PE_COUNT*3-1:0] out_spike_q0,
    output logic [PE_COUNT-1:0] out_pe_mask,
    output logic [POS_W-1:0] out_position,
    output logic [OUTPUT_W-1:0] out_output_base,
    output logic [OUTPUT_TILE_W-1:0] out_output_tile,
    output logic [TILE_TAG_W-1:0] out_tile_tag,

    output logic fault,
    output logic quiescent,
    output logic [63:0] run_cycles,
    output logic [63:0] input_batches,
    output logic [63:0] identity_requests,
    output logic [63:0] identity_responses,
    output logic [63:0] bypass_batches,
    output logic [63:0] joined_batches,
    output logic [63:0] output_batches,
    output logic [63:0] join_wait_cycles,
    output logic [63:0] downstream_backpressure_cycles,
    output logic [63:0] dropped_identity_responses
);
    localparam integer INPUT_PTR_W =
        (INPUT_FIFO_DEPTH <= 1) ? 1 : $clog2(INPUT_FIFO_DEPTH);
    localparam integer INPUT_COUNT_W =
        (INPUT_FIFO_DEPTH <= 1) ? 1 : $clog2(INPUT_FIFO_DEPTH + 1);
    localparam integer TRACK_PTR_W =
        (TRACK_FIFO_DEPTH <= 1) ? 1 : $clog2(TRACK_FIFO_DEPTH);
    localparam integer TRACK_COUNT_W =
        (TRACK_FIFO_DEPTH <= 1) ? 1 : $clog2(TRACK_FIFO_DEPTH + 1);
    localparam integer ID_COUNT_W =
        (INPUT_FIFO_DEPTH + 1 <= 1) ? 1 :
        $clog2(INPUT_FIFO_DEPTH + 2);

    logic fault_q;
    logic clear_q;
    wire local_active_ok = rst_n && !(USE_DEDICATED_JOIN_CLEAR ? clear_join_dedicated : clear);
    logic [ID_COUNT_W-1:0] identity_outstanding_q;
    logic [ID_COUNT_W-1:0] drop_count_q;
    logic draining_stale;

    // Two independently written banks separate the postprocess FIFO from
    // the downstream router. A registered read pointer selects the owned head.
    // Empty-to-visible latency remains one cycle.
    // Two owned slots separate downstream READY from postprocess credit.
    // Occupancy one sustains II=1. A full queue admits no same-edge refill;
    // its first drain releases registered credit on the following cycle.
    logic [1:0] out_stage_count_q;
    logic out_stage_valid_q;
    localparam integer OUT_PAYLOAD_W = PE_COUNT*36 + POS_W + OUTPUT_W +
                                         OUTPUT_TILE_W + TILE_TAG_W;
    logic [OUT_PAYLOAD_W-1:0] out_bank0_payload_q;
    logic [OUT_PAYLOAD_W-1:0] out_bank1_payload_q;
    (* shreg_extract = "no", max_fanout = 64 *)
    logic out_write_bank_q;
    (* shreg_extract = "no", max_fanout = 64 *)
    logic out_read_bank_q;
    wire [OUT_PAYLOAD_W-1:0] out_incoming_payload;
    assign out_stage_valid_q = (out_stage_count_q != 0);
    logic [PE_COUNT*32-1:0] out_stage_value_q6;
    logic [PE_COUNT*3-1:0] out_stage_spike_q0;
    logic [PE_COUNT-1:0] out_stage_pe_mask;
    logic [POS_W-1:0] out_stage_position;
    logic [OUTPUT_W-1:0] out_stage_output_base;
    logic [OUTPUT_TILE_W-1:0] out_stage_output_tile;
    logic [TILE_TAG_W-1:0] out_stage_tile_tag;
    logic out_stage_drain;
    logic out_stage_capture;

    // Identity reads are issued through a metadata-only FIFO.  The result
    // payload may therefore be accepted into the local input queue without
    // sending its mask/base validation cone through the identity store and
    // back into the shared P24 result READY path.  The FIFO depth matches the
    // result queue, so every accepted residual batch has a reserved request
    // slot while bypass batches consume no request credit.
    logic [INPUT_COUNT_W-1:0] identity_req_count_q;
    logic [POS_W-1:0]
        identity_req_position_mem [0:INPUT_FIFO_DEPTH-1];
    logic [IDENTITY_TILE_W-1:0]
        identity_req_tile_mem [0:INPUT_FIFO_DEPTH-1];
    logic identity_req_space;
    logic identity_req_push;

    // The shallow input store is physically thousands of distributed-RAM
    // bits.  Replicate only its registered read/write address roots so each
    // copy stays near a bounded set of RAM slices; FIFO ordering and all
    // handshakes continue to use the same architectural pointer values.
    (* shreg_extract = "no", max_fanout = 64 *)
    logic [INPUT_PTR_W-1:0] input_wr_ptr_q;
    (* shreg_extract = "no", max_fanout = 64 *)
    logic [INPUT_PTR_W-1:0] input_rd_ptr_q;
    logic [INPUT_COUNT_W-1:0] input_count_q;
    logic [PE_COUNT*BW_ACC-1:0]
        entry_acc [0:INPUT_FIFO_DEPTH-1];
    logic [PE_COUNT-1:0]
        entry_mask [0:INPUT_FIFO_DEPTH-1];
    logic [POS_W-1:0]
        entry_position [0:INPUT_FIFO_DEPTH-1];
    logic [OUTPUT_W-1:0]
        entry_output_base [0:INPUT_FIFO_DEPTH-1];
    logic [OUTPUT_TILE_W-1:0]
        entry_output_tile [0:INPUT_FIFO_DEPTH-1];
    logic [IDENTITY_TILE_W-1:0]
        entry_identity_tile [0:INPUT_FIFO_DEPTH-1];
    logic [TILE_TAG_W-1:0]
        entry_tile_tag [0:INPUT_FIFO_DEPTH-1];
    logic [5:0] entry_output_shift [0:INPUT_FIFO_DEPTH-1];
    (* ram_style = "registers" *) logic entry_residual_add [0:INPUT_FIFO_DEPTH-1];
    (* ram_style = "registers", keep = "true", equivalent_register_removal = "no" *)
    logic entry_residual_add_ctrl [0:INPUT_FIFO_DEPTH-1];

    logic head_valid;
    logic [PE_COUNT*BW_ACC-1:0] head_acc;
    logic [PE_COUNT-1:0] head_mask;
    logic [POS_W-1:0] head_position;
    logic [OUTPUT_W-1:0] head_output_base;
    logic [OUTPUT_TILE_W-1:0] head_output_tile;
    logic [IDENTITY_TILE_W-1:0] head_identity_tile;
    logic [TILE_TAG_W-1:0] head_tile_tag;
    logic [5:0] head_output_shift;
    logic head_residual_add;
    logic head_residual_add_ctrl;

    logic [TRACK_PTR_W-1:0] track_wr_ptr_q;
    logic [TRACK_PTR_W-1:0] track_rd_ptr_q;
    logic [TRACK_COUNT_W-1:0] track_count_q;
    logic [PE_COUNT-1:0]
        track_mask [0:TRACK_FIFO_DEPTH-1];
    logic [POS_W-1:0]
        track_position [0:TRACK_FIFO_DEPTH-1];
    logic [OUTPUT_W-1:0]
        track_output_base [0:TRACK_FIFO_DEPTH-1];
    logic [OUTPUT_TILE_W-1:0]
        track_output_tile [0:TRACK_FIFO_DEPTH-1];
    logic [TILE_TAG_W-1:0]
        track_tile_tag [0:TRACK_FIFO_DEPTH-1];
    logic track_valid;

    logic input_contract_ok;
    logic result_mask_ok;
    logic result_base_aligned;
    logic result_identity_range_ok;
    logic [5:0] result_mask_count;
    logic [IDENTITY_TILE_W-1:0] result_identity_tile_calc;
    logic input_space;
    logic result_accept;
    logic input_fire;
    logic input_pop;
    logic identity_req_fire;
    logic identity_rsp_fire;
    logic identity_metadata_match;

    logic post_in_valid;
    logic post_in_ready;
    logic [PE_COUNT*16-1:0] post_in_identity_q6;
    logic post_out_valid;
    logic post_out_ready;
    logic [PE_COUNT*32-1:0] post_out_value_q6;
    logic [PE_COUNT*3-1:0] post_out_spike_q0;
    logic [PE_COUNT-1:0] post_out_mask;
    logic [POS_W-1:0] post_out_position;
    logic [OUTPUT_W-1:0] post_out_output_base;
    logic [TILE_TAG_W-1:0] post_out_tile_tag;
    logic track_space;
    logic track_push;
    logic track_pop;
    logic post_metadata_match;

    integer mask_i;
    integer identity_req_shift_i;

    function automatic [INPUT_PTR_W-1:0] input_next_ptr(
        input logic [INPUT_PTR_W-1:0] ptr
    );
        begin
            if (ptr == INPUT_PTR_W'(INPUT_FIFO_DEPTH - 1))
                input_next_ptr = '0;
            else
                input_next_ptr = ptr + 1'b1;
        end
    endfunction

    function automatic [TRACK_PTR_W-1:0] track_next_ptr(
        input logic [TRACK_PTR_W-1:0] ptr
    );
        begin
            if (ptr == TRACK_PTR_W'(TRACK_FIFO_DEPTH - 1))
                track_next_ptr = '0;
            else
                track_next_ptr = ptr + 1'b1;
        end
    endfunction

    always_comb begin
        result_mask_count = '0;
        result_mask_ok = (result_pe_mask != '0);
        for (mask_i = 0; mask_i < PE_COUNT; mask_i = mask_i + 1) begin
            result_mask_count = result_mask_count + result_pe_mask[mask_i];
            if ((mask_i != 0) && result_pe_mask[mask_i] &&
                !result_pe_mask[mask_i-1])
                result_mask_ok = 1'b0;
        end
        result_identity_tile_calc =
            IDENTITY_TILE_W'(result_output_tile);
        // PE_COUNT is frozen to 24.  The controller already knows the output
        // tile, so validate base=tile*24 with two shifts and one small add
        // instead of rebuilding a per-batch constant divider.
        result_base_aligned =
            (result_output_base == OUTPUT_W'(
                (OUTPUT_W'(result_output_tile) << 4) +
                (OUTPUT_W'(result_output_tile) << 3)));
        result_identity_range_ok = !cfg_residual_add ||
            (result_base_aligned &&
             (result_output_tile < IDENTITY_TILES));
        input_contract_ok =
            (result_position < POS_W'(MAX_POSITIONS)) &&
            result_mask_ok &&
            (({1'b0, result_output_base} + result_mask_count) <=
             MAX_OUTPUTS) &&
            ((cfg_output_shift == 6'd0) ||
             (cfg_output_shift == 6'd2)) &&
            result_identity_range_ok;
    end

    assign draining_stale = (drop_count_q != 0);
    assign head_valid = (input_count_q != 0);
    assign head_acc = entry_acc[input_rd_ptr_q];
    assign head_mask = entry_mask[input_rd_ptr_q];
    assign head_position = entry_position[input_rd_ptr_q];
    assign head_output_base = entry_output_base[input_rd_ptr_q];
    assign head_output_tile = entry_output_tile[input_rd_ptr_q];
    assign head_identity_tile = entry_identity_tile[input_rd_ptr_q];
    assign head_tile_tag = entry_tile_tag[input_rd_ptr_q];
    assign head_output_shift = entry_output_shift[input_rd_ptr_q];
    assign head_residual_add = entry_residual_add[input_rd_ptr_q];
    assign head_residual_add_ctrl = entry_residual_add_ctrl[input_rd_ptr_q];

    assign track_valid = (track_count_q != 0);
    assign post_metadata_match = track_valid &&
        (post_out_position == track_position[track_rd_ptr_q]) &&
        (post_out_output_base == track_output_base[track_rd_ptr_q]) &&
        (post_out_tile_tag == track_tile_tag[track_rd_ptr_q]) &&
        (post_out_mask == track_mask[track_rd_ptr_q]);

    // Consume by registered capacity. The complete metadata comparison
    // guards local capture/publication and still raises the sticky fault on
    // this edge; a malformed token is discarded without retiring its tracker.
    // It cannot drive the postprocess FIFO read-pointer/credit READY path.
    assign out_stage_drain = out_stage_valid_q && out_ready && !fault_q;
    assign out_stage_capture = post_out_valid && post_out_ready && post_metadata_match;
    assign track_pop = out_stage_capture;
    assign post_out_ready = (out_stage_count_q != 2) &&
        track_valid && !fault_q;
    // Registered credit only: do not feed the retiring output through the
    // postprocess and frame-store ready chain back into the input FIFO write
    // enable.  A full FIFO may insert one recovery bubble after a long stall;
    // the normal II=1 path never reaches this condition.
    assign track_space =
        (track_count_q < TRACK_COUNT_W'(TRACK_FIFO_DEPTH));
    assign identity_metadata_match =
        (identity_rd_rsp_position == head_position) &&
        (identity_rd_rsp_tile == head_identity_tile);

    assign post_in_valid = local_active_ok && !fault_q &&
        !draining_stale && head_valid && track_space &&
        (!head_residual_add_ctrl ||
         (identity_rd_rsp_valid && identity_metadata_match));
    assign post_in_identity_q6 = head_residual_add ?
        identity_rd_rsp_q6 : '0;
    assign input_pop = post_in_valid && post_in_ready;
    assign track_push = input_pop;

    assign input_space =
        (input_count_q < INPUT_COUNT_W'(INPUT_FIFO_DEPTH));
    assign identity_req_space =
        (identity_req_count_q < INPUT_COUNT_W'(INPUT_FIFO_DEPTH));
    assign identity_rd_req_valid = local_active_ok && !fault_q &&
        !draining_stale && (identity_req_count_q != 0);
    // Slot zero is always the registered queue head.  This removes the read-
    // pointer-indexed array mux from the identity request output path without
    // adding a bypass stage or changing request valid/fire timing.
    assign identity_rd_req_position = identity_req_position_mem[0];
    assign identity_rd_req_tile = identity_req_tile_mem[0];
    assign identity_req_fire = identity_rd_req_valid &&
                               identity_rd_req_ready;
    // READY depends only on registered queue credit and the layer-stable
    // residual mode.  Payload validation is deliberately absent from this
    // return path; an invalid presented batch is consumed, dropped locally,
    // and converted into the sticky registered fault below.
    assign result_ready = local_active_ok && !fault_q &&
        !draining_stale && input_space &&
        (!cfg_residual_add || identity_req_space);
    assign result_accept = result_valid && result_ready;
    // Queue occupancy is controlled only by the public handshake.  Contract
    // validation still raises fault_q on this same edge, which suppresses the
    // queued token before it can reach the postprocessor.  Keeping the
    // mask-count/base/range cone off input_fire prevents result payload bits
    // from driving every input/identity FIFO CE across the device.
    assign input_fire = result_accept;
    assign identity_req_push = input_fire && cfg_residual_add;

    always_comb begin
        if (clear || draining_stale)
            identity_rd_rsp_ready = 1'b1;
        else
            identity_rd_rsp_ready = rst_n && !fault_q && head_valid &&
                head_residual_add_ctrl && track_space && post_in_ready;
    end
    assign identity_rsp_fire = identity_rd_rsp_valid &&
                               identity_rd_rsp_ready;

    assign out_incoming_payload = {
        post_out_value_q6, post_out_spike_q0, post_out_mask,
        post_out_position, post_out_output_base,
        track_output_tile[track_rd_ptr_q], post_out_tile_tag
    };

    assign out_valid = out_stage_valid_q && !fault_q;
    assign out_value_q6 = out_stage_value_q6;
    assign out_spike_q0 = out_stage_spike_q0;
    assign out_pe_mask = out_stage_pe_mask;
    assign out_position = out_stage_position;
    assign out_output_base = out_stage_output_base;
    assign out_output_tile = out_stage_output_tile;
    assign out_tile_tag = out_stage_tile_tag;

    assign {out_stage_value_q6, out_stage_spike_q0, out_stage_pe_mask,
            out_stage_position, out_stage_output_base, out_stage_output_tile,
            out_stage_tile_tag} = out_read_bank_q ?
                out_bank1_payload_q : out_bank0_payload_q;

    // Only a free bank speculatively samples the next payload. Its enable
    // depends on registered ownership, never downstream READY. Publication
    // still requires the original validated capture; reset/clear discard all
    // ownership. Draining advances a small pointer instead of moving payload.
    always_ff @(posedge clk) begin
        if ((out_stage_count_q != 2) && !out_write_bank_q)
            out_bank0_payload_q <= out_incoming_payload;
        if ((out_stage_count_q != 2) && out_write_bank_q)
            out_bank1_payload_q <= out_incoming_payload;
    end
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            out_stage_count_q <= '0;
            out_write_bank_q <= 1'b0;
            out_read_bank_q <= 1'b0;
        end else begin
            if (out_stage_capture)
                out_write_bank_q <= !out_write_bank_q;
            if (out_stage_drain)
                out_read_bank_q <= !out_read_bank_q;
            unique case ({out_stage_capture, out_stage_drain})
                2'b10: out_stage_count_q <= out_stage_count_q + 1'b1;
                2'b01: out_stage_count_q <= out_stage_count_q - 1'b1;
                default: out_stage_count_q <= out_stage_count_q;
            endcase
        end
    end

    assign fault = fault_q;
    assign quiescent = !fault_q && !draining_stale &&
        (input_count_q == 0) && (track_count_q == 0) &&
        (identity_req_count_q == 0) &&
        (identity_outstanding_q == 0) && !post_out_valid &&
        !out_stage_valid_q;

    v5_p24_batch_result_postprocess #(
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .PE_COUNT(PE_COUNT),
        .BW_ACC(BW_ACC),
        .MAX_POSITIONS(MAX_POSITIONS),
        .MAX_OUTPUTS(MAX_OUTPUTS),
        .TILE_TAG_W(TILE_TAG_W),
        .OUTPUT_FIFO_DEPTH(TRACK_FIFO_DEPTH),
        .ENABLE_POST_BUFGCE(1'b1)
    ) u_postprocess (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear),
        .wake_hint(result_valid || head_valid || (identity_req_count_q != '0) || (identity_outstanding_q != '0)),
        .in_valid(post_in_valid),
        .in_ready(post_in_ready),
        .in_acc(head_acc),
        .in_pe_mask(head_mask),
        .in_position(head_position),
        .in_output_base(head_output_base),
        .in_tile_tag(head_tile_tag),
        .cfg_output_shift(head_output_shift),
        .cfg_residual_add(head_residual_add),
        .in_identity_q6(post_in_identity_q6),
        .out_valid(post_out_valid),
        .out_ready(post_out_ready),
        .out_value_q6(post_out_value_q6),
        .out_spike_q0(post_out_spike_q0),
        .out_pe_mask(post_out_mask),
        .out_position(post_out_position),
        .out_output_base(post_out_output_base),
        .out_tile_tag(post_out_tile_tag)
    );

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            fault_q <= 1'b0;
            clear_q <= 1'b0;
            identity_outstanding_q <= '0;
            drop_count_q <= '0;
            identity_req_count_q <= '0;
            input_wr_ptr_q <= '0;
            input_rd_ptr_q <= '0;
            input_count_q <= '0;
            track_wr_ptr_q <= '0;
            track_rd_ptr_q <= '0;
            track_count_q <= '0;
            run_cycles <= '0;
            input_batches <= '0;
            identity_requests <= '0;
            identity_responses <= '0;
            bypass_batches <= '0;
            joined_batches <= '0;
            output_batches <= '0;
            join_wait_cycles <= '0;
            downstream_backpressure_cycles <= '0;
            dropped_identity_responses <= '0;
        end else if (clear) begin
            fault_q <= 1'b0;
            clear_q <= 1'b1;
            input_wr_ptr_q <= '0;
            input_rd_ptr_q <= '0;
            input_count_q <= '0;
            identity_req_count_q <= '0;
            track_wr_ptr_q <= '0;
            track_rd_ptr_q <= '0;
            track_count_q <= '0;
            run_cycles <= '0;
            input_batches <= '0;
            identity_requests <= '0;
            identity_responses <= '0;
            bypass_batches <= '0;
            joined_batches <= '0;
            output_batches <= '0;
            join_wait_cycles <= '0;
            downstream_backpressure_cycles <= '0;
            dropped_identity_responses <= '0;
            identity_outstanding_q <= '0;
            if (!clear_q) begin
                if (identity_rsp_fire &&
                    (identity_outstanding_q != 0))
                    drop_count_q <= identity_outstanding_q - 1'b1;
                else
                    drop_count_q <= identity_outstanding_q;
            end else if (identity_rsp_fire && (drop_count_q != 0)) begin
                drop_count_q <= drop_count_q - 1'b1;
            end
        end else begin
            clear_q <= 1'b0;
            run_cycles <= run_cycles + 64'd1;

            if (draining_stale) begin
                if (identity_rsp_fire) begin
                    drop_count_q <= drop_count_q - 1'b1;
                    dropped_identity_responses <=
                        dropped_identity_responses + 64'd1;
                end
            end else begin
                unique case ({identity_req_fire,
                              identity_rsp_fire && head_residual_add})
                    2'b10: identity_outstanding_q <=
                        identity_outstanding_q + 1'b1;
                    2'b01: identity_outstanding_q <=
                        identity_outstanding_q - 1'b1;
                    default: identity_outstanding_q <=
                        identity_outstanding_q;
                endcase
            end

            // Fixed-head shift queue.  A firing request first retires slot 0
            // and shifts every surviving entry toward the head.  A concurrent
            // push is then written at old_count-1; because these nonblocking
            // assignments are in one procedural block, that tail write has
            // priority over the vacated-slot shift.  Push-only writes at
            // old_count.  Thus simultaneous push+fire preserves ordering and
            // count with no combinational output bypass.
            if (identity_req_fire) begin
                for (identity_req_shift_i = 0;
                     identity_req_shift_i < INPUT_FIFO_DEPTH - 1;
                     identity_req_shift_i = identity_req_shift_i + 1) begin
                    identity_req_position_mem[identity_req_shift_i] <=
                        identity_req_position_mem[identity_req_shift_i + 1];
                    identity_req_tile_mem[identity_req_shift_i] <=
                        identity_req_tile_mem[identity_req_shift_i + 1];
                end
            end
            if (identity_req_push) begin
                if (identity_req_fire) begin
                    identity_req_position_mem[identity_req_count_q - 1'b1] <=
                        result_position;
                    identity_req_tile_mem[identity_req_count_q - 1'b1] <=
                        result_identity_tile_calc;
                end else begin
                    identity_req_position_mem[identity_req_count_q] <=
                        result_position;
                    identity_req_tile_mem[identity_req_count_q] <=
                        result_identity_tile_calc;
                end
            end
            unique case ({identity_req_push, identity_req_fire})
                2'b10: identity_req_count_q <=
                    identity_req_count_q + 1'b1;
                2'b01: identity_req_count_q <=
                    identity_req_count_q - 1'b1;
                default: identity_req_count_q <= identity_req_count_q;
            endcase

            // Capture the wide payload on the public handshake.  Contract
            // validation only controls the small queue pointer/counter and
            // request token, not the 1152-bit accumulator register enables.
            // Invalid data is never made visible because input_count_q does
            // not advance and fault_q becomes sticky on the same edge.
            if (result_accept) begin
                entry_acc[input_wr_ptr_q] <= result_acc;
                entry_mask[input_wr_ptr_q] <= result_pe_mask;
                entry_position[input_wr_ptr_q] <= result_position;
                entry_output_base[input_wr_ptr_q] <= result_output_base;
                entry_output_tile[input_wr_ptr_q] <=
                    result_output_tile;
                entry_identity_tile[input_wr_ptr_q] <=
                    result_identity_tile_calc;
                entry_tile_tag[input_wr_ptr_q] <= result_tile_tag;
                entry_output_shift[input_wr_ptr_q] <= cfg_output_shift;
                entry_residual_add[input_wr_ptr_q] <= cfg_residual_add;
                entry_residual_add_ctrl[input_wr_ptr_q] <= cfg_residual_add;
            end
            if (input_fire) begin
                input_wr_ptr_q <= input_next_ptr(input_wr_ptr_q);
                input_batches <= input_batches + 64'd1;
                if (!cfg_residual_add)
                    bypass_batches <= bypass_batches + 64'd1;
            end
            if (identity_req_fire)
                identity_requests <= identity_requests + 64'd1;
            if (input_pop) begin
                input_rd_ptr_q <= input_next_ptr(input_rd_ptr_q);
                joined_batches <= joined_batches + 64'd1;
                if (head_residual_add)
                    identity_responses <= identity_responses + 64'd1;
            end
            unique case ({input_fire, input_pop})
                2'b10: input_count_q <= input_count_q + 1'b1;
                2'b01: input_count_q <= input_count_q - 1'b1;
                default: input_count_q <= input_count_q;
            endcase

            // Stage metadata into the free tail slot. A stalled head can
            // rewrite that slot without publishing an entry. The write
            // pointer advances only on the original accepted handshake.
            if (track_space && head_valid) begin
                track_mask[track_wr_ptr_q] <= head_mask;
                track_position[track_wr_ptr_q] <= head_position;
                track_output_base[track_wr_ptr_q] <= head_output_base;
                track_output_tile[track_wr_ptr_q] <= head_output_tile;
                track_tile_tag[track_wr_ptr_q] <= head_tile_tag;
            end
            if (track_push)
                track_wr_ptr_q <= track_next_ptr(track_wr_ptr_q);
`ifdef V5_SIM_ASSERTS
            if (track_space && head_valid && track_valid && track_wr_ptr_q == track_rd_ptr_q)
                $fatal(1,"TRACK_SPECULATIVE_OVERWRITE");
`endif
            if (track_pop)
                track_rd_ptr_q <= track_next_ptr(track_rd_ptr_q);
            if (out_stage_drain)
                output_batches <= output_batches + 64'd1;
            unique case ({track_push, track_pop})
                2'b10: track_count_q <= track_count_q + 1'b1;
                2'b01: track_count_q <= track_count_q - 1'b1;
                default: track_count_q <= track_count_q;
            endcase

            if (head_valid && !input_pop)
                join_wait_cycles <= join_wait_cycles + 64'd1;
            if (out_valid && !out_ready)
                downstream_backpressure_cycles <=
                    downstream_backpressure_cycles + 64'd1;

            if (result_valid && !input_contract_ok)
                fault_q <= 1'b1;
            if (!draining_stale && identity_rd_rsp_valid &&
                (identity_outstanding_q == 0))
                fault_q <= 1'b1;
            if (!draining_stale && head_valid && head_residual_add &&
                identity_rd_rsp_valid && !identity_metadata_match)
                fault_q <= 1'b1;
            if (post_out_valid &&
                (!track_valid || !post_metadata_match))
                fault_q <= 1'b1;
            if ((input_count_q > INPUT_FIFO_DEPTH) ||
                (track_count_q > TRACK_FIFO_DEPTH) ||
                (identity_req_count_q > INPUT_FIFO_DEPTH) ||
                (identity_outstanding_q > INPUT_FIFO_DEPTH))
                fault_q <= 1'b1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && !clear) begin
        if (out_stage_count_q > 2)
            $fatal(1, "JOIN_OUTPUT_CREDIT_OVERFLOW");
        if ((out_read_bank_q == out_write_bank_q) !=
            (out_stage_count_q != 1))
            $fatal(1, "JOIN_OUTPUT_RING_POINTER_OWNERSHIP");
        if ((out_stage_count_q == 2) && out_stage_capture)
            $fatal(1, "JOIN_OUTPUT_FULL_CAPTURE");
        if ((out_stage_count_q == 0) && out_stage_drain)
            $fatal(1, "JOIN_OUTPUT_EMPTY_DRAIN");
    end
    logic held_out_q;
    logic [PE_COUNT*32-1:0] held_value_q;
    logic [PE_COUNT*3-1:0] held_spike_q;
    logic [PE_COUNT-1:0] held_mask_q;
    logic [POS_W-1:0] held_position_q;
    logic [OUTPUT_W-1:0] held_base_q;
    logic [OUTPUT_TILE_W-1:0] held_output_tile_q;
    logic [TILE_TAG_W-1:0] held_tag_q;

    initial begin
        if ((PE_COUNT != 24) || (BW_ACC != 48) ||
            (INPUT_FIFO_DEPTH < 2) || (TRACK_FIFO_DEPTH < 8) ||
            (IDENTITY_TILES != 8))
            $fatal(1,
                "v5_p24_result_identity_join: frozen geometry mismatch");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            held_out_q <= 1'b0;
        end else begin
            if (held_out_q &&
                ((out_value_q6 !== held_value_q) ||
                 (out_spike_q0 !== held_spike_q) ||
                 (out_pe_mask !== held_mask_q) ||
                 (out_position !== held_position_q) ||
                 (out_output_base !== held_base_q) ||
                 (out_output_tile !== held_output_tile_q) ||
                 (out_tile_tag !== held_tag_q)))
                $fatal(1,
                    "v5_p24_result_identity_join: output changed under backpressure");
            if (USE_DEDICATED_JOIN_CLEAR && (clear_join_dedicated !== clear))
                $fatal(1, "JOIN_DEDICATED_CLEAR_DRIFT");
            held_out_q <= out_valid && !out_ready;
            if (out_valid && !out_ready) begin
                held_value_q <= out_value_q6;
                held_spike_q <= out_spike_q0;
                held_mask_q <= out_pe_mask;
                held_position_q <= out_position;
                held_base_q <= out_output_base;
                held_output_tile_q <= out_output_tile;
                held_tag_q <= out_tile_tag;
            end
        end
    end
    // synthesis translate_on
`endif

endmodule
