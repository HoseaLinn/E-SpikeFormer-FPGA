`timescale 1ns/1ps

// Atomic P24 batch router for the next activation epoch and optional identity.
//
// A batch is held until every enabled destination has accepted it.  Per-target
// sent bits make independently backpressured ready/valid channels atomic at
// batch granularity: a fast store can never receive a duplicate while the
// other store is stalled.  The one-entry holding register supports same-cycle
// retire/refill, so both stores can receive one complete batch per clock.
module v5_p24_batch_result_store_router #(
    parameter integer PE_COUNT = 24,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_OUTPUTS = 768,
    parameter integer IDENTITY_TILES = 8,
    parameter integer TILE_TAG_W = 16,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter integer TILE_COUNT =
        (MAX_OUTPUTS + PE_COUNT - 1) / PE_COUNT,
    parameter integer TILE_W =
        (TILE_COUNT <= 1) ? 1 : $clog2(TILE_COUNT),
    parameter integer IDENTITY_TILE_W =
        (IDENTITY_TILES <= 1) ? 1 : $clog2(IDENTITY_TILES)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic descriptor_valid,
    output logic descriptor_ready,
    input  logic [31:0] descriptor_expected_batches,
    input  logic descriptor_save_identity,
    output logic descriptor_busy,
    output logic descriptor_done,
    output logic quiescent,

    input  logic in_valid,
    output logic in_ready,
    input  logic [PE_COUNT*32-1:0] in_value_q6,
    input  logic [PE_COUNT*3-1:0] in_spike_q0,
    input  logic [PE_COUNT-1:0] in_pe_mask,
    input  logic [POS_W-1:0] in_position,
    input  logic [OUTPUT_W-1:0] in_output_base,
    input  logic [TILE_W-1:0] in_output_tile,
    input  logic [TILE_TAG_W-1:0] in_tile_tag,

    output logic activation_wr_valid,
    output logic activation_wr_valid_no_clear,
    input  logic activation_wr_ready,
    output logic [POS_W-1:0] activation_wr_position,
    output logic [TILE_W-1:0] activation_wr_tile,
    output logic [4:0] activation_wr_valid_lanes,
    output logic [PE_COUNT*3-1:0] activation_wr_spike,
    // Connect to activation_store.swap_ready while swap_valid is low.
    input  logic activation_write_drained,

    output logic identity_wr_valid,
    input  logic identity_wr_ready,
    output logic [POS_W-1:0] identity_wr_position,
    output logic [IDENTITY_TILE_W-1:0] identity_wr_tile,
    output logic [4:0] identity_wr_valid_lanes,
    output logic [PE_COUNT*16-1:0] identity_wr_q6,
    input  logic identity_write_idle,

    output logic fault,
    output logic [63:0] run_cycles,
    output logic [63:0] batches_accepted,
    output logic [63:0] batches_completed,
    output logic [63:0] activation_write_transactions,
    output logic [63:0] identity_write_transactions,
    output logic [63:0] activation_wait_cycles,
    output logic [63:0] identity_wait_cycles,
    output logic [63:0] descriptor_completions,
    output logic [63:0] clear_canceled_batches
);
    logic descriptor_active_q;
    logic descriptor_save_identity_q;
    logic [31:0] expected_batches_q;
    logic [31:0] accepted_batches_q;
    logic [31:0] completed_batches_q;
    logic fault_q;

    logic held_valid_q;
    logic held_activation_sent_q;
    logic held_identity_sent_q;
    logic [PE_COUNT*32-1:0] held_value_q6_q;
    logic [PE_COUNT*3-1:0] held_spike_q0_q;
    logic [PE_COUNT-1:0] held_mask_q;
    logic [4:0] held_valid_lanes_q;
    logic [POS_W-1:0] held_position_q;
    logic [OUTPUT_W-1:0] held_output_base_q;
    logic [TILE_W-1:0] held_output_tile_q;
    logic [TILE_TAG_W-1:0] held_tile_tag_q;

    logic input_contract_ok;
    logic input_mask_ok;
    logic input_spikes_ok;
    logic [4:0] input_valid_lanes;
    logic input_base_matches_tile;
    logic input_identity_tile_ok;
    logic descriptor_fire;
    logic input_fire;
    logic activation_fire;
    logic identity_fire;
    logic activation_done_now;
    logic identity_done_now;
    logic held_complete_now;
    logic may_accept_batch;
    logic descriptor_payload_complete;

    integer lane_i;

    always_comb begin
        input_mask_ok = 1'b1;
        input_valid_lanes = '0;
        input_spikes_ok = 1'b1;
        unique case (in_pe_mask)
            24'h00_00ff: input_valid_lanes = 5'd8;
            24'h00_ffff: input_valid_lanes = 5'd16;
            24'hff_ffff: input_valid_lanes = 5'd24;
            default: begin
                input_valid_lanes = '0;
                input_mask_ok = 1'b0;
            end
        endcase
        for (lane_i = 0; lane_i < PE_COUNT; lane_i = lane_i + 1) begin
            if ((lane_i < input_valid_lanes) &&
                (in_spike_q0[lane_i*3 +: 3] > 3'd4))
                input_spikes_ok = 1'b0;
        end
        input_base_matches_tile =
            (in_output_base == OUTPUT_W'(
                (OUTPUT_W'(in_output_tile) << 4) +
                (OUTPUT_W'(in_output_tile) << 3)));
        input_identity_tile_ok = !descriptor_save_identity_q ||
            ($unsigned(in_output_tile) < IDENTITY_TILES);
        input_contract_ok = input_mask_ok && input_spikes_ok &&
            ($unsigned(in_position) < MAX_POSITIONS) &&
            ($unsigned(in_output_tile) < TILE_COUNT) &&
            input_base_matches_tile && input_identity_tile_ok;
    end

    assign descriptor_ready = rst_n && !clear && !fault_q &&
                              !descriptor_active_q && !held_valid_q;
    assign descriptor_fire = descriptor_valid && descriptor_ready;
    assign descriptor_busy = descriptor_active_q;
    assign quiescent = !descriptor_active_q && !held_valid_q;
    assign fault = fault_q;

    assign activation_wr_valid_no_clear = held_valid_q &&
                                          !held_activation_sent_q &&
                                          !fault_q;
    assign activation_wr_valid = activation_wr_valid_no_clear && !clear;
    assign activation_wr_position = held_position_q;
    assign activation_wr_tile = held_output_tile_q;
    assign activation_wr_valid_lanes = held_valid_lanes_q;
    assign activation_wr_spike = held_spike_q0_q;
    assign activation_fire = activation_wr_valid && activation_wr_ready;

    assign identity_wr_valid = held_valid_q &&
        descriptor_save_identity_q && !held_identity_sent_q &&
        !fault_q && !clear;
    assign identity_wr_position = held_position_q;
    assign identity_wr_tile = IDENTITY_TILE_W'(held_output_tile_q);
    assign identity_wr_valid_lanes = held_valid_lanes_q;
    // The identity store is signed-Q6 16-bit.  Quantized values are already
    // bounded to the representable residual range; inactive tail lanes are
    // canonicalized by the store from valid_lanes.
    generate
        genvar q6_lane;
        for (q6_lane = 0; q6_lane < PE_COUNT;
             q6_lane = q6_lane + 1) begin : g_identity_pack
            assign identity_wr_q6[q6_lane*16 +: 16] =
                held_value_q6_q[q6_lane*32 +: 16];
        end
    endgenerate
    assign identity_fire = identity_wr_valid && identity_wr_ready;

    assign activation_done_now = held_activation_sent_q || activation_fire;
    assign identity_done_now = !descriptor_save_identity_q ||
                               held_identity_sent_q || identity_fire;
    assign held_complete_now = held_valid_q &&
                               activation_done_now && identity_done_now;
    assign may_accept_batch = descriptor_active_q && !fault_q &&
        (accepted_batches_q < expected_batches_q);
    assign in_ready = rst_n && !clear && may_accept_batch &&
                      input_contract_ok &&
                      (!held_valid_q || held_complete_now);
    assign input_fire = in_valid && in_ready;

    assign descriptor_payload_complete = descriptor_active_q &&
        (completed_batches_q == expected_batches_q) && !held_valid_q;

    // Capture payload whenever the holding slot is free. Only input_fire
    // publishes it, so invalid samples stay unobservable. During backpressure
    // the held payload cannot change. This removes input validation and the
    // upstream FIFO metadata comparison from hundreds of payload clock enables.
    always_ff @(posedge clk) begin
        if(!held_valid_q || held_complete_now) begin
            held_value_q6_q <= in_value_q6;
            held_spike_q0_q <= in_spike_q0;
            held_mask_q <= in_pe_mask;
            held_valid_lanes_q <= input_valid_lanes;
            held_position_q <= in_position;
            held_output_base_q <= in_output_base;
            held_output_tile_q <= in_output_tile;
            held_tile_tag_q <= in_tile_tag;
        end
    end

    always_ff @(posedge clk) begin
        descriptor_done <= 1'b0;
        if (!rst_n) begin
            descriptor_active_q <= 1'b0;
            descriptor_save_identity_q <= 1'b0;
            expected_batches_q <= '0;
            accepted_batches_q <= '0;
            completed_batches_q <= '0;
            fault_q <= 1'b0;
            held_valid_q <= 1'b0;
            held_activation_sent_q <= 1'b0;
            held_identity_sent_q <= 1'b0;
            descriptor_done <= 1'b0;
            run_cycles <= '0;
            batches_accepted <= '0;
            batches_completed <= '0;
            activation_write_transactions <= '0;
            identity_write_transactions <= '0;
            activation_wait_cycles <= '0;
            identity_wait_cycles <= '0;
            descriptor_completions <= '0;
            clear_canceled_batches <= '0;
        end else if (clear) begin
            descriptor_active_q <= 1'b0;
            descriptor_save_identity_q <= 1'b0;
            expected_batches_q <= '0;
            accepted_batches_q <= '0;
            completed_batches_q <= '0;
            fault_q <= 1'b0;
            if (held_valid_q)
                clear_canceled_batches <=
                    clear_canceled_batches + 64'd1;
            held_valid_q <= 1'b0;
            held_activation_sent_q <= 1'b0;
            held_identity_sent_q <= 1'b0;
        end else begin
            if (descriptor_fire) begin
                if (descriptor_expected_batches == 0) begin
                    fault_q <= 1'b1;
                end else begin
                    descriptor_active_q <= 1'b1;
                    descriptor_save_identity_q <=
                        descriptor_save_identity;
                    expected_batches_q <= descriptor_expected_batches;
                    accepted_batches_q <= '0;
                    completed_batches_q <= '0;
                    run_cycles <= '0;
                    batches_accepted <= '0;
                    batches_completed <= '0;
                    activation_write_transactions <= '0;
                    identity_write_transactions <= '0;
                    activation_wait_cycles <= '0;
                    identity_wait_cycles <= '0;
                end
            end

            if (descriptor_active_q)
                run_cycles <= run_cycles + 64'd1;

            if (activation_fire) begin
                held_activation_sent_q <= 1'b1;
                activation_write_transactions <=
                    activation_write_transactions + 64'd1;
            end
            if (identity_fire) begin
                held_identity_sent_q <= 1'b1;
                identity_write_transactions <=
                    identity_write_transactions + 64'd1;
            end
            if (activation_wr_valid && !activation_wr_ready)
                activation_wait_cycles <= activation_wait_cycles + 64'd1;
            if (identity_wr_valid && !identity_wr_ready)
                identity_wait_cycles <= identity_wait_cycles + 64'd1;

            if (held_complete_now) begin
                held_valid_q <= 1'b0;
                held_activation_sent_q <= 1'b0;
                held_identity_sent_q <= 1'b0;
                completed_batches_q <= completed_batches_q + 1'b1;
                batches_completed <= batches_completed + 64'd1;
            end

            if (input_fire) begin
                held_valid_q <= 1'b1;
                held_activation_sent_q <= 1'b0;
                held_identity_sent_q <= 1'b0;
                accepted_batches_q <= accepted_batches_q + 1'b1;
                batches_accepted <= batches_accepted + 64'd1;
            end

            if (descriptor_payload_complete && activation_write_drained &&
                (!descriptor_save_identity_q || identity_write_idle)) begin
                descriptor_active_q <= 1'b0;
                descriptor_done <= 1'b1;
                descriptor_completions <= descriptor_completions + 64'd1;
            end

            if (in_valid && descriptor_active_q && !input_contract_ok)
                fault_q <= 1'b1;
            if (descriptor_active_q &&
                ((accepted_batches_q > expected_batches_q) ||
                 (completed_batches_q > accepted_batches_q) ||
                 (activation_write_transactions > batches_accepted) ||
                 (identity_write_transactions > batches_accepted)))
                fault_q <= 1'b1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic held_activation_stall_q;
    logic held_identity_stall_q;
    logic [POS_W-1:0] activation_hold_position_q;
    logic [TILE_W-1:0] activation_hold_tile_q;
    logic [4:0] activation_hold_lanes_q;
    logic [PE_COUNT*3-1:0] activation_hold_spike_q;
    logic [POS_W-1:0] identity_hold_position_q;
    logic [IDENTITY_TILE_W-1:0] identity_hold_tile_q;
    logic [4:0] identity_hold_lanes_q;
    logic [PE_COUNT*16-1:0] identity_hold_q6_q;

    initial begin
        if ((PE_COUNT != 24) || (MAX_OUTPUTS != 768) ||
            (TILE_COUNT != 32) || (IDENTITY_TILES != 8))
            $fatal(1,
                "v5_p24_batch_result_store_router: frozen geometry mismatch");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            held_activation_stall_q <= 1'b0;
            held_identity_stall_q <= 1'b0;
        end else begin
            if (held_activation_stall_q &&
                ((!activation_wr_valid) ||
                 (activation_wr_position !== activation_hold_position_q) ||
                 (activation_wr_tile !== activation_hold_tile_q) ||
                 (activation_wr_valid_lanes !== activation_hold_lanes_q) ||
                 (activation_wr_spike !== activation_hold_spike_q)))
                $fatal(1,
                    "activation write payload changed under backpressure");
            held_activation_stall_q <= activation_wr_valid &&
                                       !activation_wr_ready;
            if (activation_wr_valid && !activation_wr_ready) begin
                activation_hold_position_q <= activation_wr_position;
                activation_hold_tile_q <= activation_wr_tile;
                activation_hold_lanes_q <= activation_wr_valid_lanes;
                activation_hold_spike_q <= activation_wr_spike;
            end

            if (held_identity_stall_q &&
                ((!identity_wr_valid) ||
                 (identity_wr_position !== identity_hold_position_q) ||
                 (identity_wr_tile !== identity_hold_tile_q) ||
                 (identity_wr_valid_lanes !== identity_hold_lanes_q) ||
                 (identity_wr_q6 !== identity_hold_q6_q)))
                $fatal(1,
                    "identity write payload changed under backpressure");
            held_identity_stall_q <= identity_wr_valid &&
                                     !identity_wr_ready;
            if (identity_wr_valid && !identity_wr_ready) begin
                identity_hold_position_q <= identity_wr_position;
                identity_hold_tile_q <= identity_wr_tile;
                identity_hold_lanes_q <= identity_wr_valid_lanes;
                identity_hold_q6_q <= identity_wr_q6;
            end

            if (activation_fire && held_activation_sent_q)
                $fatal(1, "duplicate activation write for held batch");
            if (identity_fire && held_identity_sent_q)
                $fatal(1, "duplicate identity write for held batch");
        end
    end
    // synthesis translate_on
`endif

endmodule
