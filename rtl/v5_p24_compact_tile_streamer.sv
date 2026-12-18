`timescale 1ns/1ps

// Ordered double-buffer orchestration around the proven compact P24 refill
// engine.  Descriptors are queued locally; the head is launched whenever the
// staging bank is free.  The first tile activates automatically.  Thereafter
// the next tile may refill while the current active tile replays, but copy to
// the unique active LUTRAM is delayed until the consumer releases the current
// tile and any held replay response has drained.
//
// There is deliberately no legacy/demand-weight interface in this module.
// Every replay response comes from the active resident P24 tile and every DDR
// access is one of the compact refill engine's two AXI64 logical commands.
module v5_p24_compact_tile_streamer #(
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer MAX_GROUPS = 72,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer COUNT_W = 16,
    parameter integer TILE_TAG_W = 16,
    // G3 boundary fusion: once the current tile's exact drain certificate
    // accepts its release, the now-free active bank may accept the already
    // staged successor on that same edge.  Default-off preserves the legacy
    // ownership timing for every non-G3 instantiation.
    parameter integer ENABLE_RELEASE_ACTIVATE_COISSUE = 0,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer OUTPUT_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic descriptor_valid,
    output logic descriptor_ready,
    input  logic [63:0] descriptor_weight_addr,
    input  logic [63:0] descriptor_bias_addr,
    input  logic [GROUP_COUNT_W-1:0] descriptor_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] descriptor_output_count,
    input  logic [TILE_TAG_W-1:0] descriptor_tile_tag,
    output logic [1:0] descriptor_occupancy,

    // A release is accepted only for the currently owned active tag.  New
    // replay requests are masked immediately; activation waits for any held
    // response to retire through the underlying engine's activate_ready.
    input  logic tile_release_valid,
    output logic tile_release_ready,
    input  logic [TILE_TAG_W-1:0] tile_release_tag,
    // Publication-grade G3 observability.  The opportunity excludes the
    // feature enable so a disabled build still proves how many same-edge
    // transitions it deliberately declined; commit is the real handshake.
    output logic release_activate_opportunity,
    output logic release_activate_commit,

    input  logic replay_req_valid,
    output logic replay_req_ready,
    input  logic [GROUP_ADDR_W-1:0] replay_req_group,
    output logic replay_rsp_valid,
    input  logic replay_rsp_ready,
    output logic [PE_COUNT*LANES*BW_W-1:0] replay_rsp_weight,
    output logic [PE_COUNT*BW_BIAS-1:0] replay_rsp_bias,
    output logic [PE_COUNT-1:0] replay_rsp_pe_mask,
    output logic [GROUP_ADDR_W-1:0] replay_rsp_group,
    output logic replay_rsp_last_group,
    output logic [TILE_TAG_W-1:0] replay_rsp_tile_tag,

    output logic active_valid,
    output logic [PE_COUNT-1:0] active_pe_mask,
    output logic [GROUP_COUNT_W-1:0] active_group_count,
    output logic [TILE_TAG_W-1:0] active_tile_tag,
    // Exact one-cycle publication certificate from the physical staged
    // buffer.  The active rows and metadata are committed on engine_copy_done;
    // wrapper ownership is deliberately registered one cycle later.
    output logic publish_valid,
    output logic [PE_COUNT-1:0] publish_pe_mask,
    output logic [GROUP_COUNT_W-1:0] publish_group_count,
    output logic [TILE_TAG_W-1:0] publish_tile_tag,
    output logic tile_activated,
    output logic refill_active,
    output logic staged_ready,
    output logic copy_active,
    output logic busy,

    output logic fault,
    output logic reader_fault,
    output logic buffer_protocol_fault,
    output logic streamer_protocol_fault,

    output logic [63:0] descriptors_accepted,
    output logic [63:0] descriptors_launched,
    output logic [63:0] tiles_activated,
    output logic [63:0] tiles_released,
    output logic [63:0] refill_replay_overlap_cycles,
    output logic [63:0] refill_replay_overlap_requests,
    output logic [63:0] staged_wait_release_cycles,
    output logic [63:0] descriptor_full_stall_cycles,

    output logic [63:0] refills_completed,
    output logic [63:0] reader_commands_accepted,
    output logic [63:0] reader_bursts_issued,
    output logic [63:0] reader_beats_forwarded,
    output logic [63:0] staged_weight_records,
    output logic [63:0] copied_records,
    output logic [63:0] replay_requests,

    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready
);
    // Two-entry descriptor FIFO.  The head may launch while a new tail is
    // accepted on the same edge, so an uninterrupted producer sees II=1.
    logic [1:0] descriptor_count_q;
    logic [63:0] weight_addr_q0;
    logic [63:0] weight_addr_q1;
    logic [63:0] bias_addr_q0;
    logic [63:0] bias_addr_q1;
    logic [GROUP_COUNT_W-1:0] group_count_q0;
    logic [GROUP_COUNT_W-1:0] group_count_q1;
    logic [OUTPUT_COUNT_W-1:0] output_count_q0;
    logic [OUTPUT_COUNT_W-1:0] output_count_q1;
    logic [TILE_TAG_W-1:0] tile_tag_q0;
    logic [TILE_TAG_W-1:0] tile_tag_q1;

    logic descriptor_push;
    logic descriptor_pop;
    logic engine_refill_begin_valid;
    logic engine_refill_begin_ready;
    logic engine_refill_done;
    logic [2:0] unused_refill_phase;
    logic [COUNT_W-1:0] unused_weight_beats;
    logic [COUNT_W-1:0] unused_bias_beats;
    logic engine_activate_valid;
    logic engine_activate_ready;
    logic engine_copy_done;
    logic engine_active_valid;
    logic engine_fault;
    logic [PE_COUNT-1:0] engine_active_pe_mask;
    logic [GROUP_COUNT_W-1:0] engine_active_group_count;
    logic [TILE_TAG_W-1:0] engine_active_tile_tag;
    logic engine_replay_req_valid;
    logic engine_replay_req_ready;

    logic active_owned_q;
    logic streamer_fault_q;
    logic release_fire;
    logic activate_fire;
    logic replay_req_fire;

    logic [63:0] unused_refills_accepted;
    logic [63:0] unused_weight_commands_completed;
    logic [63:0] unused_bias_commands_completed;
    logic [63:0] unused_reader_output_backpressure;
    logic [63:0] unused_reader_descriptor_plan;
    logic [63:0] unused_staged_weight_beats;
    logic [63:0] unused_staged_bias_beats;
    logic [63:0] unused_conservative_copy_cycles;
    logic [63:0] unused_replay_backpressure;

    assign descriptor_occupancy = descriptor_count_q;
    assign descriptor_ready = rst_n && !clear && !fault &&
                              (descriptor_count_q != 2'd2);
    assign descriptor_push = descriptor_valid && descriptor_ready;

    assign engine_refill_begin_valid = (descriptor_count_q != 0) &&
                                       !fault;
    assign descriptor_pop = engine_refill_begin_valid &&
                            engine_refill_begin_ready;

    assign tile_release_ready = rst_n && !clear && !fault &&
        active_owned_q && engine_active_valid && !copy_active &&
        (tile_release_tag == engine_active_tile_tag);
    assign release_fire = tile_release_valid && tile_release_ready;

    // active_owned_q drops on release.  staged_ready can then trigger the
    // copy boundary; engine_activate_ready additionally waits for a held
    // replay response to drain.
    assign engine_activate_valid = rst_n && !clear && !fault &&
        staged_ready &&
        (!active_owned_q ||
         ((ENABLE_RELEASE_ACTIVATE_COISSUE != 0) && release_fire));
    assign activate_fire = engine_activate_valid && engine_activate_ready;
    assign release_activate_opportunity = release_fire && staged_ready &&
                                          engine_activate_ready;
    assign release_activate_commit = release_fire && activate_fire;

    assign engine_replay_req_valid = replay_req_valid && active_owned_q &&
                                     !fault;
    assign replay_req_ready = active_owned_q && !fault &&
                              engine_replay_req_ready;
    assign replay_req_fire = replay_req_valid && replay_req_ready;

    assign active_valid = active_owned_q && engine_active_valid && !fault;
    assign active_pe_mask = engine_active_pe_mask;
    assign active_group_count = engine_active_group_count;
    assign active_tile_tag = engine_active_tile_tag;
    assign publish_valid = engine_copy_done && engine_active_valid &&
                           !active_owned_q && !fault;
    assign publish_pe_mask = engine_active_pe_mask;
    assign publish_group_count = engine_active_group_count;
    assign publish_tile_tag = engine_active_tile_tag;
    assign streamer_protocol_fault = streamer_fault_q;
    assign fault = streamer_fault_q || engine_fault;
    assign busy = (descriptor_count_q != 0) || refill_active || staged_ready ||
                  copy_active || active_owned_q || replay_rsp_valid;

    always_ff @(posedge clk) begin
        tile_activated <= 1'b0;
        if (!rst_n || clear) begin
            descriptor_count_q <= '0;
            weight_addr_q0 <= '0;
            weight_addr_q1 <= '0;
            bias_addr_q0 <= '0;
            bias_addr_q1 <= '0;
            group_count_q0 <= '0;
            group_count_q1 <= '0;
            output_count_q0 <= '0;
            output_count_q1 <= '0;
            tile_tag_q0 <= '0;
            tile_tag_q1 <= '0;
            active_owned_q <= 1'b0;
            streamer_fault_q <= 1'b0;
            tile_activated <= 1'b0;
            descriptors_accepted <= '0;
            descriptors_launched <= '0;
            tiles_activated <= '0;
            tiles_released <= '0;
            refill_replay_overlap_cycles <= '0;
            refill_replay_overlap_requests <= '0;
            staged_wait_release_cycles <= '0;
            descriptor_full_stall_cycles <= '0;
        end else begin
            unique case ({descriptor_push, descriptor_pop})
                2'b10: begin
                    if (descriptor_count_q == 0) begin
                        weight_addr_q0 <= descriptor_weight_addr;
                        bias_addr_q0 <= descriptor_bias_addr;
                        group_count_q0 <= descriptor_group_count;
                        output_count_q0 <= descriptor_output_count;
                        tile_tag_q0 <= descriptor_tile_tag;
                    end else begin
                        weight_addr_q1 <= descriptor_weight_addr;
                        bias_addr_q1 <= descriptor_bias_addr;
                        group_count_q1 <= descriptor_group_count;
                        output_count_q1 <= descriptor_output_count;
                        tile_tag_q1 <= descriptor_tile_tag;
                    end
                    descriptor_count_q <= descriptor_count_q + 2'd1;
                end
                2'b01: begin
                    if (descriptor_count_q == 2) begin
                        weight_addr_q0 <= weight_addr_q1;
                        bias_addr_q0 <= bias_addr_q1;
                        group_count_q0 <= group_count_q1;
                        output_count_q0 <= output_count_q1;
                        tile_tag_q0 <= tile_tag_q1;
                    end
                    descriptor_count_q <= descriptor_count_q - 2'd1;
                end
                2'b11: begin
                    if (descriptor_count_q == 1) begin
                        weight_addr_q0 <= descriptor_weight_addr;
                        bias_addr_q0 <= descriptor_bias_addr;
                        group_count_q0 <= descriptor_group_count;
                        output_count_q0 <= descriptor_output_count;
                        tile_tag_q0 <= descriptor_tile_tag;
                    end else begin
                        weight_addr_q0 <= weight_addr_q1;
                        bias_addr_q0 <= bias_addr_q1;
                        group_count_q0 <= group_count_q1;
                        output_count_q0 <= output_count_q1;
                        tile_tag_q0 <= tile_tag_q1;
                        weight_addr_q1 <= descriptor_weight_addr;
                        bias_addr_q1 <= descriptor_bias_addr;
                        group_count_q1 <= descriptor_group_count;
                        output_count_q1 <= descriptor_output_count;
                        tile_tag_q1 <= descriptor_tile_tag;
                    end
                end
                default: descriptor_count_q <= descriptor_count_q;
            endcase

            if (descriptor_push)
                descriptors_accepted <= descriptors_accepted + 64'd1;
            if (descriptor_pop)
                descriptors_launched <= descriptors_launched + 64'd1;
            if (descriptor_valid && !descriptor_ready)
                descriptor_full_stall_cycles <=
                    descriptor_full_stall_cycles + 64'd1;

            if (release_fire) begin
                active_owned_q <= 1'b0;
                tiles_released <= tiles_released + 64'd1;
            end else if (engine_copy_done) begin
                active_owned_q <= 1'b1;
                tile_activated <= 1'b1;
                tiles_activated <= tiles_activated + 64'd1;
            end

            if (tile_release_valid && active_owned_q &&
                (tile_release_tag != engine_active_tile_tag))
                streamer_fault_q <= 1'b1;

            if (refill_active && active_owned_q)
                refill_replay_overlap_cycles <=
                    refill_replay_overlap_cycles + 64'd1;
            if (refill_active && replay_req_fire)
                refill_replay_overlap_requests <=
                    refill_replay_overlap_requests + 64'd1;
            if (staged_ready && active_owned_q)
                staged_wait_release_cycles <=
                    staged_wait_release_cycles + 64'd1;
        end
    end

    v5_p24_compact_weight_refill_engine #(
        .PE_COUNT(PE_COUNT),
        .LANES(LANES),
        .BW_W(BW_W),
        .BW_BIAS(BW_BIAS),
        .MAX_GROUPS(MAX_GROUPS),
        .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_BURST_BEATS(MAX_BURST_BEATS),
        .COUNT_W(COUNT_W),
        .TILE_TAG_W(TILE_TAG_W)
    ) u_refill_engine (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .refill_begin_valid(engine_refill_begin_valid),
        .refill_begin_ready(engine_refill_begin_ready),
        .refill_weight_addr(weight_addr_q0),
        .refill_bias_addr(bias_addr_q0),
        .refill_group_count(group_count_q0),
        .refill_output_count(output_count_q0),
        .refill_tile_tag(tile_tag_q0),
        .refill_active(refill_active),
        .refill_done(engine_refill_done),
        .refill_phase(unused_refill_phase),
        .current_weight_beats(unused_weight_beats),
        .current_bias_beats(unused_bias_beats),
        .activate_valid(engine_activate_valid),
        .activate_ready(engine_activate_ready),
        .copy_active(copy_active),
        .copy_done(engine_copy_done),
        .staged_ready(staged_ready),
        .replay_req_valid(engine_replay_req_valid),
        .replay_req_ready(engine_replay_req_ready),
        .replay_req_group(replay_req_group),
        .replay_rsp_valid(replay_rsp_valid),
        .replay_rsp_ready(replay_rsp_ready),
        .replay_rsp_weight(replay_rsp_weight),
        .replay_rsp_bias(replay_rsp_bias),
        .replay_rsp_pe_mask(replay_rsp_pe_mask),
        .replay_rsp_group(replay_rsp_group),
        .replay_rsp_last_group(replay_rsp_last_group),
        .replay_rsp_tile_tag(replay_rsp_tile_tag),
        .active_valid(engine_active_valid),
        .active_pe_mask(engine_active_pe_mask),
        .active_group_count(engine_active_group_count),
        .active_tile_tag(engine_active_tile_tag),
        .fault(engine_fault),
        .reader_fault(reader_fault),
        .buffer_protocol_fault(buffer_protocol_fault),
        .refills_accepted(unused_refills_accepted),
        .refills_completed(refills_completed),
        .weight_commands_completed(unused_weight_commands_completed),
        .bias_commands_completed(unused_bias_commands_completed),
        .reader_commands_accepted(reader_commands_accepted),
        .reader_bursts_issued(reader_bursts_issued),
        .reader_beats_forwarded(reader_beats_forwarded),
        .reader_output_backpressure_cycles(
            unused_reader_output_backpressure),
        .reader_descriptor_plan_cycles(unused_reader_descriptor_plan),
        .staged_weight_beats(unused_staged_weight_beats),
        .staged_bias_beats(unused_staged_bias_beats),
        .staged_weight_records(staged_weight_records),
        .copied_records(copied_records),
        .conservative_copy_cycles(unused_conservative_copy_cycles),
        .replay_requests(replay_requests),
        .replay_backpressure_cycles(unused_replay_backpressure),
        .m_axi_araddr(m_axi_araddr),
        .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata),
        .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid),
        .m_axi_rlast(m_axi_rlast),
        .m_axi_rready(m_axi_rready)
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic publish_pending_q;
    logic [PE_COUNT-1:0] held_publish_pe_mask_q;
    logic [GROUP_COUNT_W-1:0] held_publish_group_count_q;
    logic [TILE_TAG_W-1:0] held_publish_tile_tag_q;

    initial begin
        if ((PE_COUNT != 24) || (LANES != 32) || (BW_W != 10) ||
            (BW_BIAS != 32) || (MAX_GROUPS < 1) ||
            (MAX_GROUPS > 128) ||
            ((ENABLE_RELEASE_ACTIVATE_COISSUE != 0) &&
             (ENABLE_RELEASE_ACTIVATE_COISSUE != 1)))
            $fatal(1, "P24 compact tile streamer contract changed");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            publish_pending_q <= 1'b0;
            held_publish_pe_mask_q <= '0;
            held_publish_group_count_q <= '0;
            held_publish_tile_tag_q <= '0;
        end else begin
            if (publish_pending_q &&
                (!active_valid ||
                 (active_pe_mask != held_publish_pe_mask_q) ||
                 (active_group_count != held_publish_group_count_q) ||
                 (active_tile_tag != held_publish_tile_tag_q)))
                $fatal(1,
                    "P24_TILE_STREAMER_PUBLICATION_OWNERSHIP_MISMATCH");
            if (publish_pending_q && publish_valid)
                $fatal(1,
                    "P24_TILE_STREAMER_CONSECUTIVE_PUBLICATION");
            publish_pending_q <= publish_valid;
            if (publish_valid) begin
                held_publish_pe_mask_q <= publish_pe_mask;
                held_publish_group_count_q <= publish_group_count;
                held_publish_tile_tag_q <= publish_tile_tag;
            end
        end

        if (rst_n && !clear) begin
            if (descriptor_count_q > 2)
                $fatal(1, "P24_TILE_STREAMER_DESCRIPTOR_OVERFLOW");
            if (descriptor_pop && (descriptor_count_q == 0))
                $fatal(1, "P24_TILE_STREAMER_DESCRIPTOR_POP_EMPTY");
            if (descriptor_push && (descriptor_count_q == 2) &&
                !descriptor_pop)
                $fatal(1, "P24_TILE_STREAMER_DESCRIPTOR_PUSH_FULL");
            if (activate_fire && active_owned_q && !release_fire)
                $fatal(1, "P24_TILE_STREAMER_ACTIVATE_OWNED_TILE");
            if ((ENABLE_RELEASE_ACTIVATE_COISSUE == 0) &&
                activate_fire && release_fire)
                $fatal(1, "P24_TILE_STREAMER_DISABLED_RELEASE_ACTIVATE");
            if (release_fire && replay_req_fire)
                $fatal(1, "P24_TILE_STREAMER_RELEASE_ACCEPTED_NEW_REPLAY");
            if (engine_copy_done && !engine_active_valid)
                $fatal(1, "P24_TILE_STREAMER_COPY_DONE_WITHOUT_ACTIVE");
            if (publish_valid && active_valid)
                $fatal(1, "P24_TILE_STREAMER_PUBLISH_DUPLICATED_ACTIVE");
            if (publish_valid &&
                ((publish_pe_mask == '0) ||
                 (publish_group_count == '0)))
                $fatal(1, "P24_TILE_STREAMER_INVALID_PUBLICATION");
        end
        if (rst_n && clear &&
            (refill_active || copy_active || replay_rsp_valid))
            $fatal(1, "P24_TILE_STREAMER_CLEAR_WHILE_ACTIVE");
    end
    // synthesis translate_on
`endif
endmodule
