`timescale 1ns/1ps

// Transformer-side orchestration for the shared compact staged buffer.
//
// The two-entry descriptor queue and automatic stage/activate/release policy
// mirror v5_p24_compact_tile_streamer, but tile storage and replay are absent.
// AXI64 refill data is emitted through the narrow stage endpoint and therefore
// reaches the single staged buffer in v5_p24_shared_replay_compute_fabric.
module v5_p24_transformer_external_weight_streamer #(
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer MAX_GROUPS = 72,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer MAX_OUTSTANDING_BURSTS = 1,
    parameter integer COUNT_W = 16,
    parameter integer TILE_TAG_W = 16,
    // G3 boundary fusion.  A certified release and the activation of an
    // already staged successor may share one edge; the token remains held
    // conventionally if the downstream activation endpoint is not ready.
    parameter integer ENABLE_RELEASE_ACTIVATE_COISSUE = 0,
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

    input  logic tile_release_valid,
    output logic tile_release_ready,
    input  logic [TILE_TAG_W-1:0] tile_release_tag,
    // G3 evidence separates an eligible release/activate boundary from the
    // feature-gated handshake that actually consumes it.
    output logic release_activate_opportunity,
    output logic release_activate_commit,

    output logic stage_begin_valid,
    input  logic stage_begin_ready,
    output logic [GROUP_COUNT_W-1:0] stage_begin_group_count,
    output logic [OUTPUT_COUNT_W-1:0] stage_begin_output_count,
    output logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    output logic stage_weight_valid,
    input  logic stage_weight_ready,
    output logic [63:0] stage_weight_data,
    output logic stage_weight_last,
    output logic stage_bias_valid,
    input  logic stage_bias_ready,
    output logic [63:0] stage_bias_data,
    output logic stage_bias_last,
    input  logic stage_done,
    input  logic stage_active,
    input  logic staged_ready,
    input  logic stage_protocol_fault,

    output logic activate_valid,
    output logic activate_unowned_valid,
    input  logic activate_ready,
    input  logic copy_active,
    input  logic copy_done,

    output logic active_valid,
    output logic [PE_COUNT-1:0] active_pe_mask,
    output logic [GROUP_COUNT_W-1:0] active_group_count,
    output logic [TILE_TAG_W-1:0] active_tile_tag,
    // Exact one-cycle publication certificate.  copy_done means the shared
    // physical active bank and its metadata have already committed, while
    // active_owned_q intentionally becomes visible one clock later.  G3 may
    // use this certificate to launch the consumer on that otherwise idle
    // ownership-publication cycle; replay remains gated by active_owned_q.
    output logic publish_valid,
    output logic [PE_COUNT-1:0] publish_pe_mask,
    output logic [GROUP_COUNT_W-1:0] publish_group_count,
    output logic [TILE_TAG_W-1:0] publish_tile_tag,
    output logic tile_activated,
    output logic refill_active,
    output logic busy,
    output logic fault,
    output logic local_endpoint_fault,
    output logic reader_fault,
    output logic streamer_protocol_fault,

    output logic [63:0] descriptors_accepted,
    output logic [63:0] descriptors_launched,
    output logic [63:0] tiles_activated,
    output logic [63:0] tiles_released,
    output logic [63:0] refill_replay_overlap_cycles,
    output logic [63:0] staged_wait_release_cycles,
    output logic [63:0] descriptor_full_stall_cycles,
    output logic [63:0] refills_completed,
    output logic [63:0] reader_commands_accepted,
    output logic [63:0] reader_bursts_issued,
    output logic [63:0] reader_beats_forwarded,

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
    logic [1:0] descriptor_count_q;
    logic [63:0] weight_addr_q0, weight_addr_q1;
    logic [63:0] bias_addr_q0, bias_addr_q1;
    logic [GROUP_COUNT_W-1:0] group_count_q0, group_count_q1;
    logic [OUTPUT_COUNT_W-1:0] output_count_q0, output_count_q1;
    logic [TILE_TAG_W-1:0] tile_tag_q0, tile_tag_q1;

    logic descriptor_push;
    logic descriptor_pop;
    logic frontend_begin_valid;
    logic frontend_begin_ready;
    logic frontend_done;
    logic frontend_fault;
    logic stream_fault_q;
    logic active_owned_q;
    logic activation_pending_q;
    logic release_fire;
    logic activate_fire;

    logic [GROUP_COUNT_W-1:0] staged_group_count_q;
    logic [OUTPUT_COUNT_W-1:0] staged_output_count_q;
    logic [TILE_TAG_W-1:0] staged_tile_tag_q;
    // A phase-local stage_begin cut can admit the next descriptor while the
    // current tile is already copying into the active bank.  Snapshot the
    // metadata at the activate handshake so the following refill can overlap
    // that copy without relabelling it.
    logic [GROUP_COUNT_W-1:0] copy_group_count_q;
    logic [OUTPUT_COUNT_W-1:0] copy_output_count_q;
    logic [TILE_TAG_W-1:0] copy_tile_tag_q;
    logic [GROUP_COUNT_W-1:0] active_group_count_q;
    logic [OUTPUT_COUNT_W-1:0] active_output_count_q;
    logic [TILE_TAG_W-1:0] active_tile_tag_q;

    logic [2:0] unused_refill_phase;
    logic [COUNT_W-1:0] unused_weight_beats;
    logic [COUNT_W-1:0] unused_bias_beats;
    logic unused_stage_active;
    logic [63:0] unused64 [0:8];

    function automatic logic [PE_COUNT-1:0] count_to_mask(
        input logic [OUTPUT_COUNT_W-1:0] count
    );
        integer lane;
        begin
            count_to_mask = '0;
            for (lane = 0; lane < PE_COUNT; lane = lane + 1)
                if (lane < integer'(count))
                    count_to_mask[lane] = 1'b1;
        end
    endfunction

    assign descriptor_occupancy = descriptor_count_q;
    assign descriptor_ready = rst_n && !clear && !fault &&
                              (descriptor_count_q != 2'd2);
    assign descriptor_push = descriptor_valid && descriptor_ready;
    // The compact staged buffer is only one tile deep.  Do not launch the
    // following descriptor until the current staged tile has been accepted
    // for activation; otherwise descriptor_pop overwrites the staged metadata
    // while the physical weight/bias payload still belongs to the old tile.
    assign frontend_begin_valid = (descriptor_count_q != 0) && !fault &&
                                  !staged_ready;
    assign descriptor_pop = frontend_begin_valid && frontend_begin_ready;

    assign activate_valid = rst_n && !clear && !fault && staged_ready &&
        (!active_owned_q ||
         ((ENABLE_RELEASE_ACTIVATE_COISSUE != 0) && release_fire)) &&
        !activation_pending_q;
    assign activate_unowned_valid = rst_n && !fault && staged_ready &&
        !active_owned_q && !activation_pending_q;
    assign activate_fire = activate_valid && activate_ready;

    assign tile_release_ready = rst_n && !clear && !fault &&
        active_owned_q && !copy_active &&
        (tile_release_tag == active_tile_tag_q);
    assign release_fire = tile_release_valid && tile_release_ready;
    assign release_activate_opportunity = release_fire && staged_ready &&
                                          !activation_pending_q &&
                                          activate_ready;
    assign release_activate_commit = release_fire && activate_fire;

    assign active_valid = active_owned_q && !fault;
    assign active_pe_mask = count_to_mask(active_output_count_q);
    assign active_group_count = active_group_count_q;
    assign active_tile_tag = active_tile_tag_q;
    assign publish_valid = copy_done && !active_owned_q && !fault;
    assign publish_pe_mask = count_to_mask(copy_output_count_q);
    assign publish_group_count = copy_group_count_q;
    assign publish_tile_tag = copy_tile_tag_q;
    assign streamer_protocol_fault = stream_fault_q;
    // The refill frontend sees only locally generated faults.  The fabric's
    // stage fault still stops this wrapper through `fault`, but cannot become
    // part of the endpoint-fault cone returned to that same fabric.
    assign local_endpoint_fault = stream_fault_q || frontend_fault;
    assign fault = local_endpoint_fault || stage_protocol_fault;
    assign busy = (descriptor_count_q != 0) || refill_active ||
                  stage_active || staged_ready || copy_active ||
                  activation_pending_q || active_owned_q;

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
            staged_group_count_q <= '0;
            staged_output_count_q <= '0;
            staged_tile_tag_q <= '0;
            copy_group_count_q <= '0;
            copy_output_count_q <= '0;
            copy_tile_tag_q <= '0;
            active_group_count_q <= '0;
            active_output_count_q <= '0;
            active_tile_tag_q <= '0;
            active_owned_q <= 1'b0;
            activation_pending_q <= 1'b0;
            stream_fault_q <= 1'b0;
            descriptors_accepted <= '0;
            descriptors_launched <= '0;
            tiles_activated <= '0;
            tiles_released <= '0;
            refill_replay_overlap_cycles <= '0;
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
            if (descriptor_pop) begin
                descriptors_launched <= descriptors_launched + 64'd1;
                staged_group_count_q <= group_count_q0;
                staged_output_count_q <= output_count_q0;
                staged_tile_tag_q <= tile_tag_q0;
            end
            if (descriptor_valid && !descriptor_ready)
                descriptor_full_stall_cycles <=
                    descriptor_full_stall_cycles + 64'd1;

            if (activate_fire) begin
                activation_pending_q <= 1'b1;
                copy_group_count_q <= staged_group_count_q;
                copy_output_count_q <= staged_output_count_q;
                copy_tile_tag_q <= staged_tile_tag_q;
            end

            // The shared fabric now accepts activation through a registered
            // token cut.  staged_ready can therefore remain asserted for the
            // cycle between endpoint acceptance and compact-buffer pop.  Keep
            // the accepted request pending until copy_done so that this same
            // staged tile cannot be admitted into the token cut twice.
            if (copy_done)
                activation_pending_q <= 1'b0;

            if (release_fire) begin
                active_owned_q <= 1'b0;
                tiles_released <= tiles_released + 64'd1;
            end else if (copy_done) begin
                active_owned_q <= 1'b1;
                active_group_count_q <= copy_group_count_q;
                active_output_count_q <= copy_output_count_q;
                active_tile_tag_q <= copy_tile_tag_q;
                tile_activated <= 1'b1;
                tiles_activated <= tiles_activated + 64'd1;
            end

            if (tile_release_valid && active_owned_q &&
                (tile_release_tag != active_tile_tag_q))
                stream_fault_q <= 1'b1;
            if (refill_active && active_owned_q)
                refill_replay_overlap_cycles <=
                    refill_replay_overlap_cycles + 64'd1;
            if (staged_ready && active_owned_q)
                staged_wait_release_cycles <=
                    staged_wait_release_cycles + 64'd1;
        end
    end

    v5_p24_compact_weight_refill_frontend #(
        .PE_COUNT(PE_COUNT), .LANES(LANES), .BW_W(BW_W),
        .MAX_GROUPS(MAX_GROUPS), .AXI_ADDR_W(AXI_ADDR_W),
        .MAX_BURST_BEATS(MAX_BURST_BEATS), .COUNT_W(COUNT_W),
        .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS),
        .TILE_TAG_W(TILE_TAG_W)
    ) u_refill_frontend (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        .refill_begin_valid(frontend_begin_valid),
        .refill_begin_ready(frontend_begin_ready),
        .refill_weight_addr(weight_addr_q0),
        .refill_bias_addr(bias_addr_q0),
        .refill_group_count(group_count_q0),
        .refill_output_count(output_count_q0),
        .refill_tile_tag(tile_tag_q0),
        .refill_active(refill_active), .refill_done(frontend_done),
        .refill_phase(unused_refill_phase),
        .current_weight_beats(unused_weight_beats),
        .current_bias_beats(unused_bias_beats),
        .stage_begin_valid(stage_begin_valid),
        .stage_begin_ready(stage_begin_ready),
        .stage_begin_group_count(stage_begin_group_count),
        .stage_begin_output_count(stage_begin_output_count),
        .stage_begin_tile_tag(stage_begin_tile_tag),
        .stage_weight_valid(stage_weight_valid),
        .stage_weight_ready(stage_weight_ready),
        .stage_weight_data(stage_weight_data),
        .stage_weight_last(stage_weight_last),
        .stage_bias_valid(stage_bias_valid),
        .stage_bias_ready(stage_bias_ready),
        .stage_bias_data(stage_bias_data),
        .stage_bias_last(stage_bias_last),
        .stage_done(stage_done), .staged_ready(staged_ready),
        .stage_protocol_fault(1'b0),
        .fault(frontend_fault), .reader_fault(reader_fault),
        .refills_accepted(unused64[0]),
        .refills_completed(refills_completed),
        .weight_commands_completed(unused64[1]),
        .bias_commands_completed(unused64[2]),
        .reader_commands_accepted(reader_commands_accepted),
        .reader_bursts_issued(reader_bursts_issued),
        .reader_beats_forwarded(reader_beats_forwarded),
        .reader_output_backpressure_cycles(unused64[3]),
        .reader_descriptor_plan_cycles(unused64[4]),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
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
            ((MAX_GROUPS != 72) && (MAX_GROUPS != 96)) ||
            ((ENABLE_RELEASE_ACTIVATE_COISSUE != 0) &&
             (ENABLE_RELEASE_ACTIVATE_COISSUE != 1)))
            $fatal(1, "P24_TRANSFORMER_EXTERNAL_STREAMER_CONTRACT");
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
                    "P24_TRANSFORMER_EXTERNAL_PUBLICATION_OWNERSHIP_MISMATCH");
            if (publish_pending_q && publish_valid)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_CONSECUTIVE_PUBLICATION");
            publish_pending_q <= publish_valid;
            if (publish_valid) begin
                held_publish_pe_mask_q <= publish_pe_mask;
                held_publish_group_count_q <= publish_group_count;
                held_publish_tile_tag_q <= publish_tile_tag;
            end
        end

        if (rst_n && !clear) begin
            if (descriptor_count_q > 2)
                $fatal(1, "P24_TRANSFORMER_EXTERNAL_DESCRIPTOR_OVERFLOW");
            if (descriptor_pop && (descriptor_count_q == 0))
                $fatal(1, "P24_TRANSFORMER_EXTERNAL_DESCRIPTOR_POP_EMPTY");
            if (descriptor_pop && staged_ready)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_DESCRIPTOR_POP_WHILE_STAGED");
            if (activate_fire && active_owned_q && !release_fire)
                $fatal(1, "P24_TRANSFORMER_EXTERNAL_ACTIVATE_OWNED");
            if ((ENABLE_RELEASE_ACTIVATE_COISSUE == 0) &&
                activate_fire && release_fire)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_DISABLED_RELEASE_ACTIVATE");
            if (activate_fire && activation_pending_q)
                $fatal(1, "P24_TRANSFORMER_EXTERNAL_ACTIVATE_PENDING");
            if (activate_valid && activation_pending_q)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_PENDING_REASSERTED_ACTIVATE");
            if (copy_done && !activation_pending_q)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_COPY_DONE_WITHOUT_PENDING");
            if (activation_pending_q && active_owned_q)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_PENDING_AND_ACTIVE_OWNED");
            if (copy_done && active_owned_q)
                $fatal(1, "P24_TRANSFORMER_EXTERNAL_COPY_OVERWROTE_ACTIVE");
            if (publish_valid && active_valid)
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_PUBLISH_DUPLICATED_ACTIVE");
            if (publish_valid &&
                ((publish_pe_mask == '0) ||
                 (publish_group_count == '0)))
                $fatal(1,
                    "P24_TRANSFORMER_EXTERNAL_INVALID_PUBLICATION");
            if (stage_begin_valid &&
                (stage_begin_group_count[GROUP_COUNT_W-1:6] != 0))
                $fatal(1, "P24_TRANSFORMER_EXTERNAL_GROUP_ABOVE_36");
        end
    end
    // synthesis translate_on
`endif
endmodule
