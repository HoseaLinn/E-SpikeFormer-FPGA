`timescale 1ns/1ps

// Two-entry ready/valid cut used at the three long shared-fabric boundaries.
// Unlike a one-entry skid register, s_ready depends only on local registered
// occupancy.  Therefore downstream backpressure cannot propagate
// combinationally into the upstream Core.  Two entries retain sustained II=1
// while occupancy is below full.  A deliberately conservative one-cycle
// admission bubble may occur when a completely full queue first drains; that
// is the price of keeping m_ready out of the upstream timing cone.
// Payload registers intentionally have no reset so reset/clear do not become
// another high-fanout data-plane net; count_q is the sole validity state.
module v5_p24_ready_cut_elastic2 #(
    parameter integer PAYLOAD_W = 1
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic s_valid,
    output logic s_ready,
    input  logic [PAYLOAD_W-1:0] s_payload,
    output logic m_valid,
    input  logic m_ready,
    output logic [PAYLOAD_W-1:0] m_payload
);
    (* ram_style = "registers", shreg_extract = "no" *)
    logic [PAYLOAD_W-1:0] payload_q [0:1];
    logic wr_ptr_q;
    logic rd_ptr_q;
    logic [1:0] count_q;
    logic [1:0] count_next;
    (* keep = "true", max_fanout = 16 *) logic s_ready_q;
    logic push;
    logic pop;

    assign s_ready = s_ready_q;
    assign m_valid = (count_q != 2'd0);
    assign m_payload = payload_q[rd_ptr_q];
    assign push = s_valid && s_ready_q;
    assign pop = m_valid && m_ready;

    always_comb begin
        count_next = count_q;
        unique case ({push, pop})
            2'b10: count_next = count_q + 2'd1;
            2'b01: count_next = count_q - 2'd1;
            default: count_next = count_q;
        endcase
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            wr_ptr_q <= 1'b0;
            rd_ptr_q <= 1'b0;
            count_q <= 2'd0;
            s_ready_q <= 1'b1;
        end else begin
            // Pre-capture the current payload whenever the write slot is
            // writable.  Only push advances occupancy, so data observed while
            // valid=0 remains a don't-care.  This keeps s_valid/fault out of
            // every bit's CE cone on wide response and result cuts.
            if (s_ready_q)
                payload_q[wr_ptr_q] <= s_payload;

            if (push)
                wr_ptr_q <= ~wr_ptr_q;
            if (pop)
                rd_ptr_q <= ~rd_ptr_q;

            count_q <= count_next;
            // Registered credit cuts occupancy and downstream-ready from the
            // upstream Core.  A full queue that drains deliberately exposes
            // ready on the following cycle, preserving the existing bubble.
            s_ready_q <= (count_next != 2'd2);
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && (count_q > 2))
            $fatal(1, "V5_P24_READY_CUT_OCCUPANCY_OVERFLOW");
        if (rst_n && !clear && (s_ready_q != (count_q != 2'd2)))
            $fatal(1, "V5_P24_READY_CUT_CREDIT_STATE_MISMATCH");
    end
    // synthesis translate_on
`endif
endmodule

// Storage-equivalent two-entry cut for very wide result payloads.  The
// logical head is always held in head_payload_q, so no read pointer selects a
// remote payload bit at the output.  Occupancy and registered credit retain
// the exact conservative admission contract of v5_p24_ready_cut_elastic2:
// when a full queue pops, upstream READY returns on the following cycle.
// Empty/tail slots pre-capture without s_valid in their payload write cone;
// count_q remains the sole validity state.
module v5_p24_ready_cut_head_tail2 #(
    parameter integer PAYLOAD_W = 1
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic s_valid,
    output logic s_ready,
    input  logic [PAYLOAD_W-1:0] s_payload,
    output logic m_valid,
    input  logic m_ready,
    output logic [PAYLOAD_W-1:0] m_payload
);
    (* ram_style = "registers", shreg_extract = "no", extract_enable = "no" *)
    logic [PAYLOAD_W-1:0] head_payload_q;
    (* ram_style = "registers", shreg_extract = "no" *)
    logic [PAYLOAD_W-1:0] tail_payload_q;
    logic [1:0] count_q;
    logic [1:0] count_next;
    (* keep = "true", max_fanout = 16 *) logic s_ready_q;
    (* shreg_extract = "no", max_fanout = 16 *) logic m_valid_q;
    logic push;
    logic pop;

    assign s_ready = s_ready_q;
    assign m_valid = m_valid_q;
    assign m_payload = head_payload_q;
    assign push = s_valid && s_ready_q;
    assign pop = (count_q != 2'd0) && m_ready;

    always_comb begin
        count_next = count_q;
        unique case ({push, pop})
            2'b10: count_next = count_q + 2'd1;
            2'b01: count_next = count_q - 2'd1;
            default: count_next = count_q;
        endcase
    end

    // 26101605: payload has no validity while the occupancy is flushed.
    // Keep reset/clear exclusively on control flops, not every payload CE.
    // A write during flush is discarded; normal cycles retain the exact
    // head/tail promotion and registered-credit contract without added delay.
    always_ff @(posedge clk) begin
        // Tail pre-capture uses registered s_ready_q as its sole CE so m_ready
        // never fans out to PAYLOAD_W flip-flops.  When count_q==2, s_ready_q
        // is 0 so tail_payload_q holds until promoted on pop.
        if (s_ready_q)
            tail_payload_q <= s_payload;
        unique case (count_q)
            2'd0: begin
                // Empty head pre-capture.  Only push makes it visible.
                head_payload_q <= s_payload;
            end
            2'd1: begin
                if (pop) begin
                    // On simultaneous pop/push, the new payload becomes
                    // the sole head.  With no push it is a don't-care
                    // because count_next becomes zero.
                    head_payload_q <= s_payload;
                end
            end
            2'd2: begin
                // Full queues cannot push because READY is registered low.
                // A pop promotes the retained tail to the visible head.
                if (pop)
                    head_payload_q <= tail_payload_q;
            end
            default: begin
                // Validity is fail-closed by the occupancy assertion below.
                head_payload_q <= head_payload_q;
            end
        endcase
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            count_q <= 2'd0;
            s_ready_q <= 1'b1;
            m_valid_q <= 1'b0;
        end else begin
            count_q <= count_next;
            s_ready_q <= (count_next != 2'd2);
            m_valid_q <= (count_next != 2'd0);
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic stalled_q;
    logic [PAYLOAD_W-1:0] stalled_payload_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stalled_q <= 1'b0;
            stalled_payload_q <= '0;
        end else begin
            if ($isunknown(count_q) || (count_q > 2))
                $fatal(1, "V5_P24_HEAD_TAIL_CUT_OCCUPANCY_OVERFLOW");
            if ($isunknown(s_ready_q) ||
                (s_ready_q !== (count_q != 2'd2)))
                $fatal(1, "V5_P24_HEAD_TAIL_CUT_CREDIT_STATE_MISMATCH");
            if ($isunknown(m_valid_q) ||
                (m_valid_q !== (count_q != 2'd0)))
                $fatal(1, "V5_P24_HEAD_TAIL_CUT_VALID_STATE_MISMATCH");
            if (stalled_q &&
                (!m_valid || (m_payload !== stalled_payload_q)))
                $fatal(1, "V5_P24_HEAD_TAIL_CUT_STALLED_PAYLOAD_CHANGED");
            stalled_q <= m_valid && !m_ready;
            if (m_valid && !m_ready)
                stalled_payload_q <= m_payload;
        end
    end
    // synthesis translate_on
`endif
endmodule

// One deliberately preserved phase token.  Instances are placed inside each
// ingress shell so the global owner FSM only drives a handful of local flops;
// the local token, not the global owner net, selects each payload chunk.
module v5_p24_phase_owner_token (
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic freeze,
    input  logic phase_owner_valid,
    input  logic phase_owner_id,
    output logic local_owner_valid,
    output logic local_owner_id
);
    always_ff @(posedge clk) begin
        if (!rst_n || clear || freeze) begin
            local_owner_valid <= 1'b0;
            local_owner_id <= 1'b0;
        end else begin
            local_owner_valid <= phase_owner_valid;
            local_owner_id <= phase_owner_id;
        end
    end
endmodule

// Two-source, two-entry elastic ingress with phase-local owner replication.
// Payload mux selects are explicitly distributed in OWNER_CHUNK_W chunks.
// Empty slots may pre-capture invalid data, while valid/ready alone advances
// the FIFO pointers and occupancy.  This removes owner/fault/valid from the CE
// trees of wide activation-response payload registers without changing II=1.
module v5_p24_phase_local_dual_ingress_elastic2 #(
    parameter integer PAYLOAD_W = 1,
    parameter integer OWNER_CHUNK_W = 128,
    // Replicate the first registered owner boundary only for physically wide
    // payloads whose chunk-local tokens span a large region.  Replicas sample
    // the same owner token on the same edge, so latency and protocol semantics
    // are unchanged; each replica drives only a bounded group of chunks.
    parameter integer OWNER_DISTRIBUTION_REPLICAS = 1,
    // 0: two dynamic clients, 1: client 0 only, 2: client 1 only. Same latency and credit timing.
    parameter integer STATIC_SINGLE_CLIENT = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic freeze,
    input  logic phase_owner_valid,
    input  logic phase_owner_id,

    input  logic s0_valid,
    output logic s0_ready,
    input  logic [PAYLOAD_W-1:0] s0_payload,
    input  logic s1_valid,
    output logic s1_ready,
    input  logic [PAYLOAD_W-1:0] s1_payload,

    output logic m_valid,
    input  logic m_ready,
    output logic [PAYLOAD_W-1:0] m_payload
);
    localparam integer OWNER_CHUNKS =
        (PAYLOAD_W + OWNER_CHUNK_W - 1) / OWNER_CHUNK_W;
    localparam integer OWNER_REGIONS =
        (OWNER_DISTRIBUTION_REPLICAS < 1) ? 1 :
        ((OWNER_DISTRIBUTION_REPLICAS > OWNER_CHUNKS) ? OWNER_CHUNKS :
         OWNER_DISTRIBUTION_REPLICAS);
    localparam integer OWNER_CHUNKS_PER_REGION =
        (OWNER_CHUNKS + OWNER_REGIONS - 1) / OWNER_REGIONS;

    // The first token is an explicit physical midpoint.  The global owner FSM
    // terminates here; a second, payload-local token stage then terminates at
    // each mux chunk.  This extra owner-acquire warm-up cycle does not add a
    // beat bubble once the owner is established, but it prevents one register
    // from having to sit simultaneously beside the global arbiter and a wide
    // payload bank.
    logic [OWNER_REGIONS-1:0] distribution_owner_valid_q;
    logic [OWNER_REGIONS-1:0] distribution_owner_id_q;
    logic control_owner_valid_q;
    logic control_owner_id_q;
    logic [OWNER_CHUNKS-1:0] payload_owner_valid_q;
    logic [OWNER_CHUNKS-1:0] payload_owner_id_q;
    logic [PAYLOAD_W-1:0] selected_payload;
    logic selected_valid;

    (* ram_style = "registers", shreg_extract = "no" *)
    logic [PAYLOAD_W-1:0] payload_q [0:1];
    logic wr_ptr_q;
    logic rd_ptr_q;
    logic [1:0] count_q;
    logic [1:0] count_next;
    (* keep = "true", max_fanout = 16 *) logic ingress_ready_q;
    logic push;
    logic pop;

    localparam integer EFF_OWNER_REGIONS = (STATIC_SINGLE_CLIENT != 0) ? 1 : OWNER_REGIONS;
    for (genvar owner_region = 0; owner_region < EFF_OWNER_REGIONS;
         owner_region = owner_region + 1) begin : g_distribution_owner_token
        (* keep_hierarchy = "yes", dont_touch = "yes" *)
        v5_p24_phase_owner_token u_distribution_owner_token (
            .clk(clk),
            .rst_n(rst_n),
            .clear(clear),
            .freeze(freeze),
            .phase_owner_valid(phase_owner_valid),
            .phase_owner_id(phase_owner_id),
            .local_owner_valid(
                distribution_owner_valid_q[owner_region]),
            .local_owner_id(distribution_owner_id_q[owner_region])
        );
    end

    (* keep_hierarchy = "yes", dont_touch = "yes" *)
    v5_p24_phase_owner_token u_control_owner_token (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear),
        .freeze(freeze),
        .phase_owner_valid(distribution_owner_valid_q[0]),
        .phase_owner_id(distribution_owner_id_q[0]),
        .local_owner_valid(control_owner_valid_q),
        .local_owner_id(control_owner_id_q)
    );

    for (genvar owner_chunk = 0; owner_chunk < OWNER_CHUNKS;
         owner_chunk = owner_chunk + 1) begin : g_payload_owner_token
        localparam integer OWNER_REGION =
            owner_chunk / OWNER_CHUNKS_PER_REGION;
        if (STATIC_SINGLE_CLIENT == 0) begin : g_dynamic_owner
        (* keep_hierarchy = "yes", dont_touch = "yes" *)
        v5_p24_phase_owner_token u_payload_owner_token (
            .clk(clk),
            .rst_n(rst_n),
            .clear(clear),
            .freeze(freeze),
            .phase_owner_valid(distribution_owner_valid_q[OWNER_REGION]),
            .phase_owner_id(distribution_owner_id_q[OWNER_REGION]),
            .local_owner_valid(payload_owner_valid_q[owner_chunk]),
            .local_owner_id(payload_owner_id_q[owner_chunk])
        );
        end else begin : g_static_owner
            assign payload_owner_valid_q[owner_chunk] = 1'b1;
            assign payload_owner_id_q[owner_chunk] = (STATIC_SINGLE_CLIENT == 2);
        end

        localparam integer CHUNK_LO = owner_chunk * OWNER_CHUNK_W;
        localparam integer CHUNK_W =
            ((CHUNK_LO + OWNER_CHUNK_W) <= PAYLOAD_W) ?
                OWNER_CHUNK_W : (PAYLOAD_W - CHUNK_LO);
        // Local copies update on the identical pop edge. They add no latency.
        // Preserve only these scalar registers against equivalent-register
        // merging, rather than preventing optimization of the payload bank.
        (* keep = "true", dont_touch = "true" *) logic local_read_pointer_q;
        always_ff @(posedge clk) begin
            if (!rst_n || clear) local_read_pointer_q <= 1'b0;
            else if (pop) local_read_pointer_q <= ~local_read_pointer_q;
        end
        assign m_payload[CHUNK_LO +: CHUNK_W] =
            local_read_pointer_q ? payload_q[1][CHUNK_LO +: CHUNK_W] :
                                   payload_q[0][CHUNK_LO +: CHUNK_W];
`ifdef V5_SIM_ASSERTS
        // synthesis translate_off
        always_ff @(posedge clk) if (rst_n && !clear &&
            local_read_pointer_q !== rd_ptr_q)
            $fatal(1,"READ_POINTER_REPLICA_DIVERGED");
        // synthesis translate_on
`endif
        assign selected_payload[CHUNK_LO +: CHUNK_W] =
            (payload_owner_valid_q[owner_chunk] &&
             payload_owner_id_q[owner_chunk]) ?
                s1_payload[CHUNK_LO +: CHUNK_W] :
                s0_payload[CHUNK_LO +: CHUNK_W];
    end

    assign selected_valid = control_owner_valid_q && !freeze && !clear &&
        (control_owner_id_q ? s1_valid : s0_valid);
    assign s0_ready = ingress_ready_q && control_owner_valid_q &&
                      !control_owner_id_q && !freeze && !clear;
    assign s1_ready = ingress_ready_q && control_owner_valid_q &&
                      control_owner_id_q && !freeze && !clear;
    assign m_valid = (count_q != 2'd0);

    assign push = selected_valid && ingress_ready_q;
    assign pop = m_valid && m_ready;

    always_comb begin
        count_next = count_q;
        unique case ({push, pop})
            2'b10: count_next = count_q + 2'd1;
            2'b01: count_next = count_q - 2'd1;
            default: count_next = count_q;
        endcase
    end

    // Occupancy and owner tokens discard speculative data on reset/clear.
    // An owned payload is never overwritten because local credit is false
    // when full; publication still requires the original qualified push.
    always_ff @(posedge clk) if (ingress_ready_q)
        payload_q[wr_ptr_q] <= selected_payload;

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            wr_ptr_q <= 1'b0;
            rd_ptr_q <= 1'b0;
            count_q <= 2'd0;
            ingress_ready_q <= 1'b1;
        end else begin
            if (push)
                wr_ptr_q <= ~wr_ptr_q;
            if (pop)
                rd_ptr_q <= ~rd_ptr_q;
            count_q <= count_next;
            ingress_ready_q <= (count_next != 2'd2);
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && (count_q > 2))
            $fatal(1, "V5_P24_DUAL_INGRESS_OCCUPANCY_OVERFLOW");
        if (rst_n && !clear &&
            (ingress_ready_q != (count_q != 2'd2)))
            $fatal(1, "V5_P24_DUAL_INGRESS_CREDIT_STATE_MISMATCH");
        if (rst_n && !clear && control_owner_valid_q &&
            (control_owner_id_q != phase_owner_id) && !freeze)
            $fatal(1, "V5_P24_DUAL_INGRESS_OWNER_PHASE_MISMATCH");
    end
    // synthesis translate_on
`endif
endmodule

// Production-intent phase-static compute fabric for the logical Conv and
// Transformer SNN cores.
//
// There is exactly one compact staged-weight buffer and exactly one local
// replay operator below this boundary.  Consequently the 24x32x10 = 7680-bit
// active weight row never crosses a client-selection mux.  The owner muxes
// only descriptor/control fields, AXI64 staging beats, activation responses,
// and completed result batches.
//
// Client 0 is the Conv endpoint and retains the physical 14-bit position ABI.
// Client 1 is the Transformer endpoint and uses an 8-bit position ABI which
// is zero-extended only at the unique operator boundary.  Ownership may
// change only after the selected endpoint declares quiescence and all staged,
// replay, and result transactions have drained.  Holding release_valid blocks
// new descriptors/activations/runs, while already-started streams and replay
// responses remain live so release cannot deadlock the drain.
module v5_p24_shared_replay_compute_fabric #(
    parameter integer CLIENT1_ONLY = 0,
    parameter integer CLIENT0_ONLY = 0,
    parameter integer USE_ALL_ACTIVE_BRAM = 0,
    // Geometry stays 48 groups so the verified native48 storage is retained.
    // Only the arithmetic alternative unused by the direct TF program is cut.
    parameter integer DISABLE_WINOGRAD_DATAPATH = 0,
    parameter integer ENABLE_DUAL_POSITION = 1,
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    // 2026-09-15: exact sparse high-bit correction and C16 paired components.
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 48,
    parameter integer MAX_POSITIONS = 12544,
    parameter integer CLIENT1_MAX_POSITIONS = 196,
    parameter integer MAX_GROUPS = 72,
    parameter integer MAX_OUTPUTS = 1000,
    parameter integer TILE_TAG_W = 16,
    parameter integer RESULT_FIFO_DEPTH = 32,
    parameter integer BROADCAST_GROUP_SIZE = 4,
    parameter integer DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_FULL_NATIVE_PRODUCT = 0,
    parameter integer NATIVE_PRODUCT_PE_COUNT = -1,
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 0,
    parameter integer ENABLE_TF_MASK_PREFETCH = 0,
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    parameter integer POS_W = 14,
    parameter integer CLIENT1_POS_W = 8,
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer CLIENT1_POSITION_COUNT_W =
        (CLIENT1_MAX_POSITIONS <= 1) ?
            1 : $clog2(CLIENT1_MAX_POSITIONS + 1),
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter integer OUTPUT_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1),
    parameter integer ENABLE_R9_DSP_PAIR = 0,
    parameter integer ENABLE_R8_ZERO_HOLD = 0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic clear_next,

    input  logic c0_acquire_valid,
    output logic c0_acquire_ready,
    output logic c0_grant,
    input  logic c0_release_valid,
    output logic c0_release_ready,
    input  logic c0_quiescent,
    input  logic c0_endpoint_fault,

    input  logic c0_stage_begin_valid,
    output logic c0_stage_begin_ready,
    input  logic [GROUP_COUNT_W-1:0] c0_stage_begin_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] c0_stage_begin_output_count,
    input  logic [TILE_TAG_W-1:0] c0_stage_begin_tile_tag,
    input  logic c0_stage_weight_valid,
    output logic c0_stage_weight_ready,
    input  logic [63:0] c0_stage_weight_data,
    input  logic c0_stage_weight_last,
    input  logic c0_stage_bias_valid,
    output logic c0_stage_bias_ready,
    input  logic [63:0] c0_stage_bias_data,
    input  logic c0_stage_bias_last,
    output logic c0_stage_done,
    output logic c0_stage_active,
    output logic c0_staged_ready,
    input  logic c0_activate_valid,
    output logic c0_activate_ready,
    output logic c0_copy_active,
    output logic c0_copy_done,

    input  logic c0_start_valid,
    output logic c0_start_ready,
    input  logic [POSITION_COUNT_W-1:0] c0_cfg_position_count,
    input  logic [GROUP_COUNT_W-1:0] c0_cfg_group_count,
    input  logic c0_cfg_depthwise,
    input  tri0  c0_cfg_dual_position,
    input logic c0_cfg_winograd_f23,
    input tri0 [2:0] wino_abl_ctrl,
    input  logic c0_cfg_activation_zero_group_skip,
    input  logic [OUTPUT_W-1:0] c0_cfg_output_base,
    input  logic [TILE_TAG_W-1:0] c0_cfg_tile_tag,
    output logic c0_busy,
    output logic c0_done,

    input  logic c0_group_mask_valid,
    output logic c0_group_mask_ready,
    input  logic [POS_W-1:0] c0_group_mask_position,
    input  logic [MAX_GROUPS-1:0] c0_group_mask_bits,

    output logic c0_activation_req_valid,
    input  logic c0_activation_req_ready,
    output logic [POS_W-1:0] c0_activation_req_position,
    output logic [GROUP_ADDR_W-1:0] c0_activation_req_group,
    input  logic c0_activation_rsp_valid,
    output logic c0_activation_rsp_ready,
    input  logic [POS_W-1:0] c0_activation_rsp_position,
    input  logic [GROUP_ADDR_W-1:0] c0_activation_rsp_group,
    input  logic [LANES*3-1:0] c0_activation_rsp_spike,
    input logic [LANES*6-1:0] c0_activation_rsp_winograd_spike,
    input logic [4:0] c0_activation_rsp_winograd_component,
    input  logic [LANES-1:0] c0_activation_rsp_lane_valid,
    input  logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        c0_activation_rsp_dw_spike,
    input  logic [PE_COUNT*LANES-1:0]
        c0_activation_rsp_pe_lane_valid,

    output logic c0_result_valid,
    input  logic c0_result_ready,
    output logic [POS_W-1:0] c0_result_position,
    output logic [OUTPUT_W-1:0] c0_result_output_base,
    output logic [TILE_TAG_W-1:0] c0_result_tile_tag,
    output logic [PE_COUNT-1:0] c0_result_pe_mask,
    output logic [PE_COUNT*BW_ACC-1:0] c0_result_acc,

    input  logic c1_acquire_valid,
    output logic c1_acquire_ready,
    output logic c1_grant,
    input  logic c1_release_valid,
    output logic c1_release_ready,
    input  logic c1_quiescent,
    input  logic c1_endpoint_fault,

    input  logic c1_stage_begin_valid,
    output logic c1_stage_begin_ready,
    input  logic [GROUP_COUNT_W-1:0] c1_stage_begin_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] c1_stage_begin_output_count,
    input  logic [TILE_TAG_W-1:0] c1_stage_begin_tile_tag,
    input  logic c1_stage_weight_valid,
    output logic c1_stage_weight_ready,
    input  logic [63:0] c1_stage_weight_data,
    input  logic c1_stage_weight_last,
    input  logic c1_stage_bias_valid,
    output logic c1_stage_bias_ready,
    input  logic [63:0] c1_stage_bias_data,
    input  logic c1_stage_bias_last,
    output logic c1_stage_done,
    output logic c1_stage_active,
    output logic c1_staged_ready,
    input  logic c1_activate_valid,
    output logic c1_activate_ready,
    output logic c1_copy_active,
    output logic c1_copy_done,

    input  logic c1_start_valid,
    output logic c1_start_ready,
    input  logic [CLIENT1_POSITION_COUNT_W-1:0]
        c1_cfg_position_count,
    input  logic [GROUP_COUNT_W-1:0] c1_cfg_group_count,
    input  logic c1_cfg_depthwise,
    input tri0 c1_cfg_dual_position,
    input logic c1_cfg_winograd_f23,
    input  logic [OUTPUT_W-1:0] c1_cfg_output_base,
    input  logic [TILE_TAG_W-1:0] c1_cfg_tile_tag,
    output logic c1_busy,
    output logic c1_done,

    input  logic c1_group_mask_valid,
    output logic c1_group_mask_ready,
    input  logic [CLIENT1_POS_W-1:0] c1_group_mask_position,
    input  logic [MAX_GROUPS-1:0] c1_group_mask_bits,

    output logic c1_activation_req_valid,
    input  logic c1_activation_req_ready,
    output logic [CLIENT1_POS_W-1:0] c1_activation_req_position,
    output logic [GROUP_ADDR_W-1:0] c1_activation_req_group,
    input  logic c1_activation_rsp_valid,
    output logic c1_activation_rsp_ready,
    input  logic [CLIENT1_POS_W-1:0] c1_activation_rsp_position,
    input  logic [GROUP_ADDR_W-1:0] c1_activation_rsp_group,
    input  logic [LANES*3-1:0] c1_activation_rsp_spike,
    input logic [LANES*6-1:0] c1_activation_rsp_winograd_spike,
    input logic [4:0] c1_activation_rsp_winograd_component,
    input  logic [LANES-1:0] c1_activation_rsp_lane_valid,
    input  logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        c1_activation_rsp_dw_spike,
    input  logic [PE_COUNT*LANES-1:0]
        c1_activation_rsp_pe_lane_valid,

    output logic c1_result_valid,
    output logic c1_result_follow_valid,
    input  logic c1_result_ready,
    output logic [CLIENT1_POS_W-1:0] c1_result_position,
    output logic [OUTPUT_W-1:0] c1_result_output_base,
    output logic [TILE_TAG_W-1:0] c1_result_tile_tag,
    output logic [PE_COUNT-1:0] c1_result_pe_mask,
    output logic [PE_COUNT*BW_ACC-1:0] c1_result_acc,

    output logic owner_valid,
    output logic owner_id,
    output logic pipeline_idle,
    output logic fault,
    output logic [63:0] owner_acquisitions,
    output logic [63:0] owner_releases,
    output logic [63:0] drain_wait_cycles,
    output logic [7:0] structural_operator_instances,
    output logic [7:0] structural_cluster_instances,
    output logic [7:0] structural_staged_buffer_instances,

    output logic [63:0] run_cycles,
    output logic [63:0] activation_requests,
    output logic [63:0] weight_replay_requests,
    output logic [63:0] joined_replay_groups,
    output logic [63:0] scalar_equivalent_groups,
    output logic [63:0] result_batches,
    output logic [63:0] source_join_wait_cycles,
    output logic [63:0] result_backpressure_cycles
);
    localparam integer CUT_STATIC_CLIENT = (CLIENT1_ONLY != 0) ? 2 : ((CLIENT0_ONLY != 0) ? 1 : 0);
    // 25-tap build: all spikes travel on dw_spike and the lane mask as 49 fields on the winograd port.
    localparam bit SHARE_BUS = (DW_TAPS_PER_PE == 25) && (LANES == 32) && (PE_COUNT == 24);
    localparam integer RSP_SPIKE_W = SHARE_BUS ? 1 : LANES*3, RSP_WINO_W = SHARE_BUS ? 49 : LANES*6, RSP_MASK_W = SHARE_BUS ? 1 : PE_COUNT*LANES;
    generate if (SHARE_BUS && (CUT_STATIC_CLIENT != 1)) begin : g_bad_share $error("Shared response bus needs CLIENT0_ONLY"); end endgenerate
    typedef enum logic [1:0] {
        OWNER_NONE = 2'd0,
        OWNER_C0   = 2'd1,
        OWNER_C1   = 2'd2
    } owner_t;

    owner_t owner_q;
    logic fault_q;
    logic fault_active;

    logic resource_clear;
    logic cut_resource_clear;
    logic cut_freeze;
    logic resource_fault_abort_clear;
    logic resource_idle;
    logic release_c0_fire;
    logic release_c1_fire;
    logic release_cleanup_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 16 *)
    logic cut_cleanup_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 16 *)
    logic buffer_cleanup_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 16 *)
    logic operator_cleanup_q;
    logic cleanup_active;
    (* keep = "true", max_fanout = 8 *) logic release_drained_q;
    logic release_drained_owner_q;
    // Release drain is certified from one aligned, registered snapshot of
    // four local resource partitions.  The partition registers are refreshed
    // together (they are not sticky "ever idle" bits), so a token moving
    // between partitions cannot manufacture a false all-idle certificate.
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic release_epoch_active_q;
    logic release_epoch_owner_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic release_endpoint_idle_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic release_control_idle_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic release_compute_idle_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic release_cut_idle_q;
    logic release_request_valid_now;
    logic release_request_owner_now;
    logic release_endpoint_idle_now;
    logic release_control_idle_now;
    logic release_compute_idle_now;
    logic release_cut_idle_now;
    logic selected_endpoint_fault;
    logic ingress_fault_block;
    logic c0_ingress_fault_block;
    logic c1_ingress_fault_block;
    logic start_ingress_fault_block;
    logic activate_ingress_fault_block;
    logic activate_token_endpoint_fault;
    logic stage_cut_owner_fault;
    logic activation_cut_owner_fault;
    logic result_cut_owner_fault;
    logic start_cut_owner_fault;
    logic completion_protocol_fault;
    logic owner_state_fault;
    // Each physical fault source ends at a local event register before the
    // sticky global reduction.  The registered event OR remains a one-cycle
    // externally visible stop without placing endpoint/operator/cut compare
    // cones on one shared fault register D input.
    (* keep = "true", max_fanout = 8 *) logic endpoint_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic stage_owner_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic activation_owner_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic result_owner_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic start_owner_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic completion_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic operator_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic staged_buffer_fault_event_q;
    (* keep = "true", max_fanout = 8 *) logic owner_state_fault_event_q;
    logic fault_event;
    // A command accepted by the unique operator remains outstanding through
    // its op_done pulse and the subsequent cut-drain completion handshake.
    // This closes the otherwise-idle release window before
    // completion_pending_q becomes visible.
    logic start_outstanding_q;
    logic active_run_owner_q;
    logic completion_pending_q;
    logic completion_drained;
    logic c0_done_q;
    logic c1_done_q;
    logic wb_stage_begin_valid;
    logic wb_stage_begin_ready;
    logic [GROUP_COUNT_W-1:0] wb_stage_begin_group_count;
    logic [OUTPUT_COUNT_W-1:0] wb_stage_begin_output_count;
    logic [TILE_TAG_W-1:0] wb_stage_begin_tile_tag;
    logic wb_stage_begin_tail_sidecar;
    logic wb_stage_weight_valid;
    logic wb_stage_weight_ready;
    logic [63:0] wb_stage_weight_data;
    logic wb_stage_weight_last;
    logic wb_stage_bias_valid;
    logic wb_stage_bias_ready;
    logic [63:0] wb_stage_bias_data;
    logic wb_stage_bias_last;
    logic wb_stage_done;
    logic wb_stage_active;
    logic wb_staged_ready;
    logic activate_token_s_valid;
    logic activate_token_s_ready;
    logic activate_token_s_owner;
    logic activate_token_push;
    logic activate_token_pop;
    logic c0_activate_ingress_valid_q;
    logic c1_activate_ingress_valid_q;
    logic c0_activate_ingress_push;
    logic c1_activate_ingress_push;
    logic c0_activate_ingress_slot_ready;
    logic c1_activate_ingress_slot_ready;
    (* keep = "true", max_fanout = 8 *) logic activate_token_valid_q;
    (* keep = "true", max_fanout = 8 *) logic activate_token_owner_q;
    logic activate_token_owner_fault;
    logic wb_activate_valid;
    logic wb_activate_ready;
    logic wb_copy_active;
    logic wb_copy_done;
    logic wb_protocol_fault;
    logic wb_active_valid;
    logic [PE_COUNT-1:0] wb_active_pe_mask;
    logic [GROUP_COUNT_W-1:0] wb_active_group_count;
    logic [TILE_TAG_W-1:0] wb_active_tile_tag;
    logic wb_tail_active_valid;
    logic [GROUP_COUNT_W-1:0] wb_tail_active_group_count;
    logic [TILE_TAG_W-1:0] wb_tail_active_tile_tag;
    logic wb_tail_replay_req_valid;
    logic wb_tail_replay_req_ready;
    logic [GROUP_ADDR_W-1:0] wb_tail_replay_req_group;
    logic wb_tail_replay_rsp_valid;
    logic wb_tail_replay_rsp_ready;
    logic [8*LANES*BW_W-1:0] wb_tail_replay_rsp_weight;
    logic [8*BW_BIAS-1:0] wb_tail_replay_rsp_bias;
    logic [7:0] wb_tail_replay_rsp_pe_mask;
    logic [GROUP_ADDR_W-1:0] wb_tail_replay_rsp_group;
    logic wb_tail_replay_rsp_last_group;
    logic [TILE_TAG_W-1:0] wb_tail_replay_rsp_tile_tag;

    logic op_start_valid;
    logic op_start_ready;
    logic [POSITION_COUNT_W-1:0] op_cfg_position_count;
    logic [GROUP_COUNT_W-1:0] op_cfg_group_count;
    logic op_cfg_depthwise;
    logic [OUTPUT_W-1:0] op_cfg_output_base;
    logic [TILE_TAG_W-1:0] op_cfg_tile_tag;
    logic op_busy;
    logic op_done;
    logic op_fault;
    logic op_cfg_activation_zero_group_skip;
    logic op_cfg_op05_p24p8_e32;
    logic op05_start_candidate;
    logic op05_residency_certificate;
    logic op05_start_certificate_fault;
    logic op05_run_active_q;
    logic op_group_mask_valid;
    logic op_group_mask_ready;
    logic [POS_W-1:0] op_group_mask_position;
    logic [MAX_GROUPS-1:0] op_group_mask_bits;

    logic op_activation_req_valid;
    logic op_activation_req_ready;
    logic [POS_W-1:0] op_activation_req_position;
    logic [GROUP_ADDR_W-1:0] op_activation_req_group;
    logic op_activation_rsp_valid;
    logic op_activation_rsp_ready;
    logic [POS_W-1:0] op_activation_rsp_position;
    logic [GROUP_ADDR_W-1:0] op_activation_rsp_group;
    logic [LANES*3-1:0] op_activation_rsp_spike;
    logic [LANES-1:0] op_activation_rsp_lane_valid;
    logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0]
        op_activation_rsp_dw_spike;
    logic [PE_COUNT*LANES-1:0]
        op_activation_rsp_pe_lane_valid;

    logic wb_replay_req_valid;
    logic wb_replay_req_ready;
    logic [GROUP_ADDR_W-1:0] wb_replay_req_group;
    logic wb_replay_rsp_valid;
    logic wb_replay_rsp_ready;
    // The only 7680-bit active weight row is internal to this fabric.
    logic [PE_COUNT*LANES*BW_W-1:0] wb_replay_rsp_weight;
    wire [PE_COUNT*LANES*2-1:0] wb_replay_rsp_restore;
    logic [PE_COUNT*BW_BIAS-1:0] wb_replay_rsp_bias;
    logic [PE_COUNT-1:0] wb_replay_rsp_pe_mask;
    logic [GROUP_ADDR_W-1:0] wb_replay_rsp_group;
    logic wb_replay_rsp_last_group;
    logic [TILE_TAG_W-1:0] wb_replay_rsp_tile_tag;

    logic op_result_valid;
    logic op_result_ready;
    logic [POS_W-1:0] op_result_position;
    logic [OUTPUT_W-1:0] op_result_output_base;
    logic [TILE_TAG_W-1:0] op_result_tile_tag;
    logic [PE_COUNT-1:0] op_result_pe_mask;
    logic [PE_COUNT*BW_ACC-1:0] op_result_acc;

    typedef struct packed {
        logic owner;
        logic [POS_W-1:0] position;
        logic [GROUP_ADDR_W-1:0] group_id;
    } activation_req_payload_t;

    typedef struct packed {
        logic owner;
        logic [POS_W-1:0] position;
        logic [MAX_GROUPS-1:0] bits;
    } group_mask_payload_t;

    typedef struct packed {
        logic owner;
        logic [POS_W-1:0] position;
        logic [GROUP_ADDR_W-1:0] group_id;
        logic [RSP_SPIKE_W-1:0] spike;
        logic [RSP_WINO_W-1:0] winograd_spike;
        logic [4:0] winograd_component;
        logic [LANES-1:0] lane_valid;
        logic [PE_COUNT*DW_TAPS_PER_PE*3-1:0] dw_spike;
        logic [RSP_MASK_W-1:0] pe_lane_valid;
    } activation_rsp_payload_t;

    typedef struct packed {
        logic owner;
        logic [POS_W-1:0] position;
        logic [OUTPUT_W-1:0] output_base;
        logic [TILE_TAG_W-1:0] tile_tag;
        logic [PE_COUNT-1:0] pe_mask;
        logic [PE_COUNT*BW_ACC-1:0] acc;
    } result_payload_t;

    typedef struct packed {
        logic owner;
        logic last;
        logic [63:0] data;
    } stage_beat_payload_t;

    typedef struct packed {
        logic owner;
        logic [GROUP_COUNT_W-1:0] group_count;
        logic [OUTPUT_COUNT_W-1:0] output_count;
        logic [TILE_TAG_W-1:0] tile_tag;
    } stage_begin_payload_t;

    // A run descriptor crosses a dedicated one-entry registered command cut.
    // Start traffic is sparse (one command per complete operator run), so a
    // one-cycle refill bubble has no throughput cost.  More importantly, the
    // owner/fault/client mux no longer reaches the operator state registers in
    // the same cycle.
    typedef struct packed {
        logic owner;
        logic [POSITION_COUNT_W-1:0] position_count;
        logic [GROUP_COUNT_W-1:0] group_count;
        logic depthwise;
        logic dual_position;
        logic winograd_f23;
        logic activation_zero_group_skip;
        logic [OUTPUT_W-1:0] output_base;
        logic [TILE_TAG_W-1:0] tile_tag;
    } start_cmd_payload_t;

    start_cmd_payload_t start_cmd_payload_q;
    start_cmd_payload_t c0_start_ingress_payload_q;
    start_cmd_payload_t c1_start_ingress_payload_q;
    logic start_cmd_valid_q;
    logic c0_run_admitted_q;
    logic c1_run_admitted_q;
    logic start_cmd_push;
    logic start_cmd_pop;
    logic start_cmd_ingress_ready;
    logic c0_start_ingress_valid_q;
    logic c1_start_ingress_valid_q;
    logic c0_start_ingress_push;
    logic c1_start_ingress_push;
    logic c0_start_ingress_slot_ready;
    logic c1_start_ingress_slot_ready;

    stage_begin_payload_t stage_begin_c0_payload;
    stage_begin_payload_t stage_begin_c1_payload;
    stage_begin_payload_t stage_begin_cut_m_payload;
    logic stage_begin_cut_m_valid;
    logic stage_begin_c0_ready_raw;
    logic stage_begin_c1_ready_raw;

    stage_beat_payload_t stage_weight_c0_payload;
    stage_beat_payload_t stage_weight_c1_payload;
    stage_beat_payload_t stage_weight_cut_m_payload;
    logic stage_weight_cut_m_valid;
    logic stage_weight_c0_ready_raw;
    logic stage_weight_c1_ready_raw;

    stage_beat_payload_t stage_bias_c0_payload;
    stage_beat_payload_t stage_bias_c1_payload;
    stage_beat_payload_t stage_bias_cut_m_payload;
    logic stage_bias_cut_m_valid;
    logic stage_bias_c0_ready_raw;
    logic stage_bias_c1_ready_raw;

    activation_req_payload_t activation_req_cut_s_payload;
    activation_req_payload_t activation_req_cut_m_payload;
    logic activation_req_cut_s_valid;
    logic activation_req_cut_s_ready;
    logic activation_req_cut_m_valid;
    logic activation_req_cut_m_ready;

    activation_rsp_payload_t activation_rsp_c0_payload;
    activation_rsp_payload_t activation_rsp_c1_payload;
    activation_rsp_payload_t activation_rsp_cut_m_payload;
    logic activation_rsp_cut_m_valid;
    logic activation_rsp_c0_ready_raw;
    logic activation_rsp_c1_ready_raw;

    group_mask_payload_t group_mask_cut_s_payload;
    group_mask_payload_t group_mask_cut_m_payload;
    logic group_mask_cut_s_valid;
    logic group_mask_cut_s_ready;
    logic group_mask_cut_m_valid;
    logic group_mask_cut_m_ready;

    result_payload_t result_cut_s_payload;
    result_payload_t result_cut_m_payload;
    logic result_cut_s_valid;
    logic result_cut_s_ready;
    logic result_cut_m_valid;
    logic result_cut_m_ready;

    assign owner_valid = (owner_q != OWNER_NONE);
    assign owner_id = (owner_q == OWNER_C1);
    assign c0_grant = (owner_q == OWNER_C0);
    assign c1_grant = (owner_q == OWNER_C1);
    // Local event registers are the first diagnostic cuts.  Exposing their
    // small registered reduction in fault_active preserves the original
    // one-cycle externally visible stop; fault_q makes it sticky on the
    // following edge.
    wire fault_event_grp0 =
        endpoint_fault_event_q ||
        stage_owner_fault_event_q ||
        activation_owner_fault_event_q ||
        result_owner_fault_event_q;
    wire fault_event_grp1 =
        start_owner_fault_event_q ||
        completion_fault_event_q ||
        operator_fault_event_q ||
        staged_buffer_fault_event_q ||
        owner_state_fault_event_q;
    assign fault_event = fault_event_grp0 || fault_event_grp1;
    // Direct sticky group registers collapse (fault_q || OR_9(*_fault_event_q))
    // from 3 post-flop LUT levels + fo=27/fo=24 down to a 2-bit OR that packs
    // directly into each consumer LUT5/LUT6 while remaining 100% cycle-identical.
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_grp0_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_grp1_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_ing_grp0_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_ing_grp1_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_req_rsp_grp0_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_req_rsp_grp1_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_done_grp0_q;
    (* keep = "true", equivalent_register_removal = "no", shreg_extract = "no" *)
    logic fault_sticky_done_grp1_q;
    assign fault_active = fault_sticky_grp0_q || fault_sticky_grp1_q;
    wire fault_active_ingress =
        fault_sticky_ing_grp0_q || fault_sticky_ing_grp1_q;
    wire fault_active_req_rsp =
        fault_sticky_req_rsp_grp0_q || fault_sticky_req_rsp_grp1_q;
    wire fault_active_c0_done =
        fault_sticky_done_grp0_q || fault_sticky_done_grp1_q;
    wire fault_active_c1_done =
        fault_sticky_done_grp0_q || fault_sticky_done_grp1_q;
    // 26101943: the response-valid cut below owns the worst synthesis path
    // (start_owner_fault_event_q -> ... -> activation_request_cut CE, 12 levels,
    // 82% route). Gating it with a registered copy of fault_active splits the
    // chain; the immediate fault_active still drives every state/freeze term, so
    // only the suppression of one already-presented response moves by one edge.
    logic fault_gate_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) fault_gate_q <= 1'b0;
        else fault_gate_q <= fault_active;
    end
    assign fault = fault_active;

    // Stage descriptors, weights and biases cross phase-local dual-source
    // ingress cuts before reaching the unique staged BRAM.  The owner tag is
    // carried with every accepted transaction, while the global owner FSM
    // drives only local phase-token registers inside each ingress shell.
    assign stage_begin_c0_payload = {
        1'b0, c0_stage_begin_group_count, c0_stage_begin_output_count,
        c0_stage_begin_tile_tag
    };
    assign stage_begin_c1_payload = {
        1'b1, c1_stage_begin_group_count, c1_stage_begin_output_count,
        c1_stage_begin_tile_tag
    };
    assign stage_weight_c0_payload = {
        1'b0, c0_stage_weight_last, c0_stage_weight_data
    };
    assign stage_weight_c1_payload = {
        1'b1, c1_stage_weight_last, c1_stage_weight_data
    };
    assign stage_bias_c0_payload = {
        1'b0, c0_stage_bias_last, c0_stage_bias_data
    };
    assign stage_bias_c1_payload = {
        1'b1, c1_stage_bias_last, c1_stage_bias_data
    };

    assign wb_stage_begin_valid = stage_begin_cut_m_valid;
    assign wb_stage_begin_group_count =
        stage_begin_cut_m_payload.group_count;
    assign wb_stage_begin_output_count =
        stage_begin_cut_m_payload.output_count;
    assign wb_stage_begin_tile_tag = stage_begin_cut_m_payload.tile_tag;
    assign wb_stage_begin_tail_sidecar =
        (ENABLE_OP05_P24P8_E32 != 0) &&
        !stage_begin_cut_m_payload.owner &&
        (stage_begin_cut_m_payload.group_count ==
         GROUP_COUNT_W'(36)) &&
        (stage_begin_cut_m_payload.output_count ==
         OUTPUT_COUNT_W'(8)) &&
        (stage_begin_cut_m_payload.tile_tag ==
         TILE_TAG_W'(16'h0501));
    assign wb_stage_weight_valid = stage_weight_cut_m_valid;
    assign wb_stage_weight_data = stage_weight_cut_m_payload.data;
    assign wb_stage_weight_last = stage_weight_cut_m_payload.last;
    assign wb_stage_bias_valid = stage_bias_cut_m_valid;
    assign wb_stage_bias_data = stage_bias_cut_m_payload.data;
    assign wb_stage_bias_last = stage_bias_cut_m_payload.last;

    assign c0_stage_begin_ready = c0_grant && stage_begin_c0_ready_raw &&
                                  !c0_release_valid &&
                                  !c0_ingress_fault_block;
    assign c1_stage_begin_ready = c1_grant && stage_begin_c1_ready_raw &&
                                  !c1_release_valid &&
                                  !c1_ingress_fault_block;
    assign c0_stage_weight_ready = c0_grant && stage_weight_c0_ready_raw &&
        (!c0_release_valid || wb_stage_active) &&
        !c0_ingress_fault_block;
    assign c1_stage_weight_ready = c1_grant && stage_weight_c1_ready_raw &&
        (!c1_release_valid || wb_stage_active) &&
        !c1_ingress_fault_block;
    assign c0_stage_bias_ready = c0_grant && stage_bias_c0_ready_raw &&
        (!c0_release_valid || wb_stage_active) &&
        !c0_ingress_fault_block;
    assign c1_stage_bias_ready = c1_grant && stage_bias_c1_ready_raw &&
        (!c1_release_valid || wb_stage_active) &&
        !c1_ingress_fault_block;

    assign activation_rsp_c0_payload = {
        1'b0, c0_activation_rsp_position, c0_activation_rsp_group,
        RSP_SPIKE_W'(c0_activation_rsp_spike), RSP_WINO_W'(c0_activation_rsp_winograd_spike),
        c0_activation_rsp_winograd_component, c0_activation_rsp_lane_valid,
        c0_activation_rsp_dw_spike, RSP_MASK_W'(c0_activation_rsp_pe_lane_valid)
    };
    assign activation_rsp_c1_payload = {
        1'b1, POS_W'(c1_activation_rsp_position),
        c1_activation_rsp_group, RSP_SPIKE_W'(c1_activation_rsp_spike),
        RSP_WINO_W'(c1_activation_rsp_winograd_spike), c1_activation_rsp_winograd_component,
        c1_activation_rsp_lane_valid, c1_activation_rsp_dw_spike,
        RSP_MASK_W'(c1_activation_rsp_pe_lane_valid)
    };
    assign c0_activation_rsp_ready = c0_grant &&
                                     activation_rsp_c0_ready_raw &&
                                     !c0_ingress_fault_block;
    assign c1_activation_rsp_ready = c1_grant &&
                                     activation_rsp_c1_ready_raw &&
                                     !fault_active;

    // G2 extends the exact activation mask sidecar to the resident
    // Transformer endpoint.  The owner tag crosses the same registered cut
    // as the payload, preventing a stale certificate from reaching the next
    // owner's operator run.
    assign group_mask_cut_s_valid =
        ((((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) ||
           (ENABLE_G2_EXACT_EVENT_SUPPORT != 0)) &&
          c0_group_mask_valid && c0_grant && !c0_release_valid &&
          !c0_ingress_fault_block) ||
         (((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) || (ENABLE_TF_MASK_PREFETCH != 0)) &&
          c1_group_mask_valid && c1_grant &&
          (!c1_release_valid || ((ENABLE_TF_MASK_PREFETCH != 0) && start_outstanding_q)) &&
          !c1_ingress_fault_block));
    assign group_mask_cut_s_payload = c1_grant ? {
        1'b1, {{(POS_W-CLIENT1_POS_W){1'b0}}, c1_group_mask_position},
        c1_group_mask_bits
    } : {
        1'b0, c0_group_mask_position, c0_group_mask_bits
    };
    assign c0_group_mask_ready =
        ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) ||
         (ENABLE_G2_EXACT_EVENT_SUPPORT != 0)) && c0_grant &&
        !c0_release_valid && group_mask_cut_s_ready &&
        !c0_ingress_fault_block;
    assign c1_group_mask_ready =
        ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) || (ENABLE_TF_MASK_PREFETCH != 0)) && c1_grant &&
        (!c1_release_valid || ((ENABLE_TF_MASK_PREFETCH != 0) && start_outstanding_q)) && group_mask_cut_s_ready &&
        !c1_ingress_fault_block;
    assign op_group_mask_valid = group_mask_cut_m_valid;
    assign op_group_mask_position = group_mask_cut_m_payload.position;
    assign op_group_mask_bits = group_mask_cut_m_payload.bits;
    assign group_mask_cut_m_ready = op_group_mask_ready;

    // Request, response and result all cross a registered two-entry cut.  The
    // owner bit travels with every transaction even though ownership is phase
    // static; this makes a stale transaction detectable instead of silently
    // routing it to the next Core.
    // Once the operator has presented an internal transaction, top-level
    // fault shielding must not feed back into its ready path.  Accepted
    // requests/results may retire into their local cuts after a fault while
    // the client-facing mux below continues to suppress their visibility.
    assign activation_req_cut_s_valid = op_activation_req_valid;
    assign activation_req_cut_s_payload = {
        active_run_owner_q, op_activation_req_position,
        op_activation_req_group
    };
    assign op_activation_req_ready = activation_req_cut_s_ready;
    assign activation_req_cut_m_ready =
        activation_req_cut_m_payload.owner ?
            c1_activation_req_ready : c0_activation_req_ready;

    assign op_activation_rsp_valid = activation_rsp_cut_m_valid;
    assign op_activation_rsp_position =
        activation_rsp_cut_m_payload.position;
    assign op_activation_rsp_group =
        activation_rsp_cut_m_payload.group_id;
    assign op_activation_rsp_spike = (LANES*3)'(activation_rsp_cut_m_payload.spike);
    assign op_activation_rsp_lane_valid =
        activation_rsp_cut_m_payload.lane_valid;
    assign op_activation_rsp_dw_spike =
        activation_rsp_cut_m_payload.dw_spike;
    assign op_activation_rsp_pe_lane_valid =
        (PE_COUNT*LANES)'(activation_rsp_cut_m_payload.pe_lane_valid);

    assign result_cut_s_valid = op_result_valid;
    assign result_cut_s_payload = {
        active_run_owner_q, op_result_position, op_result_output_base,
        op_result_tile_tag, op_result_pe_mask, op_result_acc
    };
    assign op_result_ready = result_cut_s_ready;
    assign result_cut_m_ready = result_cut_m_payload.owner ?
        c1_result_ready : c0_result_ready;
    logic result_cut_follow_valid;
    // A retiring C1 head may keep its presentation token when another beat
    // will own the head immediately after that edge. Ownership cannot change
    // until the result cut drains (release_cut_idle_now).
    assign c1_result_follow_valid = c1_result_valid && result_cut_follow_valid;

    (* keep_hierarchy = "yes" *)
    v5_p24_phase_local_dual_ingress_elastic2 #(
        .PAYLOAD_W($bits(stage_begin_payload_t)),
        .OWNER_CHUNK_W(64),
        .STATIC_SINGLE_CLIENT(CUT_STATIC_CLIENT)
    ) u_stage_begin_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .freeze(cut_freeze),
        .phase_owner_valid(owner_valid),
        .phase_owner_id(owner_id),
        .s0_valid(c0_stage_begin_valid && !c0_release_valid &&
                  !c0_ingress_fault_block),
        .s0_ready(stage_begin_c0_ready_raw),
        .s0_payload(stage_begin_c0_payload),
        .s1_valid(c1_stage_begin_valid && !c1_release_valid &&
                  !c1_ingress_fault_block),
        .s1_ready(stage_begin_c1_ready_raw),
        .s1_payload(stage_begin_c1_payload),
        .m_valid(stage_begin_cut_m_valid),
        .m_ready(wb_stage_begin_ready),
        .m_payload(stage_begin_cut_m_payload)
    );

    (* keep_hierarchy = "yes" *)
    v5_p24_phase_local_dual_ingress_elastic2 #(
        .PAYLOAD_W($bits(stage_beat_payload_t)),
        .OWNER_CHUNK_W(16),
        .STATIC_SINGLE_CLIENT(CUT_STATIC_CLIENT)
    ) u_stage_weight_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .freeze(cut_freeze),
        .phase_owner_valid(owner_valid),
        .phase_owner_id(owner_id),
        .s0_valid(c0_stage_weight_valid &&
            (!c0_release_valid || wb_stage_active) &&
            !c0_ingress_fault_block),
        .s0_ready(stage_weight_c0_ready_raw),
        .s0_payload(stage_weight_c0_payload),
        .s1_valid(c1_stage_weight_valid &&
            (!c1_release_valid || wb_stage_active) &&
            !c1_ingress_fault_block),
        .s1_ready(stage_weight_c1_ready_raw),
        .s1_payload(stage_weight_c1_payload),
        .m_valid(stage_weight_cut_m_valid),
        .m_ready(wb_stage_weight_ready),
        .m_payload(stage_weight_cut_m_payload)
    );

    (* keep_hierarchy = "yes" *)
    v5_p24_phase_local_dual_ingress_elastic2 #(
        .PAYLOAD_W($bits(stage_beat_payload_t)),
        .OWNER_CHUNK_W(16),
        .STATIC_SINGLE_CLIENT(CUT_STATIC_CLIENT)
    ) u_stage_bias_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .freeze(cut_freeze),
        .phase_owner_valid(owner_valid),
        .phase_owner_id(owner_id),
        .s0_valid(c0_stage_bias_valid &&
            (!c0_release_valid || wb_stage_active) &&
            !c0_ingress_fault_block),
        .s0_ready(stage_bias_c0_ready_raw),
        .s0_payload(stage_bias_c0_payload),
        .s1_valid(c1_stage_bias_valid &&
            (!c1_release_valid || wb_stage_active) &&
            !c1_ingress_fault_block),
        .s1_ready(stage_bias_c1_ready_raw),
        .s1_payload(stage_bias_c1_payload),
        .m_valid(stage_bias_cut_m_valid),
        .m_ready(wb_stage_bias_ready),
        .m_payload(stage_bias_cut_m_payload)
    );

    // 261018: the shared decomposer must accept or reject each activation
    // request from the request payload itself (address/group contract), so the
    // read-pointer-selected payload bank put the LUTRAM read of a wide payload
    // in the p3 context store's response enable cone.  The head/tail variant
    // holds the visible entry in head_payload_q, which is occupancy- and
    // credit-equivalent to v5_p24_ready_cut_elastic2 but exposes a registered
    // payload instead of a pointer-selected bank.
    (* keep_hierarchy = "soft" *)
    v5_p24_ready_cut_head_tail2 #(
        .PAYLOAD_W($bits(activation_req_payload_t))
    ) u_activation_request_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .s_valid(activation_req_cut_s_valid),
        .s_ready(activation_req_cut_s_ready),
        .s_payload(activation_req_cut_s_payload),
        .m_valid(activation_req_cut_m_valid),
        .m_ready(activation_req_cut_m_ready),
        .m_payload(activation_req_cut_m_payload)
    );

    (* keep_hierarchy = "soft" *)
    v5_p24_ready_cut_elastic2 #(
        .PAYLOAD_W($bits(group_mask_payload_t))
    ) u_group_mask_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .s_valid(group_mask_cut_s_valid),
        .s_ready(group_mask_cut_s_ready),
        .s_payload(group_mask_cut_s_payload),
        .m_valid(group_mask_cut_m_valid),
        .m_ready(group_mask_cut_m_ready),
        .m_payload(group_mask_cut_m_payload)
    );

    (* keep_hierarchy = "yes" *)
    v5_p24_phase_local_dual_ingress_elastic2 #(
        .PAYLOAD_W($bits(activation_rsp_payload_t)),
        .OWNER_CHUNK_W(32),
        .OWNER_DISTRIBUTION_REPLICAS(4),
        .STATIC_SINGLE_CLIENT(CUT_STATIC_CLIENT)
    ) u_activation_response_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .freeze(cut_freeze),
        .phase_owner_valid(owner_valid),
        .phase_owner_id(owner_id),
        .s0_valid(c0_activation_rsp_valid && !c0_ingress_fault_block),
        .s0_ready(activation_rsp_c0_ready_raw),
        .s0_payload(activation_rsp_c0_payload),
        // Client 1 terminates its raw endpoint-fault cone at the registered
        // fault_active boundary.  One response already presented on the raw
        // endpoint-fault edge may enter this local two-entry cut; fault_active
        // suppresses every later ingress/public handshake and clear discards
        // the retained beat during fault recovery.
        .s1_valid(c1_activation_rsp_valid && !fault_gate_q),
        .s1_ready(activation_rsp_c1_ready_raw),
        .s1_payload(activation_rsp_c1_payload),
        .m_valid(activation_rsp_cut_m_valid),
        .m_ready(op_activation_rsp_ready),
        .m_payload(activation_rsp_cut_m_payload)
    );

    (* keep_hierarchy = "soft" *)
    v5_p24_result_ready_ring2 #(
        .PAYLOAD_W($bits(result_payload_t))
    ) u_result_cut (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cut_resource_clear),
        .s_valid(result_cut_s_valid),
        .s_ready(result_cut_s_ready),
        .s_payload(result_cut_s_payload),
        .m_valid(result_cut_m_valid),
        .m_ready(result_cut_m_ready),
        .m_payload(result_cut_m_payload),
        .m_follow_valid(result_cut_follow_valid)
    );

    assign structural_operator_instances = 8'd1;
    assign structural_cluster_instances = 8'd4;
    assign structural_staged_buffer_instances = 8'd1;

    // Keep the exact aggregate idle expression for acquisition and external
    // observability.  Release uses the same terms split into shallow local
    // partitions, then combines only their previous-cycle aligned snapshot.
    assign release_control_idle_now =
        !c0_start_ingress_valid_q &&
        !c1_start_ingress_valid_q &&
        !c0_activate_ingress_valid_q &&
        !c1_activate_ingress_valid_q &&
        !start_cmd_valid_q && !start_outstanding_q &&
        !activate_token_valid_q && !completion_pending_q;
    assign release_compute_idle_now =
        !op_busy && !op_result_valid &&
        !wb_stage_active && !wb_copy_active &&
        !wb_replay_rsp_valid && !wb_tail_replay_rsp_valid;
    assign release_cut_idle_now =
        !stage_begin_cut_m_valid &&
        !stage_weight_cut_m_valid &&
        !stage_bias_cut_m_valid &&
        !activation_req_cut_m_valid &&
        !activation_rsp_cut_m_valid &&
        !group_mask_cut_m_valid &&
        !result_cut_m_valid;
    assign resource_idle = !c0_start_ingress_valid_q &&
                           !c1_start_ingress_valid_q &&
                           !c0_activate_ingress_valid_q &&
                           !c1_activate_ingress_valid_q &&
                           !start_cmd_valid_q && !start_outstanding_q &&
                           !op_busy && !op_result_valid &&
                           !wb_stage_active && !wb_copy_active &&
                           !wb_replay_rsp_valid &&
                           !wb_tail_replay_rsp_valid &&
                           !stage_begin_cut_m_valid &&
                           !stage_weight_cut_m_valid &&
                           !stage_bias_cut_m_valid &&
                           !activate_token_valid_q &&
                           !activation_req_cut_m_valid &&
                           !activation_rsp_cut_m_valid &&
                           !group_mask_cut_m_valid &&
                           !result_cut_m_valid &&
                           !completion_pending_q;
    assign pipeline_idle = resource_idle;

    // op_done only means that the operator accepted its last result into the
    // registered result cut.  The owning Core must not see done until every
    // request/response/result transaction belonging to that run has crossed
    // the cut.  start_outstanding_q deliberately does not participate in
    // completion_drained: it is the release/start guard and is cleared only
    // after this drain condition retires the completion, so including it here
    // would create a self-deadlock.
    assign completion_drained = !c0_start_ingress_valid_q &&
        !c1_start_ingress_valid_q && !c0_activate_ingress_valid_q &&
        !c1_activate_ingress_valid_q && !start_cmd_valid_q &&
        !op_busy && !op_result_valid &&
        !wb_tail_replay_rsp_valid &&
        !activate_token_valid_q &&
        !activation_req_cut_m_valid &&
        !activation_rsp_cut_m_valid && !group_mask_cut_m_valid &&
        !result_cut_m_valid;
    assign completion_protocol_fault =
        (op_done &&
         (!start_outstanding_q || completion_pending_q || !owner_valid ||
          (active_run_owner_q != owner_id))) ||
        (start_outstanding_q &&
         (!owner_valid || (active_run_owner_q != owner_id))) ||
        (completion_pending_q && !start_outstanding_q);

    assign c0_acquire_ready = rst_n && !clear && !cleanup_active &&
                              !fault_active &&
                              (owner_q == OWNER_NONE) && resource_idle;
    assign c1_acquire_ready = rst_n && !clear && !cleanup_active &&
                              !fault_active &&
                              (owner_q == OWNER_NONE) && resource_idle &&
                              !c0_acquire_valid;

    // Release consumes a registered drain acknowledgement.  The wide
    // resource-idle reduction ends at release_drained_q instead of returning
    // combinationally through ready into the owner FSM on the same cycle.
    assign c0_release_ready = rst_n && !clear && !fault_active && c0_grant &&
                              release_drained_q &&
                              !release_drained_owner_q;
    assign c1_release_ready = rst_n && !clear && !fault_active && c1_grant &&
                              release_drained_q &&
                              release_drained_owner_q;
    assign release_c0_fire = c0_release_valid && c0_release_ready;
    assign release_c1_fire = c1_release_valid && c1_release_ready;
    // Release cleanup is fanned into local registered physical domains.  The
    // owner remains unavailable until every local pulse has retired, so the
    // extra cut changes only inter-run latency and cannot overlap owners.
    assign cleanup_active = release_cleanup_q || cut_cleanup_q ||
                            buffer_cleanup_q || operator_cleanup_q;
    assign resource_clear = clear || release_cleanup_q;
    // Capture the OR one edge earlier. clear_next is the D input of
    // clear_commit_shared_q. Match the synchronous reset of both source FFs.
    always_ff @(posedge clk) begin
        if (!rst_n) cut_resource_clear <= 1'b0;
        else cut_resource_clear <= clear_next || (!clear && release_cleanup_q);
    end
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk)
        if (rst_n && (cut_resource_clear !== (clear || cut_cleanup_q)))
            $fatal(1, "CUT_CLEAR_MISMATCH");
`endif
    // Only the sticky fault register fans into every physical cut.  The
    // first visible fault cycle is still stopped at each client-local ingress
    // and at the public VALID muxes below by fault_active; on the following
    // edge fault_q freezes all retained cut state.  This removes the common
    // fault-event reduction from the wide cut CE cone without admitting a
    // new transaction on the event cycle.
    assign cut_freeze = fault_q || cleanup_active;
    // Global clear is permitted to discard live replay state only after the
    // fabric has exposed a fault.  The release-cleanup pulse never carries
    // this qualifier and therefore retains the strict idle-before-clear
    // child assertion contract.
    assign resource_fault_abort_clear = clear && fault_active;

    assign release_request_valid_now =
        (c0_grant && c0_release_valid) ||
        (c1_grant && c1_release_valid);
    assign release_request_owner_now = c1_grant && c1_release_valid;
    assign release_endpoint_idle_now =
        (c0_grant && c0_release_valid && c0_quiescent) ||
        (c1_grant && c1_release_valid && c1_quiescent);

    always_ff @(posedge clk) begin
        if (!rst_n || clear || fault_q || cleanup_active ||
            (owner_q == OWNER_NONE)) begin
            release_drained_q <= 1'b0;
            release_drained_owner_q <= 1'b0;
            release_epoch_active_q <= 1'b0;
            release_epoch_owner_q <= 1'b0;
            release_endpoint_idle_q <= 1'b0;
            release_control_idle_q <= 1'b0;
            release_compute_idle_q <= 1'b0;
            release_cut_idle_q <= 1'b0;
        end else if (release_c0_fire || release_c1_fire) begin
            release_drained_q <= 1'b0;
            release_drained_owner_q <= 1'b0;
            release_epoch_active_q <= 1'b0;
            release_epoch_owner_q <= 1'b0;
            release_endpoint_idle_q <= 1'b0;
            release_control_idle_q <= 1'b0;
            release_compute_idle_q <= 1'b0;
            release_cut_idle_q <= 1'b0;
        end else if (!release_request_valid_now ||
                     (release_epoch_active_q &&
                      (release_epoch_owner_q !=
                       release_request_owner_now))) begin
            // A requester that withdraws VALID (or changes owner) before the
            // handshake cannot leave a stale certificate armed.
            release_drained_q <= 1'b0;
            release_drained_owner_q <= 1'b0;
            release_epoch_active_q <= 1'b0;
            release_epoch_owner_q <= 1'b0;
            release_endpoint_idle_q <= 1'b0;
            release_control_idle_q <= 1'b0;
            release_compute_idle_q <= 1'b0;
            release_cut_idle_q <= 1'b0;
        end else if (!release_epoch_active_q) begin
            release_drained_q <= 1'b0;
            release_drained_owner_q <= release_request_owner_now;
            release_epoch_active_q <= 1'b1;
            release_epoch_owner_q <= release_request_owner_now;
            release_endpoint_idle_q <= release_endpoint_idle_now;
            release_control_idle_q <= release_control_idle_now;
            release_compute_idle_q <= release_compute_idle_now;
            release_cut_idle_q <= release_cut_idle_now;
        end else begin
            // Refresh every partition from the same edge.  The all-idle
            // reduction below therefore sees one coherent prior snapshot and
            // is no longer a raw shared-fabric feedback path.
            release_endpoint_idle_q <= release_endpoint_idle_now;
            release_control_idle_q <= release_control_idle_now;
            release_compute_idle_q <= release_compute_idle_now;
            release_cut_idle_q <= release_cut_idle_now;
            if (!release_drained_q && release_endpoint_idle_q &&
                release_control_idle_q && release_compute_idle_q &&
                release_cut_idle_q) begin
                release_drained_q <= 1'b1;
                release_drained_owner_q <= release_epoch_owner_q;
            end
        end
    end

    // Register the post-release cleanup so resource clear cannot feed back
    // combinationally into release_ready.  Owner acquisition remains blocked
    // through the top-level pulse and every local clear pulse, then resumes
    // only after cut, buffer and operator domains sampled their clear.
    always_ff @(posedge clk) begin
        if (!rst_n || clear)
            release_cleanup_q <= 1'b0;
        else
            release_cleanup_q <= release_c0_fire || release_c1_fire;
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            cut_cleanup_q <= 1'b0;
            buffer_cleanup_q <= 1'b0;
            operator_cleanup_q <= 1'b0;
        end else begin
            cut_cleanup_q <= release_cleanup_q;
            buffer_cleanup_q <= release_cleanup_q;
            operator_cleanup_q <= release_cleanup_q;
        end
    end

    assign selected_endpoint_fault =
        (c0_grant && c0_endpoint_fault) ||
        (c1_grant && c1_endpoint_fault);
    // A selected Core already knows its own endpoint fault before the local
    // event register publishes it.  Block its ingress in that same cycle;
    // all other fault classes are blocked when fault_active becomes visible.
    assign ingress_fault_block = fault_active_ingress || selected_endpoint_fault;
    // Endpoint faults stop at their client-local ingress register.  The owner
    // FSM is intentionally absent from these two predicates: an inactive
    // client already has READY low, while the active client is blocked in the
    // same cycle by its own endpoint fault.  Shared registered tokens select
    // the corresponding endpoint fault from their local one-hot owner state.
    assign c0_ingress_fault_block = fault_active_ingress || c0_endpoint_fault;
    assign c1_ingress_fault_block = fault_active_ingress || c1_endpoint_fault;
    assign start_ingress_fault_block = fault_active_ingress ||
        (c0_start_ingress_valid_q && c0_endpoint_fault) ||
        (c1_start_ingress_valid_q && c1_endpoint_fault);
    assign activate_ingress_fault_block = fault_active_ingress ||
        (c0_activate_ingress_valid_q && c0_endpoint_fault) ||
        (c1_activate_ingress_valid_q && c1_endpoint_fault);
    assign activate_token_endpoint_fault = activate_token_valid_q &&
        (activate_token_owner_q ? c1_endpoint_fault : c0_endpoint_fault);
    assign stage_cut_owner_fault =
        (stage_begin_cut_m_valid &&
         (!owner_valid ||
          (stage_begin_cut_m_payload.owner != owner_id))) ||
        (stage_weight_cut_m_valid &&
         (!owner_valid ||
          (stage_weight_cut_m_payload.owner != owner_id))) ||
        (stage_bias_cut_m_valid &&
         (!owner_valid ||
          (stage_bias_cut_m_payload.owner != owner_id)));
    assign activate_token_owner_fault =
        (c0_activate_ingress_valid_q && !c0_grant) ||
        (c1_activate_ingress_valid_q && !c1_grant) ||
        (activate_token_valid_q &&
         (!owner_valid || (activate_token_owner_q != owner_id)));
    assign activation_cut_owner_fault =
        activate_token_owner_fault ||
        (activation_req_cut_m_valid &&
         (!owner_valid ||
          (activation_req_cut_m_payload.owner != owner_id))) ||
        (activation_rsp_cut_m_valid &&
         (!owner_valid ||
          (activation_rsp_cut_m_payload.owner != owner_id))) ||
        (group_mask_cut_m_valid &&
         (!owner_valid ||
          (group_mask_cut_m_payload.owner != owner_id)));
    assign result_cut_owner_fault = result_cut_m_valid &&
        (!owner_valid || (result_cut_m_payload.owner != owner_id));
    assign start_cut_owner_fault =
        (c0_start_ingress_valid_q && !c0_grant) ||
        (c1_start_ingress_valid_q && !c1_grant) ||
        (start_cmd_valid_q &&
         (!owner_valid || (start_cmd_payload_q.owner != owner_id)));
    assign owner_state_fault = (owner_q != OWNER_NONE) &&
                               (owner_q != OWNER_C0) &&
                               (owner_q != OWNER_C1);

    // Register each physical diagnostic source locally before the small
    // registered-event reduction reaches the sticky global fault.  This
    // keeps owner/payload compares and endpoint/operator fault nets out of a
    // shared multi-source D cone while preserving a one-cycle visible stop.
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            endpoint_fault_event_q <= 1'b0;
            stage_owner_fault_event_q <= 1'b0;
            activation_owner_fault_event_q <= 1'b0;
            result_owner_fault_event_q <= 1'b0;
            start_owner_fault_event_q <= 1'b0;
            completion_fault_event_q <= 1'b0;
            operator_fault_event_q <= 1'b0;
            staged_buffer_fault_event_q <= 1'b0;
            owner_state_fault_event_q <= 1'b0;
        end else begin
            endpoint_fault_event_q <= selected_endpoint_fault;
            stage_owner_fault_event_q <= stage_cut_owner_fault;
            activation_owner_fault_event_q <=
                activation_cut_owner_fault;
            result_owner_fault_event_q <= result_cut_owner_fault;
            start_owner_fault_event_q <= start_cut_owner_fault;
            completion_fault_event_q <= completion_protocol_fault;
            operator_fault_event_q <=
                op_fault || op05_start_certificate_fault;
            staged_buffer_fault_event_q <= wb_protocol_fault;
            owner_state_fault_event_q <= owner_state_fault;
        end
    end

    wire raw_fault_grp0_c =
        selected_endpoint_fault ||
        stage_cut_owner_fault ||
        activation_cut_owner_fault ||
        result_cut_owner_fault;
    wire raw_fault_grp1_c =
        start_cut_owner_fault ||
        completion_protocol_fault ||
        op_fault ||
        op05_start_certificate_fault ||
        wb_protocol_fault ||
        owner_state_fault;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            fault_sticky_grp0_q <= 1'b0;
            fault_sticky_grp1_q <= 1'b0;
            fault_sticky_ing_grp0_q <= 1'b0;
            fault_sticky_ing_grp1_q <= 1'b0;
            fault_sticky_req_rsp_grp0_q <= 1'b0;
            fault_sticky_req_rsp_grp1_q <= 1'b0;
            fault_sticky_done_grp0_q <= 1'b0;
            fault_sticky_done_grp1_q <= 1'b0;
        end else begin
            if (raw_fault_grp0_c) begin
                fault_sticky_grp0_q <= 1'b1;
                fault_sticky_ing_grp0_q <= 1'b1;
                fault_sticky_req_rsp_grp0_q <= 1'b1;
                fault_sticky_done_grp0_q <= 1'b1;
            end
            if (raw_fault_grp1_c) begin
                fault_sticky_grp1_q <= 1'b1;
                fault_sticky_ing_grp1_q <= 1'b1;
                fault_sticky_req_rsp_grp1_q <= 1'b1;
                fault_sticky_done_grp1_q <= 1'b1;
            end
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n) begin
            if (fault_active !== (fault_q || fault_event))
                $fatal(1, "SHARED_FABRIC_STICKY_FAULT_ACTIVE_MISMATCH");
            if (fault_active_req_rsp !== (fault_q || fault_event))
                $fatal(1, "SHARED_FABRIC_STICKY_REQ_RSP_MISMATCH");
            if (fault_active_ingress !== (fault_q || fault_event))
                $fatal(1, "SHARED_FABRIC_STICKY_INGRESS_MISMATCH");
            if (fault_active_c0_done !== (fault_q || fault_event))
                $fatal(1, "SHARED_FABRIC_STICKY_DONE_MISMATCH");
        end
    end
    // synthesis translate_on
`endif

    always_ff @(posedge clk) begin
        c0_done_q <= 1'b0;
        c1_done_q <= 1'b0;
        if (!rst_n || resource_clear) begin
            start_outstanding_q <= 1'b0;
            active_run_owner_q <= 1'b0;
            completion_pending_q <= 1'b0;
            c0_done_q <= 1'b0;
            c1_done_q <= 1'b0;
        end else begin
            if (start_cmd_pop) begin
                start_outstanding_q <= 1'b1;
                active_run_owner_q <= start_cmd_payload_q.owner;
            end
            if (op_done && start_outstanding_q && owner_valid &&
                (active_run_owner_q == owner_id) &&
                !completion_pending_q) begin
                completion_pending_q <= 1'b1;
            end
            if (completion_pending_q && completion_drained) begin
                completion_pending_q <= 1'b0;
                start_outstanding_q <= 1'b0;
                if (active_run_owner_q)
                    c1_done_q <= 1'b1;
                else
                    c0_done_q <= 1'b1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear) begin
            op05_run_active_q <= 1'b0;
        end else begin
            if (start_cmd_pop)
                op05_run_active_q <= op_cfg_op05_p24p8_e32;
            if (op_done)
                op05_run_active_q <= 1'b0;
        end
    end

    // Each Core first enters a physically local stage-0 slot.  Immediate
    // fault shielding therefore reaches only one local valid bit and public
    // ready, while the shared descriptor slot consumes registered requests.
    // The local ingress slot is the timing and ownership boundary: once a
    // client has its grant, slot availability must not depend on the remote
    // operator/completion/release tree.  A retained command waits in this
    // slot until the central descriptor slot is free.  Core protocol already
    // prevents issuing a second command before completion, while the valid
    // bit provides the structural one-entry capacity guard.
    assign c0_start_ingress_slot_ready = c0_grant && !clear &&
        !c0_release_valid && !c0_run_admitted_q &&
        !c0_start_ingress_valid_q;
    assign c1_start_ingress_slot_ready = c1_grant && !clear &&
        !c1_release_valid && !c1_run_admitted_q &&
        !c1_start_ingress_valid_q;
    assign c0_start_ingress_push = c0_start_valid &&
        c0_start_ingress_slot_ready && !c0_ingress_fault_block;
    assign c1_start_ingress_push = c1_start_valid &&
        c1_start_ingress_slot_ready && !c1_ingress_fault_block;

    assign start_cmd_ingress_ready = !start_cmd_valid_q;
    assign start_cmd_push = start_cmd_ingress_ready &&
        (c0_start_ingress_valid_q || c1_start_ingress_valid_q) &&
        !start_ingress_fault_block;
    assign start_cmd_pop = op_start_valid && op_start_ready;

    // A local admission bit replaces the former client-ready path through
    // op_busy/op_done/completion_pending.  It is set by the public start
    // handshake and remains asserted across the complete operator/drain
    // lifetime, so op_done and the following completion-pending cycle cannot
    // admit a second command.  The one-cycle post-done release is a harmless
    // control bubble and keeps the remote completion tree off public READY.
    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear) begin
            c0_run_admitted_q <= 1'b0;
            c1_run_admitted_q <= 1'b0;
        end else begin
            if (c0_done_q)
                c0_run_admitted_q <= 1'b0;
            if (c1_done_q)
                c1_run_admitted_q <= 1'b0;
            if (c0_start_ingress_push)
                c0_run_admitted_q <= 1'b1;
            if (c1_start_ingress_push)
                c1_run_admitted_q <= 1'b1;
        end
    end

    // Capture stage-0 payloads only on their public handshake.  They
    // intentionally have no reset: VALID is the sole authority, and keeping
    // the payload CE off the remote READY tree prevents descriptor fields
    // from rebuilding a client-to-operator-to-client feedback cone.
    always_ff @(posedge clk) begin
        if (c0_start_ingress_push) begin
            c0_start_ingress_payload_q.owner <= 1'b0;
            c0_start_ingress_payload_q.position_count <=
                c0_cfg_position_count;
            c0_start_ingress_payload_q.group_count <= c0_cfg_group_count;
            c0_start_ingress_payload_q.depthwise <= c0_cfg_depthwise;
            c0_start_ingress_payload_q.dual_position <=
                (ENABLE_DUAL_POSITION != 0) && c0_cfg_dual_position;
            c0_start_ingress_payload_q.winograd_f23 <= ENABLE_WINOGRAD_F23 && c0_cfg_winograd_f23;
            c0_start_ingress_payload_q.activation_zero_group_skip <=
                c0_cfg_activation_zero_group_skip &&
                ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) ||
                 (ENABLE_G2_EXACT_EVENT_SUPPORT != 0)) &&
                !c0_cfg_depthwise &&
                !((ENABLE_DUAL_POSITION != 0) && c0_cfg_dual_position) &&
                !(ENABLE_WINOGRAD_F23 && c0_cfg_winograd_f23) &&
                (c0_cfg_group_count > GROUP_COUNT_W'(1));
            c0_start_ingress_payload_q.output_base <= c0_cfg_output_base;
            c0_start_ingress_payload_q.tile_tag <= c0_cfg_tile_tag;
        end
        if (c1_start_ingress_push) begin
            c1_start_ingress_payload_q.owner <= 1'b1;
            c1_start_ingress_payload_q.position_count <=
                POSITION_COUNT_W'(c1_cfg_position_count);
            c1_start_ingress_payload_q.group_count <= c1_cfg_group_count;
            c1_start_ingress_payload_q.depthwise <= c1_cfg_depthwise;
            c1_start_ingress_payload_q.dual_position <= c1_cfg_dual_position;
            c1_start_ingress_payload_q.winograd_f23 <= ENABLE_WINOGRAD_F23 && c1_cfg_winograd_f23;
            // F23 consumes a fixed component stream; the spatial K3 support
            // mask is not a certificate for transformed components.
            c1_start_ingress_payload_q.activation_zero_group_skip <=
                ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) || (ENABLE_TF_MASK_PREFETCH != 0)) &&
                !c1_cfg_depthwise && !c1_cfg_dual_position && !(ENABLE_WINOGRAD_F23 && c1_cfg_winograd_f23) &&
                (c1_cfg_group_count >= GROUP_COUNT_W'(2)) &&
                ((ENABLE_TF_MASK_PREFETCH == 0) || c1_cfg_group_count <= 24);
            c1_start_ingress_payload_q.output_base <= c1_cfg_output_base;
            c1_start_ingress_payload_q.tile_tag <= c1_cfg_tile_tag;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear || c0_ingress_fault_block) begin
            c0_start_ingress_valid_q <= 1'b0;
        end else begin
            if (start_cmd_push && c0_start_ingress_valid_q)
                c0_start_ingress_valid_q <= 1'b0;
            if (c0_start_ingress_push)
                c0_start_ingress_valid_q <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear || c1_ingress_fault_block) begin
            c1_start_ingress_valid_q <= 1'b0;
        end else begin
            if (start_cmd_push && c1_start_ingress_valid_q)
                c1_start_ingress_valid_q <= 1'b0;
            if (c1_start_ingress_push)
                c1_start_ingress_valid_q <= 1'b1;
        end
    end

    // The central payload sees only registered stage-0 requests.  Empty-slot
    // pre-capture keeps the stage-0 valid bits off all descriptor CEs.
    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear) begin
            start_cmd_valid_q <= 1'b0;
        end else begin
            if (start_cmd_pop)
                start_cmd_valid_q <= 1'b0;

            if (start_cmd_ingress_ready) begin
                if (c1_start_ingress_valid_q)
                    start_cmd_payload_q <= c1_start_ingress_payload_q;
                else
                    start_cmd_payload_q <= c0_start_ingress_payload_q;
            end

            if (start_cmd_push) begin
                start_cmd_valid_q <= 1'b1;
            end
        end
    end

    // The sidecar residency bit is part of mode selection, not merely its
    // certificate.  Therefore an otherwise similar legacy descriptor remains
    // on the P24 path when the core has not staged the E32 tail context.
    assign op05_start_candidate =
        (ENABLE_OP05_P24P8_E32 != 0) &&
        start_cmd_valid_q && !start_cmd_payload_q.owner &&
        (start_cmd_payload_q.position_count ==
         POSITION_COUNT_W'(3136)) &&
        (start_cmd_payload_q.group_count == GROUP_COUNT_W'(36)) &&
        !start_cmd_payload_q.depthwise &&
        (start_cmd_payload_q.output_base == OUTPUT_W'(0)) &&
        (start_cmd_payload_q.tile_tag == TILE_TAG_W'(16'h0500)) &&
        wb_tail_active_valid;
    assign op05_residency_certificate =
        wb_active_valid &&
        (wb_active_pe_mask == {PE_COUNT{1'b1}}) &&
        (wb_active_group_count == GROUP_COUNT_W'(36)) &&
        (wb_active_tile_tag == TILE_TAG_W'(16'h0500)) &&
        wb_tail_active_valid &&
        (wb_tail_active_group_count == GROUP_COUNT_W'(36)) &&
        (wb_tail_active_tile_tag == TILE_TAG_W'(16'h0501));
    assign op05_start_certificate_fault =
        op05_start_candidate && !op05_residency_certificate;
    assign op_cfg_op05_p24p8_e32 =
        op05_start_candidate && op05_residency_certificate;
    assign op_start_valid = start_cmd_valid_q &&
                            !op05_start_certificate_fault;
    assign op_cfg_position_count = start_cmd_payload_q.position_count;
    assign op_cfg_group_count = start_cmd_payload_q.group_count;
    assign op_cfg_depthwise = start_cmd_payload_q.depthwise;
    // The endpoint-resolved policy is part of the registered start command.
    // Reconstructing it from fabric-wide feature parameters can make the
    // operator wait for a mask that the selected provider will never emit.
    assign op_cfg_activation_zero_group_skip =
        start_cmd_payload_q.activation_zero_group_skip;
    assign op_cfg_output_base = start_cmd_payload_q.output_base;
    assign op_cfg_tile_tag = start_cmd_payload_q.tile_tag;

    // Activation uses the same two-level structure.  Core valid/fault ends at
    // a local stage-0 bit; the existing shared token consumes only registered
    // requests and remains elastic toward the compact buffer.
    assign c0_activate_ingress_slot_ready = c0_grant && !clear &&
        !c0_release_valid && !c0_activate_ingress_valid_q &&
        !activate_token_valid_q;
    assign c1_activate_ingress_slot_ready = c1_grant && !clear &&
        !c1_release_valid && !c1_activate_ingress_valid_q &&
        !activate_token_valid_q;
    assign c0_activate_ingress_push = c0_activate_valid &&
        c0_activate_ingress_slot_ready && !c0_ingress_fault_block;
    assign c1_activate_ingress_push = c1_activate_valid &&
        c1_activate_ingress_slot_ready && !c1_ingress_fault_block;

    assign activate_token_s_valid = c0_activate_ingress_valid_q ||
                                    c1_activate_ingress_valid_q;
    assign activate_token_s_owner = c1_activate_ingress_valid_q;

    assign activate_token_s_ready = !activate_token_valid_q ||
                                    wb_activate_ready;
    assign activate_token_push = activate_token_s_valid &&
                                 activate_token_s_ready &&
                                 !activate_ingress_fault_block;
    assign activate_token_pop = activate_token_valid_q &&
                                wb_activate_ready;
    assign wb_activate_valid = activate_token_valid_q;

    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear || c0_ingress_fault_block) begin
            c0_activate_ingress_valid_q <= 1'b0;
        end else begin
            if (activate_token_push && c0_activate_ingress_valid_q)
                c0_activate_ingress_valid_q <= 1'b0;
            if (c0_activate_ingress_push)
                c0_activate_ingress_valid_q <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear || c1_ingress_fault_block) begin
            c1_activate_ingress_valid_q <= 1'b0;
        end else begin
            if (activate_token_push && c1_activate_ingress_valid_q)
                c1_activate_ingress_valid_q <= 1'b0;
            if (c1_activate_ingress_push)
                c1_activate_ingress_valid_q <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || resource_clear || fault_active ||
            activate_token_endpoint_fault) begin
            activate_token_valid_q <= 1'b0;
            activate_token_owner_q <= 1'b0;
        end else begin
            case ({activate_token_push, activate_token_pop})
                2'b10: activate_token_valid_q <= 1'b1;
                2'b01: activate_token_valid_q <= 1'b0;
                2'b11: activate_token_valid_q <= 1'b1;
                default: activate_token_valid_q <=
                    activate_token_valid_q;
            endcase
            if (activate_token_push)
                activate_token_owner_q <= activate_token_s_owner;
        end
    end

    always_comb begin
        c0_stage_done = 1'b0;
        c0_stage_active = 1'b0;
        c0_staged_ready = 1'b0;
        c0_activate_ready = 1'b0;
        c0_copy_active = 1'b0;
        c0_copy_done = 1'b0;
        c0_start_ready = 1'b0;
        c0_busy = 1'b0;
        c0_done = 1'b0;
        c0_activation_req_valid = 1'b0;
        c0_activation_req_position =
            activation_req_cut_m_payload.position;
        c0_activation_req_group =
            activation_req_cut_m_payload.group_id;
        c0_result_valid = 1'b0;
        c0_result_position = result_cut_m_payload.position;
        c0_result_output_base = result_cut_m_payload.output_base;
        c0_result_tile_tag = result_cut_m_payload.tile_tag;
        c0_result_pe_mask = result_cut_m_payload.pe_mask;
        c0_result_acc = result_cut_m_payload.acc;

        c1_stage_done = 1'b0;
        c1_stage_active = 1'b0;
        c1_staged_ready = 1'b0;
        c1_activate_ready = 1'b0;
        c1_copy_active = 1'b0;
        c1_copy_done = 1'b0;
        c1_start_ready = 1'b0;
        c1_busy = 1'b0;
        c1_done = 1'b0;
        c1_activation_req_valid = 1'b0;
        c1_activation_req_position =
            activation_req_cut_m_payload.position[
                CLIENT1_POS_W-1:0];
        c1_activation_req_group =
            activation_req_cut_m_payload.group_id;
        c1_result_valid = 1'b0;
        c1_result_position = result_cut_m_payload.position[
            CLIENT1_POS_W-1:0];
        c1_result_output_base = result_cut_m_payload.output_base;
        c1_result_tile_tag = result_cut_m_payload.tile_tag;
        c1_result_pe_mask = result_cut_m_payload.pe_mask;
        c1_result_acc = result_cut_m_payload.acc;

        // Payload is don't-care whenever VALID is low.  Keep the two wide
        // client data buses directly wired to their registered cut payloads
        // and gate only VALID/status.  This prevents owner/fault from being
        // synthesized as a mux/select across roughly 2 x 1217 data bits.

        // Public ready and the corresponding local stage-0 push use exactly
        // the same immediate fault predicate.  Therefore ready=1 can never be
        // observed on the first visible fault cycle.
        c0_activate_ready = c0_activate_ingress_slot_ready &&
                            !c0_ingress_fault_block;
        c1_activate_ready = c1_activate_ingress_slot_ready &&
                            !c1_ingress_fault_block;
        c0_start_ready = c0_start_ingress_slot_ready &&
                         !c0_ingress_fault_block;
        c1_start_ready = c1_start_ingress_slot_ready &&
                         !c1_ingress_fault_block;

        // The registered cut payload is the authoritative owner tag for
        // every request/result transaction.  Do not re-qualify these VALIDs
        // with the live resource-owner FSM: that redundant qualification
        // sent owner_q across the complete client hierarchy and into the
        // Transformer control/P3 write cones.  The owner cannot be released
        // until the cuts drain, while the registered owner-fault checker
        // still detects any protocol mismatch.
        if (!clear && !fault_active_req_rsp) begin
            c0_activation_req_valid = activation_req_cut_m_valid &&
                                      !activation_req_cut_m_payload.owner;
            c1_activation_req_valid = activation_req_cut_m_valid &&
                                      activation_req_cut_m_payload.owner;
            c0_result_valid = result_cut_m_valid &&
                              !result_cut_m_payload.owner;
            c1_result_valid = result_cut_m_valid &&
                              result_cut_m_payload.owner;
        end

        // Passive level status reflects the physical resource even during a
        // fault.  Combinationally forcing staged/active/busy low from the
        // global fault reduction created a long feedback path through each
        // Core's refill and result-ready networks.  Transaction/event outputs
        // remain suppressed below, so a fault still stops every handshake in
        // the first visible cycle while recovery logic sees truthful state.
        if (c0_grant && !clear) begin
            c0_stage_active = wb_stage_active;
            c0_staged_ready = wb_staged_ready;
            c0_copy_active = wb_copy_active;
            c0_busy = c0_start_ingress_valid_q ||
                      c0_activate_ingress_valid_q ||
                      start_cmd_valid_q || start_outstanding_q || op_busy ||
                      completion_pending_q ||
                      (activate_token_valid_q &&
                       !activate_token_owner_q);
            if (!fault_active_c0_done) begin
                c0_stage_done = wb_stage_done;
                c0_copy_done = wb_copy_done;
                c0_done = c0_done_q;
            end
        end else if (c1_grant && !clear) begin
            c1_stage_active = wb_stage_active;
            c1_staged_ready = wb_staged_ready;
            c1_copy_active = wb_copy_active;
            c1_busy = c1_start_ingress_valid_q ||
                      c1_activate_ingress_valid_q ||
                      start_cmd_valid_q || start_outstanding_q || op_busy ||
                      completion_pending_q ||
                      (activate_token_valid_q &&
                       activate_token_owner_q);
            if (!fault_active_c1_done) begin
                c1_stage_done = wb_stage_done;
                c1_copy_done = wb_copy_done;
                c1_done = c1_done_q;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            owner_q <= OWNER_NONE;
            fault_q <= 1'b0;
            owner_acquisitions <= '0;
            owner_releases <= '0;
            drain_wait_cycles <= '0;
        end else begin
            if (fault_event)
                fault_q <= 1'b1;

            if ((c0_grant && c0_release_valid && !c0_release_ready) ||
                (c1_grant && c1_release_valid && !c1_release_ready))
                drain_wait_cycles <= drain_wait_cycles + 64'd1;

            case (owner_q)
                OWNER_NONE: begin
                    if (c0_acquire_valid && c0_acquire_ready) begin
                        owner_q <= OWNER_C0;
                        owner_acquisitions <= owner_acquisitions + 64'd1;
                    end else if (c1_acquire_valid && c1_acquire_ready) begin
                        owner_q <= OWNER_C1;
                        owner_acquisitions <= owner_acquisitions + 64'd1;
                    end
                end
                OWNER_C0: begin
                    if (release_c0_fire) begin
                        owner_q <= OWNER_NONE;
                        owner_releases <= owner_releases + 64'd1;
                    end
                end
                OWNER_C1: begin
                    if (release_c1_fire) begin
                        owner_q <= OWNER_NONE;
                        owner_releases <= owner_releases + 64'd1;
                    end
                end
                default: begin
                    owner_q <= OWNER_NONE;
                end
            endcase
        end
    end

    // Exactly one production compact staged buffer.  Its wide replay output
    // is consumed locally by u_shared_operator and is not a module port.  Map
    // two active rows per cluster into the cycle-compatible BRAM backend.
    // DW16 uses four rows per cluster to exchange 40 additional RAMB36s for
    // LUTRAM area, keeping the same write and two-cycle replay protocol.
    v5_p24_compact_weight_tile_staged_buffer #(
        .ENABLE_BPC_STAGE(1),
        .ENABLE_ADAPTIVE_RESIDENCY(1),
        .PE_COUNT(PE_COUNT),
        .LANES(LANES),
        .BW_W(BW_W),
        .BW_BIAS(BW_BIAS),
        .BW_ACC(BW_BIAS),
        .MAX_GROUPS(MAX_GROUPS),
        .TILE_TAG_W(TILE_TAG_W),
        // Shared factor decoding and bounded accumulators fund the
        // LUTRAM rows, releasing 40 BRAM36 with the same II and latency.
        .ENABLE_NATIVE48_PINGPONG(CLIENT1_ONLY),
        .ACTIVE_BRAM_ROWS_PER_CLUSTER((CLIENT1_ONLY || USE_ALL_ACTIVE_BRAM) ? 6 : 4),
        .ACTIVE_EXTRA_BRAM_CLUSTERS((CLIENT1_ONLY || USE_ALL_ACTIVE_BRAM) ? 0 : 2),
        .ENABLE_OP05_P24P8_E32(ENABLE_OP05_P24P8_E32)
    ) u_shared_staged_buffer (
        .clk(clk), .rst_n(rst_n), .clear(clear),
        // A successful release is already fully drained.  Keep this narrow
        // invalidation separate from global/fault clear so it cannot reset
        // BRAM controls and every staging/copy cursor across the device.
        .idle_cleanup(buffer_cleanup_q),
        .fault_abort_clear(resource_fault_abort_clear),
        .stage_begin_valid(wb_stage_begin_valid),
        .stage_begin_ready(wb_stage_begin_ready),
        .stage_begin_group_count(wb_stage_begin_group_count),
        .stage_begin_output_count(wb_stage_begin_output_count),
        .stage_begin_tile_tag(wb_stage_begin_tile_tag),
        .stage_begin_tail_sidecar(wb_stage_begin_tail_sidecar),
        .stage_weight_valid(wb_stage_weight_valid),
        .stage_weight_ready(wb_stage_weight_ready),
        .stage_weight_data(wb_stage_weight_data),
        .stage_weight_last(wb_stage_weight_last),
        .stage_bias_valid(wb_stage_bias_valid),
        .stage_bias_ready(wb_stage_bias_ready),
        .stage_bias_data(wb_stage_bias_data),
        .stage_bias_last(wb_stage_bias_last),
        .stage_done(wb_stage_done),
        .stage_active(wb_stage_active),
        .staged_ready(wb_staged_ready),
        .stage_weight_beat_lane(),
        .stage_weight_output_cursor(),
        .stage_weight_group_cursor(),
        .stage_bias_pair_cursor(),
        .activate_valid(wb_activate_valid),
        .activate_ready(wb_activate_ready),
        .copy_active(wb_copy_active),
        .copy_done(wb_copy_done),
        .replay_req_valid(wb_replay_req_valid),
        .replay_req_ready(wb_replay_req_ready),
        .replay_req_group(wb_replay_req_group),
        .replay_rsp_valid(wb_replay_rsp_valid),
        .replay_rsp_ready(wb_replay_rsp_ready),
        .replay_rsp_weight(wb_replay_rsp_weight),
        .replay_rsp_restore(wb_replay_rsp_restore),
        .replay_rsp_bias(wb_replay_rsp_bias),
        .replay_rsp_pe_mask(wb_replay_rsp_pe_mask),
        .replay_rsp_group(wb_replay_rsp_group),
        .replay_rsp_last_group(wb_replay_rsp_last_group),
        .replay_rsp_tile_tag(wb_replay_rsp_tile_tag),
        .active_valid(wb_active_valid),
        .active_pe_mask(wb_active_pe_mask),
        .active_group_count(wb_active_group_count),
        .active_tile_tag(wb_active_tile_tag),
        .tail_replay_req_valid(wb_tail_replay_req_valid),
        .tail_replay_req_ready(wb_tail_replay_req_ready),
        .tail_replay_req_group(wb_tail_replay_req_group),
        .tail_replay_rsp_valid(wb_tail_replay_rsp_valid),
        .tail_replay_rsp_ready(wb_tail_replay_rsp_ready),
        .tail_replay_rsp_weight(wb_tail_replay_rsp_weight),
        .tail_replay_rsp_bias(wb_tail_replay_rsp_bias),
        .tail_replay_rsp_pe_mask(wb_tail_replay_rsp_pe_mask),
        .tail_replay_rsp_group(wb_tail_replay_rsp_group),
        .tail_replay_rsp_last_group(
            wb_tail_replay_rsp_last_group),
        .tail_replay_rsp_tile_tag(wb_tail_replay_rsp_tile_tag),
        .tail_active_valid(wb_tail_active_valid),
        .tail_active_group_count(wb_tail_active_group_count),
        .tail_active_tile_tag(wb_tail_active_tile_tag),
        .protocol_fault(wb_protocol_fault),
        .staged_weight_beats(), .staged_bias_beats(),
        .staged_weight_records(), .copied_records(),
        .conservative_copy_cycles(), .replay_requests(),
        .replay_backpressure_cycles()
    );

    logic op_start_ready_raw;
    // Drives only the falling-edge BUFGCE enable register, so placement can move it freely.
    (* DONT_TOUCH = "TRUE" *) logic c1_op_clk_en_q = 1'b1;
    // Same value on every clock, for the local logic.
    (* DONT_TOUCH = "TRUE" *) logic c1_op_local_en_q = 1'b1;
    logic [3:0] c1_op_awake_pipe_q = 4'hF;
    logic [3:0] c1_op_drain_q = 4'hF;
    logic c1_op_pending_clear_q = 1'b0;
    logic c1_op_pending_abort_q = 1'b0;
    wire c1_op_awake = c1_op_local_en_q && c1_op_awake_pipe_q[3];
    // Wake u_shared_operator strictly on pre-start/activate/compute activity
    // rather than passive client grants or staged-buffer DDR refills.
    wire c1_op_active_c = !rst_n || clear || resource_fault_abort_clear ||
        c1_op_pending_clear_q || c1_op_pending_abort_q ||
        wb_stage_done ||
        c0_activate_valid || c1_activate_valid ||
        c0_activate_ingress_valid_q || c1_activate_ingress_valid_q ||
        activate_token_valid_q || wb_copy_active || wb_copy_done ||
        c0_start_valid || c1_start_valid ||
        c0_start_ingress_valid_q || c1_start_ingress_valid_q ||
        start_cmd_valid_q || start_outstanding_q || completion_pending_q ||
        op_start_valid || op_busy || op_done ||
        op_result_valid || op_fault || op_group_mask_valid;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            c1_op_drain_q         <= 4'hF;
            c1_op_clk_en_q        <= 1'b1;
            c1_op_local_en_q      <= 1'b1;
            c1_op_awake_pipe_q    <= 4'hF;
            c1_op_pending_clear_q <= 1'b0;
            c1_op_pending_abort_q <= 1'b0;
        end else begin
            if (c1_op_active_c) begin
                c1_op_drain_q  <= 4'd6;
                c1_op_clk_en_q <= 1'b1;
                c1_op_local_en_q <= 1'b1;
            end else if (c1_op_drain_q != 4'd0) begin
                c1_op_drain_q  <= c1_op_drain_q - 4'd1;
                c1_op_clk_en_q <= 1'b1;
                c1_op_local_en_q <= 1'b1;
            end else begin
                c1_op_clk_en_q <= 1'b0;
                c1_op_local_en_q <= 1'b0;
            end
            if (!c1_op_local_en_q || (!c1_op_active_c && c1_op_drain_q == 4'd0))
                c1_op_awake_pipe_q <= 4'b0000;
            else
                c1_op_awake_pipe_q <= {c1_op_awake_pipe_q[2:0], 1'b1};
            if (clear && !c1_op_awake)
                c1_op_pending_clear_q <= 1'b1;
            else if (c1_op_awake)
                c1_op_pending_clear_q <= 1'b0;
            if (resource_fault_abort_clear && !c1_op_awake)
                c1_op_pending_abort_q <= 1'b1;
            else if (c1_op_awake)
                c1_op_pending_abort_q <= 1'b0;
        end
    end
    wire c1_op_clear_to_op = (clear && c1_op_awake) || (c1_op_pending_clear_q && c1_op_awake);
    wire c1_op_abort_to_op = (resource_fault_abort_clear && c1_op_awake) || (c1_op_pending_abort_q && c1_op_awake);
    assign op_start_ready = op_start_ready_raw && c1_op_awake &&
        !c1_op_pending_clear_q && !c1_op_pending_abort_q;
    wire c1_op_clk;
`ifdef SYNTHESIS
    (* keep = "true", equivalent_register_removal = "no" *)
    logic c1_op_clk_en_neg_q = 1'b1;
    always_ff @(negedge clk) c1_op_clk_en_neg_q <= c1_op_clk_en_q;
    (* DONT_TOUCH = "TRUE" *)
    BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_c1_op (
        .I(clk),
        .CE(c1_op_clk_en_neg_q),
        .O(c1_op_clk)
    );
`else
    assign c1_op_clk = clk;
    always_ff @(posedge clk) if (rst_n && !c1_op_awake) begin
        if (c1_op_clear_to_op || c1_op_abort_to_op || op_busy || op_done ||
            op_result_valid || (op_start_valid && op_start_ready))
            $fatal(1, "C1_OP_BUFGCE_SLEEP_VIOLATION");
    end
`endif

    // Exactly one logical replay operator containing four physical 6PE
    // v5_spike_replay_pe_cluster instances. DW_TAPS_PER_PE=2 is the frozen
    // baseline, =4 is adjacent-tap fusion, and =8 enables geometry-adaptive
    // K7 issue. Client 1 retains its historical two-tap payload ABI.
    v5_p24_local_replay_operator #(
        .ENABLE_R9_DSP_PAIR(ENABLE_R9_DSP_PAIR),
                .ENABLE_R8_ZERO_HOLD(ENABLE_R8_ZERO_HOLD),
        .ENABLE_DUAL_POSITION(ENABLE_DUAL_POSITION),
        .DUAL_PE_LIMIT(24),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23 && !DISABLE_WINOGRAD_DATAPATH),
        .ENABLE_F23_EXACT_EXTENSION(ENABLE_F23_EXACT_EXTENSION && !DISABLE_WINOGRAD_DATAPATH),
        .PE_COUNT(PE_COUNT),
        .LANES(LANES),
        .BW_W(BW_W),
        .BW_BIAS(BW_BIAS),
        .BW_ACC(BW_ACC),
        .MAX_POSITIONS(MAX_POSITIONS),
        .MAX_GROUPS(MAX_GROUPS),
        .MAX_OUTPUTS(MAX_OUTPUTS),
        .TILE_TAG_W(TILE_TAG_W),
        .RESULT_FIFO_DEPTH(RESULT_FIFO_DEPTH),
        .BROADCAST_GROUP_SIZE(BROADCAST_GROUP_SIZE),
        .ENABLE_FULL_NATIVE_PRODUCT(ENABLE_FULL_NATIVE_PRODUCT),
        .NATIVE_PRODUCT_PE_COUNT(NATIVE_PRODUCT_PE_COUNT),
        .DW_TAPS_PER_PE(DW_TAPS_PER_PE),
        .MAX_SKIP_GROUPS(((ENABLE_TF_MASK_PREFETCH != 0) &&
            (ENABLE_ACTIVATION_ZERO_GROUP_SKIP == 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT == 0)) ? 24 : MAX_GROUPS),
        .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
            (ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) ||
            (ENABLE_G2_EXACT_EVENT_SUPPORT != 0) ||
            (ENABLE_TF_MASK_PREFETCH != 0)),
        .ENABLE_OP05_P24P8_E32(ENABLE_OP05_P24P8_E32),
        .POS_W(POS_W),
        .POSITION_COUNT_W(POSITION_COUNT_W),
        .GROUP_ADDR_W(GROUP_ADDR_W),
        .GROUP_COUNT_W(GROUP_COUNT_W),
        .OUTPUT_W(OUTPUT_W)
    ) u_shared_operator (
        // Successful release is admitted only after the operator, result FIFO
        // and PE clusters are empty.  The next start reinitializes all public
        // control state, so only global/fault abort clear reaches this block.
        .clk(c1_op_clk),
        .rst_n(rst_n), .clear(c1_op_clear_to_op),
        .fault_abort_clear(c1_op_abort_to_op),
        .start_valid(op_start_valid && c1_op_awake && !c1_op_pending_clear_q && !c1_op_pending_abort_q), .start_ready(op_start_ready_raw),
        .cfg_position_count(op_cfg_position_count),
        .cfg_group_count(op_cfg_group_count),
        .cfg_depthwise(op_cfg_depthwise),
        .cfg_dual_position(start_cmd_payload_q.dual_position),
        .cfg_winograd_f23(start_cmd_payload_q.winograd_f23),
        .wino_abl_ctrl(wino_abl_ctrl),
        .cfg_activation_zero_group_skip(
            op_cfg_activation_zero_group_skip),
        .cfg_op05_p24p8_e32(op_cfg_op05_p24p8_e32),
        .cfg_output_base(op_cfg_output_base),
        .cfg_tile_tag(op_cfg_tile_tag),
        .busy(op_busy), .done(op_done), .fault(op_fault),
        .group_mask_valid(op_group_mask_valid),
        .group_mask_ready(op_group_mask_ready),
        .group_mask_position(op_group_mask_position),
        .group_mask_bits(op_group_mask_bits),
        .activation_req_valid(op_activation_req_valid),
        .activation_req_ready(op_activation_req_ready),
        .activation_req_position(op_activation_req_position),
        .activation_req_group(op_activation_req_group),
        .activation_rsp_valid(op_activation_rsp_valid),
        .activation_rsp_ready(op_activation_rsp_ready),
        .activation_rsp_position(op_activation_rsp_position),
        .activation_rsp_group(op_activation_rsp_group),
        .activation_rsp_spike(op_activation_rsp_spike),
        .activation_rsp_winograd_spike((LANES*6)'(activation_rsp_cut_m_payload.winograd_spike)),
        .activation_rsp_winograd_component(activation_rsp_cut_m_payload.winograd_component),
        .activation_rsp_lane_valid(op_activation_rsp_lane_valid),
        .activation_rsp_dw_spike(op_activation_rsp_dw_spike),
        .activation_rsp_pe_lane_valid(
            op_activation_rsp_pe_lane_valid),
        .weight_replay_req_valid(wb_replay_req_valid),
        .weight_replay_req_ready(wb_replay_req_ready),
        .weight_replay_req_group(wb_replay_req_group),
        .weight_replay_rsp_valid(wb_replay_rsp_valid),
        .weight_replay_rsp_ready(wb_replay_rsp_ready),
        .weight_replay_rsp_weight(wb_replay_rsp_weight),
        .weight_replay_rsp_restore(wb_replay_rsp_restore),
        .weight_replay_rsp_bias(wb_replay_rsp_bias),
        .weight_replay_rsp_pe_mask(wb_replay_rsp_pe_mask),
        .weight_replay_rsp_group(wb_replay_rsp_group),
        .weight_replay_rsp_last_group(wb_replay_rsp_last_group),
        .weight_replay_rsp_tile_tag(wb_replay_rsp_tile_tag),
        .tail_weight_replay_req_valid(wb_tail_replay_req_valid),
        .tail_weight_replay_req_ready(wb_tail_replay_req_ready),
        .tail_weight_replay_req_group(wb_tail_replay_req_group),
        .tail_weight_replay_rsp_valid(wb_tail_replay_rsp_valid),
        .tail_weight_replay_rsp_ready(wb_tail_replay_rsp_ready),
        .tail_weight_replay_rsp_weight(wb_tail_replay_rsp_weight),
        .tail_weight_replay_rsp_bias(wb_tail_replay_rsp_bias),
        .tail_weight_replay_rsp_pe_mask(
            wb_tail_replay_rsp_pe_mask),
        .tail_weight_replay_rsp_group(wb_tail_replay_rsp_group),
        .tail_weight_replay_rsp_last_group(
            wb_tail_replay_rsp_last_group),
        .tail_weight_replay_rsp_tile_tag(
            wb_tail_replay_rsp_tile_tag),
        .result_valid(op_result_valid),
        .result_ready(op_result_ready),
        .result_position(op_result_position),
        .result_output_base(op_result_output_base),
        .result_tile_tag(op_result_tile_tag),
        .result_pe_mask(op_result_pe_mask),
        .result_acc(op_result_acc),
        .run_cycles(run_cycles),
        .activation_requests(activation_requests),
        .weight_replay_requests(weight_replay_requests),
        .joined_replay_groups(joined_replay_groups),
        .scalar_equivalent_groups(scalar_equivalent_groups),
        .result_batches(result_batches),
        .source_join_wait_cycles(source_join_wait_cycles),
        .result_backpressure_cycles(result_backpressure_cycles)
    );

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((PE_COUNT != 24) || (LANES != 32) || (BW_W != 10) ||
            (BW_BIAS != 32) || (BW_ACC != 48) ||
            ((DISABLE_WINOGRAD_DATAPATH != 0) && (DISABLE_WINOGRAD_DATAPATH != 1)) ||
            ((DISABLE_WINOGRAD_DATAPATH != 0) && (CLIENT1_ONLY == 0)) ||
            ((CLIENT1_ONLY != 0) && (CLIENT1_ONLY != 1)) ||
            (MAX_POSITIONS != ((CLIENT1_ONLY != 0) ? 196 : 12544)) ||
            (MAX_GROUPS != ((CLIENT1_ONLY != 0) ?
                (ENABLE_WINOGRAD_F23 ? 48 : 36) : (ENABLE_WINOGRAD_F23 ? 128 : 72))) ||
            (MAX_OUTPUTS != 1000) || (POS_W != 14) ||
            (CLIENT1_POS_W != 8) ||
            ((CLIENT1_ONLY != 0) ? (DW_TAPS_PER_PE != 9) :
             ((DW_TAPS_PER_PE != 2) && (DW_TAPS_PER_PE != 4) &&
              (DW_TAPS_PER_PE != 8) && (DW_TAPS_PER_PE != 16) && (DW_TAPS_PER_PE != 25))) ||
            ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
             (ENABLE_G2_EXACT_EVENT_SUPPORT != 1)) ||
            ((ENABLE_OP05_P24P8_E32 != 0) &&
             (ENABLE_OP05_P24P8_E32 != 1)))
            $fatal(1, "P24_SHARED_COMPUTE_STATIC_CONTRACT_MISMATCH");
    end

    always_ff @(posedge clk) begin
        // C0 may take an empty control epoch for the unchanged adoption FSM,
        // but it must never send compute or payload into a C1-only array.
        if (rst_n && !clear && (DISABLE_WINOGRAD_DATAPATH != 0) &&
            c1_start_valid && c1_start_ready && c1_cfg_winograd_f23)
            $fatal(1,"DEDICATED_TF_DIRECT_ONLY_WINOGRAD_ESCAPE");
        if (rst_n && !clear && (CLIENT1_ONLY != 0) &&
            (c0_stage_begin_valid || c0_stage_weight_valid || c0_stage_bias_valid ||
             c0_activate_valid || c0_start_valid || c0_group_mask_valid ||
             c0_activation_rsp_valid))
            $fatal(1,"CLIENT1_ONLY_C0_PAYLOAD_ESCAPE");
        if (rst_n && clear && !fault_active && !resource_idle)
            $fatal(1,
                "P24_SHARED_COMPUTE_NORMAL_CLEAR_WHILE_RESOURCE_ACTIVE");
        if (rst_n && !clear) begin
            if ((release_control_idle_now && release_compute_idle_now &&
                 release_cut_idle_now) !== resource_idle)
                $fatal(1,
                    "P24_SHARED_COMPUTE_RELEASE_PARTITION_MISMATCH");
            if (release_drained_q &&
                (!release_epoch_active_q ||
                 (release_drained_owner_q != release_epoch_owner_q)))
                $fatal(1,
                    "P24_SHARED_COMPUTE_RELEASE_CERTIFICATE_OWNER_MISMATCH");
            if (fault_active && (c0_release_ready || c1_release_ready))
                $fatal(1,
                    "P24_SHARED_COMPUTE_FAULT_CYCLE_RELEASE_READY");
            if (op05_run_active_q &&
                ((wb_replay_req_valid && wb_replay_req_ready) !=
                 (wb_tail_replay_req_valid &&
                  wb_tail_replay_req_ready)))
                $fatal(1,
                    "P24_SHARED_OP05_WEIGHT_REQUEST_NOT_ATOMIC");
            if (op05_run_active_q &&
                (wb_replay_rsp_valid !=
                 wb_tail_replay_rsp_valid))
                $fatal(1,
                    "P24_SHARED_OP05_WEIGHT_RESPONSE_NOT_COSCHEDULED");
            if (op05_run_active_q && wb_replay_rsp_valid &&
                ((wb_replay_rsp_group !=
                  wb_tail_replay_rsp_group) ||
                 (wb_replay_rsp_last_group !=
                  wb_tail_replay_rsp_last_group) ||
                 (wb_replay_rsp_tile_tag !=
                  TILE_TAG_W'(16'h0500)) ||
                 (wb_tail_replay_rsp_tile_tag !=
                  TILE_TAG_W'(16'h0501))))
                $fatal(1,
                    "P24_SHARED_OP05_WEIGHT_RESPONSE_METADATA");
            if (op_activation_req_valid && !op_busy)
                $fatal(1,
                    "P24_SHARED_COMPUTE_ACTIVATION_REQ_WITHOUT_BUSY");
            if (!$onehot0({c1_grant, c0_grant}))
                $fatal(1, "P24_SHARED_COMPUTE_GRANT_NOT_ONEHOT0");
            if (!$onehot0({c1_start_ingress_valid_q,
                           c0_start_ingress_valid_q}) ||
                !$onehot0({c1_activate_ingress_valid_q,
                           c0_activate_ingress_valid_q}))
                $fatal(1, "P24_SHARED_COMPUTE_INGRESS_NOT_ONEHOT0");
            if (ingress_fault_block &&
                (c0_start_ready || c1_start_ready ||
                 c0_activate_ready || c1_activate_ready ||
                 c0_start_ingress_push || c1_start_ingress_push ||
                 c0_activate_ingress_push || c1_activate_ingress_push))
                $fatal(1,
                    "P24_SHARED_COMPUTE_FAULT_CYCLE_INGRESS_HANDSHAKE");
            if (fault_active &&
                (c0_stage_begin_ready || c1_stage_begin_ready ||
                 c0_stage_weight_ready || c1_stage_weight_ready ||
                 c0_stage_bias_ready || c1_stage_bias_ready ||
                 c0_group_mask_ready || c1_group_mask_ready ||
                 c0_activation_rsp_ready || c1_activation_rsp_ready ||
                 c0_stage_done || c1_stage_done ||
                 c0_copy_done || c1_copy_done || c0_done || c1_done ||
                 c0_activation_req_valid || c1_activation_req_valid ||
                 c0_result_valid || c1_result_valid))
                $fatal(1,
                    "P24_SHARED_COMPUTE_FAULT_CYCLE_PUBLIC_HANDSHAKE");
            if (!c0_grant &&
                (c0_stage_begin_ready || c0_stage_weight_ready ||
                 c0_stage_bias_ready || c0_activate_ready ||
                 c0_start_ready || c0_activation_rsp_ready ||
                 c0_group_mask_ready || c0_result_valid))
                $fatal(1, "P24_SHARED_COMPUTE_INACTIVE_C0_HANDSHAKE");
            if (!c1_grant &&
                (c1_stage_begin_ready || c1_stage_weight_ready ||
                 c1_stage_bias_ready || c1_activate_ready ||
                 c1_start_ready || c1_activation_rsp_ready ||
                 c1_group_mask_ready || c1_result_valid))
                $fatal(1, "P24_SHARED_COMPUTE_INACTIVE_C1_HANDSHAKE");
            if ((c0_result_valid && c1_result_valid) ||
                (c0_activation_req_valid && c1_activation_req_valid))
                $fatal(1, "P24_SHARED_COMPUTE_RESPONSE_CROSSED_CLIENTS");
            if ((c0_done || c1_done) && !completion_drained)
                $fatal(1, "P24_SHARED_COMPUTE_DONE_BEFORE_DRAIN");
            if (start_cmd_pop && start_outstanding_q)
                $fatal(1,
                    "P24_SHARED_COMPUTE_OVERLAPPING_START_OUTSTANDING");
            if (op_done && !start_outstanding_q)
                $fatal(1,
                    "P24_SHARED_COMPUTE_DONE_WITHOUT_OUTSTANDING_START");
            if (completion_pending_q && !start_outstanding_q)
                $fatal(1,
                    "P24_SHARED_COMPUTE_COMPLETION_WITHOUT_OUTSTANDING_START");
            if (start_outstanding_q &&
                (!owner_valid || (active_run_owner_q != owner_id)))
                $fatal(1,
                    "P24_SHARED_COMPUTE_ACTIVE_RUN_OWNER_MISMATCH");
            if ((c0_done || c1_done) && start_outstanding_q)
                $fatal(1,
                    "P24_SHARED_COMPUTE_DONE_BEFORE_OUTSTANDING_RETIRE");
            if ((op_activation_req_ready !== activation_req_cut_s_ready) ||
                (op_result_ready !== result_cut_s_ready))
                $fatal(1,
                    "P24_SHARED_COMPUTE_INTERNAL_DRAIN_READY_FEEDBACK");
            if (!start_outstanding_q &&
                (op_activation_req_valid || op_result_valid))
                $fatal(1,
                    "P24_SHARED_COMPUTE_INTERNAL_VALID_WITHOUT_RUN");
            if ((c0_done && !c0_grant) || (c1_done && !c1_grant))
                $fatal(1, "P24_SHARED_COMPUTE_DONE_OWNER_MISMATCH");
            if ((release_c0_fire || release_c1_fire) && !resource_idle)
                $fatal(1, "P24_SHARED_COMPUTE_RELEASE_BEFORE_DRAIN");
            if (activate_token_valid_q &&
                (!owner_valid ||
                 (activate_token_owner_q != owner_id)))
                $fatal(1,
                    "P24_SHARED_COMPUTE_ACTIVATE_TOKEN_OWNER_MISMATCH");
            if (activate_token_push &&
                (!owner_valid ||
                 (activate_token_s_owner != owner_id)))
                $fatal(1,
                    "P24_SHARED_COMPUTE_ACTIVATE_TOKEN_PUSH_OWNER_MISMATCH");
            if (wb_activate_valid !== activate_token_valid_q)
                $fatal(1,
                    "P24_SHARED_COMPUTE_ACTIVATE_VALID_BYPASSED_TOKEN_Q");
            if (c1_grant && op_activation_req_valid &&
                (op_activation_req_position >= CLIENT1_MAX_POSITIONS))
                $fatal(1, "P24_SHARED_COMPUTE_C1_POSITION_OVERFLOW");
        end
    end
    // synthesis translate_on
`endif
endmodule

// 26101612: response-only two-entry precapture ring. Payload write enables
// depend only on registered local credit and write pointer, never m_ready,
// reset, clear or s_valid. Read pointers are replicated by 64-bit locality.
// Preserve the conservative full-to-nonfull admission bubble exactly.
module v5_p24_ready_cut_precapture_ring2 #(
    parameter integer PAYLOAD_W=1,
    parameter integer CHUNK_W=64
)(
    input logic clk,rst_n,clear,s_valid,
    output logic s_ready,
    input logic [PAYLOAD_W-1:0] s_payload,
    output logic m_valid,
    input logic m_ready,
    output wire [PAYLOAD_W-1:0] m_payload
);
    logic [1:0] count_q,count_next;
    (* keep="true", max_fanout=16 *) logic s_ready_q;
    wire push=s_valid && s_ready_q;
    wire pop=m_valid && m_ready;
    assign s_ready=s_ready_q;
    assign m_valid=(count_q!=0);
    always_comb begin
        count_next=count_q;
        case({push,pop})
            2'b10:count_next=count_q+2'd1;
            2'b01:count_next=count_q-2'd1;
            default:count_next=count_q;
        endcase
    end
    always_ff @(posedge clk) begin
        if(!rst_n || clear) begin count_q<=0;s_ready_q<=1;end
        else begin count_q<=count_next;s_ready_q<=(count_next!=2);end
    end
    for(genvar g=0;g<(PAYLOAD_W+CHUNK_W-1)/CHUNK_W;g++) begin: chunk
        localparam integer LO=g*CHUNK_W;
        localparam integer CW=(PAYLOAD_W-LO<CHUNK_W)?PAYLOAD_W-LO:CHUNK_W;
        (* ram_style="registers", shreg_extract="no" *)
        logic [CW-1:0] bank0_payload_q,bank1_payload_q;
        (* keep="true", dont_touch="true" *) logic read_ptr_q,write_ptr_q;
        // On a flush these speculative writes are discarded by occupancy.
        // Without a push the writable slot remains invalid and may be overwritten.
        always_ff @(posedge clk) begin
            if(push && !write_ptr_q) bank0_payload_q<=s_payload[LO+:CW];
            if(push &&  write_ptr_q) bank1_payload_q<=s_payload[LO+:CW];
        end
        always_ff @(posedge clk) begin
            if(!rst_n || clear) begin read_ptr_q<=0;write_ptr_q<=0;end
            else begin
                if(push) write_ptr_q<=!write_ptr_q;
                if(pop) read_ptr_q<=!read_ptr_q;
            end
        end
        assign m_payload[LO+:CW]=read_ptr_q?bank1_payload_q:bank0_payload_q;
    end
`ifdef V5_SIM_ASSERTS
    always_ff @(posedge clk) if(rst_n && !clear) begin
        if(count_q>2 || s_ready_q!==(count_q!=2)) $fatal(1,"RESPONSE_RING_CREDIT");
    end
`endif
endmodule


// Result-only ring: local registered credit owns each write slot.
// READY retires the pointer rather than clocking every result payload bit.
// Request cuts retain their registered-head implementation.
module v5_p24_result_ready_ring2 #(parameter integer PAYLOAD_W=1)(
 input logic clk,rst_n,clear,s_valid,
 output logic s_ready,input logic [PAYLOAD_W-1:0] s_payload,
 output logic m_valid,input logic m_ready,
 output logic [PAYLOAD_W-1:0] m_payload,
 output logic m_follow_valid
);
 (* ram_style="registers",shreg_extract="no" *) logic [PAYLOAD_W-1:0] payload_q[0:1];
 (* keep="true",max_fanout=16 *) logic wr_ptr_q,rd_ptr_q;
 logic [1:0] count_q,count_next;
 (* keep="true",max_fanout=16 *) logic s_ready_q;
 wire push=s_valid&&s_ready_q;
 wire pop=m_valid&&m_ready;
 assign s_ready=s_ready_q;
 assign m_valid=count_q!=0;
 assign m_payload=payload_q[rd_ptr_q];
 // Only meaningful when the current head is retired. A concurrent push to
 // the other free bank is a complete accepted beat, never speculative VALID.
 assign m_follow_valid=(count_q==2) || ((count_q==1) && push);
 always_comb begin
   count_next=count_q;
   case({push,pop})
     2'b10:count_next=count_q+2'd1;
     2'b01:count_next=count_q-2'd1;
     default:;
   endcase
 end
 // Only the unowned write slot is touched. Publication remains a push;
 // reset/clear discard occupancy and need not enter either payload CE.
 always_ff @(posedge clk) if(push)payload_q[wr_ptr_q]<=s_payload;
 always_ff @(posedge clk)begin
   if(!rst_n||clear)begin
     wr_ptr_q<=0;rd_ptr_q<=0;count_q<=0;s_ready_q<=1;
   end else begin
     if(push)wr_ptr_q<=!wr_ptr_q;
     if(pop)rd_ptr_q<=!rd_ptr_q;
     count_q<=count_next;s_ready_q<=count_next!=2;
   end
 end
`ifdef V5_SIM_ASSERTS
 logic stalled_q;logic [PAYLOAD_W-1:0] held_q;
 always_ff @(posedge clk)begin
   if(!rst_n||clear)stalled_q<=0;
   else begin
     if($isunknown(count_q)||count_q>2||s_ready_q!==(count_q!=2))$fatal(1,"RESULT_RING_CREDIT");
     if(stalled_q&&(!m_valid||m_payload!==held_q))$fatal(1,"RESULT_RING_STALLED_DATA");
     stalled_q<=m_valid&&!m_ready;
     if(m_valid&&!m_ready)held_q<=m_payload;
   end
 end
`endif
endmodule
