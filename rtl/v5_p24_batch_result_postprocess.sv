`timescale 1ns/1ps

// Elastic P24 result post-processing pipeline.
//
// The arithmetic contract is intentionally identical to the scalar path in
// v5_q8_to_spike_quantizer followed by the residual/final-spike logic in
// v5_conv_snn_core:
//   1. output_shift 0 passes Q6; output_shift 2 performs symmetric rounding
//      from Q8 to Q6 (half away from zero),
//   2. clamp the quantizer result to signed 10-bit Q6 [-512, 511],
//   3. optionally add the aligned signed-16 identity Q6 value without a
//      second value clamp,
//   4. clamp only the MultiSpike conversion to [0, 256] and round by 64.
//
// Each arithmetic step has its own fixed-latency register.  An output-credit
// counter reserves FIFO space at input acceptance, so arbitrary output
// backpressure is safe without a long ready chain driving thousands of data
// registers.  Steady-state throughput is one complete batch per clock and no
// data path spans rounding + clamp + residual + spike in a single cycle.
// Inactive physical PEs are deterministically zeroed while the original
// contiguous-low P24/P16/P8 mask and metadata remain attached.
module v5_p24_batch_result_postprocess #(
    parameter integer PE_COUNT = 24,
    parameter integer BW_ACC = 48,
    parameter integer MAX_POSITIONS = 196,
    parameter integer MAX_OUTPUTS = 1000,
    parameter integer TILE_TAG_W = 16,
    parameter integer OUTPUT_FIFO_DEPTH = 8,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter bit ENABLE_POST_BUFGCE = 1'b0,
    parameter bit ENABLE_R7_POSTPROCESS_HOLD = 1'b0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  tri0  wake_hint,

    input  logic in_valid,
    output logic in_ready,
    input  logic [PE_COUNT*BW_ACC-1:0] in_acc,
    input  logic [PE_COUNT-1:0] in_pe_mask,
    input  logic [POS_W-1:0] in_position,
    input  logic [OUTPUT_W-1:0] in_output_base,
    input  logic [TILE_TAG_W-1:0] in_tile_tag,
    input  logic [5:0] cfg_output_shift,
    input  logic cfg_residual_add,
    input  logic [PE_COUNT*16-1:0] in_identity_q6,

    output logic out_valid,
    input  logic out_ready,
    output logic [PE_COUNT*32-1:0] out_value_q6,
    output logic [PE_COUNT*3-1:0] out_spike_q0,
    output logic [PE_COUNT-1:0] out_pe_mask,
    output logic [POS_W-1:0] out_position,
    output logic [OUTPUT_W-1:0] out_output_base,
    output logic [TILE_TAG_W-1:0] out_tile_tag
);
    // Stage 0: lossless input capture.
    // s0_valid, s0_identity_q6, and outstanding_q remain on clk (g0) so
    // identity-store paths stay strictly intra-clock; s0_acc and Stages 1..4
    // + output FIFO run on post_clk (parallel BUFGCE when ENABLE_POST_BUFGCE=1).
    logic s0_valid;
    (* shreg_extract = "no", max_fanout = 64 *) logic s0_valid_ce_q;
    logic [PE_COUNT*BW_ACC-1:0] s0_acc;
    logic [PE_COUNT-1:0] s0_mask;
    logic [POS_W-1:0] s0_position;
    logic [OUTPUT_W-1:0] s0_output_base;
    logic [TILE_TAG_W-1:0] s0_tile_tag;
    logic [5:0] s0_output_shift;
    logic s0_residual_add;
    (* shreg_extract = "no" *) logic [PE_COUNT*16-1:0] s0_identity_q6;

    // Stage 1: symmetric rounding / explicit shift-mode selection.
    logic s1_valid;
    (* shreg_extract = "no", max_fanout = 64 *) logic s1_valid_ce_q;
    logic [PE_COUNT*BW_ACC-1:0] s1_rounded_q6;
    logic [PE_COUNT-1:0] s1_mask;
    logic [POS_W-1:0] s1_position;
    logic [OUTPUT_W-1:0] s1_output_base;
    logic [TILE_TAG_W-1:0] s1_tile_tag;
    logic s1_residual_add;
    (* shreg_extract = "no" *) logic [PE_COUNT*16-1:0] s1_identity_q6;

    // Stage 2: signed-10-bit Q6 clamp.
    logic s2_valid;
    (* shreg_extract = "no", max_fanout = 64 *) logic s2_valid_ce_q;
    logic [PE_COUNT*32-1:0] s2_quantized_q6;
    logic [PE_COUNT-1:0] s2_mask;
    logic [POS_W-1:0] s2_position;
    logic [OUTPUT_W-1:0] s2_output_base;
    logic [TILE_TAG_W-1:0] s2_tile_tag;
    logic s2_residual_add;
    (* shreg_extract = "no" *) logic [PE_COUNT*16-1:0] s2_identity_q6;

    // Stage 3: optional residual addition.
    logic s3_valid;
    (* shreg_extract = "no", max_fanout = 64 *) logic s3_valid_ce_q;
    logic [PE_COUNT*32-1:0] s3_final_q6;
    logic [PE_COUNT-1:0] s3_mask;
    logic [POS_W-1:0] s3_position;
    logic [OUTPUT_W-1:0] s3_output_base;
    logic [TILE_TAG_W-1:0] s3_tile_tag;

    // Stage 4: final MultiSpike conversion.
    logic s4_valid;
    logic [PE_COUNT*32-1:0] s4_final_q6;
    logic [PE_COUNT*3-1:0] s4_spike_q0;
    logic [PE_COUNT-1:0] s4_mask;
    logic [POS_W-1:0] s4_position;
    logic [OUTPUT_W-1:0] s4_output_base;
    logic [TILE_TAG_W-1:0] s4_tile_tag;

    integer pe_i;

    localparam integer FIFO_PTR_W =
        (OUTPUT_FIFO_DEPTH <= 1) ? 1 : $clog2(OUTPUT_FIFO_DEPTH);
    localparam integer FIFO_COUNT_W =
        (OUTPUT_FIFO_DEPTH <= 1) ? 1 : $clog2(OUTPUT_FIFO_DEPTH + 1);
    // Each pointer bit addresses more than one thousand shallow distributed
    // RAM data lanes in the production P24 instance.  Synthesis-time register
    // replication keeps those read/write-address roots beside their RAM slices;
    // every replica still advances from the same registered FIFO event.
    (* shreg_extract = "no", max_fanout = 64 *)
    logic [FIFO_PTR_W-1:0] fifo_wr_ptr_q;
    (* shreg_extract = "no", max_fanout = 64 *)
    logic [FIFO_PTR_W-1:0] fifo_rd_ptr_q;
    logic [FIFO_COUNT_W-1:0] fifo_count_q;
    logic [FIFO_COUNT_W-1:0] outstanding_q;
    (* ram_style = "distributed" *)
    logic [PE_COUNT*32-1:0]
        fifo_value_mem [0:OUTPUT_FIFO_DEPTH-1];
    (* ram_style = "distributed" *)
    logic [PE_COUNT*3-1:0]
        fifo_spike_mem [0:OUTPUT_FIFO_DEPTH-1];
    (* ram_style = "distributed" *)
    logic [PE_COUNT-1:0]
        fifo_mask_mem [0:OUTPUT_FIFO_DEPTH-1];
    (* ram_style = "distributed" *)
    logic [POS_W-1:0]
        fifo_position_mem [0:OUTPUT_FIFO_DEPTH-1];
    (* ram_style = "distributed" *)
    logic [OUTPUT_W-1:0]
        fifo_output_base_mem [0:OUTPUT_FIFO_DEPTH-1];
    (* ram_style = "distributed" *)
    logic [TILE_TAG_W-1:0]
        fifo_tile_tag_mem [0:OUTPUT_FIFO_DEPTH-1];
    logic in_fire;
    logic out_fire;
    logic fifo_write;

    wire post_clk;
    logic post_awake;
    logic post_pending_clear_q;
    logic post_clear_to_pipe;

    generate
        if (ENABLE_POST_BUFGCE) begin : g_post_bufgce
            // Drives only the falling-edge BUFGCE enable register, so placement can move it freely.
            (* DONT_TOUCH = "TRUE" *) logic post_clk_en_q = 1'b1;
            // Same value on every clock, for the local logic.
            (* DONT_TOUCH = "TRUE" *) logic post_local_en_q = 1'b1;
            logic [3:0] post_awake_pipe_q = 4'hF;
            logic [3:0] post_drain_q = 4'hF;
            wire post_active_c = !rst_n || clear || post_pending_clear_q ||
                wake_hint || in_valid || s0_valid || (outstanding_q != '0) ||
                s1_valid || s2_valid || s3_valid || s4_valid || (fifo_count_q != '0);
            assign post_awake = post_local_en_q && post_awake_pipe_q[3];
            assign post_clear_to_pipe = (clear || post_pending_clear_q) && post_awake;
            always_ff @(posedge clk) begin
                if (!rst_n) begin
                    post_drain_q         <= 4'hF;
                    post_clk_en_q        <= 1'b1;
                    post_local_en_q      <= 1'b1;
                    post_awake_pipe_q    <= 4'hF;
                    post_pending_clear_q <= 1'b0;
                end else begin
                    if (post_active_c) begin
                        post_drain_q  <= 4'd14;
                        post_clk_en_q <= 1'b1;
                        post_local_en_q <= 1'b1;
                    end else if (post_drain_q != 4'd0) begin
                        post_drain_q  <= post_drain_q - 4'd1;
                        post_clk_en_q <= 1'b1;
                        post_local_en_q <= 1'b1;
                    end else begin
                        post_clk_en_q <= 1'b0;
                        post_local_en_q <= 1'b0;
                    end
                    if (!post_local_en_q || (!post_active_c && post_drain_q == 4'd0))
                        post_awake_pipe_q <= 4'b0000;
                    else
                        post_awake_pipe_q <= {post_awake_pipe_q[2:0], 1'b1};
                    if (clear && !post_awake)
                        post_pending_clear_q <= 1'b1;
                    else if (post_awake)
                        post_pending_clear_q <= 1'b0;
                end
            end
`ifdef SYNTHESIS
            (* keep = "true", equivalent_register_removal = "no" *)
            logic post_clk_en_neg_q = 1'b1;
            always_ff @(negedge clk) post_clk_en_neg_q <= post_clk_en_q;
            (* DONT_TOUCH = "TRUE" *)
            BUFGCE #(.CE_TYPE("SYNC"), .SIM_DEVICE("ULTRASCALE_PLUS")) u_bufgce_post (
                .I(clk),
                .CE(post_clk_en_neg_q),
                .O(post_clk)
            );
`else
            assign post_clk = clk;
            always_ff @(posedge clk) if (rst_n && !post_awake) begin
                if (post_clear_to_pipe || in_fire || s0_valid || s1_valid ||
                    s2_valid || s3_valid || s4_valid || (fifo_count_q != '0) ||
                    (outstanding_q != '0) || out_valid)
                    $fatal(1, "POST_BUFGCE_SLEEP_VIOLATION");
            end
`endif
        end else begin : g_no_post_bufgce
            assign post_clk = clk;
            assign post_awake = 1'b1;
            assign post_pending_clear_q = 1'b0;
            assign post_clear_to_pipe = clear;
        end
    endgenerate

    // Preserve one same-cycle shift-mode root beside each arithmetic lane.
    // The global mode formerly drove more than 4400 rounding mux inputs.
    (* keep="true",dont_touch="true" *) logic [5:0] s0_lane_shift[0:PE_COUNT-1];
    for(genvar local_lane=0;local_lane<PE_COUNT;local_lane++)begin:g_shift_local
        always_ff @(posedge post_clk)s0_lane_shift[local_lane]<=cfg_output_shift;
    end

    function automatic logic signed [BW_ACC-1:0] round_to_q6(
        input logic signed [BW_ACC-1:0] acc,
        input logic [5:0] shift
    );
        logic signed [BW_ACC-1:0] rounded;
        begin
            unique case (shift)
                6'd0: rounded = acc;
                6'd2: begin
                    if (acc >= 0)
                        rounded = (acc + BW_ACC'(2)) >>> 2;
                    else
                        rounded = -(((-acc) + BW_ACC'(2)) >>> 2);
                end
                default: rounded = '0;
            endcase
            round_to_q6 = rounded;
        end
    endfunction

    // 2026-09-20: exact range encoding only. External/register/FIFO widths,
    // stage count and rounding/wrap semantics are unchanged.
    function automatic logic signed [9:0] clamp_quantized_q6(
        input logic signed [BW_ACC-1:0] rounded
    );
        begin
            if (rounded > BW_ACC'(511))
                clamp_quantized_q6 = 10'sd511;
            else if (rounded < -BW_ACC'(512))
                clamp_quantized_q6 = -10'sd512;
            else
                clamp_quantized_q6 = $signed(rounded[9:0]);
        end
    endfunction

    // signed10 + signed16 ranges from -33280 to +33278, which is
    // exactly representable in signed17. The signed function result is
    // sign-extended into the existing 32-bit stage-3 lane.
    function automatic logic signed [16:0] add_residual_q6(
        input logic signed [9:0] quantized_q6,
        input logic signed [15:0] identity_q6
    );
        begin
            add_residual_q6 = $signed({{7{quantized_q6[9]}}, quantized_q6}) +
                $signed({identity_q6[15], identity_q6});
        end
    endfunction

    function automatic logic [2:0] final_spike(
        input logic signed [31:0] value_q6
    );
        logic [8:0] spike_clamped;
        logic [9:0] rounded_spike;
        begin
            if (value_q6 < 0)
                spike_clamped = 9'd0;
            else if (value_q6 > 32'sd256)
                spike_clamped = 9'd256;
            else
                spike_clamped = value_q6[8:0];
            // [0,256] + 32 is [32,288]; quotient fits the same 3 bits.
            rounded_spike = {1'b0, spike_clamped} + 10'd32;
            final_spike = rounded_spike[8:6];
        end
    endfunction

    function automatic [FIFO_PTR_W-1:0] fifo_next_ptr(
        input logic [FIFO_PTR_W-1:0] ptr
    );
        begin
            if (ptr == FIFO_PTR_W'(OUTPUT_FIFO_DEPTH - 1))
                fifo_next_ptr = '0;
            else
                fifo_next_ptr = ptr + 1'b1;
        end
    endfunction

    assign out_valid = (fifo_count_q != 0) && !post_pending_clear_q;
    assign out_fire = out_valid && out_ready;
    // Credit is derived only from registered occupancy.  This deliberately
    // avoids a combinational out_ready -> out_fire -> in_ready return path;
    // depth eight still preserves II=1 for the fixed five-stage pipeline.
    assign in_ready = rst_n && !clear && post_awake && !post_pending_clear_q &&
        (outstanding_q < FIFO_COUNT_W'(OUTPUT_FIFO_DEPTH));
    assign in_fire = in_valid && in_ready;
    assign fifo_write = s4_valid;

    assign out_value_q6 = fifo_value_mem[fifo_rd_ptr_q];
    assign out_spike_q0 = fifo_spike_mem[fifo_rd_ptr_q];
    assign out_pe_mask = fifo_mask_mem[fifo_rd_ptr_q];
    assign out_position = fifo_position_mem[fifo_rd_ptr_q];
    assign out_output_base = fifo_output_base_mem[fifo_rd_ptr_q];
    assign out_tile_tag = fifo_tile_tag_mem[fifo_rd_ptr_q];

    // Payload is owned solely by its valid token. Clear cancels all tokens
    // and FIFO credits synchronously; unowned data may change on that edge.
    // No rst_n/clear enable cone reaches the wide arithmetic registers.
    always_ff @(posedge post_clk) begin : reset_free_arithmetic_payload
        if (ENABLE_R7_POSTPROCESS_HOLD) begin
            // R7 (from v8_plus 8b8462d0): stage 1 consumes only lanes owned
            // by a valid, unmasked token; other lanes keep their old value.
            for (int lane = 0; lane < PE_COUNT; lane++) begin
                if (in_valid && in_pe_mask[lane])
                    s0_acc[lane*BW_ACC +: BW_ACC] <= in_acc[lane*BW_ACC +: BW_ACC];
            end
        end else begin
            s0_acc <= in_acc;
        end
        s0_mask <= in_pe_mask;
        s0_position <= in_position;
        s0_output_base <= in_output_base;
        s0_tile_tag <= in_tile_tag;
        s0_output_shift <= cfg_output_shift;
        s0_residual_add <= cfg_residual_add;

        if (s0_valid_ce_q) begin
            for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                if (s0_mask[pe_i])
                    s1_rounded_q6[pe_i*BW_ACC +: BW_ACC] <=
                        round_to_q6($signed(
                            s0_acc[pe_i*BW_ACC +: BW_ACC]),
                            s0_lane_shift[pe_i]);
                else
                    s1_rounded_q6[pe_i*BW_ACC +: BW_ACC] <= '0;
            end
            s1_mask <= s0_mask;
            s1_position <= s0_position;
            s1_output_base <= s0_output_base;
            s1_tile_tag <= s0_tile_tag;
            s1_residual_add <= s0_residual_add;
            s1_identity_q6 <= s0_identity_q6;
        end

        if (s1_valid_ce_q) begin
            for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                if (s1_mask[pe_i])
                    s2_quantized_q6[pe_i*32 +: 32] <=
                        clamp_quantized_q6($signed(
                            s1_rounded_q6[pe_i*BW_ACC +: BW_ACC]));
                else
                    s2_quantized_q6[pe_i*32 +: 32] <= '0;
            end
            s2_mask <= s1_mask;
            s2_position <= s1_position;
            s2_output_base <= s1_output_base;
            s2_tile_tag <= s1_tile_tag;
            s2_residual_add <= s1_residual_add;
            s2_identity_q6 <= s1_identity_q6;
        end

        if (s2_valid_ce_q) begin
            for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                if (!s2_mask[pe_i])
                    s3_final_q6[pe_i*32 +: 32] <= '0;
                else if (s2_residual_add)
                    s3_final_q6[pe_i*32 +: 32] <=
                        add_residual_q6(
                            $signed(s2_quantized_q6[pe_i*32 +: 10]),
                            $signed(s2_identity_q6[pe_i*16 +: 16]));
                else
                    s3_final_q6[pe_i*32 +: 32] <=
                        $signed(s2_quantized_q6[pe_i*32 +: 32]);
            end
            s3_mask <= s2_mask;
            s3_position <= s2_position;
            s3_output_base <= s2_output_base;
            s3_tile_tag <= s2_tile_tag;
        end

        if (s3_valid_ce_q) begin
            for (pe_i = 0; pe_i < PE_COUNT; pe_i = pe_i + 1) begin
                s4_final_q6[pe_i*32 +: 32] <=
                    s3_mask[pe_i] ?
                    $signed(s3_final_q6[pe_i*32 +: 32]) : 32'sd0;
                s4_spike_q0[pe_i*3 +: 3] <= s3_mask[pe_i] ?
                    final_spike($signed(
                        s3_final_q6[pe_i*32 +: 32])) : 3'd0;
            end
            s4_mask <= s3_mask;
            s4_position <= s3_position;
            s4_output_base <= s3_output_base;
            s4_tile_tag <= s3_tile_tag;
        end
    end

    always_ff @(posedge clk) begin
        s0_identity_q6 <= in_identity_q6;
        if (!rst_n || clear || post_clear_to_pipe) begin
            s0_valid      <= 1'b0;
            s0_valid_ce_q <= 1'b0;
            outstanding_q <= '0;
        end else begin
            s0_valid      <= in_fire;
            s0_valid_ce_q <= in_fire;
            unique case ({in_fire, out_fire})
                2'b10: outstanding_q <= outstanding_q + 1'b1;
                2'b01: outstanding_q <= outstanding_q - 1'b1;
                default: outstanding_q <= outstanding_q;
            endcase
        end
    end

    always_ff @(posedge post_clk) begin
        if (!rst_n || post_clear_to_pipe) begin
            s1_valid      <= 1'b0;
            s1_valid_ce_q <= 1'b0;
            s2_valid      <= 1'b0;
            s2_valid_ce_q <= 1'b0;
            s3_valid      <= 1'b0;
            s3_valid_ce_q <= 1'b0;
            s4_valid      <= 1'b0;
            fifo_wr_ptr_q <= '0;
            fifo_rd_ptr_q <= '0;
            fifo_count_q  <= '0;
        end else begin
            s1_valid      <= s0_valid;
            s1_valid_ce_q <= s0_valid;
            s2_valid      <= s1_valid;
            s2_valid_ce_q <= s1_valid;
            s3_valid      <= s2_valid;
            s3_valid_ce_q <= s2_valid;
            s4_valid      <= s3_valid;

            if (fifo_write) begin
                fifo_value_mem[fifo_wr_ptr_q] <= s4_final_q6;
                fifo_spike_mem[fifo_wr_ptr_q] <= s4_spike_q0;
                fifo_mask_mem[fifo_wr_ptr_q] <= s4_mask;
                fifo_position_mem[fifo_wr_ptr_q] <= s4_position;
                fifo_output_base_mem[fifo_wr_ptr_q] <= s4_output_base;
                fifo_tile_tag_mem[fifo_wr_ptr_q] <= s4_tile_tag;
                fifo_wr_ptr_q <= fifo_next_ptr(fifo_wr_ptr_q);
            end
            if (out_fire)
                fifo_rd_ptr_q <= fifo_next_ptr(fifo_rd_ptr_q);

            unique case ({fifo_write, out_fire})
                2'b10: fifo_count_q <= fifo_count_q + 1'b1;
                2'b01: fifo_count_q <= fifo_count_q - 1'b1;
                default: fifo_count_q <= fifo_count_q;
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic held_output_q;
    logic [PE_COUNT*32-1:0] held_value_q;
    logic [PE_COUNT*3-1:0] held_spike_q;
    logic [PE_COUNT-1:0] held_mask_q;
    logic [POS_W-1:0] held_position_q;
    logic [OUTPUT_W-1:0] held_output_base_q;
    logic [TILE_TAG_W-1:0] held_tile_tag_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear || post_clear_to_pipe) begin
            held_output_q <= 1'b0;
        end else begin
            if (OUTPUT_FIFO_DEPTH < 7)
                $fatal(1,
                    "v5_p24_batch_result_postprocess: OUTPUT_FIFO_DEPTH=%0d is below the seven-credit II=1 minimum",
                    OUTPUT_FIFO_DEPTH);
            if (in_valid && in_ready &&
                (cfg_output_shift != 6'd0) &&
                (cfg_output_shift != 6'd2))
                $fatal(1,
                    "v5_p24_batch_result_postprocess: unsupported output_shift=%0d",
                    cfg_output_shift);
            if (held_output_q &&
                ((out_value_q6 !== held_value_q) ||
                 (out_spike_q0 !== held_spike_q) ||
                 (out_pe_mask !== held_mask_q) ||
                 (out_position !== held_position_q) ||
                 (out_output_base !== held_output_base_q) ||
                 (out_tile_tag !== held_tile_tag_q)))
                $fatal(1,
                    "v5_p24_batch_result_postprocess: output changed under backpressure");
            if (fifo_write &&
                (fifo_count_q == FIFO_COUNT_W'(OUTPUT_FIFO_DEPTH)) &&
                !out_fire)
                $fatal(1,
                    "v5_p24_batch_result_postprocess: output FIFO overflow");
            if ((outstanding_q > FIFO_COUNT_W'(OUTPUT_FIFO_DEPTH)) ||
                (fifo_count_q > outstanding_q))
                $fatal(1,
                    "v5_p24_batch_result_postprocess: credit invariant failed outstanding=%0d fifo=%0d",
                    outstanding_q, fifo_count_q);
            held_output_q <= out_valid && !out_ready;
            if (out_valid && !out_ready) begin
                held_value_q <= out_value_q6;
                held_spike_q <= out_spike_q0;
                held_mask_q <= out_pe_mask;
                held_position_q <= out_position;
                held_output_base_q <= out_output_base;
                held_tile_tag_q <= out_tile_tag;
            end
        end
    end
    // synthesis translate_on
`endif

endmodule
