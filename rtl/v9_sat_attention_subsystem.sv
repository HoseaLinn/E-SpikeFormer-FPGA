`timescale 1ns/1ps

// Synthesizable 4-lane Monotonic Saturating 12-bit SIMD Spiking Attention Subsystem.
// Replaces both v5_p24_attention_operand_store and v5_p24_attention_core:
//   - Direct Q/K/V ingest (tile-major, position-inner) with online 24x24 K-transpose
//     and 24-bit byte-enabled V writes directly into 4 x v9_sat_event_lane.
//   - 4 parallel lanes (96 DSP48E2s in USE_SIMD="FOUR12") executing Heads 0..3 (Pass 0)
//     then Heads 4..7 (Pass 1), sharing one 12-bit accumulator bank across K and Q phases.
//   - Zero-stall streaming output collector using even/odd-slice output BRAM banks (8 RAMB36)
//     so 24-channel output tiles stream in lockstep during Phase Q with 0 bank conflicts
//     for both Stage 3 (dv=64) and Stage 4 (dv=96).
module v9_sat_attention_subsystem #(
    parameter integer PE_COUNT = 24,
    parameter integer POSITIONS = 196,
    parameter integer POS_W = 8,
    parameter integer CHANNEL_W = 10
)(
    input  logic clk,
    input  logic rst_n,
    input  logic operand_clear,
    input  logic attention_clear,
    output logic attention_clear_ready,

    // Operand load interface (from v5_p24_transformer_supervisor)
    input  logic load_begin_valid,
    output logic load_begin_ready,
    input  logic [1:0] load_mode, // 0=Q, 1=K, 2=V
    input  logic [CHANNEL_W-1:0] load_channels,
    input  logic [4:0] load_dk,
    input  logic [6:0] load_dv,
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
    output logic operand_fault,
    output logic q_valid,
    output logic [1:0] q_sealed,
    output logic [2*CHANNEL_W-1:0] q_context_channels,
    output logic [2*5-1:0] q_context_dk,
    output logic [2*8-1:0] q_context_generation,
    output logic k_valid,
    output logic v_valid,

    // Attention execution interface (from v5_p24_transformer_supervisor)
    input  logic start_valid,
    output logic start_ready,
    input  logic [4:0] cfg_dk,
    input  logic [6:0] cfg_dv,
    input  logic [5:0] cfg_scale_num,
    input  logic cfg_context_slot,
    input  logic [7:0] cfg_generation,

    output logic busy,
    output logic done,
    output logic attention_fault,
    output logic [3:0] state,

    // Streaming output (pass-major, token-outer, tile-inner within pass)
    output logic out_valid,
    input  logic out_ready,
    output logic [POS_W-1:0] out_position,
    output logic [CHANNEL_W-1:0] out_output_base,
    output logic [4:0] out_tile,
    output logic [PE_COUNT-1:0] out_pe_mask,
    output logic [PE_COUNT*3-1:0] out_spike,

    output logic [63:0] load_cycles,
    output logic [63:0] run_cycles
);
    localparam logic [1:0] MODE_Q = 2'd0;
    localparam logic [1:0] MODE_K = 2'd1;
    localparam logic [1:0] MODE_V = 2'd2;

    // Exact Stage 3 (scale=32) and Stage 4 (scale=26) 10-bit thresholds
    localparam logic [39:0] THR_STAGE3 = {10'd447, 10'd319, 10'd191, 10'd63};
    localparam logic [39:0] THR_STAGE4 = {10'd551, 10'd393, 10'd236, 10'd78};

    // Helper: divide valid output_base (0, 24, ..., 744) by 24 without a divider
    function automatic logic [4:0] base_to_tile(input logic [CHANNEL_W-1:0] b);
        case (b[9:3])
            7'd0:  base_to_tile = 5'd0;
            7'd3:  base_to_tile = 5'd1;
            7'd6:  base_to_tile = 5'd2;
            7'd9:  base_to_tile = 5'd3;
            7'd12: base_to_tile = 5'd4;
            7'd15: base_to_tile = 5'd5;
            7'd18: base_to_tile = 5'd6;
            7'd21: base_to_tile = 5'd7;
            7'd24: base_to_tile = 5'd8;
            7'd27: base_to_tile = 5'd9;
            7'd30: base_to_tile = 5'd10;
            7'd33: base_to_tile = 5'd11;
            7'd36: base_to_tile = 5'd12;
            7'd39: base_to_tile = 5'd13;
            7'd42: base_to_tile = 5'd14;
            7'd45: base_to_tile = 5'd15;
            7'd48: base_to_tile = 5'd16;
            7'd51: base_to_tile = 5'd17;
            7'd54: base_to_tile = 5'd18;
            7'd57: base_to_tile = 5'd19;
            7'd60: base_to_tile = 5'd20;
            7'd63: base_to_tile = 5'd21;
            7'd66: base_to_tile = 5'd22;
            7'd69: base_to_tile = 5'd23;
            7'd72: base_to_tile = 5'd24;
            7'd75: base_to_tile = 5'd25;
            7'd78: base_to_tile = 5'd26;
            7'd81: base_to_tile = 5'd27;
            7'd84: base_to_tile = 5'd28;
            7'd87: base_to_tile = 5'd29;
            7'd90: base_to_tile = 5'd30;
            7'd93: base_to_tile = 5'd31;
            default: base_to_tile = 5'd0;
        endcase
    endfunction

    function automatic logic [10:0] q_addr_base(input logic slot, input logic pass);
        case ({slot, pass})
            2'b00: q_addr_base = 11'd432;
            2'b01: q_addr_base = 11'd628;
            2'b10: q_addr_base = 11'd824;
            2'b11: q_addr_base = 11'd1020;
        endcase
    endfunction

    // =========================================================================
    // 1. Operand Loader (Q, K with online 24x24 transpose, V with 24b byte-WE)
    // =========================================================================
    logic        ld_active_q;
    logic        ld_finish_pending_q;
    logic        v_st1_valid_q;
    logic [1:0]  ld_mode_q;
    logic [CHANNEL_W-1:0] ld_channels_q;
    logic [4:0]  ld_dk_q;
    logic [6:0]  ld_dv_q;
    logic [1:0]  ld_ctx_mask_q;
    logic [7:0]  ld_gen_q;
    logic [15:0] ld_expected_batches_q;
    logic [15:0] ld_received_batches_q;
    logic        ld_fault_q;
    logic        ld_done_q;

    logic [1:0]  q_sealed_q;
    logic [CHANNEL_W-1:0] q_ctx_ch_q [0:1];
    logic [4:0]  q_ctx_dk_q [0:1];
    logic [7:0]  q_ctx_gen_q [0:1];
    logic        k_valid_q;
    logic        v_valid_q;

    // K transpose double buffer (24 channels x 24 tokens x 3 bits)
    logic [71:0] k_work_q  [0:23];
    logic [71:0] k_flush_q [0:23];
    logic [4:0]  k_sub_q;
    logic [3:0]  k_w_q;
    logic        k_flush_active_q;
    logic [4:0]  k_flush_idx_q;
    logic [4:0]  k_flush_count_q;
    logic [4:0]  k_flush_tile_q;
    logic [3:0]  k_flush_w_q;
    logic        k_flush_is_s3_q;

    // Q Stage-3 8-channel carry buffer (512 x 24b = 1 RAMB18)
    (* ram_style = "block" *) logic [23:0] q_carry_mem [0:511];
    logic [23:0] q_carry_rd_q;
    logic        q_st1_valid_q;
    logic        q_st1_is_s3_q;
    logic        q_st1_ctx_q;
    logic [7:0]  q_st1_pos_q;
    logic [4:0]  q_st1_tile_q;
    logic [71:0] q_st1_spike_q;

    // Lane write signals
    logic [3:0]  lane_op_we;
    logic [10:0] lane_op_wa [0:3];
    logic [71:0] lane_op_wd [0:3];
    logic [11:0] lane_v_we  [0:3];
    logic [8:0]  lane_v_wa  [0:3];
    logic [287:0] lane_v_wd [0:3];

    wire ld_geom_ok =
        ((load_mode == MODE_Q || load_mode == MODE_K) &&
         ((load_channels == 10'd128 && load_dk == 5'd16 && load_dv == 7'd64) ||
          (load_channels == 10'd192 && load_dk == 5'd24 && load_dv == 7'd96))) ||
        ((load_mode == MODE_V) &&
         ((load_channels == 10'd512 && load_dk == 5'd16 && load_dv == 7'd64) ||
          (load_channels == 10'd768 && load_dk == 5'd24 && load_dv == 7'd96)));
    wire ld_ctx_ok = (load_mode == MODE_Q) ?
        ((load_context_count == 2'd1) || (load_context_count == 2'd2 && load_context_slot == 1'b0)) :
        (load_context_count == 2'd1);

    wire [5:0] ld_tiles =
        (load_channels == 10'd128) ? 6'd6  :
        (load_channels == 10'd192) ? 6'd8  :
        (load_channels == 10'd512) ? 6'd22 : 6'd32;

    wire [4:0] cur_load_tile = base_to_tile(load_batch_output_base);
    wire k_tile_end  = (k_w_q == 4'd8) && (k_sub_q == 5'd3);
    wire k_group_end = (k_sub_q == 5'd23) || k_tile_end;

    assign load_begin_ready = rst_n && !operand_clear && !ld_active_q && !ld_finish_pending_q &&
                              !k_flush_active_q && !q_st1_valid_q && !v_st1_valid_q && !busy;
    assign load_batch_ready = rst_n && !operand_clear && ld_active_q && !ld_fault_q &&
        !(ld_mode_q == MODE_K && k_group_end && k_flush_active_q);

    wire load_begin_fire = load_begin_valid && load_begin_ready;
    wire load_batch_fire = load_batch_valid && load_batch_ready;

    assign load_busy = ld_active_q || ld_finish_pending_q || k_flush_active_q || q_st1_valid_q || v_st1_valid_q;
    assign load_done = ld_done_q;
    assign operand_fault = ld_fault_q;
    assign q_valid = |q_sealed_q;
    assign q_sealed = q_sealed_q;
    assign q_context_channels = {q_ctx_ch_q[1], q_ctx_ch_q[0]};
    assign q_context_dk = {q_ctx_dk_q[1], q_ctx_dk_q[0]};
    assign q_context_generation = {q_ctx_gen_q[1], q_ctx_gen_q[0]};
    assign k_valid = k_valid_q;
    assign v_valid = v_valid_q;

    // Q carry BRAM read/write
    wire q_carry_we_c = q_st1_valid_q && q_st1_is_s3_q &&
        (q_st1_tile_q == 5'd0 || q_st1_tile_q == 5'd2 || q_st1_tile_q == 5'd4);
    always_ff @(posedge clk) begin
        if (q_carry_we_c)
            q_carry_mem[{q_st1_ctx_q, q_st1_pos_q}] <= q_st1_spike_q[71:48];
        if (load_batch_fire && ld_mode_q == MODE_Q)
            q_carry_rd_q <= q_carry_mem[{load_batch_context, load_batch_position}];
    end

    // Combinational lane_op_we / lane_op_wa / lane_op_wd (Q stage-1 or K flush; never simultaneous)
    always_comb begin
        for (int l = 0; l < 4; l++) begin
            lane_op_we[l] = 1'b0;
            lane_op_wa[l] = 11'd0;
            lane_op_wd[l] = 72'd0;
        end
        if (q_st1_valid_q) begin
            if (!q_st1_is_s3_q) begin
                // Stage 4: dk=24, tile = head (0..7)
                automatic logic [1:0] ln = q_st1_tile_q[1:0];
                automatic logic       ps = q_st1_tile_q[2];
                lane_op_we[ln] = 1'b1;
                lane_op_wa[ln] = q_addr_base(q_st1_ctx_q, ps) + {3'd0, q_st1_pos_q};
                lane_op_wd[ln] = q_st1_spike_q;
            end else begin
                // Stage 3: dk=16, 6 tiles packing 8 heads across 4 lanes
                case (q_st1_tile_q)
                    5'd0: begin
                        lane_op_we[0] = 1'b1;
                        lane_op_wa[0] = q_addr_base(q_st1_ctx_q, 1'b0) + {3'd0, q_st1_pos_q};
                        lane_op_wd[0] = {24'd0, q_st1_spike_q[47:0]};
                    end
                    5'd1: begin
                        lane_op_we[1] = 1'b1;
                        lane_op_wa[1] = q_addr_base(q_st1_ctx_q, 1'b0) + {3'd0, q_st1_pos_q};
                        lane_op_wd[1] = {24'd0, q_st1_spike_q[23:0], q_carry_rd_q};
                        lane_op_we[2] = 1'b1;
                        lane_op_wa[2] = q_addr_base(q_st1_ctx_q, 1'b0) + {3'd0, q_st1_pos_q};
                        lane_op_wd[2] = {24'd0, q_st1_spike_q[71:24]};
                    end
                    5'd2: begin
                        lane_op_we[3] = 1'b1;
                        lane_op_wa[3] = q_addr_base(q_st1_ctx_q, 1'b0) + {3'd0, q_st1_pos_q};
                        lane_op_wd[3] = {24'd0, q_st1_spike_q[47:0]};
                    end
                    5'd3: begin
                        lane_op_we[0] = 1'b1;
                        lane_op_wa[0] = q_addr_base(q_st1_ctx_q, 1'b1) + {3'd0, q_st1_pos_q};
                        lane_op_wd[0] = {24'd0, q_st1_spike_q[23:0], q_carry_rd_q};
                        lane_op_we[1] = 1'b1;
                        lane_op_wa[1] = q_addr_base(q_st1_ctx_q, 1'b1) + {3'd0, q_st1_pos_q};
                        lane_op_wd[1] = {24'd0, q_st1_spike_q[71:24]};
                    end
                    5'd4: begin
                        lane_op_we[2] = 1'b1;
                        lane_op_wa[2] = q_addr_base(q_st1_ctx_q, 1'b1) + {3'd0, q_st1_pos_q};
                        lane_op_wd[2] = {24'd0, q_st1_spike_q[47:0]};
                    end
                    5'd5: begin
                        lane_op_we[3] = 1'b1;
                        lane_op_wa[3] = q_addr_base(q_st1_ctx_q, 1'b1) + {3'd0, q_st1_pos_q};
                        lane_op_wd[3] = {24'd0, q_st1_spike_q[23:0], q_carry_rd_q};
                    end
                    default: ;
                endcase
            end
        end else if (k_flush_active_q) begin
            automatic logic [2:0] hd;
            automatic logic [4:0] d_idx;
            if (!k_flush_is_s3_q) begin
                hd    = k_flush_tile_q[2:0];
                d_idx = k_flush_idx_q;
            end else begin
                automatic logic [7:0] gch = ({3'd0, k_flush_tile_q} * 8'd24) + {3'd0, k_flush_idx_q};
                hd    = gch[6:4];
                d_idx = {1'b0, gch[3:0]};
            end
            lane_op_we[hd[1:0]] = 1'b1;
            lane_op_wa[hd[1:0]] = (hd[2] ? 11'd216 : 11'd0) +
                                  (({6'd0, d_idx} << 3) + {6'd0, d_idx}) + {7'd0, k_flush_w_q};
            lane_op_wd[hd[1:0]] = k_flush_q[k_flush_idx_q];
        end
    end

    // Registered V write stage (1-cycle pipeline cuts cross-store routing for 300 MHz)
    logic        v_st1_is_s3_q;
    logic [7:0]  v_st1_pos_q;
    logic [4:0]  v_st1_tile_q;
    logic [2:0]  v_st1_chunk_en_q;
    logic [71:0] v_st1_spike_q;

    always_comb begin
        for (int l = 0; l < 4; l++) begin
            lane_v_we[l] = 12'd0;
            lane_v_wa[l] = 9'd0;
            lane_v_wd[l] = 288'd0;
        end
        if (v_st1_valid_q) begin
            if (!v_st1_is_s3_q) begin
                // Stage 4: dv=96, tile[4:2]=head, tile[1:0]=slice
                automatic logic [1:0] ln = v_st1_tile_q[3:2];
                automatic logic       ps = v_st1_tile_q[4];
                automatic logic [1:0] sl = v_st1_tile_q[1:0];
                lane_v_we[ln][sl*3 +: 3]   = 3'b111;
                lane_v_wa[ln]              = {ps, v_st1_pos_q};
                lane_v_wd[ln][sl*72 +: 72] = v_st1_spike_q;
            end else begin
                // Stage 3: dv=64, 3 chunks of 8 channels (24 bits) per incoming beat
                for (int c = 0; c < 3; c++) begin
                    if (v_st1_chunk_en_q[c]) begin
                        automatic logic [5:0] gchunk = 6'(({2'd0, v_st1_tile_q} << 1) + {2'd0, v_st1_tile_q} + 7'(c));
                        automatic logic [2:0] hd     = gchunk[5:3];
                        automatic logic [2:0] lc     = gchunk[2:0];
                        automatic logic [1:0] sl     = (lc < 3'd3) ? 2'd0 : (lc < 3'd6) ? 2'd1 : 2'd2;
                        automatic logic [1:0] sub_p  = (lc < 3'd3) ? lc[1:0] :
                                                       (lc < 3'd6) ? 2'(lc - 3'd3) : 2'(lc - 3'd6);
                        lane_v_we[hd[1:0]][sl*3 + sub_p] = 1'b1;
                        lane_v_wa[hd[1:0]]               = {hd[2], v_st1_pos_q};
                        lane_v_wd[hd[1:0]][(sl*3 + sub_p)*24 +: 24] = v_st1_spike_q[c*24 +: 24];
                    end
                end
            end
        end
    end

    // Operand load control state machine
    always_ff @(posedge clk) begin
        if (!rst_n || operand_clear) begin
            ld_active_q           <= 1'b0;
            ld_finish_pending_q   <= 1'b0;
            ld_mode_q             <= 2'd0;
            ld_channels_q         <= 10'd0;
            ld_dk_q               <= 5'd0;
            ld_dv_q               <= 7'd0;
            ld_ctx_mask_q         <= 2'd0;
            ld_gen_q              <= 8'd0;
            ld_expected_batches_q <= 16'd0;
            ld_received_batches_q <= 16'd0;
            ld_fault_q            <= 1'b0;
            ld_done_q             <= 1'b0;
            q_sealed_q            <= 2'b00;
            q_ctx_ch_q[0]         <= 10'd0; q_ctx_ch_q[1] <= 10'd0;
            q_ctx_dk_q[0]         <= 5'd0;  q_ctx_dk_q[1] <= 5'd0;
            q_ctx_gen_q[0]        <= 8'd0;  q_ctx_gen_q[1] <= 8'd0;
            k_valid_q             <= 1'b0;
            v_valid_q             <= 1'b0;
            k_sub_q               <= 5'd0;
            k_w_q                 <= 4'd0;
            k_flush_active_q      <= 1'b0;
            k_flush_idx_q         <= 5'd0;
            k_flush_count_q       <= 5'd0;
            k_flush_tile_q        <= 5'd0;
            k_flush_w_q           <= 4'd0;
            k_flush_is_s3_q       <= 1'b0;
            q_st1_valid_q         <= 1'b0;
            v_st1_valid_q         <= 1'b0;
            load_cycles           <= 64'd0;
        end else begin
            ld_done_q     <= 1'b0;
            q_st1_valid_q <= 1'b0;
            v_st1_valid_q <= 1'b0;

            if (ld_active_q || k_flush_active_q || q_st1_valid_q || v_st1_valid_q)
                load_cycles <= load_cycles + 64'd1;

            if (load_begin_fire) begin
                if (!ld_geom_ok || !ld_ctx_ok) begin
                    ld_fault_q <= 1'b1;
                end else begin
                    ld_active_q           <= 1'b1;
                    ld_finish_pending_q   <= 1'b0;
                    ld_mode_q             <= load_mode;
                    ld_channels_q         <= load_channels;
                    ld_dk_q               <= load_dk;
                    ld_dv_q               <= load_dv;
                    ld_ctx_mask_q         <= (load_context_count == 2'd2) ? 2'b11 :
                                             (load_context_slot ? 2'b10 : 2'b01);
                    ld_gen_q              <= load_generation;
                    ld_expected_batches_q <= 16'(ld_tiles) * 16'(POSITIONS) *
                                             ((load_context_count == 2'd2) ? 16'd2 : 16'd1);
                    ld_received_batches_q <= 16'd0;
                    k_sub_q               <= 5'd0;
                    k_w_q                 <= 4'd0;
                    load_cycles           <= 64'd0;
                    // Withdraw validity of targeted operand(s)
                    if (load_mode == MODE_Q) begin
                        q_sealed_q <= q_sealed_q & ~((load_context_count == 2'd2) ? 2'b11 :
                                                     (load_context_slot ? 2'b10 : 2'b01));
                        v_valid_q  <= 1'b0;
                    end else if (load_mode == MODE_K) begin
                        k_valid_q  <= 1'b0;
                    end else begin
                        v_valid_q  <= 1'b0;
                    end
                end
            end

            // K flush drain (24 cycles per 24-token word, 8 cycles for S3 tail tile 5)
            if (k_flush_active_q) begin
                if (k_flush_idx_q == (k_flush_count_q - 5'd1))
                    k_flush_active_q <= 1'b0;
                else
                    k_flush_idx_q <= k_flush_idx_q + 5'd1;
            end

            // Incoming Q / K / V batch processing
            if (load_batch_fire) begin
                ld_received_batches_q <= ld_received_batches_q + 16'd1;
                if (ld_mode_q == MODE_Q) begin
                    q_st1_valid_q <= 1'b1;
                    q_st1_is_s3_q <= (ld_dk_q == 5'd16);
                    q_st1_ctx_q   <= load_batch_context;
                    q_st1_pos_q   <= load_batch_position;
                    q_st1_tile_q  <= cur_load_tile;
                    q_st1_spike_q <= load_batch_spike;
                end else if (ld_mode_q == MODE_V) begin
                    v_st1_valid_q    <= 1'b1;
                    v_st1_is_s3_q    <= (ld_dv_q == 7'd64);
                    v_st1_pos_q      <= load_batch_position;
                    v_st1_tile_q     <= cur_load_tile;
                    v_st1_chunk_en_q <= {load_batch_pe_mask[16], load_batch_pe_mask[8], load_batch_pe_mask[0]};
                    v_st1_spike_q    <= load_batch_spike;
                end else if (ld_mode_q == MODE_K) begin
                    // Store current token across 24 channels in k_work_q; snapshot to k_flush_q at word boundary
                    if (k_group_end) begin
                        for (int ch = 0; ch < 24; ch++) begin
                            automatic logic [71:0] word_c;
                            word_c = k_work_q[ch];
                            word_c[k_sub_q*3 +: 3] = load_batch_pe_mask[ch] ? load_batch_spike[ch*3 +: 3] : 3'd0;
                            // Zero unused upper token slots on final partial word (pos=195 -> sub=3)
                            if (load_batch_position == 8'd195)
                                word_c[71:12] = 60'd0;
                            k_flush_q[ch] <= word_c;
                        end
                        k_flush_active_q <= 1'b1;
                        k_flush_idx_q    <= 5'd0;
                        k_flush_count_q  <= ((ld_dk_q == 5'd16) && (cur_load_tile == 5'd5)) ? 5'd8 : 5'd24;
                        k_flush_tile_q   <= cur_load_tile;
                        k_flush_w_q      <= k_w_q;
                        k_flush_is_s3_q  <= (ld_dk_q == 5'd16);
                        k_sub_q          <= 5'd0;
                        k_w_q            <= (load_batch_position == 8'd195) ? 4'd0 : (k_w_q + 4'd1);
                    end else begin
                        for (int ch = 0; ch < 24; ch++)
                            k_work_q[ch][k_sub_q*3 +: 3] <= load_batch_pe_mask[ch] ? load_batch_spike[ch*3 +: 3] : 3'd0;
                        k_sub_q <= k_sub_q + 5'd1;
                    end
                end

                if ((ld_received_batches_q + 16'd1) == ld_expected_batches_q) begin
                    ld_active_q         <= 1'b0;
                    ld_finish_pending_q <= 1'b1;
                end
            end

            // Complete operand load once pipelines & K flush have drained
            if (ld_finish_pending_q && !k_flush_active_q && !q_st1_valid_q && !v_st1_valid_q) begin
                ld_finish_pending_q <= 1'b0;
                ld_done_q           <= 1'b1;
                if (ld_mode_q == MODE_Q) begin
                    q_sealed_q <= q_sealed_q | ld_ctx_mask_q;
                    if (ld_ctx_mask_q[0]) begin
                        q_ctx_ch_q[0]  <= ld_channels_q;
                        q_ctx_dk_q[0]  <= ld_dk_q;
                        q_ctx_gen_q[0] <= ld_gen_q;
                    end
                    if (ld_ctx_mask_q[1]) begin
                        q_ctx_ch_q[1]  <= ld_channels_q;
                        q_ctx_dk_q[1]  <= ld_dk_q;
                        q_ctx_gen_q[1] <= ld_gen_q;
                    end
                end else if (ld_mode_q == MODE_K) begin
                    k_valid_q <= 1'b1;
                end else begin
                    v_valid_q <= 1'b1;
                end
            end
        end
    end

    // =========================================================================
    // 2. Four Parallel v9_sat_event_lane Instances (96 DSP48E2s in FOUR12)
    // =========================================================================
    logic        lane_start_q;
    logic        lane_phase_q;
    logic        lane_v_pass_q;
    logic [10:0] lane_op_base_q;
    logic [4:0]  att_dk_q;
    logic [6:0]  att_dv_q;
    logic [2:0]  att_slices_q;
    logic [39:0] att_thr_q;
    logic        att_ctx_slot_q;

    wire [3:0]  lane_busy;
    wire [3:0]  lane_out_valid;
    wire [7:0]  lane_out_token [0:3];
    wire [1:0]  lane_out_slice [0:3];
    wire [71:0] lane_out_level [0:3];

    generate
        for (genvar ln = 0; ln < 4; ln++) begin : g_lane
            v9_sat_event_lane #(.DV(96), .DK(24)) u_lane (
                .clk(clk),
                .rst_n(rst_n),
                .clear(attention_clear),
                .start(lane_start_q),
                .phase(lane_phase_q),
                .v_pass(lane_v_pass_q),
                .op_addr_base(lane_op_base_q),
                .dk(att_dk_q),
                .slices(att_slices_q),
                .thr(att_thr_q),
                .busy(lane_busy[ln]),
                .op_we(lane_op_we[ln]),
                .op_wa(lane_op_wa[ln]),
                .op_wd(lane_op_wd[ln]),
                .v_we(lane_v_we[ln]),
                .v_wa(lane_v_wa[ln]),
                .v_wd(lane_v_wd[ln]),
                .out_valid(lane_out_valid[ln]),
                .out_token(lane_out_token[ln]),
                .out_slice(lane_out_slice[ln]),
                .out_level(lane_out_level[ln])
            );
        end
    endgenerate

    // =========================================================================
    // 3. Even/Odd-Slice Output BRAMs (8 RAMB36) + Seam RAMB18 + Streaming Drain
    // =========================================================================
    // Each lane owns 2 x (512 x 72b) RAMB36s:
    //   even bank: slice 0 (addr 0..195) and slice 2 (addr 256..451)
    //   odd  bank: slice 1 (addr 0..195) and slice 3 (addr 256..451)
    // Any two adjacent slices of any lane can be read in 1 single cycle!
    logic [8:0]  dr_even_ra [0:3];
    logic [8:0]  dr_odd_ra  [0:3];
    logic [71:0] dr_even_rd [0:3];
    logic [71:0] dr_odd_rd  [0:3];

    logic        dr_can_step;
    generate
        for (genvar ln = 0; ln < 4; ln++) begin : g_outmem
            (* ram_style = "block" *) logic [71:0] even_mem [0:511];
            (* ram_style = "block" *) logic [71:0] odd_mem  [0:511];
            always_ff @(posedge clk) begin
                if (lane_out_valid[ln] && !lane_out_slice[ln][0])
                    even_mem[{lane_out_slice[ln][1], lane_out_token[ln]}] <= lane_out_level[ln];
                if (lane_out_valid[ln] &&  lane_out_slice[ln][0])
                    odd_mem [{lane_out_slice[ln][1], lane_out_token[ln]}] <= lane_out_level[ln];
                if (dr_can_step) begin
                    dr_even_rd[ln] <= even_mem[dr_even_ra[ln]];
                    dr_odd_rd[ln]  <= odd_mem [dr_odd_ra[ln]];
                end
            end
        end
    endgenerate

    // Stage-3 seam buffer: holds Pass-0 Head-3 slice-2 low 16 channels (48 bits)
    (* ram_style = "block" *) logic [47:0] seam_mem [0:255];
    logic [7:0]  dr_seam_ra;
    logic [47:0] dr_seam_rd;
    wire seam_we_c = !lane_v_pass_q && (att_dv_q == 7'd64) &&
                     lane_out_valid[3] && (lane_out_slice[3] == 2'd2);
    always_ff @(posedge clk) begin
        if (seam_we_c)
            seam_mem[lane_out_token[3]] <= lane_out_level[3][47:0];
        if (dr_can_step)
            dr_seam_rd <= seam_mem[dr_seam_ra];
    end

    // Track per-lane completed token counts during active Phase Q (2-stage registered min for 300 MHz)
    logic [8:0] lane_tok_done_q [0:3];
    logic [8:0] min_01_q, min_23_q, min_tok_done_q;
    wire [8:0] min_01_c = (lane_tok_done_q[0] < lane_tok_done_q[1]) ? lane_tok_done_q[0] : lane_tok_done_q[1];
    wire [8:0] min_23_c = (lane_tok_done_q[2] < lane_tok_done_q[3]) ? lane_tok_done_q[2] : lane_tok_done_q[3];
    wire [8:0] min_all_c = (min_01_q < min_23_q) ? min_01_q : min_23_q;

    // Drain pipeline: Stage A (issue BRAM read) -> Stage B (assemble 72b tile) -> Output reg
    logic        dr_active_q;
    logic        dr_pass_q;
    logic [7:0]  dr_tok_q;
    logic [3:0]  dr_sub_q;     // 0..9 (S3 P0), 0..11 (S3 P1), 0..15 (S4 P0/P1)
    logic        dr_done_q;

    logic        dr_s1_valid_q;
    logic        dr_s1_is_s3_q;
    logic        dr_s1_pass_q;
    logic [7:0]  dr_s1_tok_q;
    logic [4:0]  dr_s1_tile_q;

    logic        out_v_q;
    logic [7:0]  out_pos_q;
    logic [4:0]  out_tile_q;
    logic [9:0]  out_base_q;
    logic [23:0] out_mask_q;
    logic [71:0] out_spk_q;

    // Output skid/ready control: advance drain when output reg can accept next beat
    wire out_can_accept = !out_v_q || out_ready;
    assign dr_can_step  = !dr_s1_valid_q || out_can_accept;
    wire dr_issue       = dr_active_q && ({1'b0, dr_tok_q} < min_tok_done_q) && dr_can_step;

    wire dr_is_s3 = (att_dv_q == 7'd64);
    wire [3:0] dr_last_sub = dr_is_s3 ? (dr_pass_q ? 4'd11 : 4'd9) : 4'd15;
    wire [4:0] dr_global_tile = dr_is_s3 ?
        (dr_pass_q ? (5'd10 + {1'b0, dr_sub_q}) : {1'b0, dr_sub_q}) :
        (dr_pass_q ? (5'd16 + {1'b0, dr_sub_q}) : {1'b0, dr_sub_q});

    // Compute BRAM read addresses for dr_global_tile & dr_tok_q
    always_comb begin
        dr_seam_ra = dr_tok_q;
        for (int l = 0; l < 4; l++) begin
            dr_even_ra[l] = {1'b0, dr_tok_q};
            dr_odd_ra[l]  = {1'b0, dr_tok_q};
        end
        if (!dr_is_s3) begin
            // Stage 4: lane = dr_sub_q[3:2], slice = dr_sub_q[1:0]
            dr_even_ra[dr_sub_q[3:2]] = {dr_sub_q[1], dr_tok_q};
            dr_odd_ra [dr_sub_q[3:2]] = {dr_sub_q[1], dr_tok_q};
        end else begin
            // Stage 3: up to 3 chunks of 8 channels for dr_global_tile
            for (int c = 0; c < 3; c++) begin
                automatic logic [6:0] gch = ({2'd0, dr_global_tile} << 1) + {2'd0, dr_global_tile} + 7'(c);
                if (gch < 7'd64) begin
                    automatic logic [1:0] ln = gch[4:3];
                    automatic logic [2:0] lc = gch[2:0];
                    automatic logic [1:0] sl = (lc < 3'd3) ? 2'd0 : (lc < 3'd6) ? 2'd1 : 2'd2;
                    if (!sl[0])
                        dr_even_ra[ln] = {sl[1], dr_tok_q};
                    else
                        dr_odd_ra[ln]  = {sl[1], dr_tok_q};
                end
            end
        end
    end

    // Assemble 72-bit output tile from registered BRAM outputs (Stage 1)
    logic [71:0] dr_s1_assembled_spike;
    logic [23:0] dr_s1_assembled_mask;
    always_comb begin
        dr_s1_assembled_spike = 72'd0;
        dr_s1_assembled_mask  = 24'hFFFFFF;
        if (!dr_s1_is_s3_q) begin
            automatic logic [1:0] ln = dr_s1_tile_q[3:2];
            automatic logic       od = dr_s1_tile_q[0];
            dr_s1_assembled_spike = od ? dr_odd_rd[ln] : dr_even_rd[ln];
            dr_s1_assembled_mask  = 24'hFFFFFF;
        end else begin
            dr_s1_assembled_mask = (dr_s1_tile_q == 5'd21) ? 24'h0000FF : 24'hFFFFFF;
            for (int c = 0; c < 3; c++) begin
                automatic logic [6:0] gch = ({2'd0, dr_s1_tile_q} << 1) + {2'd0, dr_s1_tile_q} + 7'(c);
                if (gch < 7'd64) begin
                    if (dr_s1_tile_q == 5'd10 && c < 2) begin
                        dr_s1_assembled_spike[c*24 +: 24] = dr_seam_rd[c*24 +: 24];
                    end else begin
                        automatic logic [1:0] ln    = gch[4:3];
                        automatic logic [2:0] lc    = gch[2:0];
                        automatic logic [1:0] sl    = (lc < 3'd3) ? 2'd0 : (lc < 3'd6) ? 2'd1 : 2'd2;
                        automatic logic [1:0] sub_p = (lc < 3'd3) ? lc[1:0] :
                                                      (lc < 3'd6) ? 2'(lc - 3'd3) : 2'(lc - 3'd6);
                        automatic logic [71:0] word_r = sl[0] ? dr_odd_rd[ln] : dr_even_rd[ln];
                        dr_s1_assembled_spike[c*24 +: 24] = word_r[sub_p*24 +: 24];
                    end
                end
            end
        end
    end

    // =========================================================================
    // 4. Master Attention Control FSM (Pass 0 K -> Pass 0 Q -> Pass 1 K -> Pass 1 Q)
    // =========================================================================
    typedef enum logic [3:0] {
        ST_IDLE       = 4'd0,
        ST_P0_K_START = 4'd1,
        ST_P0_K_WAIT  = 4'd2,
        ST_P0_Q_START = 4'd3,
        ST_P0_Q_WAIT  = 4'd4,
        ST_P1_K_START = 4'd5,
        ST_P1_K_WAIT  = 4'd6,
        ST_P1_Q_WAIT_DR = 4'd7,
        ST_P1_Q_START = 4'd8,
        ST_P1_Q_WAIT  = 4'd9,
        ST_DRAIN_WAIT = 4'd10,
        ST_DONE       = 4'd11,
        ST_FAULT      = 4'd15
    } att_fsm_t;

    att_fsm_t fsm_q;
    logic att_done_q;
    logic att_fault_q;

    wire att_cfg_ok =
        ((cfg_dk == 5'd16) && (cfg_dv == 7'd64) && (cfg_scale_num == 6'd32)) ||
        ((cfg_dk == 5'd24) && (cfg_dv == 7'd96) && (cfg_scale_num == 6'd26));
    wire att_q_ready = q_sealed_q[cfg_context_slot] &&
                       (q_ctx_dk_q[cfg_context_slot] == cfg_dk) &&
                       (q_ctx_gen_q[cfg_context_slot] == cfg_generation);

    assign attention_clear_ready = (fsm_q == ST_IDLE) || (fsm_q == ST_DONE) || (fsm_q == ST_FAULT);
    assign start_ready = rst_n && !attention_clear && !att_fault_q && !ld_fault_q &&
                         (fsm_q == ST_IDLE) && att_cfg_ok && att_q_ready && k_valid_q && v_valid_q &&
                         !load_busy;
    assign busy = (fsm_q != ST_IDLE) && (fsm_q != ST_FAULT);
    assign done = att_done_q;
    assign attention_fault = att_fault_q || ld_fault_q;
    assign state = fsm_q;

    assign out_valid       = out_v_q;
    assign out_position    = out_pos_q;
    assign out_tile        = out_tile_q;
    assign out_output_base = out_base_q;
    assign out_pe_mask     = out_mask_q;
    assign out_spike       = out_spk_q;

    always_ff @(posedge clk) begin
        if (!rst_n || attention_clear) begin
            fsm_q           <= ST_IDLE;
            att_done_q      <= 1'b0;
            att_fault_q     <= 1'b0;
            lane_start_q    <= 1'b0;
            lane_phase_q    <= 1'b0;
            lane_v_pass_q   <= 1'b0;
            lane_op_base_q  <= 11'd0;
            att_dk_q        <= 5'd16;
            att_dv_q        <= 7'd64;
            att_slices_q    <= 3'd3;
            att_thr_q       <= THR_STAGE3;
            att_ctx_slot_q  <= 1'b0;
            dr_active_q     <= 1'b0;
            dr_pass_q       <= 1'b0;
            dr_tok_q        <= 8'd0;
            dr_sub_q        <= 4'd0;
            dr_done_q       <= 1'b1;
            dr_s1_valid_q   <= 1'b0;
            out_v_q         <= 1'b0;
            run_cycles      <= 64'd0;
            for (int l = 0; l < 4; l++) lane_tok_done_q[l] <= 9'd0;
            min_01_q       <= 9'd0;
            min_23_q       <= 9'd0;
            min_tok_done_q <= 9'd0;
        end else begin
            lane_start_q <= 1'b0;
            att_done_q   <= 1'b0;

            if (busy)
                run_cycles <= run_cycles + 64'd1;

            // Track completed tokens per lane during Phase Q
            for (int l = 0; l < 4; l++) begin
                if (lane_out_valid[l] && (lane_out_slice[l] == att_slices_q[1:0] - 2'd1))
                    lane_tok_done_q[l] <= lane_tok_done_q[l] + 9'd1;
            end
            min_01_q       <= min_01_c;
            min_23_q       <= min_23_c;
            min_tok_done_q <= min_all_c;

            // Drain Stage 1 -> Output register
            if (out_can_accept) begin
                out_v_q <= dr_s1_valid_q;
                if (dr_s1_valid_q) begin
                    out_pos_q  <= dr_s1_tok_q;
                    out_tile_q <= dr_s1_tile_q;
                    out_base_q <= ({5'd0, dr_s1_tile_q} << 4) + ({5'd0, dr_s1_tile_q} << 3); // tile * 24
                    out_mask_q <= dr_s1_assembled_mask;
                    out_spk_q  <= dr_s1_assembled_spike;
                end
            end

            // Drain Stage 0 -> Stage 1
            if (dr_can_step) begin
                dr_s1_valid_q <= dr_issue;
                if (dr_issue) begin
                    dr_s1_is_s3_q <= dr_is_s3;
                    dr_s1_pass_q  <= dr_pass_q;
                    dr_s1_tok_q   <= dr_tok_q;
                    dr_s1_tile_q  <= dr_global_tile;
                    if (dr_sub_q == dr_last_sub) begin
                        dr_sub_q <= 4'd0;
                        if (dr_tok_q == 8'd195) begin
                            dr_active_q <= 1'b0;
                            dr_done_q   <= 1'b1;
                        end else begin
                            dr_tok_q <= dr_tok_q + 8'd1;
                        end
                    end else begin
                        dr_sub_q <= dr_sub_q + 4'd1;
                    end
                end
            end

            // Master FSM transitions
            case (fsm_q)
                ST_IDLE: begin
                    if (start_valid && start_ready) begin
                        att_dk_q       <= cfg_dk;
                        att_dv_q       <= cfg_dv;
                        att_slices_q   <= (cfg_dv == 7'd64) ? 3'd3 : 3'd4;
                        att_thr_q      <= (cfg_dv == 7'd64) ? THR_STAGE3 : THR_STAGE4;
                        att_ctx_slot_q <= cfg_context_slot;
                        run_cycles     <= 64'd0;
                        // Launch Pass 0 Phase K
                        lane_start_q   <= 1'b1;
                        lane_phase_q   <= 1'b0;
                        lane_v_pass_q  <= 1'b0;
                        lane_op_base_q <= 11'd0;
                        fsm_q          <= ST_P0_K_START;
                    end
                end
                ST_P0_K_START: fsm_q <= ST_P0_K_WAIT;
                ST_P0_K_WAIT: begin
                    if (lane_busy == 4'b0000) begin
                        // Launch Pass 0 Phase Q + streaming drain for Pass 0
                        lane_start_q   <= 1'b1;
                        lane_phase_q   <= 1'b1;
                        lane_v_pass_q  <= 1'b0;
                        lane_op_base_q <= q_addr_base(att_ctx_slot_q, 1'b0);
                        dr_active_q    <= 1'b1;
                        dr_pass_q      <= 1'b0;
                        dr_tok_q       <= 8'd0;
                        dr_sub_q       <= 4'd0;
                        dr_done_q      <= 1'b0;
                        for (int l = 0; l < 4; l++) lane_tok_done_q[l] <= 9'd0;
                        min_01_q       <= 9'd0;
                        min_23_q       <= 9'd0;
                        min_tok_done_q <= 9'd0;
                        fsm_q          <= ST_P0_Q_START;
                    end
                end
                ST_P0_Q_START: fsm_q <= ST_P0_Q_WAIT;
                ST_P0_Q_WAIT: begin
                    if (lane_busy == 4'b0000) begin
                        // Immediately launch Pass 1 Phase K while Pass 0 drain finishes!
                        lane_start_q   <= 1'b1;
                        lane_phase_q   <= 1'b0;
                        lane_v_pass_q  <= 1'b1;
                        lane_op_base_q <= 11'd216;
                        fsm_q          <= ST_P1_K_START;
                    end
                end
                ST_P1_K_START: fsm_q <= ST_P1_K_WAIT;
                ST_P1_K_WAIT: begin
                    if (lane_busy == 4'b0000)
                        fsm_q <= ST_P1_Q_WAIT_DR;
                end
                ST_P1_Q_WAIT_DR: begin
                    // Guarantee Pass 0 drain has completely finished reading out_mem before Pass 1 Q writes it
                    if (dr_done_q && !dr_s1_valid_q) begin
                        lane_start_q   <= 1'b1;
                        lane_phase_q   <= 1'b1;
                        lane_v_pass_q  <= 1'b1;
                        lane_op_base_q <= q_addr_base(att_ctx_slot_q, 1'b1);
                        dr_active_q    <= 1'b1;
                        dr_pass_q      <= 1'b1;
                        dr_tok_q       <= 8'd0;
                        dr_sub_q       <= 4'd0;
                        dr_done_q      <= 1'b0;
                        for (int l = 0; l < 4; l++) lane_tok_done_q[l] <= 9'd0;
                        min_01_q       <= 9'd0;
                        min_23_q       <= 9'd0;
                        min_tok_done_q <= 9'd0;
                        fsm_q          <= ST_P1_Q_START;
                    end
                end
                ST_P1_Q_START: fsm_q <= ST_P1_Q_WAIT;
                ST_P1_Q_WAIT: begin
                    if (lane_busy == 4'b0000)
                        fsm_q <= ST_DRAIN_WAIT;
                end
                ST_DRAIN_WAIT: begin
                    if (dr_done_q && !dr_s1_valid_q && !out_v_q) begin
                        att_done_q <= 1'b1;
                        fsm_q      <= ST_IDLE;
                    end
                end
                ST_DONE: begin
                    fsm_q <= ST_IDLE;
                end
                default: fsm_q <= ST_FAULT;
            endcase
        end
    end
endmodule
