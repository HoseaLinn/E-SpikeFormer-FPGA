`timescale 1ns/1ps

// One synthesizable attention lane of Q(K^T V) for non-negative multi-spikes {0..4}.
// Serves two heads sequentially (Pass 0 and Pass 1) via op_addr_base / v_pass.
//   phase 0 (K): for d = 0..dk-1 : P = sum_n K[d][n] * V[n]   -> ctx_mem[d] (10-bit saturated)
//   phase 1 (Q): for n = 0..195  : P = sum_d Q[n][d] * ctx[d] -> out_level 0..4 via thresholds
// Uses 24 DSP48E2s in USE_SIMD="FOUR12" (96 x 12-bit lanes) with internal input registers (IN_REG=1).
module v9_sat_event_lane #(
    parameter integer DV = 96,
    parameter integer DK = 24
)(
    input  logic              clk,
    input  logic              rst_n,
    input  logic              clear,
    input  logic              start,
    input  logic              phase,        // 0: K phase, 1: Q phase
    input  logic              v_pass,       // 0: heads 0..3, 1: heads 4..7
    input  logic [10:0]       op_addr_base, // K0=0, K1=216, Q0_0=432, Q0_1=628, Q1_0=824, Q1_1=1020
    input  logic [4:0]        dk,           // 16 or 24
    input  logic [2:0]        slices,       // 3 (dv=64) or 4 (dv=96)
    input  logic [39:0]       thr,          // four 10-bit thresholds {t4, t3, t2, t1}
    output logic              busy,

    // Operand memory write ports (shared across 2 passes & 2 Q context slots)
    input  logic              op_we,
    input  logic [10:0]       op_wa,
    input  logic [71:0]       op_wd,

    // V memory write ports: 4 slices x 3 chunks (24-bit byte-enabled per RAMB36)
    input  logic [11:0]       v_we,
    input  logic [8:0]        v_wa,
    input  logic [3*DV-1:0]   v_wd,

    // Phase-Q result output: 24 channels per cycle (slice 0..slices-1 for token 0..195)
    output logic              out_valid,
    output logic [7:0]        out_token,
    output logic [1:0]        out_slice,
    output logic [71:0]       out_level
);
    localparam integer A = DV / 4;  // 24 DSP48E2s
    localparam integer S = DV / 24; // 4 slices of 24 channels

    wire sync_rst = !rst_n || clear;

    // -------------------------------------------------------------------------
    // Operand memory: 1536 x 72b (3 RAMB36 per lane)
    // -------------------------------------------------------------------------
    (* ram_style = "block" *) logic [71:0] op_mem [0:1535];
    logic [10:0] addr_q;
    logic [71:0] rd1_q;

    always_ff @(posedge clk) begin
        if (op_we)
            op_mem[op_wa] <= op_wd;
        rd1_q <= op_mem[addr_q];
    end

    // -------------------------------------------------------------------------
    // V memory: slices 0..2 use 3 x (512 x 24b) RAMB18E2 (independent 24b WE
    // for Stage-3 head-crossing writes); slice 3 uses 1 x (512 x 72b) RAMB36E2
    // (Stage-4 writes all 72b together). Total = 5.5 BRAM36 tiles / lane.
    // -------------------------------------------------------------------------
    logic [8:0] va_q;
    logic [3*DV-1:0] vr_q;
    generate
        for (genvar vs = 0; vs < 3; vs++) begin : g_vmem_s012
            for (genvar vc = 0; vc < 3; vc++) begin : g_chunk
                (* ram_style = "block" *) logic [23:0] mem [0:511];
                logic [23:0] rdata_q;
                wire chunk_we = v_we[vs*3 + vc];
                wire [23:0] chunk_wd = v_wd[vs*72 + vc*24 +: 24];
                always_ff @(posedge clk) begin
                    if (chunk_we)
                        mem[v_wa] <= chunk_wd;
                    rdata_q <= mem[va_q];
                end
                assign vr_q[vs*72 + vc*24 +: 24] = rdata_q;
            end
        end
        begin : g_vmem_s3
            (* ram_style = "block" *) logic [71:0] mem [0:511];
            logic [71:0] rdata_q;
            always_ff @(posedge clk) begin
                if (v_we[9])
                    mem[v_wa] <= v_wd[3*72 +: 72];
                rdata_q <= mem[va_q];
            end
            assign vr_q[3*72 +: 72] = rdata_q;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Operand address sequencer + 4-entry FIFO
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic [7:0] idx;
        logic [3:0] w;
        logic       last;
        logic       fin;
    } tag_t;

    logic seq_on;
    logic phase_q;
    logic v_pass_q;
    logic [4:0] dk_q;
    logic [2:0] slices_q;
    logic [39:0] thr_q;
    logic [7:0] idx_q;
    logic [3:0] w_q;
    logic [2:0] credit_q;
    wire w_last = phase_q || (w_q == 4'd8);
    wire i_last = phase_q ? (idx_q == 8'd195) : (idx_q == 8'(dk_q - 5'd1));
    wire fifo_pop;
    wire rd = seq_on && (credit_q != 3'd4);

    tag_t rt1_q;
    logic rv1_q;
    logic [71:0] fd [0:3];
    tag_t        ft [0:3];
    logic [1:0]  wp_q, rp_q;
    logic [2:0]  cnt_q;

    always_ff @(posedge clk) begin
        if (sync_rst) begin
            seq_on   <= 1'b0;
            phase_q  <= 1'b0;
            v_pass_q <= 1'b0;
            dk_q     <= 5'd16;
            slices_q <= 3'd3;
            thr_q    <= 40'd0;
            idx_q    <= 8'd0;
            w_q      <= 4'd0;
            addr_q   <= 11'd0;
            rv1_q    <= 1'b0;
            wp_q     <= 2'd0;
            rp_q     <= 2'd0;
            cnt_q    <= 3'd0;
            credit_q <= 3'd0;
        end else begin
            if (start) begin
                seq_on   <= 1'b1;
                phase_q  <= phase;
                v_pass_q <= v_pass;
                dk_q     <= dk;
                slices_q <= slices;
                thr_q    <= thr;
                idx_q    <= 8'd0;
                w_q      <= 4'd0;
                addr_q   <= op_addr_base;
            end else if (rd) begin
                addr_q <= addr_q + 11'd1;
                if (w_last) begin
                    w_q <= 4'd0;
                    idx_q <= idx_q + 8'd1;
                    if (i_last)
                        seq_on <= 1'b0;
                end else begin
                    w_q <= w_q + 4'd1;
                end
            end
            credit_q <= credit_q + 3'(rd) - 3'(fifo_pop);
            rv1_q    <= rd;
            rt1_q    <= '{idx: idx_q, w: w_q, last: w_last, fin: w_last && i_last};
            if (rv1_q) begin
                fd[wp_q] <= rd1_q;
                ft[wp_q] <= rt1_q;
                wp_q     <= wp_q + 2'd1;
            end
            if (fifo_pop)
                rp_q <= rp_q + 2'd1;
            cnt_q <= cnt_q + 3'(rv1_q) - 3'(fifo_pop);
        end
    end

    // -------------------------------------------------------------------------
    // Fast hierarchical 24-wide event scanner (low LUT depth for 300 MHz)
    // Splits 24 lanes into 6 groups of 4 to pick lowest non-zero lane & value.
    // -------------------------------------------------------------------------
    logic cv_q;
    logic [71:0] cw_q;
    tag_t ct_q;
    logic fresh_q;

    logic [23:0] pend;
    logic [5:0]  grp_any;
    logic [1:0]  grp_idx [0:5];
    logic [2:0]  grp_val [0:5];
    logic [4:0]  pick;
    logic        any;
    logic [2:0]  pv;

    always_comb begin
        for (int i = 0; i < 24; i++)
            pend[i] = |cw_q[3*i +: 3];
        for (int g = 0; g < 6; g++) begin
            logic [3:0] gp;
            gp = pend[g*4 +: 4];
            grp_any[g] = |gp;
            if (gp[0])      begin grp_idx[g] = 2'd0; grp_val[g] = cw_q[(g*4+0)*3 +: 3]; end
            else if (gp[1]) begin grp_idx[g] = 2'd1; grp_val[g] = cw_q[(g*4+1)*3 +: 3]; end
            else if (gp[2]) begin grp_idx[g] = 2'd2; grp_val[g] = cw_q[(g*4+2)*3 +: 3]; end
            else            begin grp_idx[g] = 2'd3; grp_val[g] = cw_q[(g*4+3)*3 +: 3]; end
        end
        any  = |grp_any;
        pick = 5'd0;
        pv   = 3'd0;
        if      (grp_any[0]) begin pick = {3'd0, grp_idx[0]}; pv = grp_val[0]; end
        else if (grp_any[1]) begin pick = {3'd1, grp_idx[1]}; pv = grp_val[1]; end
        else if (grp_any[2]) begin pick = {3'd2, grp_idx[2]}; pv = grp_val[2]; end
        else if (grp_any[3]) begin pick = {3'd3, grp_idx[3]}; pv = grp_val[3]; end
        else if (grp_any[4]) begin pick = {3'd4, grp_idx[4]}; pv = grp_val[4]; end
        else if (grp_any[5]) begin pick = {3'd5, grp_idx[5]}; pv = grp_val[5]; end
    end

    wire multi     = |(pend & (pend - 24'd1));
    wire heavy     = pv >= 3'd3;
    wire word_done = cv_q && !multi && !heavy;
    logic [2:0] gap_q;
    wire end_c     = word_done && ct_q.last;
    wire go        = cv_q && !(end_c && (gap_q != 3'd0));
    wire take      = go && word_done;
    assign fifo_pop = (cnt_q != 3'd0) && (!cv_q || take);

    always_ff @(posedge clk) begin
        if (sync_rst) begin
            cv_q    <= 1'b0;
            gap_q   <= 3'd0;
            fresh_q <= 1'b1;
        end else begin
            if (fifo_pop) begin
                cv_q <= 1'b1;
                cw_q <= fd[rp_q];
                ct_q <= ft[rp_q];
            end else if (take) begin
                cv_q <= 1'b0;
            end else if (go) begin
                for (int i = 0; i < 24; i++) begin
                    if (pick == 5'(i))
                        cw_q[3*i +: 3] <= heavy ? (cw_q[3*i +: 3] - 3'd2) : 3'd0;
                end
            end
            if (go)
                fresh_q <= end_c;
            gap_q <= (go && end_c) ? (slices_q - 3'd1) :
                     (gap_q != 3'd0) ? (gap_q - 3'd1) : 3'd0;
        end
    end

    // -------------------------------------------------------------------------
    // Operand fetch pipeline: c1 (BRAM/LUTRAM) -> c2 (mux) -> c3 (DSP IN_REG)
    //                         -> c4 (DSP PREG) -> c5 (sticky & hold)
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic       v;
        logic [1:0] op;
        logic       load;
        logic       fin;
        logic       last;
        logic [7:0] idx;
    } ctl_t;

    ctl_t c1_q, c2_q, c3_q, c4_q, c5_q;
    logic [4:0] ra_q;
    logic [10*DV-1:0] cr_q;
    (* shreg_extract = "no" *) logic [10*DV-1:0] x_q;

    // 4 explicit 1D distributed RAMs (32 x 240b each -> RAM32M16 LUTRAM, zero FFs)
    logic [3:0]   ctx_we_s;
    logic [4:0]   ctx_wa_s;
    logic [239:0] ctx_wd_s;
    generate
        for (genvar cs = 0; cs < S; cs++) begin : g_ctx_mem
            (* ram_style = "distributed" *) logic [239:0] mem [0:31];
            logic [239:0] rdata_q;
            always_ff @(posedge clk) begin
                if (ctx_we_s[cs])
                    mem[ctx_wa_s] <= ctx_wd_s;
                rdata_q <= mem[ra_q];
            end
            assign cr_q[240*cs +: 240] = rdata_q;
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (sync_rst) begin
            c1_q <= '0;
            c2_q <= '0;
            c3_q <= '0;
            c4_q <= '0;
            c5_q <= '0;
        end else begin
            c1_q <= '{
                v:    go,
                op:   !any ? 2'd0 : (pv == 3'd1) ? 2'd1 : 2'd2,
                load: fresh_q,
                fin:  end_c,
                last: end_c && ct_q.fin,
                idx:  ct_q.idx
            };
            c2_q <= c1_q;
            c3_q <= c2_q;
            c4_q <= c3_q;
            c5_q <= c4_q;
        end
        va_q <= {v_pass_q, 8'({ct_q.w, 4'd0}) + 8'({ct_q.w, 3'd0}) + 8'(pick)};
        ra_q <= pick;
        for (int i = 0; i < DV; i++)
            x_q[10*i +: 10] <= phase_q ? cr_q[10*i +: 10] : {7'd0, vr_q[3*i +: 3]};
    end

    // -------------------------------------------------------------------------
    // 24 x DSP48E2 (96 x 12-bit SIMD accumulators, IN_REG=1)
    // -------------------------------------------------------------------------
    wire [48*A-1:0] p;
    generate
        for (genvar a = 0; a < A; a++) begin : g_acc
            wire [47:0] ab, c_in;
            for (genvar i = 0; i < 4; i++) begin : g_lane
                assign ab  [12*i +: 12] = {2'b00, x_q[10*(a*4+i) +: 10]};
                assign c_in[12*i +: 12] = {1'b0,  x_q[10*(a*4+i) +: 10], 1'b0};
            end
            v9_acc4x12 #(.IN_REG(1)) u_acc (
                .clk(clk),
                .ce_in(c3_q.v),
                .ce_p(c4_q.v),
                .load(c3_q.load),
                .op(c3_q.op),
                .ab(ab),
                .c(c_in),
                .p(p[48*a +: 48])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Sticky bit-11 saturation flag & hold register (aligned with c5_q)
    // -------------------------------------------------------------------------
    logic [DV-1:0] st_q;
    logic [11*DV-1:0] h_q;
    logic [2:0] hs_q;
    logic hv_q;
    logic [7:0] hi_q;
    logic hl_q;

    always_ff @(posedge clk) begin
        if (sync_rst) begin
            st_q <= '0;
            hv_q <= 1'b0;
            hs_q <= 3'd0;
            hi_q <= 8'd0;
            hl_q <= 1'b0;
        end else begin
            if (c5_q.v) begin
                for (int i = 0; i < DV; i++)
                    st_q[i] <= (c5_q.load ? 1'b0 : st_q[i]) | p[12*i + 11];
            end
            if (c5_q.v && c5_q.fin) begin
                hv_q <= 1'b1;
                hs_q <= 3'd0;
                hi_q <= c5_q.idx;
                hl_q <= c5_q.last;
                for (int i = 0; i < DV; i++)
                    h_q[11*i +: 11] <= {((c5_q.load ? 1'b0 : st_q[i]) | p[12*i + 11] | p[12*i + 10]), p[12*i +: 10]};
            end else if (hv_q) begin
                if (hs_q == (slices_q - 3'd1))
                    hv_q <= 1'b0;
                hs_q <= hs_q + 3'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 24 channels/cycle output: 10-bit context saturation (phase 0) or
    // 5-level multi-spike threshold comparison (phase 1)
    // -------------------------------------------------------------------------
    logic [263:0] hm;
    always_comb begin
        hm = h_q[263:0];
        for (int s = 0; s < S; s++)
            if (hs_q == 3'(s))
                hm = h_q[264*s +: 264];
    end

    logic [239:0] sat;
    logic [71:0]  lev;
    always_comb begin
        for (int i = 0; i < 24; i++) begin
            automatic logic [9:0] v;
            automatic logic o;
            v = hm[11*i +: 10];
            o = hm[11*i + 10];
            sat[10*i +: 10] = v | {10{o}};
            lev[3*i +: 3] = (o || (v >= thr_q[30 +: 10])) ? 3'd4 :
                            (v >= thr_q[20 +: 10])         ? 3'd3 :
                            (v >= thr_q[10 +: 10])         ? 3'd2 :
                            (v >= thr_q[0  +: 10])         ? 3'd1 : 3'd0;
        end
    end

    always_comb begin
        ctx_wa_s = hi_q[4:0];
        ctx_wd_s = sat;
        for (int s = 0; s < S; s++)
            ctx_we_s[s] = hv_q && !phase_q && (hs_q == 3'(s));
    end

    always_ff @(posedge clk) begin
        if (sync_rst) begin
            out_valid <= 1'b0;
            out_token <= 8'd0;
            out_slice <= 2'd0;
            out_level <= 72'd0;
            busy      <= 1'b0;
        end else begin
            out_valid <= hv_q && phase_q;
            out_token <= hi_q;
            out_slice <= hs_q[1:0];
            out_level <= lev;
            if (start)
                busy <= 1'b1;
            else if (hv_q && hl_q && (hs_q == (slices_q - 3'd1)))
                busy <= 1'b0;
        end
    end
endmodule
