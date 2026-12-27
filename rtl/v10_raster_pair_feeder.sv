`timescale 1ns/1ps
// Raster pair feeder for F(2x2,3x3) with two tiles packed in one DSP48E2.
//
// Input tiles overlap by two columns. Per tile row and vertical component there are W input columns and
// (W/4 pairs) x (4 horizontal components) = W packed issues, so reading every column exactly once supplies
// one complete tile pair per cycle through the unchanged read port (at most four 72-bit records per cycle).
//
// Column names inside a pair: c0..c5 = input columns 4q-1 .. 4q+4. Left tile = c0..c3, right tile = c2..c5.
//   c0,c1 come from the previous pair (overlap store); c2..c5 are read one phase early.
//   The last pair of a row has no c5 (padding). Its read slot loads column 0 of the next tile row.
//
// single_tile = 1 issues the two tiles of a pair one after the other (left first, flagged by rsp_split),
// with the other DSP field at zero. It is the single-tile baseline on the same feeder.
//
// Fully registered: the row address advances by addition, no product is formed in the read path.
// The 8x5-bit column product and all address sums stay in LUT/CARRY8, so the
// DSP count (and the signed DSP site maps) are not disturbed.
(* use_dsp = "no" *)
module v10_raster_pair_feeder #(
    parameter integer BANK_ADDR_W = 12,
    parameter integer BANK_DEPTH  = 2560,
    parameter integer POS_W       = 14,
    parameter integer COUNT_W     = 14,
    parameter integer GROUP_W     = 7,
    parameter integer FIFO_LOG2   = 5
)(
    input  logic clk, rst_n, clear,
    input  logic start,                    // one pulse, configuration below is stable from here on
    input  logic single_tile,
    input  logic [15:0] input_h, input_w, output_h, output_row_base, stored_row_base, stored_row_count,
    input  logic [COUNT_W-1:0] position_count,
    input  logic mode_c16,
    input  logic [1:0] block_shift,        // 32-lane blocks per component = 1 << block_shift
    input  logic [4:0] records_per_pixel,
    input  logic [BANK_ADDR_W-1:0] row_blocks, bank_base,

    input  logic req_valid,
    output logic req_ready,
    input  logic [POS_W-1:0] req_position,
    input  logic [GROUP_W-1:0] req_group,

    output logic rsp_valid,
    input  logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_W-1:0] rsp_group,
    output logic [3:0] rsp_component,
    output logic rsp_split,                // first half of a split pair (single_tile only)
    output logic rsp_last,
    output logic [191:0] rsp_left, rsp_right,

    output logic [15:0] bank_rd_en,
    output logic [16*BANK_ADDR_W-1:0] bank_rd_addr,
    // Record selection is shared with the direct-convolution and stem read paths in the provider.
    output logic [3:0]  sel_valid,         // registered there, then applied to the bank read data
    output logic [15:0] sel_bank,
    input  logic [4*72-1:0] rec_in,        // registered selected records, two cycles after sel_*
    output logic [2:0] bank_read_count,
    output logic busy,
    output logic fault
);
    localparam integer AW = BANK_ADDR_W + 3;               // signed, un-wrapped address
    typedef struct packed {
        logic valid;            // column exists
        logic next_row;         // two input rows further down
        logic [1:0] comp;       // vertical component of this read
        logic [7:0] col;        // input column
    } column_t;
    typedef struct packed {
        logic valid, emit;
        logic [1:0] kind;       // 0 issue, 1 prefill c1, 2 prefill c2 (C16: c2|c3), 3 prefill c4
        logic [1:0] i, j;
        logic [2:0] b;
        logic qfirst, qlast, last;
        logic [POS_W-1:0] position;
        logic [GROUP_W-1:0] group;
    } meta_t;

    // ---------------- start: first row address by shift-and-add ------------------------------------
    logic calc_q, ready_q, running_q, prefill_done_q;
    logic [3:0] calc_n_q;
    logic [7:0] calc_row_q;
    logic signed [AW-1:0] calc_rb_q;
    logic signed [AW-1:0] rb1_q, rb2_q, rb3_q, rb4_q, rb5_q;   // multiples of row_blocks
    logic signed [16:0] stored_first_q, stored_low_q, stored_end_q;
    logic [7:0] last_tile_row_q;
    logic [5:0] last_pair_q;
    logic [2:0] last_block_q;
    logic [POS_W-1:0] last_position_q;
    logic [GROUP_W-1:0] last_group_q;
    logic start_range_fault_q;

    // ---------------- request side: raster counters ------------------------------------------------
    logic [2:0] pf_step_q, pf_block_q;
    logic [5:0] pair_q;
    logic [1:0] comp_i_q, comp_j_q;
    logic [2:0] block_q;
    logic signed [16:0] tile_row_q;                        // first input row of the tile row (may be -1)
    logic signed [AW-1:0] row_addr_q;                      // address of that row
    logic [7:0] tile_index_q;
    logic [FIFO_LOG2:0] credit_q;
    wire last_row_c = (tile_index_q == last_tile_row_q);
    wire last_token = (req_position == last_position_q) && (req_group == last_group_q);
    assign req_ready = prefill_done_q && !credit_q[FIFO_LOG2];
    wire take = req_valid && req_ready;
    wire prefill = ready_q && !prefill_done_q;
    wire pop;

    meta_t   t0_c, t0_q;
    column_t x_c, y_c, x_q, y_q;
    logic signed [16:0] t0_row_q;
    logic signed [AW-1:0] t0_addr_q;

    wire qlast_c = (pair_q == last_pair_q);
    wire [1:0] ni = comp_i_q + 2'd1;
    wire wrap_i = (comp_i_q == 2'd3);
    wire nrow = wrap_i && qlast_c;                         // next component lies in the next tile row
    wire nvalid = !(nrow && last_row_c);
    wire [5:0] npair = nrow ? 6'd0 : pair_q + 6'(wrap_i);
    wire [7:0] nbase = {npair, 2'b00};
    wire [7:0] cbase = {pair_q, 2'b00};

    always_comb begin
        t0_c = '0; x_c = '0; y_c = '0;
        if (prefill) begin
            t0_c.valid = 1'b1; t0_c.b = pf_block_q;
            if (!pf_step_q[2]) begin                       // c1 (column 0) for the four vertical components
                t0_c.kind = 2'd1; t0_c.i = pf_step_q[1:0];
                x_c = '{1'b1, 1'b0, pf_step_q[1:0], 8'd0};
            end else if (!pf_step_q[0]) begin              // c2 (C16: c2 | c3)
                t0_c.kind = 2'd2; x_c = '{1'b1, 1'b0, 2'd0, 8'd1};
                y_c = '{mode_c16, 1'b0, 2'd0, 8'd2};
            end else begin                                 // c4
                t0_c.kind = 2'd3; x_c = '{1'b1, 1'b0, 2'd0, 8'd3};
            end
        end else if (take) begin
            t0_c.valid = 1'b1; t0_c.emit = 1'b1;
            t0_c.i = comp_i_q; t0_c.j = comp_j_q; t0_c.b = block_q;
            t0_c.qfirst = (pair_q == 0); t0_c.qlast = qlast_c; t0_c.last = last_token;
            t0_c.position = req_position; t0_c.group = req_group;
            if (mode_c16) begin
                if (!comp_j_q[0]) begin
                    x_c = qlast_c ? '{!last_row_c, 1'b1, comp_i_q, 8'd0} : '{1'b1, 1'b0, comp_i_q, 8'(cbase + 8'd4)};
                    y_c = '{nvalid, nrow, ni, nbase | 8'd1};
                end else begin
                    x_c = '{nvalid, nrow, ni, nbase | 8'd2};
                    y_c = '{nvalid, nrow, ni, nbase | 8'd3};
                end
            end else case (comp_j_q)
                2'd0: x_c = '{1'b1, 1'b0, comp_i_q, cbase | 8'd2};
                2'd1: x_c = qlast_c ? '{!last_row_c, 1'b1, comp_i_q, 8'd0} : '{1'b1, 1'b0, comp_i_q, 8'(cbase + 8'd4)};
                2'd2: x_c = '{nvalid, nrow, ni, nbase | 8'd1};
                default: x_c = '{nvalid, nrow, ni, nbase | 8'd3};
            endcase
        end
    end

    wire end_block = (block_q == last_block_q);
    wire end_j = mode_c16 ? comp_j_q[0] : (comp_j_q == 2'd3);
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            calc_q <= 1'b0; ready_q <= 1'b0; running_q <= 1'b0; prefill_done_q <= 1'b0; credit_q <= '0;
            t0_q <= '0; start_range_fault_q <= 1'b0;
        end else begin
            t0_q <= t0_c;
            credit_q <= credit_q + (FIFO_LOG2+1)'(take) - (FIFO_LOG2+1)'(pop);
            if (start) begin
                calc_q <= 1'b1; ready_q <= 1'b0; running_q <= 1'b1; prefill_done_q <= 1'b0; calc_n_q <= '0;
                pf_step_q <= '0; pf_block_q <= '0; pair_q <= '0; comp_i_q <= '0; comp_j_q <= '0; block_q <= '0;
                tile_index_q <= '0;
                if ((output_row_base < stored_row_base) || ((output_row_base - stored_row_base) > 16'd255))
                    start_range_fault_q <= 1'b1;
            end else if (calc_q) begin
                calc_n_q <= calc_n_q + 4'd1;
                if (calc_n_q == 4'd9) begin calc_q <= 1'b0; ready_q <= 1'b1; end
            end else if (prefill) begin
                if (pf_block_q == last_block_q) begin
                    pf_block_q <= '0; pf_step_q <= pf_step_q + 3'd1;
                    if (pf_step_q == 3'd5) prefill_done_q <= 1'b1;
                end else pf_block_q <= pf_block_q + 3'd1;
            end else if (take) begin
                if (last_token) begin running_q <= 1'b0; ready_q <= 1'b0; prefill_done_q <= 1'b0; end
                if (!end_block) block_q <= block_q + 3'd1;
                else begin
                    block_q <= '0;
                    if (!end_j) comp_j_q <= comp_j_q + 2'd1;
                    else begin
                        comp_j_q <= '0; comp_i_q <= ni;
                        if (wrap_i) begin
                            pair_q <= qlast_c ? '0 : pair_q + 6'd1;
                            if (qlast_c) tile_index_q <= tile_index_q + 8'd1;
                        end
                    end
                end
            end
        end
        // reset-free configuration and row state
        x_q <= x_c; y_q <= y_c; t0_row_q <= tile_row_q; t0_addr_q <= row_addr_q;
        if (start) begin
            rb1_q <= AW'(row_blocks); calc_rb_q <= AW'(row_blocks);
            calc_row_q <= 8'(output_row_base - stored_row_base);
            row_addr_q <= AW'(bank_base);
            tile_row_q <= $signed({1'b0, output_row_base}) - 17'sd1;
            stored_first_q <= $signed({1'b0, stored_row_base}); stored_low_q <= $signed({1'b0, stored_row_base}) - 17'sd1;
            stored_end_q <= $signed({1'b0, stored_row_base}) + $signed({1'b0, stored_row_count});
            last_tile_row_q <= output_h[8:1] - 8'd1; last_pair_q <= input_w[7:2] - 6'd1;
            last_block_q <= 3'((4'd1 << block_shift) - 4'd1);
            last_position_q <= POS_W'(position_count - COUNT_W'(4));
            last_group_q <= GROUP_W'(mode_c16 ? 7 : ((16 << block_shift) - 1));
        end else if (calc_q) begin
            if (calc_n_q < 4'd8) begin                     // row_addr += (output_row_base - stored_row_base) * row_blocks
                if (calc_row_q[0]) row_addr_q <= row_addr_q + calc_rb_q;
                calc_row_q <= calc_row_q >> 1; calc_rb_q <= calc_rb_q <<< 1;
            end else if (calc_n_q == 4'd8) row_addr_q <= row_addr_q - rb1_q;   // the window starts one row above
            if (calc_n_q == 4'd0) begin rb2_q <= rb1_q <<< 1; rb4_q <= rb1_q <<< 2; end
            if (calc_n_q == 4'd1) begin rb3_q <= rb2_q + rb1_q; rb5_q <= rb4_q + rb1_q; end
        end else if (take && end_block && end_j && wrap_i && qlast_c) begin
            tile_row_q <= tile_row_q + 17'sd2; row_addr_q <= row_addr_q + rb2_q;
        end
    end

    // ---------------- address pipeline -------------------------------------------------------------
    function automatic logic [1:0] row_a(input logic [1:0] c);
        case (c) 2'd0: row_a = 2'd0; 2'd1: row_a = 2'd1; 2'd2: row_a = 2'd2; default: row_a = 2'd1; endcase
    endfunction
    function automatic logic [1:0] row_b(input logic [1:0] c);
        case (c) 2'd0: row_b = 2'd2; 2'd1: row_b = 2'd2; 2'd2: row_b = 2'd1; default: row_b = 2'd3; endcase
    endfunction
    function automatic logic [3:0] first_record(input logic [2:0] b);     // floor(32*b/24)
        case (b) 0: first_record=0; 1: first_record=1; 2: first_record=2; 3: first_record=4;
                 4: first_record=5; 5: first_record=6; 6: first_record=8; default: first_record=9; endcase
    endfunction
    // slot 0: X row A, 1: X row B, 2: second record (C16: Y) row A, 3: second record (C16: Y) row B
    // stage numbers: s1 offsets, s2 row and record, s3 checks and row address, s4 full address, s5 wrap,
    // s6 bank command, s7/s8 BRAM and its output register, s9 record select, s10 vertical transform.
    localparam integer MS = 10;
    meta_t m_q [1:MS];
    logic [1:0] sub_x_q [1:9], sub_y_q [1:9];
    logic signed [16:0] s1_row_q;           logic signed [AW-1:0] s1_addr_q;
    logic s1_v_q [0:3];                     logic [2:0] s1_k_q [0:3];
    logic [10:0] s1_px_q [0:3];             logic [3:0] s1_rec_q [0:3];
    logic s2_v_q [0:3];                     logic signed [16:0] s2_row_q [0:3];
    logic signed [AW-1:0] s2_base_q, s2_mul_q [0:3];
    logic [10:0] s2_within_q [0:3];
    logic s3_v_q [0:3];                     logic [3:0] s3_bank_q [0:3];
    logic signed [AW-1:0] s3_addr_q [0:3];  logic [6:0] s3_blk_q [0:3];
    logic s4_v_q [0:3], s5_v_q [0:3], s6_v_q [0:3], s7_v_q [0:3];
    logic [3:0] s4_bank_q [0:3], s5_bank_q [0:3], s6_bank_q [0:3], s7_bank_q [0:3];
    logic signed [AW-1:0] s4_addr_q [0:3];
    logic [BANK_ADDR_W-1:0] s5_addr_q [0:3];
    logic range_fault_q, conflict_q;

    always_ff @(posedge clk) begin
        for (int s = 0; s < 4; s++) begin
            automatic column_t c;
            automatic logic signed [AW-1:0] wrapped;
            c = (mode_c16 && s >= 2) ? y_q : x_q;
            // s1
            s1_k_q[s]  <= 3'({c.next_row, 1'b0}) + 3'(s[0] ? row_b(c.comp) : row_a(c.comp));
            s1_px_q[s] <= 11'(c.col * records_per_pixel);
            s1_rec_q[s] <= mode_c16 ? 4'd0 : first_record(t0_q.b) + 4'(s >= 2);
            // s2
            s2_row_q[s] <= s1_row_q + $signed({14'd0, s1_k_q[s]});
            case (s1_k_q[s]) 3'd0: s2_mul_q[s] <= '0; 3'd1: s2_mul_q[s] <= rb1_q; 3'd2: s2_mul_q[s] <= rb2_q;
                3'd3: s2_mul_q[s] <= rb3_q; 3'd4: s2_mul_q[s] <= rb4_q; default: s2_mul_q[s] <= rb5_q; endcase
            s2_within_q[s] <= s1_px_q[s] + 11'(s1_rec_q[s]);
            // s3
            s3_bank_q[s] <= 4'(s2_within_q[s][3:0]) + {s2_row_q[s][0], 3'b0} - s2_row_q[s][3:0];
            s3_addr_q[s] <= s2_base_q + s2_mul_q[s];
            s3_blk_q[s]  <= s2_within_q[s][10:4];
            // s4, s5
            s4_bank_q[s] <= s3_bank_q[s]; s4_addr_q[s] <= s3_addr_q[s] + $signed({{(AW-7){1'b0}}, s3_blk_q[s]});
            wrapped = s4_addr_q[s] - AW'(BANK_DEPTH);
            s5_bank_q[s] <= s4_bank_q[s];
            s5_addr_q[s] <= wrapped[AW-1] ? s4_addr_q[s][BANK_ADDR_W-1:0] : wrapped[BANK_ADDR_W-1:0];
            s6_bank_q[s] <= s5_bank_q[s]; s7_bank_q[s] <= s6_bank_q[s];
        end
        s1_row_q <= t0_row_q; s1_addr_q <= t0_addr_q; s2_base_q <= s1_addr_q;
        sub_x_q[1] <= {1'b0, x_q.comp != 2'd1}; sub_y_q[1] <= {1'b0, (mode_c16 ? y_q.comp : x_q.comp) != 2'd1};
        for (int k = 2; k <= 9; k++) begin sub_x_q[k] <= sub_x_q[k-1]; sub_y_q[k] <= sub_y_q[k-1]; end
        m_q[1] <= t0_q;
        for (int k = 2; k <= MS; k++) m_q[k] <= m_q[k-1];
        if (!rst_n || clear) begin
            for (int k = 1; k <= MS; k++) m_q[k].valid <= 1'b0;
            for (int s = 0; s < 4; s++) begin
                s1_v_q[s] <= 1'b0; s2_v_q[s] <= 1'b0; s3_v_q[s] <= 1'b0; s4_v_q[s] <= 1'b0;
                s5_v_q[s] <= 1'b0; s6_v_q[s] <= 1'b0; s7_v_q[s] <= 1'b0;
            end
            range_fault_q <= 1'b0;
        end else for (int s = 0; s < 4; s++) begin
            automatic column_t c;
            automatic logic in_image, stored;
            c = (mode_c16 && s >= 2) ? y_q : x_q;
            s1_v_q[s] <= t0_q.valid && c.valid;
            s2_v_q[s] <= s1_v_q[s];
            in_image = !s2_row_q[s][16] && (s2_row_q[s][15:0] < input_h);
            // One row on either side of the stored window reads as zero. Only the unused output row of a
            // rounded-up tile can depend on it (see tile_r1_round in the stage-1 chain).
            stored = (s2_row_q[s] >= stored_first_q) && (s2_row_q[s] < stored_end_q);
            s3_v_q[s] <= s2_v_q[s] && in_image && stored;
            if (s2_v_q[s] && in_image && ((s2_row_q[s] < stored_low_q) || (s2_row_q[s] > stored_end_q)))
                range_fault_q <= 1'b1;
            s4_v_q[s] <= s3_v_q[s]; s5_v_q[s] <= s4_v_q[s]; s6_v_q[s] <= s5_v_q[s];
            s7_v_q[s] <= s6_v_q[s];
        end
    end

    always_ff @(posedge clk) begin                         // s6: one command register per bank
        if (!rst_n || clear) begin bank_rd_en <= '0; conflict_q <= 1'b0; bank_read_count <= '0; end
        else begin
            for (int k = 0; k < 16; k++) begin
                automatic logic [3:0] hit;
                for (int s = 0; s < 4; s++) hit[s] = s5_v_q[s] && (s5_bank_q[s] == 4'(k));
                bank_rd_en[k] <= |hit;
                if ((hit & (hit - 4'd1)) != 0) conflict_q <= 1'b1;
            end
            bank_read_count <= 3'(s5_v_q[0]) + 3'(s5_v_q[1]) + 3'(s5_v_q[2]) + 3'(s5_v_q[3]);
        end
        for (int k = 0; k < 16; k++) begin
            automatic logic [BANK_ADDR_W-1:0] a;
            a = '0;
            for (int s = 0; s < 4; s++) if (s5_v_q[s] && (s5_bank_q[s] == 4'(k))) a |= s5_addr_q[s];
            bank_rd_addr[k*BANK_ADDR_W +: BANK_ADDR_W] <= a;
        end
    end

    // s8/s9: select register and record register, both in the provider (shared).
    wire [71:0] rec_q [0:3];
    for (genvar s = 0; s < 4; s++) begin : g_sel
        assign sel_valid[s] = s7_v_q[s];
        assign sel_bank[s*4+:4] = s7_bank_q[s];
        assign rec_q[s] = rec_in[s*72+:72];
    end

    // s10: lane alignment and vertical transform
    logic [159:0] v_q;
    logic [95:0] op_a, op_b;
    wire [143:0] wide_a = {rec_q[2], rec_q[0]}, wide_b = {rec_q[3], rec_q[1]};
    always_comb begin
        if (mode_c16) begin op_a = {rec_q[2][47:0], rec_q[0][47:0]}; op_b = {rec_q[3][47:0], rec_q[1][47:0]}; end
        else case (m_q[9].b)                               // 32*b mod 24 = 0,8,16,...
            3'd0, 3'd3, 3'd6: begin op_a = wide_a[95:0];    op_b = wide_b[95:0];    end
            3'd1, 3'd4, 3'd7: begin op_a = wide_a[24 +: 96]; op_b = wide_b[24 +: 96]; end
            default:          begin op_a = wide_a[48 +: 96]; op_b = wide_b[48 +: 96]; end
        endcase
    end
    always_ff @(posedge clk)
        for (int l = 0; l < 32; l++) begin
            automatic logic sub;
            automatic logic [5:0] carry;
            sub = (l < 16) ? sub_x_q[9][0] : sub_y_q[9][0];
            carry = {2'b0, op_a[l*3+:3], 1'b1} + {{2'b0, op_b[l*3+:3]} ^ {5{sub}}, sub};
            v_q[l*5+:5] <= carry[5:1];
        end

    // ---------------- column stores: read into registers, transform one cycle later ----------------
    (* ram_style="distributed" *) logic [159:0] ov0 [0:31];
    (* ram_style="distributed" *) logic [159:0] ov1 [0:31];
    (* ram_style="distributed" *) logic [159:0] c2 [0:7];
    (* ram_style="distributed" *) logic [159:0] c3 [0:7];
    (* ram_style="distributed" *) logic [159:0] c4 [0:7];
    (* ram_style="distributed" *) logic [159:0] c5 [0:7];
    logic [79:0] c2n_q;
    meta_t f0_q, f1_q;                                     // tokens beside the two transform registers
    logic [159:0] a0_q, a1_q, a2_q, a3_q, a4_q, a5_q;
    logic [191:0] f_left_q, f_right_q;
    wire meta_t tk = m_q[MS];
    wire [4:0] ovi = {tk.i, tk.b};
    wire [2:0] bi = tk.b;
    wire [159:0] r_ov0 = ov0[ovi], r_ov1 = ov1[ovi], r_c2 = c2[bi], r_c3 = c3[bi], r_c4 = c4[bi], r_c5 = c5[bi];
    always_ff @(posedge clk) if (tk.valid) begin
        case (tk.kind)
            2'd1: ov1[ovi] <= v_q;
            2'd2: begin c2[bi] <= v_q; if (mode_c16) c3[bi] <= {80'd0, v_q[159:80]}; end
            2'd3: c4[bi] <= v_q;
            default:
                if (mode_c16) begin
                    if (!tk.j[0]) begin c5[bi] <= v_q; c2n_q <= v_q[159:80]; end
                    else begin
                        ov0[ovi] <= r_c4; ov1[ovi] <= r_c5; c2[bi] <= {80'd0, c2n_q};
                        c3[bi] <= {80'd0, v_q[79:0]}; c4[bi] <= {80'd0, v_q[159:80]};
                    end
                end else case (tk.j)
                    2'd0: c3[bi] <= v_q;
                    2'd1: c5[bi] <= v_q;
                    2'd2: c2[bi] <= v_q;
                    default: begin ov0[ovi] <= r_c4; ov1[ovi] <= r_c5; c4[bi] <= v_q; end
                endcase
        endcase
    end
    function automatic logic [5:0] addsub(input logic [4:0] a, input logic [4:0] b, input logic sub);
        logic [7:0] c;
        c = {a[4], a, 1'b1} + {{b[4], b} ^ {6{sub}}, sub};
        addsub = c[6:1];
    endfunction
    // C16 repeats its sixteen channels in both lane halves.
    wire [4:0] p0 [0:31], p1 [0:31], p2 [0:31], p3 [0:31], p4 [0:31], p5 [0:31];
    for (genvar l = 0; l < 32; l++) begin : g_lane
        localparam integer H = (l % 16) * 5;
        assign p0[l] = mode_c16 ? a0_q[H+:5] : a0_q[l*5+:5]; assign p1[l] = mode_c16 ? a1_q[H+:5] : a1_q[l*5+:5];
        assign p2[l] = mode_c16 ? a2_q[H+:5] : a2_q[l*5+:5]; assign p3[l] = mode_c16 ? a3_q[H+:5] : a3_q[l*5+:5];
        assign p4[l] = mode_c16 ? a4_q[H+:5] : a4_q[l*5+:5]; assign p5[l] = mode_c16 ? a5_q[H+:5] : a5_q[l*5+:5];
    end
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin f0_q.valid <= 1'b0; f1_q.valid <= 1'b0; end
        else begin f0_q <= tk; f0_q.valid <= tk.valid && tk.emit; f1_q <= f0_q; end
        a0_q <= tk.qfirst ? '0 : r_ov0; a1_q <= r_ov1; a2_q <= r_c2; a3_q <= r_c3; a4_q <= r_c4;
        a5_q <= tk.qlast ? '0 : r_c5;
        for (int l = 0; l < 32; l++) begin
            case (mode_c16 ? {f0_q.j[0], l >= 16} : f0_q.j)
                2'd0:    begin f_left_q[l*6+:6] <= addsub(p0[l], p2[l], 1'b1); f_right_q[l*6+:6] <= addsub(p2[l], p4[l], 1'b1); end
                2'd1:    begin f_left_q[l*6+:6] <= addsub(p1[l], p2[l], 1'b0); f_right_q[l*6+:6] <= addsub(p3[l], p4[l], 1'b0); end
                2'd2:    begin f_left_q[l*6+:6] <= addsub(p2[l], p1[l], 1'b1); f_right_q[l*6+:6] <= addsub(p4[l], p3[l], 1'b1); end
                default: begin f_left_q[l*6+:6] <= addsub(p1[l], p3[l], 1'b1); f_right_q[l*6+:6] <= addsub(p3[l], p5[l], 1'b1); end
            endcase
        end
    end

    // ---------------- elastic output ---------------------------------------------------------------
    localparam integer PW = 384 + 4 + 1 + POS_W + GROUP_W;
    (* ram_style="distributed" *) logic [PW-1:0] fifo [0:(1<<FIFO_LOG2)-1];
    logic [FIFO_LOG2-1:0] wr_q, rd_q;
    logic [FIFO_LOG2:0] count_q;
    logic second_q, head_last;
    logic [191:0] head_left, head_right;
    wire push = f1_q.valid;
    wire [3:0] comp_in = mode_c16 ? {f1_q.i, f1_q.j[0], 1'b0} : {f1_q.i, f1_q.j};
    assign {head_left, head_right, rsp_component, head_last, rsp_position, rsp_group} = fifo[rd_q];
    assign rsp_valid = (count_q != 0);
    assign rsp_split = single_tile && !second_q;
    assign rsp_last  = head_last && !rsp_split;
    assign rsp_left  = head_left  & {192{!single_tile || !second_q}};
    assign rsp_right = head_right & {192{!single_tile ||  second_q}};
    assign pop = rsp_valid && rsp_ready && !rsp_split;
    always_ff @(posedge clk) begin
        if (!rst_n || clear || start) begin wr_q <= '0; rd_q <= '0; count_q <= '0; second_q <= 1'b0; end
        else begin
            if (push) wr_q <= wr_q + 1'b1;
            if (pop)  rd_q <= rd_q + 1'b1;
            if (rsp_valid && rsp_ready) second_q <= rsp_split;
            count_q <= count_q + (FIFO_LOG2+1)'(push) - (FIFO_LOG2+1)'(pop);
        end
        if (push) fifo[wr_q] <= {f_left_q, f_right_q, comp_in, f1_q.last, f1_q.position, f1_q.group};
    end
    assign busy = running_q || (credit_q != 0);
    assign fault = conflict_q || range_fault_q || start_range_fault_q;
endmodule
