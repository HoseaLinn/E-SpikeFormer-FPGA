`timescale 1ns/1ps

// One native-width stripe of a 24-lane signed-Q6 record. The
// complete 384-bit vector is padded with zeros only at its physical boundary.  A same-address read/write is explicitly write-first so the
// operation scheduler has deterministic behavior at an op boundary.
module v5_p24_q6_identity_stripe #(
    parameter integer DEPTH = 1568,
    parameter integer DATA_W = 64,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [DATA_W-1:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [DATA_W-1:0] rd_data
);
    (* ram_style = "block", rw_addr_collision = "yes" *)
    logic [DATA_W-1:0] mem [0:DEPTH-1];
    logic [DATA_W-1:0] ram_rd_data_q;
    logic collision_forward_q;
    logic [DATA_W-1:0] collision_data_q;

    // Keep the memory access itself on the canonical simple-dual-port BRAM
    // inference template.  Collision forwarding is deliberately outside the
    // RAM read process: putting the compare/mux in this process makes Vivado
    // 2025.1 dissolve every 1568x64 stripe into LUTRAM (Synth 8-6849).
    always_ff @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        if (rd_en) begin
            ram_rd_data_q <= mem[rd_addr];
            collision_forward_q <= wr_en && (wr_addr == rd_addr);
            collision_data_q <= wr_data;
        end
    end

    // Preserve the architectural write-first rule without changing the
    // one-cycle read response latency.
    assign rd_data = collision_forward_q ?
                     collision_data_q : ram_rd_data_q;
endmodule

// Production P24 identity-Q6 activation store.
//
// Logical record address:
//   record_addr = position * ceil(MAX_CHANNELS/24) + output_tile.
// Each accepted batch becomes exactly one 384-bit record write.  valid_lanes
// may be 8, 16, or 24; unused high lanes are forced to zero in hardware.  The
// store is intentionally single epoch: the controller must drain writes
// (wr_idle=1) before the dependent operation consumes vector reads.
//
// Native36 packing uses eleven stripes for the complete384-bit record.
// The top12 physical bits are zero padding, never numerical truncation.
// At depth1568, each36-bit stripe maps to two RAMB36:22 per context.
// Logical addresses, two-cycle elastic read and write-first collision semantics
// are identical to the historical six64-bit stripes (24 RAMB36).
module v5_p24_q6_identity_store #(
    parameter integer Q6_W = 16,
    parameter integer PHYSICAL_STRIPE_W = 36,
    parameter integer LANES = 24,
    parameter integer POSITIONS = 196,
    parameter integer MAX_CHANNELS = 192,
    parameter integer TILES = (MAX_CHANNELS + LANES - 1) / LANES,
    parameter integer POS_W =
        (POSITIONS <= 1) ? 1 : $clog2(POSITIONS),
    parameter integer TILE_W = (TILES <= 1) ? 1 : $clog2(TILES),
    parameter integer RECORDS = POSITIONS * TILES,
    parameter integer ADDR_W =
        (RECORDS <= 1) ? 1 : $clog2(RECORDS)
)(
    input  logic clk,
    input  logic rst_n,

    input  logic wr_valid,
    output logic wr_ready,
    input  logic [POS_W-1:0] wr_position,
    input  logic [TILE_W-1:0] wr_tile,
    input  logic [4:0] wr_valid_lanes,
    input  logic [LANES*Q6_W-1:0] wr_q6,
    output logic wr_idle,
    output logic wr_commit,

    input  logic rd_req_valid,
    output logic rd_req_ready,
    input  logic [POS_W-1:0] rd_req_position,
    input  logic [TILE_W-1:0] rd_req_tile,
    output logic rd_rsp_valid,
    input  logic rd_rsp_ready,
    output logic [POS_W-1:0] rd_rsp_position,
    output logic [TILE_W-1:0] rd_rsp_tile,
    output logic [LANES*Q6_W-1:0] rd_rsp_q6
);
    localparam integer RECORD_W = LANES * Q6_W;
    localparam integer STRIPES = (RECORD_W + PHYSICAL_STRIPE_W-1) / PHYSICAL_STRIPE_W;
    localparam integer PHYSICAL_W = STRIPES * PHYSICAL_STRIPE_W;
    localparam integer RD_FIFO_DEPTH = 4;
    localparam integer RD_FIFO_W = 2;

    logic cmd_valid_q;
    logic [ADDR_W-1:0] cmd_addr_q;
    logic [LANES*Q6_W-1:0] cmd_q6_q;
    logic wr_fire;
    logic rd_req_fire;
    logic rd_rsp_fire;
    logic rd_int_valid_q;
    logic rd_int_ready;
    logic rd_int_fire;
    logic [POS_W-1:0] rd_int_position_q;
    logic [TILE_W-1:0] rd_int_tile_q;
    (* ram_style = "registers" *) logic [LANES*Q6_W-1:0]
        rd_fifo_q6 [0:RD_FIFO_DEPTH-1];
    (* ram_style = "registers" *) logic [POS_W-1:0]
        rd_fifo_pos [0:RD_FIFO_DEPTH-1];
    (* ram_style = "registers" *) logic [TILE_W-1:0]
        rd_fifo_tile [0:RD_FIFO_DEPTH-1];
    logic [RD_FIFO_W-1:0] rd_fifo_wr_ptr_q;
    logic [RD_FIFO_W-1:0] rd_fifo_rd_ptr_q;
    (* shreg_extract = "no", max_fanout = 32 *)
    logic [RD_FIFO_W-1:0] rd_fifo_out_ptr_q;
    logic [RD_FIFO_W:0] rd_fifo_count_q;
    logic rd_fifo_nonempty_q;
    logic [RD_FIFO_W:0] rd_reserved_q;
    logic [ADDR_W-1:0] input_wr_addr;
    logic [ADDR_W-1:0] input_rd_addr;
    logic [LANES*Q6_W-1:0] padded_wr_q6;
    logic [PHYSICAL_STRIPE_W-1:0] stripe_rd_data [0:STRIPES-1];
    wire [PHYSICAL_W-1:0] physical_wr_data = {{(PHYSICAL_W-RECORD_W){1'b0}},cmd_q6_q};
    wire [PHYSICAL_W-1:0] physical_rd_data;
    logic [LANES*Q6_W-1:0] stripe_rd_vector;

    assign wr_ready = rst_n;
    assign wr_fire = wr_valid && wr_ready;
    assign wr_idle = !cmd_valid_q && !wr_valid;
    assign wr_commit = rst_n && cmd_valid_q;

    // TILES is frozen to eight: position*8 is wiring, not a multiplier.
    assign input_wr_addr =
        (ADDR_W'(wr_position) << 3) + ADDR_W'(wr_tile);
    assign input_rd_addr =
        (ADDR_W'(rd_req_position) << 3) + ADDR_W'(rd_req_tile);

    always_comb begin : pad_tail_lanes
        padded_wr_q6 = '0;
        unique case (wr_valid_lanes)
            5'd8:  padded_wr_q6[8*Q6_W-1:0] = wr_q6[8*Q6_W-1:0];
            5'd16: padded_wr_q6[16*Q6_W-1:0] = wr_q6[16*Q6_W-1:0];
            default: padded_wr_q6 = wr_q6;
        endcase
    end

    // Circular output FIFO + registered credit counter decouples downstream
    // rd_rsp_ready from BRAM rd_en and upstream rd_req_ready while keeping II=1.
    assign rd_int_ready = !rd_fifo_count_q[RD_FIFO_W];
    assign rd_int_fire = rd_int_valid_q && rd_int_ready;
    assign rd_req_ready = rst_n &&
        (rd_req_position < POS_W'(POSITIONS)) &&
        ($unsigned(rd_req_tile) < TILES) &&
        !rd_reserved_q[RD_FIFO_W] &&
        (!rd_int_valid_q || rd_int_ready);
    assign rd_req_fire = rd_req_valid && rd_req_ready;
    assign rd_rsp_valid = rd_fifo_nonempty_q;
    assign rd_rsp_position = rd_fifo_pos[rd_fifo_out_ptr_q];
    assign rd_rsp_tile = rd_fifo_tile[rd_fifo_out_ptr_q];
    assign rd_rsp_q6 = rd_fifo_q6[rd_fifo_out_ptr_q];
    assign rd_rsp_fire = rd_fifo_nonempty_q && rd_rsp_ready;

    assign stripe_rd_vector = physical_rd_data[RECORD_W-1:0];

    generate
        genvar stripe;
        for (stripe = 0; stripe < STRIPES;
             stripe = stripe + 1) begin : g_q6_stripe
            v5_p24_q6_identity_stripe #(
                .DEPTH(RECORDS), .DATA_W(PHYSICAL_STRIPE_W), .ADDR_W(ADDR_W)
            ) u_stripe (
                .clk(clk),
                .wr_en(wr_commit),
                .wr_addr(cmd_addr_q),
                .wr_data(physical_wr_data[stripe*PHYSICAL_STRIPE_W +: PHYSICAL_STRIPE_W]),
                .rd_en(rd_req_fire),
                .rd_addr(input_rd_addr),
                .rd_data(stripe_rd_data[stripe])
            );
            assign physical_rd_data[stripe*PHYSICAL_STRIPE_W +: PHYSICAL_STRIPE_W] =
                stripe_rd_data[stripe];
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            cmd_valid_q <= 1'b0;
            rd_int_valid_q <= 1'b0;
            rd_fifo_wr_ptr_q <= '0;
            rd_fifo_rd_ptr_q <= '0;
            rd_fifo_out_ptr_q <= '0;
            rd_fifo_count_q <= '0;
            rd_fifo_nonempty_q <= 1'b0;
            rd_reserved_q <= '0;
            rd_fifo_q6[0] <= '0;
            rd_fifo_pos[0] <= '0;
            rd_fifo_tile[0] <= '0;
        end else begin
            // Payload registers intentionally have no reset; cmd_valid_q is
            // their sole architectural validity bit and avoids reset fanout.
            cmd_valid_q <= wr_fire;
            if (wr_fire) begin
                cmd_addr_q <= input_wr_addr;
                cmd_q6_q <= padded_wr_q6;
            end

            if (rd_req_fire) begin
                rd_int_valid_q <= 1'b1;
                rd_int_position_q <= rd_req_position;
                rd_int_tile_q <= rd_req_tile;
            end else if (rd_int_fire) begin
                rd_int_valid_q <= 1'b0;
            end

            // Capture the wide stripe BRAM response into the circular output
            // FIFO so II=1 is kept while cutting rd_rsp_ready backpressure.
            if (rd_int_fire) begin
                rd_fifo_q6[rd_fifo_wr_ptr_q] <= stripe_rd_vector;
                rd_fifo_pos[rd_fifo_wr_ptr_q] <= rd_int_position_q;
                rd_fifo_tile[rd_fifo_wr_ptr_q] <= rd_int_tile_q;
                rd_fifo_wr_ptr_q <= rd_fifo_wr_ptr_q + 1'b1;
            end
            if (rd_rsp_fire)
                rd_fifo_rd_ptr_q <= rd_fifo_rd_ptr_q + 1'b1;
            if (rd_int_fire && !rd_fifo_nonempty_q)
                rd_fifo_out_ptr_q <= rd_fifo_wr_ptr_q;
            else if (rd_rsp_fire &&
                     ((rd_fifo_count_q != 3'd1) || rd_int_fire))
                rd_fifo_out_ptr_q <= rd_fifo_rd_ptr_q + 1'b1;
            unique case ({rd_int_fire, rd_rsp_fire})
                2'b10: begin
                    rd_fifo_count_q <= rd_fifo_count_q + 1'b1;
                    rd_fifo_nonempty_q <= 1'b1;
                end
                2'b01: begin
                    rd_fifo_count_q <= rd_fifo_count_q - 1'b1;
                    rd_fifo_nonempty_q <= (rd_fifo_count_q != 3'd1);
                end
                default: begin end
            endcase
            unique case ({rd_req_fire, rd_rsp_fire})
                2'b10: rd_reserved_q <= rd_reserved_q + 1'b1;
                2'b01: rd_reserved_q <= rd_reserved_q - 1'b1;
                default: begin end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic stalled_q;
    logic [POS_W-1:0] stalled_position_q;
    logic [TILE_W-1:0] stalled_tile_q;
    logic [LANES*Q6_W-1:0] stalled_data_q;

    initial begin
        if ((Q6_W != 16) || (LANES != 24))
            $fatal(1,
                "v5_p24_q6_identity_store: frozen vector must be 24x16");
        if ((MAX_CHANNELS != 192) || (POSITIONS != 196) ||
            (TILES != 8) || ((PHYSICAL_STRIPE_W != 36) && (PHYSICAL_STRIPE_W != 64)))
            $fatal(1,
                "v5_p24_q6_identity_store: frozen geometry mismatch");
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            stalled_q <= 1'b0;
            stalled_position_q <= '0;
            stalled_tile_q <= '0;
            stalled_data_q <= '0;
        end else begin
            if (wr_valid &&
                ((wr_position >= POS_W'(POSITIONS)) ||
                 ($unsigned(wr_tile) >= TILES) ||
                 ((wr_valid_lanes != 5'd8) &&
                  (wr_valid_lanes != 5'd16) &&
                  (wr_valid_lanes != 5'd24))))
                $fatal(1,
                    "Q6 record write contract invalid pos=%0d tile=%0d lanes=%0d",
                    wr_position, wr_tile, wr_valid_lanes);
            if (wr_valid && $isunknown({wr_position, wr_tile,
                                        wr_valid_lanes, wr_q6}))
                $fatal(1, "Q6 record write contains X/Z");
            if (rd_req_valid &&
                ((rd_req_position >= POS_W'(POSITIONS)) ||
                 ($unsigned(rd_req_tile) >= TILES)))
                $fatal(1, "Q6 vector read coordinate out of range");
            if (rd_req_valid &&
                $isunknown({rd_req_position, rd_req_tile}))
                $fatal(1, "Q6 vector read coordinate contains X/Z");

            if (rd_fifo_nonempty_q !== (rd_fifo_count_q != 0))
                $fatal(1, "Q6_IDENTITY_FIFO_NONEMPTY_DRIFT");
            if (rd_fifo_nonempty_q &&
                (rd_fifo_out_ptr_q !== rd_fifo_rd_ptr_q))
                $fatal(1, "Q6_IDENTITY_FIFO_OUT_PTR_DRIFT");
            if (rd_reserved_q !== (rd_fifo_count_q + rd_int_valid_q))
                $fatal(1, "Q6_IDENTITY_CREDIT_CONSERVATION_MISMATCH");
            if (rd_reserved_q > RD_FIFO_DEPTH)
                $fatal(1, "Q6_IDENTITY_CREDIT_OVERFLOW");
            if (stalled_q &&
                ((!rd_rsp_valid) ||
                 (rd_rsp_position !== stalled_position_q) ||
                 (rd_rsp_tile !== stalled_tile_q) ||
                 (rd_rsp_q6 !== stalled_data_q)))
                $fatal(1, "Q6 vector response changed under backpressure");
            stalled_q <= rd_rsp_valid && !rd_rsp_ready;
            if (rd_rsp_valid && !rd_rsp_ready) begin
                stalled_position_q <= rd_rsp_position;
                stalled_tile_q <= rd_rsp_tile;
                stalled_data_q <= rd_rsp_q6;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
