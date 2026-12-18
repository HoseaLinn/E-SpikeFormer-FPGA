`timescale 1ns/1ps

// Dynamic-geometry P24 signed-Q6 identity store for Stage1/Stage2 residuals.
//
// The largest residual frame is 56x56x32:
//   3136 positions x 2 P24 tiles x 24 lanes x signed16 = 2,408,448 bits.
// A frame_begin updates geometry and write accounting but deliberately does
// not clear payload memory.  Therefore a residual+save operator can read the
// old identity and replace it batch by batch after the ordered read retires.
module v5_p24_conv_q6_identity_store #(
    parameter integer PE_COUNT = 24,
    parameter integer Q6_W = 16,
    parameter integer MAX_POSITIONS = 3136,
    parameter integer MAX_CHANNELS = 64,
    parameter integer MAX_RECORDS = 6272,
    parameter integer POS_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer TILE_W = 2,
    parameter integer RECORD_ADDR_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS),
    parameter integer RECORD_COUNT_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS + 1),
    parameter bit FRAME_BEGIN_NO_CONCURRENT_WR = 1'b0
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic frame_begin_valid,
    output logic frame_begin_ready,
    input  logic [POSITION_COUNT_W-1:0] frame_position_count,
    input  logic [CHANNEL_W-1:0] frame_channel_count,
    input  logic [RECORD_COUNT_W-1:0] frame_record_count,

    input  logic wr_valid,
    output logic wr_ready,
    input  logic [POS_W-1:0] wr_position,
    input  logic [TILE_W-1:0] wr_tile,
    input  logic [4:0] wr_valid_lanes,
    input  logic [PE_COUNT*Q6_W-1:0] wr_q6,
    output logic wr_idle,
    output logic wr_cmd_idle,
    output logic wr_commit,

    input  logic rd_req_valid,
    output logic rd_req_ready,
    input  logic [POS_W-1:0] rd_req_position,
    input  logic [TILE_W-1:0] rd_req_tile,
    output logic rd_rsp_valid,
    input  logic rd_rsp_ready,
    output logic [POS_W-1:0] rd_rsp_position,
    output logic [TILE_W-1:0] rd_rsp_tile,
    output logic [PE_COUNT*Q6_W-1:0] rd_rsp_q6,

    output logic configured,
    output logic frame_complete,
    output logic fault,
    output logic [POSITION_COUNT_W-1:0] active_position_count,
    output logic [CHANNEL_W-1:0] active_channel_count,
    output logic [RECORD_COUNT_W-1:0] active_record_count,
    output logic [63:0] accepted_writes,
    output logic [63:0] accepted_reads
);
    localparam integer VECTOR_W = PE_COUNT * Q6_W;
    localparam integer STRIPES = VECTOR_W / 64;
    localparam integer RD_FIFO_DEPTH = 4;
    localparam integer RD_FIFO_W = 2;

    logic configured_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic complete_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic next_write_completes_q;
    (* keep = "true", extract_reset = "no", extract_enable = "no" *)
    logic fault_q;
    (* extract_enable = "no" *) logic [POSITION_COUNT_W-1:0] position_count_q;
    (* extract_enable = "no" *) logic [CHANNEL_W-1:0] channel_count_q;
    (* extract_enable = "no" *) logic [RECORD_COUNT_W-1:0] record_count_q;
    (* extract_enable = "no" *) logic [TILE_W-1:0] tile_count_q;
    logic [RECORD_COUNT_W-1:0] writes_q;

    logic wr_cmd_valid_q;
    logic [RECORD_ADDR_W-1:0] wr_cmd_addr_q;
    logic [VECTOR_W-1:0] wr_cmd_q6_q;

    logic rd_pending_q;
    logic [POS_W-1:0] rd_pending_position_q;
    logic [TILE_W-1:0] rd_pending_tile_q;
    (* ram_style = "registers" *) logic [VECTOR_W-1:0]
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
    logic rd_fifo_push;
    logic rd_fifo_pop;
    logic rd_fifo_accept;

    logic [TILE_W-1:0] begin_tile_count;
    logic [RECORD_COUNT_W:0] begin_expected_records;
    logic [RECORD_ADDR_W-1:0] wr_addr;
    logic [RECORD_ADDR_W-1:0] rd_addr;
    logic [VECTOR_W-1:0] padded_wr_q6;
    logic wr_payload_ok;
    logic [63:0] stripe_rd_data [0:STRIPES-1];
    logic [VECTOR_W-1:0] stripe_vector;
    logic frame_begin_fire;
    logic wr_fire;
    logic rd_req_fire;
    logic rd_pending_fire;
    logic rd_pipeline_ready;

    function automatic [TILE_W-1:0] tiles_for_channels(
        input integer channels
    );
        begin
            unique case (channels)
                16, 24: tiles_for_channels = TILE_W'(1);
                32, 48: tiles_for_channels = TILE_W'(2);
                64:     tiles_for_channels = TILE_W'(3);
                default: tiles_for_channels = '0;
            endcase
        end
    endfunction

    function automatic integer record_base(
        input integer position,
        input integer tile_count
    );
        begin
            unique case (tile_count)
                1: record_base = position;
                2: record_base = position << 1;
                3: record_base = (position << 1) + position;
                default: record_base = 0;
            endcase
        end
    endfunction

    assign begin_tile_count = tiles_for_channels(frame_channel_count);
    assign begin_expected_records =
        (RECORD_COUNT_W+1)'(record_base(frame_position_count, begin_tile_count));
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && frame_begin_valid) begin
        if (begin_expected_records !== (frame_position_count * begin_tile_count))
            $fatal(1, "ID16_BEGIN_EXPECTED_RECORDS_DRIFT");
        if (!clear && FRAME_BEGIN_NO_CONCURRENT_WR && wr_valid)
            $fatal(1, "ID16_FRAME_BEGIN_CONCURRENT_WR_DRIFT");
    end
    always_ff @(posedge clk) if (rst_n && !clear && configured_q && !fault_q) begin
        if (next_write_completes_q !== ((writes_q + 1'b1) == record_count_q))
            $fatal(1, "ID16_NEXT_WRITE_COMPLETES_DRIFT");
    end
    // synthesis translate_on
`endif
    wire frame_begin_wr_idle_c = FRAME_BEGIN_NO_CONCURRENT_WR ? !wr_cmd_valid_q : wr_idle;
    assign frame_begin_ready = rst_n && !clear && frame_begin_wr_idle_c &&
                               !rd_pending_q && !rd_fifo_nonempty_q &&
                               (rd_reserved_q == 0);
    assign frame_begin_fire = frame_begin_valid && frame_begin_ready;

    assign wr_addr = RECORD_ADDR_W'(
        record_base(wr_position, tile_count_q) + wr_tile);
    assign rd_addr = RECORD_ADDR_W'(
        record_base(rd_req_position, tile_count_q) + rd_req_tile);
    always_comb begin
        padded_wr_q6 = '0;
        unique case (wr_valid_lanes)
            5'd8: padded_wr_q6[8*Q6_W-1:0] = wr_q6[8*Q6_W-1:0];
            5'd16: padded_wr_q6[16*Q6_W-1:0] = wr_q6[16*Q6_W-1:0];
            default: padded_wr_q6 = wr_q6;
        endcase
    end

    // READY is a pure local-credit indication.  Command fields are validated
    // after the handshake and may only drive this store's command register and
    // sticky fault bit.  Keeping address/lane comparisons out of READY cuts the
    // wide Stage1/2 identity payload -> Core result/postprocess CE control cone
    // while preserving one accepted valid record per cycle.
    assign wr_ready = rst_n && !clear && configured_q && !fault_q;
    assign wr_payload_ok = (wr_position < position_count_q) &&
                           (wr_tile < tile_count_q) &&
                           ((wr_valid_lanes == 8) ||
                            (wr_valid_lanes == 16) ||
                            (wr_valid_lanes == 24)) &&
                           (wr_addr < record_count_q);
    assign wr_fire = wr_valid && wr_ready;
    assign wr_cmd_idle = !wr_cmd_valid_q;
    assign wr_idle = !wr_cmd_valid_q && !wr_valid;
    assign wr_commit = rst_n && !clear && wr_cmd_valid_q;

    // Circular output FIFO + registered credit counter decouples downstream
    // rd_rsp_ready from BRAM rd_en and upstream rd_req_ready while keeping II=1.
    assign rd_fifo_accept = !rd_fifo_count_q[RD_FIFO_W];
    assign rd_pipeline_ready = !rd_pending_q || rd_fifo_accept;
    assign rd_req_ready = rst_n && !clear && configured_q && !fault_q &&
                          (rd_req_position < position_count_q) &&
                          (rd_req_tile < tile_count_q) &&
                          (rd_addr < record_count_q) &&
                          !rd_reserved_q[RD_FIFO_W] && rd_pipeline_ready;
    assign rd_req_fire = rd_req_valid && rd_req_ready;
    assign rd_pending_fire = rd_pending_q && rd_fifo_accept;
    assign rd_fifo_push = rd_pending_fire;
    assign rd_fifo_pop = rd_fifo_nonempty_q && rd_rsp_ready;
    assign rd_rsp_valid = rd_fifo_nonempty_q;
    assign rd_rsp_position = rd_fifo_pos[rd_fifo_out_ptr_q];
    assign rd_rsp_tile = rd_fifo_tile[rd_fifo_out_ptr_q];
    assign rd_rsp_q6 = rd_fifo_q6[rd_fifo_out_ptr_q];

    assign configured = configured_q;
    assign frame_complete = complete_q;
    assign fault = fault_q;
    assign active_position_count = position_count_q;
    assign active_channel_count = channel_count_q;
    assign active_record_count = record_count_q;

    generate
        genvar stripe;
        for (stripe = 0; stripe < STRIPES; stripe = stripe + 1) begin : g_stripe
            v5_p24_q6_identity_stripe #(
                .DEPTH(MAX_RECORDS), .ADDR_W(RECORD_ADDR_W)
            ) u_stripe (
                .clk(clk),
                .wr_en(wr_commit),
                .wr_addr(wr_cmd_addr_q),
                .wr_data(wr_cmd_q6_q[stripe*64 +: 64]),
                .rd_en(rd_req_fire),
                .rd_addr(rd_addr),
                .rd_data(stripe_rd_data[stripe])
            );
            assign stripe_vector[stripe*64 +: 64] = stripe_rd_data[stripe];
        end
    endgenerate

    always_ff @(posedge clk) begin
        next_write_completes_q <= (!rst_n || clear) ? 1'b0 :
            ((wr_fire && wr_payload_ok) ?
             ((writes_q + RECORD_COUNT_W'(2)) == record_count_q) :
             (frame_begin_fire ? (frame_record_count == RECORD_COUNT_W'(1)) :
              next_write_completes_q));
        complete_q <= (!rst_n || clear) ? 1'b0 :
            ((wr_fire && wr_payload_ok && next_write_completes_q) ? 1'b1 :
             ((!frame_begin_fire) && complete_q));
        fault_q <= (!rst_n || clear) ? 1'b0 :
            ((wr_fire && !wr_payload_ok) ? 1'b1 :
             (frame_begin_fire ? ((frame_position_count == 0) ||
                                  (begin_tile_count == 0) ||
                                  (frame_record_count == 0) ||
                                  (frame_record_count > MAX_RECORDS) ||
                                  (begin_expected_records != frame_record_count)) :
              fault_q));
        if (!rst_n || clear) begin
            configured_q <= 1'b0;
            position_count_q <= '0;
            channel_count_q <= '0;
            record_count_q <= '0;
            tile_count_q <= '0;
            writes_q <= '0;
            wr_cmd_valid_q <= 1'b0;
            rd_pending_q <= 1'b0;
            rd_fifo_wr_ptr_q <= '0;
            rd_fifo_rd_ptr_q <= '0;
            rd_fifo_out_ptr_q <= '0;
            rd_fifo_count_q <= '0;
            rd_fifo_nonempty_q <= 1'b0;
            rd_reserved_q <= '0;
            rd_fifo_q6[0] <= '0;
            rd_fifo_pos[0] <= '0;
            rd_fifo_tile[0] <= '0;
            accepted_writes <= '0;
            accepted_reads <= '0;
        end else begin
            if (frame_begin_fire) begin
                configured_q <= !((frame_position_count == 0) ||
                    (begin_tile_count == 0) ||
                    (frame_record_count == 0) ||
                    (frame_record_count > MAX_RECORDS) ||
                    (begin_expected_records != frame_record_count));
                position_count_q <= frame_position_count;
                channel_count_q <= frame_channel_count;
                record_count_q <= frame_record_count;
                tile_count_q <= begin_tile_count;
                writes_q <= '0;
                accepted_writes <= '0;
                accepted_reads <= '0;
            end

            wr_cmd_valid_q <= wr_fire && wr_payload_ok;
            if (wr_fire && wr_payload_ok) begin
                wr_cmd_addr_q <= wr_addr;
                wr_cmd_q6_q <= padded_wr_q6;
                writes_q <= writes_q + 1'b1;
                accepted_writes <= accepted_writes + 64'd1;
            end
            if (rd_fifo_push) begin
                rd_fifo_q6[rd_fifo_wr_ptr_q] <= stripe_vector;
                rd_fifo_pos[rd_fifo_wr_ptr_q] <= rd_pending_position_q;
                rd_fifo_tile[rd_fifo_wr_ptr_q] <= rd_pending_tile_q;
                rd_fifo_wr_ptr_q <= rd_fifo_wr_ptr_q + 1'b1;
            end
            if (rd_fifo_pop)
                rd_fifo_rd_ptr_q <= rd_fifo_rd_ptr_q + 1'b1;
            if (rd_fifo_push && !rd_fifo_nonempty_q)
                rd_fifo_out_ptr_q <= rd_fifo_wr_ptr_q;
            else if (rd_fifo_pop &&
                     ((rd_fifo_count_q != 3'd1) || rd_fifo_push))
                rd_fifo_out_ptr_q <= rd_fifo_rd_ptr_q + 1'b1;
            unique case ({rd_fifo_push, rd_fifo_pop})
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
            unique case ({rd_req_fire, rd_fifo_pop})
                2'b10: rd_reserved_q <= rd_reserved_q + 1'b1;
                2'b01: rd_reserved_q <= rd_reserved_q - 1'b1;
                default: begin end
            endcase
            if (rd_pipeline_ready) begin
                rd_pending_q <= rd_req_fire;
                if (rd_req_fire) begin
                    rd_pending_position_q <= rd_req_position;
                    rd_pending_tile_q <= rd_req_tile;
                    accepted_reads <= accepted_reads + 64'd1;
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((PE_COUNT != 24) || (Q6_W != 16) ||
            ((PE_COUNT*Q6_W) % 64 != 0))
            $fatal(1, "P24_CONV_IDENTITY_STATIC_CONTRACT");
    end
    logic held_rsp_q;
    logic [POS_W-1:0] held_position_q;
    logic [TILE_W-1:0] held_tile_q;
    logic [VECTOR_W-1:0] held_q6_q;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            held_rsp_q <= 1'b0;
        end else begin
            if (rd_fifo_nonempty_q !== (rd_fifo_count_q != 0))
                $fatal(1, "P24_CONV_IDENTITY_FIFO_NONEMPTY_DRIFT");
            if (rd_fifo_nonempty_q &&
                (rd_fifo_out_ptr_q !== rd_fifo_rd_ptr_q))
                $fatal(1, "P24_CONV_IDENTITY_FIFO_OUT_PTR_DRIFT");
            if (rd_reserved_q !== (rd_fifo_count_q + rd_pending_q))
                $fatal(1, "P24_CONV_IDENTITY_CREDIT_CONSERVATION_MISMATCH");
            if (rd_reserved_q > RD_FIFO_DEPTH)
                $fatal(1, "P24_CONV_IDENTITY_CREDIT_OVERFLOW");
            if (held_rsp_q &&
                ((!rd_rsp_valid) ||
                 (rd_rsp_position !== held_position_q) ||
                 (rd_rsp_tile !== held_tile_q) ||
                 (rd_rsp_q6 !== held_q6_q)))
                $fatal(1, "P24_CONV_IDENTITY_RESPONSE_UNSTABLE");
            held_rsp_q <= rd_rsp_valid && !rd_rsp_ready;
            if (rd_rsp_valid && !rd_rsp_ready) begin
                held_position_q <= rd_rsp_position;
                held_tile_q <= rd_rsp_tile;
                held_q6_q <= rd_rsp_q6;
            end
        end
    end
    // synthesis translate_on
`endif
endmodule
