`timescale 1ns/1ps

// One independently addressed 49-tap row for one RGB stem output channel.
// Writes use the idle-only sequential cursor in the parent; compute reads
// broadcast the same tap address to all sixteen banks.
module v5_conv_stem16_weight_bank #(
    parameter integer BW_W = 10,
    parameter integer RGB_C = 3,
    parameter integer TAPS = 49,
    parameter integer TAP_ADDR_W = (TAPS <= 1) ? 1 : $clog2(TAPS)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [TAP_ADDR_W-1:0] wr_tap,
    input  logic [RGB_C*BW_W-1:0] wr_data,
    input  logic rd_en,
    input  logic [TAP_ADDR_W-1:0] rd_tap,
    output logic [RGB_C*BW_W-1:0] rd_data_q
);
    (* ram_style = "distributed", ram_decomp = "area" *)
    logic [RGB_C*BW_W-1:0] memory [0:TAPS-1];
    logic [TAP_ADDR_W-1:0] port_addr;

    assign port_addr = rd_en ? rd_tap : wr_tap;

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[port_addr] <= wr_data;
        if (rd_en)
            rd_data_q <= memory[port_addr];
    end
endmodule


// Production resident RGB stem with sixteen output channels computed in
// parallel.  Its ports are intentionally identical to v5_conv_stem_snn_core
// so the Stage1/2 supervisor can switch implementations without changing the
// preload, trace, packed-spike, or performance-counter ABI.
//
// Per output position:
//   * the local image BRAM supplies one RGB pixel vector per tap;
//   * sixteen independent weight banks supply 16xRGB weights for that tap;
//   * v5_rgb_stem16_vector_datapath accepts all 49 taps at II=1;
//   * one packed 96-bit spike record is written immediately;
//   * a one-entry result queue serializes the sixteen legacy identity results
//     while the next position is already computing.
//
// Weight preload is strictly output-major/tap-major.  An idle-only cursor
// selects the bank and tap, and simulation asserts that the external linear
// address matches it.  No divider or modulo operator exists in the weight
// write or replay path.
module v5_conv_stem16_snn_core #(
    parameter integer BW_X = 10,
    parameter integer BW_W = 10,
    parameter integer BW_ACC = 48,
    parameter integer IN_H = 224,
    parameter integer IN_W = 224,
    parameter integer OUT_H = 112,
    parameter integer OUT_W = 112,
    parameter integer OUT_C = 16,
    parameter integer K = 7,
    parameter integer STRIDE = 2,
    parameter integer PAD = 3,
    parameter integer OUT_SHIFT = 6,
    parameter integer IMAGE_PIXELS = IN_H * IN_W,
    parameter integer OUTPUT_POSITIONS = OUT_H * OUT_W,
    parameter integer WEIGHT_WORDS = OUT_C * K * K,
    parameter integer IMAGE_ADDR_W = $clog2(IMAGE_PIXELS),
    parameter integer OUTPUT_POS_W = $clog2(OUTPUT_POSITIONS),
    parameter integer WEIGHT_ADDR_W = $clog2(WEIGHT_WORDS)
)(
    input  logic clk,
    input  logic rst_n,

    input  logic image_wr_valid,
    input  logic [IMAGE_ADDR_W-1:0] image_wr_addr,
    input  logic [3*BW_X-1:0] image_wr_data,

    input  logic weight_wr_valid,
    input  logic [WEIGHT_ADDR_W-1:0] weight_wr_addr,
    input  logic [3*BW_W-1:0] weight_wr_data,
    input  logic bias_wr_valid,
    input  logic [$clog2(OUT_C)-1:0] bias_wr_addr,
    input  logic signed [BW_ACC-1:0] bias_wr_data,

    input  logic [15:0] cfg_out_row_start,
    input  logic [15:0] cfg_out_row_count,
    input  logic start,
    output logic busy,
    output logic done,

    output logic result_valid,
    output logic [OUTPUT_POS_W-1:0] result_pos,
    output logic [$clog2(OUT_C)-1:0] result_out,
    output logic signed [31:0] result_value_q6,
    output logic [2:0] result_spike_q0,

    output logic output_wr_valid,
    output logic [OUTPUT_POS_W-1:0] output_wr_addr,
    output logic [95:0] output_wr_data,

    output logic [63:0] total_cycles,
    output logic [63:0] mac_cycles
);
    localparam integer RGB_C = 3;
    localparam integer TAPS = K * K;
    localparam integer OC_W = $clog2(OUT_C);
    localparam integer TAP_ADDR_W = $clog2(TAPS);

    typedef enum logic [2:0] {
        S_IDLE,
        S_POSITION_START,
        S_ISSUE,
        S_WAIT_VECTOR,
        S_DRAIN_RESULTS
    } state_t;
    state_t state;

    (* ram_style = "block" *)
    logic signed [BW_X-1:0] image_mem_c0 [0:IMAGE_PIXELS-1];
    (* ram_style = "block" *)
    logic signed [BW_X-1:0] image_mem_c1 [0:IMAGE_PIXELS-1];
    (* ram_style = "block" *)
    logic signed [BW_X-1:0] image_mem_c2 [0:IMAGE_PIXELS-1];
    logic signed [BW_ACC-1:0] bias_mem [0:OUT_C-1];

    logic [OC_W-1:0] weight_write_out_q;
    logic [TAP_ADDR_W-1:0] weight_write_tap_q;
    logic [WEIGHT_ADDR_W-1:0] weight_expected_addr_q;
    logic [OUT_C-1:0] weight_bank_wr_en;
    logic [RGB_C*BW_W-1:0] weight_bank_rd_data [0:OUT_C-1];
    logic [OUT_C*RGB_C*BW_W-1:0] weight_vector;
    logic [OUT_C*BW_ACC-1:0] bias_vector;

    logic [OUTPUT_POS_W-1:0] position_q;
    logic [15:0] output_row_q;
    logic [15:0] output_col_q;
    logic [15:0] last_output_row_q;
    logic [TAP_ADDR_W-1:0] issue_tap_q;
    logic [2:0] issue_kernel_row_q;
    logic [2:0] issue_kernel_col_q;
    logic issue_valid;
    logic issue_pixel_valid;
    logic [IMAGE_ADDR_W-1:0] issue_pixel_addr;
    logic signed [BW_X-1:0] image_read_c0_q;
    logic signed [BW_X-1:0] image_read_c1_q;
    logic signed [BW_X-1:0] image_read_c2_q;
    logic issue_valid_q;
    logic issue_last_q;

    logic datapath_position_start_q;
    logic datapath_position_busy;
    logic datapath_tap_ready;
    logic [$clog2(TAPS+1)-1:0] datapath_accepted_taps;
    logic datapath_result_valid;
    logic [OUT_C*BW_ACC-1:0] datapath_result_acc;
    logic [OUT_C*32-1:0] datapath_result_q6;
    logic [OUT_C*3-1:0] datapath_result_spike;

    logic serialize_active_q;
    logic [OC_W-1:0] serialize_lane_q;
    logic [OUTPUT_POS_W-1:0] serialize_position_q;
    logic [OUT_C*32-1:0] serialize_q6_q;
    logic [OUT_C*3-1:0] serialize_spike_q;
    logic serializer_last_fire;

    integer input_row_calc;
    integer input_col_calc;
    integer pixel_address_calc;
    integer pack_index;

    assign busy = (state != S_IDLE);
    assign issue_valid = (state == S_ISSUE);
    assign serializer_last_fire = serialize_active_q &&
                                  (serialize_lane_q == OUT_C-1);

    always_comb begin
        input_row_calc = ($signed({1'b0, output_row_q}) * STRIDE) +
                         issue_kernel_row_q - PAD;
        input_col_calc = ($signed({1'b0, output_col_q}) * STRIDE) +
                         issue_kernel_col_q - PAD;
        issue_pixel_valid = (input_row_calc >= 0) &&
                            (input_row_calc < IN_H) &&
                            (input_col_calc >= 0) &&
                            (input_col_calc < IN_W);
        // IN_W=224=128+64+32.  This constant geometry avoids a general
        // multiplier between the coordinate counters and image BRAM.
        pixel_address_calc = (input_row_calc <<< 7) +
                             (input_row_calc <<< 6) +
                             (input_row_calc <<< 5) + input_col_calc;
        issue_pixel_addr = IMAGE_ADDR_W'(pixel_address_calc);

        weight_vector = '0;
        bias_vector = '0;
        for (pack_index = 0; pack_index < OUT_C;
             pack_index = pack_index + 1) begin
            weight_vector[pack_index*RGB_C*BW_W +: RGB_C*BW_W] =
                weight_bank_rd_data[pack_index];
            bias_vector[pack_index*BW_ACC +: BW_ACC] =
                bias_mem[pack_index];
        end
    end

    generate
        genvar weight_out;
        for (weight_out = 0; weight_out < OUT_C;
             weight_out = weight_out + 1) begin : g_weight_bank
            assign weight_bank_wr_en[weight_out] =
                (state == S_IDLE) && weight_wr_valid &&
                (weight_write_out_q == OC_W'(weight_out));
            v5_conv_stem16_weight_bank #(
                .BW_W(BW_W),
                .RGB_C(RGB_C),
                .TAPS(TAPS),
                .TAP_ADDR_W(TAP_ADDR_W)
            ) u_weight_bank (
                .clk(clk),
                .wr_en(weight_bank_wr_en[weight_out]),
                .wr_tap(weight_write_tap_q),
                .wr_data(weight_wr_data),
                .rd_en(issue_valid),
                .rd_tap(issue_tap_q),
                .rd_data_q(weight_bank_rd_data[weight_out])
            );
        end
    endgenerate

    // Local image and bias stores.  Image read latency matches all sixteen
    // synchronous weight-bank reads.
    always_ff @(posedge clk) begin
        if ((state == S_IDLE) && image_wr_valid) begin
            image_mem_c0[image_wr_addr] <=
                image_wr_data[0*BW_X +: BW_X];
            image_mem_c1[image_wr_addr] <=
                image_wr_data[1*BW_X +: BW_X];
            image_mem_c2[image_wr_addr] <=
                image_wr_data[2*BW_X +: BW_X];
        end
        if ((state == S_IDLE) && bias_wr_valid)
            bias_mem[bias_wr_addr] <= bias_wr_data;

        if (!rst_n) begin
            image_read_c0_q <= '0;
            image_read_c1_q <= '0;
            image_read_c2_q <= '0;
            issue_valid_q <= 1'b0;
            issue_last_q <= 1'b0;
        end else begin
            issue_valid_q <= issue_valid;
            issue_last_q <= issue_valid && (issue_tap_q == TAPS-1);
            if (issue_valid) begin
                if (issue_pixel_valid) begin
                    image_read_c0_q <= image_mem_c0[issue_pixel_addr];
                    image_read_c1_q <= image_mem_c1[issue_pixel_addr];
                    image_read_c2_q <= image_mem_c2[issue_pixel_addr];
                end else begin
                    image_read_c0_q <= '0;
                    image_read_c1_q <= '0;
                    image_read_c2_q <= '0;
                end
            end
        end
    end

    // Sequential output-major/tap-major preload cursor.  The external linear
    // address participates only in the simulation contract below, never in a
    // divider/modulo decode cone.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            weight_write_out_q <= '0;
            weight_write_tap_q <= '0;
            weight_expected_addr_q <= '0;
        end else if ((state == S_IDLE) && weight_wr_valid) begin
            if (weight_write_tap_q == TAPS-1) begin
                weight_write_tap_q <= '0;
                if (weight_write_out_q == OUT_C-1) begin
                    weight_write_out_q <= '0;
                    weight_expected_addr_q <= '0;
                end else begin
                    weight_write_out_q <= weight_write_out_q + 1'b1;
                    weight_expected_addr_q <= weight_expected_addr_q + 1'b1;
                end
            end else begin
                weight_write_tap_q <= weight_write_tap_q + 1'b1;
                weight_expected_addr_q <= weight_expected_addr_q + 1'b1;
            end
        end
    end

    v5_rgb_stem16_vector_datapath #(
        .BW_X(BW_X),
        .BW_W(BW_W),
        .BW_ACC(BW_ACC),
        .OUT_C(OUT_C),
        .RGB_C(RGB_C),
        .TAPS(TAPS),
        .OUT_SHIFT(OUT_SHIFT)
    ) u_vector_datapath (
        .clk(clk),
        .rst_n(rst_n),
        .clear(1'b0),
        .position_start(datapath_position_start_q),
        .bias_vec(bias_vector),
        .position_busy(datapath_position_busy),
        .tap_valid(issue_valid_q),
        .tap_ready(datapath_tap_ready),
        .tap_last(issue_last_q),
        .pixel_q6_vec({image_read_c2_q, image_read_c1_q,
                       image_read_c0_q}),
        .weight_q6_vec(weight_vector),
        .accepted_taps(datapath_accepted_taps),
        .result_valid(datapath_result_valid),
        .result_acc_vec(datapath_result_acc),
        .result_value_q6_vec(datapath_result_q6),
        .result_spike_q0_vec(datapath_result_spike)
    );

    always_ff @(posedge clk) begin
        done <= 1'b0;
        result_valid <= 1'b0;
        output_wr_valid <= 1'b0;
        datapath_position_start_q <= 1'b0;

        if (!rst_n) begin
            state <= S_IDLE;
            done <= 1'b0;
            result_valid <= 1'b0;
            result_pos <= '0;
            result_out <= '0;
            result_value_q6 <= '0;
            result_spike_q0 <= '0;
            output_wr_valid <= 1'b0;
            output_wr_addr <= '0;
            output_wr_data <= '0;
            total_cycles <= 64'd0;
            mac_cycles <= 64'd0;
            position_q <= '0;
            output_row_q <= '0;
            output_col_q <= '0;
            last_output_row_q <= '0;
            issue_tap_q <= '0;
            issue_kernel_row_q <= '0;
            issue_kernel_col_q <= '0;
            datapath_position_start_q <= 1'b0;
            serialize_active_q <= 1'b0;
            serialize_lane_q <= '0;
            serialize_position_q <= '0;
            serialize_q6_q <= '0;
            serialize_spike_q <= '0;
        end else begin
            if (state != S_IDLE)
                total_cycles <= total_cycles + 64'd1;
            if (issue_valid_q && datapath_tap_ready)
                mac_cycles <= mac_cycles + 64'd1;

            // Legacy result trace serialization is independent of the next
            // position's tap issue.  Lane 0 appears one cycle after vector
            // retirement and lanes 0..15 are then emitted without bubbles.
            if (serialize_active_q) begin
                result_valid <= 1'b1;
                result_pos <= serialize_position_q;
                result_out <= serialize_lane_q;
                result_value_q6 <= $signed(serialize_q6_q[
                    serialize_lane_q*32 +: 32]);
                result_spike_q0 <= serialize_spike_q[
                    serialize_lane_q*3 +: 3];
                if (serializer_last_fire) begin
                    serialize_active_q <= 1'b0;
                    serialize_lane_q <= '0;
                end else begin
                    serialize_lane_q <= serialize_lane_q + 1'b1;
                end
            end

            if (datapath_result_valid) begin
                serialize_active_q <= 1'b1;
                serialize_lane_q <= '0;
                serialize_position_q <= position_q;
                serialize_q6_q <= datapath_result_q6;
                serialize_spike_q <= datapath_result_spike;
                output_wr_valid <= 1'b1;
                output_wr_addr <= position_q;
                output_wr_data <= {48'd0, datapath_result_spike};
            end

            unique case (state)
                S_IDLE: begin
                    if (start) begin
                        total_cycles <= 64'd0;
                        mac_cycles <= 64'd0;
                        position_q <= OUTPUT_POS_W'(
                            $unsigned(cfg_out_row_start) * OUT_W);
                        output_row_q <= cfg_out_row_start;
                        output_col_q <= '0;
                        last_output_row_q <= cfg_out_row_start +
                                             cfg_out_row_count - 1'b1;
                        state <= S_POSITION_START;
                    end
                end

                S_POSITION_START: begin
                    datapath_position_start_q <= 1'b1;
                    issue_tap_q <= '0;
                    issue_kernel_row_q <= '0;
                    issue_kernel_col_q <= '0;
                    state <= S_ISSUE;
                end

                S_ISSUE: begin
                    if (issue_tap_q == TAPS-1) begin
                        state <= S_WAIT_VECTOR;
                    end else begin
                        issue_tap_q <= issue_tap_q + 1'b1;
                        if (issue_kernel_col_q == K-1) begin
                            issue_kernel_col_q <= '0;
                            issue_kernel_row_q <=
                                issue_kernel_row_q + 1'b1;
                        end else begin
                            issue_kernel_col_q <=
                                issue_kernel_col_q + 1'b1;
                        end
                    end
                end

                S_WAIT_VECTOR: begin
                    if (datapath_result_valid) begin
                        if ((output_row_q == last_output_row_q) &&
                            (output_col_q == OUT_W-1)) begin
                            state <= S_DRAIN_RESULTS;
                        end else begin
                            position_q <= position_q + 1'b1;
                            if (output_col_q == OUT_W-1) begin
                                output_col_q <= '0;
                                output_row_q <= output_row_q + 1'b1;
                            end else begin
                                output_col_q <= output_col_q + 1'b1;
                            end
                            state <= S_POSITION_START;
                        end
                    end
                end

                S_DRAIN_RESULTS: begin
                    if (serializer_last_fire) begin
                        done <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((IN_H != 224) || (IN_W != 224) || (OUT_H != 112) ||
            (OUT_W != 112) || (OUT_C != 16) || (K != 7) ||
            (STRIDE != 2) || (PAD != 3) || (TAPS != 49) ||
            (OUT_SHIFT != 6))
            $fatal(1, "v5_conv_stem16_snn_core: unsupported geometry");
    end

    always_ff @(posedge clk) begin
        if (rst_n && start && (state != S_IDLE))
            $fatal(1, "v5_conv_stem16_snn_core: start while busy");
        if (rst_n && start && (state == S_IDLE) &&
            ((cfg_out_row_count == 0) ||
             (cfg_out_row_start >= OUT_H) ||
             (({1'b0, cfg_out_row_start} +
               {1'b0, cfg_out_row_count}) > OUT_H)))
            $fatal(1,
                "v5_conv_stem16_snn_core: invalid output row range start=%0d count=%0d",
                cfg_out_row_start, cfg_out_row_count);
        if (rst_n && (state != S_IDLE) &&
            (image_wr_valid || weight_wr_valid || bias_wr_valid))
            $fatal(1,
                "v5_conv_stem16_snn_core: local-store write while busy");
        if (rst_n && (state == S_IDLE) && weight_wr_valid &&
            (weight_wr_addr != weight_expected_addr_q))
            $fatal(1,
                "STEM16_WEIGHT_WRITE_ADDRESS_MISMATCH got=%0d expected=%0d out=%0d tap=%0d",
                weight_wr_addr, weight_expected_addr_q,
                weight_write_out_q, weight_write_tap_q);
        if (rst_n && issue_valid_q && !datapath_tap_ready)
            $fatal(1, "v5_conv_stem16_snn_core: vector tap backpressure");
        if (rst_n && datapath_result_valid && serialize_active_q)
            $fatal(1,
                "v5_conv_stem16_snn_core: one-item result queue overflow");
        if (rst_n && output_wr_valid && (output_wr_data[95:48] != 0))
            $fatal(1,
                "v5_conv_stem16_snn_core: packed upper lanes nonzero");
        if (rst_n && done && !result_valid)
            $fatal(1,
                "v5_conv_stem16_snn_core: done before final serialized lane");
    end
    // synthesis translate_on
`endif
endmodule
