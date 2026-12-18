`timescale 1ns/1ps

// Fixed Stage1_1 / Stage1_2+Stage2 descriptor loader for the P24 Conv core.
//
// The P24 core executes descriptor RAM slots 0..N-1.  Stage1_1 therefore
// loads logical operators 17..21 into slots 0..4 for every halo stripe, while
// the normal Stage1_2+Stage2 invocation loads logical operators 0..16 into
// slots 0..16.  Weight request ID remapping is deliberately kept in the
// separate v5_p24_conv_weight_op_remap module.
module v5_p24_conv_descriptor_loader #(
    parameter integer ENABLE_WINOGRAD_F23 = 0,
    // 2026-09-15: exact sparse high-bit correction and C16 paired components.
    parameter integer ENABLE_F23_EXACT_EXTENSION = 0,
    parameter integer PE_COUNT = 24,
    parameter integer DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    parameter integer MAX_OPS = 32,
    parameter integer MAX_POSITIONS = 12544,
    parameter integer MAX_CHANNELS = 256,
    parameter integer MAX_OUTPUTS = 256,
    parameter integer MAX_GROUPS = 72,
    parameter integer MAX_FRAME_RECORDS = 18816,
    parameter integer OP_W = (MAX_OPS <= 1) ? 1 : $clog2(MAX_OPS),
    parameter integer POSITION_COUNT_W =
        (MAX_POSITIONS <= 1) ? 1 : $clog2(MAX_POSITIONS + 1),
    parameter integer CHANNEL_W =
        (MAX_CHANNELS <= 1) ? 1 : $clog2(MAX_CHANNELS + 1),
    parameter integer OUTPUT_W =
        (MAX_OUTPUTS <= 1) ? 1 : $clog2(MAX_OUTPUTS + 1),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer RECORD_COUNT_W =
        (MAX_FRAME_RECORDS <= 1) ? 1 :
        $clog2(MAX_FRAME_RECORDS + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    // Hold from descriptor loading through campaign completion.
    // Bits 0..4 select op5/10/11/15/16; omitted ports default to all on.
    input  tri1 [4:0] winograd_layer_enable,

    input  logic start_valid,
    output logic start_ready,
    input  logic stripe_mode,
    input  logic [5:0] stripe_h,
    input  logic [5:0] stripe_crop_row_start,
    input  logic [5:0] stripe_output_row_count,
    input  logic [5:0] stripe_support_r2_row_start,
    input  logic [5:0] stripe_support_r2_row_count,
    input  logic [5:0] stripe_support_r1_row_start,
    input  logic [5:0] stripe_support_r1_row_count,
    output logic busy,
    output logic done,
    output logic fault,
    output logic active_stripe_mode,
    output logic [5:0] active_stripe_h,
    output logic [OP_W:0] cfg_op_count,

    output logic desc_wr_valid,
    input  logic desc_wr_ready,
    output logic [OP_W-1:0] desc_wr_index,
    output logic [4:0] desc_logical_op,
    output logic [15:0] desc_input_h,
    output logic [15:0] desc_input_w,
    output logic [15:0] desc_stored_row_base,
    output logic [15:0] desc_stored_row_count,
    output logic [RECORD_COUNT_W-1:0] desc_input_record_count,
    output logic [15:0] desc_output_row_base,
    output logic [15:0] desc_output_h,
    output logic [15:0] desc_output_w,
    output logic [POSITION_COUNT_W-1:0] desc_position_count,
    output logic [CHANNEL_W-1:0] desc_input_channels,
    output logic [GROUP_COUNT_W-1:0] desc_group_count,
    output logic [1:0] desc_kernel_size,
    output logic [1:0] desc_stride,
    output logic [1:0] desc_padding,
    output logic desc_depthwise,
    output logic [OUTPUT_W-1:0] desc_output_channels,
    output logic [RECORD_COUNT_W-1:0] desc_output_record_count,
    output logic [5:0] desc_output_shift,
    output logic desc_residual_add,
    output logic desc_save_identity
);
    // Geometry-adaptive depthwise packing keeps K3 at at most four taps per
    // issue, while K7 may use the full configured width. This loader only
    // programs production K7 depthwise descriptors.
    localparam integer DW_K7_GROUPS =
        (49 + DW_TAPS_PER_PE - 1) / DW_TAPS_PER_PE;

    typedef enum logic [1:0] {
        L_IDLE,
        L_VALIDATE,
        L_WRITE,
        L_DONE
    } loader_state_t;

    loader_state_t state_q;
    logic stripe_mode_q;
    logic [5:0] stripe_h_q;
    logic [5:0] stripe_crop_row_start_q;
    logic [5:0] stripe_output_row_count_q;
    logic [5:0] stripe_support_r2_row_start_q;
    logic [5:0] stripe_support_r2_row_count_q;
    logic [5:0] stripe_support_r1_row_start_q;
    logic [5:0] stripe_support_r1_row_count_q;
    logic [OP_W-1:0] write_index_q;
    logic start_fire;
    logic desc_fire;

    integer stripe_positions_i;
    integer input_records_i;
    integer output_records_i;
    integer position_count_i;

    function automatic integer width_product(
        input integer rows,
        input integer width
    );
        case (width)
            112: width_product = (rows << 6) + (rows << 5) +
                                 (rows << 4);
            56: width_product = (rows << 5) + (rows << 4) +
                                (rows << 3);
            28: width_product = (rows << 4) + (rows << 3) +
                                (rows << 2);
            default: width_product = 0;
        endcase
    endfunction

    function automatic integer records_per_position24(
        input integer channels
    );
        case (channels)
            16: records_per_position24 = 1;
            32: records_per_position24 = 2;
            64: records_per_position24 = 3;
            128: records_per_position24 = 6;
            256: records_per_position24 = 11;
            default: records_per_position24 = 0;
        endcase
    endfunction

    function automatic integer scale_record_count(
        input integer positions,
        input integer records_per_position
    );
        case (records_per_position)
            1: scale_record_count = positions;
            2: scale_record_count = positions << 1;
            3: scale_record_count = (positions << 1) + positions;
            6: scale_record_count = (positions << 2) +
                                    (positions << 1);
            11: scale_record_count = (positions << 3) +
                                     (positions << 1) + positions;
            default: scale_record_count = 0;
        endcase
    endfunction

    assign start_ready = (state_q == L_IDLE) && !fault;
    assign start_fire = start_valid && start_ready;
    assign busy = (state_q != L_IDLE);
    assign desc_wr_valid = (state_q == L_WRITE);
    assign desc_fire = desc_wr_valid && desc_wr_ready;
    assign desc_wr_index = write_index_q;
    assign active_stripe_mode = stripe_mode_q;
    assign active_stripe_h = stripe_h_q;
    assign cfg_op_count = stripe_mode_q ? (OP_W+1)'(5) : (OP_W+1)'(17);
    assign desc_logical_op = stripe_mode_q ?
        5'(17 + integer'(write_index_q)) : 5'(write_index_q);

    // 112 = 64 + 32 + 16.  This is configuration-time arithmetic only and
    // avoids inferring a general multiplier for the runtime stripe height.
    always_comb begin
        stripe_positions_i = (integer'(stripe_h_q) << 6) +
                             (integer'(stripe_h_q) << 5) +
                             (integer'(stripe_h_q) << 4);

        desc_input_h = 16'd28;
        desc_input_w = 16'd28;
        desc_stored_row_base = 16'd0;
        desc_stored_row_count = 16'd28;
        desc_output_row_base = 16'd0;
        desc_output_h = 16'd28;
        desc_output_w = 16'd28;
        desc_input_channels = CHANNEL_W'(64);
        desc_group_count = GROUP_COUNT_W'(2);
        desc_kernel_size = 2'd1;
        desc_stride = 2'd1;
        desc_padding = 2'd0;
        desc_depthwise = 1'b0;
        desc_output_channels = OUTPUT_W'(64);
        desc_output_shift = 6'd2;
        desc_residual_add = 1'b0;
        desc_save_identity = 1'b0;

        unique case (desc_logical_op)
            // Stage1_2: 112x112x16 -> 56x56x32, then residual block.
            5'd0: begin
                desc_input_h = 16'd112;
                desc_input_w = 16'd112;
                desc_stored_row_count = 16'd112;
                desc_output_h = 16'd56;
                desc_output_w = 16'd56;
                desc_input_channels = CHANNEL_W'(16);
                desc_group_count = GROUP_COUNT_W'(5);
                desc_kernel_size = 2'd3;
                desc_stride = 2'd2;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(32);
                desc_save_identity = 1'b1;
            end
            5'd1: begin
                desc_input_h = 16'd56;
                desc_input_w = 16'd56;
                desc_stored_row_count = 16'd56;
                desc_output_h = 16'd56;
                desc_output_w = 16'd56;
                desc_input_channels = CHANNEL_W'(32);
                desc_group_count = GROUP_COUNT_W'(1);
                desc_output_channels = OUTPUT_W'(64);
            end
            5'd2: begin
                desc_input_h = 16'd56;
                desc_input_w = 16'd56;
                desc_stored_row_count = 16'd56;
                desc_output_h = 16'd56;
                desc_output_w = 16'd56;
                desc_input_channels = CHANNEL_W'(64);
                desc_group_count = GROUP_COUNT_W'(DW_K7_GROUPS);
                desc_kernel_size = 2'd2;
                desc_padding = 2'd3;
                desc_depthwise = 1'b1;
                desc_output_channels = OUTPUT_W'(64);
            end
            5'd3: begin
                desc_input_h = 16'd56;
                desc_input_w = 16'd56;
                desc_stored_row_count = 16'd56;
                desc_output_h = 16'd56;
                desc_output_w = 16'd56;
                desc_input_channels = CHANNEL_W'(64);
                desc_group_count = GROUP_COUNT_W'(2);
                desc_output_channels = OUTPUT_W'(32);
                desc_residual_add = 1'b1;
                desc_save_identity = 1'b1;
            end
            5'd4: begin
                desc_input_h = 16'd56;
                desc_input_w = 16'd56;
                desc_stored_row_count = 16'd56;
                desc_output_h = 16'd56;
                desc_output_w = 16'd56;
                desc_input_channels = CHANNEL_W'(32);
                desc_group_count = GROUP_COUNT_W'(9);
                desc_kernel_size = 2'd3;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(128);
            end
            5'd5: begin
                desc_input_h = 16'd56;
                desc_input_w = 16'd56;
                desc_stored_row_count = 16'd56;
                desc_output_h = 16'd56;
                desc_output_w = 16'd56;
                desc_input_channels = CHANNEL_W'(128);
                desc_group_count = GROUP_COUNT_W'(36);
                desc_kernel_size = 2'd3;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(32);
                desc_residual_add = 1'b1;
            end

            // Stage2 downsample and the two residual blocks.
            5'd6: begin
                desc_input_h = 16'd56;
                desc_input_w = 16'd56;
                desc_stored_row_count = 16'd56;
                desc_output_h = 16'd28;
                desc_output_w = 16'd28;
                desc_input_channels = CHANNEL_W'(32);
                desc_group_count = GROUP_COUNT_W'(9);
                desc_kernel_size = 2'd3;
                desc_stride = 2'd2;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(64);
                desc_save_identity = 1'b1;
            end
            5'd7, 5'd12: begin
                desc_input_channels = CHANNEL_W'(64);
                desc_group_count = GROUP_COUNT_W'(2);
                desc_output_channels = OUTPUT_W'(128);
            end
            5'd8, 5'd13: begin
                desc_input_channels = CHANNEL_W'(128);
                desc_group_count = GROUP_COUNT_W'(DW_K7_GROUPS);
                desc_kernel_size = 2'd2;
                desc_padding = 2'd3;
                desc_depthwise = 1'b1;
                desc_output_channels = OUTPUT_W'(128);
            end
            5'd9, 5'd14: begin
                desc_input_channels = CHANNEL_W'(128);
                desc_group_count = GROUP_COUNT_W'(4);
                desc_output_channels = OUTPUT_W'(64);
                desc_residual_add = 1'b1;
                desc_save_identity = 1'b1;
            end
            5'd10, 5'd15: begin
                desc_input_channels = CHANNEL_W'(64);
                desc_group_count = GROUP_COUNT_W'(18);
                desc_kernel_size = 2'd3;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(256);
            end
            5'd11, 5'd16: begin
                desc_input_channels = CHANNEL_W'(256);
                desc_group_count = GROUP_COUNT_W'(72);
                desc_kernel_size = 2'd3;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(64);
                desc_residual_add = 1'b1;
                desc_save_identity = (desc_logical_op == 5'd11);
            end

            // Stage1_1 stripe, logical ops17..21 loaded into slots0..4.
            5'd17: begin
                desc_input_h = {10'd0, stripe_h_q};
                desc_input_w = 16'd112;
                desc_stored_row_count = {10'd0, stripe_h_q};
                desc_output_h = {10'd0, stripe_h_q};
                desc_output_w = 16'd112;
                desc_input_channels = CHANNEL_W'(16);
                desc_group_count = GROUP_COUNT_W'(1);
                desc_output_channels = OUTPUT_W'(32);
            end
            5'd18: begin
                desc_input_h = {10'd0, stripe_h_q};
                desc_input_w = 16'd112;
                desc_stored_row_count = {10'd0, stripe_h_q};
                if (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) begin
                    desc_output_row_base =
                        {10'd0, stripe_support_r2_row_start_q};
                    desc_output_h =
                        {10'd0, stripe_support_r2_row_count_q};
                end else begin
                    desc_output_h = {10'd0, stripe_h_q};
                end
                desc_output_w = 16'd112;
                desc_input_channels = CHANNEL_W'(32);
                desc_group_count = GROUP_COUNT_W'(DW_K7_GROUPS);
                desc_kernel_size = 2'd2;
                desc_padding = 2'd3;
                desc_depthwise = 1'b1;
                desc_output_channels = OUTPUT_W'(32);
            end
            5'd19: begin
                desc_input_h = {10'd0, stripe_h_q};
                desc_input_w = 16'd112;
                if (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) begin
                    desc_stored_row_base =
                        {10'd0, stripe_support_r2_row_start_q};
                    desc_stored_row_count =
                        {10'd0, stripe_support_r2_row_count_q};
                    desc_output_row_base =
                        {10'd0, stripe_support_r2_row_start_q};
                    desc_output_h =
                        {10'd0, stripe_support_r2_row_count_q};
                end else begin
                    desc_stored_row_count = {10'd0, stripe_h_q};
                    desc_output_h = {10'd0, stripe_h_q};
                end
                desc_output_w = 16'd112;
                desc_input_channels = CHANNEL_W'(32);
                desc_group_count = GROUP_COUNT_W'(1);
                desc_output_channels = OUTPUT_W'(16);
                desc_residual_add = 1'b1;
                desc_save_identity = 1'b1;
            end
            5'd20: begin
                desc_input_h = {10'd0, stripe_h_q};
                desc_input_w = 16'd112;
                if (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) begin
                    desc_stored_row_base =
                        {10'd0, stripe_support_r2_row_start_q};
                    desc_stored_row_count =
                        {10'd0, stripe_support_r2_row_count_q};
                    desc_output_row_base =
                        {10'd0, stripe_support_r1_row_start_q};
                    desc_output_h =
                        {10'd0, stripe_support_r1_row_count_q};
                end else begin
                    desc_stored_row_count = {10'd0, stripe_h_q};
                    desc_output_h = {10'd0, stripe_h_q};
                end
                desc_output_w = 16'd112;
                desc_input_channels = CHANNEL_W'(16);
                desc_group_count = GROUP_COUNT_W'(5);
                desc_kernel_size = 2'd3;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(64);
            end
            5'd21: begin
                desc_input_h = {10'd0, stripe_h_q};
                desc_input_w = 16'd112;
                if (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) begin
                    desc_stored_row_base =
                        {10'd0, stripe_support_r1_row_start_q};
                    desc_stored_row_count =
                        {10'd0, stripe_support_r1_row_count_q};
                    desc_output_row_base =
                        {10'd0, stripe_crop_row_start_q};
                    desc_output_h =
                        {10'd0, stripe_output_row_count_q};
                end else begin
                    desc_stored_row_count = {10'd0, stripe_h_q};
                    desc_output_h = {10'd0, stripe_h_q};
                end
                desc_output_w = 16'd112;
                desc_input_channels = CHANNEL_W'(64);
                desc_group_count = GROUP_COUNT_W'(18);
                desc_kernel_size = 2'd3;
                desc_padding = 2'd1;
                desc_output_channels = OUTPUT_W'(16);
                desc_residual_add = 1'b1;
            end
            default: begin
            end
        endcase

        // Only enabled range-certified layers select transformed metadata.
        // Extension layers use a separate exact low10/correction representation.
        if (ENABLE_WINOGRAD_F23) begin
            case (desc_logical_op)
                5: if (winograd_layer_enable[0]) desc_group_count=GROUP_COUNT_W'(64);
                10: if (winograd_layer_enable[1]) desc_group_count=GROUP_COUNT_W'(32);
                11: if (winograd_layer_enable[2]) desc_group_count=GROUP_COUNT_W'(128);
                15: if (winograd_layer_enable[3]) desc_group_count=GROUP_COUNT_W'(32);
                16: if (winograd_layer_enable[4]) desc_group_count=GROUP_COUNT_W'(128);
                4: if (ENABLE_F23_EXACT_EXTENSION && (&winograd_layer_enable))
                    desc_group_count=GROUP_COUNT_W'(16);
                20: if (ENABLE_F23_EXACT_EXTENSION && (&winograd_layer_enable))
                    desc_group_count=GROUP_COUNT_W'(desc_output_h[0] ? 6 : 8);
                21: if (ENABLE_F23_EXACT_EXTENSION && (&winograd_layer_enable))
                    desc_group_count=GROUP_COUNT_W'(32);
                default: ;
            endcase
        end
        position_count_i = width_product(
            integer'(desc_output_h), integer'(desc_output_w));
        input_records_i = scale_record_count(
            width_product(integer'(desc_stored_row_count),
                          integer'(desc_input_w)),
            records_per_position24(integer'(desc_input_channels)));
        output_records_i = scale_record_count(
            position_count_i,
            records_per_position24(integer'(desc_output_channels)));
        desc_position_count = POSITION_COUNT_W'(position_count_i);
        desc_input_record_count = RECORD_COUNT_W'(input_records_i);
        desc_output_record_count = RECORD_COUNT_W'(output_records_i);
    end

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n) begin
            state_q <= L_IDLE;
            stripe_mode_q <= 1'b0;
            stripe_h_q <= 6'd1;
            stripe_crop_row_start_q <= '0;
            stripe_output_row_count_q <= 6'd1;
            stripe_support_r2_row_start_q <= '0;
            stripe_support_r2_row_count_q <= 6'd1;
            stripe_support_r1_row_start_q <= '0;
            stripe_support_r1_row_count_q <= 6'd1;
            write_index_q <= '0;
            done <= 1'b0;
            fault <= 1'b0;
        end else if (clear) begin
            state_q <= L_IDLE;
            stripe_mode_q <= 1'b0;
            stripe_h_q <= 6'd1;
            stripe_crop_row_start_q <= '0;
            stripe_output_row_count_q <= 6'd1;
            stripe_support_r2_row_start_q <= '0;
            stripe_support_r2_row_count_q <= 6'd1;
            stripe_support_r1_row_start_q <= '0;
            stripe_support_r1_row_count_q <= 6'd1;
            write_index_q <= '0;
            done <= 1'b0;
            fault <= 1'b0;
        end else begin
            if (start_valid && !start_ready)
                fault <= 1'b1;
            unique case (state_q)
                L_IDLE: begin
                    if (start_fire) begin
                        // Capture the complete start payload without making
                        // any payload-register enable depend on the remote
                        // supervisor's stripe arithmetic.  Validation occurs
                        // from these local flops on the following clock.
                        stripe_mode_q <= stripe_mode;
                        stripe_h_q <= stripe_mode ? stripe_h : 6'd28;
                        stripe_crop_row_start_q <=
                            stripe_crop_row_start;
                        stripe_output_row_count_q <=
                            stripe_output_row_count;
                        stripe_support_r2_row_start_q <=
                            stripe_support_r2_row_start;
                        stripe_support_r2_row_count_q <=
                            stripe_support_r2_row_count;
                        stripe_support_r1_row_start_q <=
                            stripe_support_r1_row_start;
                        stripe_support_r1_row_count_q <=
                            stripe_support_r1_row_count;
                        write_index_q <= '0;
                        state_q <= L_VALIDATE;
                    end
                end
                L_VALIDATE: begin
                        if (stripe_mode_q &&
                            ((stripe_h_q == 0) || (stripe_h_q > 28))) begin
                            fault <= 1'b1;
                            state_q <= L_IDLE;
                        end else if (
                            stripe_mode_q &&
                            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
                            ((stripe_output_row_count_q == 0) ||
                             (stripe_support_r2_row_count_q == 0) ||
                             (stripe_support_r1_row_count_q == 0) ||
                             ((stripe_crop_row_start_q +
                               stripe_output_row_count_q) > stripe_h_q) ||
                             ((stripe_support_r2_row_start_q +
                               stripe_support_r2_row_count_q) > stripe_h_q) ||
                             ((stripe_support_r1_row_start_q +
                               stripe_support_r1_row_count_q) > stripe_h_q) ||
                             (stripe_support_r2_row_start_q >
                               stripe_support_r1_row_start_q) ||
                             ((stripe_support_r2_row_start_q +
                               stripe_support_r2_row_count_q) <
                               (stripe_support_r1_row_start_q +
                                stripe_support_r1_row_count_q)) ||
                             (stripe_support_r1_row_start_q >
                               stripe_crop_row_start_q) ||
                             ((stripe_support_r1_row_start_q +
                               stripe_support_r1_row_count_q) <
                               (stripe_crop_row_start_q +
                                stripe_output_row_count_q)))) begin
                            fault <= 1'b1;
                            state_q <= L_IDLE;
                        end else begin
                            state_q <= L_WRITE;
                        end
                end
                L_WRITE: begin
                    if (desc_fire) begin
                        if ((!stripe_mode_q &&
                             (write_index_q == OP_W'(16))) ||
                            (stripe_mode_q &&
                             (write_index_q == OP_W'(4)))) begin
                            state_q <= L_DONE;
                        end else begin
                            write_index_q <= write_index_q + 1'b1;
                        end
                    end
                end
                L_DONE: begin
                    done <= 1'b1;
                    state_q <= L_IDLE;
                end
                default: begin
                    fault <= 1'b1;
                    state_q <= L_IDLE;
                end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if (PE_COUNT != 24)
            $fatal(1,
                "v5_p24_conv_descriptor_loader: PE_COUNT must be 24");
        if (MAX_OPS < 17)
            $fatal(1,
                "v5_p24_conv_descriptor_loader: MAX_OPS must be >=17");
        if (MAX_FRAME_RECORDS < 18816)
            $fatal(1,
                "v5_p24_conv_descriptor_loader: frame depth too small");
        if ((DW_TAPS_PER_PE != 2) && (DW_TAPS_PER_PE != 4) &&
            (DW_TAPS_PER_PE != 8) && (DW_TAPS_PER_PE != 16) && (DW_TAPS_PER_PE != 25))
            $fatal(1,
                "v5_p24_conv_descriptor_loader: DW taps must be 2, 4, 8, 16, or 25");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $fatal(1,
                "v5_p24_conv_descriptor_loader: RSHR gate must be 0/1");
    end
    always_ff @(posedge clk) begin
        if (rst_n && !clear && desc_wr_valid) begin
            if ($isunknown({desc_wr_index, desc_logical_op,
                            desc_input_h, desc_input_w,
                            desc_stored_row_base, desc_stored_row_count,
                            desc_input_record_count, desc_output_row_base,
                            desc_output_h,
                            desc_output_w, desc_position_count,
                            desc_input_channels, desc_group_count,
                            desc_kernel_size, desc_stride, desc_padding,
                            desc_depthwise, desc_output_channels,
                            desc_output_record_count, desc_output_shift,
                            desc_residual_add, desc_save_identity}))
                $fatal(1,
                    "v5_p24_conv_descriptor_loader: unknown descriptor");
            if ((desc_input_record_count == 0) ||
                (desc_output_record_count == 0) ||
                (desc_input_record_count > MAX_FRAME_RECORDS) ||
                (desc_output_record_count > MAX_FRAME_RECORDS))
                $fatal(1,
                    "v5_p24_conv_descriptor_loader: illegal record count");
        end
    end
    // synthesis translate_on
`endif

endmodule
