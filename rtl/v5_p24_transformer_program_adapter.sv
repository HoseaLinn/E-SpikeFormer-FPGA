`timescale 1ns/1ps

// P24 execution view of the frozen 84-entry Transformer program ROM.
//
// This adapter contains no scheduler state and no memory interface.  It
// translates the scalar-era ROM fields into the exact descriptor classes and
// P24/P16/P8 tiling metadata consumed by the local-replay supervisor.  All
// supported channel counts are explicit constants, so synthesis never needs
// a runtime divider for ceil(out_channels / 24).
module v5_p24_transformer_program_adapter #(
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_WINOGRAD_F23=0
) (
    input  logic [6:0] program_index,
    input  tri1 winograd_layer_enable,

    output logic descriptor_valid,
    output logic weighted_eligible,
    output logic attention_op,
    output logic gap_op,
    output logic head_op,
    output logic normal_result_route,
    output logic q_result_route,
    output logic k_result_route,
    output logic v_result_route,

    output logic [8:0] source_layer_index,
    output logic [3:0] op_class,
    output logic [2:0] stage_id,
    output logic [2:0] block_id,
    output logic [15:0] in_h,
    output logic [15:0] in_w,
    output logic [15:0] out_h,
    output logic [15:0] out_w,
    output logic [8:0] position_count,
    output logic [15:0] in_channels,
    output logic [9:0] out_channels,
    output logic [1:0] kernel_size,
    output logic [1:0] stride,
    output logic [1:0] padding,
    output logic [5:0] group_count,
    output logic [5:0] input_channel_shift,
    output logic [5:0] output_shift,
    output logic linear_mode,
    output logic depthwise,
    output logic residual_add,
    output logic save_identity,
    output logic promote_swap,
    output logic preserve_source,

    output logic [31:0] legacy_weight_base_record,
    output logic [15:0] weight_record_count,
    output logic [14:0] compact_bias_base_row,
    output logic [5:0] p24_tile_count,
    output logic [4:0] p24_tail_count,
    output logic [15:0] raw_flags
);
    localparam logic [3:0] OP_SPATIAL   = 4'd0;
    localparam logic [3:0] OP_LINEAR    = 4'd1;
    localparam logic [3:0] OP_DEPTHWISE = 4'd2;
    localparam logic [3:0] OP_ATTENTION = 4'd3;
    localparam logic [3:0] OP_GAP       = 4'd4;
    localparam logic [3:0] OP_HEAD      = 4'd5;

    localparam integer F_PROMOTE_SWAP      = 0;
    localparam integer F_ADD_RESIDUAL      = 2;
    localparam integer F_SAVE_RESIDUAL_OUT = 3;
    localparam integer F_PRESERVE_SOURCE   = 4;
    localparam integer F_ROUTE_Q           = 5;
    localparam integer F_ROUTE_K           = 6;
    localparam integer F_STREAM_V_CONTEXT  = 7;

    logic [7:0] rom_op_id;
    logic [7:0] rom_in_h;
    logic [7:0] rom_in_w;
    logic [7:0] rom_out_h;
    logic [7:0] rom_out_w;
    logic [9:0] rom_in_channels;
    logic [9:0] rom_out_channels;
    logic [12:0] unused_input_records;
    logic [12:0] unused_output_records;
    logic [5:0] unused_attention_dk;
    logic [6:0] unused_attention_dv;
    logic [5:0] unused_scale_numerator;
    logic [5:0] unused_scale_shift;

    v5_transformer_program_rom #(
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),.ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23)) u_program_rom (
        .program_index(program_index),
        .winograd_layer_enable(winograd_layer_enable),
        .descriptor_valid(descriptor_valid),
        .op_id(rom_op_id),
        .source_layer_index(source_layer_index),
        .op_class(op_class),
        .stage_id(stage_id),
        .block_id(block_id),
        .in_h(rom_in_h),
        .in_w(rom_in_w),
        .out_h(rom_out_h),
        .out_w(rom_out_w),
        .in_channels(rom_in_channels),
        .out_channels(rom_out_channels),
        .kernel_size(kernel_size),
        .stride(stride),
        .padding(padding),
        .group_count(group_count),
        .output_shift(output_shift),
        .weight_base_record(legacy_weight_base_record),
        .weight_record_count(weight_record_count),
        .compact_bias_base_row(compact_bias_base_row),
        .input_records(unused_input_records),
        .output_records(unused_output_records),
        .attention_dk(unused_attention_dk),
        .attention_dv(unused_attention_dv),
        .scale_numerator(unused_scale_numerator),
        .scale_shift(unused_scale_shift),
        .flags(raw_flags)
    );

    always_comb begin
        in_h = {8'd0, rom_in_h};
        in_w = {8'd0, rom_in_w};
        out_h = {8'd0, rom_out_h};
        out_w = {8'd0, rom_out_w};
        in_channels = {6'd0, rom_in_channels};
        out_channels = rom_out_channels;

        attention_op = descriptor_valid && (op_class == OP_ATTENTION);
        gap_op = descriptor_valid && (op_class == OP_GAP);
        head_op = descriptor_valid && (op_class == OP_HEAD);
        weighted_eligible = descriptor_valid &&
            ((op_class == OP_SPATIAL) || (op_class == OP_LINEAR) ||
             (op_class == OP_DEPTHWISE) || (op_class == OP_HEAD));
        linear_mode = (op_class == OP_LINEAR) || (op_class == OP_HEAD);
        depthwise = (op_class == OP_DEPTHWISE);

        q_result_route = descriptor_valid && raw_flags[F_ROUTE_Q];
        k_result_route = descriptor_valid && raw_flags[F_ROUTE_K];
        v_result_route = descriptor_valid &&
                         raw_flags[F_STREAM_V_CONTEXT];
        promote_swap = descriptor_valid && raw_flags[F_PROMOTE_SWAP];
        preserve_source = descriptor_valid && raw_flags[F_PRESERVE_SOURCE];
        residual_add = descriptor_valid && raw_flags[F_ADD_RESIDUAL];
        save_identity = descriptor_valid &&
            ((program_index == 7'd0) || (program_index == 7'd61) ||
             raw_flags[F_SAVE_RESIDUAL_OUT]);
        normal_result_route = weighted_eligible && promote_swap &&
            !q_result_route && !k_result_route && !v_result_route;

        // Every spatial Transformer operator produces a 14x14 frame; the
        // classification head is the sole 1x1 weighted operator.
        if (head_op)
            position_count = 9'd1;
        else if (weighted_eligible)
            position_count = 9'd196;
        else
            position_count = 9'd0;

        input_channel_shift = 6'd0;
        unique case (rom_in_channels)
            10'd64:  input_channel_shift = 6'd6;
            10'd128: input_channel_shift = 6'd7;
            default: input_channel_shift = 6'd0;
        endcase

        p24_tile_count = 6'd0;
        p24_tail_count = 5'd0;
        if (weighted_eligible) begin
            unique case (rom_out_channels)
                10'd128: begin p24_tile_count = 6'd6;
                                p24_tail_count = 5'd8; end
                10'd192: begin p24_tile_count = 6'd8;
                                p24_tail_count = 5'd24; end
                10'd256: begin p24_tile_count = 6'd11;
                                p24_tail_count = 5'd16; end
                10'd384: begin p24_tile_count = 6'd16;
                                p24_tail_count = 5'd24; end
                10'd512: begin p24_tile_count = 6'd22;
                                p24_tail_count = 5'd8; end
                10'd768: begin p24_tile_count = 6'd32;
                                p24_tail_count = 5'd24; end
                10'd1000: begin p24_tile_count = 6'd42;
                                 p24_tail_count = 5'd16; end
                default: begin p24_tile_count = 6'd0;
                               p24_tail_count = 5'd0; end
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_comb begin
        if (descriptor_valid && (rom_op_id[6:0] != program_index))
            $fatal(1, "P24 program adapter op/index mismatch");
        if (weighted_eligible &&
            ((p24_tile_count == 0) ||
             !((p24_tail_count == 5'd8) ||
               (p24_tail_count == 5'd16) ||
               (p24_tail_count == 5'd24))))
            $fatal(1, "P24 program adapter unsupported weighted tail");
        if (weighted_eligible &&
            (weight_record_count != rom_out_channels * group_count))
            $fatal(1, "P24 program adapter weight geometry mismatch");
        if (attention_op && weighted_eligible)
            $fatal(1, "P24 program adapter attention classified weighted");
        if (gap_op && weighted_eligible)
            $fatal(1, "P24 program adapter GAP classified weighted");
    end
    // synthesis translate_on
`endif
endmodule
