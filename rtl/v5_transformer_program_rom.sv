`timescale 1ns/1ps

// Exact 84-descriptor Stage3/Stage4/head program for one physical PE.
//
// Weight addresses are 64-byte record indices relative to the legacy unified
// Transformer weight payload.  compact_bias_base_row addresses the compact
// signed-32 bias payload in rows and remains at the current cursor for the
// weightless attention/GAP descriptors.  The sequence contains Stage3 downsample,
// six Stage3 blocks, Stage4 downsample, two Stage4 blocks, GAP, and head.
// Identity BN and reshape-only layerwise checkpoints are fused into their
// producer descriptors and therefore consume neither descriptors nor cycles.
module v5_transformer_program_rom #(
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer ENABLE_WINOGRAD_F23=0
) (
    input  logic [6:0] program_index,
    input  tri1 winograd_layer_enable,
    output logic descriptor_valid,
    output logic [7:0] op_id,
    output logic [8:0] source_layer_index,
    output logic [3:0] op_class,
    output logic [2:0] stage_id,
    output logic [2:0] block_id,
    output logic [7:0] in_h,
    output logic [7:0] in_w,
    output logic [7:0] out_h,
    output logic [7:0] out_w,
    output logic [9:0] in_channels,
    output logic [9:0] out_channels,
    output logic [1:0] kernel_size,
    output logic [1:0] stride,
    output logic [1:0] padding,
    output logic [5:0] group_count,
    output logic [5:0] output_shift,
    output logic [31:0] weight_base_record,
    output logic [15:0] weight_record_count,
    output logic [14:0] compact_bias_base_row,
    output logic [12:0] input_records,
    output logic [12:0] output_records,
    output logic [5:0] attention_dk,
    output logic [6:0] attention_dv,
    output logic [5:0] scale_numerator,
    output logic [5:0] scale_shift,
    output logic [15:0] flags
);
    localparam logic [3:0] OP_SPATIAL  = 4'd0;
    localparam logic [3:0] OP_LINEAR   = 4'd1;
    localparam logic [3:0] OP_DEPTHWISE = 4'd2;
    localparam logic [3:0] OP_ATTENTION = 4'd3;
    localparam logic [3:0] OP_GAP      = 4'd4;
    localparam logic [3:0] OP_HEAD     = 4'd5;

    localparam integer F_PROMOTE_SWAP       = 0;
    localparam integer F_SAVE_RESIDUAL_IN   = 1;
    localparam integer F_ADD_RESIDUAL       = 2;
    localparam integer F_SAVE_RESIDUAL_OUT  = 3;
    localparam integer F_PRESERVE_SOURCE    = 4;
    localparam integer F_ROUTE_Q            = 5;
    localparam integer F_ROUTE_K            = 6;
    localparam integer F_STREAM_V_CONTEXT   = 7;
    localparam integer F_ATTENTION_SCALE    = 8;
    localparam integer F_GAP                = 9;
    localparam integer F_HEAD_TOP1          = 10;

    integer local_index;
    integer block_index_i;
    integer subop_i;
    integer block_weight_base_i;
    integer op_weight_offset_i;
    integer block_bias_base_i;
    integer op_bias_offset_i;
    integer source_block_offset_i;

    always_comb begin
        descriptor_valid = 1'b1;
        op_id = {1'b0, program_index};
        source_layer_index = '0;
        op_class = OP_LINEAR;
        stage_id = 3'd3;
        block_id = '0;
        in_h = 8'd14;
        in_w = 8'd14;
        out_h = 8'd14;
        out_w = 8'd14;
        in_channels = 10'd128;
        out_channels = 10'd128;
        kernel_size = 2'd1;
        stride = 2'd1;
        padding = 2'd0;
        group_count = 6'd4;
        output_shift = 6'd2;
        weight_base_record = 32'd0;
        weight_record_count = 16'd0;
        compact_bias_base_row = 15'd0;
        input_records = 13'd784;
        output_records = 13'd784;
        attention_dk = 6'd0;
        attention_dv = 7'd0;
        scale_numerator = 6'd0;
        scale_shift = 6'd0;
        flags = 16'd0;
        local_index = 0;
        block_index_i = 0;
        subop_i = 0;
        block_weight_base_i = 0;
        op_weight_offset_i = 0;
        block_bias_base_i = 0;
        op_bias_offset_i = 0;
        source_block_offset_i = 0;

        if (program_index == 0) begin
            // idx78 Stage3 downsample: 28x28x64 -> 14x14x128.
            source_layer_index = 9'd78;
            op_class = OP_SPATIAL;
            in_h = 8'd28;
            in_w = 8'd28;
            in_channels = 10'd64;
            out_channels = 10'd128;
            kernel_size = 2'd3;
            stride = 2'd2;
            padding = 2'd1;
            group_count = 6'd18;
            weight_record_count = 16'd2304;
            input_records = 13'd1568;
            output_records = 13'd784;
            flags[F_PROMOTE_SWAP] = 1'b1;
        end else if (program_index <= 7'd60) begin
            // Six Stage3 blocks, ten descriptors per block.
            if (program_index <= 7'd10) begin
                local_index = program_index - 1;
                block_index_i = 0;
                block_weight_base_i = 2304;
                block_bias_base_i = 128;
                source_block_offset_i = 0;
            end else if (program_index <= 7'd20) begin
                local_index = program_index - 11;
                block_index_i = 1;
                block_weight_base_i = 14848;
                block_bias_base_i = 2304;
                source_block_offset_i = 40;
            end else if (program_index <= 7'd30) begin
                local_index = program_index - 21;
                block_index_i = 2;
                block_weight_base_i = 27392;
                block_bias_base_i = 4480;
                source_block_offset_i = 80;
            end else if (program_index <= 7'd40) begin
                local_index = program_index - 31;
                block_index_i = 3;
                block_weight_base_i = 39936;
                block_bias_base_i = 6656;
                source_block_offset_i = 120;
            end else if (program_index <= 7'd50) begin
                local_index = program_index - 41;
                block_index_i = 4;
                block_weight_base_i = 52480;
                block_bias_base_i = 8832;
                source_block_offset_i = 160;
            end else begin
                local_index = program_index - 51;
                block_index_i = 5;
                block_weight_base_i = 65024;
                block_bias_base_i = 11008;
                source_block_offset_i = 200;
            end
            subop_i = local_index;
            stage_id = 3'd3;
            block_id = 3'(block_index_i);

            unique case (subop_i)
                0: begin // sepconv PW1 128 -> 256
                    source_layer_index = 9'(81 + source_block_offset_i);
                    in_channels = 10'd128; out_channels = 10'd256;
                    group_count = 6'd4;
                    weight_record_count = 16'd1024;
                    input_records = 13'd784; output_records = 13'd1568;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_SAVE_RESIDUAL_IN] = 1'b1;
                end
                1: begin // sepconv K3 depthwise 256 -> 256
                    source_layer_index = 9'(84 + source_block_offset_i);
                    op_class = OP_DEPTHWISE;
                    in_channels = 10'd256; out_channels = 10'd256;
                    kernel_size = 2'd3; padding = 2'd1;
                    group_count = 6'd5;
                    weight_record_count = 16'd1280;
                    input_records = 13'd1568; output_records = 13'd1568;
                    op_weight_offset_i = 1024;
                    op_bias_offset_i = 256;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                end
                2: begin // sepconv PW2 256 -> 128 + residual
                    source_layer_index = 9'(87 + source_block_offset_i);
                    in_channels = 10'd256; out_channels = 10'd128;
                    group_count = 6'd8;
                    weight_record_count = 16'd1024;
                    input_records = 13'd1568; output_records = 13'd784;
                    op_weight_offset_i = 2304;
                    op_bias_offset_i = 512;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ADD_RESIDUAL] = 1'b1;
                    flags[F_SAVE_RESIDUAL_OUT] = 1'b1;
                end
                3: begin // Q 128 -> 128
                    source_layer_index = 9'(91 + source_block_offset_i);
                    weight_record_count = 16'd512;
                    op_weight_offset_i = 3328;
                    op_bias_offset_i = 640;
                    flags[F_PRESERVE_SOURCE] = 1'b1;
                    flags[F_ROUTE_Q] = 1'b1;
                end
                4: begin // K 128 -> 128
                    source_layer_index = 9'(94 + source_block_offset_i);
                    weight_record_count = 16'd512;
                    op_weight_offset_i = 3840;
                    op_bias_offset_i = 768;
                    flags[F_PRESERVE_SOURCE] = 1'b1;
                    flags[F_ROUTE_K] = 1'b1;
                end
                5: begin // V 128 -> 512, stream into K^T*V
                    source_layer_index = 9'(97 + source_block_offset_i);
                    in_channels = 10'd128; out_channels = 10'd512;
                    group_count = 6'd4;
                    weight_record_count = 16'd2048;
                    input_records = 13'd784; output_records = 13'd3136;
                    op_weight_offset_i = 4352;
                    op_bias_offset_i = 896;
                    flags[F_PRESERVE_SOURCE] = 1'b1;
                    flags[F_STREAM_V_CONTEXT] = 1'b1;
                end
                6: begin // K^T*V -> Q*context -> 1/2 -> spike
                    source_layer_index = 9'(104 + source_block_offset_i);
                    op_class = OP_ATTENTION;
                    in_channels = 10'd128; out_channels = 10'd512;
                    group_count = 6'd0;
                    input_records = 13'd0; output_records = 13'd3136;
                    attention_dk = 6'd16; attention_dv = 7'd64;
                    scale_numerator = 6'd32; scale_shift = 6'd6;
                    op_weight_offset_i = 6400;
                    op_bias_offset_i = 1408;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ATTENTION_SCALE] = 1'b1;
                end
                7: begin // projection 512 -> 128 + residual
                    source_layer_index = 9'(108 + source_block_offset_i);
                    in_channels = 10'd512; out_channels = 10'd128;
                    group_count = 6'd16;
                    weight_record_count = 16'd2048;
                    input_records = 13'd3136; output_records = 13'd784;
                    op_weight_offset_i = 6400;
                    op_bias_offset_i = 1408;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ADD_RESIDUAL] = 1'b1;
                    flags[F_SAVE_RESIDUAL_OUT] = 1'b1;
                end
                8: begin // MLP FC1 128 -> 512
                    source_layer_index = 9'(113 + source_block_offset_i);
                    in_channels = 10'd128; out_channels = 10'd512;
                    group_count = 6'd4;
                    weight_record_count = 16'd2048;
                    input_records = 13'd784; output_records = 13'd3136;
                    op_weight_offset_i = 8448;
                    op_bias_offset_i = 1536;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                end
                default: begin // MLP FC2 512 -> 128 + residual
                    source_layer_index = 9'(116 + source_block_offset_i);
                    in_channels = 10'd512; out_channels = 10'd128;
                    group_count = 6'd16;
                    weight_record_count = 16'd2048;
                    input_records = 13'd3136; output_records = 13'd784;
                    op_weight_offset_i = 10496;
                    op_bias_offset_i = 2048;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ADD_RESIDUAL] = 1'b1;
                    flags[F_SAVE_RESIDUAL_OUT] = 1'b1;
                end
            endcase
            weight_base_record = 32'(block_weight_base_i +
                                     op_weight_offset_i);
            compact_bias_base_row = 15'(block_bias_base_i +
                                        op_bias_offset_i);
        end else if (program_index == 7'd61) begin
            // idx321 Stage4 dense K3, 128 -> 192.
            source_layer_index = 9'd321;
            stage_id = 3'd4;
            op_class = OP_SPATIAL;
            in_channels = 10'd128; out_channels = 10'd192;
            kernel_size = 2'd3; padding = 2'd1;
            group_count = (ENABLE_WINOGRAD_F23 && winograd_layer_enable) ? 6'd48 : 6'd36;
            weight_base_record = (ENABLE_WINOGRAD_F23 && winograd_layer_enable) ? 32'd145008 : 32'd77568;
            weight_record_count = (ENABLE_WINOGRAD_F23 && winograd_layer_enable) ? 16'd9216 : 16'd6912;
            compact_bias_base_row = 15'd13184;
            input_records = 13'd784; output_records = 13'd1176;
            flags[F_PROMOTE_SWAP] = 1'b1;
        end else if (program_index <= 7'd81) begin
            // Two Stage4 blocks, ten descriptors per block.
            if (program_index <= 7'd71) begin
                local_index = program_index - 62;
                block_index_i = 0;
                block_weight_base_i = 84480;
                block_bias_base_i = 13376;
                source_block_offset_i = 0;
            end else begin
                local_index = program_index - 72;
                block_index_i = 1;
                block_weight_base_i = 111744;
                block_bias_base_i = 16640;
                source_block_offset_i = 40;
            end
            subop_i = local_index;
            stage_id = 3'd4;
            block_id = 3'(block_index_i);
            in_channels = 10'd192;
            out_channels = 10'd192;
            group_count = 6'd6;
            input_records = 13'd1176;
            output_records = 13'd1176;

            unique case (subop_i)
                0: begin // sepconv PW1 192 -> 384
                    source_layer_index = 9'(324 + source_block_offset_i);
                    out_channels = 10'd384; group_count = 6'd6;
                    weight_record_count = 16'd2304;
                    output_records = 13'd2352;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_SAVE_RESIDUAL_IN] = 1'b1;
                end
                1: begin // K3 depthwise 384 -> 384
                    source_layer_index = 9'(327 + source_block_offset_i);
                    op_class = OP_DEPTHWISE;
                    in_channels = 10'd384; out_channels = 10'd384;
                    kernel_size = 2'd3; padding = 2'd1;
                    group_count = 6'd5;
                    weight_record_count = 16'd1920;
                    input_records = 13'd2352; output_records = 13'd2352;
                    op_weight_offset_i = 2304;
                    op_bias_offset_i = 384;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                end
                2: begin // sepconv PW2 384 -> 192 + residual
                    source_layer_index = 9'(330 + source_block_offset_i);
                    in_channels = 10'd384; out_channels = 10'd192;
                    group_count = 6'd12;
                    weight_record_count = 16'd2304;
                    input_records = 13'd2352; output_records = 13'd1176;
                    op_weight_offset_i = 4224;
                    op_bias_offset_i = 768;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ADD_RESIDUAL] = 1'b1;
                    flags[F_SAVE_RESIDUAL_OUT] = 1'b1;
                end
                3: begin // Q 192 -> 192
                    source_layer_index = 9'(334 + source_block_offset_i);
                    weight_record_count = 16'd1152;
                    op_weight_offset_i = 6528;
                    op_bias_offset_i = 960;
                    flags[F_PRESERVE_SOURCE] = 1'b1;
                    flags[F_ROUTE_Q] = 1'b1;
                end
                4: begin // K 192 -> 192
                    source_layer_index = 9'(337 + source_block_offset_i);
                    weight_record_count = 16'd1152;
                    op_weight_offset_i = 7680;
                    op_bias_offset_i = 1152;
                    flags[F_PRESERVE_SOURCE] = 1'b1;
                    flags[F_ROUTE_K] = 1'b1;
                end
                5: begin // V 192 -> 768
                    source_layer_index = 9'(340 + source_block_offset_i);
                    out_channels = 10'd768;
                    weight_record_count = 16'd4608;
                    output_records = 13'd4704;
                    op_weight_offset_i = 8832;
                    op_bias_offset_i = 1344;
                    flags[F_PRESERVE_SOURCE] = 1'b1;
                    flags[F_STREAM_V_CONTEXT] = 1'b1;
                end
                6: begin // Stage4 attention scale 26/64
                    source_layer_index = 9'(347 + source_block_offset_i);
                    op_class = OP_ATTENTION;
                    in_channels = 10'd192; out_channels = 10'd768;
                    group_count = 6'd0;
                    input_records = 13'd0; output_records = 13'd4704;
                    attention_dk = 6'd24; attention_dv = 7'd96;
                    scale_numerator = 6'd26; scale_shift = 6'd6;
                    op_weight_offset_i = 13440;
                    op_bias_offset_i = 2112;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ATTENTION_SCALE] = 1'b1;
                end
                7: begin // projection 768 -> 192 + residual
                    source_layer_index = 9'(351 + source_block_offset_i);
                    in_channels = 10'd768; out_channels = 10'd192;
                    group_count = 6'd24;
                    weight_record_count = 16'd4608;
                    input_records = 13'd4704; output_records = 13'd1176;
                    op_weight_offset_i = 13440;
                    op_bias_offset_i = 2112;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ADD_RESIDUAL] = 1'b1;
                    flags[F_SAVE_RESIDUAL_OUT] = 1'b1;
                end
                8: begin // MLP FC1 192 -> 768
                    source_layer_index = 9'(356 + source_block_offset_i);
                    out_channels = 10'd768;
                    weight_record_count = 16'd4608;
                    output_records = 13'd4704;
                    op_weight_offset_i = 18048;
                    op_bias_offset_i = 2304;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                end
                default: begin // MLP FC2 768 -> 192 + residual
                    source_layer_index = 9'(359 + source_block_offset_i);
                    in_channels = 10'd768; out_channels = 10'd192;
                    group_count = 6'd24;
                    weight_record_count = 16'd4608;
                    input_records = 13'd4704; output_records = 13'd1176;
                    op_weight_offset_i = 22656;
                    op_bias_offset_i = 3072;
                    flags[F_PROMOTE_SWAP] = 1'b1;
                    flags[F_ADD_RESIDUAL] = 1'b1;
                    flags[F_SAVE_RESIDUAL_OUT] = 1'b1;
                end
            endcase
            weight_base_record = 32'(block_weight_base_i +
                                     op_weight_offset_i);
            compact_bias_base_row = 15'(block_bias_base_i +
                                        op_bias_offset_i);
        end else if (program_index == 7'd82) begin
            source_layer_index = 9'd403;
            stage_id = 3'd5;
            op_class = OP_GAP;
            in_channels = 10'd192; out_channels = 10'd192;
            group_count = 6'd0;
            weight_base_record = 32'd139008;
            compact_bias_base_row = 15'd19904;
            input_records = 13'd1176; output_records = 13'd6;
            flags[F_GAP] = 1'b1;
        end else if (program_index == 7'd83) begin
            source_layer_index = 9'd405;
            stage_id = 3'd5;
            op_class = OP_HEAD;
            in_h = 8'd1; in_w = 8'd1;
            out_h = 8'd1; out_w = 8'd1;
            in_channels = 10'd192; out_channels = 10'd1000;
            group_count = 6'd6;
            output_shift = 6'd0;
            weight_base_record = 32'd139008;
            weight_record_count = 16'd6000;
            compact_bias_base_row = 15'd19904;
            input_records = 13'd6; output_records = 13'd0;
            flags[F_HEAD_TOP1] = 1'b1;
        end else begin
            descriptor_valid = 1'b0;
            op_id = 8'hff;
            source_layer_index = '0;
            op_class = '0;
            stage_id = '0;
            block_id = '0;
            in_h = '0; in_w = '0; out_h = '0; out_w = '0;
            in_channels = '0; out_channels = '0;
            kernel_size = '0; stride = '0; padding = '0;
            group_count = '0; output_shift = '0;
            weight_base_record = '0; weight_record_count = '0;
            compact_bias_base_row = '0;
            input_records = '0; output_records = '0;
            attention_dk = '0; attention_dv = '0;
            scale_numerator = '0; scale_shift = '0;
            flags = '0;
        end
        // Exact original coefficients, packed as one nine-tap record per channel.
        if ((TF_DW_TAPS_PER_PE == 9) && descriptor_valid && (op_class == OP_DEPTHWISE)) begin
            group_count = 6'd1;
            weight_record_count = {6'd0,out_channels};
            case (program_index)
                7'd2: weight_base_record = 32'd500000;
                7'd12: weight_base_record = 32'd500256;
                7'd22: weight_base_record = 32'd500512;
                7'd32: weight_base_record = 32'd500768;
                7'd42: weight_base_record = 32'd501024;
                7'd52: weight_base_record = 32'd501280;
                7'd63: weight_base_record = 32'd501536;
                7'd73: weight_base_record = 32'd501920;
                default: descriptor_valid = 1'b0;
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_comb begin
        if (descriptor_valid && (op_class != OP_ATTENTION) &&
            (op_class != OP_GAP) &&
            (weight_record_count != out_channels * group_count))
            $error("Transformer descriptor weight count mismatch op=%0d", op_id);
        if (descriptor_valid && (op_class == OP_HEAD) &&
            (output_shift != 0))
            $error("Transformer head must use shift=0");
    end
    // synthesis translate_on
`endif

endmodule
