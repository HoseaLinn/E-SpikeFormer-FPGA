`timescale 1ns/1ps

// Fixed seven-stripe schedule for Stage1_1.  The five-row halo is the sum of
// K7/PW/K3/K3 receptive-field radii.  Keeping this schedule as a small ROM
// removes division and boundary arithmetic from the 100 MHz supervisor.
module v5_stage1_stripe_schedule(
    input  logic [2:0] stripe_index,
    output logic       stripe_valid,
    output logic [6:0] local_row_start,
    output logic [5:0] tile_row_count,
    output logic [5:0] crop_row_start,
    output logic [6:0] global_row_start,
    output logic [5:0] output_row_count
);
    always_comb begin
        stripe_valid = 1'b1;
        local_row_start = 7'd0;
        tile_row_count = 6'd23;
        crop_row_start = 6'd0;
        global_row_start = 7'd0;
        output_row_count = 6'd18;
        unique case (stripe_index)
            3'd0: begin
                local_row_start = 7'd0;
                tile_row_count = 6'd23;
                crop_row_start = 6'd0;
                global_row_start = 7'd0;
                output_row_count = 6'd18;
            end
            3'd1: begin
                local_row_start = 7'd13;
                tile_row_count = 6'd28;
                crop_row_start = 6'd5;
                global_row_start = 7'd18;
                output_row_count = 6'd18;
            end
            3'd2: begin
                local_row_start = 7'd31;
                tile_row_count = 6'd28;
                crop_row_start = 6'd5;
                global_row_start = 7'd36;
                output_row_count = 6'd18;
            end
            3'd3: begin
                local_row_start = 7'd49;
                tile_row_count = 6'd28;
                crop_row_start = 6'd5;
                global_row_start = 7'd54;
                output_row_count = 6'd18;
            end
            3'd4: begin
                local_row_start = 7'd67;
                tile_row_count = 6'd28;
                crop_row_start = 6'd5;
                global_row_start = 7'd72;
                output_row_count = 6'd18;
            end
            3'd5: begin
                local_row_start = 7'd85;
                tile_row_count = 6'd27;
                crop_row_start = 6'd5;
                global_row_start = 7'd90;
                output_row_count = 6'd18;
            end
            3'd6: begin
                local_row_start = 7'd103;
                tile_row_count = 6'd9;
                crop_row_start = 6'd5;
                global_row_start = 7'd108;
                output_row_count = 6'd4;
            end
            default: begin
                stripe_valid = 1'b0;
                local_row_start = '0;
                tile_row_count = '0;
                crop_row_start = '0;
                global_row_start = '0;
                output_row_count = '0;
            end
        endcase
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_comb begin
        if (stripe_valid &&
            ((local_row_start + tile_row_count) > 112))
            $fatal(1, "v5_stage1_stripe_schedule: local range overflow");
        if (stripe_valid &&
            ((crop_row_start + output_row_count) > tile_row_count))
            $fatal(1, "v5_stage1_stripe_schedule: crop range overflow");
        if (stripe_valid &&
            ((global_row_start + output_row_count) > 112))
            $fatal(1, "v5_stage1_stripe_schedule: global range overflow");
    end
    // synthesis translate_on
`endif
endmodule
