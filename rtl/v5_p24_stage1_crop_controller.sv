`timescale 1ns/1ps

// Reads the final C16 P24 Stage1_1 stripe frame, removes the halo rows, and
// writes the unique rows into the 112x112 Stage1 assembly buffer.
//
// Up to eight requests are in flight, which covers the frame-store latency. This controller keeps
// a matching eight-entry metadata FIFO, so request/response/assembly
// backpressure remain lossless at one record per cycle without division or
// modulo arithmetic.
module v5_p24_stage1_crop_controller #(
    parameter integer FRAME_W = 112,
    parameter integer MAX_TILE_H = 28,
    parameter integer RECORD_ADDR_W = 15,
    parameter integer LOCAL_ROW_W = 6,
    parameter integer GLOBAL_ROW_W = 7,
    parameter integer COLUMN_W = 7,
    parameter integer GLOBAL_POS_W = 14,
    parameter integer COUNT_W = 12
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic start_valid,
    output logic start_ready,
    input  logic [LOCAL_ROW_W-1:0] cfg_tile_h,
    input  logic [LOCAL_ROW_W-1:0] cfg_crop_row_start,
    input  logic [GLOBAL_ROW_W-1:0] cfg_global_row_start,
    input  logic [LOCAL_ROW_W-1:0] cfg_output_row_count,
    output logic busy,
    output logic done,
    output logic fault,

    output logic core_read_req_valid,
    input  logic core_read_req_ready,
    output logic [RECORD_ADDR_W-1:0] core_read_req_addr,
    input  logic core_read_rsp_valid,
    output logic core_read_rsp_ready,
    input  logic [RECORD_ADDR_W-1:0] core_read_rsp_addr,
    input  logic [71:0] core_read_rsp_data,

    output logic assembly_wr_valid,
    input  logic assembly_wr_ready,
    output logic [GLOBAL_POS_W-1:0] assembly_wr_global_pos,
    output logic [47:0] assembly_wr_spike48,

    output logic [63:0] crop_cycles,
    output logic [63:0] accepted_requests,
    output logic [63:0] accepted_responses
);
    logic active_q;
    logic fault_q;
    // Cropped rows are contiguous in both the local 112-wide frame and the
    // global 112-wide assembly.  Registered linear cursors remove two
    // row*112 address cones from the frame-store BRAM pins.
    logic [RECORD_ADDR_W-1:0] issue_local_addr_q;
    logic [GLOBAL_POS_W-1:0] issue_global_pos_q;
    logic [COUNT_W-1:0] issue_count_q;
    logic [COUNT_W-1:0] response_count_q;
    logic [COUNT_W-1:0] total_records_q;

    logic [RECORD_ADDR_W-1:0] metadata_local_addr_q [0:7];
    logic [GLOBAL_POS_W-1:0] metadata_global_pos_q [0:7];
    logic [2:0] metadata_rd_ptr_q;
    logic [2:0] metadata_wr_ptr_q;
    logic [3:0] metadata_count_q;
    logic metadata_valid;

    logic start_fire;
    logic req_fire;
    logic rsp_fire;
    logic metadata_push;
    logic metadata_pop;
    logic config_valid;
    integer config_total_i;

    function automatic integer row_base112(input integer row);
        row_base112 = (row << 6) + (row << 5) + (row << 4);
    endfunction

    always_comb begin
        config_total_i = row_base112(integer'(cfg_output_row_count));
        config_valid = (cfg_tile_h >= 1) &&
                       (cfg_tile_h <= MAX_TILE_H) &&
                       (cfg_output_row_count >= 1) &&
                       (cfg_crop_row_start + cfg_output_row_count <=
                        cfg_tile_h) &&
                       (cfg_global_row_start + cfg_output_row_count <= 112) &&
                       (config_total_i <= ((1 << COUNT_W) - 1));

    end

    assign start_ready = rst_n && !clear && !active_q && !fault_q &&
                         (metadata_count_q == 0);
    assign start_fire = start_valid && start_ready;
    assign busy = active_q;
    assign fault = fault_q;

    assign core_read_req_valid = active_q && !fault_q &&
                                 (issue_count_q < total_records_q) &&
                                 (metadata_count_q < 8);
    assign core_read_req_addr = issue_local_addr_q;
    assign req_fire = core_read_req_valid && core_read_req_ready;

    assign metadata_valid = (metadata_count_q != 0);
    assign assembly_wr_valid = active_q && !fault_q && metadata_valid &&
                               core_read_rsp_valid;
    assign assembly_wr_global_pos =
        metadata_global_pos_q[metadata_rd_ptr_q];
    assign assembly_wr_spike48 = core_read_rsp_data[47:0];
    assign core_read_rsp_ready = active_q && !fault_q && metadata_valid &&
                                 assembly_wr_ready;
    assign rsp_fire = core_read_rsp_valid && core_read_rsp_ready;
    assign metadata_push = req_fire;
    assign metadata_pop = rsp_fire;

    wire [RECORD_ADDR_W-1:0] issue_local_addr_inc_c =
        issue_local_addr_q + 1'b1;
    wire [GLOBAL_POS_W-1:0] issue_global_pos_inc_c =
        issue_global_pos_q + 1'b1;

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (!rst_n || clear) begin
            active_q <= 1'b0;
            fault_q <= 1'b0;
            issue_local_addr_q <= '0;
            issue_global_pos_q <= '0;
            issue_count_q <= '0;
            response_count_q <= '0;
            total_records_q <= '0;
            metadata_rd_ptr_q <= '0;
            metadata_wr_ptr_q <= '0;
            metadata_count_q <= '0;
            crop_cycles <= '0;
            accepted_requests <= '0;
            accepted_responses <= '0;
            done <= 1'b0;
        end else begin
            if (active_q)
                crop_cycles <= crop_cycles + 64'd1;

            if (start_valid && !start_ready)
                fault_q <= 1'b1;

            if (start_fire) begin
                if (!config_valid) begin
                    fault_q <= 1'b1;
                end else begin
                    active_q <= 1'b1;
                    issue_local_addr_q <= RECORD_ADDR_W'(
                        row_base112(integer'(cfg_crop_row_start)));
                    issue_global_pos_q <= GLOBAL_POS_W'(
                        row_base112(integer'(cfg_global_row_start)));
                    issue_count_q <= '0;
                    response_count_q <= '0;
                    total_records_q <= COUNT_W'(config_total_i);
                    metadata_rd_ptr_q <= '0;
                    metadata_wr_ptr_q <= '0;
                    metadata_count_q <= '0;
                    crop_cycles <= '0;
                    accepted_requests <= '0;
                    accepted_responses <= '0;
                end
            end

            if (metadata_push) begin
                metadata_local_addr_q[metadata_wr_ptr_q] <=
                    issue_local_addr_q;
                metadata_global_pos_q[metadata_wr_ptr_q] <=
                    issue_global_pos_q;
                metadata_wr_ptr_q <= metadata_wr_ptr_q + 1'b1;
                issue_count_q <= issue_count_q + 1'b1;
                accepted_requests <= accepted_requests + 64'd1;
                issue_local_addr_q <= issue_local_addr_inc_c;
                issue_global_pos_q <= issue_global_pos_inc_c;
            end
            if (metadata_pop)
                metadata_rd_ptr_q <= metadata_rd_ptr_q + 1'b1;
            unique case ({metadata_push, metadata_pop})
                2'b10: metadata_count_q <= metadata_count_q + 1'b1;
                2'b01: metadata_count_q <= metadata_count_q - 1'b1;
                default: metadata_count_q <= metadata_count_q;
            endcase

            if (rsp_fire) begin
                if (core_read_rsp_addr !=
                    metadata_local_addr_q[metadata_rd_ptr_q]) begin
                    fault_q <= 1'b1;
                    active_q <= 1'b0;
                end else begin
                    response_count_q <= response_count_q + 1'b1;
                    accepted_responses <= accepted_responses + 64'd1;
                    if (response_count_q + 1'b1 == total_records_q) begin
                        active_q <= 1'b0;
                        done <= 1'b1;
                    end
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    property p_request_hold;
        @(posedge clk) disable iff (!rst_n || clear)
        core_read_req_valid && !core_read_req_ready |=>
            core_read_req_valid && $stable(core_read_req_addr);
    endproperty
    assert property (p_request_hold);

    property p_assembly_hold;
        @(posedge clk) disable iff (!rst_n || clear)
        assembly_wr_valid && !assembly_wr_ready |=>
            assembly_wr_valid &&
            $stable({assembly_wr_global_pos, assembly_wr_spike48});
    endproperty
    assert property (p_assembly_hold);

    // synthesis translate_off
    initial begin
        if (FRAME_W != 112)
            $fatal(1,
                "v5_p24_stage1_crop_controller: FRAME_W must be 112");
        if (MAX_TILE_H != 28)
            $fatal(1,
                "v5_p24_stage1_crop_controller: MAX_TILE_H must be 28");
    end
    always_ff @(posedge clk) begin
        if (rst_n && !clear && core_read_rsp_valid && !metadata_valid)
            $fatal(1, "P24_STAGE1_CROP_RESPONSE_WITHOUT_METADATA");
        if (rst_n && !clear && (metadata_count_q > 8))
            $fatal(1, "P24_STAGE1_CROP_METADATA_FIFO_OVERFLOW");
        if (rst_n && !clear && done &&
            ((accepted_requests != total_records_q) ||
             (accepted_responses != total_records_q)))
            $fatal(1, "P24_STAGE1_CROP_COMPLETION_COUNT");
    end
    // synthesis translate_on
`endif
endmodule
