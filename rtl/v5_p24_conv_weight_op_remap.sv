`timescale 1ns/1ps

// Production request adapter between the reusable P24 Conv core and the
// frozen 22-operator compact weight payload.
//
// The Conv core executes each Stage1_1 stripe from descriptor slots 0..4,
// while those operators occupy payload entries 17..21.  Stage1_2/Stage2 uses
// descriptor and payload entries 0..16 directly.  A one-entry elastic stage
// snapshots both the selected mode and all request sidebands at acceptance,
// so a production phase change cannot corrupt a request stalled downstream.
//
// An out-of-range execution operator is consumed locally, never presented to
// the compact AXI service, and raises sticky fault until reset or clear.
module v5_p24_conv_weight_op_remap #(
    parameter integer OP_W = 5,
    parameter integer OUTPUT_W = 9,
    parameter integer OUTPUT_COUNT_W = 5,
    parameter integer GROUP_COUNT_W = 8,
    parameter integer TILE_TAG_W = 16
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic stripe_mode,

    input  logic core_request_valid,
    output logic core_request_ready,
    input  logic [OP_W-1:0] core_request_op,
    input  logic [4:0] core_request_tile,
    input  logic [OUTPUT_W-1:0] core_request_output_base,
    input  logic [OUTPUT_COUNT_W-1:0] core_request_output_count,
    input  logic [GROUP_COUNT_W-1:0] core_request_group_count,
    input  logic [TILE_TAG_W-1:0] core_request_tag,

    output logic service_request_valid,
    input  logic service_request_ready,
    output logic [OP_W-1:0] service_request_op,
    output logic [4:0] service_request_tile,
    output logic [OUTPUT_W-1:0] service_request_output_base,
    output logic [OUTPUT_COUNT_W-1:0]
        service_request_output_count,
    output logic [GROUP_COUNT_W-1:0] service_request_group_count,
    output logic [TILE_TAG_W-1:0] service_request_tag,

    output logic fault
);
    localparam logic [OP_W-1:0] STRIPE_EXECUTION_MAX = OP_W'(4);
    localparam logic [OP_W-1:0] STRIPE_PAYLOAD_BASE = OP_W'(17);
    localparam logic [OP_W-1:0] NORMAL_EXECUTION_MAX = OP_W'(16);

    logic input_legal;
    logic [OP_W-1:0] input_payload_op;
    logic slot_valid_q;
    logic fault_q;
    logic slot_ready;

    logic [OP_W-1:0] payload_op_q;
    logic [4:0] tile_q;
    logic [OUTPUT_W-1:0] output_base_q;
    logic [OUTPUT_COUNT_W-1:0] output_count_q;
    logic [GROUP_COUNT_W-1:0] group_count_q;
    logic [TILE_TAG_W-1:0] tag_q;

    always_comb begin
        input_legal = 1'b0;
        input_payload_op = '0;
        unique case (stripe_mode)
            1'b0: begin
                input_legal =
                    (core_request_op <= NORMAL_EXECUTION_MAX);
                input_payload_op = core_request_op;
            end
            1'b1: begin
                input_legal =
                    (core_request_op <= STRIPE_EXECUTION_MAX);
                input_payload_op =
                    core_request_op + STRIPE_PAYLOAD_BASE;
            end
            default: begin
                input_legal = 1'b0;
                input_payload_op = '0;
            end
        endcase
    end

    assign slot_ready = !slot_valid_q || service_request_ready;
    assign core_request_ready = rst_n && !clear && !fault_q && slot_ready;

    assign service_request_valid =
        rst_n && !clear && !fault_q && slot_valid_q;
    assign service_request_op = payload_op_q;
    assign service_request_tile = tile_q;
    assign service_request_output_base = output_base_q;
    assign service_request_output_count = output_count_q;
    assign service_request_group_count = group_count_q;
    assign service_request_tag = tag_q;
    assign fault = fault_q;

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            slot_valid_q <= 1'b0;
            fault_q <= 1'b0;
            payload_op_q <= '0;
            tile_q <= '0;
            output_base_q <= '0;
            output_count_q <= '0;
            group_count_q <= '0;
            tag_q <= '0;
        end else begin
            if (service_request_valid && service_request_ready)
                slot_valid_q <= 1'b0;

            if (core_request_valid && core_request_ready) begin
                if (input_legal) begin
                    slot_valid_q <= 1'b1;
                    payload_op_q <= input_payload_op;
                    tile_q <= core_request_tile;
                    output_base_q <= core_request_output_base;
                    output_count_q <= core_request_output_count;
                    group_count_q <= core_request_group_count;
                    tag_q <= core_request_tag;
                end else begin
                    slot_valid_q <= 1'b0;
                    fault_q <= 1'b1;
                end
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    property p_service_hold;
        @(posedge clk) disable iff (!rst_n || clear)
        service_request_valid && !service_request_ready |=>
            service_request_valid &&
            $stable({service_request_op, service_request_tile,
                     service_request_output_base,
                     service_request_output_count,
                     service_request_group_count, service_request_tag});
    endproperty
    assert property (p_service_hold);

    property p_fault_sticky;
        @(posedge clk) disable iff (!rst_n || clear)
        fault |=> fault;
    endproperty
    assert property (p_fault_sticky);

    property p_fault_blocks_requests;
        @(posedge clk) disable iff (!rst_n || clear)
        fault |-> (!core_request_ready && !service_request_valid);
    endproperty
    assert property (p_fault_blocks_requests);
`endif
endmodule
