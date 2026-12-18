`timescale 1ns/1ps

// Compact Stage2 -> Stage3 activation provider.
//
// The frozen idx0 Transformer descriptor is 28x28x64 -> 14x14x128, K3,
// stride 2, padding 1.  Keeping this frame in the normal 14x14x768 resident
// store would either overflow its spatial index or multiply that store by
// four.  This bounded ingress instead retains exactly 784 * 2 packed
// 32-channel records and supplies one ordered activation group per clock.
//
// Request mapping is fixed and multiplier/divider free:
//   group[4:1] = K3 tap 0..8, group[0] = C64 record 0/1
//   position   = output row-major 0..195
//   input      = (2*out_row-1 + kh, 2*out_col-1 + kw)
// Padding produces a zero/invalid activation response without a memory read.
// There is no AXI or DDR port on this module.
module v5_p24_stage3_downsample_activation_provider #(
    parameter integer LANES = 32,
    parameter integer POS_W = 8,
    parameter integer GROUP_W = 5,
    parameter integer RECORDS = 1568,
    parameter integer RECORD_ADDR_W = 11,
    parameter integer FIFO_DEPTH = 4,
    parameter integer FIFO_PTR_W = $clog2(FIFO_DEPTH),
    parameter integer FIFO_COUNT_W = $clog2(FIFO_DEPTH + 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    // Sequential whole-frame preload.  The address echo makes a skipped or
    // duplicated Stage2 handoff record a hard protocol fault.
    input  logic preload_valid,
    output logic preload_ready,
    input  logic [RECORD_ADDR_W-1:0] preload_addr,
    input  logic [LANES*3-1:0] preload_data,
    input  logic preload_last,
    output logic preload_done,
    output logic frame_ready,

    // A published Stage2 frame remains resident across one or more provider
    // runs.  Its owner may return the lease only after every request and
    // response obligation has drained.  valid may be asserted early and held;
    // ready is deliberately a strict quiescence certificate.
    input  logic frame_release_valid,
    output logic frame_release_ready,

    input  logic cfg_valid,
    output logic cfg_ready,
    output logic busy,
    output logic done,
    output logic fault,

    input  logic req_valid,
    output logic req_ready,
    input  logic [POS_W-1:0] req_position,
    input  logic [GROUP_W-1:0] req_group,

    output logic rsp_valid,
    input  logic rsp_ready,
    output logic [POS_W-1:0] rsp_position,
    output logic [GROUP_W-1:0] rsp_group,
    output logic [LANES*3-1:0] activation_rsp_spike,
    output logic [LANES-1:0] activation_rsp_lane_valid,
    output logic [24*2*3-1:0] activation_rsp_dw_spike,
    output logic [24*LANES-1:0] activation_rsp_pe_lane_valid,

    output logic [63:0] accepted_requests,
    output logic [63:0] retired_responses,
    output logic [63:0] physical_reads,
    output logic [63:0] padding_responses,
    output logic [63:0] request_backpressure_cycles,
    output logic [63:0] response_backpressure_cycles,
    output logic [63:0] run_cycles
);
    localparam integer POSITIONS = 196;
    localparam integer GROUPS = 18;

    (* ram_style = "block" *) logic [LANES*3-1:0]
        frame_mem [0:RECORDS-1];

    logic frame_ready_q;
    logic fault_q;
    logic running_q;
    logic [RECORD_ADDR_W:0] preload_count_q;
    logic frame_release_requested_c;
    logic lifecycle_double_valid;
    logic frame_release_fire;

    logic [POS_W-1:0] expected_position_q;
    logic [GROUP_W-1:0] expected_group_q;
    logic [3:0] output_row_q;
    logic [3:0] output_col_q;

    logic signed [5:0] mapped_input_row;
    logic signed [5:0] mapped_input_col;
    logic [1:0] mapped_kh;
    logic [1:0] mapped_kw;
    logic mapped_spatial_valid;
    logic [RECORD_ADDR_W-1:0] mapped_record_addr;
    logic signed [11:0] mapped_pixel;

    logic req_fire;
    logic rsp_fire;
    logic read_pipe_valid_q;
    logic read_pipe_need_data_q;
    logic [POS_W-1:0] read_pipe_position_q;
    logic [GROUP_W-1:0] read_pipe_group_q;
    logic [LANES*3-1:0] read_data_q;

    logic [POS_W-1:0] fifo_position [0:FIFO_DEPTH-1];
    logic [GROUP_W-1:0] fifo_group [0:FIFO_DEPTH-1];
    logic [LANES*3-1:0] fifo_spike [0:FIFO_DEPTH-1];
    logic [LANES-1:0] fifo_lane_valid [0:FIFO_DEPTH-1];
    logic [FIFO_PTR_W-1:0] fifo_wr_ptr_q;
    logic [FIFO_PTR_W-1:0] fifo_rd_ptr_q;
    logic [FIFO_COUNT_W-1:0] fifo_count_q;
    logic fifo_push;
    logic fifo_pop;
    logic response_credit;

    function automatic [FIFO_PTR_W-1:0] next_ptr(
        input logic [FIFO_PTR_W-1:0] ptr
    );
        begin
            if (ptr == FIFO_PTR_W'(FIFO_DEPTH - 1))
                next_ptr = '0;
            else
                next_ptr = ptr + 1'b1;
        end
    endfunction

    always_comb begin
        // tap = group >> 1.  Explicit cases avoid a divider/modulo in the
        // address path and make the legal group range self-documenting.
        mapped_kh = 2'd0;
        mapped_kw = 2'd0;
        unique case (expected_group_q[4:1])
            4'd0: begin mapped_kh = 2'd0; mapped_kw = 2'd0; end
            4'd1: begin mapped_kh = 2'd0; mapped_kw = 2'd1; end
            4'd2: begin mapped_kh = 2'd0; mapped_kw = 2'd2; end
            4'd3: begin mapped_kh = 2'd1; mapped_kw = 2'd0; end
            4'd4: begin mapped_kh = 2'd1; mapped_kw = 2'd1; end
            4'd5: begin mapped_kh = 2'd1; mapped_kw = 2'd2; end
            4'd6: begin mapped_kh = 2'd2; mapped_kw = 2'd0; end
            4'd7: begin mapped_kh = 2'd2; mapped_kw = 2'd1; end
            default: begin mapped_kh = 2'd2; mapped_kw = 2'd2; end
        endcase

        mapped_input_row = $signed({1'b0, output_row_q, 1'b0}) - 6'sd1 +
                           $signed({4'd0, mapped_kh});
        mapped_input_col = $signed({1'b0, output_col_q, 1'b0}) - 6'sd1 +
                           $signed({4'd0, mapped_kw});
        mapped_spatial_valid = (mapped_input_row >= 0) &&
            (mapped_input_row < 6'sd28) && (mapped_input_col >= 0) &&
            (mapped_input_col < 6'sd28);

        // row*28 = row*32 - row*4; two C64 records per pixel.
        mapped_pixel = ($signed(mapped_input_row) <<< 5) -
                       ($signed(mapped_input_row) <<< 2) +
                       $signed(mapped_input_col);
        mapped_record_addr = RECORD_ADDR_W'(
            ($signed(mapped_pixel) <<< 1) +
            $signed({11'd0, expected_group_q[0]}));
    end

    assign fault = fault_q;
    assign frame_ready = frame_ready_q;
    assign busy = running_q || read_pipe_valid_q || (fifo_count_q != 0);
    // Configuration and frame release are mutually exclusive ownership
    // transitions.  Neither side may win an ambiguous same-cycle request.
    // Exact decoding also keeps legacy named-port instances safe while the
    // new release input is being integrated at their parent boundary: an
    // omitted/X/Z release cannot poison cfg_ready.
    always_comb begin
        frame_release_requested_c = 1'b0;
        case (frame_release_valid)
            1'b1: frame_release_requested_c = 1'b1;
            default: frame_release_requested_c = 1'b0;
        endcase
    end
    assign lifecycle_double_valid = cfg_valid &&
        frame_release_requested_c;
    assign frame_release_ready = rst_n && !clear && frame_ready_q &&
        !fault_q && !running_q && !read_pipe_valid_q &&
        (fifo_count_q == 0) && !cfg_valid;
    assign frame_release_fire = frame_release_requested_c &&
        frame_release_ready;
    assign cfg_ready = rst_n && !clear && frame_ready_q && !fault_q &&
                       !running_q && !read_pipe_valid_q &&
                       (fifo_count_q == 0) &&
                       !frame_release_requested_c;
    assign preload_ready = rst_n && !clear && !fault_q && !running_q &&
                           !read_pipe_valid_q && (fifo_count_q == 0) &&
                           !frame_ready_q &&
                           (preload_addr == RECORD_ADDR_W'(preload_count_q));

    assign rsp_valid = (fifo_count_q != 0);
    assign rsp_position = fifo_position[fifo_rd_ptr_q];
    assign rsp_group = fifo_group[fifo_rd_ptr_q];
    assign activation_rsp_spike = fifo_spike[fifo_rd_ptr_q];
    assign activation_rsp_lane_valid = fifo_lane_valid[fifo_rd_ptr_q];
    assign activation_rsp_dw_spike = '0;
    assign activation_rsp_pe_lane_valid = '0;
    assign rsp_fire = rsp_valid && rsp_ready;
    assign fifo_pop = rsp_fire;

    // Registered occupancy credit severs the combinational rsp_ready ->
    // req_ready return path across the shared fabric while sustaining II=1
    // (steady-state occupancy is 1 + 1 = 2 < FIFO_DEPTH=4).
    assign response_credit =
        ({1'b0, fifo_count_q} + read_pipe_valid_q) < FIFO_DEPTH;
    assign req_ready = rst_n && !clear && running_q && !fault_q &&
                       response_credit &&
                       (req_position == expected_position_q) &&
                       (req_group == expected_group_q);
    assign req_fire = req_valid && req_ready;
    assign fifo_push = read_pipe_valid_q;

    always_ff @(posedge clk) begin
        done <= 1'b0;
        preload_done <= 1'b0;

        if (!rst_n || clear) begin
            frame_ready_q <= 1'b0;
            fault_q <= 1'b0;
            running_q <= 1'b0;
            preload_count_q <= '0;
            expected_position_q <= '0;
            expected_group_q <= '0;
            output_row_q <= '0;
            output_col_q <= '0;
            read_pipe_valid_q <= 1'b0;
            read_pipe_need_data_q <= 1'b0;
            read_pipe_position_q <= '0;
            read_pipe_group_q <= '0;
            read_data_q <= '0;
            fifo_wr_ptr_q <= '0;
            fifo_rd_ptr_q <= '0;
            fifo_count_q <= '0;
            accepted_requests <= '0;
            retired_responses <= '0;
            physical_reads <= '0;
            padding_responses <= '0;
            request_backpressure_cycles <= '0;
            response_backpressure_cycles <= '0;
            run_cycles <= '0;
        end else begin
            // A simultaneous run acquisition and lease return is ambiguous.
            // Fail closed: both ready signals are low combinationally and the
            // sticky fault prevents either transition from taking effect.
            if (lifecycle_double_valid)
                fault_q <= 1'b1;

            if (frame_release_fire) begin
                frame_ready_q <= 1'b0;
                preload_count_q <= '0;
            end

            if (preload_valid) begin
                if (!preload_ready ||
                    (preload_last !=
                     (preload_count_q == RECORDS - 1))) begin
                    fault_q <= 1'b1;
                end else begin
                    frame_mem[preload_addr] <= preload_data;
                    preload_count_q <= preload_count_q + 1'b1;
                    if (preload_last) begin
                        frame_ready_q <= 1'b1;
                        preload_done <= 1'b1;
                    end
                end
            end

            if (cfg_valid) begin
                if (!cfg_ready) begin
                    fault_q <= 1'b1;
                end else begin
                    running_q <= 1'b1;
                    expected_position_q <= '0;
                    expected_group_q <= '0;
                    output_row_q <= '0;
                    output_col_q <= '0;
                    read_pipe_valid_q <= 1'b0;
                    fifo_wr_ptr_q <= '0;
                    fifo_rd_ptr_q <= '0;
                    fifo_count_q <= '0;
                    accepted_requests <= '0;
                    retired_responses <= '0;
                    physical_reads <= '0;
                    padding_responses <= '0;
                    request_backpressure_cycles <= '0;
                    response_backpressure_cycles <= '0;
                    run_cycles <= '0;
                end
            end

            if (running_q)
                run_cycles <= run_cycles + 64'd1;
            if (req_valid && running_q && !req_ready)
                request_backpressure_cycles <=
                    request_backpressure_cycles + 64'd1;
            if (req_valid && running_q &&
                ((req_position != expected_position_q) ||
                 (req_group != expected_group_q))) begin
                fault_q <= 1'b1;
                running_q <= 1'b0;
            end
            if (rsp_valid && !rsp_ready)
                response_backpressure_cycles <=
                    response_backpressure_cycles + 64'd1;

            // BRAM read and one-cycle request metadata pipeline.
            read_pipe_valid_q <= req_fire;
            if (req_fire) begin
                read_pipe_need_data_q <= mapped_spatial_valid;
                read_pipe_position_q <= req_position;
                read_pipe_group_q <= req_group;
                accepted_requests <= accepted_requests + 64'd1;
                if (mapped_spatial_valid) begin
                    if (mapped_record_addr >= RECORDS) begin
                        fault_q <= 1'b1;
                        running_q <= 1'b0;
                        read_pipe_valid_q <= 1'b0;
                    end else begin
                        read_data_q <= frame_mem[mapped_record_addr];
                        physical_reads <= physical_reads + 64'd1;
                    end
                end else begin
                    read_data_q <= '0;
                    padding_responses <= padding_responses + 64'd1;
                end

                if (expected_group_q == GROUPS - 1) begin
                    expected_group_q <= '0;
                    if (expected_position_q == POSITIONS - 1) begin
                        expected_position_q <= expected_position_q;
                    end else begin
                        expected_position_q <= expected_position_q + 1'b1;
                        if (output_col_q == 4'd13) begin
                            output_col_q <= '0;
                            output_row_q <= output_row_q + 1'b1;
                        end else begin
                            output_col_q <= output_col_q + 1'b1;
                        end
                    end
                end else begin
                    expected_group_q <= expected_group_q + 1'b1;
                end
            end

            if (fifo_push) begin
                fifo_position[fifo_wr_ptr_q] <= read_pipe_position_q;
                fifo_group[fifo_wr_ptr_q] <= read_pipe_group_q;
                fifo_spike[fifo_wr_ptr_q] <=
                    read_pipe_need_data_q ? read_data_q : '0;
                fifo_lane_valid[fifo_wr_ptr_q] <=
                    read_pipe_need_data_q ? {LANES{1'b1}} : '0;
                fifo_wr_ptr_q <= next_ptr(fifo_wr_ptr_q);
            end
            if (fifo_pop) begin
                fifo_rd_ptr_q <= next_ptr(fifo_rd_ptr_q);
                retired_responses <= retired_responses + 64'd1;
                if ((rsp_position == POSITIONS - 1) &&
                    (rsp_group == GROUPS - 1)) begin
                    running_q <= 1'b0;
                    done <= 1'b1;
                end
            end
            unique case ({fifo_push, fifo_pop})
                2'b10: fifo_count_q <= fifo_count_q + 1'b1;
                2'b01: fifo_count_q <= fifo_count_q - 1'b1;
                default: fifo_count_q <= fifo_count_q;
            endcase
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic stalled_q;
    logic [POS_W+GROUP_W+LANES*3+LANES-1:0] held_rsp_q;
    initial begin
        if ((LANES != 32) || (POS_W < 8) || (GROUP_W < 5) ||
            (RECORDS != 1568) || (FIFO_DEPTH < 3))
            $fatal(1, "P24_STAGE3_INGRESS_STATIC_CONTRACT");
    end
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stalled_q <= 1'b0;
            held_rsp_q <= '0;
        end else begin
            if (req_valid && running_q &&
                ((req_position != expected_position_q) ||
                 (req_group != expected_group_q)))
                $fatal(1, "P24_STAGE3_INGRESS_REQUEST_ORDER");
            if (req_fire && mapped_spatial_valid &&
                (mapped_record_addr >= RECORDS))
                $fatal(1, "P24_STAGE3_INGRESS_READ_BOUND");
            if (fifo_push && (fifo_count_q == FIFO_DEPTH) && !fifo_pop)
                $fatal(1, "P24_STAGE3_INGRESS_FIFO_OVERFLOW");
            if (rsp_fire && (fifo_count_q == 0))
                $fatal(1, "P24_STAGE3_INGRESS_FIFO_UNDERFLOW");
            if (lifecycle_double_valid &&
                (cfg_ready || frame_release_ready))
                $fatal(1, "P24_STAGE3_INGRESS_LIFECYCLE_DOUBLE_VALID");
            if (frame_release_fire &&
                (running_q || read_pipe_valid_q || (fifo_count_q != 0)))
                $fatal(1, "P24_STAGE3_INGRESS_RELEASE_BEFORE_QUIESCENCE");
            if (stalled_q &&
                ({rsp_position, rsp_group, activation_rsp_spike,
                  activation_rsp_lane_valid} !== held_rsp_q))
                $fatal(1, "P24_STAGE3_INGRESS_STALL_UNSTABLE");
            stalled_q <= rsp_valid && !rsp_ready;
            if (rsp_valid && !rsp_ready)
                held_rsp_q <= {rsp_position, rsp_group,
                               activation_rsp_spike,
                               activation_rsp_lane_valid};
        end
    end
    // synthesis translate_on
`endif
endmodule
