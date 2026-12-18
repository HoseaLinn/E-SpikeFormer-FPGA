`timescale 1ns/1ps

// On-chip Stage1_1 final-spike frame assembly.
//
// Stripe controllers write cropped 16-lane results directly at their global
// row-major position.  Once the frame is complete, the same Conv program can
// replay it through the synchronous load port.  Only the 16 active 3-bit
// lanes are stored; the load port zero-extends them to the shared 32-lane
// 96-bit Conv-buffer format.  This boundary deliberately has no DDR ports.
//
// Read timing is fixed at two registered stages (BRAM read plus output
// register): a request sampled on edge N produces load_valid/data/position
// immediately after edge N+1.  Back-to-back requests are supported at II=1.
module v5_stage1_spike_assembly_buffer #(
    parameter integer FRAME_H = 112,
    parameter integer FRAME_W = 112,
    parameter integer FRAME_ENTRIES = FRAME_H * FRAME_W,
    parameter integer ADDR_W = (FRAME_ENTRIES <= 1) ? 1 :
                               $clog2(FRAME_ENTRIES),
    parameter integer COUNT_W = (FRAME_ENTRIES <= 1) ? 1 :
                                $clog2(FRAME_ENTRIES + 1)
)(
    input  logic clk,
    input  logic rst_n,

    input  logic frame_clear,

    input  logic stripe_wr_valid,
    output logic stripe_wr_ready,
    input  logic [ADDR_W-1:0] stripe_wr_global_pos,
    input  logic [47:0] stripe_wr_spike48,

    output logic [COUNT_W-1:0] stored_entries,
    output logic frame_complete,

    input  logic load_rd_en,
    input  logic [ADDR_W-1:0] load_rd_global_pos,
    output logic load_valid,
    output logic [ADDR_W-1:0] load_global_pos,
    output logic [95:0] load_data96
);
    (* ram_style = "block", rw_addr_collision = "no" *)
    logic [47:0] spike_mem [0:FRAME_ENTRIES-1];

    logic [47:0] spike_mem_q;
    logic [47:0] load_spike_q;
    logic [1:0] load_valid_pipe;
    logic [ADDR_W-1:0] load_addr_pipe [0:1];
    logic load_addr_in_range;
    logic load_request_accepted;

    assign stripe_wr_ready = !frame_clear && !frame_complete &&
                             (stripe_wr_global_pos < FRAME_ENTRIES);
    assign load_addr_in_range = (load_rd_global_pos < FRAME_ENTRIES);
    assign load_request_accepted = rst_n && !frame_clear && frame_complete &&
                                   load_rd_en && load_addr_in_range;
    assign load_valid = load_valid_pipe[1];
    assign load_global_pos = load_addr_pipe[1];
    assign load_data96 = {48'd0, load_spike_q};

    // A reset never clears the inferred BRAM contents.  stored_entries and
    // frame_complete are the ownership contract that makes stale words
    // inaccessible to a correct controller.
    always_ff @(posedge clk) begin
        if (rst_n && stripe_wr_valid && stripe_wr_ready)
            spike_mem[stripe_wr_global_pos] <= stripe_wr_spike48;

        if (load_request_accepted)
            spike_mem_q <= spike_mem[load_rd_global_pos];
        load_spike_q <= spike_mem_q;

        if (!rst_n) begin
            stored_entries <= '0;
            frame_complete <= 1'b0;
            load_valid_pipe <= '0;
            load_addr_pipe[0] <= '0;
            load_addr_pipe[1] <= '0;
            spike_mem_q <= '0;
            load_spike_q <= '0;
        end else begin
            load_valid_pipe[0] <= load_request_accepted;
            load_valid_pipe[1] <= load_valid_pipe[0];
            if (load_request_accepted)
                load_addr_pipe[0] <= load_rd_global_pos;
            load_addr_pipe[1] <= load_addr_pipe[0];

            if (frame_clear) begin
                stored_entries <= '0;
                frame_complete <= 1'b0;
                load_valid_pipe <= '0;
            end else if (stripe_wr_valid && stripe_wr_ready) begin
                stored_entries <= stored_entries + COUNT_W'(1);
                if (stored_entries == COUNT_W'(FRAME_ENTRIES - 1))
                    frame_complete <= 1'b1;
            end
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    initial begin
        if ((FRAME_H < 1) || (FRAME_W < 1) || (FRAME_ENTRIES < 1))
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: frame geometry must be positive");
        if (FRAME_ENTRIES != FRAME_H * FRAME_W)
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: FRAME_ENTRIES must equal FRAME_H*FRAME_W");
        if ((64'd1 << ADDR_W) < FRAME_ENTRIES)
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: ADDR_W cannot address the complete frame");
    end

    always_ff @(posedge clk) begin
        if (rst_n && stripe_wr_valid &&
            (stripe_wr_global_pos >= FRAME_ENTRIES))
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: stripe write address out of range pos=%0d entries=%0d",
                   stripe_wr_global_pos, FRAME_ENTRIES);
        if (rst_n && load_rd_en &&
            (load_rd_global_pos >= FRAME_ENTRIES))
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: load read address out of range pos=%0d entries=%0d",
                   load_rd_global_pos, FRAME_ENTRIES);
        if (rst_n && load_rd_en && !frame_complete)
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: load read before frame completion");
        if (rst_n && stripe_wr_valid && frame_complete)
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: write attempted after frame completion");
        if (rst_n && frame_clear && stripe_wr_valid)
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: frame_clear conflicts with stripe write");
        if (rst_n && frame_clear && load_rd_en)
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: frame_clear conflicts with load read");
        if (rst_n && stripe_wr_valid && stripe_wr_ready && load_rd_en &&
            load_addr_in_range &&
            (stripe_wr_global_pos == load_rd_global_pos))
            $fatal(1,
                   "v5_stage1_spike_assembly_buffer: same-address read/write collision pos=%0d",
                   stripe_wr_global_pos);
    end
    // synthesis translate_on
`endif

endmodule
