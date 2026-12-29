`timescale 1ns/1ps

// Synthesis-only LUT1 locality anchor. Simulation uses a transparent
// behavioral assignment, while Vivado receives explicitly preserved physical
// drivers so identical response-capture enables cannot be merged back into
// one device-wide CE net.
module v5_p24_local_ce_buffer (
    input  logic in_enable,
    output logic out_enable
);
`ifdef SYNTHESIS
    (* DONT_TOUCH = "true" *)
    LUT1 #(.INIT(2'h2)) u_local_lut1 (
        .I0(in_enable),
        .O(out_enable)
    );
`else
    assign out_enable = in_enable;
`endif
endmodule

// One same-edge row token FF.  Hardware deliberately uses D only: successful
// owner cleanup is already quiescent, so putting cleanup/clear on the reset
// pin would rebuild a long control path into every physical row.  INIT plus
// the naturally-low request during reset provide the required cold state.
module v5_p24_local_token_ff (
    input  logic clk,
    input  logic rst_n,
    input  logic d,
    output logic q
);
`ifdef SYNTHESIS
    (* DONT_TOUCH = "true" *)
    FDRE #(.INIT(1'b0)) u_local_ff (
        .C(clk),
        .CE(1'b1),
        .D(d),
        .Q(q),
        .R(1'b0)
    );
`else
    always_ff @(posedge clk) begin
        if (!rst_n)
            q <= 1'b0;
        else
            q <= d;
    end
`endif
endmodule

// One 64-bit stripe of the compact 320-bit next-tile record store.
module v5_p24_compact_weight_stripe_bram #(
    parameter integer DEPTH = 1728,
    parameter integer ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [63:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [63:0] rd_data_q
);
    // The copy pipeline owns the validity token, so an idle BRAM read is
    // unreachable data.  Keeping the synchronous read port permanently
    // enabled removes copy_active/rd_en from every physical RAM EN pin while
    // preserving the original one-cycle read latency and write schedule.
    generate
        if (DEPTH > 512 && DEPTH <= 576) begin : g_refill_tail
            // Six 96-group rows require 576 records per cluster. Keep each
            // stripe at one RAMB36 instead of rounding 576x64 to two blocks.
            // The extra (at most 64) words use one distributed-RAM level.
            localparam integer TAIL_DEPTH = DEPTH - 512;
            localparam integer TAIL_ADDR_W =
                (TAIL_DEPTH <= 1) ? 1 : $clog2(TAIL_DEPTH);
            (* ram_style = "block", ram_decomp = "area" *)
            logic [63:0] head [0:511];
            (* ram_style = "distributed" *)
            logic [63:0] tail [0:TAIL_DEPTH-1];
            logic [63:0] head_data_q, tail_data_q;
            logic tail_select_q;
            always_ff @(posedge clk) begin
                if (wr_en && !wr_addr[9])
                    head[wr_addr[8:0]] <= wr_data;
                if (wr_en && wr_addr[9])
                    tail[wr_addr[TAIL_ADDR_W-1:0]] <= wr_data;
                if (rd_en) begin
                    head_data_q <= head[rd_addr[8:0]];
                    tail_data_q <= tail[rd_addr[TAIL_ADDR_W-1:0]];
                    tail_select_q <= rd_addr[9];
                end
            end
            // Both data paths and the select describe the same read edge;
            // this mux adds no cycle and preserves the read-first contract.
            assign rd_data_q = tail_select_q ? tail_data_q : head_data_q;
        end else begin : g_original_geometry
            (* ram_style = "block", ram_decomp = "area" *)
            logic [63:0] memory [0:DEPTH-1];
            always_ff @(posedge clk) begin
                if (wr_en)
                    memory[wr_addr] <= wr_data;
                if (rd_en)
                    rd_data_q <= memory[rd_addr];
            end
        end
    endgenerate

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && wr_en && rd_en && (wr_addr == rd_addr))
            $fatal(1, "P24_COMPACT_STRIPE_READ_WRITE_CONFLICT");
    end
    // synthesis translate_on
`endif
endmodule


// A narrow slice of one active row.  Write control/address remain local to
// each slice, while replay uses the one group-address register in its parent
// row.  The row address drives eight asynchronous LUTRAM reads whose 40-bit
// response registers remain beside their memories.  This keeps both the
// request fanout and response data paths physically local.
module v5_p24_compact_active_weight_slice_lutram_reference #(
    parameter integer SLICE_W = 40,
    parameter integer MAX_GROUPS = 72,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic wr_en,
    input  logic [GROUP_ADDR_W-1:0] wr_group,
    input  logic [SLICE_W-1:0] wr_data,
    input  logic [GROUP_ADDR_W-1:0] rd_group,
    input  logic response_capture_en,
    output logic [SLICE_W-1:0] rd_data_q
);
    (* ram_style = "distributed", ram_decomp = "area" *)
    logic [SLICE_W-1:0] memory [0:MAX_GROUPS-1];
    // Write registers remain once per narrow LUTRAM slice.  Replay address
    // capture is intentionally performed only once in the parent row.
    (* keep = "true", max_fanout = 64, shreg_extract = "no" *)
    logic wr_en_q;
    (* keep = "true", max_fanout = 64, shreg_extract = "no" *)
    logic [GROUP_ADDR_W-1:0] wr_group_q;
    // The write token is a D-only physical FF.  A row clear already makes the
    // active tile unreachable and wr_en is low during cleanup, so reset/clear
    // must not be routed to every distributed-RAM address register.
    v5_p24_local_token_ff u_write_token_ff (
        .clk(clk),
        .rst_n(rst_n),
        .d(wr_en),
        .q(wr_en_q)
    );

    always_ff @(posedge clk) begin
        if (wr_en)
            wr_group_q <= wr_group;

        // Active contents are invalid whenever reset/clear is asserted.  A
        // final already-pipelined write on that edge is harmless and avoids
        // routing reset/clear to every LUTRAM write-enable primitive.
        if (wr_en_q)
            memory[wr_group_q] <= wr_data;
    end

    // Payload deliberately has neither reset nor clock enable.  The parent
    // fixed-latency response token is the sole validity state, so sampling the
    // asynchronous LUTRAM output every clock removes the row-wide response CE
    // without changing which samples are architecturally reachable.
    always_ff @(posedge clk) begin
        rd_data_q <= memory[rd_group];
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && wr_en_q && response_capture_en && (wr_group_q == rd_group))
            $fatal(1, "P24_COMPACT_ACTIVE_SLICE_READ_WRITE_CONFLICT");
    end
    // synthesis translate_on
`endif
endmodule


// One row of the unique active P24 tile.  Copy and replay are boundary
// separated, so the 72x320 store remains a single-port distributed RAM.
module v5_p24_compact_active_row_lutram #(
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer MAX_GROUPS = 72,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic wr_en,
    input  logic [GROUP_ADDR_W-1:0] wr_group,
    input  logic [LANES*BW_W-1:0] wr_weight,
    input  logic wr_bias_en,
    input  logic signed [BW_BIAS-1:0] wr_bias,
    input  logic rd_en,
    input  logic [GROUP_ADDR_W-1:0] rd_group,
    input  logic rd_mask,
    input  logic response_capture_en,
    output logic [LANES*BW_W-1:0] rd_weight_q,
    output logic signed [BW_BIAS-1:0] rd_bias_q,
    output logic rd_mask_q
);
    localparam integer WEIGHT_W = LANES * BW_W;
    localparam integer WEIGHT_SLICES = 8;
    localparam integer WEIGHT_SLICE_W = WEIGHT_W / WEIGHT_SLICES;

    logic signed [BW_BIAS-1:0] bias_q;
    logic wr_bias_en_q;
    logic replay_issue_local;
    // Replicate the replay address beside each 40-bit LUTRAM slice.  A
    // single row-wide address otherwise expands into hundreds of RAM address
    // pins after mapping and becomes a routing, rather than logic, path.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 16, shreg_extract = "no" *)
    logic [GROUP_ADDR_W-1:0]
        replay_group_slice_q [0:WEIGHT_SLICES-1] = '{default: '0};
    logic signed [BW_BIAS-1:0] bias_read_q;
    logic mask_read_q;
    logic [WEIGHT_SLICE_W-1:0] slice_read_data [0:WEIGHT_SLICES-1];

    initial begin
        if ((WEIGHT_W % WEIGHT_SLICES) != 0)
            $error("P24 active row width must divide into eight slices");
    end

    // The global replay handshake terminates at one preserved LUT1 per row.
    // Its local output advances only this row's eight address replicas plus
    // the bias/mask first stage.  rd_en is the validity token and clear is
    // the local reachability guard; adding rst_n here only puts the wrapper
    // reset in every payload/metadata CE cone.  On reset the parent clears
    // the public response-valid pipeline, so an old payload is unreachable.
    (* keep_hierarchy = "yes" *)
    v5_p24_local_ce_buffer u_replay_issue_localizer (
        .in_enable(!clear && rd_en),
        .out_enable(replay_issue_local)
    );

    generate
        genvar weight_slice;
        for (weight_slice = 0; weight_slice < WEIGHT_SLICES;
             weight_slice = weight_slice + 1) begin : g_weight_slice
            (* keep_hierarchy = "soft" *)
            v5_p24_compact_active_weight_slice_lutram #(
                .SLICE_W(WEIGHT_SLICE_W),
                .MAX_GROUPS(MAX_GROUPS),
                .GROUP_ADDR_W(GROUP_ADDR_W)
            ) u_weight_slice (
                .clk(clk), .rst_n(rst_n), .clear(clear),
                .wr_en(wr_en), .wr_group(wr_group),
                .wr_data(wr_weight[
                    weight_slice*WEIGHT_SLICE_W +: WEIGHT_SLICE_W]),
                .rd_group(replay_group_slice_q[weight_slice]),
                .response_capture_en(response_capture_en),
                .rd_data_q(slice_read_data[weight_slice])
            );

            assign rd_weight_q[
                weight_slice*WEIGHT_SLICE_W +: WEIGHT_SLICE_W] =
                slice_read_data[weight_slice];
        end
    endgenerate

    v5_p24_local_token_ff u_bias_write_token_ff (
        .clk(clk),
        .rst_n(rst_n),
        .d(wr_bias_en),
        .q(wr_bias_en_q)
    );

    integer replay_slice_i;
    always_ff @(posedge clk) begin
        // Bias and replay-address payloads deliberately have no reset.  Their
        // D-only valid tokens are the sole reachability contract; a final
        // in-flight write on a clear edge targets an already-invalid tile.
        if (wr_bias_en_q)
            bias_q <= wr_bias;
        // Freeze slice read-address replicas when no replay request is issued
        // on this row, stopping idle/skipped LUTRAM + downstream FF toggling.
        if (replay_issue_local) begin
            for (replay_slice_i = 0;
                 replay_slice_i < WEIGHT_SLICES;
                 replay_slice_i = replay_slice_i + 1)
                replay_group_slice_q[replay_slice_i] <= rd_group;
        end
    end

    // First-stage payload capture has no reset/clear selector.  Its validity
    // is carried solely by replay_issue_local, so stale payload is
    // unreachable and these two local CEs stay beside the row.
    always_ff @(posedge clk) begin
        if (replay_issue_local) begin
            bias_read_q <= bias_q;
            mask_read_q <= rd_mask;
        end
    end

    // Bias and mask use the same two replay stages as the weight slices:
    // replay_issue_local captures the row-local read payload and the response
    // registers sample that stage every clock.  These payload registers
    // intentionally have neither reset nor CE; the paired operator reserves
    // their sink before the corresponding row read is launched, and only its
    // fixed-latency valid token makes a captured sample reachable.
    always_ff @(posedge clk) begin
        rd_bias_q <= bias_read_q;
        rd_mask_q <= mask_read_q;
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && wr_bias_en_q && replay_issue_local)
            $fatal(1, "P24_COMPACT_ACTIVE_READ_WRITE_CONFLICT");
    end
    // synthesis translate_on
`endif
endmodule


// One BRAM-backed row of the unique active P24 tile.  The five 64-bit
// memories preserve the compact stream's native 320-bit record boundary and
// therefore infer five RAMB36E1 primitives instead of eight shallow 40-bit
// banks.  Replay remains cycle-compatible with the LUTRAM row: the BRAM
// synchronous output is the first read stage and the existing fixed-latency
// response register samples it unconditionally on the following edge.
module v5_p24_compact_active_row_bram #(
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer MAX_GROUPS = 72,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    input  logic wr_en,
    input  logic [GROUP_ADDR_W-1:0] wr_group,
    input  logic [LANES*BW_W-1:0] wr_weight,
    input  logic wr_bias_en,
    input  logic signed [BW_BIAS-1:0] wr_bias,
    input  logic rd_en,
    input  logic [GROUP_ADDR_W-1:0] rd_group,
    input  logic rd_mask,
    input  logic response_capture_en,
    output logic [LANES*BW_W-1:0] rd_weight_q,
    output logic signed [BW_BIAS-1:0] rd_bias_q,
    output logic rd_mask_q
);
    localparam integer WEIGHT_W = LANES * BW_W;
    localparam integer STRIPE_W = 64;
    localparam integer WEIGHT_STRIPES = WEIGHT_W / STRIPE_W;

    logic wr_en_q;
    logic [GROUP_ADDR_W-1:0] wr_group_q;
    logic wr_bias_en_q;
    logic signed [BW_BIAS-1:0] bias_q;
    logic signed [BW_BIAS-1:0] bias_read_q;
    logic mask_read_q;
    logic replay_issue_local;
    logic [STRIPE_W-1:0] stripe_read_data [0:WEIGHT_STRIPES-1];

    initial begin
        if ((WEIGHT_W % STRIPE_W) != 0 || WEIGHT_STRIPES != 5)
            $error("P24 active BRAM row requires five 64-bit stripes");
    end

    // Match the LUTRAM row's delayed copy write.  The parent captures the
    // 320-bit payload on the first edge; this token commits that stable payload
    // to all five BRAM stripes on the second edge.
    v5_p24_local_token_ff u_write_token_ff (
        .clk(clk),
        .rst_n(rst_n),
        .d(wr_en),
        .q(wr_en_q)
    );

    v5_p24_local_token_ff u_bias_write_token_ff (
        .clk(clk),
        .rst_n(rst_n),
        .d(wr_bias_en),
        .q(wr_bias_en_q)
    );

    // As in the LUTRAM row, rd_en is the sole read-valid token.  Keeping the
    // global reset out of this payload CE preserves reset only for control;
    // clear locally blocks a row until its contents are reachable again.
    (* keep_hierarchy = "yes" *)
    v5_p24_local_ce_buffer u_replay_issue_localizer (
        .in_enable(!clear && rd_en),
        .out_enable(replay_issue_local)
    );

    always_ff @(posedge clk) begin
        if (wr_en)
            wr_group_q <= wr_group;
        if (wr_bias_en_q)
            bias_q <= wr_bias;
        if (replay_issue_local) begin
            bias_read_q <= bias_q;
            mask_read_q <= rd_mask;
        end
    end

    generate
        if((MAX_GROUPS==128 || MAX_GROUPS==72) && WEIGHT_W==320) begin : g_native36
            wire [319:0] packed_read;
            for(genvar n=0;n<9;n=n+1) begin : g_slice
                localparam integer W=(n==8)?32:36;
                v5_p24_compact_native36_bram #(.WIDTH(W),.DEPTH(MAX_GROUPS),.ADDR_W(GROUP_ADDR_W)) u_ram (
                    .clk(clk),.wr_en(wr_en_q),.wr_addr(wr_group_q),.rd_addr(rd_group),
                    .wr_data(wr_weight[n*36+:W]),.rd_data_q(packed_read[n*36+:W]),
                    .rd_en(replay_issue_local));
            end
            for(genvar n=0;n<5;n=n+1)
                assign stripe_read_data[n]=packed_read[n*64+:64];
        end else begin : g_axi64_geometry
        genvar bram_stripe;
        for (bram_stripe = 0; bram_stripe < WEIGHT_STRIPES;
             bram_stripe = bram_stripe + 1) begin : g_bram_stripe
            (* keep_hierarchy = "yes" *)
            v5_p24_compact_weight_stripe_bram #(
                .DEPTH(MAX_GROUPS),
                .ADDR_W(GROUP_ADDR_W)
            ) u_weight_stripe (
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .wr_en(wr_en_q),
                .wr_addr(wr_group_q),
                .wr_data(wr_weight[
                    bram_stripe*STRIPE_W +: STRIPE_W]),
                .rd_en(replay_issue_local),
                .rd_addr(rd_group),
                .rd_data_q(stripe_read_data[bram_stripe])
            );
        end
        end
    endgenerate

    integer response_stripe_i;
    always_ff @(posedge clk) begin
        for (response_stripe_i = 0;
             response_stripe_i < WEIGHT_STRIPES;
             response_stripe_i = response_stripe_i + 1)
            rd_weight_q[
                response_stripe_i*STRIPE_W +: STRIPE_W] <=
                stripe_read_data[response_stripe_i];
        rd_bias_q <= bias_read_q;
        rd_mask_q <= mask_read_q;
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && wr_en_q && replay_issue_local && (wr_group_q == rd_group))
            $fatal(1, "P24_COMPACT_ACTIVE_BRAM_READ_WRITE_CONFLICT");
    end
    // synthesis translate_on
`endif
endmodule


// Native36 packing: a 128-deep slice occupies one RAMB18; a 768-deep
// slice occupies one RAMB36. The complete BPC record is already available.
module v5_p24_compact_native36_bram #(
    parameter integer WIDTH=36,DEPTH=128,ADDR_W=$clog2(DEPTH)
)(input logic clk,wr_en,
  input logic [ADDR_W-1:0] wr_addr,rd_addr,
  input logic [WIDTH-1:0] wr_data,
  output logic [WIDTH-1:0] rd_data_q,
  input tri1 rd_en);
    (* ram_style="block",ram_decomp="area" *) logic [WIDTH-1:0] memory[0:DEPTH-1];
    always_ff @(posedge clk) begin
        if(wr_en) memory[wr_addr]<=wr_data;
        if(rd_en) rd_data_q<=memory[rd_addr];
    end
endmodule

// A protected pair of 128-group weight banks shares each RAMB18's
// unused depth. Prefetch writes the inactive bank while replay reads the
// active bank. Activation is a quiescent bank switch, with no weight copy.
module v5_p24_compact_pingpong_row (
    input logic clk,rst_n,clear,stage_valid,stage_bank,active_bank,activate,
    input logic [6:0] stage_group,rd_group,
    input logic [319:0] stage_weight,
    input logic stage_has_restore,
    input logic [63:0] stage_restore,
    input logic signed [31:0] stage_bias,
    input logic rd_en,rd_mask,
    output logic [319:0] rd_weight_q,
    output logic [63:0] rd_restore_q,
    output logic signed [31:0] rd_bias_q,
    output logic rd_mask_q,
    input tri1 ram_rd_en
);
    wire [319:0] memory_data;
    // Dynamic side RAM: per lane a signed 2-bit multiple of 1024, written with its 10-bit weight row. The flag keeps
    // it off (no read, zero output) for every PE and tile whose transformed weights all fit 10 bits.
    wire [63:0] restore_data;
    logic [1:0] has_restore_q;
    for(genvar n=0;n<2;n=n+1) begin : g_restore
        v5_p24_compact_native36_bram #(.WIDTH(32),.DEPTH(256),.ADDR_W(8)) u_ram (
            .clk(clk),.wr_en(stage_valid && rst_n && !clear),
            .wr_addr({stage_bank,stage_group}),.rd_addr({active_bank,rd_group}),
            .wr_data(stage_restore[n*32+:32]),.rd_data_q(restore_data[n*32+:32]),
            .rd_en(ram_rd_en && has_restore_q[active_bank]));
    end
    always_ff @(posedge clk) begin
        if(stage_valid) has_restore_q[stage_bank]<=stage_has_restore || (stage_group!=0 && has_restore_q[stage_bank]);
        if(!has_restore_q[active_bank]) rd_restore_q<=64'd0; else rd_restore_q<=restore_data;
    end
    logic signed [31:0] bias_q,bias_read_q;
    logic mask_read_q;
    for(genvar n=0;n<9;n=n+1) begin : g_slice
        localparam integer W=(n==8)?32:36;
        v5_p24_compact_native36_bram #(.WIDTH(W),.DEPTH(256),.ADDR_W(8)) u_ram (
            .clk(clk),.wr_en(stage_valid && rst_n && !clear),
            .wr_addr({stage_bank,stage_group}),.rd_addr({active_bank,rd_group}),
            .wr_data(stage_weight[n*36+:W]),.rd_data_q(memory_data[n*36+:W]),
            .rd_en(ram_rd_en));
    end
    always_ff @(posedge clk) begin
        if(activate) bias_q<=stage_bias;
        if(rd_en) begin bias_read_q<=bias_q;mask_read_q<=rd_mask;end
        rd_weight_q<=memory_data;rd_bias_q<=bias_read_q;rd_mask_q<=mask_read_q;
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk)
        if(rst_n && !clear && stage_valid && (stage_bank==active_bank || activate))
            $fatal(1,"PROTECTED_PINGPONG_BANK_CONFLICT");
    // synthesis translate_on
`endif
endmodule

// Production candidate for the compact P24 staged-weight contract.
//
//   compact weight stream: 40-byte record = five sequential AXI64 beats
//   compact bias stream:    two signed32 output-row biases per AXI64 beat
//   next-tile staging:      five 64-bit BRAM stripes + exactly 24x32 bias
//   boundary copy:          one 320-bit record/cycle into the only active
//                           P24 x 96 hybrid BRAM/LUTRAM tile
//   replay:                 one group request/cycle, one response buffer
//
// Weight and bias TLAST are descriptor-level: each must be asserted exactly
// on the final accepted beat of its independent stream.  Staging can overlap
// replay of the current active tile; copy and replay never overlap.
module v5_p24_compact_weight_tile_staged_buffer #(
    parameter integer ENABLE_BPC_STAGE = 0,
    // Layer-conscious weight prefetch/residency. Two disjoint live tiles fit
    // in the existing memory when each has at most MAX_GROUPS/2 groups
    // (48 at the F23 capacity, or 36 at the legacy 72-group capacity).
    // Larger transitions retain the original BRAM stage and parallel copy.
    parameter integer ENABLE_ADAPTIVE_RESIDENCY = 0,
    // Dedicated Transformer geometry: ten direct ping-pong rows and four
    // compact native-36 refill banks. Legacy configurations stay unchanged.
    parameter integer ENABLE_NATIVE48_PINGPONG = 0,
    parameter integer PE_COUNT = 24,
    parameter integer LANES = 32,
    parameter integer BW_W = 10,
    parameter integer BW_BIAS = 32,
    parameter integer BW_ACC = 32,
    parameter integer MAX_GROUPS = 96,
    parameter integer AXI_BEAT_W = 64,
    parameter integer TILE_TAG_W = 16,
    // Default-off op05 sidecar reuses this module's existing five staging
    // BRAM stripes, then copies only base24/count8 into eight additional
    // signed10 LUTRAM rows.  The active P24 main tile is preserved.
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    parameter integer TAIL_PE_COUNT = 8,
    parameter integer TAIL_GROUP_COUNT = 36,
    // Production default: one of the six rows in each physical cluster uses
    // five shallow 64-bit BRAM stripes.  Setting zero restores the all-LUTRAM
    // reference implementation without changing the external ABI.
    parameter integer ACTIVE_BRAM_ROWS_PER_CLUSTER = 1,
    // 2026-09-16: one additional BRAM row in each of the first N clusters.
    // Static placement only; copy/replay latency and public protocol are unchanged.
    parameter integer ACTIVE_EXTRA_BRAM_CLUSTERS = 0,
    parameter integer MAX_RECORDS = PE_COUNT * MAX_GROUPS,
    parameter integer GROUP_ADDR_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS),
    parameter integer GROUP_COUNT_W =
        (MAX_GROUPS <= 1) ? 1 : $clog2(MAX_GROUPS + 1),
    parameter integer OUTPUT_COUNT_W =
        (PE_COUNT <= 1) ? 1 : $clog2(PE_COUNT + 1),
    parameter integer RECORD_ADDR_W =
        (MAX_RECORDS <= 1) ? 1 : $clog2(MAX_RECORDS)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,
    // Successful owner release occurs only after every staging/copy/replay
    // token has drained.  In that idle state the physical memories and their
    // cursors do not need a global reset: invalidating the two public resident
    // qualifiers is sufficient and keeps this narrow cleanup out of the BRAM
    // and address-control reset cones.
    input  logic idle_cleanup,
    // Simulation contract qualifier: a parent may clear live state only as
    // an explicit recovery from an already-latched fault.  Normal release
    // cleanup must keep this low and drain the buffer before clear.
    input  logic fault_abort_clear,

    input  logic stage_begin_valid,
    output logic stage_begin_ready,
    input  logic [GROUP_COUNT_W-1:0] stage_begin_group_count,
    input  logic [OUTPUT_COUNT_W-1:0] stage_begin_output_count,
    input  logic [TILE_TAG_W-1:0] stage_begin_tile_tag,
    input  logic stage_begin_tail_sidecar,

    input  logic stage_weight_valid,
    output logic stage_weight_ready,
    input  logic [AXI_BEAT_W-1:0] stage_weight_data,
    input  logic stage_weight_last,
    input  logic stage_bias_valid,
    output logic stage_bias_ready,
    input  logic [AXI_BEAT_W-1:0] stage_bias_data,
    input  logic stage_bias_last,

    output logic stage_done,
    output logic stage_active,
    output logic staged_ready,
    output logic [2:0] stage_weight_beat_lane,
    output logic [OUTPUT_COUNT_W-1:0] stage_weight_output_cursor,
    output logic [GROUP_ADDR_W-1:0] stage_weight_group_cursor,
    output logic [OUTPUT_COUNT_W-1:0] stage_bias_pair_cursor,

    input  logic activate_valid,
    output logic activate_ready,
    output logic copy_active,
    output logic copy_done,

    input  logic replay_req_valid,
    output logic replay_req_ready,
    input  logic [GROUP_ADDR_W-1:0] replay_req_group,
    output logic replay_rsp_valid,
    input  logic replay_rsp_ready,
    output logic [PE_COUNT*LANES*BW_W-1:0] replay_rsp_weight,
    output wire [PE_COUNT*LANES*2-1:0] replay_rsp_restore,
    output logic [PE_COUNT*BW_BIAS-1:0] replay_rsp_bias,
    output logic [PE_COUNT-1:0] replay_rsp_pe_mask,
    output logic [GROUP_ADDR_W-1:0] replay_rsp_group,
    output logic replay_rsp_last_group,
    output logic [TILE_TAG_W-1:0] replay_rsp_tile_tag,

    output logic active_valid,
    output logic [PE_COUNT-1:0] active_pe_mask,
    output logic [GROUP_COUNT_W-1:0] active_group_count,
    output logic [TILE_TAG_W-1:0] active_tile_tag,

    // Optional exact op05 P8 resident sidecar.  It has the same fixed
    // two-cycle replay contract as the P24 main tile, but no independent
    // staging memory.
    input  logic tail_replay_req_valid,
    output logic tail_replay_req_ready,
    input  logic [GROUP_ADDR_W-1:0] tail_replay_req_group,
    output logic tail_replay_rsp_valid,
    input  logic tail_replay_rsp_ready,
    output logic [TAIL_PE_COUNT*LANES*BW_W-1:0]
        tail_replay_rsp_weight,
    output logic [TAIL_PE_COUNT*BW_BIAS-1:0]
        tail_replay_rsp_bias,
    output logic [TAIL_PE_COUNT-1:0] tail_replay_rsp_pe_mask,
    output logic [GROUP_ADDR_W-1:0] tail_replay_rsp_group,
    output logic tail_replay_rsp_last_group,
    output logic [TILE_TAG_W-1:0] tail_replay_rsp_tile_tag,
    output logic tail_active_valid,
    output logic [GROUP_COUNT_W-1:0] tail_active_group_count,
    output logic [TILE_TAG_W-1:0] tail_active_tile_tag,
    output logic protocol_fault,

    output logic [63:0] staged_weight_beats,
    output logic [63:0] staged_bias_beats,
    output logic [63:0] staged_weight_records,
    output logic [63:0] copied_records,
    output logic [63:0] conservative_copy_cycles,
    output logic [63:0] replay_requests,
    output logic [63:0] replay_backpressure_cycles
);
    localparam integer WEIGHT_W = LANES * BW_W;
    localparam integer NATIVE48_GEOMETRY=(ENABLE_BPC_STAGE!=0 &&
        ENABLE_ADAPTIVE_RESIDENCY!=0 && MAX_GROUPS==48 && PE_COUNT==24 &&
        WEIGHT_W==320 && ((ACTIVE_BRAM_ROWS_PER_CLUSTER==2 && ACTIVE_EXTRA_BRAM_CLUSTERS==2) ||
        (ACTIVE_BRAM_ROWS_PER_CLUSTER==6 && ACTIVE_EXTRA_BRAM_CLUSTERS==0)));
    localparam integer NATIVE_PINGPONG=(ENABLE_BPC_STAGE!=0 && (MAX_GROUPS==128 || MAX_GROUPS==72) && PE_COUNT==24 &&
        WEIGHT_W==320 && ((ACTIVE_BRAM_ROWS_PER_CLUSTER==4 && ACTIVE_EXTRA_BRAM_CLUSTERS==2) ||
        (ACTIVE_BRAM_ROWS_PER_CLUSTER==6 && ACTIVE_EXTRA_BRAM_CLUSTERS==0))) ||
        (ENABLE_NATIVE48_PINGPONG!=0 && NATIVE48_GEOMETRY);

    localparam integer WEIGHT_STRIPES = WEIGHT_W / AXI_BEAT_W;
    localparam integer RESPONSE_BANKS = 4;
    // Production P24 uses four six-row placement clusters.  The op05 exact
    // output-partition sidecar reuses the same protocol with one eight-row
    // cluster; no second 24-row active bank is created.
    localparam integer LOCAL_CLUSTER_COUNT = (PE_COUNT == 24) ? 4 : 1;
    localparam integer LOCAL_PE_COUNT = PE_COUNT / LOCAL_CLUSTER_COUNT;
    localparam integer ACTIVE_BRAM_ROW_COUNT =
        LOCAL_CLUSTER_COUNT * ACTIVE_BRAM_ROWS_PER_CLUSTER +
        ACTIVE_EXTRA_BRAM_CLUSTERS;
    localparam integer TAIL_GROUP_ADDR_W =
        (TAIL_GROUP_COUNT <= 1) ? 1 : $clog2(TAIL_GROUP_COUNT);

    // The descriptor cut is deliberately separate from the staging state.
    // External stage_begin acceptance only writes this one-entry command
    // slot; validation and all staging-state initialization consume Q on the
    // following cycle.  stage_active includes the pending slot so a parent
    // cannot mistake that registered command for an idle buffer.
    logic stage_descriptor_valid_q;
    logic [GROUP_COUNT_W-1:0] stage_descriptor_group_count_q;
    logic [OUTPUT_COUNT_W-1:0] stage_descriptor_output_count_q;
    logic [TILE_TAG_W-1:0] stage_descriptor_tile_tag_q;
    logic stage_descriptor_tail_sidecar_q;
    logic stage_active_q;
    logic staged_ready_q;
    logic weight_done_q;
    logic bias_done_q;
    logic [2:0] weight_beat_lane_q;
    logic [RECORD_ADDR_W-1:0] weight_record_q;
    logic [OUTPUT_COUNT_W-1:0] weight_output_q;
    logic [GROUP_ADDR_W-1:0] weight_group_q;
    logic [OUTPUT_COUNT_W-1:0] bias_pair_q;
    logic [OUTPUT_COUNT_W-1:0] last_bias_pair_q;
    logic [OUTPUT_COUNT_W-1:0] staged_output_count_q;
    logic [GROUP_COUNT_W-1:0] staged_group_count_q;
    logic [TILE_TAG_W-1:0] staged_tile_tag_q;
    logic staged_tail_sidecar_q;

    // The compact contract intentionally has only one signed32 bias per P24
    // output row.  There is no repeated per-group bias in BRAM.
    (* ram_style = "distributed" *)
    logic signed [BW_BIAS-1:0] staged_bias_memory [0:PE_COUNT-1];

    logic copy_active_q;
    logic copy_tail_sidecar_q;
    logic copy_issue_exhausted_q;
    logic [RECORD_ADDR_W-1:0] copy_issue_record_q;
    logic [OUTPUT_COUNT_W-1:0] copy_issue_output_q;
    logic [GROUP_ADDR_W-1:0] copy_issue_group_q;
    logic copy_pipe_valid_q;
    logic [OUTPUT_COUNT_W-1:0] copy_pipe_output_q;
    logic [GROUP_ADDR_W-1:0] copy_pipe_group_q;
    logic copy_store_valid_q;
    logic [OUTPUT_COUNT_W-1:0] copy_store_output_q;
    logic [GROUP_ADDR_W-1:0] copy_store_group_q;
    logic active_valid_q;
    logic [PE_COUNT-1:0] active_pe_mask_q;
    logic [GROUP_COUNT_W-1:0] active_group_count_q;
    logic [TILE_TAG_W-1:0] active_tile_tag_q;
    // One-entry registered issue slot.  Only these Q signals may reach the
    // 24 active-row replay ports; external arbitration/validation is kept on
    // the slot input side.
    logic replay_issue_valid_q;
    logic [GROUP_ADDR_W-1:0] replay_issue_group_q;
    logic replay_issue_last_group_q;
    logic [TILE_TAG_W-1:0] replay_issue_tile_tag_q;
    // The accepted replay command is replicated into four physically local
    // six-PE tokens.  These Q signals, never downstream ready, are the only
    // controls allowed to reach the active-row read enables.  The fixed
    // response reservation is made by the paired local replay operator before
    // replay_accept, so every accepted command advances for exactly two
    // clocks and cannot be withdrawn later by response backpressure.
    (* keep = "true", shreg_extract = "no" *)
    logic [LOCAL_CLUSTER_COUNT-1:0] replay_cluster_issue_valid_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [LOCAL_CLUSTER_COUNT-1:0] replay_cluster_capture_valid_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [GROUP_ADDR_W-1:0] replay_cluster_issue_group_q
        [0:LOCAL_CLUSTER_COUNT-1];
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic replay_cluster_issue_last_q [0:LOCAL_CLUSTER_COUNT-1];
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [TILE_TAG_W-1:0] replay_cluster_issue_tag_q
        [0:LOCAL_CLUSTER_COUNT-1];
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [LOCAL_PE_COUNT-1:0] replay_cluster_issue_mask_q
        [0:LOCAL_CLUSTER_COUNT-1];
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic replay_cluster_issue_epoch_q [0:LOCAL_CLUSTER_COUNT-1];
    logic [GROUP_ADDR_W-1:0] replay_cluster_capture_group_q
        [0:LOCAL_CLUSTER_COUNT-1];
    logic replay_cluster_capture_last_q [0:LOCAL_CLUSTER_COUNT-1];
    logic [TILE_TAG_W-1:0] replay_cluster_capture_tag_q
        [0:LOCAL_CLUSTER_COUNT-1];
    logic replay_cluster_capture_epoch_q [0:LOCAL_CLUSTER_COUNT-1];
    logic replay_rsp_valid_q;
    logic replay_read_pending_q;
    logic [GROUP_ADDR_W-1:0] replay_pending_group_q;
    logic replay_pending_last_group_q;
    logic [TILE_TAG_W-1:0] replay_pending_tile_tag_q;
    logic replay_pending_epoch_q;
    logic active_epoch_q;
    logic tail_active_valid_q;
    logic [GROUP_COUNT_W-1:0] tail_active_group_count_q;
    logic [TILE_TAG_W-1:0] tail_active_tile_tag_q;
    logic tail_active_epoch_q;

    logic tail_replay_accept;
    logic tail_replay_issue_valid_q;
    logic tail_replay_capture_valid_q;
    logic tail_replay_rsp_valid_q;
    logic [GROUP_ADDR_W-1:0] tail_replay_issue_group_q;
    logic [GROUP_ADDR_W-1:0] tail_replay_pending_group_q;
    logic tail_replay_pending_last_q;
    logic [TILE_TAG_W-1:0] tail_replay_pending_tag_q;
    logic tail_response_contract_fault;
    logic [LANES*BW_W-1:0]
        tail_active_row_weight [0:TAIL_PE_COUNT-1];
    logic signed [BW_BIAS-1:0]
        tail_active_row_bias [0:TAIL_PE_COUNT-1];
    logic [TAIL_PE_COUNT-1:0] tail_active_row_mask;
    logic [WEIGHT_W-1:0] tail_copy_weight_q;
    logic signed [BW_BIAS-1:0] tail_copy_bias_q;
    logic protocol_fault_q;
    // A physically local sticky copy serves only the weight-ingress cursor.
    // It is set on exactly the same edge as protocol_fault_q; deriving it from
    // protocol_fault_q would add a cycle and could accept one extra bad beat.
    (* keep = "true", equivalent_register_removal = "no",
       shreg_extract = "no" *)
    logic weight_protocol_fault_q;

    logic stage_begin_accept;
    logic stage_descriptor_issue;

    logic stage_weight_fire;
    logic weight_store_fire, weight_store_last;
    logic bpc_input_ready, bpc_record_valid, bpc_record_ready, bpc_record_last;
    logic bpc_fault;
    wire bpc_restore;                  // this record carries restore terms, not weights
    logic [319:0] bpc_record;
    wire [LOCAL_CLUSTER_COUNT*320-1:0] bpc_cluster_records;
    // Internal decode eligibility excludes reset/clear: the decoder's
    // sequential reset/clear/start priority suppresses all state updates.
    // The public record write and input READY retain their original gates.
    wire bpc_record_eligible = stage_active_q &&
                               !weight_done_q && !weight_protocol_fault_q;
    assign bpc_record_ready = rst_n && !clear && bpc_record_eligible;
    assign weight_store_fire = (ENABLE_BPC_STAGE != 0) ?
        bpc_record_valid && bpc_record_ready && !bpc_restore : stage_weight_fire;
    assign weight_store_last = (ENABLE_BPC_STAGE != 0) ? bpc_record_last : stage_weight_last;
    generate
        if (ENABLE_BPC_STAGE != 0) begin : g_bitplane_stage
            v8_bitplane_weight_decoder #(.OUTPUT_COPIES(LOCAL_CLUSTER_COUNT)) u_decoder (
                .clk(clk), .rst_n(rst_n), .clear(clear || idle_cleanup),
                // Initialize from the owned descriptor on the same edge
                // that makes stage_active_q visible. No ingress beat is
                // eligible before that edge, so the public acceptance cycle
                // stays unchanged while READY no longer depends on arbitration.
                .start(stage_descriptor_issue),
                .record_count(12'(stage_descriptor_group_count_q) *
                              12'(stage_descriptor_output_count_q)),
                .s_valid(stage_weight_valid && bpc_record_eligible),
                .s_ready(bpc_input_ready), .s_data(stage_weight_data), .s_last(stage_weight_last),
                .m_valid(bpc_record_valid), .m_ready(bpc_record_eligible),
                .m_record(bpc_record), .m_record_copies(bpc_cluster_records), .m_last(bpc_record_last),
                .m_restore(bpc_restore),
                .busy(), .done(), .fault(bpc_fault), .input_beats(), .output_records()
            );
        end else begin : g_raw_stage
            assign bpc_input_ready = 1'b1;
            assign bpc_record_valid = 1'b0;
            assign bpc_record_last = 1'b0;
            assign bpc_record = '0;
            assign bpc_cluster_records = '0;
            assign bpc_fault = 1'b0;
            assign bpc_restore = 1'b0;
        end
    endgenerate

    logic stage_bias_fire;
    logic stage_bias_payload_write;
    logic weight_expected_last;
    logic bias_expected_last;
    logic activate_fire;
    logic copy_issue;
    logic copy_commit;
    logic copy_last_commit;
    logic replay_accept;
    logic replay_issue_fire;
    logic replay_issue_slot_ready;
    logic response_contract_fault;

    // Four banks retain twenty refill BRAM36s, including at MAX_GROUPS=96:
    // the stripe helper puts records 512..575 in LUTRAM. Address holes
    // preserve a constant MAX_GROUPS stride.
    localparam integer REFILL_DEPTH = LOCAL_PE_COUNT * MAX_GROUPS;
    localparam integer REFILL_ADDR_W = $clog2(REFILL_DEPTH);
    logic [WEIGHT_W-1:0] cluster_copy_data [0:LOCAL_CLUSTER_COUNT-1];
    logic [OUTPUT_COUNT_W-1:0] refill_output_count;
    logic [63:0] refill_records_committed;
    assign refill_output_count = (staged_output_count_q < LOCAL_PE_COUNT) ?
        staged_output_count_q : OUTPUT_COUNT_W'(LOCAL_PE_COUNT);
    always_comb begin
        refill_records_committed = 0;
        for (integer bank = 0; bank < LOCAL_CLUSTER_COUNT; bank = bank + 1)
            if ((bank * LOCAL_PE_COUNT + copy_store_output_q) < staged_output_count_q)
                refill_records_committed = refill_records_committed + 64'd1;
    end
    localparam integer RESIDENT_HALF = MAX_GROUPS / 2;
    logic resident_stage_q, resident_stage_bank_q, resident_active_bank_q;
    logic resident_store_pipe_q;
    logic [WEIGHT_W-1:0] resident_record_q;
    logic [OUTPUT_COUNT_W-1:0] resident_output_q;
    wire resident_store = resident_stage_q && weight_store_fire;
    wire resident_activate = resident_stage_q && activate_fire;
    wire [GROUP_ADDR_W-1:0] resident_read_group = replay_req_group +
        (resident_active_bank_q ? GROUP_ADDR_W'(RESIDENT_HALF) : GROUP_ADDR_W'(0));
    wire [GROUP_ADDR_W-1:0] resident_write_group = weight_group_q +
        (resident_stage_bank_q ? GROUP_ADDR_W'(RESIDENT_HALF) : GROUP_ADDR_W'(0));

    always_ff @(posedge clk) begin
        if (!rst_n || clear || idle_cleanup) begin
            resident_stage_q <= 1'b0;
            resident_stage_bank_q <= 1'b0;
            resident_active_bank_q <= 1'b0;
            resident_store_pipe_q <= 1'b0;
        end else begin
            resident_store_pipe_q <= resident_store;
            if (stage_descriptor_issue) begin
                resident_stage_q <= (ENABLE_ADAPTIVE_RESIDENCY != 0) &&
                    (ENABLE_BPC_STAGE != 0) && (ENABLE_OP05_P24P8_E32 == 0) &&
                    (stage_descriptor_group_count_q <= RESIDENT_HALF) &&
                    (!active_valid_q || active_group_count_q <= RESIDENT_HALF);
                resident_stage_bank_q <= active_valid_q ? ~resident_active_bank_q : 1'b0;
            end
            if (activate_fire)
                resident_active_bank_q <= resident_stage_q ? resident_stage_bank_q : 1'b0;
        end
        if (resident_store) begin
            resident_record_q <= bpc_record;
            resident_output_q <= weight_output_q;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && resident_store && active_valid_q &&
            ((active_group_count_q > RESIDENT_HALF) ||
             (resident_stage_bank_q == resident_active_bank_q)))
            $fatal(1, "R5_RESIDENT_LIVE_REGION_OVERWRITE");
        if (rst_n && !clear && resident_store_pipe_q && copy_commit)
            $fatal(1, "R5_RESIDENT_AND_COPY_WRITE_COLLISION");
    end
    // synthesis translate_on
`endif
    logic [WEIGHT_W-1:0] copy_weight_data;
    logic [WEIGHT_W-1:0] active_row_weight [0:PE_COUNT-1];
    logic signed [BW_BIAS-1:0] active_row_bias [0:PE_COUNT-1];
    logic [PE_COUNT-1:0] active_row_mask;

    function automatic logic [PE_COUNT-1:0] output_count_to_mask(
        input logic [OUTPUT_COUNT_W-1:0] count_arg
    );
        integer index;
        begin
            output_count_to_mask = '0;
            for (index = 0; index < PE_COUNT; index = index + 1)
                output_count_to_mask[index] = (index < count_arg);
        end
    endfunction

    assign stage_begin_ready = rst_n && !clear && !protocol_fault_q &&
                               !stage_descriptor_valid_q &&
                               !stage_active_q &&
                               !staged_ready_q && !copy_active_q;
    assign stage_begin_accept = stage_begin_valid && stage_begin_ready;
    assign stage_descriptor_issue = stage_descriptor_valid_q;
    assign stage_weight_ready = rst_n && !clear && stage_active_q &&
                                !weight_done_q &&
                                !weight_protocol_fault_q && bpc_input_ready;
    assign stage_bias_ready = rst_n && !clear && stage_active_q &&
                              !bias_done_q &&
                              !protocol_fault_q;
    assign stage_weight_fire = stage_weight_valid && stage_weight_ready;
    assign stage_bias_fire = stage_bias_valid && stage_bias_ready;
    // Payload memory is invalidated by control state, so a final attempted
    // write on reset/clear is harmless.  Deliberately omit rst_n/clear from
    // this local write qualifier while retaining every normal-cycle admission
    // condition; this keeps soft reset out of all staged-bias memory CEs.
    assign stage_bias_payload_write = stage_bias_valid && stage_active_q &&
                                      !bias_done_q && !protocol_fault_q;
    assign weight_expected_last =
        ((ENABLE_BPC_STAGE != 0) || (weight_beat_lane_q == WEIGHT_STRIPES-1)) &&
        (weight_output_q == staged_output_count_q - 1'b1) &&
        (weight_group_q == GROUP_ADDR_W'(
            staged_group_count_q - 1'b1));
    assign bias_expected_last =
        (bias_pair_q == last_bias_pair_q);

    assign activate_ready = rst_n && !clear && staged_ready_q &&
                            !stage_active_q &&
                            !copy_active_q && !replay_rsp_valid_q &&
                            !replay_issue_valid_q &&
                            !replay_read_pending_q &&
                            !(|replay_cluster_issue_valid_q) &&
                            !(|replay_cluster_capture_valid_q) &&
                            !tail_replay_rsp_valid_q &&
                            !tail_replay_issue_valid_q &&
                            !tail_replay_capture_valid_q &&
                            !protocol_fault_q;
    assign activate_fire = activate_valid && activate_ready;
    assign copy_issue = copy_active_q && !copy_issue_exhausted_q;
    assign copy_commit = copy_pipe_valid_q;
    assign copy_last_commit = copy_store_valid_q &&
        (copy_store_output_q == refill_output_count - 1'b1) &&
        (copy_store_group_q == GROUP_ADDR_W'(
            staged_group_count_q - 1'b1));

    // Production uses a fixed-latency reservation contract with the paired
    // replay operator.  Request acceptance reserves the activation/join and
    // result capacity before this boundary.  The registered issue token then
    // advances unconditionally; downstream ready may stop only the *next*
    // narrow token at the input and can never reach any active-row CE.
    assign replay_issue_fire = replay_issue_valid_q;
    assign replay_issue_slot_ready = 1'b1;
    assign response_contract_fault = replay_rsp_valid_q &&
                                     !replay_rsp_ready;
    assign replay_req_ready = rst_n && !clear && active_valid_q &&
                              !copy_active_q &&
                              !activate_valid && !protocol_fault_q &&
                              (replay_req_group < active_group_count_q) &&
                              replay_issue_slot_ready;
    assign replay_accept = replay_req_valid && replay_req_ready;
    assign tail_response_contract_fault =
        tail_replay_rsp_valid_q && !tail_replay_rsp_ready;
    assign tail_replay_req_ready =
        (ENABLE_OP05_P24P8_E32 != 0) && rst_n && !clear &&
        tail_active_valid_q && !copy_active_q && !activate_valid &&
        !protocol_fault_q &&
        (tail_replay_req_group < tail_active_group_count_q);
    assign tail_replay_accept =
        tail_replay_req_valid && tail_replay_req_ready;

    assign stage_active = stage_descriptor_valid_q || stage_active_q;
    assign staged_ready = staged_ready_q;
    assign stage_weight_beat_lane = weight_beat_lane_q;
    assign stage_weight_output_cursor = weight_output_q;
    assign stage_weight_group_cursor = weight_group_q;
    assign stage_bias_pair_cursor = bias_pair_q;
    assign copy_active = copy_active_q;
    assign active_valid = active_valid_q;
    assign active_pe_mask = active_pe_mask_q;
    assign active_group_count = active_group_count_q;
    assign active_tile_tag = active_tile_tag_q;
    assign replay_rsp_valid = replay_rsp_valid_q;
    assign tail_replay_rsp_valid = tail_replay_rsp_valid_q;
    assign tail_active_valid = tail_active_valid_q;
    assign tail_active_group_count = tail_active_group_count_q;
    assign tail_active_tile_tag = tail_active_tile_tag_q;
    assign protocol_fault = protocol_fault_q;

    generate
        for (genvar bank = 0; bank < LOCAL_CLUSTER_COUNT; bank = bank + 1) begin : g_refill_bank
            localparam integer PE_BASE = bank * LOCAL_PE_COUNT;
            localparam integer DIRECT_ROWS=NATIVE_PINGPONG ?
                ACTIVE_BRAM_ROWS_PER_CLUSTER+((bank<ACTIVE_EXTRA_BRAM_CLUSTERS)?1:0) : 0;
            localparam integer REFILL_DEPTH=(LOCAL_PE_COUNT-DIRECT_ROWS)*MAX_GROUPS;
            localparam integer REFILL_ADDR_W=(REFILL_DEPTH<=1)?1:$clog2(REFILL_DEPTH);

            wire [REFILL_ADDR_W-1:0] write_address;
            wire [REFILL_ADDR_W-1:0] read_address;
            if (MAX_GROUPS == 96) begin : g_f23_refill_address
                // 96 = 64 + 32. Keep the narrow address sum in fabric:
                // its high bit also selects the 64-word LUTRAM tail's WE.
                // A DSP multiply/add here creates a long DSP-to-RAM control
                // arc despite the constant stride. Modular narrowing is
                // identical to the original final REFILL_ADDR_W cast.
                wire [REFILL_ADDR_W-1:0] write_row =
                    REFILL_ADDR_W'(weight_output_q - PE_BASE);
                wire [REFILL_ADDR_W-1:0] read_row =
                    REFILL_ADDR_W'(copy_issue_output_q);
                (* use_dsp = "no" *)
                wire [REFILL_ADDR_W-1:0] write_address_logic =
                    (write_row << 6) + (write_row << 5) +
                    REFILL_ADDR_W'(weight_group_q);
                (* use_dsp = "no" *)
                wire [REFILL_ADDR_W-1:0] read_address_logic =
                    (read_row << 6) + (read_row << 5) +
                    REFILL_ADDR_W'(copy_issue_group_q);
                assign write_address = write_address_logic;
                assign read_address = read_address_logic;
            end else begin : g_original_refill_address
                assign write_address = REFILL_ADDR_W'(
                    (weight_output_q - PE_BASE - DIRECT_ROWS) * MAX_GROUPS + weight_group_q);
                assign read_address = REFILL_ADDR_W'(
                    ((copy_issue_output_q >= DIRECT_ROWS) ? (copy_issue_output_q-DIRECT_ROWS) : 0) * MAX_GROUPS + copy_issue_group_q);
            end
            if (REFILL_DEPTH==0) begin : g_no_refill
                // Every row has two protected direct banks. Preserve the
                // conservative copy schedule for cycle equivalence; it writes
                // no active row in this configuration. Never instantiate a
                // zero-depth RAM or permit its unused data to become visible.
                assign cluster_copy_data[bank]='0;
            end else if((ENABLE_BPC_STAGE!=0 && (MAX_GROUPS==128 || MAX_GROUPS==72) && WEIGHT_W==320) ||
               (ENABLE_NATIVE48_PINGPONG!=0 && NATIVE48_GEOMETRY)) begin : g_native36
                (* keep = "true", equivalent_register_removal = "no", max_fanout = 9, shreg_extract = "no" *)
                logic bank_copy_active_q;
                always_ff @(posedge clk) begin
                    if (!rst_n || clear || idle_cleanup || resident_activate)
                        bank_copy_active_q <= 1'b0;
                    else if (activate_fire)
                        bank_copy_active_q <= 1'b1;
                    else if (copy_active_q && copy_store_valid_q && copy_last_commit)
                        bank_copy_active_q <= 1'b0;
                end
                for(genvar n=0;n<9;n=n+1) begin : g_slice
                    localparam integer W=(n==8)?32:36;
                    v5_p24_compact_native36_bram #(.WIDTH(W),.DEPTH(REFILL_DEPTH),.ADDR_W(REFILL_ADDR_W)) u_ram (
                        .clk(clk),.wr_en(weight_store_fire && !resident_stage_q &&
                            (weight_output_q>=PE_BASE+DIRECT_ROWS) && (weight_output_q<PE_BASE+LOCAL_PE_COUNT)),
                        .wr_addr(write_address),.rd_addr(read_address),
                        .wr_data(bpc_cluster_records[bank*320+n*36+:W]),.rd_data_q(cluster_copy_data[bank][n*36+:W]),
                        .rd_en(bank_copy_active_q));
                end
            end else begin : g_axi64_geometry
            for (genvar stripe = 0; stripe < WEIGHT_STRIPES; stripe = stripe + 1) begin : g_stripe
                v5_p24_compact_weight_stripe_bram #(
                    .DEPTH(REFILL_DEPTH), .ADDR_W(REFILL_ADDR_W)
                ) u_stripe (
                    .clk(clk), .rst_n(rst_n), .clear(clear),
                    .wr_en(weight_store_fire && !resident_stage_q && ((ENABLE_BPC_STAGE != 0) || (weight_beat_lane_q == 3'(stripe))) &&
                           (weight_output_q >= PE_BASE) &&
                           (weight_output_q < PE_BASE + LOCAL_PE_COUNT)),
                    .wr_addr(write_address),
                    .wr_data((ENABLE_BPC_STAGE != 0) ? bpc_cluster_records[bank*320+stripe*AXI_BEAT_W +: AXI_BEAT_W] : stage_weight_data),
                    .rd_en(copy_issue), .rd_addr(read_address),
                    .rd_data_q(cluster_copy_data[bank][stripe*AXI_BEAT_W +: AXI_BEAT_W])
                );
            end
            end
        end
    endgenerate
    // Unused sidecar compatibility wires; this experiment rejects OP05-on.
    assign copy_weight_data = cluster_copy_data[0];

    generate
        genvar active_cluster;
        genvar local_pe;
        for (active_cluster = 0;
             active_cluster < LOCAL_CLUSTER_COUNT;
             active_cluster = active_cluster + 1) begin : g_active_cluster
            localparam integer PE_BASE = active_cluster * LOCAL_PE_COUNT;
            logic direct_bank_q,direct_stage_valid_q;
            // Restore terms wait here for the weight record that follows them, at least two clocks later.
            logic direct_restore_valid_q,restore_pending_q; logic [63:0] restore_pending_data_q;
            logic [OUTPUT_COUNT_W-1:0] direct_output_q;
            logic [6:0] direct_group_q;
            (* keep="true",shreg_extract="no" *) logic [319:0] direct_record_q;
            always_ff @(posedge clk) begin
                if(!rst_n || clear) begin direct_bank_q<=0;direct_stage_valid_q<=0;direct_restore_valid_q<=0;end
                else begin
                    direct_stage_valid_q<=weight_store_fire && (weight_output_q>=PE_BASE) &&
                        (weight_output_q<PE_BASE+LOCAL_PE_COUNT);
                    direct_restore_valid_q<=(ENABLE_BPC_STAGE!=0) && bpc_record_valid && bpc_record_ready && bpc_restore &&
                        (weight_output_q>=PE_BASE) && (weight_output_q<PE_BASE+LOCAL_PE_COUNT);
                    if(activate_fire) direct_bank_q<=~direct_bank_q;
                end
                direct_output_q<=weight_output_q;direct_group_q<=7'(weight_group_q);
                direct_record_q<=bpc_cluster_records[active_cluster*320+:320];
                if(!rst_n || clear || direct_stage_valid_q) begin restore_pending_q<=1'b0;restore_pending_data_q<=64'd0;end
                else if(direct_restore_valid_q) begin
                    restore_pending_q<=1'b1;
                    for(integer l=0;l<32;l++) restore_pending_data_q[2*l+:2]<=direct_record_q[10*l+:2];
                end
            end
`ifdef V5_SIM_ASSERTS
            always_ff @(posedge clk) if(rst_n && !clear && direct_stage_valid_q && direct_restore_valid_q)
                $fatal(1,"RESTORE_RECORD_ORDER");
`endif


            wire resident_cluster_commit = resident_store_pipe_q &&
                (resident_output_q >= PE_BASE) &&
                (resident_output_q < PE_BASE + LOCAL_PE_COUNT);
            wire [WEIGHT_W-1:0] cluster_write_data = resident_stage_q ?
                resident_record_q : cluster_copy_data[active_cluster];
            logic copy_payload_commit_local;
            logic copy_row_commit_local;
            logic replay_accept_local;
            (* keep = "true", equivalent_register_removal = "no",
               shreg_extract = "no" *)
            logic [OUTPUT_COUNT_W-1:0] copy_output_local_q;
            (* keep = "true", equivalent_register_removal = "no",
               shreg_extract = "no" *)
            logic [GROUP_ADDR_W-1:0] copy_group_local_q;
            (* keep = "true", equivalent_register_removal = "no",
               max_fanout = 64, shreg_extract = "no" *)
            logic [WEIGHT_W-1:0] copy_weight_local_q;
            (* keep = "true", equivalent_register_removal = "no",
               max_fanout = 16, shreg_extract = "no" *)
            logic signed [BW_BIAS-1:0] copy_bias_local_q;
            (* keep = "true", equivalent_register_removal = "no",
               max_fanout = 8, shreg_extract = "no" *)
            logic cluster_clear_q;

            // A four-way physical fork is the only global copy-control/data
            // connection.  Each registered branch then drives six rows in
            // its own cluster, while the row LUTRAM's existing write-enable
            // stage preserves the original cycle alignment.
            (* keep_hierarchy = "yes" *)
            v5_p24_local_ce_buffer u_copy_payload_commit_localizer (
                .in_enable(copy_commit || resident_cluster_commit),
                .out_enable(copy_payload_commit_local)
            );

            // Copy control and the 352-bit payload terminate at independent
            // cluster roots.  The row root drives only six preserved row
            // localizers; it never shares the payload-capture placement cone.
            v5_p24_local_ce_buffer u_copy_row_commit_localizer (
                .in_enable(copy_commit || resident_cluster_commit),
                .out_enable(copy_row_commit_local)
            );

            // Four local roots terminate the request-accept net before it
            // reaches the 24 rows.  Each root drives only six row FF inputs;
            // those FFs capture the same acceptance edge as the canonical
            // cluster issue token, so the replay latency and II remain fixed.
            (* keep_hierarchy = "yes" *)
            v5_p24_local_ce_buffer u_replay_accept_localizer (
                .in_enable(replay_accept),
                .out_enable(replay_accept_local)
            );

            always_ff @(posedge clk) begin
                if (!rst_n)
                    cluster_clear_q <= 1'b1;
                else
                    cluster_clear_q <= clear;

                if (resident_store) begin
                    copy_output_local_q <= weight_output_q;
                    copy_group_local_q <= resident_write_group;
                end else if (copy_issue) begin
                    copy_output_local_q <= OUTPUT_COUNT_W'(PE_BASE) + copy_issue_output_q;
                    copy_group_local_q <= copy_issue_group_q;
                end
                if (copy_payload_commit_local) begin
                    copy_weight_local_q <= cluster_write_data;
                    copy_bias_local_q <=
                        staged_bias_memory[OUTPUT_COUNT_W'(PE_BASE) + copy_pipe_output_q];
                end
            end

            // The cluster token registers above terminate all global request
            // control.  Each root below reaches only six rows in production;
            // every row then retains its own address register beside its
            // eight LUTRAM slices.
            for (local_pe = 0; local_pe < LOCAL_PE_COUNT;
                 local_pe = local_pe + 1) begin : g_local_row
                localparam integer PE_INDEX = PE_BASE + local_pe;
                logic signed [BW_BIAS-1:0] resident_bias_row_q;
                always_ff @(posedge clk)
                    if (resident_activate)
                        resident_bias_row_q <= staged_bias_memory[PE_INDEX];
                logic row_wr_en_raw;
                logic row_wr_en;
                (* keep = "true", equivalent_register_removal = "no",
                   max_fanout = 2, shreg_extract = "no" *)
                logic replay_issue_row_q;
                (* keep = "true", equivalent_register_removal = "no",
                   max_fanout = 8, shreg_extract = "no" *)
                logic row_clear_q;
                // Capture the raw request group on exactly the same edge as
                // replay_issue_row_q.  Capturing the cluster Q here would add
                // a replay stage and misalign II=1 requests.  This payload has
                // no reset because the row issue token is its sole validity.
                (* keep = "true",
                   equivalent_register_removal = "no", max_fanout = 12,
                   shreg_extract = "no" *)
                logic [GROUP_ADDR_W-1:0] replay_group_row_q;

                // Two-level registered clear distribution is safe because
                // active_valid_q is cleared immediately at the parent.  The
                // stale row contents are therefore unreachable while these
                // local invalidation pulses travel to the 24 physical rows.
                always_ff @(posedge clk) begin
                    if (!rst_n) begin
                        row_clear_q <= 1'b1;
                    end else begin
                        row_clear_q <= cluster_clear_q;
                    end
                end

                v5_p24_local_token_ff u_replay_issue_row_ff (
                    .clk(clk),
                    .rst_n(rst_n),
                    .d(replay_accept_local),
                    .q(replay_issue_row_q)
                );

                // Payload-only address copy.  replay_issue_row_q is the sole
                // validity token, so sampling the raw group every cycle is
                // unobservable while idle and removes the device-spanning
                // replay-accept CE from every physical row.  On an accepted
                // request both registers sample on the same edge; the delayed
                // issue token therefore consumes the old, matching row Q even
                // for back-to-back II=1 groups.
                always_ff @(posedge clk)
                    replay_group_row_q <= resident_read_group;

                assign row_wr_en_raw = copy_row_commit_local &&
                    !copy_tail_sidecar_q &&
                    (copy_output_local_q == OUTPUT_COUNT_W'(PE_INDEX)) &&
                    (PE_INDEX < staged_output_count_q);

                (* keep_hierarchy = "yes" *)
                v5_p24_local_ce_buffer u_row_write_localizer (
                    .in_enable(row_wr_en_raw),
                    .out_enable(row_wr_en)
                );

                if(NATIVE_PINGPONG && ((local_pe<ACTIVE_BRAM_ROWS_PER_CLUSTER) ||
                    ((local_pe==ACTIVE_BRAM_ROWS_PER_CLUSTER) && (active_cluster<ACTIVE_EXTRA_BRAM_CLUSTERS)))) begin : g_direct_row
                    (* keep="true",equivalent_register_removal="no",max_fanout=12,shreg_extract="no" *)
                    logic [6:0] direct_read_group_q;
                    (* keep="true",equivalent_register_removal="no",max_fanout=9,shreg_extract="no" *)
                    logic direct_ram_rd_en_q;
                    always_ff @(posedge clk) begin
                        direct_ram_rd_en_q <= replay_accept_local && active_pe_mask_q[PE_INDEX];
                        // The address is only consumed under direct_ram_rd_en_q.
                        // Keep inactive rows quiet without distributing the late
                        // accept pulse to seven address bits per row.
                        if (active_pe_mask_q[PE_INDEX])
                            direct_read_group_q<=7'(replay_req_group);
                    end
                    v5_p24_compact_pingpong_row u_active_row (
                        .clk(clk),.rst_n(rst_n),.clear(clear),
                        .stage_valid(direct_stage_valid_q && (direct_output_q==PE_INDEX)),
                        .stage_bank(~direct_bank_q),.active_bank(direct_bank_q),.activate(activate_fire),
                        .stage_group(direct_group_q),.rd_group(direct_read_group_q),
                        .stage_weight(direct_record_q),.stage_bias(staged_bias_memory[PE_INDEX]),
                        .stage_has_restore(restore_pending_q),.stage_restore(restore_pending_data_q),
                        .rd_restore_q(replay_rsp_restore[PE_INDEX*LANES*2+:LANES*2]),
                        .rd_en(replay_issue_row_q),.rd_mask(replay_cluster_issue_mask_q[active_cluster][local_pe]),
                        .rd_weight_q(active_row_weight[PE_INDEX]),.rd_bias_q(active_row_bias[PE_INDEX]),
                        .rd_mask_q(active_row_mask[PE_INDEX]),
                        .ram_rd_en(direct_ram_rd_en_q));
                end else if ((local_pe < ACTIVE_BRAM_ROWS_PER_CLUSTER) ||
                    ((local_pe == ACTIVE_BRAM_ROWS_PER_CLUSTER) &&
                     (active_cluster < ACTIVE_EXTRA_BRAM_CLUSTERS))) begin :
                        g_active_row_bram
                    // The BRAM row receives its own copy of the 320-bit write
                    // payload on the same commit edge as copy_weight_local_q.
                    // Its delayed write token consumes the old Q before an
                    // II=1 successor updates this register on that edge.
                    (* keep = "true",
                       equivalent_register_removal = "no",
                       shreg_extract = "no" *)
                    logic [WEIGHT_W-1:0] copy_weight_bram_row_q;

                    // The delayed row write token is the sole validity state.
                    // Sampling the raw payload unconditionally removes the
                    // global commit CE without changing the NBA alignment: a
                    // write still consumes the old Q while this edge captures
                    // the following II=1 payload (or an idle don't-care).
                    always_ff @(posedge clk)
                        copy_weight_bram_row_q <= cluster_write_data;

                    // Exactly one row per production cluster exchanges five
                    // shallow RAMB36s for the corresponding 864 LUTRAMs.  The
                    // module retains the same copy and two-cycle replay ABI.
                    (* keep_hierarchy = "yes" *)
                    v5_p24_compact_active_row_bram #(
                        .LANES(LANES),
                        .BW_W(BW_W),
                        .BW_BIAS(BW_BIAS),
                        .MAX_GROUPS(MAX_GROUPS),
                        .GROUP_ADDR_W(GROUP_ADDR_W)
                    ) u_active_row (
                        .clk(clk),
                        .rst_n(rst_n),
                        .clear(row_clear_q),
                        .wr_en(row_wr_en),
                        .wr_group(copy_group_local_q),
                        .wr_weight(copy_weight_bram_row_q),
                        .wr_bias_en(
                            (row_wr_en && !resident_stage_q && (copy_group_local_q == 0)) || resident_activate),
                        .wr_bias(resident_stage_q ? resident_bias_row_q : copy_bias_local_q),
                        .rd_en(replay_issue_row_q),
                        .rd_group(replay_group_row_q),
                        .rd_mask(replay_cluster_issue_mask_q[
                            active_cluster][local_pe]),
                        // Simulation-only semantic token for the preserved
                        // read/write conflict contract.  Response payload
                        // hardware has no CE and samples every clock.
                        .response_capture_en(
                            replay_cluster_capture_valid_q[active_cluster]),
                        .rd_weight_q(active_row_weight[PE_INDEX]),
                        .rd_bias_q(active_row_bias[PE_INDEX]),
                        .rd_mask_q(active_row_mask[PE_INDEX])
                    );

`ifdef V5_SIM_ASSERTS
                    // synthesis translate_off
                    logic copy_payload_check_q;
                    always_ff @(posedge clk) begin
                        if (!rst_n || clear) begin
                            copy_payload_check_q <= 1'b0;
                        end else begin
                            if (copy_payload_check_q &&
                                (copy_weight_bram_row_q !==
                                 copy_weight_local_q))
                                $fatal(1,
                                    "P24_COMPACT_BRAM_ROW_COPY_WEIGHT_MISMATCH pe=%0d",
                                    PE_INDEX);
                            copy_payload_check_q <=
                                copy_payload_commit_local;
                        end
                    end
                    // synthesis translate_on
`endif
                end else begin : g_active_row_lutram
                    (* keep_hierarchy = "yes" *)
                    v5_p24_compact_active_row_lutram #(
                        .LANES(LANES),
                        .BW_W(BW_W),
                        .BW_BIAS(BW_BIAS),
                        .MAX_GROUPS(MAX_GROUPS),
                        .GROUP_ADDR_W(GROUP_ADDR_W)
                    ) u_active_row (
                        .clk(clk),
                        .rst_n(rst_n),
                        .clear(row_clear_q),
                        .wr_en(row_wr_en),
                        .wr_group(copy_group_local_q),
                        .wr_weight(copy_weight_local_q),
                        .wr_bias_en(
                            (row_wr_en && !resident_stage_q && (copy_group_local_q == 0)) || resident_activate),
                        .wr_bias(resident_stage_q ? resident_bias_row_q : copy_bias_local_q),
                        // The row FF owns the final global-to-local timing
                        // cut; the active row keeps its local slice address.
                        .rd_en(replay_issue_row_q),
                        .rd_group(replay_group_row_q),
                        .rd_mask(replay_cluster_issue_mask_q[
                            active_cluster][local_pe]),
                        // Simulation-only semantic token for the slice-level
                        // read/write conflict contract; it has no synthesized
                        // payload CE load.
                        .response_capture_en(
                            replay_cluster_capture_valid_q[active_cluster]),
                        .rd_weight_q(active_row_weight[PE_INDEX]),
                        .rd_bias_q(active_row_bias[PE_INDEX]),
                        .rd_mask_q(active_row_mask[PE_INDEX])
                    );
                end

                assign replay_rsp_weight[
                    PE_INDEX*WEIGHT_W +: WEIGHT_W] =
                    active_row_weight[PE_INDEX];
                assign replay_rsp_bias[
                    PE_INDEX*BW_BIAS +: BW_BIAS] =
                    active_row_bias[PE_INDEX];
                assign replay_rsp_pe_mask[PE_INDEX] =
                    active_row_mask[PE_INDEX];

`ifdef V5_SIM_ASSERTS
                // synthesis translate_off
                always_ff @(posedge clk) begin
                    if (rst_n && !clear && !row_clear_q &&
                        (replay_issue_row_q !==
                         replay_cluster_issue_valid_q[active_cluster]))
                        $fatal(1,
                            "P24_COMPACT_ROW_ISSUE_PHASE_MISMATCH pe=%0d",
                            PE_INDEX);
                    if (rst_n && !clear && !row_clear_q &&
                        replay_issue_row_q &&
                        (replay_group_row_q !==
                         (replay_cluster_issue_group_q[active_cluster] +
                          (resident_active_bank_q ? GROUP_ADDR_W'(RESIDENT_HALF) : GROUP_ADDR_W'(0)))))
                        $fatal(1,
                            "P24_COMPACT_ROW_ISSUE_GROUP_MISMATCH pe=%0d",
                            PE_INDEX);
                end

                // synthesis translate_on
`endif
            end
        end
    endgenerate

    // The op05 tail rows share the existing narrow staging BRAM and copy
    // pipeline.  Only the final eight active rows are additional storage.
    // Their depth is fixed to the certified op05 geometry (36 groups), which
    // maps each 320-bit row to distributed RAM and avoids consuming the
    // remaining whole-chip block-RAM margin.
    generate
        for (genvar tail_pe = 0; tail_pe < TAIL_PE_COUNT;
             tail_pe = tail_pe + 1) begin : g_op05_tail_active_row
            logic tail_row_wr_en_raw;
            logic tail_row_wr_en;
            // Do not let the canonical tail command token/address escape to
            // all eight physical rows.  These preserved row copies capture
            // the *same* acceptance edge as tail_replay_issue_valid_q and
            // tail_replay_issue_group_q.  The second local token therefore
            // remains phase-identical to tail_replay_capture_valid_q; no
            // replay stage or protocol latency is added.
            (* keep = "true",
               equivalent_register_removal = "no", max_fanout = 2,
               shreg_extract = "no" *)
            logic tail_replay_issue_row_q;
            (* keep = "true",
               equivalent_register_removal = "no", max_fanout = 2,
               shreg_extract = "no" *)
            logic tail_replay_capture_row_q;
            (* keep = "true",
               equivalent_register_removal = "no", max_fanout = 12,
               shreg_extract = "no" *)
            logic [TAIL_GROUP_ADDR_W-1:0] tail_replay_group_row_q;
            // Copy group is captured one stage before commit, on the matching
            // row's issue edge.  At II=1 the row store therefore sees group g
            // while this register concurrently advances to group g+1.
            (* keep = "true",
               equivalent_register_removal = "no", max_fanout = 12,
               shreg_extract = "no" *)
            logic [TAIL_GROUP_ADDR_W-1:0] tail_copy_group_row_q;

            (* keep_hierarchy = "yes", DONT_TOUCH = "true" *)
            v5_p24_local_token_ff u_tail_replay_issue_row_ff (
                .clk(clk),
                .rst_n(rst_n),
                .d(tail_replay_accept),
                .q(tail_replay_issue_row_q)
            );

            (* keep_hierarchy = "yes", DONT_TOUCH = "true" *)
            v5_p24_local_token_ff u_tail_replay_capture_row_ff (
                .clk(clk),
                .rst_n(rst_n),
                .d(tail_replay_issue_row_q),
                .q(tail_replay_capture_row_q)
            );

            // One address copy per row reduces every canonical group bit from
            // a device-spanning tail-array net to eight local slice loads.
            // Payload has no reset because its row issue token is the sole
            // validity state, exactly like tail_replay_issue_group_q.
            always_ff @(posedge clk) begin
                if (tail_replay_accept)
                    tail_replay_group_row_q <=
                        tail_replay_req_group[TAIL_GROUP_ADDR_W-1:0];
                if ((ENABLE_OP05_P24P8_E32 != 0) && copy_issue &&
                    copy_tail_sidecar_q &&
                    (copy_issue_output_q == OUTPUT_COUNT_W'(tail_pe)))
                    tail_copy_group_row_q <=
                        copy_issue_group_q[TAIL_GROUP_ADDR_W-1:0];
            end

            assign tail_row_wr_en_raw =
                (ENABLE_OP05_P24P8_E32 != 0) &&
                copy_commit && copy_tail_sidecar_q &&
                (copy_pipe_output_q == OUTPUT_COUNT_W'(tail_pe));

            // Terminate the global sidecar/output decode beside each tail row.
            // The LUT is transparent, so the copy commit edge and II remain
            // unchanged while the RAM write-enable route becomes row-local.
            (* keep_hierarchy = "yes", DONT_TOUCH = "true" *)
            v5_p24_local_ce_buffer u_tail_row_write_localizer (
                .in_enable(tail_row_wr_en_raw),
                .out_enable(tail_row_wr_en)
            );

            v5_p24_compact_active_row_lutram #(
                .LANES(LANES),
                .BW_W(BW_W),
                .BW_BIAS(BW_BIAS),
                .MAX_GROUPS(TAIL_GROUP_COUNT),
                .GROUP_ADDR_W(TAIL_GROUP_ADDR_W)
            ) u_tail_active_row (
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .wr_en(tail_row_wr_en),
                .wr_group(tail_copy_group_row_q),
                .wr_weight(tail_copy_weight_q),
                .wr_bias_en(tail_row_wr_en &&
                            (tail_copy_group_row_q == '0)),
                .wr_bias(tail_copy_bias_q),
                // The tail response metadata is delayed through issue and
                // capture stages.  Capture the LUTRAM address from that same
                // registered issue token; using the raw accept/group lets an
                // II=1 request for g+1 overwrite the row address before the
                // response register captures group g.
                .rd_en(tail_replay_issue_row_q),
                .rd_group(tail_replay_group_row_q),
                .rd_mask(1'b1),
                // Used only by simulation conflict assertions; response
                // payload registers themselves capture unconditionally.
                .response_capture_en(tail_replay_capture_row_q),
                .rd_weight_q(tail_active_row_weight[tail_pe]),
                .rd_bias_q(tail_active_row_bias[tail_pe]),
                .rd_mask_q(tail_active_row_mask[tail_pe])
            );

            assign tail_replay_rsp_weight[
                tail_pe*WEIGHT_W +: WEIGHT_W] =
                tail_active_row_weight[tail_pe];
            assign tail_replay_rsp_bias[
                tail_pe*BW_BIAS +: BW_BIAS] =
                tail_active_row_bias[tail_pe];
            assign tail_replay_rsp_pe_mask[tail_pe] =
                tail_active_row_mask[tail_pe];

`ifdef V5_SIM_ASSERTS
            // synthesis translate_off
            // Cycle-by-cycle phase proof for the physical replicas.  Group
            // payload is relevant only while the corresponding issue token
            // is valid; otherwise it is deliberately allowed to retain stale
            // data just like the canonical payload register.
            always_ff @(posedge clk) begin
                if (rst_n && !clear) begin
                    if (tail_replay_issue_row_q !==
                        tail_replay_issue_valid_q)
                        $fatal(1,
                            "P24_COMPACT_TAIL_ROW_ISSUE_PHASE_MISMATCH pe=%0d",
                            tail_pe);
                    if (tail_replay_capture_row_q !==
                        tail_replay_capture_valid_q)
                        $fatal(1,
                            "P24_COMPACT_TAIL_ROW_CAPTURE_PHASE_MISMATCH pe=%0d",
                            tail_pe);
                    if (tail_replay_issue_row_q &&
                        (tail_replay_group_row_q !==
                         tail_replay_issue_group_q[
                             TAIL_GROUP_ADDR_W-1:0]))
                        $fatal(1,
                            "P24_COMPACT_TAIL_ROW_GROUP_MISMATCH pe=%0d",
                            tail_pe);
                    if (tail_row_wr_en &&
                        (tail_copy_group_row_q !==
                         copy_pipe_group_q[TAIL_GROUP_ADDR_W-1:0]))
                        $fatal(1,
                            "P24_COMPACT_TAIL_COPY_GROUP_MISMATCH pe=%0d",
                            tail_pe);
                end
            end
            // synthesis translate_on
`endif
        end
    endgenerate

    integer cluster_seq_i;

    // Keep a same-edge sticky fault replica beside the weight cursor.  All
    // five set conditions intentionally mirror protocol_fault_q below.
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            weight_protocol_fault_q <= 1'b0;
        end else if (!idle_cleanup) begin
            if (response_contract_fault || tail_response_contract_fault || bpc_fault)
                weight_protocol_fault_q <= 1'b1;
            if (stage_descriptor_issue &&
                ((stage_descriptor_group_count_q == 0) ||
                 (stage_descriptor_group_count_q > MAX_GROUPS) ||
                 (stage_descriptor_output_count_q == 0) ||
                 (stage_descriptor_output_count_q > PE_COUNT) ||
                 (stage_descriptor_tail_sidecar_q &&
                  ((ENABLE_OP05_P24P8_E32 == 0) ||
                   (stage_descriptor_group_count_q !=
                    GROUP_COUNT_W'(TAIL_GROUP_COUNT)) ||
                   (stage_descriptor_output_count_q !=
                    OUTPUT_COUNT_W'(TAIL_PE_COUNT))))))
                weight_protocol_fault_q <= 1'b1;
            if (weight_store_fire &&
                (weight_store_last != weight_expected_last))
                weight_protocol_fault_q <= 1'b1;
            if (stage_bias_fire &&
                (stage_bias_last != bias_expected_last))
                weight_protocol_fault_q <= 1'b1;
            if (replay_req_valid && active_valid_q && !copy_active_q &&
                (replay_req_group >= active_group_count_q))
                weight_protocol_fault_q <= 1'b1;
            if (tail_replay_req_valid && tail_active_valid_q &&
                !copy_active_q &&
                (tail_replay_req_group >= tail_active_group_count_q))
                weight_protocol_fault_q <= 1'b1;
        end
    end

    // Staged bias is payload rather than architectural state.  Control above
    // prevents the stage from becoming visible before all used rows have been
    // overwritten.  Keeping this writer outside the reset/clear process means
    // reset invalidates visibility without becoming a distributed-memory CE.
    always_ff @(posedge clk) begin : p_staged_bias_payload
        if (stage_bias_payload_write) begin
            staged_bias_memory[bias_pair_q*2] <=
                $signed(stage_bias_data[31:0]);
            if ((bias_pair_q*2 + 1) < staged_output_count_q)
                staged_bias_memory[bias_pair_q*2 + 1] <=
                    $signed(stage_bias_data[63:32]);
        end
    end

    always_ff @(posedge clk) begin
        stage_done <= 1'b0;
        copy_done <= 1'b0;

        if (!rst_n || clear) begin
            stage_descriptor_valid_q <= 1'b0;
            stage_descriptor_group_count_q <= '0;
            stage_descriptor_output_count_q <= '0;
            stage_descriptor_tile_tag_q <= '0;
            stage_descriptor_tail_sidecar_q <= 1'b0;
            stage_active_q <= 1'b0;
            staged_ready_q <= 1'b0;
            weight_done_q <= 1'b0;
            bias_done_q <= 1'b0;
            weight_beat_lane_q <= '0;
            weight_record_q <= '0;
            weight_output_q <= '0;
            weight_group_q <= '0;
            bias_pair_q <= '0;
            last_bias_pair_q <= '0;
            staged_output_count_q <= '0;
            staged_group_count_q <= '0;
            staged_tile_tag_q <= '0;
            staged_tail_sidecar_q <= 1'b0;
            // staged_bias_memory is payload, not architectural state.  The
            // stage cannot become visible until every active bias row has
            // been accepted and bias_done_q is set, so resetting all payload
            // bits only creates a high-fanout reset tree into the distributed
            // memory.  Valid/control state above remains reset and is the
            // sole visibility guard; each used row is overwritten before the
            // next activate_fire.

            copy_active_q <= 1'b0;
            copy_tail_sidecar_q <= 1'b0;
            copy_issue_exhausted_q <= 1'b0;
            copy_issue_record_q <= '0;
            copy_issue_output_q <= '0;
            copy_issue_group_q <= '0;
            copy_pipe_valid_q <= 1'b0;
            copy_pipe_output_q <= '0;
            copy_pipe_group_q <= '0;
            copy_store_valid_q <= 1'b0;
            copy_store_output_q <= '0;
            copy_store_group_q <= '0;

            active_valid_q <= 1'b0;
            active_pe_mask_q <= '0;
            active_group_count_q <= '0;
            active_tile_tag_q <= '0;
            active_epoch_q <= 1'b0;
            tail_active_valid_q <= 1'b0;
            tail_active_group_count_q <= '0;
            tail_active_tile_tag_q <= '0;
            tail_active_epoch_q <= 1'b0;
            tail_replay_issue_valid_q <= 1'b0;
            tail_replay_capture_valid_q <= 1'b0;
            tail_replay_rsp_valid_q <= 1'b0;
            tail_replay_issue_group_q <= '0;
            tail_replay_pending_group_q <= '0;
            tail_replay_pending_last_q <= 1'b0;
            tail_replay_pending_tag_q <= '0;
            tail_replay_rsp_group <= '0;
            tail_replay_rsp_last_group <= 1'b0;
            tail_replay_rsp_tile_tag <= '0;
            replay_issue_valid_q <= 1'b0;
            replay_issue_group_q <= '0;
            replay_issue_last_group_q <= 1'b0;
            replay_issue_tile_tag_q <= '0;
            replay_rsp_valid_q <= 1'b0;
            replay_read_pending_q <= 1'b0;
            replay_pending_group_q <= '0;
            replay_pending_last_group_q <= 1'b0;
            replay_pending_tile_tag_q <= '0;
            replay_pending_epoch_q <= 1'b0;
            replay_cluster_issue_valid_q <= '0;
            replay_cluster_capture_valid_q <= '0;
            for (cluster_seq_i = 0;
                 cluster_seq_i < LOCAL_CLUSTER_COUNT;
                 cluster_seq_i = cluster_seq_i + 1) begin
                replay_cluster_issue_group_q[cluster_seq_i] <= '0;
                replay_cluster_issue_last_q[cluster_seq_i] <= 1'b0;
                replay_cluster_issue_tag_q[cluster_seq_i] <= '0;
                replay_cluster_issue_mask_q[cluster_seq_i] <= '0;
                replay_cluster_issue_epoch_q[cluster_seq_i] <= 1'b0;
                replay_cluster_capture_group_q[cluster_seq_i] <= '0;
                replay_cluster_capture_last_q[cluster_seq_i] <= 1'b0;
                replay_cluster_capture_tag_q[cluster_seq_i] <= '0;
                replay_cluster_capture_epoch_q[cluster_seq_i] <= 1'b0;
            end
            replay_rsp_group <= '0;
            replay_rsp_last_group <= 1'b0;
            replay_rsp_tile_tag <= '0;
            protocol_fault_q <= 1'b0;

            staged_weight_beats <= '0;
            staged_bias_beats <= '0;
            staged_weight_records <= '0;
            copied_records <= '0;
            conservative_copy_cycles <= '0;
            replay_requests <= '0;
            replay_backpressure_cycles <= '0;
        end else if (idle_cleanup) begin
            // Normal owner hand-off is deliberately not a full clear.  The
            // idle-cleanup assertion below proves that every producer and
            // response token has already drained.  Stale memory/cursor state
            // is unreachable once these two qualifiers are invalidated and
            // is overwritten by the next descriptor/activate sequence.
            staged_ready_q <= 1'b0;
            active_valid_q <= 1'b0;
            tail_active_valid_q <= 1'b0;
        end else begin
            // Fixed two-cycle response pipeline.  The paired operator reserves
            // its activation/result slots on replay_accept, so neither row
            // stage has a downstream-ready term in its CE cone.
            replay_rsp_valid_q <= replay_read_pending_q;
            if (replay_read_pending_q) begin
                replay_rsp_group <= replay_pending_group_q;
                replay_rsp_last_group <= replay_pending_last_group_q;
                replay_rsp_tile_tag <= replay_pending_tile_tag_q;
            end

            replay_issue_valid_q <= replay_accept;
            replay_read_pending_q <= replay_issue_fire;
            tail_replay_issue_valid_q <= tail_replay_accept;
            tail_replay_capture_valid_q <= tail_replay_issue_valid_q;
            tail_replay_rsp_valid_q <= tail_replay_capture_valid_q;
            if (tail_replay_accept)
                tail_replay_issue_group_q <= tail_replay_req_group;
            if (tail_replay_issue_valid_q) begin
                tail_replay_pending_group_q <=
                    tail_replay_issue_group_q;
                tail_replay_pending_last_q <=
                    (tail_replay_issue_group_q ==
                     tail_active_group_count_q - 1'b1);
                tail_replay_pending_tag_q <= tail_active_tile_tag_q;
            end
            if (tail_replay_capture_valid_q) begin
                tail_replay_rsp_group <= tail_replay_pending_group_q;
                tail_replay_rsp_last_group <=
                    tail_replay_pending_last_q;
                tail_replay_rsp_tile_tag <= tail_replay_pending_tag_q;
            end
            replay_cluster_issue_valid_q <=
                {LOCAL_CLUSTER_COUNT{replay_accept}};
            replay_cluster_capture_valid_q <=
                replay_cluster_issue_valid_q;
            if (replay_accept) begin
                replay_issue_group_q <= replay_req_group;
                replay_issue_last_group_q <=
                    (replay_req_group == active_group_count_q - 1'b1);
                replay_issue_tile_tag_q <= active_tile_tag_q;
                for (cluster_seq_i = 0;
                     cluster_seq_i < LOCAL_CLUSTER_COUNT;
                     cluster_seq_i = cluster_seq_i + 1) begin
                    replay_cluster_issue_group_q[cluster_seq_i] <=
                        replay_req_group;
                    replay_cluster_issue_last_q[cluster_seq_i] <=
                        (replay_req_group ==
                         active_group_count_q - 1'b1);
                    replay_cluster_issue_tag_q[cluster_seq_i] <=
                        active_tile_tag_q;
                    replay_cluster_issue_mask_q[cluster_seq_i] <=
                        active_pe_mask_q[
                            cluster_seq_i*LOCAL_PE_COUNT +:
                            LOCAL_PE_COUNT];
                    replay_cluster_issue_epoch_q[cluster_seq_i] <=
                        active_epoch_q;
                end
            end
            if (replay_issue_fire) begin
                replay_pending_group_q <= replay_issue_group_q;
                replay_pending_last_group_q <=
                    replay_issue_last_group_q;
                replay_pending_tile_tag_q <= replay_issue_tile_tag_q;
                replay_pending_epoch_q <= active_epoch_q;
            end
            for (cluster_seq_i = 0;
                 cluster_seq_i < LOCAL_CLUSTER_COUNT;
                 cluster_seq_i = cluster_seq_i + 1) begin
                if (replay_cluster_issue_valid_q[cluster_seq_i]) begin
                    replay_cluster_capture_group_q[cluster_seq_i] <=
                        replay_cluster_issue_group_q[cluster_seq_i];
                    replay_cluster_capture_last_q[cluster_seq_i] <=
                        replay_cluster_issue_last_q[cluster_seq_i];
                    replay_cluster_capture_tag_q[cluster_seq_i] <=
                        replay_cluster_issue_tag_q[cluster_seq_i];
                    replay_cluster_capture_epoch_q[cluster_seq_i] <=
                        replay_cluster_issue_epoch_q[cluster_seq_i];
                end
            end

            if (response_contract_fault || tail_response_contract_fault || bpc_fault)
                protocol_fault_q <= 1'b1;

            if (stage_begin_accept) begin
                stage_descriptor_valid_q <= 1'b1;
                stage_descriptor_group_count_q <= stage_begin_group_count;
                stage_descriptor_output_count_q <= stage_begin_output_count;
                stage_descriptor_tile_tag_q <= stage_begin_tile_tag;
                stage_descriptor_tail_sidecar_q <=
                    (ENABLE_OP05_P24P8_E32 != 0) &&
                    stage_begin_tail_sidecar;
            end

            if (stage_descriptor_issue) begin
                stage_descriptor_valid_q <= 1'b0;
                if ((stage_descriptor_group_count_q == 0) ||
                    (stage_descriptor_group_count_q > MAX_GROUPS) ||
                    (stage_descriptor_output_count_q == 0) ||
                    (stage_descriptor_output_count_q > PE_COUNT) ||
                    (stage_descriptor_tail_sidecar_q &&
                     ((ENABLE_OP05_P24P8_E32 == 0) ||
                      (stage_descriptor_group_count_q !=
                       GROUP_COUNT_W'(TAIL_GROUP_COUNT)) ||
                      (stage_descriptor_output_count_q !=
                       OUTPUT_COUNT_W'(TAIL_PE_COUNT))))) begin
                    protocol_fault_q <= 1'b1;
                end else begin
                    stage_active_q <= 1'b1;
                    staged_ready_q <= 1'b0;
                    weight_done_q <= 1'b0;
                    bias_done_q <= 1'b0;
                    weight_beat_lane_q <= '0;
                    weight_record_q <= '0;
                    weight_output_q <= '0;
                    weight_group_q <= '0;
                    bias_pair_q <= '0;
                    last_bias_pair_q <= OUTPUT_COUNT_W'(
                        (stage_descriptor_output_count_q - 1'b1) >> 1);
                    staged_output_count_q <=
                        stage_descriptor_output_count_q;
                    staged_group_count_q <=
                        stage_descriptor_group_count_q;
                    staged_tile_tag_q <= stage_descriptor_tile_tag_q;
                    staged_tail_sidecar_q <=
                        stage_descriptor_tail_sidecar_q;
                    // Copy cursors are independent of the currently-active
                    // replay tile.  Initialize them during the long staging
                    // window so activate_fire only toggles copy ownership and
                    // cannot become a late reset path into these registers.
                    copy_issue_exhausted_q <= 1'b0;
                    copy_issue_record_q <= '0;
                    copy_issue_output_q <= '0;
                    copy_issue_group_q <= '0;
                end
            end

            // Count physical ingress independently of decoded record retirement.
            if (stage_weight_fire)
                staged_weight_beats <= staged_weight_beats + 64'd1;
            if (weight_store_fire) begin
                if (weight_store_last != weight_expected_last)
                    protocol_fault_q <= 1'b1;
                if ((ENABLE_BPC_STAGE != 0) || (weight_beat_lane_q == WEIGHT_STRIPES-1)) begin
                    weight_beat_lane_q <= '0;
                    staged_weight_records <=
                        staged_weight_records + 64'd1;
                    // Retire the row cursor independently of exact-tile
                    // completion.  On the final record these next cursor
                    // values are intentionally one-past-end and are never
                    // consumed because weight_done_q removes READY on the
                    // following cycle.  Keeping exact-last out of the cursor
                    // reset/enable cone prevents staged_output_count_q from
                    // reaching weight_group_q while preserving one accepted
                    // AXI beat per cycle and the original LAST check.
                    weight_record_q <= weight_record_q + 1'b1;
                    if (weight_group_q == GROUP_ADDR_W'(
                            staged_group_count_q - 1'b1)) begin
                        weight_group_q <= '0;
                        weight_output_q <= weight_output_q + 1'b1;
                    end else begin
                        weight_group_q <= weight_group_q + 1'b1;
                    end
                    if (weight_expected_last)
                        weight_done_q <= 1'b1;
                end else begin
                    weight_beat_lane_q <= weight_beat_lane_q + 1'b1;
                end
            end

            if (stage_bias_fire) begin
                staged_bias_beats <= staged_bias_beats + 64'd1;
                if (stage_bias_last != bias_expected_last)
                    protocol_fault_q <= 1'b1;
                if (bias_expected_last)
                    bias_done_q <= 1'b1;
                else
                    bias_pair_q <= bias_pair_q + 1'b1;
            end

            if (stage_active_q && weight_done_q && bias_done_q) begin
                stage_active_q <= 1'b0;
                staged_ready_q <= 1'b1;
                stage_done <= 1'b1;
            end

            if (resident_activate) begin
                // The final direct write has drained before any replay can
                // issue. Bias commits on the next edge, before the row read.
                active_valid_q <= 1'b1;
                active_pe_mask_q <= output_count_to_mask(staged_output_count_q);
                active_group_count_q <= staged_group_count_q;
                active_tile_tag_q <= staged_tile_tag_q;
                active_epoch_q <= ~active_epoch_q;
                tail_active_valid_q <= 1'b0;
                staged_ready_q <= 1'b0;
                copy_active_q <= 1'b0;
                copy_pipe_valid_q <= 1'b0;
                copy_store_valid_q <= 1'b0;
                copy_done <= 1'b1;
            end else if (activate_fire) begin
                copy_active_q <= 1'b1;
                copy_tail_sidecar_q <= staged_tail_sidecar_q;
                copy_pipe_valid_q <= 1'b0;
                copy_store_valid_q <= 1'b0;
                if (staged_tail_sidecar_q)
                    tail_active_valid_q <= 1'b0;
                else begin
                    active_valid_q <= 1'b0;
                    // A new main generation invalidates any older tail
                    // generation before the fresh P8 sidecar is copied.
                    tail_active_valid_q <= 1'b0;
                end
            end else if (copy_active_q) begin
                copy_pipe_valid_q <= copy_issue;
                copy_store_valid_q <= copy_commit;
                if (copy_issue) begin
                    copy_pipe_output_q <= copy_issue_output_q;
                    copy_pipe_group_q <= copy_issue_group_q;
                    if ((copy_issue_output_q ==
                         refill_output_count - 1'b1) &&
                        (copy_issue_group_q == GROUP_ADDR_W'(
                            staged_group_count_q - 1'b1))) begin
                        copy_issue_exhausted_q <= 1'b1;
                    end else begin
                        copy_issue_record_q <= copy_issue_record_q + 1'b1;
                        if (copy_issue_group_q == GROUP_ADDR_W'(
                                staged_group_count_q - 1'b1)) begin
                            copy_issue_group_q <= '0;
                            copy_issue_output_q <=
                                copy_issue_output_q + 1'b1;
                        end else begin
                            copy_issue_group_q <=
                                copy_issue_group_q + 1'b1;
                        end
                    end
                end
                if (copy_commit) begin
                    copy_store_output_q <= copy_pipe_output_q;
                    copy_store_group_q <= copy_pipe_group_q;
                    if (copy_tail_sidecar_q) begin
                        tail_copy_weight_q <= copy_weight_data;
                        tail_copy_bias_q <=
                            staged_bias_memory[copy_pipe_output_q];
                    end
                end

                conservative_copy_cycles <=
                    conservative_copy_cycles + 64'd1;
                if (copy_store_valid_q) begin
                    copied_records <= copied_records + refill_records_committed;
                    if (copy_last_commit) begin
                        copy_active_q <= 1'b0;
                        staged_ready_q <= 1'b0;
                        if (copy_tail_sidecar_q) begin
                            tail_active_valid_q <= 1'b1;
                            tail_active_group_count_q <=
                                staged_group_count_q;
                            tail_active_tile_tag_q <= staged_tile_tag_q;
                            tail_active_epoch_q <= ~tail_active_epoch_q;
                        end else begin
                            active_valid_q <= 1'b1;
                            active_pe_mask_q <= output_count_to_mask(
                                staged_output_count_q);
                            active_group_count_q <= staged_group_count_q;
                            active_tile_tag_q <= staged_tile_tag_q;
                            active_epoch_q <= ~active_epoch_q;
                        end
                        copy_done <= 1'b1;
                    end
                end
            end else begin
                copy_pipe_valid_q <= 1'b0;
                copy_store_valid_q <= 1'b0;
            end

            if (replay_req_valid && active_valid_q && !copy_active_q &&
                (replay_req_group >= active_group_count_q))
                protocol_fault_q <= 1'b1;
            if (tail_replay_req_valid && tail_active_valid_q &&
                !copy_active_q &&
                (tail_replay_req_group >= tail_active_group_count_q))
                protocol_fault_q <= 1'b1;

            if (replay_accept) begin
                replay_requests <= replay_requests + 64'd1;
            end
            if (replay_rsp_valid_q && !replay_rsp_ready)
                replay_backpressure_cycles <=
                    replay_backpressure_cycles + 64'd1;
        end
    end

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic replay_issue_hold_q;
    logic [GROUP_ADDR_W-1:0] held_issue_group_q;
    logic held_issue_last_q;
    logic [TILE_TAG_W-1:0] held_issue_tag_q;
    logic replay_pending_shadow_q;
    logic [GROUP_ADDR_W-1:0] replay_pending_group_shadow_q;
    logic replay_pending_last_shadow_q;
    logic [TILE_TAG_W-1:0] replay_pending_tag_shadow_q;
    integer assert_cluster_i;

    initial begin
        if (((ENABLE_NATIVE48_PINGPONG != 0) && (ENABLE_NATIVE48_PINGPONG != 1)) ||
            ((ENABLE_NATIVE48_PINGPONG != 0) && !NATIVE48_GEOMETRY) ||
            ((PE_COUNT != 24) && (PE_COUNT != 8)) ||
            LANES != 32 || BW_W != 10 ||
            BW_BIAS != 32 || BW_ACC != 32 || MAX_GROUPS < 1 ||
            MAX_GROUPS > 128 || WEIGHT_STRIPES != 5 ||
            RESPONSE_BANKS != 4 ||
            (PE_COUNT % RESPONSE_BANKS) != 0 ||
            ACTIVE_BRAM_ROWS_PER_CLUSTER < 0 ||
            ACTIVE_BRAM_ROWS_PER_CLUSTER > LOCAL_PE_COUNT ||
            ACTIVE_EXTRA_BRAM_CLUSTERS < 0 ||
            ACTIVE_EXTRA_BRAM_CLUSTERS > LOCAL_CLUSTER_COUNT ||
            ((ACTIVE_EXTRA_BRAM_CLUSTERS != 0) &&
             (ACTIVE_BRAM_ROWS_PER_CLUSTER == LOCAL_PE_COUNT)) ||
            ACTIVE_BRAM_ROW_COUNT !=
                LOCAL_CLUSTER_COUNT*ACTIVE_BRAM_ROWS_PER_CLUSTER +
                ACTIVE_EXTRA_BRAM_CLUSTERS ||
            MAX_RECORDS != PE_COUNT*MAX_GROUPS ||
            ((ENABLE_OP05_P24P8_E32 != 0) &&
             (ENABLE_OP05_P24P8_E32 != 1)) ||
            (ENABLE_OP05_P24P8_E32 != 0) ||
            (TAIL_PE_COUNT != 8) || (TAIL_GROUP_COUNT != 36))
            $fatal(1, "P24_COMPACT_STATIC_CONTRACT_MISMATCH");
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            replay_issue_hold_q <= 1'b0;
            held_issue_group_q <= '0;
            held_issue_last_q <= 1'b0;
            held_issue_tag_q <= '0;
            replay_pending_shadow_q <= 1'b0;
            replay_pending_group_shadow_q <= '0;
            replay_pending_last_shadow_q <= 1'b0;
            replay_pending_tag_shadow_q <= '0;
        end else begin
            if (weight_protocol_fault_q !== protocol_fault_q)
                $fatal(1, "P24_COMPACT_WEIGHT_FAULT_REPLICA_MISMATCH");
            if (stage_descriptor_issue &&
                ((stage_descriptor_group_count_q == 0) ||
                 (stage_descriptor_group_count_q > MAX_GROUPS) ||
                 (stage_descriptor_output_count_q == 0) ||
                 (stage_descriptor_output_count_q > PE_COUNT) ||
                 (stage_descriptor_tail_sidecar_q &&
                  ((ENABLE_OP05_P24P8_E32 == 0) ||
                   (stage_descriptor_group_count_q !=
                    GROUP_COUNT_W'(TAIL_GROUP_COUNT)) ||
                   (stage_descriptor_output_count_q !=
                    OUTPUT_COUNT_W'(TAIL_PE_COUNT))))))
                $fatal(1, "P24_COMPACT_BAD_DESCRIPTOR");
            if (weight_store_fire &&
                (weight_store_last != weight_expected_last))
                $fatal(1, "P24_COMPACT_BAD_WEIGHT_LAST");
            if (stage_bias_fire &&
                (stage_bias_last != bias_expected_last))
                $fatal(1, "P24_COMPACT_BAD_BIAS_LAST");
            if (stage_bias_payload_write !== stage_bias_fire)
                $fatal(1,
                    "P24_COMPACT_BIAS_PAYLOAD_ADMISSION_MISMATCH");
            if (replay_req_valid && active_valid_q && !copy_active_q &&
                (replay_req_group >= active_group_count_q))
                $fatal(1, "P24_COMPACT_REPLAY_GROUP_OOB");
            if (stage_begin_accept && stage_weight_ready)
                $fatal(1, "P24_COMPACT_DESCRIPTOR_CUT_BYPASSED");
            if (replay_accept && !replay_issue_valid_q &&
                replay_issue_fire)
                $fatal(1, "P24_COMPACT_REPLAY_ISSUE_CUT_BYPASSED");
            if (replay_issue_hold_q &&
                (!replay_issue_valid_q ||
                 (replay_issue_group_q !== held_issue_group_q) ||
                 (replay_issue_last_group_q !== held_issue_last_q) ||
                 (replay_issue_tile_tag_q !== held_issue_tag_q)))
                $fatal(1, "P24_COMPACT_REPLAY_ISSUE_CHANGED_WHILE_STALLED");
            replay_issue_hold_q <= replay_issue_valid_q &&
                                   !replay_issue_fire;
            if (replay_issue_valid_q && !replay_issue_fire) begin
                held_issue_group_q <= replay_issue_group_q;
                held_issue_last_q <= replay_issue_last_group_q;
                held_issue_tag_q <= replay_issue_tile_tag_q;
            end
            if (response_contract_fault)
                $fatal(1,
                    "P24_COMPACT_RESERVED_RESPONSE_NOT_ACCEPTED group=%0d tag=%0d",
                    replay_rsp_group, replay_rsp_tile_tag);
            if (tail_response_contract_fault)
                $fatal(1,
                    "P24_COMPACT_TAIL_RESERVED_RESPONSE_NOT_ACCEPTED group=%0d tag=%0d",
                    tail_replay_rsp_group, tail_replay_rsp_tile_tag);
            if (replay_rsp_valid_q !== replay_pending_shadow_q)
                $fatal(1,
                    "P24_COMPACT_FIXED_LATENCY_VALID_MISMATCH rsp=%0b expected=%0b",
                    replay_rsp_valid_q, replay_pending_shadow_q);
            if (replay_rsp_valid_q &&
                ((replay_rsp_group !== replay_pending_group_shadow_q) ||
                 (replay_rsp_last_group !== replay_pending_last_shadow_q) ||
                 (replay_rsp_tile_tag !== replay_pending_tag_shadow_q)))
                $fatal(1,
                    "P24_COMPACT_FIXED_LATENCY_METADATA_MISMATCH");

            for (assert_cluster_i = 0;
                 assert_cluster_i < LOCAL_CLUSTER_COUNT;
                 assert_cluster_i = assert_cluster_i + 1) begin
                if (replay_cluster_issue_valid_q[assert_cluster_i] !==
                    replay_issue_valid_q)
                    $fatal(1,
                        "P24_COMPACT_CLUSTER_ISSUE_PHASE_MISMATCH cluster=%0d",
                        assert_cluster_i);
                if (replay_cluster_capture_valid_q[assert_cluster_i] !==
                    replay_read_pending_q)
                    $fatal(1,
                        "P24_COMPACT_CLUSTER_CAPTURE_PHASE_MISMATCH cluster=%0d",
                        assert_cluster_i);
                if (replay_cluster_issue_valid_q[assert_cluster_i] &&
                    ((replay_cluster_issue_group_q[assert_cluster_i] !==
                      replay_issue_group_q) ||
                     (replay_cluster_issue_last_q[assert_cluster_i] !==
                      replay_issue_last_group_q) ||
                     (replay_cluster_issue_tag_q[assert_cluster_i] !==
                      replay_issue_tile_tag_q) ||
                     (replay_cluster_issue_epoch_q[assert_cluster_i] !==
                      active_epoch_q)))
                    $fatal(1,
                        "P24_COMPACT_CLUSTER_ISSUE_TOKEN_MISMATCH cluster=%0d",
                        assert_cluster_i);
                if (replay_cluster_capture_valid_q[assert_cluster_i] &&
                    ((replay_cluster_capture_group_q[assert_cluster_i] !==
                      replay_pending_group_q) ||
                     (replay_cluster_capture_last_q[assert_cluster_i] !==
                      replay_pending_last_group_q) ||
                     (replay_cluster_capture_tag_q[assert_cluster_i] !==
                      replay_pending_tile_tag_q) ||
                     (replay_cluster_capture_epoch_q[assert_cluster_i] !==
                      replay_pending_epoch_q) ||
                     (replay_cluster_capture_epoch_q[assert_cluster_i] !==
                      active_epoch_q)))
                    $fatal(1,
                        "P24_COMPACT_CLUSTER_CAPTURE_TOKEN_MISMATCH cluster=%0d",
                        assert_cluster_i);
            end

            replay_pending_shadow_q <= replay_read_pending_q;
            if (replay_read_pending_q) begin
                replay_pending_group_shadow_q <= replay_pending_group_q;
                replay_pending_last_shadow_q <= replay_pending_last_group_q;
                replay_pending_tag_shadow_q <= replay_pending_tile_tag_q;
            end
        end
    end

    // `clear` is normally a transaction-boundary operation.  The parent
    // controller must wait for staging/copy/response drain; the sole
    // exception is an explicit fault abort qualified by fault_abort_clear.
    always_ff @(posedge clk) begin
        if (rst_n && fault_abort_clear && !clear)
            $fatal(1, "P24_COMPACT_FAULT_ABORT_WITHOUT_CLEAR");
        if (rst_n && clear && !fault_abort_clear &&
             (stage_descriptor_valid_q || stage_active_q || copy_active_q ||
              replay_issue_valid_q || replay_read_pending_q ||
               tail_replay_issue_valid_q ||
               tail_replay_capture_valid_q ||
               tail_replay_rsp_valid_q ||
               (|replay_cluster_issue_valid_q) ||
              (|replay_cluster_capture_valid_q) ||
               replay_rsp_valid_q))
            $fatal(1, "P24_COMPACT_CLEAR_WHILE_ACTIVE");
        if (rst_n && idle_cleanup &&
             (stage_descriptor_valid_q || stage_active_q || copy_active_q ||
              replay_issue_valid_q || replay_read_pending_q ||
               tail_replay_issue_valid_q ||
               tail_replay_capture_valid_q ||
               tail_replay_rsp_valid_q ||
               (|replay_cluster_issue_valid_q) ||
              (|replay_cluster_capture_valid_q) ||
              replay_rsp_valid_q || protocol_fault_q))
            $fatal(1, "P24_COMPACT_IDLE_CLEANUP_WHILE_ACTIVE");
        if (rst_n && idle_cleanup &&
            (stage_begin_valid || activate_valid || replay_req_valid ||
             tail_replay_req_valid))
            $fatal(1, "P24_COMPACT_HANDSHAKE_PRESENT_DURING_IDLE_CLEANUP");
        if (rst_n && !clear && tail_replay_accept &&
            (|(tail_replay_req_group >> TAIL_GROUP_ADDR_W)))
            $fatal(1, "P24_COMPACT_TAIL_REPLAY_GROUP_NOT_NARROW");
        if (rst_n && !clear && copy_commit &&
            copy_tail_sidecar_q &&
            (|(copy_pipe_group_q >> TAIL_GROUP_ADDR_W)))
            $fatal(1, "P24_COMPACT_TAIL_COPY_GROUP_NOT_NARROW");
        // copy_last_commit is the second registered tail stage.  The final
        // issue has already raised exhausted and both upstream valid stages
        // have naturally drained; no group-count-dependent override is
        // permitted back into copy_pipe_valid_q/copy_store_valid_q.
        if (rst_n && copy_last_commit &&
            (copy_issue || copy_commit || copy_pipe_valid_q))
            $fatal(1, "P24_COMPACT_COPY_TAIL_NOT_DRAINED");
    end
    // synthesis translate_on
`endif
endmodule
`timescale 1ns/1ps

// Active-weight LUTRAM depth decomposition for the production profile.
// Preserve the active-weight slice's registered write-address and synchronous
// read contract while decomposing a 72-entry memory into 64+8 entries.
// This is a supporting FPGA mapping experiment, not a claimed paper method.
module v5_p24_compact_active_weight_slice_lutram #(
    parameter integer SLICE_W = 40,
    parameter integer MAX_GROUPS = 72,
    parameter integer GROUP_ADDR_W = $clog2(MAX_GROUPS)
)(
    input logic clk, rst_n, clear,
    input logic wr_en,
    input logic [GROUP_ADDR_W-1:0] wr_group,
    input logic [SLICE_W-1:0] wr_data,
    input logic [GROUP_ADDR_W-1:0] rd_group,
    input logic response_capture_en,
    output logic [SLICE_W-1:0] rd_data_q
);
    logic wr_en_q;
    logic [GROUP_ADDR_W-1:0] wr_group_q;

    // Same D-only hardware token and simulation reset behavior as baseline.
    v5_p24_local_token_ff u_write_token_ff (
        .clk(clk), .rst_n(rst_n), .d(wr_en), .q(wr_en_q)
    );
    always_ff @(posedge clk) begin
        if (wr_en)
            wr_group_q <= wr_group;
    end
    generate
        if(MAX_GROUPS==128 && GROUP_ADDR_W==7) begin : g_protected_halves
            // Copy and replay cannot access the same resident half. Each
            // half therefore uses one shared read/write address, enabling
            // native single-port LUTRAM rather than duplicated read ports.
            wire head_write=wr_en_q && !wr_group_q[6];
            wire tail_write=wr_en_q && wr_group_q[6];
            wire [5:0] head_address=head_write ? wr_group_q[5:0] : rd_group[5:0];
            wire [5:0] tail_address=tail_write ? wr_group_q[5:0] : rd_group[5:0];
            (* ram_style="distributed" *) logic [SLICE_W-1:0] head[0:63],tail[0:63];
            always_ff @(posedge clk) begin
                if(head_write) head[head_address]<=wr_data;
                if(tail_write) tail[tail_address]<=wr_data;
                rd_data_q<=rd_group[6] ? tail[tail_address] : head[head_address];
            end
`ifdef V5_SIM_ASSERTS
            // synthesis translate_off
            always_ff @(posedge clk)
                if(rst_n && !clear && wr_en_q && response_capture_en && (wr_group_q[6]==rd_group[6]))
                    $fatal(1,"PROTECTED_WEIGHT_HALF_CONFLICT");
            // synthesis translate_on
`endif
        end else if (MAX_GROUPS > 64 && MAX_GROUPS <= 128 && GROUP_ADDR_W == 7) begin : g_split
            localparam integer TAIL_DEPTH = MAX_GROUPS - 64;
            localparam integer TAIL_ADDR_W = (TAIL_DEPTH <= 1) ? 1 : $clog2(TAIL_DEPTH);
            (* ram_style = "distributed" *) logic [SLICE_W-1:0] head [0:63];
            (* ram_style = "distributed" *) logic [SLICE_W-1:0] tail [0:TAIL_DEPTH-1];
            always_ff @(posedge clk) begin
                if (wr_en_q && !wr_group_q[6])
                    head[wr_group_q[5:0]] <= wr_data;
                if (wr_en_q && wr_group_q[6])
                    tail[wr_group_q[TAIL_ADDR_W-1:0]] <= wr_data;
                rd_data_q <= rd_group[6] ? tail[rd_group[TAIL_ADDR_W-1:0]]
                                        : head[rd_group[5:0]];
            end
        end else begin : g_original_geometry
            // The shared store also instantiates small tail rows. Preserve
            // their geometry instead of widening or indexing a negative tail.
            (* ram_style = "distributed", ram_decomp = "area" *)
            logic [SLICE_W-1:0] memory [0:MAX_GROUPS-1];
            always_ff @(posedge clk) begin
                if (wr_en_q)
                    memory[wr_group_q] <= wr_data;
                rd_data_q <= memory[rd_group];
            end
        end
    endgenerate

`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && !clear && wr_en_q && response_capture_en && (wr_group_q == rd_group))
            $fatal(1, "DEPTH_COMPOSED_READ_WRITE_CONFLICT");
        if (rst_n && !clear && wr_en_q && wr_group_q >= MAX_GROUPS)
            $fatal(1, "DEPTH_COMPOSED_WRITE_OOB");
        if (rst_n && !clear && response_capture_en && rd_group >= MAX_GROUPS)
            $fatal(1, "DEPTH_COMPOSED_READ_OOB");
    end
    // synthesis translate_on
`endif
endmodule
