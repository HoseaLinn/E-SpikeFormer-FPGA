`timescale 1ns/1ps

module v5_conv_stem16_tap4_weight_bank #(
    parameter integer BW_W = 10,
    parameter integer RGB_C = 3,
    parameter integer GROUPS = 14,
    parameter integer GROUP_ADDR_W = (GROUPS <= 1) ? 1 : $clog2(GROUPS)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [GROUP_ADDR_W-1:0] wr_group,
    input  logic [RGB_C*BW_W-1:0] wr_data,
    input  logic rd_en,
    input  logic [GROUP_ADDR_W-1:0] rd_group,
    output logic [RGB_C*BW_W-1:0] rd_data_q
);
    (* ram_style = "distributed", ram_decomp = "area" *)
    logic [RGB_C*BW_W-1:0] memory [0:GROUPS-1];

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[wr_group] <= wr_data;
        // The issue-valid pipeline is the architectural qualifier; payload is
        // don't-care outside it.  Unconditional local capture removes the
        // shared issue enable from 64 banks of RAMD32 output registers without
        // changing the fixed one-cycle distributed-RAM read contract.
        rd_data_q <= memory[rd_group];
    end
endmodule

// One cursor is kept beside each pair of output channels.  Its preload state
// and its issue-group state each fan out to only eight distributed RAMs
// (2 outputs x 4 tap lanes).  Eight preserved instances therefore cut both
// former 64-way cursor replicas without recreating the original chip-wide
// group/output/lane routes or inserting a protocol cycle.
module v5_conv_stem16_tap4_weight_pair_cursor #(
    parameter integer OUT_C = 16,
    parameter integer K = 7,
    parameter integer GROUPS = 14,
    parameter integer OC_W = (OUT_C <= 1) ? 1 : $clog2(OUT_C),
    parameter integer TAP_ADDR_W = (K*K <= 1) ? 1 : $clog2(K*K),
    parameter integer GROUP_ADDR_W =
        (GROUPS <= 1) ? 1 : $clog2(GROUPS)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic wr_fire,
    input  logic issue_restart,
    input  logic issue_advance,
    output logic [OC_W-1:0] write_out_q,
    output logic [TAP_ADDR_W-1:0] write_tap_q,
    output logic [GROUP_ADDR_W-1:0] write_group_q,
    output logic [1:0] write_lane_q,
    output logic [GROUP_ADDR_W-1:0] issue_group_q
);
    // Prevent equivalent-register folding across the eight pair instances;
    // this preservation is what bounds each cursor's physical RAM fanout.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [OC_W-1:0] write_out_state_q;
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [TAP_ADDR_W-1:0] write_tap_state_q;
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [GROUP_ADDR_W-1:0] write_group_state_q;
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [1:0] write_lane_state_q;
    // The read cursor still has one architectural copy per output pair, but
    // the RAM address pins inside that pair may receive synthesis-created
    // physical replicas.  Keeping the old DONT_TOUCH here prevented exactly
    // that replication and left each bit driving hundreds of LUTRAM pins.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [GROUP_ADDR_W-1:0] issue_group_state_q;

    assign write_out_q = write_out_state_q;
    assign write_tap_q = write_tap_state_q;
    assign write_group_q = write_group_state_q;
    assign write_lane_q = write_lane_state_q;
    assign issue_group_q = issue_group_state_q;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            write_out_state_q <= '0;
            write_tap_state_q <= '0;
            write_group_state_q <= '0;
            write_lane_state_q <= '0;
        end else if (wr_fire) begin
            if (write_tap_state_q == K*K-1) begin
                write_tap_state_q <= '0;
                write_group_state_q <= '0;
                write_lane_state_q <= '0;
                if (write_out_state_q == OUT_C-1)
                    write_out_state_q <= '0;
                else
                    write_out_state_q <= write_out_state_q + 1'b1;
            end else begin
                write_tap_state_q <= write_tap_state_q + 1'b1;
                if ((!write_group_state_q[0] &&
                     (write_lane_state_q == 3)) ||
                    (write_group_state_q[0] &&
                     (write_lane_state_q == 2))) begin
                    write_group_state_q <= write_group_state_q + 1'b1;
                    write_lane_state_q <= '0;
                end else begin
                    write_lane_state_q <= write_lane_state_q + 1'b1;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || issue_restart)
            issue_group_state_q <= '0;
        else if (issue_advance)
            issue_group_state_q <= issue_group_state_q + 1'b1;
    end
endmodule


// Four-bank, non-replicated image store.  A linear image address is mapped to
// bank addr[1:0] and local address addr>>2.  Four adjacent horizontal taps
// therefore read four distinct banks in one clock.
module v5_conv_stem16_tap4_image_bank #(
    parameter integer BW_X = 10,
    parameter integer RGB_C = 3,
    parameter integer DEPTH = 12544,
    parameter integer ADDR_W = $clog2(DEPTH)
)(
    input  logic clk,
    input  logic wr_en,
    input  logic [ADDR_W-1:0] wr_addr,
    input  logic [RGB_C*BW_X-1:0] wr_data,
    input  logic rd_en,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [RGB_C*BW_X-1:0] rd_data_q
);
    (* ram_style = "block", cascade_height = 1 *)
    logic [RGB_C*BW_X-1:0] memory [0:DEPTH-1];
    logic [RGB_C*BW_X-1:0] image_read_payload_q;

    always_ff @(posedge clk) begin
        if (wr_en)
            memory[wr_addr] <= wr_data;
        // The consumer carries lane validity in a separate registered token.
        // Reading every cycle keeps row/column/group validity out of the BRAM
        // EN pin; invalid padding data is never architecturally consumed.
        image_read_payload_q <= memory[rd_addr];
        rd_data_q <= image_read_payload_q;
    end
endmodule


// Drop-in experimental replacement for v5_conv_stem16_snn_core.
//
// The external preload/result/packed-record/counter ABI is identical.  The
// 7x7 kernel is issued as two groups per kernel row (4+3 taps), reducing 49
// tap issue clocks to 14 group issue clocks per output position.  This file is
// used by the production hierarchy when the tap4 Stem path is enabled.
module v5_conv_stem16_tap4_snn_core #(
    parameter integer NATIVE_INPUT_DSP = 0,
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
    input  logic hold,          // Pause between two positions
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
    localparam integer TAP_LANES = 4;
    localparam integer GROUPS_PER_ROW = 2;
    localparam integer GROUPS = K * GROUPS_PER_ROW;
    localparam integer IMAGE_BANKS = 4;
    localparam integer IMAGE_BANK_DEPTH =
        (IMAGE_PIXELS + IMAGE_BANKS - 1) / IMAGE_BANKS;
    localparam integer IMAGE_LOCAL_ADDR_W = $clog2(IMAGE_BANK_DEPTH);
    localparam integer OC_W = $clog2(OUT_C);
    localparam integer TAP_ADDR_W = $clog2(K*K);
    localparam integer GROUP_ADDR_W = $clog2(GROUPS);
    localparam integer WEIGHT_WRITE_FAMILIES = 8;
    localparam integer WEIGHT_OUTS_PER_FAMILY =
        (OUT_C + WEIGHT_WRITE_FAMILIES - 1) / WEIGHT_WRITE_FAMILIES;

    typedef enum logic [2:0] {
        S_IDLE,
        S_COMMAND,
        S_COMMAND_BASE,
        S_POSITION_START,
        S_ISSUE,
        S_WAIT_VECTOR,
        S_DRAIN_RESULTS
    } state_t;
    state_t state;

    logic [IMAGE_BANKS-1:0] image_bank_wr_en;
    logic [IMAGE_BANKS-1:0] image_bank_rd_en;
    logic [IMAGE_LOCAL_ADDR_W-1:0]
        image_bank_rd_addr [0:IMAGE_BANKS-1];
    logic [RGB_C*BW_X-1:0]
        image_bank_rd_data [0:IMAGE_BANKS-1];

    logic signed [BW_ACC-1:0] bias_mem [0:OUT_C-1];

    logic [OC_W-1:0] weight_write_out_q;
    logic [TAP_ADDR_W-1:0] weight_write_tap_q;
    logic [GROUP_ADDR_W-1:0] weight_write_group_q;
    logic [1:0] weight_write_lane_q;
    logic [WEIGHT_ADDR_W-1:0] weight_expected_addr_q;
    logic [TAP_LANES-1:0] weight_bank_wr_en [0:OUT_C-1];
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [GROUP_ADDR_W-1:0]
        weight_bank_write_group [0:OUT_C-1][0:TAP_LANES-1];
    // Eight pair-local cursors preserve the same-cycle preload/read protocol
    // while bounding every cursor output to two outputs (eight RAMs).
    (* keep = "true", dont_touch = "true" *)
    logic [WEIGHT_WRITE_FAMILIES-1:0] weight_family_wr_fire;
    logic [OC_W-1:0]
        weight_family_write_out_q [0:WEIGHT_WRITE_FAMILIES-1];
    logic [TAP_ADDR_W-1:0]
        weight_family_write_tap_q [0:WEIGHT_WRITE_FAMILIES-1];
    logic [GROUP_ADDR_W-1:0]
        weight_family_write_group_q [0:WEIGHT_WRITE_FAMILIES-1];
    logic [1:0]
        weight_family_write_lane_q [0:WEIGHT_WRITE_FAMILIES-1];
    logic [GROUP_ADDR_W-1:0]
        weight_family_issue_group_q [0:WEIGHT_WRITE_FAMILIES-1];
    logic [RGB_C*BW_W-1:0]
        weight_bank_rd_data [0:OUT_C-1][0:TAP_LANES-1];
    // Each physical distributed weight bank owns an equivalent issue cursor.
    // One bank maps to roughly thirty RAMD32 address loads; sharing even a
    // pair-local cursor still created a 240-load physical route.  Preserve the
    // 64 architectural copies so every cursor remains local to one bank.
    (* keep = "true", equivalent_register_removal = "no",
       max_fanout = 32, shreg_extract = "no" *)
    logic [GROUP_ADDR_W-1:0]
        weight_bank_issue_group_q [0:OUT_C-1][0:TAP_LANES-1];

    logic [OUTPUT_POS_W-1:0] position_q;
    // Capture the externally qualified command before touching the position
    // counters.  This keeps the supervisor lease/start route out of the
    // position_q arithmetic and adds only one command-startup clock.
    logic [15:0] command_row_start_q;
    logic [15:0] command_row_count_q;
    logic [15:0] output_row_q;
    logic [15:0] output_col_q;
    logic [15:0] last_output_row_q;
    logic [GROUP_ADDR_W-1:0] issue_group_q;
    logic [GROUP_ADDR_W-1:0] issue_group_read_q;
    logic signed [17:0] issue_row_origin_q;
    logic signed [17:0] issue_col_origin_q;
    logic signed [17:0] position_row_origin_q;
    logic signed [17:0] position_col_origin_q;
    // This cursor advances by constants after command setup.  Forcing its
    // one-time constant multiply into fabric avoids consuming a DSP followed
    // by a long carry chain on the per-position timing path.
    (* use_dsp = "no" *)
    logic signed [18:0] position_pixel_base_q;
    // Linear address of lane zero for the group currently being issued.  The
    // position-start wall computes the stride/padding product once; the II=1
    // issue loop then advances by only the two constant tap-group strides.
    // This keeps output coordinates and the 224-wide row multiply away from
    // every physical image-RAM address pin.
    logic signed [18:0] issue_pixel_base_q;
    logic issue_valid;
    logic issue_valid_q;
    logic issue_valid_d2,issue_last_d2;
    logic [TAP_LANES-1:0] issue_lane_valid_d2;
    logic [1:0] issue_lane_bank_d2 [0:TAP_LANES-1];
    logic [OUT_C*TAP_LANES*RGB_C*BW_W-1:0] weight_group_d2;

    logic issue_last_q;

    logic [TAP_LANES-1:0] issue_lane_valid;
    logic [1:0] issue_lane_bank [0:TAP_LANES-1];
    logic [1:0] issue_lane_bank_q [0:TAP_LANES-1];
    logic [TAP_LANES-1:0] issue_lane_valid_q;
    logic [TAP_LANES*RGB_C*BW_X-1:0] pixel_group;
    logic [OUT_C*TAP_LANES*RGB_C*BW_W-1:0] weight_group;
    logic [OUT_C*BW_ACC-1:0] bias_vector;

    logic datapath_position_start_q;
    // 2026-09-17: a command has at most65536 rows,112 positions/row,
    // and fewer than64 clocks/position including serialized completion.
    // The command-reset counters fit32 bits; the diagnostic ports stay64.
    logic [31:0] command_total_cycles_q;
    logic [31:0] command_mac_cycles_q;
    assign total_cycles = {32'd0, command_total_cycles_q};
    assign mac_cycles = {32'd0, command_mac_cycles_q};
    logic datapath_position_busy;
    logic datapath_accumulation_done;
    logic [OUTPUT_POS_W-1:0] result_position_q;       // position of the result still in the last two stages
    logic datapath_group_ready;
    logic [$clog2(GROUPS+1)-1:0] datapath_accepted_groups;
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

    integer lane_row_calc;
    integer lane_col_calc;
    integer lane_pixel_address_calc;
    integer lane_index;
    integer capture_lane_index;
    integer bank_index;
    integer pack_index;

    assign busy = (state != S_IDLE);
    assign issue_valid = (state == S_ISSUE);
    assign serializer_last_fire = serialize_active_q &&
                                  (serialize_lane_q == OUT_C-1);

    // Accept preload commands at the original idle edge. Retain their payload
    // through the following RAM write edge, including a simultaneous start.
    // The command pipeline removes supervisor logic from local bank write enables.
    logic image_command_valid_q, weight_command_valid_q, bias_command_valid_q;
    logic [IMAGE_ADDR_W-1:0] owned_image_wr_addr;
    logic [3*BW_X-1:0] owned_image_wr_data;
    logic [WEIGHT_ADDR_W-1:0] owned_weight_wr_addr;
    logic [3*BW_W-1:0] owned_weight_wr_data;
    logic [$clog2(OUT_C)-1:0] owned_bias_wr_addr;
    logic signed [BW_ACC-1:0] owned_bias_wr_data;
    wire owned_image_wr_valid = rst_n && image_command_valid_q;
    wire owned_weight_wr_valid = rst_n && weight_command_valid_q;
    wire owned_bias_wr_valid = rst_n && bias_command_valid_q;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            image_command_valid_q <= 1'b0;
            weight_command_valid_q <= 1'b0;
            bias_command_valid_q <= 1'b0;
        end else begin
            image_command_valid_q <= (state == S_IDLE) && image_wr_valid;
            weight_command_valid_q <= (state == S_IDLE) && weight_wr_valid;
            bias_command_valid_q <= (state == S_IDLE) && bias_wr_valid;
            if ((state == S_IDLE) && image_wr_valid) begin
                owned_image_wr_addr <= image_wr_addr;
                owned_image_wr_data <= image_wr_data;
            end
            if ((state == S_IDLE) && weight_wr_valid) begin
                owned_weight_wr_addr <= weight_wr_addr;
                owned_weight_wr_data <= weight_wr_data;
            end
            if ((state == S_IDLE) && bias_wr_valid) begin
                owned_bias_wr_addr <= bias_wr_addr;
                owned_bias_wr_data <= bias_wr_data;
            end
        end
    end

    always_comb begin
        image_bank_wr_en = '0;
        if (owned_image_wr_valid)
            image_bank_wr_en[owned_image_wr_addr[1:0]] = 1'b1;

        image_bank_rd_en = '0;
        for (bank_index = 0; bank_index < IMAGE_BANKS;
             bank_index = bank_index + 1)
            image_bank_rd_addr[bank_index] = '0;

        issue_lane_valid = '0;
        for (lane_index = 0; lane_index < TAP_LANES;
             lane_index = lane_index + 1) begin
            lane_row_calc =
                integer'($signed(issue_row_origin_q)) +
                integer'(issue_group_q >> 1);
            lane_col_calc =
                integer'($signed(issue_col_origin_q)) +
                (issue_group_q[0] ? 4 : 0) + lane_index;
            lane_pixel_address_calc =
                integer'($signed(issue_pixel_base_q)) + lane_index;
            issue_lane_valid[lane_index] =
                !(issue_group_q[0] && (lane_index == 3)) &&
                (lane_row_calc >= 0) && (lane_row_calc < IN_H) &&
                (lane_col_calc >= 0) && (lane_col_calc < IN_W);
            issue_lane_bank[lane_index] =
                lane_pixel_address_calc[1:0];
            // Four consecutive lanes always form a permutation of the four
            // image banks.  Drive every bank address unconditionally and use
            // geometric validity only on its read enable.  An invalid padding
            // lane's address is don't-care; keeping that predicate out of the
            // address mux removes the row/column certificate from BRAM ADDR.
            image_bank_rd_addr[issue_lane_bank[lane_index]] =
                IMAGE_LOCAL_ADDR_W'(lane_pixel_address_calc >>> 2);
            if (issue_lane_valid[lane_index]) begin
                image_bank_rd_en[issue_lane_bank[lane_index]] = issue_valid;
            end
        end

        pixel_group = '0;
        for (lane_index = 0; lane_index < TAP_LANES;
             lane_index = lane_index + 1)
            if (issue_lane_valid_d2[lane_index])
                pixel_group[lane_index*RGB_C*BW_X +: RGB_C*BW_X] =
                    image_bank_rd_data[issue_lane_bank_d2[lane_index]];

        weight_group = '0;
        bias_vector = '0;
        for (pack_index = 0; pack_index < OUT_C;
             pack_index = pack_index + 1) begin
            bias_vector[pack_index*BW_ACC +: BW_ACC] =
                bias_mem[pack_index];
            for (lane_index = 0; lane_index < TAP_LANES;
                 lane_index = lane_index + 1)
                if (!(issue_group_read_q[0] && (lane_index == 3)))
                    weight_group[
                        (pack_index*TAP_LANES+lane_index)*RGB_C*BW_W
                        +: RGB_C*BW_W] =
                        weight_bank_rd_data[pack_index][lane_index];
        end
    end

    generate
        genvar image_bank;
        for (image_bank = 0; image_bank < IMAGE_BANKS;
             image_bank = image_bank + 1) begin : g_image_bank
            v5_conv_stem16_tap4_image_bank #(
                .BW_X(BW_X),
                .RGB_C(RGB_C),
                .DEPTH(IMAGE_BANK_DEPTH),
                .ADDR_W(IMAGE_LOCAL_ADDR_W)
            ) u_image_bank (
                .clk(clk),
                .wr_en(image_bank_wr_en[image_bank]),
                .wr_addr(owned_image_wr_addr[IMAGE_ADDR_W-1:2]),
                .wr_data(owned_image_wr_data),
                .rd_en(image_bank_rd_en[image_bank]),
                .rd_addr(image_bank_rd_addr[image_bank]),
                .rd_data_q(image_bank_rd_data[image_bank])
            );
        end

        genvar weight_family;
        for (weight_family = 0;
             weight_family < WEIGHT_WRITE_FAMILIES;
             weight_family = weight_family + 1) begin : g_weight_write_family
            assign weight_family_wr_fire[weight_family] =
                owned_weight_wr_valid;

            (* keep_hierarchy = "yes" *)
            v5_conv_stem16_tap4_weight_pair_cursor #(
                .OUT_C(OUT_C),
                .K(K),
                .GROUPS(GROUPS),
                .OC_W(OC_W),
                .TAP_ADDR_W(TAP_ADDR_W),
                .GROUP_ADDR_W(GROUP_ADDR_W)
            ) u_pair_cursor (
                .clk(clk),
                .rst_n(rst_n),
                .wr_fire(weight_family_wr_fire[weight_family]),
                .issue_restart(state == S_POSITION_START),
                .issue_advance((state == S_ISSUE) &&
                               (issue_group_q != GROUPS-1)),
                .write_out_q(
                    weight_family_write_out_q[weight_family]),
                .write_tap_q(
                    weight_family_write_tap_q[weight_family]),
                .write_group_q(
                    weight_family_write_group_q[weight_family]),
                .write_lane_q(
                    weight_family_write_lane_q[weight_family]),
                .issue_group_q(
                    weight_family_issue_group_q[weight_family])
            );
        end

        genvar weight_out;
        genvar weight_lane;
        for (weight_out = 0; weight_out < OUT_C;
             weight_out = weight_out + 1) begin : g_weight_out
            localparam integer WEIGHT_WRITE_FAMILY =
                weight_out / WEIGHT_OUTS_PER_FAMILY;
            // A10: preserve the accepted command edge while keeping the data
            // driver local to this output's four tap banks.
            (* keep="true", dont_touch="true", shreg_extract="no" *)
            logic [3*BW_W-1:0] weight_wr_data_local_q;
            // The existing registered command qualifies the following RAM
            // write. Capture payload each edge so global owner/READY does not
            // drive 16 wide local data clock enables. Invalid data is unused.
            always_ff @(posedge clk) begin
                weight_wr_data_local_q <= weight_wr_data;
            end
            for (weight_lane = 0; weight_lane < TAP_LANES;
                 weight_lane = weight_lane + 1) begin : g_weight_lane
                assign weight_bank_wr_en[weight_out][weight_lane] =
                    weight_family_wr_fire[WEIGHT_WRITE_FAMILY] &&
                    (weight_family_write_out_q[WEIGHT_WRITE_FAMILY] ==
                     OC_W'(weight_out)) &&
                    (weight_family_write_lane_q[WEIGHT_WRITE_FAMILY] ==
                     2'(weight_lane));
                // Mirror the pair cursor locally so a write-address bit only
                // reaches this bank's RAMD32 slices.  Both cursors evaluate
                // the same old-state predicate, so this edge still writes the
                // current record before advancing to the next group.
                always_ff @(posedge clk) begin
                    if (!rst_n) begin
                        weight_bank_write_group[
                            weight_out][weight_lane] <= '0;
                    end else if (weight_family_wr_fire[
                                     WEIGHT_WRITE_FAMILY]) begin
                        if (weight_family_write_tap_q[
                                WEIGHT_WRITE_FAMILY] == K*K-1) begin
                            weight_bank_write_group[
                                weight_out][weight_lane] <= '0;
                        end else if ((
                            !weight_bank_write_group[
                                weight_out][weight_lane][0] &&
                            (weight_family_write_lane_q[
                                WEIGHT_WRITE_FAMILY] == 3)) || (
                            weight_bank_write_group[
                                weight_out][weight_lane][0] &&
                            (weight_family_write_lane_q[
                                WEIGHT_WRITE_FAMILY] == 2))) begin
                            weight_bank_write_group[
                                weight_out][weight_lane] <=
                                weight_bank_write_group[
                                    weight_out][weight_lane] + 1'b1;
                        end
                    end
                end
                v5_conv_stem16_tap4_weight_bank #(
                    .BW_W(BW_W),
                    .RGB_C(RGB_C),
                    .GROUPS(GROUPS),
                    .GROUP_ADDR_W(GROUP_ADDR_W)
                ) u_weight_bank (
                    .clk(clk),
                    .wr_en(weight_bank_wr_en[weight_out][weight_lane]),
                    .wr_group(
                        weight_bank_write_group[weight_out][weight_lane]),
                    .wr_data(weight_wr_data_local_q),
                    .rd_en(issue_valid),
                    .rd_group(
                        weight_bank_issue_group_q[weight_out][weight_lane]),
                    .rd_data_q(
                        weight_bank_rd_data[weight_out][weight_lane])
                );
            end
        end
    endgenerate

    // Mirror the central issue transition at each physical weight bank.  The
    // replicated cursors change on exactly the same edges as issue_group_q,
    // so this is a placement cut only: it adds neither a command nor a data
    // cycle and keeps every RAM read address bit-exact.
    always_ff @(posedge clk) begin : p_weight_bank_local_issue_group
        integer local_out;
        integer local_lane;

        if (!rst_n) begin
            for (local_out = 0; local_out < OUT_C;
                 local_out = local_out + 1)
                for (local_lane = 0; local_lane < TAP_LANES;
                     local_lane = local_lane + 1)
                    weight_bank_issue_group_q[local_out][local_lane] <= '0;
        end else if (state == S_POSITION_START) begin
            for (local_out = 0; local_out < OUT_C;
                 local_out = local_out + 1)
                for (local_lane = 0; local_lane < TAP_LANES;
                     local_lane = local_lane + 1)
                    weight_bank_issue_group_q[local_out][local_lane] <= '0;
        end else if ((state == S_ISSUE) &&
                     (issue_group_q != GROUPS-1)) begin
            for (local_out = 0; local_out < OUT_C;
                 local_out = local_out + 1)
                for (local_lane = 0; local_lane < TAP_LANES;
                     local_lane = local_lane + 1)
                    weight_bank_issue_group_q[local_out][local_lane] <=
                        weight_bank_issue_group_q[local_out][local_lane] +
                        1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (owned_bias_wr_valid)
            bias_mem[owned_bias_wr_addr] <= owned_bias_wr_data;

        if (!rst_n) begin
            issue_valid_q <= 1'b0;
            issue_last_q <= 1'b0;
            issue_group_read_q <= '0;
            issue_lane_valid_q <= '0;
            for (capture_lane_index = 0;
                 capture_lane_index < TAP_LANES;
                 capture_lane_index = capture_lane_index + 1)
                issue_lane_bank_q[capture_lane_index] <= '0;
        end else begin
            issue_valid_q <= issue_valid;
            issue_last_q <= issue_valid && (issue_group_q == GROUPS-1);
            if (issue_valid) begin
                issue_group_read_q <= issue_group_q;
                issue_lane_valid_q <= issue_lane_valid;
                for (capture_lane_index = 0;
                     capture_lane_index < TAP_LANES;
                     capture_lane_index = capture_lane_index + 1)
                    issue_lane_bank_q[capture_lane_index] <=
                        issue_lane_bank[capture_lane_index];
            end
        end
    end

    // ZCU102 20261009: match the native image BRAM output stage with its
    // lane/order tokens and weight payload. No change to arithmetic or order.
    always_ff @(posedge clk)begin
        issue_valid_d2 <= rst_n && issue_valid_q;
        issue_last_d2 <= issue_last_q;
        issue_lane_valid_d2 <= issue_lane_valid_q;
        for(integer lane=0;lane<TAP_LANES;lane++)
            issue_lane_bank_d2[lane] <= issue_lane_bank_q[lane];
        weight_group_d2 <= weight_group;
    end

    // Sequential output-major/tap-major preload cursor, augmented with the
    // physical group/lane destination.  No runtime division or modulo decode
    // is used for the weight banks.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            weight_write_out_q <= '0;
            weight_write_tap_q <= '0;
            weight_write_group_q <= '0;
            weight_write_lane_q <= '0;
            weight_expected_addr_q <= '0;
        end else if (owned_weight_wr_valid) begin
            if (weight_write_tap_q == K*K-1) begin
                weight_write_tap_q <= '0;
                weight_write_group_q <= '0;
                weight_write_lane_q <= '0;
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
                if ((!weight_write_group_q[0] &&
                     (weight_write_lane_q == 3)) ||
                    (weight_write_group_q[0] &&
                     (weight_write_lane_q == 2))) begin
                    weight_write_group_q <= weight_write_group_q + 1'b1;
                    weight_write_lane_q <= '0;
                end else begin
                    weight_write_lane_q <= weight_write_lane_q + 1'b1;
                end
            end
        end
    end

    v5_rgb_stem16_tap4_datapath #(
        .NATIVE_INPUT_DSP(NATIVE_INPUT_DSP),
        .BW_X(BW_X),
        .BW_W(BW_W),
        .BW_ACC(BW_ACC),
        .OUT_C(OUT_C),
        .RGB_C(RGB_C),
        .TAP_LANES(TAP_LANES),
        .GROUPS(GROUPS),
        .OUT_SHIFT(OUT_SHIFT)
    ) u_tap4_datapath (
        .clk(clk),
        .rst_n(rst_n),
        .clear(1'b0),
        .position_start(datapath_position_start_q),
        .bias_vec(bias_vector),
        .position_busy(datapath_position_busy), .accumulation_done(datapath_accumulation_done),
        .group_valid(issue_valid_d2),
        .group_ready(datapath_group_ready),
        .group_last(issue_last_d2),
        .pixel_q6_vec(pixel_group),
        .weight_q6_vec(weight_group_d2),
        .accepted_groups(datapath_accepted_groups),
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
            command_total_cycles_q <= 32'd0;
            command_mac_cycles_q <= 32'd0;
            position_q <= '0;
            command_row_start_q <= '0;
            command_row_count_q <= '0;
            output_row_q <= '0;
            output_col_q <= '0;
            last_output_row_q <= '0;
            issue_group_q <= '0;
            issue_row_origin_q <= '0;
            issue_col_origin_q <= '0;
            issue_pixel_base_q <= '0;
            position_row_origin_q <= '0;
            position_col_origin_q <= '0;
            position_pixel_base_q <= '0;
            datapath_position_start_q <= 1'b0;
            serialize_active_q <= 1'b0;
            serialize_lane_q <= '0;
            serialize_position_q <= '0;
            serialize_q6_q <= '0;
            serialize_spike_q <= '0;
        end else begin
            if (state != S_IDLE)
                command_total_cycles_q <= command_total_cycles_q + 32'd1;
            if (issue_valid_d2 && datapath_group_ready)
                command_mac_cycles_q <= command_mac_cycles_q + 32'd1;

            // Datapath payload is registered and remains stable until its next
            // result.  Capture it without a valid-dependent CE; serialize_active
            // is still the sole architectural validity token and position stays
            // frozen in the conditional block below.
            serialize_q6_q <= datapath_result_q6;
            serialize_spike_q <= datapath_result_spike;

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
                serialize_position_q <= result_position_q;
                output_wr_valid <= 1'b1;
                output_wr_addr <= result_position_q;
                output_wr_data <= {48'd0, datapath_result_spike};
            end

            unique case (state)
                S_IDLE: begin
                    if (start) begin
                        command_total_cycles_q <= 32'd0;
                        command_mac_cycles_q <= 32'd0;
                        command_row_start_q <= cfg_out_row_start;
                        command_row_count_q <= cfg_out_row_count;
                        state <= S_COMMAND;
                    end
                end

                S_COMMAND: begin
                    position_q <= OUTPUT_POS_W'(
                        $unsigned(command_row_start_q) * OUT_W);
                    output_row_q <= command_row_start_q;
                    output_col_q <= '0;
                    last_output_row_q <= command_row_start_q +
                                         command_row_count_q - 1'b1;
                    position_row_origin_q <= 18'(
                        ($signed({1'b0, command_row_start_q}) * STRIDE) -
                        PAD);
                    position_col_origin_q <= 18'(-PAD);
                    state <= S_COMMAND_BASE;
                end

                S_COMMAND_BASE: begin
                    position_pixel_base_q <= 19'(
                        ($signed(position_row_origin_q) * IN_W) +
                        $signed(position_col_origin_q));
                    state <= S_POSITION_START;
                end

                S_POSITION_START: if (!hold) begin
                    datapath_position_start_q <= 1'b1;
                    issue_group_q <= '0;
                    // The state already dedicates this clock to position
                    // setup.  Capture the stride/padding coordinate bases here
                    // so output_row/column never drive a BRAM address during
                    // the following II=1 group issue sequence.
                    issue_row_origin_q <= position_row_origin_q;
                    issue_col_origin_q <= position_col_origin_q;
                    issue_pixel_base_q <= position_pixel_base_q;
                    state <= S_ISSUE;
                end

                S_ISSUE: begin
                    if (issue_group_q == GROUPS-1) begin
                        state <= S_WAIT_VECTOR;
                    end else begin
                        issue_group_q <= issue_group_q + 1'b1;
                        issue_pixel_base_q <= issue_pixel_base_q +
                            (issue_group_q[0] ?
                             (IN_W - TAP_LANES) : TAP_LANES);
                    end
                end

                S_WAIT_VECTOR: begin
                    if (datapath_accumulation_done) begin
                        result_position_q <= position_q;
                        if ((output_row_q == last_output_row_q) &&
                            (output_col_q == OUT_W-1)) begin
                            state <= S_DRAIN_RESULTS;
                        end else begin
                            position_q <= position_q + 1'b1;
                            if (output_col_q == OUT_W-1) begin
                                output_col_q <= '0;
                                output_row_q <= output_row_q + 1'b1;
                                position_row_origin_q <=
                                    position_row_origin_q + STRIDE;
                                position_col_origin_q <= 18'(-PAD);
                                position_pixel_base_q <=
                                    position_pixel_base_q +
                                    ((STRIDE * IN_W) -
                                     ((OUT_W - 1) * STRIDE));
                            end else begin
                                output_col_q <= output_col_q + 1'b1;
                                position_col_origin_q <=
                                    position_col_origin_q + STRIDE;
                                position_pixel_base_q <=
                                    position_pixel_base_q + STRIDE;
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
            (STRIDE != 2) || (PAD != 3) || (GROUPS != 14) ||
            (OUT_SHIFT != 6))
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: unsupported geometry");
    end

    always_ff @(posedge clk) begin
        integer a;
        integer b;
        if (rst_n && start && (state != S_IDLE))
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: start while busy");
        if (rst_n && start && (state == S_IDLE) &&
            ((cfg_out_row_count == 0) ||
             (cfg_out_row_start >= OUT_H) ||
             (({1'b0, cfg_out_row_start} +
               {1'b0, cfg_out_row_count}) > OUT_H)))
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: invalid row range");
        if (rst_n && (state != S_IDLE) &&
            (image_wr_valid || weight_wr_valid || bias_wr_valid))
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: store write while busy");
        if (rst_n && owned_weight_wr_valid &&
            (owned_weight_wr_addr != weight_expected_addr_q))
            $fatal(1,
                "STEM16_TAP4_WEIGHT_WRITE_ADDRESS_MISMATCH got=%0d expected=%0d",
                owned_weight_wr_addr, weight_expected_addr_q);
        if (rst_n && owned_weight_wr_valid) begin
            for (integer local_family = 0;
                 local_family < WEIGHT_WRITE_FAMILIES;
                 local_family = local_family + 1)
                if ((weight_family_write_out_q[local_family] !=
                     weight_write_out_q) ||
                    (weight_family_write_tap_q[local_family] !=
                     weight_write_tap_q) ||
                    (weight_family_write_group_q[local_family] !=
                     weight_write_group_q) ||
                    (weight_family_write_lane_q[local_family] !=
                     weight_write_lane_q))
                    $fatal(1,
                        "v5_conv_stem16_tap4_snn_core: pair preload cursor phase mismatch family=%0d",
                        local_family);
            for (integer local_out = 0; local_out < OUT_C;
                 local_out = local_out + 1)
                for (integer local_lane = 0;
                     local_lane < TAP_LANES;
                     local_lane = local_lane + 1) begin
                    if (weight_bank_write_group[
                            local_out][local_lane] != weight_write_group_q)
                        $fatal(1,
                            "v5_conv_stem16_tap4_snn_core: local preload address phase mismatch");
                    if (weight_bank_wr_en[local_out][local_lane] !=
                        ((weight_write_out_q == OC_W'(local_out)) &&
                         (weight_write_lane_q == 2'(local_lane))))
                        $fatal(1,
                            "v5_conv_stem16_tap4_snn_core: local preload write-select phase mismatch");
                end
        end
        if (rst_n && issue_valid_d2 && !datapath_group_ready)
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: group backpressure");
        if (rst_n && datapath_result_valid && serialize_active_q)
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: result queue overflow");
        if (rst_n && issue_valid) begin
            for (a = 0; a < TAP_LANES; a = a + 1)
                for (b = a + 1; b < TAP_LANES; b = b + 1)
                    if (issue_lane_bank[a] == issue_lane_bank[b])
                        $fatal(1,
                            "v5_conv_stem16_tap4_snn_core: image bank permutation collision lanes=%0d,%0d",
                            a, b);
            if (issue_group_q[0] && issue_lane_valid[3])
                $fatal(1,
                    "v5_conv_stem16_tap4_snn_core: tail lane not zero");
            for (integer local_out = 0; local_out < OUT_C;
                 local_out = local_out + 1)
                for (integer local_lane = 0;
                     local_lane < TAP_LANES;
                     local_lane = local_lane + 1)
                    if (weight_bank_issue_group_q[
                            local_out][local_lane] != issue_group_q)
                        $fatal(1,
                            "v5_conv_stem16_tap4_snn_core: local weight address phase mismatch");
        end
        if (rst_n && done && !result_valid)
            $fatal(1,
                "v5_conv_stem16_tap4_snn_core: early done");
    end
    // synthesis translate_on
`endif
endmodule
