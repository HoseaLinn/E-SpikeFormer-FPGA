`timescale 1ns/1ps
// Exact logical tile-address translation; missing weight keys fail closed.
module v8_bitplane_axi_reader #(
    parameter integer DOMAIN = 0,
    parameter integer AXI_ADDR_W = 32,
    parameter integer MAX_BURST_BEATS = 16,
    parameter integer COUNT_W = 16,
    parameter integer MAX_OUTSTANDING_BURSTS = 1,
    parameter integer ENABLE_ZCU102_FFN_CACHE = 1,
    parameter integer ZCU102_CACHE_BANKS = 8,
    parameter integer ENABLE_ZCU102_CONV_CACHE = 1,
    parameter integer ZCU102_CONV_CACHE_BANKS = 4
)(
    input  logic clk,
    input  logic rst_n,
    input  logic clear,

    input  logic cmd_valid,
    output logic cmd_ready,
    input  logic [63:0] cmd_addr,
    input  logic [COUNT_W-1:0] cmd_beats,

    output logic beat_valid,
    input  logic beat_ready,
    output logic [63:0] beat_data,
    output logic beat_last,
    output logic [COUNT_W-1:0] beat_index,
    output logic beat_error,

    output logic busy,
    output logic done,
    output logic fault,
    output logic [63:0] commands_accepted,
    output logic [63:0] bursts_issued,
    output logic [63:0] beats_forwarded,
    input  tri0 table_we,               // run-time weight table, written only while idle
    input  tri0 [9:0] table_addr,
    input  tri0 [127:0] table_data,
    output logic [63:0] output_backpressure_cycles,
    output logic [63:0] descriptor_plan_cycles,

    output logic [AXI_ADDR_W-1:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready
);

    // Dual-representation ROM contains both original and transformed tiles.
    // Keep these bounds and the Conv address width bound to the ROM manifest.
    // 2026-09-17: include the four appended op20/op21 tile keys. Leaving
    // the old endpoint here sends transformed logical addresses as raw DDR
    // reads; extending only ROWS is insufficient. Local tests cover every key.
    // DW25 adds38 independently keyed tiles, while retaining every A10 key.
    localparam integer ROWS = (DOMAIN == 0) ? 397 : 2455;
    localparam logic [31:0] WEIGHT_BASE = (DOMAIN == 0) ? 32'h20000000 : 32'h20200000;
    localparam logic [31:0] WEIGHT_BYTES = (DOMAIN == 0) ? 32'd2074240 : 32'd6168960;
    localparam bit USE_CERTIFIED_HASH=1;
    // Separate domains retain independent immutable models and capacities.
    localparam bit CACHE_ENABLED = (DOMAIN==0) ?
        (ENABLE_ZCU102_CONV_CACHE!=0) : (ENABLE_ZCU102_FFN_CACHE!=0);
    localparam integer CACHE_BANKS = (DOMAIN==0) ? ZCU102_CONV_CACHE_BANKS : ZCU102_CACHE_BANKS;
    localparam integer CACHE_ROW_W = (DOMAIN==0) ? 9 : 12;
    typedef enum logic [3:0] {IDLE, FETCH, ROM_PIPE, DECIDE, COMPARE, ISSUE, WAIT_DATA, FAILED,HASH_CAPTURE} state_t;
    (* fsm_encoding = "one_hot" *) state_t state_q;
    logic [12:0] low_q, high_q;
    logic [13:0] midpoint_sum;
    logic [12:0] midpoint;
    logic [47:0] key_q;
    logic [95:0] rom_data, rom_data_raw;
    logic [18:0] cache_map_data_pipe;
    logic key_equal_q, key_less_q, search_exhausted_q;
    logic [12:0] midpoint_plus_q, midpoint_minus_q;
    logic lookup_fault_q;
    logic cache_eligible_q;
    logic [11:0] cache_row_q;
    logic [17:0] cache_base_q;
    wire [18:0] cache_map_data;
    wire [18:0] hash_cache_data;
    wire [11:0] hash_row_raw;
    logic [11:0] hash_row_pipe;
    wire hash_valid_raw;
    logic hash_valid_pipe;
    (* keep="true", equivalent_register_removal="no", max_fanout=8, shreg_extract="no" *)
    logic rom_pipe_en_q;
    wire [95:0] hash_data_raw;
    generate
        if(USE_CERTIFIED_HASH)begin:g_hash_lookup
            v8_zcu102_certified_weight_lookup #(.DOMAIN(DOMAIN)) map(
                .clk(clk),.key(key_q),.data(hash_data_raw),.cache_data(hash_cache_data),
                .logical_row(hash_row_raw),.valid(hash_valid_raw),
                .fetch_en(state_q == FETCH),.pipe_en(rom_pipe_en_q),
                .table_we(table_we),.table_addr(table_addr),.table_data(table_data));
            assign cache_map_data=CACHE_ENABLED?hash_cache_data:19'd0;
        end else begin:g_binary_metadata
            assign hash_cache_data='0;assign hash_row_raw='0;
            assign hash_valid_raw=1'b0;assign hash_data_raw='0;
            if(DOMAIN==1 && ENABLE_ZCU102_FFN_CACHE!=0) begin:g_cache_map
                assign cache_map_data=19'd0;
            end else assign cache_map_data=19'd0;
        end
    endgenerate
    logic reader_cmd_valid, reader_cmd_ready, reader_busy, reader_done, reader_fault;
    logic [63:0] reader_cmd_addr;
    logic [COUNT_W-1:0] reader_cmd_beats;
    logic follow_valid_q, follow_used_q;
    logic [63:0] follow_addr_q;
    logic [COUNT_W-1:0] follow_beats_q;
    logic [1:0] wait_cmds_remaining_q;
    wire [63:0] u_cmd_addr = (state_q == WAIT_DATA) ? follow_addr_q : reader_cmd_addr;
    wire [COUNT_W-1:0] u_cmd_beats = (state_q == WAIT_DATA) ? follow_beats_q : reader_cmd_beats;
    wire cmd_is_weight_key_c =
        ((cmd_addr[31:0] >= WEIGHT_BASE) &&
         (cmd_addr[31:0] < WEIGHT_BASE + WEIGHT_BYTES)) ||
        ((DOMAIN == 0) &&
         (cmd_addr[31:0] >= 32'h21000000) &&
         (cmd_addr[31:0] < 32'h21016800)) ||
        ((cmd_addr[63:32] == 0) &&
         (cmd_addr[31:0] >= 32'h21100000) &&
         (cmd_addr[31:0] < 32'h2110dc00)) ||
        ((DOMAIN == 0) &&
         (cmd_addr[31:0] >= 32'h21110000) &&
         (cmd_addr[31:0] < 32'h21116e00)) ||
        ((DOMAIN == 1) &&
         (cmd_addr[31:0] >= 32'h21512d00) &&
         (cmd_addr[31:0] < 32'h21529500)) ||
        ((DOMAIN == 0) &&
         (cmd_addr[31:0] >= 32'h21800000) &&
         (cmd_addr[31:0] < 32'h21972000));
    wire follow_cmd_ready_c =
        (state_q == WAIT_DATA) && !reader_done &&
        !follow_valid_q && !follow_used_q && !cmd_is_weight_key_c;
    assign midpoint_sum = {1'b0,low_q}+{1'b0,high_q};
    assign midpoint = midpoint_sum[13:1];
    generate
        if(USE_CERTIFIED_HASH)assign rom_data_raw=hash_data_raw;
        else if (DOMAIN == 0) begin : g_conv
            assign rom_data_raw = 96'd0;
        end else begin : g_transformer
            assign rom_data_raw = 96'd0;
        end
    endgenerate
    // Payload registers are unreset. State ownership hides stale ROM data
    // after cancel/reset; every lookup crosses FETCH/ROM_PIPE/DECIDE again.
    // Binary fallback pays two extra clocks per search iteration. The hash path
    // owns two ROM edges, payload capture and full-key decision before ISSUE.
    always_ff @(posedge clk) begin
        if ((state_q == ROM_PIPE) || (state_q == HASH_CAPTURE)) begin
            rom_data <= rom_data_raw;
            cache_map_data_pipe <= cache_map_data;
            hash_row_pipe <= hash_row_raw;
            hash_valid_pipe <= hash_valid_raw;
        end
        if (state_q == DECIDE) begin
            key_equal_q <= (!USE_CERTIFIED_HASH || hash_valid_pipe) && (rom_data[95:48] == key_q);
            key_less_q <= rom_data[95:48] < key_q;
            search_exhausted_q <= USE_CERTIFIED_HASH || (low_q == high_q) ||
                ((rom_data[95:48] > key_q) && midpoint == low_q) ||
                ((rom_data[95:48] < key_q) && midpoint == high_q);
            midpoint_plus_q <= midpoint + 1'b1;
            midpoint_minus_q <= midpoint - 1'b1;
        end
    end
    assign cmd_ready = rst_n && !clear && !fault &&
        ((state_q == IDLE) || follow_cmd_ready_c);
    assign reader_cmd_valid = !fault &&
        ((state_q == ISSUE) || ((state_q == WAIT_DATA) && follow_valid_q));
    assign busy = (state_q != IDLE) || reader_busy;
    assign done = reader_done;
    assign fault = lookup_fault_q || reader_fault;
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            state_q <= IDLE;
            rom_pipe_en_q <= 1'b0;
            low_q <= '0; high_q <= 13'(ROWS-1); key_q <= '0;
            reader_cmd_addr <= '0; reader_cmd_beats <= '0;
            follow_valid_q <= 1'b0; follow_used_q <= 1'b0;
            follow_addr_q <= '0; follow_beats_q <= '0;
            wait_cmds_remaining_q <= 2'd0;
            lookup_fault_q <= 1'b0;
            cache_eligible_q<=0;cache_row_q<=0;cache_base_q<=0;
        end else begin
            rom_pipe_en_q <= (state_q == FETCH);
            case (state_q)
                IDLE: if (cmd_valid && cmd_ready) begin
                    cache_eligible_q<=0;
                    follow_valid_q <= 1'b0;
                    follow_used_q <= 1'b0;
                    wait_cmds_remaining_q <= 2'd0;
                    reader_cmd_addr <= cmd_addr;
                    reader_cmd_beats <= cmd_beats;
                    if (cmd_addr[63:32] != 0 || cmd_beats == 0) begin
                        lookup_fault_q <= 1'b1; state_q <= FAILED;
                    end else if (cmd_is_weight_key_c) begin
                        key_q <= {cmd_addr[31:0],16'(cmd_beats)};
                        low_q <= 0; high_q <= 13'(ROWS-1); state_q <= FETCH;
                    end else state_q <= ISSUE; // Bias stream remains raw.
                end
                FETCH: state_q <= ROM_PIPE; // First synchronous ROM edge.
                ROM_PIPE: state_q <= USE_CERTIFIED_HASH?HASH_CAPTURE:DECIDE;
                HASH_CAPTURE: state_q<=DECIDE; // Own second ROM result and metadata.

                DECIDE: state_q <= COMPARE; // Capture comparison and pointer decisions.
                COMPARE: begin
                    if (key_equal_q) begin
                        cache_eligible_q<=cache_map_data_pipe[18];
                        cache_row_q<=USE_CERTIFIED_HASH?hash_row_pipe:midpoint[11:0];cache_base_q<=cache_map_data_pipe[17:0];
                        reader_cmd_addr <= {32'b0,rom_data[47:16]};
                        reader_cmd_beats <= COUNT_W'(rom_data[15:0]);
                        state_q <= ISSUE;
                    end else if (search_exhausted_q) begin
                        lookup_fault_q <= 1'b1; state_q <= FAILED;
                    end else begin
                        if (key_less_q) low_q <= midpoint_plus_q;
                        else high_q <= midpoint_minus_q;
                        state_q <= FETCH;
                    end
                end
                ISSUE: if (reader_cmd_valid && reader_cmd_ready) begin
                    state_q <= WAIT_DATA;
                    wait_cmds_remaining_q <= 2'd1;
                    follow_valid_q <= 1'b0;
                    follow_used_q <= 1'b0;
                end
                WAIT_DATA: begin
                    if (follow_valid_q && reader_cmd_ready)
                        follow_valid_q <= 1'b0;
                    if (cmd_valid && cmd_ready) begin
                        if (cmd_addr[63:32] != 0 || cmd_beats == 0) begin
                            lookup_fault_q <= 1'b1;
                            state_q <= FAILED;
                        end else begin
                            follow_valid_q <= 1'b1;
                            follow_used_q <= 1'b1;
                            follow_addr_q <= cmd_addr;
                            follow_beats_q <= cmd_beats;
                            wait_cmds_remaining_q <= wait_cmds_remaining_q + 2'd1;
                        end
                    end else if (reader_done) begin
                        if (wait_cmds_remaining_q == 2'd1) begin
                            wait_cmds_remaining_q <= 2'd0;
                            state_q <= IDLE;
                        end else if (wait_cmds_remaining_q == 2'd2) begin
                            wait_cmds_remaining_q <= 2'd1;
                        end
                    end
                end
                default: state_q <= FAILED;
            endcase
        end
    end
    generate
        if(CACHE_ENABLED) begin:g_cached
            // Retain only complete immutable tiles that fit the physical cache.
            // The certified map remains unchanged; overflow tiles use DDR.
            // Independent capacity arithmetic is checked by reader regression.
            localparam integer CACHE_ROWS = CACHE_BANKS * 2048;
            wire [31:0] scaled_tile_end =
                (32'(cache_base_q) << 3) + 32'(cache_base_q) +
                (32'(reader_cmd_beats) << 3);
            wire tile_fits_cache = (reader_cmd_beats != 0) &&
                (scaled_tile_end <= 32'(9 * CACHE_ROWS));
            wire u_cache_eligible = (state_q == ISSUE) &&
                cache_eligible_q && tile_fits_cache;
            // Soft layer clear preserves complete entries; hard reset invalidates.
            v8_zcu102_encoded_tile_cache #(
                .AXI_ADDR_W(AXI_ADDR_W),.MAX_BURST_BEATS(MAX_BURST_BEATS),
                .COUNT_W(COUNT_W),.MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS),
                .TOTAL_BANKS(CACHE_BANKS),.ROW_W(CACHE_ROW_W)
            ) u_reader (
                .cache_eligible(u_cache_eligible),.cache_row(cache_row_q[CACHE_ROW_W-1:0]),.cache_word_base(cache_base_q),
                .cache_hits(),.cache_misses(),.cache_bytes(),
                .invalidate(table_we),      // cached tiles belong to the previous weights
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .cmd_valid(reader_cmd_valid),
                .cmd_ready(reader_cmd_ready),
                .cmd_addr(u_cmd_addr),
                .cmd_beats(u_cmd_beats),
                .beat_valid(beat_valid),
                .beat_ready(beat_ready),
                .beat_data(beat_data),
                .beat_last(beat_last),
                .beat_index(beat_index),
                .beat_error(beat_error),
                .busy(reader_busy),
                .done(reader_done),
                .fault(reader_fault),
                .commands_accepted(commands_accepted),
                .bursts_issued(bursts_issued),
                .beats_forwarded(beats_forwarded),
                .output_backpressure_cycles(output_backpressure_cycles),
                .descriptor_plan_cycles(descriptor_plan_cycles),
                .m_axi_araddr(m_axi_araddr),
                .m_axi_arlen(m_axi_arlen),
                .m_axi_arsize(m_axi_arsize),
                .m_axi_arburst(m_axi_arburst),
                .m_axi_arvalid(m_axi_arvalid),
                .m_axi_arready(m_axi_arready),
                .m_axi_rdata(m_axi_rdata),
                .m_axi_rresp(m_axi_rresp),
                .m_axi_rvalid(m_axi_rvalid),
                .m_axi_rlast(m_axi_rlast),
                .m_axi_rready(m_axi_rready)
            );
        end else begin:g_uncached
            v5_axi64_burst_stream_reader #(
                .AXI_ADDR_W(AXI_ADDR_W), .MAX_BURST_BEATS(MAX_BURST_BEATS),
                .COUNT_W(COUNT_W), .MAX_OUTSTANDING_BURSTS(MAX_OUTSTANDING_BURSTS)
            ) u_reader (
                .clk(clk),
                .rst_n(rst_n),
                .clear(clear),
                .cmd_valid(reader_cmd_valid),
                .cmd_ready(reader_cmd_ready),
                .cmd_addr(u_cmd_addr),
                .cmd_beats(u_cmd_beats),
                .beat_valid(beat_valid),
                .beat_ready(beat_ready),
                .beat_data(beat_data),
                .beat_last(beat_last),
                .beat_index(beat_index),
                .beat_error(beat_error),
                .busy(reader_busy),
                .done(reader_done),
                .fault(reader_fault),
                .commands_accepted(commands_accepted),
                .bursts_issued(bursts_issued),
                .beats_forwarded(beats_forwarded),
                .output_backpressure_cycles(output_backpressure_cycles),
                .descriptor_plan_cycles(descriptor_plan_cycles),
                .m_axi_araddr(m_axi_araddr),
                .m_axi_arlen(m_axi_arlen),
                .m_axi_arsize(m_axi_arsize),
                .m_axi_arburst(m_axi_arburst),
                .m_axi_arvalid(m_axi_arvalid),
                .m_axi_arready(m_axi_arready),
                .m_axi_rdata(m_axi_rdata),
                .m_axi_rresp(m_axi_rresp),
                .m_axi_rvalid(m_axi_rvalid),
                .m_axi_rlast(m_axi_rlast),
                .m_axi_rready(m_axi_rready)
            );
        end
    endgenerate

`ifndef SYNTHESIS
    initial begin
        if ((DOMAIN != 0 && DOMAIN != 1) || COUNT_W != 16 || AXI_ADDR_W != 32)
            $fatal(1,"V8_BPC_READER_UNSUPPORTED_CONFIGURATION");
    end
`endif
endmodule
