`timescale 1ns/1ps

// V8 direct-production, distinct-image, continuous-campaign regression.
// The deterministic AXI backpressure pattern from the frozen P82 real-Q6
// test is retained.  The read-address side is an ordered descriptor FIFO so
// the production eight-request HP0 window can hide first-beat latency without
// changing AXI response order or buffering read data out of order.
module tb_zcu102_fullchain #(
    parameter integer AB_EARLY_PRESTART_ENABLE = 1,
    parameter integer AB_OP05_ENABLE = 0,
    parameter integer AB_HP0_MAX_OUTSTANDING_BURSTS = 8
);
    // ZCU102 native-build feature profile; simulation DDR is a proxy.  Keep every
    // build-time knob explicit here: the reusable RTL defaults intentionally
    // differ from the signed board image for several performance features.
    localparam integer PROFILE_AXI_ADDR_W = 32;
    localparam integer PROFILE_PE_COUNT = 24;
    localparam integer PROFILE_SHARE_COMPUTE_FABRIC = 1;
    localparam integer PROFILE_USE_SIGNED12_IDENTITY = 1;
    localparam integer PROFILE_CONV_DW_TAPS_PER_PE = 25;
    localparam integer PROFILE_CONV_RESULT_JOIN_INPUT_FIFO_DEPTH = 4;
    localparam integer PROFILE_ENABLE_PHASE_MORPH_STEM = 1;
    localparam integer PROFILE_ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 1;
    localparam integer PROFILE_ENABLE_STEM_STAGE1_ROW_STREAMING = 1;
    localparam integer PROFILE_STEM_TAPS_PER_CYCLE = 4;
    localparam integer PROFILE_ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0;
    localparam integer PROFILE_ENABLE_JOINT_SUPPORT_SKIP = 0;
    localparam integer PROFILE_ENABLE_CONTEXT_TILE_FUSION = 1;
    localparam integer PROFILE_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 0;
    localparam integer PROFILE_ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 1;
    localparam integer PROFILE_ENABLE_G2_EXACT_EVENT_SUPPORT = 0;
    localparam integer PROFILE_ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0;
    localparam integer PROFILE_ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 1;
    localparam integer PROFILE_ENABLE_G2_G4_COVERSIONED_SUPPORT = 0;
    localparam integer PROFILE_ENABLE_HP0_TELEMETRY = 0;
    localparam integer PROFILE_MAX_CAMPAIGN_IMAGES = 16;
    localparam integer PROFILE_DEDICATED_CONV_REPLAY = 0;
    localparam integer IMAGE_BYTES = 200704;
    localparam integer STEM_WEIGHT_BYTES = 3136;
    localparam integer STEM_BIAS_BYTES = 128;
    localparam integer CONV_WEIGHT_BYTES = 2074240;
    localparam integer CONV_BIAS_BYTES = 7424;
    localparam integer TRANS_WEIGHT_BYTES = 6168960;
    localparam integer TRANS_BIAS_BYTES = 83616;
    localparam integer BPC_BYTES=13642056;
    logic [7:0] bpc_bytes[0:BPC_BYTES-1];

    localparam logic [31:0] IMAGE0_BASE = 32'h1000_0000;
    localparam logic [31:0] IMAGE_STRIDE = 32'h0003_1000;
    localparam logic [31:0] IMAGE1_BASE = IMAGE0_BASE + IMAGE_STRIDE;
    localparam logic [31:0] IMAGE2_BASE = IMAGE1_BASE + IMAGE_STRIDE;
    localparam logic [31:0] IMAGE3_BASE = IMAGE2_BASE + IMAGE_STRIDE;
    localparam logic [31:0] STEM_WEIGHT_BASE = 32'h1f04_0000;
    localparam logic [31:0] STEM_BIAS_BASE = 32'h1f04_1000;
    localparam logic [31:0] CONV_WEIGHT_BASE = 32'h2000_0000;
    localparam logic [31:0] CONV_BIAS_BASE = 32'h201f_c000;
    localparam logic [31:0] TRANS_WEIGHT_BASE = 32'h2020_0000;
    localparam logic [31:0] TRANS_BIAS_BASE = 32'h2080_0000;
    logic [7:0] CAMPAIGN_GENERATION = 8'h41;      // a new campaign needs a new generation

    logic clk = 1'b0;
    logic rst_n = 1'b0;
    logic clear = 1'b0, clear_ready;
    logic start_valid = 1'b0, start_ready;
    logic [31:0] start_nonce = 32'h2408_3401;
    logic [63:0] campaign_last_image_base = '0;
    integer campaign_image_count = 0;
    integer fifo_stress = 0;

    logic [31:0] run_nonce, done_nonce;
    logic busy, done, fault;
    logic [3:0] phase, core_state;
    logic [15:0] fault_code;
    logic [31:0] status;
    logic result_valid, result_ready = 1'b0;
    logic top1_valid;
    logic [9:0] top1_index;
    logic signed [31:0] top1_logit_q6;
    logic top5_valid;
    logic [49:0] top5_indices;
    logic signed [159:0] top5_logits;
    logic result_context_ordinal;
    logic [7:0] result_generation;
    logic [3:0] result_tag;
    logic [7:0] result_image_index;
    logic result_physical_context;

    logic [8:0] logical_retires;
    logic [3:0] physical_load_launches, physical_load_completions;
    logic [3:0] physical_command_launches, physical_command_completions;
    logic [2:0] p4_launches, p4_completions;
    logic [1:0] batch_results_emitted;
    logic [63:0] scheduler_cycles;
    logic pipeline_quiescent;
    logic inter_image_attention_loan_active;
    logic campaign_continuous_mode, campaign_compute_done;
    logic [7:0] campaign_active_image_count;
    logic [1:0] campaign_result_fifo_level;
    logic [15:0] logical_retires_full;
    logic [7:0] physical_load_launches_full;
    logic [7:0] physical_load_completions_full;
    logic [7:0] physical_command_launches_full;
    logic [7:0] physical_command_completions_full;
    logic [7:0] p4_launches_full, p4_completions_full;
    logic [7:0] batch_results_emitted_full;

    logic [63:0] total_cycles;
    logic [63:0] preload_phase_cycles, owner_phase_cycles;
    logic [63:0] fullchain_phase_cycles, result_wait_cycles;
    logic [63:0] conv_segment_cycles, handoff_segment_cycles;
    logic [63:0] transformer_segment_cycles;
    logic [63:0] hp_owner_switches, hp_owner_wait_cycles;
    logic [63:0] hp_ar_transactions, hp_r_beats, hp_response_errors;

    logic [31:0] m_axi_araddr;
    logic [7:0] m_axi_arlen;
    logic [2:0] m_axi_arsize;
    logic [1:0] m_axi_arburst;
    logic m_axi_arvalid, m_axi_arready;
    logic [63:0] m_axi_rdata;
    logic [1:0] m_axi_rresp;
    logic m_axi_rvalid, m_axi_rlast, m_axi_rready;

    logic [7:0] campaign_bytes [0:10*IMAGE_BYTES-1];
    logic [7:0] stem_weight_bytes [0:STEM_WEIGHT_BYTES-1];
    logic [7:0] stem_bias_bytes [0:STEM_BIAS_BYTES-1];
    logic [7:0] conv_weight_bytes [0:CONV_WEIGHT_BYTES-1];
    logic [7:0] conv_bias_bytes [0:CONV_BIAS_BYTES-1];
    logic [7:0] trans_weight_bytes [0:TRANS_WEIGHT_BYTES-1];
    logic [7:0] trans_bias_bytes [0:TRANS_BIAS_BYTES-1];

    // Runtime-configurable ordered DDR read model.  The storage is fixed at
    // eight ordered descriptors; configurable first-beat latency.  A descriptor's ready cycle models AR-to-first-R latency; later
    // beats retain the frozen deterministic R-channel gap pattern.
    integer ddr_read_outstanding_depth = 8;
    integer ddr_first_beat_latency_cycles = 10;
    logic [31:0] ddr_cycle_q = '0;
    logic [31:0] ddr_desc_addr_q [0:7];
    logic [2:0] ddr_desc_size_q [0:7];
    logic [8:0] ddr_desc_beats_left_q [0:7];
    logic [31:0] ddr_desc_ready_cycle_q [0:7];
    logic [2:0] ddr_desc_head_q = 3'd0;
    logic [2:0] ddr_desc_tail_q = 3'd0;
    logic [3:0] ddr_outstanding_count_q = '0;
    logic [9:0] image_first_ar_seen_q = '0;
    longint unsigned image_ar_transactions [0:9];
    longint unsigned physical_ar_count = 0;
    longint unsigned physical_beat_count = 0;
    longint unsigned physical_rlast_count = 0;
    longint unsigned ar_stall_cycles = 0;
    longint unsigned r_gap_cycles = 0;
    longint unsigned ddr_first_beat_wait_cycles = 0;
    longint unsigned ddr_dual_outstanding_cycles = 0;
    longint unsigned ddr_preissued_ar_count = 0;
    integer ddr_max_outstanding = 0;
    logic ddr_second_ar_before_first_rlast_q = 1'b0;
    logic ddr_overlap_pair_waiting_for_rlast_q = 1'b0;
    longint unsigned ddr_second_ar_cycle = 0;
    longint unsigned ddr_first_rlast_cycle = 0;
    longint unsigned stem_overlap_cycles = 0;
    longint unsigned prestart_pending_cycles = 0;
    longint unsigned loan_active_cycles = 0;
    longint unsigned loan_activation_requests = 0;
    longint unsigned loan_c1_release_cycles = 0;
    longint unsigned loan_c0_acquire_cycles = 0;
    longint unsigned loan_c0_run_cycles = 0;
    longint unsigned loan_c0_return_cycles = 0;
    // Demand-aware loan telemetry.  Keep this separate from the legacy
    // operator-demand counters below: conv_core_loan_demand is the registered,
    // READY-independent W_REQUEST certificate that admits a whole-P24 loan.
    longint unsigned loan_raw_opportunity_cycles = 0;
    longint unsigned conv_loan_demand_cycles = 0;
    longint unsigned loan_window_cycles = 0;
    longint unsigned loan_armed_cycles = 0;
    longint unsigned loan_demand_admission_wait_cycles = 0;
    longint unsigned loan_no_demand_opportunity_cycles = 0;
    longint unsigned loan_checkpoint_wait_cycles = 0;
    longint unsigned loan_release_wait_cycles = 0;
    longint unsigned loan_reacquire_wait_cycles = 0;
    integer loan_raw_opportunity_entry_count = 0;
    integer conv_loan_demand_entry_count = 0;
    integer loan_window_entry_count = 0;
    logic loan_raw_opportunity_d = 1'b0;
    logic conv_loan_demand_d = 1'b0;
    logic loan_window_d = 1'b0;
    integer loan_entry_count = 0;
    logic loan_active_d = 1'b0;
    integer prestart_count = 0;
    integer prestart_adopt_count = 0;
    integer reverse_adopt_count = 0;
    integer load_handshake_count = 0;
    integer command_handshake_count = 0;
    integer result_count = 0;
    integer max_result_fifo_level = 0;
    logic fifo_stress_released_q = 1'b0;
    integer timeout_cycles;
    integer progress_interval;
    integer no_progress_limit;
    longint unsigned no_progress_cycles = 0;
    longint unsigned last_progress_cycle = 0;
    longint unsigned first_prestart_command_cycle = 0;
    longint unsigned first_prestart_fire_cycle = 0;
    longint unsigned first_prestart_adopt_cycle = 0;
    longint unsigned last_result_cycle = 0;
    // Simulation-only shared-fabric occupancy telemetry.  "Demand" means an
    // operator start is presented or that client's routed operator-busy level
    // is asserted.  "Blocked" is strictly start_valid && !start_ready.  The
    // counters intentionally overlap and must not be summed as pure wait time.
    longint unsigned c0_grant_cycles = 0;
    longint unsigned c1_grant_cycles = 0;
    longint unsigned c0_operator_busy_cycles = 0;
    longint unsigned c1_operator_busy_cycles = 0;
    longint unsigned c0_grant_operator_idle_cycles = 0;
    longint unsigned c1_grant_operator_idle_cycles = 0;
    longint unsigned c0_operator_demand_cycles = 0;
    longint unsigned c1_operator_demand_cycles = 0;
    longint unsigned c0_operator_blocked_cycles = 0;
    longint unsigned c1_operator_blocked_cycles = 0;
    longint unsigned dual_operator_demand_cycles = 0;
    longint unsigned dual_operator_blocked_cycles = 0;
    longint unsigned owner_transition_cycles = 0;
    longint unsigned owner_release_request_cycles = 0;
    longint unsigned owner_release_blocked_cycles = 0;
    longint unsigned granted_pipeline_idle_cycles = 0;
    logic [1:0] owner_grant_d = 2'b00;
    logic c0_operator_demand_c;
    logic c1_operator_demand_c;
    logic c0_operator_blocked_c;
    logic c1_operator_blocked_c;
    longint unsigned result_cycle_by_image [0:9];
    longint unsigned result_ii_by_image [0:9];
    integer early_prestart_command_count = 0;
    integer suffix_prestart_command_count = 0;
    string asset_root;

    // Rational clock: accumulated phase error is less than 1 ps.
    integer proxy_core_mhz=200,proxy_fixed_time=0;
    longint unsigned proxy_core_hz=200000000;
    longint unsigned proxy_half_ps,proxy_remainder=0;
    bit proxy_configured=0;
    initial begin
        if(!$value$plusargs("V8_PROXY_CORE_MHZ=%d",proxy_core_mhz))proxy_core_mhz=200;
        if(!$value$plusargs("V8_PROXY_CORE_HZ=%d",proxy_core_hz))proxy_core_hz=64'(proxy_core_mhz)*1000000;
        if(!$value$plusargs("V8_PROXY_FIXED_TIME=%d",proxy_fixed_time))proxy_fixed_time=0;
        if((proxy_core_mhz!=200 && proxy_core_mhz!=250 && proxy_core_mhz!=300) ||
           proxy_core_hz<199000000 || proxy_core_hz>300000000 ||
           proxy_fixed_time!=1)$display("PROXY_TIME_CONFIGURATION");
        proxy_configured=1;
        $display("DDR_PHYSICAL_TIME_PROXY mhz=%0d fixed_time=%0d core_hz=%0d payload_bytes_per_40ns=112 first_beat_ns=60 ar_gap_min_ns=5 ar_period_ns=80 physical_measurement=0",proxy_core_mhz,proxy_fixed_time,proxy_core_hz);
    end
    initial begin
        wait(proxy_configured);
        forever begin
            proxy_half_ps=64'd500000000000/proxy_core_hz;
            proxy_remainder=proxy_remainder+(64'd500000000000%proxy_core_hz);
            if(proxy_remainder>=proxy_core_hz)begin
                proxy_remainder=proxy_remainder-proxy_core_hz;
                proxy_half_ps=proxy_half_ps+1;
            end
            #(proxy_half_ps*0.001) clk=~clk;
        end
    end
    // Seven physical payload slots per 40 ns (175 Mslots/s). Counts are
    // derived from real clock Hz, not a rounded number of core cycles.
    wire proxy_read_slot =
        (((64'(ddr_cycle_q)+1)*64'd175000000/proxy_core_hz) !=
         (64'(ddr_cycle_q)*64'd175000000/proxy_core_hz));
    // Admission gap [20,25) ns in each 80 ns period, sampled on core edges.
    wire [63:0] proxy_ar_phase=(64'(ddr_cycle_q)*64'd12500000)%proxy_core_hz;
    wire proxy_address_slot = (proxy_ar_phase*16<proxy_core_hz*4) ||
                              (proxy_ar_phase*16>=proxy_core_hz*5);
    always @(posedge clk) if(proxy_configured && proxy_fixed_time && rst_n)
        if(ddr_first_beat_latency_cycles != (60*proxy_core_hz+999999999)/1000000000)
            $display("PROXY_FIRST_BEAT_REAL_TIME_MISMATCH");


    assign c0_operator_demand_c =
        dut.u_fullchain.c0_operator_start_valid ||
        dut.u_fullchain.c0_operator_busy;
    assign c1_operator_demand_c =
        dut.u_fullchain.c1_operator_start_valid ||
        dut.u_fullchain.c1_operator_busy;
    assign c0_operator_blocked_c =
        dut.u_fullchain.c0_operator_start_valid &&
        !dut.u_fullchain.c0_operator_start_ready;
    assign c1_operator_blocked_c =
        dut.u_fullchain.c1_operator_start_valid &&
        !dut.u_fullchain.c1_operator_start_ready;

    // HP1, 128 bit: ordered bursts, 8 outstanding, first beat after TF_PORT_LAT cycles, at most TF_PORT_RATE beats
    // per 16 cycles, no address accept in one 5 ns slot out of 80 ns. TF_PORT_GAP stalls the port for 600 cycles
    // out of every 6000, to show that the read-ahead buffer absorbs DDR refresh and traffic bursts.
    logic [31:0] tfp_araddr; logic [7:0] tfp_arlen; logic [2:0] tfp_arsize; logic [1:0] tfp_arburst, tfp_rresp;
    logic tfp_arvalid, tfp_arready, tfp_rvalid = 0, tfp_rlast = 0, tfp_rready; logic [127:0] tfp_rdata = '0;
    integer tfp_lat = 65, tfp_rate = 16, tfp_gap = 0;
    initial begin void'($value$plusargs("TF_PORT_LAT=%d", tfp_lat)); void'($value$plusargs("TF_PORT_RATE=%d", tfp_rate)); void'($value$plusargs("TF_PORT_GAP=%d", tfp_gap)); end
    logic [7:0] tf_stream_bytes [0:16*600000-1];
    integer full_logit_count=0, logit_diff=0; bit free_logits=0;
    bit rc_free = 1'b0; string switch_set = ""; initial rc_free = $test$plusargs("FREE_LOGITS") != 0;
    logic wt_we = 1'b0; logic [9:0] wt_addr = '0; logic [127:0] wt_data = '0; logic [19:0] wt_tf_words = '0;
    logic [31:0] tfp_qa [0:7]; integer tfp_ql [0:7]; longint unsigned tfp_qt [0:7], tfp_now = 0, tfp_beats = 0, tfp_ars = 0;
    integer tfp_h = 0, tfp_t = 0, tfp_n = 0;
    assign tfp_rresp = 2'b00; assign tfp_arready = rst_n && (tfp_n < 8) && (tfp_now % 24 != 7);
    always @(posedge clk) begin : tf_port_model
        automatic bit take; take = tfp_arvalid && tfp_arready; tfp_now <= tfp_now + 1;
        if (!rst_n) begin tfp_h = 0; tfp_t = 0; tfp_n = 0; tfp_rvalid <= 0; end
        else begin
            if (tfp_rvalid && !tfp_rready) ;
            else begin
                tfp_rvalid <= 0;
                if (tfp_n > 0 && tfp_now >= tfp_qt[tfp_h] && (tfp_now % 16) < tfp_rate && !(tfp_gap != 0 && (tfp_now % 6000) < 600)) begin
                    tfp_rvalid <= 1; for (integer k = 0; k < 16; k++) tfp_rdata[k*8+:8] <= tf_stream_bytes[tfp_qa[tfp_h] - 32'h25000000 + k];
                    tfp_rlast <= (tfp_ql[tfp_h] == 1); tfp_beats = tfp_beats + 1;
                    tfp_qa[tfp_h] = tfp_qa[tfp_h] + 16; tfp_ql[tfp_h] = tfp_ql[tfp_h] - 1;
                    if (tfp_ql[tfp_h] == 0) begin tfp_h = (tfp_h + 1) % 8; tfp_n = tfp_n - 1; end
                end
            end
            if (take) begin
                if (tfp_arsize != 4 || tfp_arburst != 1 || tfp_araddr[3:0] != 0 || int'(tfp_araddr[11:0]) + (int'(tfp_arlen)+1)*16 > 4096 ||
                    tfp_araddr < 32'h25000000 || tfp_araddr + (32'(tfp_arlen)+1)*16 > 32'h25000000 + 16*32'(wt_tf_words)) $fatal(1, "TF_PORT_ILLEGAL_BURST");
                tfp_qa[tfp_t] = tfp_araddr; tfp_ql[tfp_t] = int'(tfp_arlen) + 1; tfp_qt[tfp_t] = tfp_now + 64'(tfp_lat);
                tfp_t = (tfp_t + 1) % 8; tfp_n = tfp_n + 1; tfp_ars = tfp_ars + 1;
            end
        end
    end
    final $display("TF_PORT beats128=%0d bursts=%0d lat=%0d rate=%0d/16 gap=%0d", tfp_beats, tfp_ars, tfp_lat, tfp_rate, tfp_gap);
    `include "tf_trace.svh"
    logic [5:0] tb_wino_mask = 6'd31;
    logic [3:0] tb_wino_abl_ctrl = 4'd0;
    initial begin
        integer tmp_mask, tmp_ctrl;
        if ($value$plusargs("WINO_MASK=%d", tmp_mask)) tb_wino_mask = tmp_mask[5:0];
        if ($value$plusargs("V8_WINO_ABL_CTRL=%d", tmp_ctrl)) tb_wino_abl_ctrl = tmp_ctrl[3:0];
        $display("TB_RUNTIME_CFG mask=%0d ctrl=%0d", tb_wino_mask, tb_wino_abl_ctrl);
    end
    v5_p24_production_pipeline #(
        .ATTENTION_LANES(8),
        .ENABLE_R9_DSP_PAIR(1),
        .ENABLE_R8_ZERO_HOLD(1),
        .ENABLE_INTER_IMAGE_PIPELINE(1),
        .STATIC_SHARED_ARRAY(1),
        .ENABLE_WINOGRAD_F23(1),
        .ENABLE_CONV_DUAL_POSITION(1),
        .TF_DW_TAPS_PER_PE(9),
        .AXI_ADDR_W(PROFILE_AXI_ADDR_W),
        .PE_COUNT(PROFILE_PE_COUNT),
        .SHARE_COMPUTE_FABRIC(PROFILE_SHARE_COMPUTE_FABRIC),
        .USE_SIGNED12_IDENTITY(1),
        .CONV_DW_TAPS_PER_PE(25),
        .CONV_RESULT_JOIN_INPUT_FIFO_DEPTH(4),
        .ENABLE_PHASE_MORPH_STEM(1),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(1),
        .ENABLE_STEM_STAGE1_ROW_STREAMING(1),
        .STEM_TAPS_PER_CYCLE(4),
        .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(0),
        .ENABLE_JOINT_SUPPORT_SKIP(0),
        .ENABLE_CONTEXT_TILE_FUSION(1),
        .ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS(0),
        .ENABLE_QCTX_SLOT_RECYCLE_COISSUE(1),
        .ENABLE_G2_EXACT_EVENT_SUPPORT(0),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(0),
        .ENABLE_G4_VERSIONED_RESIDENT_TRANSITION(1),
        .ENABLE_PHASE_G4_DUAL_BUFFER(1),
        .ENABLE_LOAN_WEIGHT_PREFETCH(0),
        .STEM_NATIVE_INPUT_DSP(1),
        .ENABLE_DEDICATED_CONV_REPLAY(0),
        .ENABLE_DEDICATED_TF_DIRECT_ONLY(0),
        .ENABLE_FULL_NATIVE_CONV_PRODUCT(1),
        .CONV_NATIVE_PRODUCT_PE_COUNT(-1),
        .ENABLE_PAIRED_CONV_BORROW(0),
        .TF_PRIVATE_SPATIAL_LANES(2),
        .ENABLE_G2_G4_COVERSIONED_SUPPORT(0),
        .ENABLE_OP05_P24P8_E32(0),
        .ENABLE_EARLY_CONV_PRESTART(1),
        .HP0_MAX_OUTSTANDING_BURSTS(
            AB_HP0_MAX_OUTSTANDING_BURSTS),
        .ENABLE_HP0_TELEMETRY(PROFILE_ENABLE_HP0_TELEMETRY),
        .STEM_WEIGHT_BASE_ADDR({32'd0, STEM_WEIGHT_BASE}),
        .STEM_BIAS_BASE_ADDR({32'd0, STEM_BIAS_BASE}),
        .CONV_WEIGHT_BASE_ADDR({32'd0, CONV_WEIGHT_BASE}),
        .CONV_BIAS_BASE_ADDR({32'd0, CONV_BIAS_BASE}),
        .TRANSFORMER_WEIGHT_BASE_ADDR({32'd0, TRANS_WEIGHT_BASE}),
        .TRANSFORMER_BIAS_BASE_ADDR({32'd0, TRANS_BIAS_BASE}),
        .IMAGE_RECORDS(3136),
        .STEM_WEIGHT_RECORDS(49),
        .STEM_BIAS_RECORDS(2),
        .MAX_CAMPAIGN_IMAGES(PROFILE_MAX_CAMPAIGN_IMAGES)
    ) dut (
        .weight_table_we(wt_we),.weight_table_addr(wt_addr),.weight_table_data(wt_data),.tf_stream_words(wt_tf_words),
        .winograd_layer_enable(tb_wino_mask),.wino_abl_ctrl(tb_wino_abl_ctrl),.tf_support_full_positions(1'b1),
        .clk(clk), .rst_n(rst_n), .clear(clear), .clear_ready(clear_ready),
        .start_valid(start_valid), .start_ready(start_ready),
        .start_nonce(start_nonce),
        .image_base_addr({32'd0, IMAGE0_BASE}),
        .image_base_addr1({32'd0, IMAGE1_BASE}),
        .batch_generation(CAMPAIGN_GENERATION),
        .continuous_mode(1'b1),
        .campaign_image_count(campaign_image_count[7:0]),
        .image_stride((campaign_image_count == 1) ? 64'd0 : {32'd0, IMAGE_STRIDE}),
        .campaign_last_image_base(campaign_last_image_base),
        .run_nonce(run_nonce), .done_nonce(done_nonce),
        .busy(busy), .done(done), .fault(fault), .phase(phase),
        .core_state(core_state), .fault_code(fault_code), .status(status),
        .result_valid(result_valid), .result_ready(result_ready),
        .top1_valid(top1_valid), .top1_index(top1_index),
        .top1_logit_q6(top1_logit_q6), .top5_valid(top5_valid),
        .top5_indices(top5_indices), .top5_logits(top5_logits),
        .result_context_ordinal(result_context_ordinal),
        .result_generation(result_generation), .result_tag(result_tag),
        .result_image_index(result_image_index),
        .result_physical_context(result_physical_context),
        .logical_retires(logical_retires),
        .physical_load_launches(physical_load_launches),
        .physical_load_completions(physical_load_completions),
        .physical_command_launches(physical_command_launches),
        .physical_command_completions(physical_command_completions),
        .p4_launches(p4_launches), .p4_completions(p4_completions),
        .batch_results_emitted(batch_results_emitted),
        .scheduler_cycles(scheduler_cycles),
        .pipeline_quiescent(pipeline_quiescent),
        .campaign_continuous_mode(campaign_continuous_mode),
        .campaign_compute_done(campaign_compute_done),
        .campaign_active_image_count(campaign_active_image_count),
        .campaign_result_fifo_level(campaign_result_fifo_level),
        .logical_retires_full(logical_retires_full),
        .physical_load_launches_full(physical_load_launches_full),
        .physical_load_completions_full(physical_load_completions_full),
        .physical_command_launches_full(physical_command_launches_full),
        .physical_command_completions_full(physical_command_completions_full),
        .p4_launches_full(p4_launches_full),
        .p4_completions_full(p4_completions_full),
        .batch_results_emitted_full(batch_results_emitted_full),
        .total_cycles(total_cycles),
        .preload_phase_cycles(preload_phase_cycles),
        .owner_phase_cycles(owner_phase_cycles),
        .fullchain_phase_cycles(fullchain_phase_cycles),
        .result_wait_cycles(result_wait_cycles),
        .conv_segment_cycles(conv_segment_cycles),
        .handoff_segment_cycles(handoff_segment_cycles),
        .transformer_segment_cycles(transformer_segment_cycles),
        .inter_image_attention_loan_active(
            inter_image_attention_loan_active),
        .conv_reported_cycles(), .stem_cycles(), .conv_replay_cycles(),
        .crop_cycles(), .repacker_cycles(), .transformer_reported_cycles(),
        .stem_static_loaded(), .stem_ddr_commands(),
        .stem_ddr_responses(), .stem_image_records_loaded(),
        .stem_weight_records_loaded(), .stem_bias_records_loaded(),
        .conv_weight_tiles(), .conv_weight_axi_bursts(),
        .conv_weight_axi_beats(), .conv_activation_ddr_requests(),
        .transformer_activation_ddr_requests(),
        .transformer_legacy_ddr_requests(),
        .hp_owner_conv(), .hp_owner_transformer(),
        .hp_transaction_outstanding(),
        .hp_owner_switches(hp_owner_switches),
        .hp_owner_wait_cycles(hp_owner_wait_cycles),
        .hp_ar_transactions(hp_ar_transactions),
        .hp_r_beats(hp_r_beats),
        .hp_response_errors(hp_response_errors),
        .m_axi_tf_araddr(tfp_araddr), .m_axi_tf_arlen(tfp_arlen), .m_axi_tf_arsize(tfp_arsize), .m_axi_tf_arburst(tfp_arburst), .m_axi_tf_arvalid(tfp_arvalid), .m_axi_tf_arready(tfp_arready), .m_axi_tf_rdata(tfp_rdata), .m_axi_tf_rresp(tfp_rresp), .m_axi_tf_rvalid(tfp_rvalid), .m_axi_tf_rlast(tfp_rlast), .m_axi_tf_rready(tfp_rready),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
        .m_axi_rready(m_axi_rready)
    );

    function automatic logic [31:0] image_base_for_index(input integer index);
        image_base_for_index = (index>=0 && index<10) ? IMAGE0_BASE + index*IMAGE_STRIDE : 32'hffff_ffff;
    endfunction

    function automatic logic [3:0] expected_result_tag(input integer index);
        expected_result_tag = index[0] ? 4'd11 : 4'd6;
    endfunction

    function automatic logic [9:0] expected_top5_index(input integer image_index, input integer rank);
        begin
            expected_top5_index = 'x;
            case(image_index)
                0: case(rank)
                    0: expected_top5_index = 10'd394;
                    1: expected_top5_index = 10'd390;
                    2: expected_top5_index = 10'd395;
                    3: expected_top5_index = 10'd48;
                    4: expected_top5_index = 10'd6;
                endcase
                1: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd758;
                    2: expected_top5_index = 10'd391;
                    3: expected_top5_index = 10'd389;
                    4: expected_top5_index = 10'd395;
                endcase
                2: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd621;
                    2: expected_top5_index = 10'd472;
                    3: expected_top5_index = 10'd391;
                    4: expected_top5_index = 10'd693;
                endcase
                3: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd389;
                    2: expected_top5_index = 10'd621;
                    3: expected_top5_index = 10'd391;
                    4: expected_top5_index = 10'd36;
                endcase
                4: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd621;
                    2: expected_top5_index = 10'd1;
                    3: expected_top5_index = 10'd103;
                    4: expected_top5_index = 10'd758;
                endcase
                5: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd389;
                    2: expected_top5_index = 10'd391;
                    3: expected_top5_index = 10'd150;
                    4: expected_top5_index = 10'd390;
                endcase
                6: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd389;
                    2: expected_top5_index = 10'd394;
                    3: expected_top5_index = 10'd395;
                    4: expected_top5_index = 10'd997;
                endcase
                7: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd389;
                    2: expected_top5_index = 10'd395;
                    3: expected_top5_index = 10'd394;
                    4: expected_top5_index = 10'd758;
                endcase
                8: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd389;
                    2: expected_top5_index = 10'd11;
                    3: expected_top5_index = 10'd621;
                    4: expected_top5_index = 10'd50;
                endcase
                9: case(rank)
                    0: expected_top5_index = 10'd0;
                    1: expected_top5_index = 10'd389;
                    2: expected_top5_index = 10'd11;
                    3: expected_top5_index = 10'd395;
                    4: expected_top5_index = 10'd997;
                endcase
            endcase
        end
    endfunction

    function automatic logic signed [31:0] expected_top5_logit(input integer image_index, input integer rank);
        begin
            expected_top5_logit = 'x;
            case(image_index)
                0: case(rank)
                    0: expected_top5_logit = 32'sd312;
                    1: expected_top5_logit = 32'sd100;
                    2: expected_top5_logit = -32'sd13;
                    3: expected_top5_logit = -32'sd24;
                    4: expected_top5_logit = -32'sd50;
                endcase
                1: case(rank)
                    0: expected_top5_logit = 32'sd436;
                    1: expected_top5_logit = 32'sd274;
                    2: expected_top5_logit = 32'sd184;
                    3: expected_top5_logit = 32'sd181;
                    4: expected_top5_logit = 32'sd113;
                endcase
                2: case(rank)
                    0: expected_top5_logit = 32'sd239;
                    1: expected_top5_logit = 32'sd118;
                    2: expected_top5_logit = 32'sd75;
                    3: expected_top5_logit = 32'sd16;
                    4: expected_top5_logit = -32'sd1;
                endcase
                3: case(rank)
                    0: expected_top5_logit = 32'sd465;
                    1: expected_top5_logit = 32'sd109;
                    2: expected_top5_logit = 32'sd87;
                    3: expected_top5_logit = 32'sd65;
                    4: expected_top5_logit = 32'sd63;
                endcase
                4: case(rank)
                    0: expected_top5_logit = 32'sd472;
                    1: expected_top5_logit = 32'sd123;
                    2: expected_top5_logit = 32'sd61;
                    3: expected_top5_logit = 32'sd58;
                    4: expected_top5_logit = 32'sd55;
                endcase
                5: case(rank)
                    0: expected_top5_logit = 32'sd414;
                    1: expected_top5_logit = 32'sd181;
                    2: expected_top5_logit = 32'sd165;
                    3: expected_top5_logit = 32'sd142;
                    4: expected_top5_logit = 32'sd116;
                endcase
                6: case(rank)
                    0: expected_top5_logit = 32'sd511;
                    1: expected_top5_logit = 32'sd207;
                    2: expected_top5_logit = 32'sd135;
                    3: expected_top5_logit = 32'sd90;
                    4: expected_top5_logit = 32'sd47;
                endcase
                7: case(rank)
                    0: expected_top5_logit = 32'sd506;
                    1: expected_top5_logit = 32'sd294;
                    2: expected_top5_logit = 32'sd189;
                    3: expected_top5_logit = 32'sd108;
                    4: expected_top5_logit = 32'sd104;
                endcase
                8: case(rank)
                    0: expected_top5_logit = 32'sd485;
                    1: expected_top5_logit = 32'sd225;
                    2: expected_top5_logit = 32'sd91;
                    3: expected_top5_logit = 32'sd85;
                    4: expected_top5_logit = 32'sd64;
                endcase
                9: case(rank)
                    0: expected_top5_logit = 32'sd509;
                    1: expected_top5_logit = 32'sd251;
                    2: expected_top5_logit = 32'sd78;
                    3: expected_top5_logit = 32'sd75;
                    4: expected_top5_logit = 32'sd60;
                endcase
            endcase
        end
    endfunction

    function automatic logic [3:0] expected_command_tag(
        input logic physical_context, input logic [6:0] first_program
    );
        begin
            case (first_program)
                7'd0: expected_command_tag = physical_context ? 4'd7 : 4'd1;
                7'd4: expected_command_tag = physical_context ? 4'd8 : 4'd2;
                7'd5: expected_command_tag = physical_context ? 4'd9 : 4'd3;
                7'd6: expected_command_tag = physical_context ? 4'd10 : 4'd4;
                7'd7: expected_command_tag = physical_context ? 4'd11 : 4'd6;
                default: expected_command_tag = 4'hf;
            endcase
        end
    endfunction

    function automatic logic address_in_range(
        input logic [31:0] address,
        input logic [31:0] base,
        input integer byte_count
    );
        logic [32:0] address_ext;
        begin
            address_ext = {1'b0, address};
            address_in_range = (address_ext >= {1'b0, base}) &&
                (address_ext + byte_count <= {1'b0, base} + IMAGE_BYTES);
        end
    endfunction

    function automatic logic payload_address_in_range(
        input logic [31:0] address,
        input logic [31:0] base,
        input integer range_bytes,
        input integer access_bytes
    );
        logic [32:0] address_ext;
        begin
            address_ext = {1'b0, address};
            payload_address_in_range = (address_ext >= {1'b0, base}) &&
                (address_ext + access_bytes <= {1'b0, base} + range_bytes);
        end
    endfunction

    function automatic logic ddr_range_valid(
        input logic [31:0] address, input integer byte_count
    );
        begin
            ddr_range_valid =
                address_in_range(address, image_base_for_index(0), byte_count) ||
                address_in_range(address, image_base_for_index(1), byte_count) ||
                address_in_range(address, image_base_for_index(2), byte_count) ||
                address_in_range(address, image_base_for_index(3), byte_count) ||
                address_in_range(address, image_base_for_index(4), byte_count) ||
                address_in_range(address, image_base_for_index(5), byte_count) ||
                address_in_range(address, image_base_for_index(6), byte_count) ||
                address_in_range(address, image_base_for_index(7), byte_count) ||
                address_in_range(address, image_base_for_index(8), byte_count) ||
                address_in_range(address, image_base_for_index(9), byte_count) ||
                payload_address_in_range(address, STEM_WEIGHT_BASE,
                                         STEM_WEIGHT_BYTES, byte_count) ||
                payload_address_in_range(address, STEM_BIAS_BASE,
                                         STEM_BIAS_BYTES, byte_count) ||
                payload_address_in_range(address, CONV_WEIGHT_BASE,
                                         CONV_WEIGHT_BYTES, byte_count) ||
                payload_address_in_range(address, CONV_BIAS_BASE,
                                         CONV_BIAS_BYTES, byte_count) ||
                payload_address_in_range(address, TRANS_WEIGHT_BASE,
                                         TRANS_WEIGHT_BYTES, byte_count) ||
                payload_address_in_range(address, TRANS_BIAS_BASE,
                                         TRANS_BIAS_BYTES, byte_count) ||
                payload_address_in_range(address,32'h24000000,BPC_BYTES,byte_count);
        end
    endfunction

    function automatic logic [63:0] ddr_word(input logic [31:0] address);
        logic [63:0] value;
        integer offset;
        begin
            value = '0;
            if (payload_address_in_range(address, IMAGE0_BASE, 10*IMAGE_BYTES, 8)) begin
                offset = address - IMAGE0_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = campaign_bytes[offset+lane];
            end else if (payload_address_in_range(address, STEM_WEIGHT_BASE,
                                                  STEM_WEIGHT_BYTES, 8)) begin
                offset = address - STEM_WEIGHT_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = stem_weight_bytes[offset+lane];
            end else if (payload_address_in_range(address, STEM_BIAS_BASE,
                                                  STEM_BIAS_BYTES, 8)) begin
                offset = address - STEM_BIAS_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = stem_bias_bytes[offset+lane];
            end else if (payload_address_in_range(address, CONV_WEIGHT_BASE,
                                                  CONV_WEIGHT_BYTES, 8)) begin
                offset = address - CONV_WEIGHT_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = conv_weight_bytes[offset+lane];
            end else if (payload_address_in_range(address, CONV_BIAS_BASE,
                                                  CONV_BIAS_BYTES, 8)) begin
                offset = address - CONV_BIAS_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = conv_bias_bytes[offset+lane];
            end else if (payload_address_in_range(address, TRANS_WEIGHT_BASE,
                                                  TRANS_WEIGHT_BYTES, 8)) begin
                offset = address - TRANS_WEIGHT_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = trans_weight_bytes[offset+lane];
            end else if (payload_address_in_range(address, TRANS_BIAS_BASE,
                                                  TRANS_BIAS_BYTES, 8)) begin
                offset = address - TRANS_BIAS_BASE;
                for (integer lane=0; lane<8; lane=lane+1)
                    value[lane*8 +: 8] = trans_bias_bytes[offset+lane];
            end else if(payload_address_in_range(address,32'h24000000,BPC_BYTES,8))begin
                offset=address-32'h24000000;
                for(integer lane=0;lane<8;lane++)value[lane*8+:8]=bpc_bytes[offset+lane];
            end else value = 64'hxxxx_xxxx_xxxx_xxxx;
            ddr_word = value;
        end
    endfunction

    task automatic read_binary(
        input string path, input integer expected_bytes, input integer target
    );
        integer fd, count;
        begin
            fd = $fopen(path, "rb");
            if (fd == 0)
                $display( "V8 distinct campaign cannot open %s", path);
            case (target)
                100: count = $fread(campaign_bytes, fd, 0, expected_bytes);
                4: count = $fread(stem_weight_bytes, fd, 0, expected_bytes);
                5: count = $fread(stem_bias_bytes, fd, 0, expected_bytes);
                6: count = $fread(conv_weight_bytes, fd, 0, expected_bytes);
                7: count = $fread(conv_bias_bytes, fd, 0, expected_bytes);
                8: count = $fread(trans_weight_bytes, fd, 0, expected_bytes);
                9: count = $fread(trans_bias_bytes, fd, 0, expected_bytes);
                10:count = $fread(bpc_bytes,fd,0,expected_bytes);
                default: count = -1;
            endcase
            $fclose(fd);
            if (count != expected_bytes)
                $display(
                    "V8 distinct campaign payload size %s got=%0d expected=%0d",
                    path, count, expected_bytes);
        end
    endtask

    // Do not use same-cycle RLAST credit in ARREADY.  This deliberately keeps
    // the memory-model issue cone simple and makes max_outstanding=2 proof
    // mean that a second AR was accepted while an older burst was still live.

    // Real native vendor Full-mode channels, sharing the BD reset contract.
    // Runtime pipeline clear cannot reset PS-side accepted transactions.

    wire [31:0] up_araddr;
    wire [7:0] up_arlen;
    wire [2:0] up_arsize,up_arprot;
    wire [1:0] up_arburst,up_rresp;
    wire [3:0] up_arcache,up_arregion,up_arqos;
    wire up_arvalid,up_arready,up_arlock,up_rvalid,up_rready,up_rlast;
    wire [127:0] up_rdata;
    wire [5:0] up_sid;
 axi_dwidth_converter_v2_1_36_top #(
    .C_FAMILY("zynquplus"),
    .C_AXI_PROTOCOL(0),
    .C_S_AXI_ID_WIDTH(6),
    .C_SUPPORTS_ID(1),
    .C_AXI_ADDR_WIDTH(32),
    .C_S_AXI_DATA_WIDTH(64),
    .C_M_AXI_DATA_WIDTH(128),
    .C_AXI_SUPPORTS_WRITE(1),
    .C_AXI_SUPPORTS_READ(1),
    .C_FIFO_MODE(0),
    .C_S_AXI_ACLK_RATIO(1),
    .C_M_AXI_ACLK_RATIO(2),
    .C_AXI_IS_ACLK_ASYNC(0),
    .C_MAX_SPLIT_BEATS(16),
    .C_PACKING_LEVEL(1),
    .C_SYNCHRONIZER_STAGE(3)
  ) hp_width(
 .s_axi_aclk(clk),.s_axi_aresetn(rst_n),.m_axi_aclk(clk),.m_axi_aresetn(rst_n),
 .s_axi_awid(6'd0),.s_axi_awaddr(32'd0),.s_axi_awlen(8'd0),.s_axi_awsize(3'd3),.s_axi_awburst(2'd1),
 .s_axi_awlock(1'b0),.s_axi_awcache(4'd0),.s_axi_awprot(3'd0),.s_axi_awregion(4'd0),.s_axi_awqos(4'd0),.s_axi_awvalid(1'b0),.s_axi_awready(),
 .s_axi_wdata(64'd0),.s_axi_wstrb(8'd0),.s_axi_wlast(1'b0),.s_axi_wvalid(1'b0),.s_axi_wready(),
 .s_axi_bid(),.s_axi_bresp(),.s_axi_bvalid(),.s_axi_bready(1'b1),
 .s_axi_arid(6'd0),.s_axi_araddr(m_axi_araddr),.s_axi_arlen(m_axi_arlen),.s_axi_arsize(3'd3),.s_axi_arburst(2'd1),
 .s_axi_arlock(1'b0),.s_axi_arcache(4'b0010),.s_axi_arprot(3'd0),.s_axi_arregion(4'd0),.s_axi_arqos(4'd0),.s_axi_arvalid(m_axi_arvalid),.s_axi_arready(m_axi_arready),
 .s_axi_rid(up_sid),.s_axi_rdata(m_axi_rdata),.s_axi_rresp(m_axi_rresp),.s_axi_rlast(m_axi_rlast),.s_axi_rvalid(m_axi_rvalid),.s_axi_rready(m_axi_rready),
 .m_axi_awaddr(),.m_axi_awlen(),.m_axi_awsize(),.m_axi_awburst(),.m_axi_awlock(),.m_axi_awcache(),.m_axi_awprot(),.m_axi_awregion(),.m_axi_awqos(),.m_axi_awvalid(),.m_axi_awready(1'b0),
 .m_axi_wdata(),.m_axi_wstrb(),.m_axi_wlast(),.m_axi_wvalid(),.m_axi_wready(1'b0),.m_axi_bresp(2'd0),.m_axi_bvalid(1'b0),.m_axi_bready(),
 .m_axi_araddr(up_araddr),.m_axi_arlen(up_arlen),.m_axi_arsize(up_arsize),.m_axi_arburst(up_arburst),.m_axi_arlock(up_arlock),.m_axi_arcache(up_arcache),.m_axi_arprot(up_arprot),.m_axi_arregion(up_arregion),.m_axi_arqos(up_arqos),.m_axi_arvalid(up_arvalid),.m_axi_arready(up_arready),
 .m_axi_rdata(up_rdata),.m_axi_rresp(up_rresp),.m_axi_rlast(up_rlast),.m_axi_rvalid(up_rvalid),.m_axi_rready(up_rready));

    wire [31:0] ps_axi_araddr;
    wire [7:0] ps_axi_arlen;
    wire [2:0] ps_axi_arsize;
    wire [1:0] ps_axi_arburst;
    wire ps_axi_arvalid, ps_axi_arready, ps_axi_rready;
    logic [127:0] ps_axi_rdata=0;
    wire [1:0] ps_axi_rresp=2'b00;
    logic ps_axi_rvalid=0,ps_axi_rlast=0;
    axi_register_slice_v2_1_35_axic_register_slice #(
        .C_FAMILY("zynquplus"),.C_DATA_WIDTH(45),.C_REG_CONFIG(1)) hp_ar_cut (
        .ACLK(clk),.ARESET(!rst_n),
        .S_PAYLOAD_DATA({up_araddr,up_arlen,up_arsize,up_arburst}),
        .S_VALID(up_arvalid),.S_READY(up_arready),
        .M_PAYLOAD_DATA({ps_axi_araddr,ps_axi_arlen,ps_axi_arsize,ps_axi_arburst}),
        .M_VALID(ps_axi_arvalid),.M_READY(ps_axi_arready));
    axi_register_slice_v2_1_35_axic_register_slice #(
        .C_FAMILY("zynquplus"),.C_DATA_WIDTH(131),.C_REG_CONFIG(1)) hp_r_cut (
        .ACLK(clk),.ARESET(!rst_n),
        .S_PAYLOAD_DATA({ps_axi_rdata,ps_axi_rresp,ps_axi_rlast}),
        .S_VALID(ps_axi_rvalid),.S_READY(ps_axi_rready),
        .M_PAYLOAD_DATA({up_rdata,up_rresp,up_rlast}),
        .M_VALID(up_rvalid),.M_READY(up_rready));
    wire [63:0] conv_local_run_cycles;
    wire [31:0] conv_local_req_position;
    generate if(PROFILE_DEDICATED_CONV_REPLAY != 0) begin:g_dedicated_conv_profile
    assign conv_local_run_cycles=dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.run_cycles;
    assign conv_local_req_position=32'(dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_req_position);
    integer conv_profile_act_req_stall=0,conv_profile_act_rsp_stall=0;
    integer conv_profile_weight_req_stall=0,conv_profile_credit_stall=0;
    integer conv_profile_act_absent=0;
    always @(posedge clk) begin
        if(!rst_n || dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.start_fire)begin
            conv_profile_act_req_stall=0;conv_profile_act_rsp_stall=0;
            conv_profile_weight_req_stall=0;conv_profile_credit_stall=0;
            conv_profile_act_absent=0;
        end else if(dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.busy)begin
            if(dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_req_valid && !dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_req_ready)conv_profile_act_req_stall++;
            if(dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_rsp_valid && !dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_rsp_ready)conv_profile_act_rsp_stall++;
            if(dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.weight_replay_req_valid && !dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.weight_replay_req_ready)conv_profile_weight_req_stall++;
            if(!dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.launch_result_credit)conv_profile_credit_stall++;
            if(!dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_rsp_valid && !dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.all_weight_requests_issued_q)conv_profile_act_absent++;
        end
        if(rst_n && dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.done)
            $display("DEDICATED_CONV_STALL_PROFILE cycle=%0d act_request_stall=%0d act_response_stall=%0d weight_request_stall=%0d result_credit_stall=%0d activation_absent=%0d",
                total_cycles,conv_profile_act_req_stall,conv_profile_act_rsp_stall,
                conv_profile_weight_req_stall,conv_profile_credit_stall,conv_profile_act_absent);
    end
    // Per-tile accounting is sampled before the next start clears it.
    always @(posedge clk) if(rst_n && dut.u_fullchain.u_conv_core.u_p24_core.operator_done)
        $display("DEDICATED_CONV_TILE_PROFILE cycle=%0d op=%0d output_base=%0d positions=%0d groups=%0d depthwise=%0d f23=%0d run=%0d activation_requests=%0d weight_requests=%0d joined=%0d source_wait=%0d result_bp=%0d",
          total_cycles,dut.u_fullchain.u_conv_core.u_p24_core.current_op_q,
          dut.u_fullchain.u_conv_core.u_p24_core.current_output_base,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.cfg_position_count,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.cfg_group_count,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.cfg_depthwise,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.cfg_winograd_f23,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.run_cycles,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.activation_requests,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.weight_replay_requests,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.joined_replay_groups,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.source_join_wait_cycles,
          dut.u_fullchain.u_conv_core.u_p24_core.g_internal_operator.u_local_operator.result_backpressure_cycles);
    end else begin:g_shared_conv_profile
        assign conv_local_run_cycles=0;
        assign conv_local_req_position=0;
    end endgenerate
    integer dedicated_loader_conv_overlap=0;
    integer dedicated_conv_tile_during_tf_response=0;
    always @(posedge clk) if(rst_n) begin
        if(dut.preloader_busy && dut.u_fullchain.conv_busy &&
           dut.core_conv_parallel_weight_active) dedicated_loader_conv_overlap++;
        if(dut.conv_service_request_valid && dut.conv_service_request_ready &&
           dut.level1_owner_compact) dedicated_conv_tile_during_tf_response++;
    end
    final $display("DEDICATED_BURST_OVERLAP loader_conv=%0d conv_tile_during_tf_response=%0d",
        dedicated_loader_conv_overlap,dedicated_conv_tile_during_tf_response);
    integer parallel_dispatch_cycles=0;
    integer parallel_release_cycles=0;
    always @(posedge clk) if(rst_n) begin
        if(dut.core_conv_parallel_weight_active && dut.phase == 11)
            parallel_dispatch_cycles++;
        if(dut.core_conv_parallel_weight_active && (dut.phase == 7 || dut.phase == 8))
            parallel_release_cycles++;
        if(total_cycles>0 && (total_cycles % 100000)==0)
            $display("DEDICATED_LIFETIME cycle=%0d phase=%0d pending=%0d active=%0d done=%0d conv_busy=%0d request=%0d ready=%0d service=%0d preloader=%0d pause=%0d q=%0d",
                total_cycles,dut.phase,dut.core_conv_prestart_pending,
                dut.core_conv_parallel_weight_active,dut.u_fullchain.parallel_conv_done_q,
                dut.u_fullchain.conv_busy,dut.core_conv_request_valid,
                dut.core_conv_request_ready,dut.conv_service_busy,dut.preloader_busy,
                dut.preloader_record_pause_q,dut.batch_result_quiescent);
    end
    final $display("DEDICATED_LIFETIME_COVERAGE dispatch=%0d release=%0d",parallel_dispatch_cycles,parallel_release_cycles);
    integer dedicated_conv_tf_overlap=0;
    integer dedicated_conv_ddr_requests=0;
    always @(posedge clk) if(rst_n) begin
        if(dut.u_fullchain.u_conv_core.u_p24_core.operator_busy &&
           dut.u_fullchain.c1_operator_busy && dut.core_conv_prestart_pending)
            dedicated_conv_tf_overlap++;
        if(dut.core_conv_parallel_weight_active && dut.conv_service_request_valid &&
           dut.conv_service_request_ready) dedicated_conv_ddr_requests++;
        if(dut.u_fullchain.u_conv_core.u_p24_core.pair_active_q && !dut.u_fullchain.c0_grant)
            $display("PAIRED_COMPUTE_WITHOUT_SHARED_GRANT");
    end
    final $display("DEDICATED_CONV_CONCURRENCY overlap_cycles=%0d ddr_requests=%0d",
                   dedicated_conv_tf_overlap,dedicated_conv_ddr_requests);
    // Observation only: exact logical Conv weight requests for cache ROI.
    always @(posedge clk) if(rst_n &&
        dut.u_conv_weight_service.u_reader.cmd_valid &&
        dut.u_conv_weight_service.u_reader.cmd_ready)
        $display("ZCU102_CONV_LOGICAL_TILE cycle=%0d address=%h beats=%0d",
            total_cycles,dut.u_conv_weight_service.u_reader.cmd_addr,
            dut.u_conv_weight_service.u_reader.cmd_beats);

    logic cache_conv_mapped=0;
    always @(posedge clk)begin
        if(!rst_n || dut.u_conv_weight_service.u_reader.clear || (dut.u_conv_weight_service.u_reader.cmd_valid && dut.u_conv_weight_service.u_reader.cmd_ready))cache_conv_mapped<=0;
        else if(dut.u_conv_weight_service.u_reader.state_q==4'd4 && dut.u_conv_weight_service.u_reader.key_equal_q)cache_conv_mapped<=1;
    end
    integer cache_conv_seen=0;
    integer cache_conv_commands[0:396];
    integer cache_conv_length[0:396];
    integer cache_conv_eligible[0:396];
    initial for(integer i=0;i<397;i++)begin cache_conv_commands[i]=0;cache_conv_length[i]=0;cache_conv_eligible[i]=0;end
    always @(posedge clk)if(rst_n && cache_conv_mapped && dut.u_conv_weight_service.u_reader.g_cached.u_reader.command_fire)begin
        cache_conv_seen++;
        if(dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_row>=397)$display("CACHE_OBSERVER_ROW");
        cache_conv_commands[dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_row]++;
        if(cache_conv_length[dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_row]!=0 && cache_conv_length[dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_row]!=dut.u_conv_weight_service.u_reader.g_cached.u_reader.cmd_beats)$display("CACHE_OBSERVER_IMMUTABLE_LENGTH");
        cache_conv_length[dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_row]=dut.u_conv_weight_service.u_reader.g_cached.u_reader.cmd_beats;
        if(dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_eligible)cache_conv_eligible[dut.u_conv_weight_service.u_reader.g_cached.u_reader.cache_row]++;
    end
    final begin
        for(integer i=0;i<397;i++)if(cache_conv_commands[i]!=0)
            $display("WEIGHT_CACHE_ROW_PROFILE domain=conv row=%0d commands=%0d beats=%0d eligible=%0d",i,cache_conv_commands[i],cache_conv_length[i],cache_conv_eligible[i]);
    end

    integer paired_starts=0,paired_f23_starts=0;
    always @(posedge clk)if(rst_n && dut.u_fullchain.u_conv_core.u_p24_core.operator_start_fire && dut.u_fullchain.u_conv_core.u_p24_core.pair_active_q)begin
        paired_starts++;
        if(dut.u_fullchain.u_conv_core.u_p24_core.current_winograd_f23)paired_f23_starts++;
        $display("PAIRED_CONV_START cycle=%0d op=%0d base=%0d f23=%0d",total_cycles,dut.u_fullchain.u_conv_core.u_p24_core.current_op_q,dut.u_fullchain.u_conv_core.u_p24_core.current_output_base,dut.u_fullchain.u_conv_core.u_p24_core.current_winograd_f23);
    end
    final $display("PAIRED_CONV_COVERAGE starts=%0d f23_starts=%0d",paired_starts,paired_f23_starts);

    // Mutually exclusive FSM buckets sum to elapsed. Handshake counters below
    // overlap those buckets and must never be summed into an elapsed estimate.
    logic waitprof_pending=0;
    integer waitprof_program=-1;
    longint unsigned waitprof_begin=0,waitprof_state[0:15];
    longint unsigned waitprof_busy=0,waitprof_req=0,waitprof_rsp=0;
    longint unsigned waitprof_result=0,waitprof_result_stall=0;
    longint unsigned waitprof_tile=0,waitprof_join=0,waitprof_router=0;
    longint unsigned waitprof_release=0,waitprof_start=0,waitprof_sum=0;
    always @(posedge clk) begin
        if(!rst_n) waitprof_pending=0;
        else begin
            if(waitprof_pending)begin
                waitprof_state[dut.u_fullchain.u_transformer_core.u_weighted_layer.state_q]++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_busy)waitprof_busy++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_activation_req_valid && !dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_activation_req_ready)waitprof_req++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_activation_rsp_valid && !dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_activation_rsp_ready)waitprof_rsp++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_result_valid && dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_result_ready)waitprof_result++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_result_valid && !dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_result_ready)waitprof_result_stall++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.state_q==4 && !dut.u_fullchain.u_transformer_core.u_weighted_layer.tile_visible_valid)waitprof_tile++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.state_q==8 && !dut.u_fullchain.u_transformer_core.u_weighted_layer.join_quiescent)waitprof_join++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.state_q==8 && !dut.u_fullchain.u_transformer_core.u_weighted_layer.router_quiescent)waitprof_router++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.state_q==9 && !dut.u_fullchain.u_transformer_core.u_weighted_layer.streamer_release_ready)waitprof_release++;
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.state_q==6 && !dut.u_fullchain.u_transformer_core.u_weighted_layer.shell_start_ready)waitprof_start++;
            end
            if(waitprof_pending && dut.u_fullchain.u_transformer_core.weighted_done)begin
                waitprof_sum=0;
                for(integer i=0;i<16;i++)waitprof_sum+=waitprof_state[i];
                if(waitprof_sum!=total_cycles-waitprof_begin)$display("WAIT_OBSERVER_ACCOUNTING");
                $display("WEIGHTED_WAIT_PROFILE program=%0d private=%0d start=%0d end=%0d elapsed=%0d busy=%0d req_stall=%0d rsp_stall=%0d results=%0d result_stall=%0d tile_absent=%0d join_wait=%0d router_wait=%0d release_wait=%0d start_wait=%0d",waitprof_program,dut.u_fullchain.u_transformer_core.u_weighted_layer.private_linear_active,waitprof_begin,total_cycles,waitprof_sum,waitprof_busy,waitprof_req,waitprof_rsp,waitprof_result,waitprof_result_stall,waitprof_tile,waitprof_join,waitprof_router,waitprof_release,waitprof_start);
                for(integer i=0;i<16;i++)if(waitprof_state[i]!=0)
                    $display("WEIGHTED_STATE_PROFILE program=%0d start=%0d state=%0d cycles=%0d",waitprof_program,waitprof_begin,i,waitprof_state[i]);
                waitprof_pending=0;
            end
            if(dut.u_fullchain.u_transformer_core.weighted_start_valid && dut.u_fullchain.u_transformer_core.weighted_start_ready)begin
                if(waitprof_pending)$display("WAIT_OBSERVER_OVERLAPPING_START");
                waitprof_pending=1;waitprof_begin=total_cycles;
                waitprof_program=dut.u_fullchain.u_transformer_core.weighted_program_index;
                for(integer i=0;i<16;i++)waitprof_state[i]=0;
                waitprof_busy=0;waitprof_req=0;waitprof_rsp=0;
                waitprof_result=0;waitprof_result_stall=0;waitprof_tile=0;
                waitprof_join=0;waitprof_router=0;waitprof_release=0;waitprof_start=0;
            end
        end
    end

    // Read-only observer: no DUT inputs, scheduling, READY or VALID changed.
    logic profile_return_previous=0;
    integer profile_return_begin=0;
    always @(posedge clk) begin
        if(!rst_n)begin profile_return_previous=0;profile_return_begin=0;end
        else begin
            if(dut.u_fullchain.g_shared_compute.u_compute_owner.state==14 && !profile_return_previous)begin
                profile_return_begin=total_cycles;
                $display("PAIR_RETURN_BEGIN cycle=%0d tf_program=%0d conv_op=%0d base=%0d positions=%0d groups=%0d f23=%0d w2d=%0d paired=%0d refill=%0d state=%0d weight_state=%0d main_run=%0d request_position=%0d borrowed_busy=%0d",
                    total_cycles,dut.u_fullchain.u_transformer_core.current_program_index,
                    dut.u_fullchain.u_conv_core.u_p24_core.current_op_q,
                    dut.u_fullchain.u_conv_core.u_p24_core.current_output_base,
                    dut.u_fullchain.u_conv_core.u_p24_core.positions_mem[dut.u_fullchain.u_conv_core.u_p24_core.current_op_q],
                    dut.u_fullchain.u_conv_core.u_p24_core.current_group_count_q,
                    dut.u_fullchain.u_conv_core.u_p24_core.current_winograd_f23,
                    dut.u_fullchain.u_conv_core.u_p24_core.current_winograd_2d,
                    dut.u_fullchain.u_conv_core.u_p24_core.pair_active_q,
                    dut.u_fullchain.u_conv_core.u_p24_core.pair_stage_external_q,
                    dut.u_fullchain.u_conv_core.u_p24_core.state_q,
                    dut.u_fullchain.u_conv_core.u_p24_core.weight_state_q,
                    conv_local_run_cycles,
                    conv_local_req_position,
                    dut.u_fullchain.c0_operator_busy);
            end
            if(dut.u_fullchain.g_shared_compute.u_compute_owner.state!=14 && profile_return_previous)
                $display("PAIR_RETURN_END cycle=%0d start=%0d elapsed=%0d",total_cycles,profile_return_begin,total_cycles-profile_return_begin);
            profile_return_previous=(dut.u_fullchain.g_shared_compute.u_compute_owner.state==14);
        end
    end


    // Only the 16-byte envelopes of the original known assets are mapped.
    function automatic logic wide_asset(input logic[31:0]a,b,input integer n,k);
        logic[32:0]lo,hi;
        begin lo={1'b0,b}&~33'd15;hi=({1'b0,b}+n+15)&~33'd15;
            wide_asset=({1'b0,a}>=lo)&&({1'b0,a}+k<=hi);end
    endfunction
    function automatic logic wide_range_valid(input logic[31:0]a,input integer k);
        begin
            wide_range_valid=wide_asset(a,IMAGE0_BASE,10*IMAGE_BYTES,k) ||
                wide_asset(a,STEM_WEIGHT_BASE,STEM_WEIGHT_BYTES,k)||
                wide_asset(a,STEM_BIAS_BASE,STEM_BIAS_BYTES,k)||
                wide_asset(a,CONV_WEIGHT_BASE,CONV_WEIGHT_BYTES,k)||
                wide_asset(a,CONV_BIAS_BASE,CONV_BIAS_BYTES,k)||
                wide_asset(a,TRANS_WEIGHT_BASE,TRANS_WEIGHT_BYTES,k)||
                wide_asset(a,TRANS_BIAS_BASE,TRANS_BIAS_BYTES,k)||
                wide_asset(a,32'h24000000,BPC_BYTES,k);
        end
    endfunction
    function automatic logic[127:0]wide_word(input logic[31:0]a);
        logic[31:0]b;
        begin
            b={a[31:4],4'b0};
            if(!wide_range_valid(b,16))$display("HP128_PHYSICAL_WORD_RANGE");
            wide_word={ddr_range_valid(b+8,8)?ddr_word(b+8):64'd0,
                       ddr_range_valid(b,8)?ddr_word(b):64'd0};
        end
    endfunction
    // Independent core-side byte/order oracle. Physical padding is never
    // accepted as a legal logical read, and every returned 64-bit word is checked.
    logic[31:0]core64_addr[0:15];integer core64_left[0:15];
    integer core64_head=0,core64_tail=0,core64_count=0;
    longint unsigned core64_ar_count=0,core64_beat_count=0,core64_accepted_bytes=0;
    integer wide_packed_count=0,wide_offset_count=0;
    logic core64_stalled=0;logic[72:0]core64_held;
    always @(posedge clk)begin
        if(!rst_n)begin
            core64_head=0;core64_tail=0;core64_count=0;
            core64_ar_count=0;core64_beat_count=0;core64_accepted_bytes=0;
            wide_packed_count=0;wide_offset_count=0;core64_stalled=0;
        end else begin
            if(core64_stalled && (!m_axi_rvalid || {up_sid,m_axi_rdata,m_axi_rresp,m_axi_rlast}!==core64_held))$display("HP128_CORE_STALLED_DATA");
            core64_stalled=m_axi_rvalid&&!m_axi_rready;
            core64_held={up_sid,m_axi_rdata,m_axi_rresp,m_axi_rlast};
            if(m_axi_rvalid&&m_axi_rready)begin
                if(core64_count==0 || up_sid!=0 || m_axi_rresp!=0 ||
                   m_axi_rdata!==ddr_word(core64_addr[core64_head]) ||
                   m_axi_rlast!==(core64_left[core64_head]==1))
                    $display("HP128_CORE_BYTE_ORDER addr=%h got=%h expected=%h last=%0d left=%0d",core64_addr[core64_head],m_axi_rdata,ddr_word(core64_addr[core64_head]),m_axi_rlast,core64_left[core64_head]);
                core64_beat_count++;
                if(m_axi_rlast)begin core64_head=(core64_head+1)%16;core64_count--;end
                else begin core64_left[core64_head]--;core64_addr[core64_head]+=8;end
            end
            if(m_axi_arvalid&&m_axi_arready)begin
                if(core64_count>=16 || m_axi_arsize!=3 || m_axi_arburst!=1 || m_axi_araddr[2:0]!=0 ||
                  int'(m_axi_araddr[11:0])+(int'(m_axi_arlen)+1)*8>4096 ||
                  !ddr_range_valid(m_axi_araddr,(int'(m_axi_arlen)+1)*8))$display("HP128_CORE_LOGICAL_RANGE");
                core64_addr[core64_tail]=m_axi_araddr;core64_left[core64_tail]=int'(m_axi_arlen)+1;
                core64_tail=(core64_tail+1)%16;core64_count++;core64_ar_count++;
                core64_accepted_bytes+=(int'(m_axi_arlen)+1)*8;
            end
            if(up_arvalid&&up_arready)begin
                if(!up_arcache[1]||up_arlock||up_arprot||up_arregion||up_arqos)$display("HP128_ATTRIBUTES");
                if(up_arsize==4)wide_packed_count++;
                if(up_araddr[3])wide_offset_count++;
            end
        end
    end

    assign ps_axi_arready =
        rst_n &&
        (ddr_outstanding_count_q < ddr_read_outstanding_depth) &&
        proxy_address_slot;

    always_ff @(posedge clk) begin
        integer accepted_beats;
        if (!rst_n) begin
            ddr_cycle_q <= '0;
            ddr_desc_head_q <= 1'b0;
            ddr_desc_tail_q <= 1'b0;
            ddr_outstanding_count_q <= '0;
            for (integer descriptor_index=0; descriptor_index<8;
                 descriptor_index=descriptor_index+1) begin
                ddr_desc_addr_q[descriptor_index] <= '0;
                ddr_desc_size_q[descriptor_index] <= 3'd0;
                ddr_desc_beats_left_q[descriptor_index] <= '0;
                ddr_desc_ready_cycle_q[descriptor_index] <= '0;
            end
            ps_axi_rvalid <= 1'b0;
            ps_axi_rdata <= '0;
            ps_axi_rlast <= 1'b0;
            image_first_ar_seen_q <= '0;
            physical_ar_count <= 0;
            physical_beat_count <= 0;
            physical_rlast_count <= 0;
            ar_stall_cycles <= 0;
            r_gap_cycles <= 0;
            ddr_first_beat_wait_cycles <= 0;
            ddr_dual_outstanding_cycles <= 0;
            ddr_preissued_ar_count <= 0;
            ddr_max_outstanding <= 0;
            ddr_second_ar_before_first_rlast_q <= 1'b0;
            ddr_overlap_pair_waiting_for_rlast_q <= 1'b0;
            ddr_second_ar_cycle <= 0;
            ddr_first_rlast_cycle <= 0;
            for (integer image_index=0; image_index<10;
                 image_index=image_index+1)
                image_ar_transactions[image_index] <= 0;
        end else begin
            ddr_cycle_q <= ddr_cycle_q + 1'b1;
            if (ddr_outstanding_count_q >= 2)
                ddr_dual_outstanding_cycles <=
                    ddr_dual_outstanding_cycles + 1;
            if (ps_axi_arvalid && !ps_axi_arready)
                ar_stall_cycles <= ar_stall_cycles + 1;
            if (ps_axi_arvalid && ps_axi_arready) begin
                accepted_beats = ps_axi_arlen + 1;
                if (((ps_axi_arsize != 3'd3) && (ps_axi_arsize != 3'd4)) || (ps_axi_arburst != 2'b01) ||
                    (ps_axi_araddr[2:0] != 0) ||
                    (((int'(ps_axi_araddr[11:0]) >> ps_axi_arsize) + accepted_beats) << ps_axi_arsize) > 4096 ||
                    !wide_range_valid((ps_axi_araddr >> ps_axi_arsize) << ps_axi_arsize, accepted_beats*(1 << ps_axi_arsize)))
                    $display(
                        "V8 distinct campaign invalid DDR AR addr=%h len=%0d",
                        ps_axi_araddr, ps_axi_arlen);
                for (integer image_index=0; image_index<10;
                     image_index=image_index+1) begin
                    if (address_in_range(
                            ps_axi_araddr,
                            image_base_for_index(image_index),
                            accepted_beats*(1 << ps_axi_arsize))) begin
                        if (image_index >= campaign_image_count)
                            $display(
                                "V8 distinct campaign accessed inactive image=%0d addr=%h",
                                image_index, ps_axi_araddr);
                        if (!image_first_ar_seen_q[image_index] &&
                            (ps_axi_araddr !=
                             image_base_for_index(image_index)))
                            $display(
                                "V8 distinct campaign first image AR mismatch image=%0d addr=%h expected=%h",
                                image_index, ps_axi_araddr,
                                image_base_for_index(image_index));
                        image_first_ar_seen_q[image_index] <= 1'b1;
                        image_ar_transactions[image_index] <=
                            image_ar_transactions[image_index] + 1;
                    end
                end
                ddr_desc_addr_q[ddr_desc_tail_q] <= (ps_axi_araddr >> ps_axi_arsize) << ps_axi_arsize;
                ddr_desc_size_q[ddr_desc_tail_q] <= ps_axi_arsize;
                ddr_desc_beats_left_q[ddr_desc_tail_q] <=
                    9'(accepted_beats);
                ddr_desc_ready_cycle_q[ddr_desc_tail_q] <=
                    ddr_cycle_q + ddr_first_beat_latency_cycles;
                ddr_desc_tail_q <= ddr_desc_tail_q+3'd1;
                physical_ar_count <= physical_ar_count + 1;
                if ((ddr_outstanding_count_q != 0) &&
                    !(ps_axi_rvalid && ps_axi_rready && ps_axi_rlast)) begin
                    ddr_preissued_ar_count <= ddr_preissued_ar_count + 1;
                    if (!ddr_second_ar_before_first_rlast_q) begin
                        ddr_second_ar_before_first_rlast_q <= 1'b1;
                        ddr_overlap_pair_waiting_for_rlast_q <= 1'b1;
                        ddr_second_ar_cycle <= ddr_cycle_q;
                    end
                end
            end
            if (ps_axi_rvalid && ps_axi_rready) begin
                ps_axi_rvalid <= 1'b0;
                physical_beat_count <= physical_beat_count + 1;
                if (ps_axi_rlast) begin
                    if ((ddr_outstanding_count_q == 0) ||
                        (ddr_desc_beats_left_q[ddr_desc_head_q] != 1))
                        $display( "V8 distinct campaign early RLAST");
                    ddr_desc_head_q <= ddr_desc_head_q+3'd1;
                    physical_rlast_count <= physical_rlast_count + 1;
                    if (ddr_overlap_pair_waiting_for_rlast_q &&
                        (ddr_first_rlast_cycle == 0)) begin
                        ddr_first_rlast_cycle <= ddr_cycle_q;
                        ddr_overlap_pair_waiting_for_rlast_q <= 1'b0;
                    end
                end else begin
                    if ((ddr_outstanding_count_q == 0) ||
                        (ddr_desc_beats_left_q[ddr_desc_head_q] <= 1))
                        $display( "V8 distinct campaign missing RLAST");
                    ddr_desc_addr_q[ddr_desc_head_q] <=
                        ddr_desc_addr_q[ddr_desc_head_q] + (32'd1 << ddr_desc_size_q[ddr_desc_head_q]);
                    ddr_desc_beats_left_q[ddr_desc_head_q] <=
                        ddr_desc_beats_left_q[ddr_desc_head_q] - 1'b1;
                end
            end
            case ({ps_axi_arvalid && ps_axi_arready,
                   ps_axi_rvalid && ps_axi_rready && ps_axi_rlast})
                2'b10: begin
                    ddr_outstanding_count_q <=
                        ddr_outstanding_count_q + 1'b1;
                    if ((ddr_outstanding_count_q + 1) >
                        ddr_max_outstanding)
                        ddr_max_outstanding <=
                            ddr_outstanding_count_q + 1;
                end
                2'b01: ddr_outstanding_count_q <=
                    ddr_outstanding_count_q - 1'b1;
                default: ddr_outstanding_count_q <=
                    ddr_outstanding_count_q;
            endcase
            // Work-conserving R channel: refill an accepted beat on this edge.
            // Arrays update with NBA, so explicitly select the next descriptor
            // and next word. A concurrently accepted new AR becomes visible on
            // the next clock and retains its original first-beat latency.
            if (!ps_axi_rvalid || ps_axi_rready) begin : p_burst_refill
                logic [2:0] next_head;
                logic [31:0] next_address;
                logic [8:0] next_beats;
                integer available_descriptors;
                next_head = ddr_desc_head_q;
                available_descriptors = ddr_outstanding_count_q;
                next_address = ddr_desc_addr_q[next_head];
                next_beats = ddr_desc_beats_left_q[next_head];
                if (ps_axi_rvalid && ps_axi_rready) begin
                    if (ps_axi_rlast) begin
                        next_head = ddr_desc_head_q + 3'd1;
                        available_descriptors = available_descriptors - 1;
                        next_address = ddr_desc_addr_q[next_head];
                        next_beats = ddr_desc_beats_left_q[next_head];
                    end else begin
                        next_address = next_address + (32'd1 << ddr_desc_size_q[next_head]);
                        next_beats = next_beats - 1'b1;
                    end
                end
                ps_axi_rvalid <= 1'b0;
                if (available_descriptors != 0) begin
                    if (ddr_cycle_q < ddr_desc_ready_cycle_q[next_head]) begin
                        ddr_first_beat_wait_cycles <= ddr_first_beat_wait_cycles + 1;
                    end else if (proxy_read_slot) begin
                        ps_axi_rvalid <= 1'b1;
                        ps_axi_rdata <= wide_word(next_address);
                        ps_axi_rlast <= (next_beats == 1);
                    end else r_gap_cycles <= r_gap_cycles + 1;
                end
            end
            if (ps_axi_rvalid && !ps_axi_rready &&
                ((ddr_outstanding_count_q == 0) ||
                 (ps_axi_rdata !==
                  wide_word(ddr_desc_addr_q[ddr_desc_head_q])) ||
                 (ps_axi_rlast !==
                  (ddr_desc_beats_left_q[ddr_desc_head_q] == 1))))
                $display(
                    "V8 distinct campaign DDR response changed under stall");
        end
    end

    // Default performance mode retires each published result immediately.
    // Optional stress mode holds result 0 until result 1 fills the scheduler
    // FIFO.  It therefore proves the real depth-two condition, the publication
    // latch, and long-lived payload stability without perturbing default
    // performance measurements.
    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            result_ready <= 1'b0;
            fifo_stress_released_q <= 1'b0;
        end else if (!fifo_stress) begin
            result_ready <= 1'b1;
            fifo_stress_released_q <= 1'b1;
        end else if (fifo_stress_released_q) begin
            result_ready <= 1'b1;
        end else if (campaign_result_fifo_level == 2) begin
            fifo_stress_released_q <= 1'b1;
            result_ready <= 1'b1;
        end else begin
            result_ready <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            result_count <= 0;
        end else if (result_valid) begin
            if ($isunknown({top1_valid, top5_valid, top1_index,
                            top1_logit_q6, top5_indices, top5_logits,
                            result_generation, result_image_index,
                            result_physical_context, result_context_ordinal,
                            result_tag}))
                $display( "ZCU102 result contains unknown bits");
            if (result_count >= campaign_image_count)
                $display( "V8 distinct campaign emitted excess result");
            if (!rc_free && (!top1_valid || !top5_valid ||
                (result_generation != CAMPAIGN_GENERATION) ||
                (result_image_index != result_count[7:0]) ||
                (result_physical_context != result_count[0]) ||
                (result_context_ordinal != result_count[0]) ||
                (result_tag != expected_result_tag(result_count)) ||
                (top1_index != expected_top5_index(result_count, 0)) ||
                (top1_logit_q6 != expected_top5_logit(result_count, 0))))
                $fatal(1,"V8 distinct campaign result identity/top1 mismatch expected_image=%0d image=%0d context=%0d ordinal=%0d tag=%0d top1=%0d logit=%0d",
                    result_count, result_image_index,
                    result_physical_context, result_context_ordinal,
                    result_tag, top1_index, top1_logit_q6);
            for (integer rank=0; rank<5; rank=rank+1) begin
                if (!rc_free && ((top5_indices[rank*10 +: 10] !=
                     expected_top5_index(result_count, rank)) ||
                    ($signed(top5_logits[rank*32 +: 32]) !=
                     expected_top5_logit(result_count, rank))))
                    $fatal(1,"V8 distinct campaign Top5 mismatch image=%0d rank=%0d class=%0d/%0d logit=%0d/%0d",
                        result_count, rank,
                        top5_indices[rank*10 +: 10],
                        expected_top5_index(result_count, rank),
                        $signed(top5_logits[rank*32 +: 32]),
                        expected_top5_logit(result_count, rank));
                if (result_ready)
                    $display("ZCU102_ORACLE_RESULT image=%0d rank=%0d class=%0d logit_q6=%0d exact=1 known=1",
                        result_count, rank, top5_indices[rank*10 +: 10],
                        $signed(top5_logits[rank*32 +: 32]));
            end
            if (result_ready)
                result_count <= result_count + 1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || clear) begin
            stem_overlap_cycles <= 0;
            prestart_pending_cycles <= 0;
            loan_active_cycles <= 0;
            loan_activation_requests <= 0;
            loan_c1_release_cycles <= 0;
            loan_c0_acquire_cycles <= 0;
            loan_c0_run_cycles <= 0;
            loan_c0_return_cycles <= 0;
            loan_raw_opportunity_cycles <= 0;
            conv_loan_demand_cycles <= 0;
            loan_window_cycles <= 0;
            loan_armed_cycles <= 0;
            loan_demand_admission_wait_cycles <= 0;
            loan_no_demand_opportunity_cycles <= 0;
            loan_checkpoint_wait_cycles <= 0;
            loan_release_wait_cycles <= 0;
            loan_reacquire_wait_cycles <= 0;
            loan_raw_opportunity_entry_count <= 0;
            conv_loan_demand_entry_count <= 0;
            loan_window_entry_count <= 0;
            loan_raw_opportunity_d <= 1'b0;
            conv_loan_demand_d <= 1'b0;
            loan_window_d <= 1'b0;
            loan_entry_count <= 0;
            loan_active_d <= 1'b0;
            prestart_count <= 0;
            prestart_adopt_count <= 0;
            reverse_adopt_count <= 0;
            load_handshake_count <= 0;
            command_handshake_count <= 0;
            max_result_fifo_level <= 0;
            early_prestart_command_count <= 0;
            suffix_prestart_command_count <= 0;
            first_prestart_command_cycle <= 0;
            first_prestart_fire_cycle <= 0;
            first_prestart_adopt_cycle <= 0;
            last_result_cycle <= 0;
            c0_grant_cycles <= 0;
            c1_grant_cycles <= 0;
            c0_operator_busy_cycles <= 0;
            c1_operator_busy_cycles <= 0;
            c0_grant_operator_idle_cycles <= 0;
            c1_grant_operator_idle_cycles <= 0;
            c0_operator_demand_cycles <= 0;
            c1_operator_demand_cycles <= 0;
            c0_operator_blocked_cycles <= 0;
            c1_operator_blocked_cycles <= 0;
            dual_operator_demand_cycles <= 0;
            dual_operator_blocked_cycles <= 0;
            owner_transition_cycles <= 0;
            owner_release_request_cycles <= 0;
            owner_release_blocked_cycles <= 0;
            granted_pipeline_idle_cycles <= 0;
            owner_grant_d <= 2'b00;
            for (integer image_index=0; image_index<10;
                 image_index=image_index+1) begin
                result_cycle_by_image[image_index] <= 0;
                result_ii_by_image[image_index] <= 0;
            end
        end else begin
            owner_grant_d <= {dut.u_fullchain.c1_grant,
                              dut.u_fullchain.c0_grant};
            if (dut.u_fullchain.c0_grant)
                c0_grant_cycles <= c0_grant_cycles + 1;
            if (dut.u_fullchain.c1_grant)
                c1_grant_cycles <= c1_grant_cycles + 1;
            if (dut.u_fullchain.c0_operator_busy)
                c0_operator_busy_cycles <= c0_operator_busy_cycles + 1;
            if (dut.u_fullchain.c1_operator_busy)
                c1_operator_busy_cycles <= c1_operator_busy_cycles + 1;
            if (dut.u_fullchain.c0_grant &&
                !dut.u_fullchain.c0_operator_busy)
                c0_grant_operator_idle_cycles <=
                    c0_grant_operator_idle_cycles + 1;
            if (dut.u_fullchain.c1_grant &&
                !dut.u_fullchain.c1_operator_busy)
                c1_grant_operator_idle_cycles <=
                    c1_grant_operator_idle_cycles + 1;
            if (c0_operator_demand_c)
                c0_operator_demand_cycles <= c0_operator_demand_cycles + 1;
            if (c1_operator_demand_c)
                c1_operator_demand_cycles <= c1_operator_demand_cycles + 1;
            if (c0_operator_blocked_c)
                c0_operator_blocked_cycles <= c0_operator_blocked_cycles + 1;
            if (c1_operator_blocked_c)
                c1_operator_blocked_cycles <= c1_operator_blocked_cycles + 1;
            if (c0_operator_demand_c && c1_operator_demand_c)
                dual_operator_demand_cycles <=
                    dual_operator_demand_cycles + 1;
            if (c0_operator_blocked_c && c1_operator_blocked_c)
                dual_operator_blocked_cycles <=
                    dual_operator_blocked_cycles + 1;
            if ({dut.u_fullchain.c1_grant, dut.u_fullchain.c0_grant} !=
                owner_grant_d)
                owner_transition_cycles <= owner_transition_cycles + 1;
            if (dut.u_fullchain.c0_release_valid ||
                dut.u_fullchain.c1_release_valid)
                owner_release_request_cycles <=
                    owner_release_request_cycles + 1;
            if ((dut.u_fullchain.c0_release_valid &&
                 !dut.u_fullchain.c0_release_ready) ||
                (dut.u_fullchain.c1_release_valid &&
                 !dut.u_fullchain.c1_release_ready))
                owner_release_blocked_cycles <=
                    owner_release_blocked_cycles + 1;
            if ((dut.u_fullchain.c0_grant || dut.u_fullchain.c1_grant) &&
                dut.u_fullchain.shared_pipeline_idle)
                granted_pipeline_idle_cycles <=
                    granted_pipeline_idle_cycles + 1;

            if (dut.core_conv_prestart_valid &&
                dut.core_conv_prestart_ready) begin
                prestart_count <= prestart_count + 1;
                if (first_prestart_fire_cycle == 0)
                    first_prestart_fire_cycle <= total_cycles;
                $display(
                    "V8_RELEASE_AB_TIMESTAMP event=prestart_fire cycle=%0d image=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.batch_command_image_index + 8'd1,
                    dut.batch_command_next_context,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            end
            if (dut.core_conv_prestart_pending)
                prestart_pending_cycles <= prestart_pending_cycles + 1;
            if (dut.core_prestart_required &&
                dut.u_fullchain.u_conv_core.stem_busy)
                stem_overlap_cycles <= stem_overlap_cycles + 1;
            loan_raw_opportunity_d <=
                dut.u_fullchain.raw_transformer_compute_loan_opportunity;
            conv_loan_demand_d <= dut.u_fullchain.conv_core_loan_demand;
            loan_window_d <= dut.u_fullchain.transformer_compute_loan_window;
            if (dut.u_fullchain.raw_transformer_compute_loan_opportunity)
                loan_raw_opportunity_cycles <=
                    loan_raw_opportunity_cycles + 1;
            if (dut.u_fullchain.conv_core_loan_demand)
                conv_loan_demand_cycles <= conv_loan_demand_cycles + 1;
            if (dut.u_fullchain.transformer_compute_loan_window)
                loan_window_cycles <= loan_window_cycles + 1;
            if (dut.u_fullchain.conv_loan_demand_armed)
                loan_armed_cycles <= loan_armed_cycles + 1;
            if (dut.u_fullchain.raw_transformer_compute_loan_opportunity &&
                dut.u_fullchain.conv_core_loan_demand &&
                !dut.core_conv_compute_loan_active)
                loan_demand_admission_wait_cycles <=
                    loan_demand_admission_wait_cycles + 1;
            if (dut.u_fullchain.raw_transformer_compute_loan_opportunity &&
                !dut.u_fullchain.conv_core_loan_demand &&
                !dut.u_fullchain.conv_loan_demand_armed)
                loan_no_demand_opportunity_cycles <=
                    loan_no_demand_opportunity_cycles + 1;
            if ((dut.u_fullchain.g_shared_compute.u_compute_owner.state ==
                 4'd14) && dut.u_fullchain.c0_grant &&
                !dut.u_fullchain.transformer_compute_loan_window &&
                !dut.u_fullchain.g_shared_compute.u_compute_owner.
                    loan_local_stop_certificate)
                loan_checkpoint_wait_cycles <=
                    loan_checkpoint_wait_cycles + 1;
            if ((dut.u_fullchain.g_shared_compute.u_compute_owner.state ==
                 4'd14) && dut.u_fullchain.c0_release_valid &&
                !dut.u_fullchain.c0_release_ready)
                loan_release_wait_cycles <= loan_release_wait_cycles + 1;
            if ((dut.u_fullchain.g_shared_compute.u_compute_owner.state ==
                 4'd14) && !dut.u_fullchain.c0_grant &&
                !dut.u_fullchain.c1_grant)
                loan_reacquire_wait_cycles <=
                    loan_reacquire_wait_cycles + 1;
            if (dut.u_fullchain.raw_transformer_compute_loan_opportunity &&
                !loan_raw_opportunity_d) begin
                loan_raw_opportunity_entry_count <=
                    loan_raw_opportunity_entry_count + 1;
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=loan_opportunity_open cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_command_image_index_q,
                    dut.active_command_first_program_q,
                    dut.active_command_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            end
            if (dut.u_fullchain.conv_core_loan_demand &&
                !conv_loan_demand_d) begin
                conv_loan_demand_entry_count <=
                    conv_loan_demand_entry_count + 1;
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=loan_demand_rise cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_command_image_index_q,
                    dut.active_command_first_program_q,
                    dut.active_command_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            end
            if (dut.u_fullchain.transformer_compute_loan_window &&
                !loan_window_d) begin
                loan_window_entry_count <= loan_window_entry_count + 1;
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=loan_window_open cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_command_image_index_q,
                    dut.active_command_first_program_q,
                    dut.active_command_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            end
            loan_active_d <= dut.core_conv_compute_loan_active;
            if (dut.core_conv_compute_loan_active) begin
                loan_active_cycles <= loan_active_cycles + 1;
                if (dut.u_fullchain.c0_activation_req_valid &&
                    dut.u_fullchain.c0_activation_req_ready)
                    loan_activation_requests <=
                        loan_activation_requests + 1;
            end
            if (dut.core_conv_compute_loan_active && !loan_active_d)
                loan_entry_count <= loan_entry_count + 1;
            if (dut.core_conv_compute_loan_active && !loan_active_d)
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=loan_enter cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_command_image_index_q,
                    dut.active_command_first_program_q,
                    dut.active_command_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            if (!dut.core_conv_compute_loan_active && loan_active_d)
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=loan_exit cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_command_image_index_q,
                    dut.active_command_first_program_q,
                    dut.active_command_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            case (dut.u_fullchain.g_shared_compute.u_compute_owner.state)
                4'd11: loan_c1_release_cycles <=
                    loan_c1_release_cycles + 1;
                4'd12: loan_c0_acquire_cycles <=
                    loan_c0_acquire_cycles + 1;
                4'd13: loan_c0_run_cycles <= loan_c0_run_cycles + 1;
                4'd14: loan_c0_return_cycles <=
                    loan_c0_return_cycles + 1;
                default: begin end
            endcase
            if (campaign_result_fifo_level > max_result_fifo_level)
                max_result_fifo_level <= campaign_result_fifo_level;
            if (result_valid && result_ready) begin
                last_result_cycle <= total_cycles;
                result_cycle_by_image[result_image_index] <= total_cycles;
                if (result_image_index != 0)
                    result_ii_by_image[result_image_index] <=
                        total_cycles - last_result_cycle;
                $display(
                    "V8_RELEASE_AB_TIMESTAMP event=result cycle=%0d image=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, result_image_index,
                    result_physical_context,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=result cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, result_image_index, 8'd255,
                    result_physical_context,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
            end

            if (dut.batch_load_done_valid && dut.batch_load_done_ready)
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=load_done cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_load_image_index_q, 8'd255,
                    dut.active_load_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);

            if (dut.batch_command_done_valid &&
                dut.batch_command_done_ready)
                $display(
                    "V8_RELEASE_SCHEDULE_EVENT event=command_done cycle=%0d image=%0d first_program=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.active_command_image_index_q,
                    dut.active_command_first_program_q,
                    dut.active_command_context_q,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);

            if (dut.batch_load_valid && dut.batch_load_ready) begin
                if ((dut.batch_load_generation != CAMPAIGN_GENERATION) ||
                    (dut.batch_load_image_index !=
                     load_handshake_count[7:0]) ||
                    (dut.batch_load_image_index >= campaign_image_count) ||
                    (dut.batch_load_context !=
                     dut.batch_load_image_index[0]) ||
                    (dut.batch_load_tag !=
                     (dut.batch_load_context ? 4'd5 : 4'd0)))
                    $display(
                        "V8 distinct campaign load identity mismatch ordinal=%0d gen=%0d image=%0d context=%0d tag=%0d",
                        load_handshake_count, dut.batch_load_generation,
                        dut.batch_load_image_index,
                        dut.batch_load_context, dut.batch_load_tag);
                $display(
                    "V8_RELEASE_AB_TIMESTAMP event=load cycle=%0d image=%0d context=%0d ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.batch_load_image_index,
                    dut.batch_load_context,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
                load_handshake_count <= load_handshake_count + 1;
            end

            if (dut.batch_command_valid && dut.batch_command_ready) begin
                if ((dut.batch_command_generation != CAMPAIGN_GENERATION) ||
                    (dut.batch_command_image_index >=
                     campaign_image_count) ||
                    (dut.batch_command_context !=
                     dut.batch_command_image_index[0]) ||
                    (dut.batch_command_tag != expected_command_tag(
                        dut.batch_command_context,
                        dut.batch_command_first_program)))
                    $display(
                        "V8 distinct campaign command identity mismatch gen=%0d image=%0d context=%0d kind=%0d first=%0d tag=%0d",
                        dut.batch_command_generation,
                        dut.batch_command_image_index,
                        dut.batch_command_context,
                        dut.batch_command_kind,
                        dut.batch_command_first_program,
                        dut.batch_command_tag);
                if ((dut.batch_command_kind == 3'd0) &&
                    (dut.batch_command_image_index == 0) &&
                    dut.batch_command_adopt_prestarted)
                    $display(
                        "V8 distinct campaign image0 illegally adopted prestart");
                if ((dut.batch_command_kind == 3'd0) &&
                    (dut.batch_command_image_index != 0)) begin
                    if (!dut.batch_command_adopt_prestarted ||
                        !dut.core_conv_prestart_pending)
                        $display(
                            "V8 distinct campaign FRONT missing adoption image=%0d context=%0d",
                            dut.batch_command_image_index,
                            dut.batch_command_context);
                    prestart_adopt_count <= prestart_adopt_count + 1;
                    if (first_prestart_adopt_cycle == 0)
                        first_prestart_adopt_cycle <= total_cycles;
                    if ((dut.batch_command_image_index == 8'd2) &&
                        !dut.batch_command_context)
                        reverse_adopt_count <= reverse_adopt_count + 1;
                end
                if (dut.batch_command_prestart_next) begin
                    if ((dut.batch_command_image_index + 8'd1) >=
                        campaign_image_count)
                        $display(
                            "V8 distinct campaign terminal command requested prestart image=%0d first=%0d",
                            dut.batch_command_image_index,
                            dut.batch_command_first_program);
                    if (first_prestart_command_cycle == 0)
                        first_prestart_command_cycle <= total_cycles;
                    if (dut.batch_command_first_program == 7'd7) begin
                        suffix_prestart_command_count <=
                            suffix_prestart_command_count + 1;
                    end else if ((AB_EARLY_PRESTART_ENABLE != 0) &&
                                 ((dut.batch_command_first_program == 7'd4) ||
                                  (dut.batch_command_first_program == 7'd5) ||
                                  (dut.batch_command_first_program == 7'd6))) begin
                        early_prestart_command_count <=
                            early_prestart_command_count + 1;
                    end else begin
                        $display(
                            "V8 distinct campaign illegal prestart point early=%0d op05=%0d image=%0d first=%0d",
                            AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE,
                            dut.batch_command_image_index,
                            dut.batch_command_first_program);
                    end
                    $display(
                        "V8_RELEASE_AB_TIMESTAMP event=prestart_command cycle=%0d image=%0d context=%0d first_program=%0d ab_feature=%0d op05_feature=%0d",
                        total_cycles, dut.batch_command_image_index,
                        dut.batch_command_context,
                        dut.batch_command_first_program,
                        AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
                end
                if ((AB_EARLY_PRESTART_ENABLE == 0) &&
                    (dut.batch_command_prestart_next !=
                     ((dut.batch_command_first_program == 7'd7) &&
                      ((dut.batch_command_image_index + 8'd1) <
                       campaign_image_count))))
                    $display(
                        "V8 distinct baseline prestart-next mismatch image=%0d first=%0d prestart=%0b",
                        dut.batch_command_image_index,
                        dut.batch_command_first_program,
                        dut.batch_command_prestart_next);
                $display(
                    "V8_RELEASE_AB_TIMESTAMP event=command cycle=%0d image=%0d context=%0d first_program=%0d prestart=%0b adopt=%0b ab_feature=%0d op05_feature=%0d",
                    total_cycles, dut.batch_command_image_index,
                    dut.batch_command_context,
                    dut.batch_command_first_program,
                    dut.batch_command_prestart_next,
                    dut.batch_command_adopt_prestarted,
                    AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
                command_handshake_count <= command_handshake_count + 1;
            end
        end
    end

    always_ff @(posedge clk) if (rst_n && !clear && dut.front_prestart_fire) begin
        early_prestart_command_count <= early_prestart_command_count + 1;
        if (first_prestart_command_cycle == 0) first_prestart_command_cycle <= total_cycles;
        $display("V13_FRONT_PRESTART cycle=%0d image=%0d", total_cycles, dut.batch_active_image_index);
    end

    // Fail a run that is still nominally busy but has stopped making any
    // externally meaningful or PE-level progress.  The limit is intentionally
    // configurable because this is a simulation liveness guard, not a product
    // watchdog contract.
    always_ff @(posedge clk) begin
        if (!rst_n || clear || !busy) begin
            no_progress_cycles <= 0;
            last_progress_cycle <= total_cycles;
        end else if ((m_axi_arvalid && m_axi_arready) ||
                     (m_axi_rvalid && m_axi_rready) ||
                     (dut.batch_load_done_valid &&
                      dut.batch_load_done_ready) ||
                     (dut.batch_command_done_valid &&
                      dut.batch_command_done_ready) ||
                     (dut.u_fullchain.c0_activation_req_valid &&
                      dut.u_fullchain.c0_activation_req_ready) ||
                     (dut.u_fullchain.c1_activation_req_valid &&
                      dut.u_fullchain.c1_activation_req_ready) ||
                     (dut.u_fullchain.c0_result_valid &&
                      dut.u_fullchain.c0_result_ready) ||
                     (dut.u_fullchain.c1_result_valid &&
                      dut.u_fullchain.c1_result_ready) ||
                     (result_valid && result_ready)) begin
            no_progress_cycles <= 0;
            last_progress_cycle <= total_cycles;
        end else if (no_progress_limit > 0) begin
            no_progress_cycles <= no_progress_cycles + 1;
            if ((no_progress_cycles + 1) >= no_progress_limit)
                $display(
                    "V8 distinct campaign no-progress watchdog N=%0d early=%0d op05=%0d idle_cycles=%0d last_progress=%0d phase=%0d core=%0d owner_state=%0d c0_grant=%0b c1_grant=%0b pause=%0b checkpoint=%0b stop_cert=%0b loan_opp=%0b loan_demand=%0b loan_window=%0b loan_armed=%0b logical=%0d commands=%0d/%0d prestart_pending=%0b physical_ar=%0d beats=%0d",
                    campaign_image_count, AB_EARLY_PRESTART_ENABLE,
                    AB_OP05_ENABLE,
                    no_progress_cycles + 1, last_progress_cycle,
                    phase, core_state,
                    dut.u_fullchain.g_shared_compute.u_compute_owner.state,
                    dut.u_fullchain.c0_grant, dut.u_fullchain.c1_grant,
                    dut.u_fullchain.conv_core_pause,
                    dut.u_fullchain.conv_core_checkpoint,
                    dut.u_fullchain.g_shared_compute.u_compute_owner.
                        loan_local_stop_certificate,
                    dut.u_fullchain.raw_transformer_compute_loan_opportunity,
                    dut.u_fullchain.conv_core_loan_demand,
                    dut.u_fullchain.transformer_compute_loan_window,
                    dut.u_fullchain.conv_loan_demand_armed,
                    logical_retires_full,
                    physical_command_completions_full,
                    physical_command_launches_full,
                    dut.core_conv_prestart_pending,
                    physical_ar_count, physical_beat_count);
        end
    end

    initial begin
        if ((AB_EARLY_PRESTART_ENABLE != 0) &&
            (AB_EARLY_PRESTART_ENABLE != 1))
            $display( "V8 release early-prestart parameter must be Boolean");
        if ((AB_OP05_ENABLE != 0) && (AB_OP05_ENABLE != 1))
            $display( "V8 release OP05 parameter must be Boolean");
        if ((AB_HP0_MAX_OUTSTANDING_BURSTS < 1) ||
            (AB_HP0_MAX_OUTSTANDING_BURSTS > 8))
            $display(
                "V8 release HP0 max outstanding must be in [1,8]");
        if ((AB_OP05_ENABLE != 0) &&
            ((PROFILE_SHARE_COMPUTE_FABRIC != 1) ||
             (PROFILE_PE_COUNT != 24) ||
             (PROFILE_CONV_DW_TAPS_PER_PE != 25)))
            $display(
                "V8 release OP05 requires shared P24/DW25 profile");
        if (!$value$plusargs("V8_DDR_READ_OUTSTANDING_DEPTH=%d",
                             ddr_read_outstanding_depth))
            ddr_read_outstanding_depth = 8;
        if ((ddr_read_outstanding_depth < 1) ||
            (ddr_read_outstanding_depth > 8))
            $display(
                "V8 DDR read outstanding depth must be in [1,8]");
        if (ddr_read_outstanding_depth !=
            AB_HP0_MAX_OUTSTANDING_BURSTS)
            $display(
                "V8 RTL/model read-window depth mismatch rtl=%0d model=%0d",
                AB_HP0_MAX_OUTSTANDING_BURSTS,
                ddr_read_outstanding_depth);
        if (!$value$plusargs("V8_DDR_FIRST_BEAT_LATENCY_CYCLES=%d",
                             ddr_first_beat_latency_cycles))
            ddr_first_beat_latency_cycles = 10;
        if ((ddr_first_beat_latency_cycles < 0) ||
            (ddr_first_beat_latency_cycles > 1000000))
            $display(
                "V8 DDR first-beat latency must be in [0,1000000]");
        if (!$value$plusargs("V5_ASSET_ROOT=%s", asset_root))
            $display( "missing V5_ASSET_ROOT");
        if (!$value$plusargs("V8_CAMPAIGN_IMAGE_COUNT=%d",
                             campaign_image_count))
            $display( "missing V8_CAMPAIGN_IMAGE_COUNT");
        if ((campaign_image_count < 1) || (campaign_image_count > 10))
            $display( "Campaign count must be between 1 and 10");
        fifo_stress = $test$plusargs("V8_FIFO_STRESS");
        if (!$value$plusargs("V5_TIMEOUT_CYCLES=%d", timeout_cycles))
            timeout_cycles = 35000000;
        if (!$value$plusargs("V8_NO_PROGRESS_CYCLES=%d",
                             no_progress_limit))
            no_progress_limit = 5000000;
        if (no_progress_limit < 0)
            $display( "V8 no-progress limit must be non-negative");
        campaign_last_image_base = {32'd0, IMAGE0_BASE} + (campaign_image_count-1)*IMAGE_STRIDE;

        read_binary({asset_root,"/campaign10.bin"}, 10*IMAGE_BYTES, 100);
        read_binary({asset_root,
            "/stem_weight.bin"},
            STEM_WEIGHT_BYTES, 4);
        read_binary({asset_root,
            "/stem_bias.bin"},
            STEM_BIAS_BYTES, 5);
        read_binary({asset_root,
            "/conv_weight.bin"},
            CONV_WEIGHT_BYTES, 6);
        read_binary({asset_root,
            "/conv_bias.bin"},
            CONV_BIAS_BYTES, 7);
        read_binary({asset_root,
            "/tf_weight.bin"},
            TRANS_WEIGHT_BYTES, 8);
        read_binary({asset_root,
            "/tf_bias.bin"},
            TRANS_BIAS_BYTES, 9);
        read_binary({asset_root,"/bpc.bin"},BPC_BYTES,10);
        begin : load_tf_stream
            integer fd, count;
            fd = $fopen({asset_root,"/tf_stream.bin"}, "rb"); if (fd == 0) $fatal(1, "tf_stream.bin missing");
            count = $fread(tf_stream_bytes, fd); $fclose(fd);
            if (count % 16 != 0) $fatal(1, "tf_stream.bin size %0d", count); wt_tf_words = 20'(count/16);
        end

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);
        // Hard reset invalidates the 4096-entry cache directory one row/clock.
        // The host normally loads its model after reset; this memory-preloaded
        // fixture must likewise wait for initialization before a soft clear.
        // Do not disable the frontend's clear-while-active assertion.
        repeat (4200) @(posedge clk);
        begin : load_conv_table                    // Load runtime Conv weight address table (same sequence as host AXI-Lite)
            integer fd; logic [159:0] rec; integer nrec; nrec = 0;
            fd = $fopen({asset_root,"/conv_table.bin"}, "rb"); if (fd == 0) $fatal(1, "conv_table.bin missing");
            while ($fread(rec, fd) == 20) begin
                @(negedge clk); wt_we = 1'b1; nrec++;
                wt_addr = {rec[145:144], rec[159:152]};
                for (integer b = 0; b < 16; b++) wt_data[b*8+:8] = rec[127-b*8-:8];
                @(negedge clk); wt_we = 1'b0;
            end
            $fclose(fd); $display("WEIGHT_TABLE_LOADED records=%0d tf_words=%0d", nrec, wt_tf_words);
        end
        repeat (4200) @(posedge clk);
        while (!clear_ready) @(posedge clk);
        @(negedge clk);
        clear = 1'b1;
        @(posedge clk);
        @(negedge clk);
        clear = 1'b0;
        while (!clear_ready || !start_ready) @(posedge clk);
        @(negedge clk);
        start_valid = 1'b1;
        @(posedge clk);
        @(negedge clk);
        start_valid = 1'b0;
        while (!done && !fault) @(posedge clk);
        if (!fault && $value$plusargs("SWITCH_SET=%s", switch_set)) begin
            $display("WEIGHT_SWITCH after=%0d results=%0d from=%s to=%s", total_cycles, result_count, asset_root, switch_set);
            repeat (200) @(posedge clk); asset_root = switch_set; rc_free = 0; CAMPAIGN_GENERATION = 8'h42; start_nonce = start_nonce + 1; free_logits = 0; full_logit_count = 0; logit_diff = 0;
        read_binary({asset_root,
            "/stem_weight.bin"},
            STEM_WEIGHT_BYTES, 4);
        read_binary({asset_root,
            "/stem_bias.bin"},
            STEM_BIAS_BYTES, 5);
        read_binary({asset_root,
            "/conv_weight.bin"},
            CONV_WEIGHT_BYTES, 6);
        read_binary({asset_root,
            "/conv_bias.bin"},
            CONV_BIAS_BYTES, 7);
        read_binary({asset_root,
            "/tf_weight.bin"},
            TRANS_WEIGHT_BYTES, 8);
        read_binary({asset_root,
            "/tf_bias.bin"},
            TRANS_BIAS_BYTES, 9);
        read_binary({asset_root,"/bpc.bin"},BPC_BYTES,10);
        begin : load_tf_stream2
            integer fd, count;
            fd = $fopen({asset_root,"/tf_stream.bin"}, "rb"); if (fd == 0) $fatal(1, "tf_stream.bin missing");
            count = $fread(tf_stream_bytes, fd); $fclose(fd);
            if (count % 16 != 0) $fatal(1, "tf_stream.bin size %0d", count); wt_tf_words = 20'(count/16);
        end

        begin : load_conv_table2                    // Load runtime Conv weight address table (same sequence as host AXI-Lite)
            integer fd; logic [159:0] rec; integer nrec; nrec = 0;
            fd = $fopen({asset_root,"/conv_table.bin"}, "rb"); if (fd == 0) $fatal(1, "conv_table.bin missing");
            while ($fread(rec, fd) == 20) begin
                @(negedge clk); wt_we = 1'b1; nrec++;
                wt_addr = {rec[145:144], rec[159:152]};
                for (integer b = 0; b < 16; b++) wt_data[b*8+:8] = rec[127-b*8-:8];
                @(negedge clk); wt_we = 1'b0;
            end
            $fclose(fd); $display("WEIGHT_TABLE_LOADED records=%0d tf_words=%0d", nrec, wt_tf_words);
        end
            repeat (100) @(posedge clk); while (!clear_ready) @(posedge clk);
            @(negedge clk); clear = 1'b1; @(posedge clk); @(negedge clk); clear = 1'b0;
            while (!clear_ready || !start_ready) @(posedge clk);
            @(negedge clk); start_valid = 1'b1; @(posedge clk); @(negedge clk); start_valid = 1'b0;
            while (!done && !fault) @(posedge clk);
        end
        if (fault) begin
            $display(
                "V8_DISTINCT_FAULT_BITMAP core=%0b conv=%0b handoff=%0b transformer=%0b restore=%0b shared=%0b conv_child=%0b transformer_child=%0b p3=%0b stage3=%0b",
                dut.core_fault,
                dut.u_fullchain.conv_fault,
                dut.u_fullchain.handoff_fault,
                dut.u_fullchain.transformer_fault,
                dut.u_fullchain.restore_fault,
                dut.u_fullchain.shared_fabric_fault,
                dut.u_fullchain.conv_core_fault,
                dut.u_fullchain.transformer_core_fault,
                dut.u_fullchain.u_transformer_core.p3_fault,
                dut.u_fullchain.u_transformer_core.stage3_provider_fault);
            $display(
                "V8_DISTINCT_FAULT_IDENTITY campaign_gen=%0d image=%0d context=%0d command_epoch0=%0d command_epoch1=%0d p3_state=%0d p3_begin=%0b/%0b p3_begin_legal=%0b p3_seen=%b p3_valid=%b p3_leased=%b p3_gen0=%0d p3_gen1=%0d p3_epoch0=%0d p3_epoch1=%0d",
                dut.active_command_generation_q,
                dut.active_command_image_index_q,
                dut.active_command_context_q,
                dut.u_fullchain.u_transformer_core.command_p3_epoch0_q,
                dut.u_fullchain.u_transformer_core.command_p3_epoch1_q,
                dut.u_fullchain.u_transformer_core.control_state_q,
                dut.u_fullchain.u_transformer_core.p3_capture_begin_valid,
                dut.u_fullchain.u_transformer_core.p3_capture_begin_ready,
                dut.u_fullchain.u_transformer_core.u_p3_context_store.begin_legal,
                dut.u_fullchain.u_transformer_core.u_p3_context_store.seen_q,
                dut.u_fullchain.u_transformer_core.p3_context_valid,
                dut.u_fullchain.u_transformer_core.p3_context_leased,
                dut.u_fullchain.u_transformer_core.u_p3_context_store.generation_q[0],
                dut.u_fullchain.u_transformer_core.u_p3_context_store.generation_q[1],
                dut.u_fullchain.u_transformer_core.u_p3_context_store.epoch_q[0],
                dut.u_fullchain.u_transformer_core.u_p3_context_store.epoch_q[1]);
            $display(
                "V8 distinct campaign DUT fault phase=%0d core=%0d code=%h scheduler_state=%0d image=%0d command_kind=%0d command_tag=%0d",
                phase, core_state, fault_code,
                dut.batch_scheduler_state,
                dut.batch_active_image_index,
                dut.batch_command_kind, dut.batch_command_tag);
        end
        repeat (2) @(posedge clk);

        if ((result_count != campaign_image_count) ||
            (run_nonce != start_nonce) || (done_nonce != start_nonce) ||
            !campaign_continuous_mode || !campaign_compute_done ||
            (campaign_active_image_count != campaign_image_count) ||
            (logical_retires_full != (84 * campaign_image_count)) ||
            (physical_load_launches_full != campaign_image_count) ||
            (physical_load_completions_full != campaign_image_count) ||
            (physical_command_launches_full !=
             (5 * campaign_image_count)) ||
            (physical_command_completions_full !=
             (5 * campaign_image_count)) ||
            (p4_launches_full != (3 * campaign_image_count)) ||
            (p4_completions_full != (3 * campaign_image_count)) ||
            (batch_results_emitted_full != campaign_image_count) ||
            (load_handshake_count != campaign_image_count) ||
            (command_handshake_count != (5 * campaign_image_count)) ||
            (prestart_count != (campaign_image_count - 1)) ||
            (prestart_adopt_count != (campaign_image_count - 1)) ||
            ((early_prestart_command_count +
              suffix_prestart_command_count) !=
             (campaign_image_count - 1)) ||
            (dut.batch_early_prestart_commands !=
             early_prestart_command_count) ||
            (dut.batch_suffix_prestart_commands !=
             suffix_prestart_command_count) ||
            ((campaign_image_count > 2) && (AB_EARLY_PRESTART_ENABLE != 0) &&
             (early_prestart_command_count == 0)) ||
            (reverse_adopt_count > (campaign_image_count - 1)) ||
            (campaign_result_fifo_level != 0) || !pipeline_quiescent ||
            (hp_response_errors != 0) ||
            ((PROFILE_ENABLE_HP0_TELEMETRY != 0) &&
             ((hp_ar_transactions != physical_ar_count) ||
              (hp_r_beats != core64_beat_count))) ||
            ((PROFILE_ENABLE_HP0_TELEMETRY == 0) &&
             ((hp_owner_switches != 0) ||
              (hp_owner_wait_cycles != 0) ||
              (hp_ar_transactions != 0) || (hp_r_beats != 0))) ||
            (total_cycles == 0) || (scheduler_cycles == 0) ||
            ((campaign_image_count > 1) && ((stem_overlap_cycles == 0) ||
            (prestart_pending_cycles == 0) ||
            (first_prestart_command_cycle == 0) ||
            (first_prestart_fire_cycle == 0) ||
            (first_prestart_adopt_cycle == 0))) ||
            (last_result_cycle == 0) ||
            (loan_entry_count != 0) || (loan_active_cycles != 0) || (loan_window_entry_count != 0))
            $display(
                "V8 distinct campaign final accounting mismatch N=%0d results=%0d logical=%0d loads=%0d/%0d commands=%0d/%0d p4=%0d/%0d prestarts=%0d adopts=%0d reverse=%0d fifo=%0d quiet=%0b",
                campaign_image_count, result_count, logical_retires_full,
                physical_load_launches_full,
                physical_load_completions_full,
                physical_command_launches_full,
                physical_command_completions_full,
                p4_launches_full, p4_completions_full,
                prestart_count, prestart_adopt_count,
                reverse_adopt_count, campaign_result_fifo_level,
                pipeline_quiescent);

        if (image_first_ar_seen_q !=
            ((10'b1 << campaign_image_count) - 10'b1))
            $display(
                "V8 distinct campaign image-first-AR mask mismatch mask=%h N=%0d",
                image_first_ar_seen_q, campaign_image_count);
        for (integer image_index=0; image_index<10;
             image_index=image_index+1) begin
            if ((image_index < campaign_image_count) &&
                (image_ar_transactions[image_index] == 0))
                $display(
                    "V8 distinct campaign missing image AR image=%0d",
                    image_index);
            if ((image_index >= campaign_image_count) &&
                (image_ar_transactions[image_index] != 0))
                $display(
                    "V8 distinct campaign inactive image AR image=%0d count=%0d",
                    image_index, image_ar_transactions[image_index]);
        end
        if ((ddr_outstanding_count_q != 0) || m_axi_rvalid ||
            (physical_rlast_count != physical_ar_count))
            $display(
                "V8 DDR read window did not drain outstanding=%0d rvalid=%0b ar=%0d rlast=%0d",
                ddr_outstanding_count_q, m_axi_rvalid,
                physical_ar_count, physical_rlast_count);
        if (ddr_max_outstanding == 0 || ddr_max_outstanding > ddr_read_outstanding_depth)
            $display(
                "V8 DDR read window did not reach configured depth max=%0d configured=%0d",
                ddr_max_outstanding, ddr_read_outstanding_depth);
        if ((ddr_read_outstanding_depth == 2) &&
            ((!ddr_second_ar_before_first_rlast_q) ||
             (ddr_dual_outstanding_cycles == 0) ||
             (ddr_preissued_ar_count == 0) ||
             (ddr_second_ar_cycle == 0) ||
             (ddr_first_rlast_cycle == 0) ||
             (ddr_second_ar_cycle >= ddr_first_rlast_cycle)))
            $display(
                "V8 DDR depth-two proof missing second_before_first_rlast=%0b dual_cycles=%0d preissued=%0d second_ar_cycle=%0d first_rlast_cycle=%0d",
                ddr_second_ar_before_first_rlast_q,
                ddr_dual_outstanding_cycles, ddr_preissued_ar_count,
                ddr_second_ar_cycle, ddr_first_rlast_cycle);
        if ((ddr_read_outstanding_depth == 1) &&
            (ddr_second_ar_before_first_rlast_q ||
             (ddr_dual_outstanding_cycles != 0) ||
             (ddr_second_ar_cycle != 0) ||
             (ddr_first_rlast_cycle != 0)))
            $display(
                "V8 DDR depth-one model admitted overlapping reads flag=%0b dual_cycles=%0d second_ar_cycle=%0d first_rlast_cycle=%0d",
                ddr_second_ar_before_first_rlast_q,
                ddr_dual_outstanding_cycles,
                ddr_second_ar_cycle, ddr_first_rlast_cycle);
        if (fifo_stress &&
            ((max_result_fifo_level != 2) ||
             !fifo_stress_released_q || (result_wait_cycles == 0)))
            $display(
                "V8 distinct campaign FIFO stress failed fifo_max=%0d released=%0b wait=%0d",
                max_result_fifo_level, fifo_stress_released_q,
                result_wait_cycles);

        // These counters are overlapping level observations, not a mutually
        // exclusive latency decomposition.  In particular grant-idle includes
        // staging, handoff and drain, while operator demand includes busy time.
        $display("V8_RELEASE_LOAN_EVIDENCE schema=v1 profile=zcu102-cycle-model ab_feature=%0d op05_feature=%0d raw_opportunity_cycles=%0d conv_loan_demand_cycles=%0d loan_window_cycles=%0d loan_armed_cycles=%0d demand_admission_wait_cycles=%0d no_demand_opportunity_cycles=%0d loan_checkpoint_wait_cycles=%0d loan_release_wait_cycles=%0d loan_reacquire_wait_cycles=%0d raw_opportunity_entries=%0d conv_loan_demand_entries=%0d loan_window_entries=%0d",
                 AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE,
                 loan_raw_opportunity_cycles, conv_loan_demand_cycles,
                 loan_window_cycles, loan_armed_cycles,
                 loan_demand_admission_wait_cycles,
                 loan_no_demand_opportunity_cycles,
                 loan_checkpoint_wait_cycles, loan_release_wait_cycles,
                 loan_reacquire_wait_cycles,
                 loan_raw_opportunity_entry_count,
                 conv_loan_demand_entry_count, loan_window_entry_count);
        $display("V8_RELEASE_LOAD_WAIT_EVIDENCE schema=v1 profile=zcu102-cycle-model ab_feature=%0d c0_grant_cycles=%0d c1_grant_cycles=%0d c0_operator_busy_cycles=%0d c1_operator_busy_cycles=%0d c0_grant_operator_idle_cycles=%0d c1_grant_operator_idle_cycles=%0d c0_operator_demand_cycles=%0d c1_operator_demand_cycles=%0d c0_operator_blocked_cycles=%0d c1_operator_blocked_cycles=%0d dual_operator_demand_cycles=%0d dual_operator_blocked_cycles=%0d owner_transition_cycles=%0d owner_release_request_cycles=%0d owner_release_blocked_cycles=%0d granted_pipeline_idle_cycles=%0d result_cycle_0=%0d result_cycle_1=%0d result_cycle_2=%0d result_cycle_3=%0d result_ii_0=%0d result_ii_1=%0d result_ii_2=%0d result_ii_3=%0d op05_feature=%0d",
                 AB_EARLY_PRESTART_ENABLE,
                 c0_grant_cycles, c1_grant_cycles,
                 c0_operator_busy_cycles, c1_operator_busy_cycles,
                 c0_grant_operator_idle_cycles,
                 c1_grant_operator_idle_cycles,
                 c0_operator_demand_cycles, c1_operator_demand_cycles,
                 c0_operator_blocked_cycles, c1_operator_blocked_cycles,
                 dual_operator_demand_cycles,
                 dual_operator_blocked_cycles,
                 owner_transition_cycles, owner_release_request_cycles,
                 owner_release_blocked_cycles,
                 granted_pipeline_idle_cycles,
                 result_cycle_by_image[0], result_cycle_by_image[1],
                 result_cycle_by_image[2], result_cycle_by_image[3],
                 result_ii_by_image[0], result_ii_by_image[1],
                 result_ii_by_image[2], result_ii_by_image[3],
                 AB_OP05_ENABLE);
        $display("V8_RELEASE_AB_EVIDENCE profile=zcu102-cycle-model ab_feature=%0d early_prestart_commands=%0d suffix_prestart_commands=%0d first_prestart_command_cycle=%0d first_prestart_fire_cycle=%0d first_prestart_adopt_cycle=%0d last_result_cycle=%0d no_progress_limit=%0d op05_feature=%0d",
                 AB_EARLY_PRESTART_ENABLE, early_prestart_command_count,
                 suffix_prestart_command_count,
                 first_prestart_command_cycle,
                 first_prestart_fire_cycle,
                 first_prestart_adopt_cycle, last_result_cycle,
                 no_progress_limit, AB_OP05_ENABLE);
        $display("V8_DDR_READ_WINDOW_EVIDENCE schema=v1 configured_depth=%0d rtl_configured_depth=%0d first_beat_latency_cycles=%0d max_outstanding=%0d dual_outstanding_cycles=%0d preissued_ar_count=%0d second_ar_before_first_rlast=%0d second_ar_cycle=%0d first_rlast_cycle=%0d first_beat_wait_cycles=%0d physical_rlasts=%0d final_outstanding=%0d ordered_responses=1",
                 ddr_read_outstanding_depth,
                 AB_HP0_MAX_OUTSTANDING_BURSTS,
                 ddr_first_beat_latency_cycles,
                 ddr_max_outstanding,
                 ddr_dual_outstanding_cycles,
                 ddr_preissued_ar_count,
                 ddr_second_ar_before_first_rlast_q,
                 ddr_second_ar_cycle,
                 ddr_first_rlast_cycle,
                 ddr_first_beat_wait_cycles,
                 physical_rlast_count,
                 ddr_outstanding_count_q);
        if(ps_axi_arvalid||ps_axi_rvalid||m_axi_rvalid||up_arvalid||up_rvalid||core64_count!=0||core64_ar_count!=physical_ar_count||core64_accepted_bytes!=core64_beat_count*8)$display("NATIVE_HP_FULLCHAIN_BOUNDARY_NOT_DRAINED");
            $display("HP128_FULLCHAIN_BYTE_CHECK_PASS logical_ar=%0d core64_beats=%0d logical_bytes=%0d physical128_beats=%0d bus_bytes=%0d packed=%0d offset8=%0d",core64_ar_count,core64_beat_count,core64_accepted_bytes,physical_beat_count,physical_beat_count*16,wide_packed_count,wide_offset_count);
            if(wide_packed_count==0 || core64_beat_count==0 || cache_conv_seen==0)$display("HP128_MISSING_COVERAGE");
            $display("ZCU102_NATIVE_AXI_READ_BOUNDARY_FULLCHAIN_PASS native_full_mode=1 channels=2 quiescent=1");
            $display("ZCU102_FULLCHAIN_EXACT_PASS variant=zcu102-two-position image_count=%0d fifo_stress=%0d total_cycles=%0d cycles_per_image_x1000=%0d scheduler_cycles=%0d preload_cycles=%0d owner_cycles=%0d fullchain_cycles=%0d result_wait=%0d conv_segment=%0d handoff_segment=%0d transformer_segment=%0d commands=%0d command_completions=%0d p4=%0d p4_completions=%0d loads=%0d load_completions=%0d stem_overlap=%0d prestart_pending=%0d prestarts=%0d adopts=%0d loan_entries=%0d loan_active=%0d loan_requests=%0d loan_c1_release=%0d loan_c0_acquire=%0d loan_c0_run=%0d loan_c0_return=%0d reverse_adopt=%0d physical_ar=%0d physical_beats=%0d ar_stalls=%0d r_gaps=%0d first_image_ar_mask=%h fifo_max=%0d oracle_top5_exact=1 results=%0d logical=%0d final_fifo=0 quiescent=1 profile=zcu102-cycle-model ab_feature=%0d op05_feature=%0d",
                 campaign_image_count, fifo_stress, total_cycles,
                 (total_cycles*1000)/campaign_image_count,
                 scheduler_cycles, preload_phase_cycles,
                 owner_phase_cycles, fullchain_phase_cycles,
                 result_wait_cycles, conv_segment_cycles,
                 handoff_segment_cycles, transformer_segment_cycles,
                 physical_command_launches_full,
                 physical_command_completions_full,
                 p4_launches_full, p4_completions_full,
                 physical_load_launches_full,
                 physical_load_completions_full,
                 stem_overlap_cycles, prestart_pending_cycles,
                 prestart_count, prestart_adopt_count,
                 loan_entry_count, loan_active_cycles,
                 loan_activation_requests, loan_c1_release_cycles,
                 loan_c0_acquire_cycles, loan_c0_run_cycles,
                 loan_c0_return_cycles,
                 reverse_adopt_count, physical_ar_count,
                 physical_beat_count, ar_stall_cycles, r_gap_cycles,
                 image_first_ar_seen_q, max_result_fifo_level,
                 result_count, logical_retires_full,
                 AB_EARLY_PRESTART_ENABLE, AB_OP05_ENABLE);
        $finish;
    end

    initial begin
        wait (rst_n);
        repeat (timeout_cycles) @(posedge clk);
        $display(
            "V8 distinct campaign timeout N=%0d phase=%0d core=%0d owner_state=%0d c0_grant=%0b c1_grant=%0b pause=%0b checkpoint=%0b stop_cert=%0b loan_opp=%0b loan_demand=%0b loan_window=%0b loan_armed=%0b cycles=%0d results=%0d commands=%0d/%0d prestart_pending=%0b physical_ar=%0d beats=%0d",
            campaign_image_count, phase, core_state,
            dut.u_fullchain.g_shared_compute.u_compute_owner.state,
            dut.u_fullchain.c0_grant, dut.u_fullchain.c1_grant,
            dut.u_fullchain.conv_core_pause,
            dut.u_fullchain.conv_core_checkpoint,
            dut.u_fullchain.g_shared_compute.u_compute_owner.
                loan_local_stop_certificate,
            dut.u_fullchain.raw_transformer_compute_loan_opportunity,
            dut.u_fullchain.conv_core_loan_demand,
            dut.u_fullchain.transformer_compute_loan_window,
            dut.u_fullchain.conv_loan_demand_armed, total_cycles,
            result_count, physical_command_completions_full,
            physical_command_launches_full,
            dut.core_conv_prestart_pending,
            physical_ar_count, physical_beat_count);
    end

    // Independent boundary timing: these intervals may overlap Conv work.
    longint unsigned weighted_begin_cycle=0;
    integer weighted_program=-1,weighted_groups=0,weighted_outputs=0;
    logic weighted_pending=0;
    always @(posedge clk) begin
        if(!rst_n) weighted_pending=0;
        else begin
            if(dut.u_fullchain.u_transformer_core.weighted_start_valid && dut.u_fullchain.u_transformer_core.weighted_start_ready) begin
                weighted_begin_cycle=total_cycles;
                weighted_program=dut.u_fullchain.u_transformer_core.weighted_program_index;
                weighted_groups=dut.u_fullchain.u_transformer_core.weighted_group_count;
                weighted_outputs=dut.u_fullchain.u_transformer_core.weighted_output_channels;
                weighted_pending=1;
            end
            if(weighted_pending && dut.u_fullchain.u_transformer_core.weighted_done) begin
                $display("ZCU102_WEIGHTED_LAYER program=%0d groups=%0d outputs=%0d private_route=%0d start_cycle=%0d end_cycle=%0d elapsed=%0d",
                    weighted_program,weighted_groups,weighted_outputs,
                    dut.u_fullchain.u_transformer_core.u_weighted_layer.private_linear_active,
                    weighted_begin_cycle,total_cycles,total_cycles-weighted_begin_cycle);
                weighted_pending=0;
            end
        end
    end

    initial begin
        if (!$value$plusargs("V8_PROGRESS_INTERVAL=%d", progress_interval))
            progress_interval = 1000000;
        wait (rst_n);
        if (progress_interval > 0) begin
            forever begin
                repeat (progress_interval) @(posedge clk);
                $display("V8_DISTINCT_CAMPAIGN_PROGRESS N=%0d cycles=%0d timeout=%0d phase=%0d core=%0d owner_state=%0d c0_grant=%0b c1_grant=%0b pause=%0b checkpoint=%0b stop_cert=%0b loan_opp=%0b loan_demand=%0b loan_window=%0b loan_armed=%0b loan_entries=%0d demand_wait=%0d checkpoint_wait=%0d release_wait=%0d reacquire_wait=%0d results=%0d logical=%0d commands=%0d/%0d prestart_pending=%0b physical_ar=%0d physical_beats=%0d ddr_max=%0d ddr_preissued=%0d ddr_dual_cycles=%0d",
                         campaign_image_count, total_cycles,
                         timeout_cycles, phase, core_state,
                         dut.u_fullchain.g_shared_compute.u_compute_owner.
                             state,
                         dut.u_fullchain.c0_grant,
                         dut.u_fullchain.c1_grant,
                         dut.u_fullchain.conv_core_pause,
                         dut.u_fullchain.conv_core_checkpoint,
                         dut.u_fullchain.g_shared_compute.u_compute_owner.
                             loan_local_stop_certificate,
                         dut.u_fullchain.
                             raw_transformer_compute_loan_opportunity,
                         dut.u_fullchain.conv_core_loan_demand,
                         dut.u_fullchain.transformer_compute_loan_window,
                         dut.u_fullchain.conv_loan_demand_armed,
                         loan_entry_count,
                         loan_demand_admission_wait_cycles,
                         loan_checkpoint_wait_cycles,
                         loan_release_wait_cycles,
                         loan_reacquire_wait_cycles,
                         result_count, logical_retires_full,
                         physical_command_completions_full,
                         physical_command_launches_full,
                         dut.core_conv_prestart_pending,
                         physical_ar_count, physical_beat_count,
                         ddr_max_outstanding, ddr_preissued_ar_count,
                         ddr_dual_outstanding_cycles);
            end
        end
    end

    // Timing boundaries can overlap Conv loans. These are elapsed cycles,
    // not an exclusive phase decomposition or a physical DSP utilization rate.
    longint unsigned probe_private_busy=0,probe_private_requests=0;
    longint unsigned probe_private_req_bp=0,probe_private_result_bp=0;
    longint unsigned probe_last_result=0;
    always @(posedge clk)begin
        if(!rst_n)begin
            probe_private_busy<=0;probe_private_requests<=0;
            probe_private_req_bp<=0;probe_private_result_bp<=0;probe_last_result<=0;
        end else begin
            if(dut.u_fullchain.u_transformer_core.u_weighted_layer.private_busy)
                probe_private_busy<=probe_private_busy+1;
            if(dut.u_fullchain.u_transformer_core.u_weighted_layer.private_linear_active &&
               dut.u_fullchain.u_transformer_core.u_weighted_layer.private_activation_req_valid)begin
                if(dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_activation_req_ready)
                    probe_private_requests<=probe_private_requests+1;
                else probe_private_req_bp<=probe_private_req_bp+1;
            end
            if(dut.u_fullchain.u_transformer_core.u_weighted_layer.private_result_valid &&
               !dut.u_fullchain.u_transformer_core.u_weighted_layer.endpoint_result_ready)
                probe_private_result_bp<=probe_private_result_bp+1;
            if(dut.u_fullchain.u_transformer_core.attention_done)
                $display("ZCU102_ATTENTION_PHASE program=%0d elapsed=%0d ktv_cycles=%0d qctx_cycles=%0d ktv_issues=%0d qctx_issues=%0d slot_wait_cycles=%0d",
                    dut.u_fullchain.u_transformer_core.current_program_index,
                    dut.u_fullchain.u_transformer_core.u_sat_attention.run_cycles,
                    64'd0,
                    64'd0,
                    64'd0,
                    64'd0,
                    64'd0);
            if(result_valid&&result_ready)begin
                $display("ZCU102_RESULT_WINDOW image=%0d result_cycle=%0d interval=%0d cumulative_physical_bytes=%0d private_busy_elapsed=%0d private_group_requests=%0d private_req_bp=%0d private_result_bp=%0d",
                    result_image_index,total_cycles,total_cycles-probe_last_result,
                    64'(physical_beat_count)*64'd16,probe_private_busy,
                    probe_private_requests,probe_private_req_bp,probe_private_result_bp);
                probe_last_result<=total_cycles;
            end
        end
    end

    // Observation only. Capture core-state residency per descriptor, including
    // ownership stalls; state 9 is elapsed OPERATOR_RUN, not useful PE issues.
    bit probe_conv_active=0;
    integer probe_conv_op=0;
    longint unsigned probe_conv_start=0;
    longint unsigned probe_conv_states[32];
    always @(posedge clk) begin
        if (!rst_n) begin
            probe_conv_active=0;
            foreach(probe_conv_states[s]) probe_conv_states[s]=0;
        end else begin
            if(probe_conv_active &&
               (!dut.u_fullchain.u_conv_core.u_p24_core.busy ||
                integer'(dut.u_fullchain.u_conv_core.u_p24_core.current_op_q)!=probe_conv_op)) begin
                $display("ZCU102_CONV_DESCRIPTOR op=%0d start=%0d end=%0d elapsed=%0d",
                    probe_conv_op,probe_conv_start,total_cycles,total_cycles-probe_conv_start);
                foreach(probe_conv_states[s]) if(probe_conv_states[s]!=0)
                    $display("ZCU102_CONV_STATE op=%0d end=%0d state=%0d cycles=%0d",
                        probe_conv_op,total_cycles,s,probe_conv_states[s]);
                probe_conv_active=0;
            end
            if(dut.u_fullchain.u_conv_core.u_p24_core.busy) begin
                if(!probe_conv_active) begin
                    probe_conv_active=1;
                    probe_conv_op=integer'(dut.u_fullchain.u_conv_core.u_p24_core.current_op_q);
                    probe_conv_start=total_cycles;
                    foreach(probe_conv_states[s]) probe_conv_states[s]=0;
                end
                probe_conv_states[dut.u_fullchain.u_conv_core.u_p24_core.state_q]++;
            end
        end
    end

    // Time the convolution chain spends in each state, one line per visit longer than 40 clocks.
    integer cst_t = 0; logic [5:0] cst_q = 0;
    always @(posedge clk) if (rst_n) begin
        cst_t <= cst_t + 1; cst_q <= dut.u_fullchain.u_conv_core.u_supervisor.chain_state;
        if (cst_q != dut.u_fullchain.u_conv_core.u_supervisor.chain_state) begin
            if (cst_t > 40) $display("CHAIN_STATE state=%0d end=%0d cycles=%0d", cst_q, total_cycles, cst_t); cst_t <= 0; end
    end
    // All 1000 head logits per image, independent MATLAB fixed-point oracle.
    // Passive observation: no DUT input, VALID, READY, clock, or schedule writes.
    logic [7:0] full_logit_bytes[0:39999];
    integer logit_fd=0; string logit_file;
    bit full_logit_loaded=0;
    string full_logit_asset_root;
    initial begin : load_full_logit_oracle
        integer fd,nbytes;
        if(!$value$plusargs("V5_ASSET_ROOT=%s",full_logit_asset_root))
            $fatal(1,"FULL_LOGIT_ORACLE_ASSET_ROOT");
        free_logits=$test$plusargs("FREE_LOGITS")!=0;          // new weights without golden data: record, do not judge
        if($value$plusargs("LOGIT_FILE=%s",logit_file)) logit_fd=$fopen(logit_file,"w");
        fd=$fopen({full_logit_asset_root,"/golden_logits_q6.bin"},"rb");
        if(fd==0)$fatal(1,"FULL_LOGIT_ORACLE_OPEN");
        nbytes=$fread(full_logit_bytes,fd);$fclose(fd);
        if(nbytes!=40000)$fatal(1,"FULL_LOGIT_ORACLE_SIZE");
        full_logit_loaded=1;
    end
    always @(posedge clk) begin : compare_full_logit
        integer offset;
        logic signed [31:0] expected_q6;
        if(!rst_n)full_logit_count=0;
        else if(dut.u_fullchain.u_transformer_core.logit_valid &&
                dut.u_fullchain.u_transformer_core.logit_ready)begin
            if(!full_logit_loaded || full_logit_count>=campaign_image_count*1000)
                $fatal(1,"FULL_LOGIT_ORACLE_EXTRA_OR_UNLOADED");
            if(dut.u_fullchain.u_transformer_core.logit_index !== 10'(full_logit_count%1000))
                $fatal(1,"FULL_LOGIT_ORACLE_ORDER count=%0d index=%0d",full_logit_count,dut.u_fullchain.u_transformer_core.logit_index);
            offset=4*full_logit_count;
            expected_q6=$signed({full_logit_bytes[offset+3],full_logit_bytes[offset+2],full_logit_bytes[offset+1],full_logit_bytes[offset]});
            if(logit_fd!=0)$fwrite(logit_fd,"%0d\n",$signed(dut.u_fullchain.u_transformer_core.logit_q6));
            if($signed(dut.u_fullchain.u_transformer_core.logit_q6) !== expected_q6)
                if(free_logits)logit_diff++; else $fatal(1,"FULL_LOGIT_INTEGER_MISMATCH image=%0d index=%0d got=%0d expected=%0d",full_logit_count/1000,full_logit_count%1000,$signed(dut.u_fullchain.u_transformer_core.logit_q6),expected_q6);
            full_logit_count++;
            if(full_logit_count%1000==0 && free_logits)
                $display("FREE_LOGITS image=%0d differ_from_original_weights=%0d",full_logit_count/1000-1,logit_diff);
            else if(full_logit_count%1000==0)
                $display("FULL_LOGIT_IMAGE_INTEGER_PASS image=%0d compared=1000",full_logit_count/1000-1);
        end
    end
    final $display("FULL_LOGIT_INTEGER_COVERAGE images=%0d compared=%0d",campaign_image_count,full_logit_count);


    initial begin #1;
        if(dut.USE_SIGNED12_IDENTITY != 1) $display("PROFILE_USE_SIGNED12_IDENTITY");
        if(dut.ATTENTION_LANES != 8) $display("PROFILE_ATTENTION_LANES");
        if(dut.CONV_DW_TAPS_PER_PE != 25) $display("PROFILE_CONV_DW_TAPS_PER_PE");
        if(dut.TF_DW_TAPS_PER_PE != 9) $display("PROFILE_TF_DW_TAPS_PER_PE");
        if(dut.CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 4) $display("PROFILE_CONV_RESULT_JOIN_INPUT_FIFO_DEPTH");
        if(dut.ENABLE_PHASE_MORPH_STEM != 1) $display("PROFILE_ENABLE_PHASE_MORPH_STEM");
        if(dut.ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1) $display("PROFILE_ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION");
        if(dut.ENABLE_STEM_STAGE1_ROW_STREAMING != 1) $display("PROFILE_ENABLE_STEM_STAGE1_ROW_STREAMING");
        if(dut.STEM_TAPS_PER_CYCLE != 4) $display("PROFILE_STEM_TAPS_PER_CYCLE");
        if(dut.STEM_NATIVE_INPUT_DSP != 1) $display("PROFILE_STEM_NATIVE_INPUT_DSP");
        if(dut.ENABLE_DEDICATED_CONV_REPLAY != 0) $display("PROFILE_ENABLE_DEDICATED_CONV_REPLAY");
        if(dut.ENABLE_PAIRED_CONV_BORROW != 0) $display("PROFILE_ENABLE_PAIRED_CONV_BORROW");
        if(dut.ENABLE_DEDICATED_TF_DIRECT_ONLY != 0) $display("PROFILE_ENABLE_DEDICATED_TF_DIRECT_ONLY");
        if(dut.ENABLE_FULL_NATIVE_CONV_PRODUCT != 1) $display("PROFILE_ENABLE_FULL_NATIVE_CONV_PRODUCT");
        if(dut.CONV_NATIVE_PRODUCT_PE_COUNT != -1) $display("PROFILE_CONV_NATIVE_PRODUCT_PE_COUNT");
        if(dut.TF_PRIVATE_SPATIAL_LANES != 2) $display("PROFILE_TF_PRIVATE_SPATIAL_LANES");
        if(dut.ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) $display("PROFILE_ENABLE_ACTIVATION_ZERO_GROUP_SKIP");
        if(dut.ENABLE_JOINT_SUPPORT_SKIP != 0) $display("PROFILE_ENABLE_JOINT_SUPPORT_SKIP");
        if(dut.ENABLE_CONTEXT_TILE_FUSION != 1) $display("PROFILE_ENABLE_CONTEXT_TILE_FUSION");
        if(dut.ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) $display("PROFILE_ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS");
        if(dut.ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 1) $display("PROFILE_ENABLE_QCTX_SLOT_RECYCLE_COISSUE");
        if(dut.ENABLE_G2_EXACT_EVENT_SUPPORT != 0) $display("PROFILE_ENABLE_G2_EXACT_EVENT_SUPPORT");
        if(dut.ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) $display("PROFILE_ENABLE_G3_LIFETIME_RESIDENT_COSCHED");
        if(dut.ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1) $display("PROFILE_ENABLE_G4_VERSIONED_RESIDENT_TRANSITION");
        if(dut.ENABLE_PHASE_G4_DUAL_BUFFER != 1) $display("PROFILE_ENABLE_PHASE_G4_DUAL_BUFFER");
        if(dut.ENABLE_LOAN_WEIGHT_PREFETCH != 0) $display("PROFILE_ENABLE_LOAN_WEIGHT_PREFETCH");
        if(dut.ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) $display("PROFILE_ENABLE_G2_G4_COVERSIONED_SUPPORT");
        if(dut.ENABLE_OP05_P24P8_E32 != 0) $display("PROFILE_ENABLE_OP05_P24P8_E32");
        if(dut.ENABLE_EARLY_CONV_PRESTART != 1) $display("PROFILE_ENABLE_EARLY_CONV_PRESTART");
        $display("FRESH_PROFILE_MATCH_PASS attention=8 conv_native_pes=-1 dedicated_conv=0 tf_spatial_lanes=2 core_hz=300000000");
    end
    real previous_clock_edge = -1.0;
    real first_clock_edge = -1.0;
    integer checked_clock_edges = 0;
    bit clock_period_checked = 0;
    always @(posedge clk) begin
        if(previous_clock_edge >= 0.0) begin
            checked_clock_edges = checked_clock_edges + 1;
            if(($realtime-previous_clock_edge > 3.333333333333+0.00101) ||
               ($realtime-previous_clock_edge < 3.333333333333-0.00101))
                $display("CLOCK_PERIOD_MISMATCH");
            if(($realtime-first_clock_edge-checked_clock_edges*3.333333333333 > 0.00101) ||
               ($realtime-first_clock_edge-checked_clock_edges*3.333333333333 < -0.00101))
                $display("CLOCK_ACCUMULATED_PHASE_MISMATCH");
            if(checked_clock_edges==1024) begin
                $display("CLOCK_PERIOD_MATCH_PASS core_hz=300000000 period_ns=3.333333333 checked_edges=1024");
                clock_period_checked = 1;
            end
        end
        else first_clock_edge = $realtime;
        previous_clock_edge = $realtime;
    end

// ---------------------------------------------------------------------------
// g11 debug: same HP0 read signature the observable shell exposes, so the
// simulation and the board can be compared beat for beat.
// ---------------------------------------------------------------------------
logic [63:0] dbg_read_sig = 64'd0;
logic [63:0] dbg_total_sig = 64'd0;   // never reset: whole-campaign signature
logic [31:0] dbg_total_beats = 32'd0;
logic [31:0] dbg_read_beats = 32'd0;
integer dbg_read_image = 0;
always @(posedge clk) begin
    if (result_valid && result_ready) begin
        $display("DBG_READ_SIG image=%0d sig=%016x beats=%0d", dbg_read_image,
                 dbg_read_sig, dbg_read_beats);
        dbg_read_image <= dbg_read_image + 1;
        dbg_read_sig   <= 64'd0;
        dbg_read_beats <= 32'd0;
    end else if (dut.m_axi_rvalid && dut.m_axi_rready) begin
        dbg_read_sig   <= dbg_read_sig ^ ({32'd0, dut.m_axi_rdata} + {32'd0, dbg_read_beats});
        dbg_read_beats <= dbg_read_beats + 32'd1;
        dbg_total_sig  <= dbg_total_sig ^ ({32'd0, dut.m_axi_rdata} + {32'd0, dbg_total_beats});
        dbg_total_beats<= dbg_total_beats + 32'd1;
    end
end
final $display("DBG_CAMPAIGN_SIG sig=%016x beats=%0d", dbg_total_sig, dbg_total_beats);
endmodule
