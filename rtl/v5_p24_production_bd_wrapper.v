`timescale 1ns/1ps

// ZCU102 AXI adapter: six-bit HP0 IDs and one-bit non-secure USER.
// All requests use ID zero; the compute shell and burst credit limit are unchanged.
module v5_p24_production_bd_wrapper #(
    parameter [31:0] BUILD_ID = 32'h26120901,
    parameter integer DDR_READ_MODIFIABLE = 0,
    parameter [31:0] IMAGE_BASE_RESET = 32'h1f00_0000,
    parameter integer USE_SIGNED12_IDENTITY = 1,
    parameter integer CONV_DW_TAPS_PER_PE = 25,
    parameter integer ATTENTION_LANES = 8,
    parameter integer TF_DW_TAPS_PER_PE = 9,
    parameter integer CONV_RESULT_JOIN_INPUT_FIFO_DEPTH = 4,
    parameter integer ENABLE_PHASE_MORPH_STEM = 1,
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 1,
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 1,
    parameter integer STEM_TAPS_PER_CYCLE = 4,
    parameter integer STEM_NATIVE_INPUT_DSP = 1,
    parameter integer ENABLE_DEDICATED_CONV_REPLAY = 0,
    parameter integer ENABLE_PAIRED_CONV_BORROW = 0,
    // Compile Transformer direct arithmetic only; Conv retains exact F23.
    // Existing runtime algorithm hints remain gated by compile capabilities.
    parameter integer ENABLE_DEDICATED_TF_DIRECT_ONLY = 0,
    // Exact registered product mapping; no extra arithmetic pipeline stage.
    parameter integer ENABLE_FULL_NATIVE_CONV_PRODUCT = 1,
    // -1 preserves the selected legacy half/full mapping.
    parameter integer CONV_NATIVE_PRODUCT_PE_COUNT = -1,
    parameter integer TF_PRIVATE_SPATIAL_LANES = 2,
    parameter integer ENABLE_ACTIVATION_ZERO_GROUP_SKIP = 0,
    parameter integer ENABLE_JOINT_SUPPORT_SKIP = 0,
    parameter integer ENABLE_CONTEXT_TILE_FUSION = 1,
    parameter integer ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 0,
    parameter integer ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 1,
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 0,
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 0,
    parameter integer ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 1,
    // Separate raw Stem lease and two resident stripe generations.
    parameter integer ENABLE_PHASE_G4_DUAL_BUFFER = 1,
    parameter integer ENABLE_LOAN_WEIGHT_PREFETCH = 0,
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    parameter integer ENABLE_EARLY_CONV_PRESTART = 1,
    parameter integer ENABLE_INTER_IMAGE_PIPELINE = 1,
    parameter integer STATIC_SHARED_ARRAY = 1,
    parameter integer ENABLE_WINOGRAD_F23 = 1,
    parameter integer ENABLE_CONV_DUAL_POSITION = 1,
    // R7 power features (BD module-reference defaults; 1 in the R7 build).
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter integer ENABLE_R7_POSTPROCESS_HOLD = 0,
    parameter integer ENABLE_R9_DSP_PAIR = 1,
    parameter integer ENABLE_R8_ZERO_HOLD = 1
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:m_axi:m_axi_tf, ASSOCIATED_RESET rst_n" *)
    input  wire         clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire         rst_n,

    input  wire [11:0]  s_axi_awaddr,
    input  wire         s_axi_awvalid,
    output wire         s_axi_awready,
    input  wire [31:0]  s_axi_wdata,
    input  wire [3:0]   s_axi_wstrb,
    input  wire         s_axi_wvalid,
    output wire         s_axi_wready,
    output wire [1:0]   s_axi_bresp,
    output wire         s_axi_bvalid,
    input  wire         s_axi_bready,
    input  wire [11:0]  s_axi_araddr,
    input  wire         s_axi_arvalid,
    output wire         s_axi_arready,
    output wire [31:0]  s_axi_rdata,
    output wire [1:0]   s_axi_rresp,
    output wire         s_axi_rvalid,
    input  wire         s_axi_rready,

    (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME m_axi_tf, READ_WRITE_MODE READ_ONLY, NUM_READ_OUTSTANDING 8" *)
    output wire [31:0]m_axi_tf_araddr,
    output wire [5:0]m_axi_tf_arid,
    output wire [7:0]m_axi_tf_arlen,
    output wire [2:0]m_axi_tf_arsize,
    output wire [1:0]m_axi_tf_arburst,
    output wire m_axi_tf_arlock,
    output wire [3:0]m_axi_tf_arcache,
    output wire [2:0]m_axi_tf_arprot,
    output wire [3:0]m_axi_tf_arqos,
    output wire [3:0]m_axi_tf_arregion,
    output wire m_axi_tf_aruser,
    output wire m_axi_tf_arvalid,
    input  wire m_axi_tf_arready,
    input  wire [5:0]m_axi_tf_rid,
    input  wire [127:0]m_axi_tf_rdata,
    input  wire [1:0]m_axi_tf_rresp,
    input  wire m_axi_tf_rvalid,
    input  wire m_axi_tf_rlast,
    output wire m_axi_tf_rready,

    (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME m_axi, NUM_READ_OUTSTANDING 8, NUM_WRITE_OUTSTANDING 1" *)
    output wire [31:0]  m_axi_araddr,
    output wire [5:0]   m_axi_arid,
    output wire [7:0]   m_axi_arlen,
    output wire [2:0]   m_axi_arsize,
    output wire [1:0]   m_axi_arburst,
    output wire         m_axi_arlock,
    output wire [3:0]   m_axi_arcache,
    output wire [2:0]   m_axi_arprot,
    output wire [3:0]   m_axi_arqos,
    output wire [3:0]   m_axi_arregion,
    output wire         m_axi_aruser,
    output wire         m_axi_arvalid,
    input  wire         m_axi_arready,
    input  wire [5:0]   m_axi_rid,
    input  wire [63:0]  m_axi_rdata,
    input  wire [1:0]   m_axi_rresp,
    input  wire         m_axi_rvalid,
    input  wire         m_axi_rlast,
    output wire         m_axi_rready,

    output wire [31:0]  m_axi_awaddr,
    output wire [5:0]   m_axi_awid,
    output wire [7:0]   m_axi_awlen,
    output wire [2:0]   m_axi_awsize,
    output wire [1:0]   m_axi_awburst,
    output wire         m_axi_awlock,
    output wire [3:0]   m_axi_awcache,
    output wire [2:0]   m_axi_awprot,
    output wire [3:0]   m_axi_awqos,
    output wire [3:0]   m_axi_awregion,
    output wire         m_axi_awuser,
    output wire         m_axi_awvalid,
    input  wire         m_axi_awready,
    output wire [63:0]  m_axi_wdata,
    output wire [7:0]   m_axi_wstrb,
    output wire         m_axi_wlast,
    output wire         m_axi_wvalid,
    input  wire         m_axi_wready,
    input  wire [5:0]   m_axi_bid,
    input  wire [1:0]   m_axi_bresp,
    input  wire         m_axi_bvalid,
    output wire         m_axi_bready
);
    (* keep = "true", shreg_extract = "no", max_fanout = 24 *) reg [3:0] rst_sync_pipe;
    wire production_rst_n = rst_sync_pipe[3];

    initial begin : validate_g4_parameter
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1))
            $fatal(1, "P24 BD wrapper G4 versioned-resident parameter must be Boolean");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "P24 BD wrapper co-versioned-support parameter must be Boolean");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            ((ENABLE_G2_EXACT_EVENT_SUPPORT == 0) ||
             (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION == 0)))
            $fatal(1, "P24 BD wrapper co-versioned support requires G2 and G4");
        if ((ENABLE_EARLY_CONV_PRESTART != 0) &&
            (ENABLE_EARLY_CONV_PRESTART != 1))
            $fatal(1, "P24 BD wrapper early Conv prestart parameter must be Boolean");
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rst_sync_pipe <= 4'b0000;
        else
            rst_sync_pipe <= {rst_sync_pipe[2:0], 1'b1};
    end

    v5_p24_production_axi_lite_top #(
        .ENABLE_R9_DSP_PAIR(ENABLE_R9_DSP_PAIR),
                .ENABLE_R8_ZERO_HOLD(ENABLE_R8_ZERO_HOLD),
        .AXI_CTRL_ADDR_W(12),
        .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
        .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .BUILD_ID(BUILD_ID),
        .IMAGE_BASE_RESET(IMAGE_BASE_RESET),
        .USE_SIGNED12_IDENTITY(USE_SIGNED12_IDENTITY),
        .CONV_DW_TAPS_PER_PE(CONV_DW_TAPS_PER_PE),
        .ATTENTION_LANES(ATTENTION_LANES),
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .CONV_RESULT_JOIN_INPUT_FIFO_DEPTH(
            CONV_RESULT_JOIN_INPUT_FIFO_DEPTH),
        .ENABLE_PHASE_MORPH_STEM(ENABLE_PHASE_MORPH_STEM),
        .ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION(
            ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION),
        .ENABLE_STEM_STAGE1_ROW_STREAMING(
            ENABLE_STEM_STAGE1_ROW_STREAMING),
        .STEM_TAPS_PER_CYCLE(STEM_TAPS_PER_CYCLE),
        .STEM_NATIVE_INPUT_DSP(STEM_NATIVE_INPUT_DSP),
        .ENABLE_DEDICATED_CONV_REPLAY(ENABLE_DEDICATED_CONV_REPLAY),
        .ENABLE_PAIRED_CONV_BORROW(ENABLE_PAIRED_CONV_BORROW),
        .ENABLE_DEDICATED_TF_DIRECT_ONLY(ENABLE_DEDICATED_TF_DIRECT_ONLY),
        .ENABLE_FULL_NATIVE_CONV_PRODUCT(ENABLE_FULL_NATIVE_CONV_PRODUCT),
        .CONV_NATIVE_PRODUCT_PE_COUNT(CONV_NATIVE_PRODUCT_PE_COUNT),
        .TF_PRIVATE_SPATIAL_LANES(TF_PRIVATE_SPATIAL_LANES),
        .ENABLE_ACTIVATION_ZERO_GROUP_SKIP(
            ENABLE_ACTIVATION_ZERO_GROUP_SKIP),
        .ENABLE_JOINT_SUPPORT_SKIP(ENABLE_JOINT_SUPPORT_SKIP),
        .ENABLE_CONTEXT_TILE_FUSION(ENABLE_CONTEXT_TILE_FUSION),
        .ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS(
            ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS),
        .ENABLE_QCTX_SLOT_RECYCLE_COISSUE(
            ENABLE_QCTX_SLOT_RECYCLE_COISSUE),
        .ENABLE_G2_EXACT_EVENT_SUPPORT(
            ENABLE_G2_EXACT_EVENT_SUPPORT),
        .ENABLE_G3_LIFETIME_RESIDENT_COSCHED(
            ENABLE_G3_LIFETIME_RESIDENT_COSCHED),
        .ENABLE_G4_VERSIONED_RESIDENT_TRANSITION(
            ENABLE_G4_VERSIONED_RESIDENT_TRANSITION),
        .ENABLE_PHASE_G4_DUAL_BUFFER(ENABLE_PHASE_G4_DUAL_BUFFER),
        .ENABLE_LOAN_WEIGHT_PREFETCH(ENABLE_LOAN_WEIGHT_PREFETCH),
        .ENABLE_G2_G4_COVERSIONED_SUPPORT(
            ENABLE_G2_G4_COVERSIONED_SUPPORT),
        .ENABLE_OP05_P24P8_E32(ENABLE_OP05_P24P8_E32),
        .ENABLE_EARLY_CONV_PRESTART(ENABLE_EARLY_CONV_PRESTART),
        .ENABLE_INTER_IMAGE_PIPELINE(ENABLE_INTER_IMAGE_PIPELINE),
        .STATIC_SHARED_ARRAY(STATIC_SHARED_ARRAY),
        .ENABLE_WINOGRAD_F23(ENABLE_WINOGRAD_F23),
        .ENABLE_CONV_DUAL_POSITION(ENABLE_CONV_DUAL_POSITION),
        // Keep the accepted main configuration: eight in-flight read bursts.
        .HP0_MAX_OUTSTANDING_BURSTS(8),
        // Production board builds use the shell's physical HP0 counters.
        // Keep pipeline-local owner/transaction telemetry out of the 200 MHz
        // implementation without changing the reusable pipeline default.
        .ENABLE_HP0_TELEMETRY(0)
    ) u_top (
        .clk(clk), .rst_n(production_rst_n),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready), .s_axi_wdata(s_axi_wdata),
        .s_axi_wstrb(s_axi_wstrb), .s_axi_wvalid(s_axi_wvalid),
        .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp),
        .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
        .s_axi_araddr(s_axi_araddr), .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready), .s_axi_rdata(s_axi_rdata),
        .s_axi_rresp(s_axi_rresp), .s_axi_rvalid(s_axi_rvalid),
        .s_axi_rready(s_axi_rready),
        .m_axi_tf_araddr(m_axi_tf_araddr), .m_axi_tf_arlen(m_axi_tf_arlen), .m_axi_tf_arsize(m_axi_tf_arsize), .m_axi_tf_arburst(m_axi_tf_arburst), .m_axi_tf_arvalid(m_axi_tf_arvalid), .m_axi_tf_arready(m_axi_tf_arready), .m_axi_tf_rdata(m_axi_tf_rdata), .m_axi_tf_rresp(m_axi_tf_rresp), .m_axi_tf_rvalid(m_axi_tf_rvalid), .m_axi_tf_rlast(m_axi_tf_rlast), .m_axi_tf_rready(m_axi_tf_rready),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rlast(m_axi_rlast),
        .m_axi_rready(m_axi_rready),
        .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen),
        .m_axi_awsize(m_axi_awsize), .m_axi_awburst(m_axi_awburst),
        .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb),
        .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid),
        .m_axi_wready(m_axi_wready), .m_axi_bresp(m_axi_bresp),
        .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready)
    );

    assign m_axi_arid = 6'b0;
    assign m_axi_tf_arid = 6'b0; assign m_axi_tf_aruser = 1'b0; assign m_axi_tf_arlock = 1'b0; assign m_axi_tf_arprot = 3'b000;
    assign m_axi_tf_arqos = 4'h0; assign m_axi_tf_arregion = 4'h0; assign m_axi_tf_arcache = DDR_READ_MODIFIABLE ? 4'b0010 : 4'b0000;
    assign m_axi_aruser = 1'b0;
    assign m_axi_awid = 6'b0;
    assign m_axi_awuser = 1'b0;
    assign m_axi_arlock = 1'b0;
    assign m_axi_awlock = 1'b0;
    // Normal DDR payload reads may be packed by the explicit HP width converter.
    // No cache allocation or CPU coherency is implied by the Modifiable bit.
    assign m_axi_arcache = DDR_READ_MODIFIABLE ? 4'b0010 : 4'b0000;
    assign m_axi_awcache = 4'b0000;
    assign m_axi_arprot = 3'b000;
    assign m_axi_awprot = 3'b000;
    assign m_axi_arqos = 4'h0;
    assign m_axi_awqos = 4'h0;
    assign m_axi_arregion = 4'h0;
    assign m_axi_awregion = 4'h0;

`ifdef V5_SIM_ASSERTS
    always @(posedge clk) begin
        if (production_rst_n && m_axi_rvalid && m_axi_rready && m_axi_rid != 6'b0)
            $fatal(1, "ZCU102 read response ID does not match fixed request ID zero");
        if (production_rst_n && m_axi_bvalid && m_axi_bready && m_axi_bid != 6'b0)
            $fatal(1, "ZCU102 write response ID does not match fixed request ID zero");
    end
`endif
    wire unused_axi_ids = ^{m_axi_rid, m_axi_bid, m_axi_tf_rid};
endmodule
