`timescale 1ns/1ps

// P24 board control/status shell.
//
// The shell deliberately owns no model data and never writes DDR.  Software
// loads one dense-packed 3-bit image plus the six model payload regions, then
// starts v5_p24_production_pipeline through this stable 4 KiB AXI-Lite ABI.
// Model payloads remain in DDR across images; the first boardable build uses
// REG_IMAGE_BASE may be changed while idle.  This lets XSCT download and
// verify a packed image batch once, then replay individual 64-byte-aligned
// image slices without repeating JTAG transfers.
module v5_p24_production_axi_lite_top #(
    parameter integer ATTENTION_LANES = 8,
    parameter integer TF_DW_TAPS_PER_PE = 2,
    parameter integer AXI_CTRL_ADDR_W = 12,
    parameter logic [31:0] BUILD_ID = 32'h26101107,
    parameter logic [31:0] IMAGE_BASE_RESET = 32'h1f00_0000,
    parameter integer USE_SIGNED12_IDENTITY = 1,
    parameter integer CONV_DW_TAPS_PER_PE = 8,
    parameter integer CONV_RESULT_JOIN_INPUT_FIFO_DEPTH = 4,
    parameter integer ENABLE_PHASE_MORPH_STEM = 1,
    parameter integer ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION = 0,
    parameter integer ENABLE_STEM_STAGE1_ROW_STREAMING = 0,
    parameter integer STEM_TAPS_PER_CYCLE = 1,
    parameter integer STEM_NATIVE_INPUT_DSP = 0,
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
    parameter integer ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS = 1,
    parameter integer ENABLE_QCTX_SLOT_RECYCLE_COISSUE = 1,
    parameter integer ENABLE_G2_EXACT_EVENT_SUPPORT = 1,
    parameter integer ENABLE_G3_LIFETIME_RESIDENT_COSCHED = 1,
    parameter integer ENABLE_G4_VERSIONED_RESIDENT_TRANSITION = 0,
    // Separate raw Stem lease and two resident stripe generations.
    parameter integer ENABLE_PHASE_G4_DUAL_BUFFER = 0,
    parameter integer ENABLE_LOAN_WEIGHT_PREFETCH = 0,
    parameter integer ENABLE_G2_G4_COVERSIONED_SUPPORT = 0,
    parameter integer ENABLE_OP05_P24P8_E32 = 0,
    // Experimental continuous-batch scheduler policy.  Keep the reusable
    // board shell fail-safe and release-compatible unless a build explicitly
    // opts in; this setting is recorded in build manifests, not the ABI word.
    parameter integer ENABLE_EARLY_CONV_PRESTART = 1,
    parameter integer ENABLE_INTER_IMAGE_PIPELINE = 1,
    parameter integer STATIC_SHARED_ARRAY = 1,
    parameter integer ENABLE_WINOGRAD_F23 = 1,
    parameter integer ENABLE_CONV_DUAL_POSITION = 1,
    // Standalone users retain the historical pipeline-owner telemetry by
    // default.  The production BD wrapper explicitly disables it and uses
    // this shell's physical HP0 counters for the board-visible ABI instead.
    parameter integer ENABLE_HP0_TELEMETRY = 1,
    parameter integer HP0_MAX_OUTSTANDING_BURSTS = 2,
    parameter integer ENABLE_R7_COARSE_CLOCK_GATING = 0,
    parameter integer ENABLE_R8_TF_ZERO_ISOLATION = 0,
    parameter integer ENABLE_R7_POSTPROCESS_HOLD = 0,
    parameter integer ENABLE_R9_DSP_PAIR = 1,
    parameter integer ENABLE_R8_ZERO_HOLD = 1
)(
    input  logic clk,
    input  logic rst_n,

    input  logic [AXI_CTRL_ADDR_W-1:0] s_axi_awaddr,
    input  logic s_axi_awvalid,
    output logic s_axi_awready,
    input  logic [31:0] s_axi_wdata,
    input  logic [3:0] s_axi_wstrb,
    input  logic s_axi_wvalid,
    output logic s_axi_wready,
    output logic [1:0] s_axi_bresp,
    output logic s_axi_bvalid,
    input  logic s_axi_bready,
    input  logic [AXI_CTRL_ADDR_W-1:0] s_axi_araddr,
    input  logic s_axi_arvalid,
    output logic s_axi_arready,
    output logic [31:0] s_axi_rdata,
    output logic [1:0] s_axi_rresp,
    output logic s_axi_rvalid,
    input  logic s_axi_rready,

    output logic [31:0] m_axi_tf_araddr,
    output logic [7:0] m_axi_tf_arlen,
    output logic [2:0] m_axi_tf_arsize,
    output logic [1:0] m_axi_tf_arburst,
    output logic m_axi_tf_arvalid,
    input  logic m_axi_tf_arready,
    input  logic [127:0] m_axi_tf_rdata,
    input  logic [1:0] m_axi_tf_rresp,
    input  logic m_axi_tf_rvalid,
    input  logic m_axi_tf_rlast,
    output logic m_axi_tf_rready,
    output logic [31:0] m_axi_araddr,
    output logic [7:0] m_axi_arlen,
    output logic [2:0] m_axi_arsize,
    output logic [1:0] m_axi_arburst,
    output logic m_axi_arvalid,
    input  logic m_axi_arready,
    input  logic [63:0] m_axi_rdata,
    input  logic [1:0] m_axi_rresp,
    input  logic m_axi_rvalid,
    input  logic m_axi_rlast,
    output logic m_axi_rready,

    // HP0 is read-only for inference.  These pins remain present so Vivado
    // infers one complete AXI4 master interface on a module-reference cell.
    output logic [31:0] m_axi_awaddr,
    output logic [7:0] m_axi_awlen,
    output logic [2:0] m_axi_awsize,
    output logic [1:0] m_axi_awburst,
    output logic m_axi_awvalid,
    input  logic m_axi_awready,
    output logic [63:0] m_axi_wdata,
    output logic [7:0] m_axi_wstrb,
    output logic m_axi_wlast,
    output logic m_axi_wvalid,
    input  logic m_axi_wready,
    input  logic [1:0] m_axi_bresp,
    input  logic m_axi_bvalid,
    output logic m_axi_bready
);
    localparam logic [31:0] VERSION_VALUE = 32'h5635_5032; // "V5P2"
    // dense-P24, dual-Core, multi-PE, Top5, image-base ABI, nonce,
    // phase counters, read-only DDR, resident model payloads, fault detail,
    // writable idle-only image base for packed XSCT batch replay. Bits 11..24
    // are a fail-closed hardware build contract read by both XSCT and Python:
    // 11 DW4, 12 phase-morph Stem, 13 joint-support skip,
    // 14 context-tile fusion, 15 signed12 identity,
    // 16 exact pre-request activation all-zero group skip,
    // 17 SGAT geometry-adaptive K7 tap co-issue (physical width is P8),
    // 18 global exact event-support scheduling,
    // 19 lifetime-resident co-scheduling,
    // 20 exact KTV certificate first-issue co-launch,
    // 21 QCTX output-slot recycle co-issue,
    // 22 four-entry latency-matched residual join,
    // 23 explicit four-tap-per-cycle exact RGB Stem implementation,
    // 24 exact receptive-field contraction for Stage1 halo stripes,
    // 25 physical-row-commit Stem/Stage1 overlap,
    // 26 exact op05 P24+signed10-P8 common-event output partition,
    // 27 versioned resident-buffer transition without clear/drain bubbles,
    // 28 payload/exact-support co-version publication and fail-closed query.
    localparam logic [31:0] CAPABILITIES_VALUE =
        32'h0000_07ff |
        ((CONV_DW_TAPS_PER_PE == 4) ? 32'h0000_0800 : 32'd0) |
        ((ENABLE_PHASE_MORPH_STEM != 0) ? 32'h0000_1000 : 32'd0) |
        ((ENABLE_JOINT_SUPPORT_SKIP != 0) ? 32'h0000_2000 : 32'd0) |
        ((ENABLE_CONTEXT_TILE_FUSION != 0) ? 32'h0000_4000 : 32'd0) |
        ((USE_SIGNED12_IDENTITY != 0) ? 32'h0000_8000 : 32'd0) |
        ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) ?
            32'h0001_0000 : 32'd0) |
        ((CONV_DW_TAPS_PER_PE == 8) ? 32'h0002_0000 : 32'd0) |
        ((CONV_DW_TAPS_PER_PE == 16) ? 32'h2000_0000 : 32'd0) |
        ((CONV_DW_TAPS_PER_PE == 25) ? 32'h8000_0000 : 32'd0) |
        ((TF_DW_TAPS_PER_PE == 9) ? 32'h4000_0000 : 32'd0) |
        ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) ?
            32'h0004_0000 : 32'd0) |
        ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) ?
            32'h0008_0000 : 32'd0) |
        ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) ?
            32'h0010_0000 : 32'd0) |
        ((ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) ?
            32'h0020_0000 : 32'd0) |
        ((CONV_RESULT_JOIN_INPUT_FIFO_DEPTH == 4) ?
            32'h0040_0000 : 32'd0) |
        ((STEM_TAPS_PER_CYCLE == 4) ? 32'h0080_0000 : 32'd0) |
        ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) ?
            32'h0100_0000 : 32'd0) |
        ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) ?
            32'h0200_0000 : 32'd0) |
        ((ENABLE_OP05_P24P8_E32 != 0) ?
            32'h0400_0000 : 32'd0) |
        ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) ?
            32'h0800_0000 : 32'd0) |
        ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) ?
            32'h1000_0000 : 32'd0);
    localparam logic [31:0] IMAGE_BYTES = 32'h0003_1000;
    localparam logic [31:0] IMAGE_BASE_MIN = 32'h1000_0000;
    localparam logic [31:0] IMAGE_BASE_MAX = 32'h1f00_0000;
    // Fixed two-image production-batch capability word.  The addresses remain
    // stable for the board runner, but the experiment selector is gone.
    //
    //   bit 0  two-image batch ABI
    //   bit 1  paired-P4 launch
    //   bit 2  two independent result banks
    //   bit 3  monotonic nonzero 8-bit generation
    //   bit 4  generation/ordinal/tag result authentication
    //   bit 5  exact 168-logical-retire completion gate
    //   bit 6  terminal pipeline-quiescent completion gate
    //   bit 7  reserved (runtime mode selection removed)
    //   bit 8  idle-only mode and image-base programming
    //   bit 9  selected-context Top1/Top5 read window
    localparam logic [31:0] BATCH_CAPS_VALUE = 32'h0000_037f;
    // V8 extension ABI: version 8, up to 16 images, two board-visible result
    // slots, and config/sentinel/head/authenticated-POP/timestamp support.
    localparam logic [31:0] V8_CAMPAIGN_CAPS_VALUE = 32'h0810_023f;
    localparam logic [7:0] V8_MAX_CAMPAIGN_IMAGES = 8'd16;
    // Independent diagnostic ABI so legacy hosts can keep requiring the
    // frozen V8 campaign capability word above.  [31:16] is the diagnostic
    // ABI version.  [0]=physical ARREADY stall at 0x070, [1]=RVALID gap,
    // [2]=RREADY backpressure, [3]=result backpressure, [4]=loan counters,
    // [5]=legacy owner-wait at 0x070 (standalone telemetry builds), and
    // [6]=two-outstanding, [7]=four-outstanding, [8]=eight-outstanding.
    // These mutually exclusive bits retain the old depth-two ABI value.
    localparam logic [31:0] V8_DIAG_CAPS_VALUE = 32'h0001_001e |
        ((ENABLE_HP0_TELEMETRY == 0) ? 32'h0000_0001 : 32'h0000_0020) |
        ((HP0_MAX_OUTSTANDING_BURSTS == 2) ? 32'h0000_0040 : 32'd0) |
        ((HP0_MAX_OUTSTANDING_BURSTS == 4) ? 32'h0000_0080 : 32'd0) |
        ((HP0_MAX_OUTSTANDING_BURSTS == 8) ? 32'h0000_0100 : 32'd0);

    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_CONTROL = 'h000;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STATUS = 'h004;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_VERSION = 'h008;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_BUILD_ID = 'h00c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_RUN_NONCE = 'h010;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_DONE_NONCE = 'h014;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_CAPABILITIES = 'h018;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOP1_INDEX = 'h020;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOP1_LOGIT = 'h024;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOP5_COUNT = 'h028;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOP5_SELECT = 'h02c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOP5_INDEX = 'h030;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOP5_LOGIT = 'h034;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_IMAGE_BASE = 'h038;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_FAULT_CODE = 'h03c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOTAL_CYCLES_LO = 'h040;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TOTAL_CYCLES_HI = 'h044;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_PRELOAD_CYCLES_LO = 'h048;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_PRELOAD_CYCLES_HI = 'h04c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_CONV_CYCLES_LO = 'h050;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_CONV_CYCLES_HI = 'h054;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_HANDOFF_CYCLES_LO = 'h058;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_HANDOFF_CYCLES_HI = 'h05c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TRANS_CYCLES_LO = 'h060;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TRANS_CYCLES_HI = 'h064;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_OWNER_CYCLES_LO = 'h068;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_OWNER_CYCLES_HI = 'h06c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_AXI_WAIT_CYCLES_LO = 'h070;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_AXI_WAIT_CYCLES_HI = 'h074;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_FAULT_ADDR_LO = 'h078;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_FAULT_ADDR_HI = 'h07c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_PHASE = 'h080;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_IMAGE_BYTES = 'h084;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_DDR_BYTES_LO = 'h088;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_DDR_BYTES_HI = 'h08c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_AXI_READ_BURSTS = 'h090;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_AXI_READ_BEATS = 'h094;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_BATCH_CONFIG = 'h098;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_IMAGE_BASE1 = 'h09c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_RESULT_CONTEXT_SELECT = 'h0a0;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_BATCH_CAPS = 'h0a4;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_RESULT_VALID_MASK = 'h0a8;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_ACTIVE_GENERATION = 'h0ac;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_RESULT_GENERATION = 'h0b0;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_RESULT_IDENTITY = 'h0b4;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_LOGICAL_RETIRES = 'h0b8;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_P4_LAUNCHES = 'h0bc;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_ACTIVE_BATCH_CONFIG = 'h0c0;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_ACTIVE_IMAGE_BASE0 = 'h0c4;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_ACTIVE_IMAGE_BASE1 = 'h0c8;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_SCHEDULER_CYCLES_LO = 'h0cc;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_SCHEDULER_CYCLES_HI = 'h0d0;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_PHYSICAL_LOADS = 'h0d4;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_PHYSICAL_COMMANDS = 'h0d8;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_BATCH_ACCOUNTING = 'h0dc;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_CAMPAIGN_CAPS = 'h0e0;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_CAMPAIGN_CONFIG = 'h0e4;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_IMAGE_STRIDE = 'h0e8;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_LAST_IMAGE_BASE = 'h0ec;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_CAMPAIGN_STATUS = 'h0f0;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_RESULT_HEAD = 'h0f4;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_RESULT_POP = 'h0f8;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_RESULT_NONCE = 'h0fc;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_RESULT_CYCLES_LO = 'h100;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_RESULT_CYCLES_HI = 'h104;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_DIAG_CAPS = 'h108;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_HP0_RVALID_GAPS = 'h10c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_HP0_RREADY_BP = 'h110;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_RESULT_BP = 'h114;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_LOAN_ACTIVE = 'h118;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_LOAN_ENTRIES = 'h11c;

    // Diagnostic extension v1. All addresses are read-only; all original
    // capability words, registers, and writable command paths stay unchanged.
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_PROFILE_MAGIC = 'h120;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_PROFILE_VERSION = 'h124;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_PROFILE_STATUS = 'h128;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_PROFILE_WORDS = 'h140;

    // Six same-bitstream F23 ablations, ordered Conv 5/10/11/15/16, TF 61.
    // Programmed state survives CONTROL clear/reset, like the image config.
    // Only a legal START publishes it to the immutable campaign tuple.
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_F23_MAGIC = 'h210;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_F23_MASK = 'h214;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_F23_ACTIVE_MASK = 'h218;
    // Read-only HP0 window observation; independent of the frozen campaign
    // diagnostic word layout. Counters never enter the AXI control path.
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_HP0_WINDOW_MAGIC = 'h21c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_HP0_WINDOW_DEPTH = 'h220;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_HP0_WINDOW_PEAK = 'h224;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_HP0_WINDOW_GT2_CYCLES = 'h228;
    // Same-bitstream scope ablation: 0 retains exact support only at P0..48,
    // 1 enables all 196 resident positions. Physical metadata is always 196.
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TF_SUPPORT_SCOPE = 'h22c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_TF_SUPPORT_ACTIVE_SCOPE = 'h230;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_WINO_ABL_CTRL = 'h234;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_V8_WINO_ABL_ACTIVE = 'h238;
    // Streaming Ring-Buffer Campaign extension (0x240..0x258): enables up to
    // 65,535-image zero-bubble continuous cross-image campaigns over a bounded
    // DDR ring buffer [IMAGE_BASE .. LAST_IMAGE_BASE] gated by write credits.
    // Run-time weights: write TABLE_DATA0..3, then TABLE_ADDR; the address write stores the record.
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_MAGIC = 'h260;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TF_WORDS = 'h264;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TABLE_DATA0 = 'h268;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TABLE_DATA1 = 'h26c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TABLE_DATA2 = 'h270;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TABLE_DATA3 = 'h274;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TABLE_ADDR = 'h278;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_WEIGHT_TABLE_COUNT = 'h27c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_MAGIC = 'h240;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_CONFIG = 'h244;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_WRITE_SEQ = 'h248;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_PROGRESS = 'h24c;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_RESULT_INDEX = 'h250;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_STARVE_CYCLES = 'h254;
    localparam logic [AXI_CTRL_ADDR_W-1:0] REG_STREAM_ACCEPTED_RESULTS = 'h258;
    logic tf_support_full_positions_q;
    logic pipeline_start_tf_support_full_positions_q;
    logic [19:0] weight_tf_words_q;
    logic [127:0] weight_table_data_q;
    logic [9:0] weight_table_addr_q;
    logic weight_table_we_q;
    logic [15:0] weight_table_count_q;  // records stored since reset
    logic [3:0] wino_abl_ctrl_q;
    logic [3:0] pipeline_start_wino_abl_ctrl_q;
    logic [5:0] f23_layer_enable_q;
    logic [5:0] pipeline_start_f23_layer_enable_q;
    logic f23_write_error_q;
    logic stream_ring_enable_q;
    logic [15:0] stream_total_images_q;
    logic [31:0] stream_write_seq_q;
    logic active_stream_ring_enable_q;
    logic pipeline_start_stream_ring_q;
    logic [31:0] pipeline_stream_starve_cycles;
    logic [15:0] pipeline_stream_next_load_index;

    logic axi_aw_pending_q;
    logic [AXI_CTRL_ADDR_W-1:0] axi_awaddr_q;
    logic axi_w_pending_q;
    logic [31:0] axi_wdata_q;
    logic [3:0] axi_wstrb_q;

    logic [31:0] run_nonce_q;
    logic [31:0] image_base_q;
    logic [31:0] image_base1_q;
    logic result_context_select_q;
    logic campaign_enable_q;
    logic [7:0] campaign_image_count_q;
    logic [31:0] image_stride_q;
    logic [31:0] campaign_last_image_base_q;
    logic [7:0] generation_counter_q;
    logic [7:0] active_generation_q;
    logic [31:0] active_image_base0_q;
    logic [31:0] active_image_base1_q;
    logic active_campaign_enable_q;
    logic [15:0] active_campaign_image_count_q;
    logic [31:0] active_image_stride_q;
    logic [31:0] active_campaign_last_image_base_q;
    logic [31:0] active_nonce_q;
    // Keep the host-visible active campaign ledger physically separate from
    // the pipeline launch tuple.  The CONTROL write first commits this local
    // bank, then pipeline_start_pending_q presents it on the following cycle.
    // Besides making START a conventional held-valid transaction, this cuts
    // the wide AXI-Lite configuration cone before the pipeline scheduler and
    // its cycle-accounting registers without changing any campaign payload.
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic pipeline_start_pending_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [31:0] pipeline_start_nonce_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [31:0] pipeline_start_image_base0_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [31:0] pipeline_start_image_base1_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [7:0] pipeline_start_generation_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic pipeline_start_continuous_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [15:0] pipeline_start_image_count_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [31:0] pipeline_start_image_stride_q;
    (* keep = "true", shreg_extract = "no", max_fanout = 8 *)
    logic [31:0] pipeline_start_last_image_base_q;
    logic [2:0] top5_select_q;
    logic start_pulse_q;
    logic soft_reset_pulse_q;
    logic clear_status_pulse_q;
    // CONTROL clear/reset is accepted through a two-stage command boundary.
    // The only register that samples the deep pipeline clear certificate has
    // deliberately tiny fanout; the held request and registered commit keep
    // that path out of the shell-wide reset/fault control tree.
    logic clear_cmd_pending_q;
    logic clear_cmd_soft_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic clear_cmd_authorized_q;
    // The deep real-time clear-ready tree terminates at this single-fanout
    // acknowledgement register.  A separate replicable commit register then
    // drives the shell-wide clear/reset controls without reopening that path.
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic clear_cmd_ack_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic clear_cmd_commit_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic clear_cmd_busy_q;
    (* keep = "true", max_fanout = 64 *) logic core_rst_n;

    (* extract_reset = "no" *) logic done_latched_q;
    logic result_pending_q;
    // The full campaign ledger is independently checked at the shell, but it
    // spans counters in the nested scheduler and otherwise feeds the wide
    // completion/fault bank in one cycle.  Once the registered result relay is
    // empty, capture both the true/false certificate and its validity.  The
    // following cycle commits that stable certificate.  This terminal-only
    // cut cannot add an inter-image bubble.
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic batch_terminal_accounting_cert_q;
    // P_RESULT itself is the phase/done request.  Capture the remaining
    // terminal-state predicates beside the wide accounting certificate so
    // the following commit never re-enters the live pipeline control cone.
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic batch_terminal_pipeline_cert_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 8 *)
    logic batch_terminal_accounting_cert_valid_q;
    (* extract_reset = "no" *) logic completion_armed_q;
    logic control_fault_q;
    logic [15:0] control_fault_code_q;
    // Authenticated POP rejects are recoverable host/protocol errors.  They
    // remain visible until clear, but deliberately do not stop result drain:
    // turning a mistyped POP into the global fail-stop fault would deassert
    // result_ready and could deadlock a campaign behind two full FIFOs.
    logic pop_reject_sticky_q;
    logic [15:0] pop_reject_code_q;
    logic pipeline_fault_latched_q;
    logic [31:0] pipeline_fault_code_q;
    logic [63:0] pipeline_fault_addr_q;

    (* extract_reset = "no" *) logic top5_latched_valid_q;
    logic [9:0] top5_index0_q, top5_index1_q, top5_index2_q;
    logic [9:0] top5_index3_q, top5_index4_q;
    logic signed [31:0] top5_logit0_q, top5_logit1_q, top5_logit2_q;
    logic signed [31:0] top5_logit3_q, top5_logit4_q;
    logic [9:0] top5_ctx1_index0_q, top5_ctx1_index1_q;
    logic [9:0] top5_ctx1_index2_q, top5_ctx1_index3_q;
    logic [9:0] top5_ctx1_index4_q;
    logic signed [31:0] top5_ctx1_logit0_q, top5_ctx1_logit1_q;
    logic signed [31:0] top5_ctx1_logit2_q, top5_ctx1_logit3_q;
    logic signed [31:0] top5_ctx1_logit4_q;
    (* extract_reset = "no" *) logic [1:0] top5_valid_mask_q;
    logic [7:0] result_generation0_q, result_generation1_q;
    logic [3:0] result_tag0_q, result_tag1_q;
    logic [15:0] result_image_index0_q, result_image_index1_q;
    logic result_physical_context0_q, result_physical_context1_q;
    logic [31:0] result_nonce0_q, result_nonce1_q;
    logic [63:0] result_retire_cycles0_q, result_retire_cycles1_q;
    logic result_fifo_wr_ptr_q;
    logic result_fifo_rd_ptr_q;
    logic [1:0] result_fifo_count_q;
    logic [15:0] accepted_results_q;
    logic [15:0] popped_results_q;
    logic [9:0] selected_top5_index;
    logic signed [31:0] selected_top5_logit;
    logic [9:0] selected_top1_index;
    logic signed [31:0] selected_top1_logit;
    logic [7:0] selected_result_generation;
    logic [3:0] selected_result_tag;
    logic [15:0] selected_result_image_index;
    logic selected_result_physical_context;
    logic [31:0] selected_result_nonce;
    logic [63:0] selected_result_retire_cycles;
    logic selected_result_slot;
    logic selected_result_valid;

    logic [63:0] total_cycles_q;
    logic [63:0] preload_cycles_q;
    logic [63:0] conv_cycles_q;
    logic [63:0] handoff_cycles_q;
    logic [63:0] transformer_cycles_q;
    logic [63:0] owner_cycles_q;
    logic [63:0] axi_wait_cycles_q;
    logic [63:0] ddr_bytes_q;
    logic [31:0] axi_read_bursts_q;
    logic [31:0] axi_read_beats_q;
    logic [8:0] logical_retires_q;
    logic [2:0] p4_launches_q;
    logic [63:0] scheduler_cycles_q;
    logic [3:0] physical_load_launches_q;
    logic [3:0] physical_load_completions_q;
    logic [3:0] physical_command_launches_q;
    logic [3:0] physical_command_completions_q;
    logic [2:0] p4_completions_q;
    logic [1:0] batch_results_emitted_q;
    logic [15:0] expected_logical_retires_q;
    logic [7:0] expected_physical_commands_q;
    logic [7:0] expected_p4_q;
    logic [8:0] outstanding_bursts_q;
    logic [8:0] hp0_outstanding_peak_q;
    logic [31:0] hp0_outstanding_gt2_cycles_q;

    // Two registered HP0 response slots isolate the PS7 R channel from the
    // deep owner/compute ready tree.  With the consumer running at one beat
    // per cycle, the FIFO remains at one entry and therefore preserves II=1.
    logic [63:0] hp_rdata_q [0:1];
    logic [1:0] hp_rresp_q [0:1];
    logic hp_rlast_q [0:1];
    logic hp_r_wr_ptr_q;
    // The two-entry HP response mux spans the device in the production shell.
    // Eight preserved byte-local pointers plus one metadata pointer mirror the
    // same pop event, bounding each select net without changing FIFO order or
    // adding a response cycle.
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic hp_r_rd_ptr_data_q [0:7];
    (* keep = "true", max_fanout = 16,
       equivalent_register_removal = "no", shreg_extract = "no" *)
    logic hp_r_rd_ptr_meta_q;
    // Legacy structural observability: the metadata replica is the canonical
    // logical head pointer and all byte replicas are asserted to mirror it.
    logic hp_r_rd_ptr_q;
    logic [1:0] hp_r_count_q;
    (* keep = "true", shreg_extract = "no",
       equivalent_register_removal = "no", max_fanout = 16 *)
    logic hp_r_nonempty_q;
    logic [63:0] pipeline_m_axi_rdata;
    logic [1:0] pipeline_m_axi_rresp;
    logic pipeline_m_axi_rvalid;
    logic pipeline_m_axi_rlast;
    logic pipeline_m_axi_rready;

    logic pipeline_start_ready;
    logic pipeline_busy;
    logic pipeline_done;
    logic pipeline_fault;
    logic [3:0] pipeline_phase;
    logic pipeline_clear_ready;
    logic [31:0] pipeline_run_nonce;
    logic [31:0] pipeline_done_nonce;
    logic [3:0] pipeline_core_state;
    logic [31:0] pipeline_status;
    logic pipeline_result_valid;
    logic pipeline_top1_valid;
    logic [9:0] pipeline_top1_index;
    logic signed [31:0] pipeline_top1_logit_q6;
    logic pipeline_weights_loaded;
    logic pipeline_top5_valid;
    logic [49:0] pipeline_top5_indices;
    logic signed [159:0] pipeline_top5_logits;
    logic pipeline_result_context_ordinal;
    logic [7:0] pipeline_result_generation;
    logic [3:0] pipeline_result_tag;
    logic [8:0] pipeline_logical_retires;
    logic [2:0] pipeline_p4_launches;
    logic pipeline_quiescent;
    logic pipeline_idle_quiescent;
    logic [3:0] pipeline_physical_load_launches;
    logic [3:0] pipeline_physical_load_completions;
    logic [3:0] pipeline_physical_command_launches;
    logic [3:0] pipeline_physical_command_completions;
    logic [2:0] pipeline_p4_completions;
    logic [1:0] pipeline_batch_results_emitted;
    logic [63:0] pipeline_scheduler_cycles;
    logic [15:0] pipeline_result_image_index;
    logic pipeline_result_physical_context;
    logic pipeline_campaign_continuous_mode;
    logic pipeline_campaign_compute_done;
    logic [15:0] pipeline_campaign_active_image_count;
    logic [1:0] pipeline_campaign_result_fifo_level;
    logic [15:0] pipeline_logical_retires_full;
    logic [15:0] pipeline_physical_load_launches_full;
    logic [15:0] pipeline_physical_load_completions_full;
    logic [7:0] pipeline_physical_command_launches_full;
    logic [7:0] pipeline_physical_command_completions_full;
    logic [7:0] pipeline_p4_launches_full;
    logic [7:0] pipeline_p4_completions_full;
    logic [15:0] pipeline_batch_results_emitted_full;
    logic pipeline_result_ready;
    // One registered result relay cuts the deep pipeline owner/result-valid
    // cone before shell authentication and the two board-facing result banks.
    // Payload registers deliberately reload whenever the existing sink-ready
    // contract is open, even when raw VALID is low; only the one-bit valid
    // register samples raw VALID.  This prevents the raw owner/valid tree from
    // becoming the CE of every payload bit after synthesis.
    (* keep = "true", shreg_extract = "no" *)
    logic result_stage_valid_q;
    (* keep = "true", shreg_extract = "no" *)
    logic result_stage_context_ordinal_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [7:0] result_stage_generation_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [3:0] result_stage_tag_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [15:0] result_stage_image_index_q;
    (* keep = "true", shreg_extract = "no" *)
    logic result_stage_physical_context_q;
    (* keep = "true", shreg_extract = "no" *)
    logic result_stage_top1_valid_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [9:0] result_stage_top1_index_q;
    (* keep = "true", shreg_extract = "no" *)
    logic signed [31:0] result_stage_top1_logit_q6_q;
    (* keep = "true", shreg_extract = "no" *)
    logic result_stage_top5_valid_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [49:0] result_stage_top5_indices_q;
    (* keep = "true", shreg_extract = "no" *)
    logic signed [159:0] result_stage_top5_logits_q;
    (* keep = "true", shreg_extract = "no" *)
    logic result_stage_campaign_continuous_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [15:0] result_stage_campaign_image_count_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [15:0] result_stage_batch_results_emitted_q;
    (* keep = "true", shreg_extract = "no" *)
    logic [63:0] result_stage_total_cycles_q;
    logic [9:0] pipeline_top5_index0, pipeline_top5_index1;
    logic [9:0] pipeline_top5_index2, pipeline_top5_index3;
    logic [9:0] pipeline_top5_index4;
    logic signed [31:0] pipeline_top5_logit0_q6;
    logic signed [31:0] pipeline_top5_logit1_q6;
    logic signed [31:0] pipeline_top5_logit2_q6;
    logic signed [31:0] pipeline_top5_logit3_q6;
    logic signed [31:0] pipeline_top5_logit4_q6;
    logic [15:0] pipeline_fault_code;
    logic [63:0] pipeline_total_cycles;
    wire [511:0] pipeline_campaign_diag_words;
    wire [31:0] pipeline_campaign_diag_status;
    logic [63:0] pipeline_preload_cycles;
    logic [63:0] pipeline_owner_cycles;
    logic [63:0] pipeline_fullchain_cycles;
    logic [63:0] pipeline_result_wait_cycles;
    logic [63:0] pipeline_conv_cycles;
    logic [63:0] pipeline_handoff_cycles;
    logic [63:0] pipeline_transformer_cycles;
    logic [63:0] pipeline_axi_wait_cycles;
    logic pipeline_attention_loan_active;
    logic [63:0] board_axi_wait_cycles;
    logic [63:0] physical_ddr_bytes;
    logic [31:0] physical_axi_wait_cycles_q;
    logic [31:0] hp0_rvalid_gap_cycles_q;
    logic [31:0] hp0_rready_backpressure_cycles_q;
    logic [31:0] result_backpressure_cycles_q;
    logic result_backpressure_event_q;
    logic [31:0] loan_active_cycles_q;
    logic [7:0] loan_entries_q;
    logic loan_active_d_q;
    logic [63:0] last_axi_addr_q;
    logic [63:0] unused_conv_reported_cycles;
    logic [63:0] unused_stem_cycles;
    logic [63:0] unused_conv_replay_cycles;
    logic [63:0] unused_crop_cycles;
    logic [63:0] unused_repacker_cycles;
    logic [63:0] unused_transformer_reported_cycles;
    logic [63:0] unused_stem_ddr_commands;
    logic [63:0] unused_stem_ddr_responses;
    logic [63:0] unused_stem_image_records;
    logic [63:0] unused_stem_weight_records;
    logic [63:0] unused_stem_bias_records;
    logic [63:0] unused_conv_weight_tiles;
    logic [63:0] unused_conv_weight_axi_bursts;
    logic [63:0] unused_conv_weight_axi_beats;
    logic [63:0] unused_conv_activation_ddr_requests;
    logic [63:0] unused_transformer_activation_ddr_requests;
    logic [63:0] unused_transformer_legacy_ddr_requests;
    logic unused_hp_owner_conv;
    logic unused_hp_owner_transformer;
    logic unused_hp_transaction_outstanding;
    logic [63:0] unused_hp_owner_switches;
    logic [63:0] unused_hp_ar_transactions;
    logic [63:0] unused_hp_response_errors;

    wire physical_axi_ar_wait = m_axi_arvalid && !m_axi_arready;
    wire active_batch2 = 1'b1;
    wire [7:0] next_start_generation =
        (generation_counter_q == 8'hff) ? 8'h01 :
        (generation_counter_q + 8'h01);
    wire result_fifo_empty = (result_fifo_count_q == 2'd0);
    wire result_fifo_full = (result_fifo_count_q == 2'd2);

    assign pipeline_top5_index0 = pipeline_top5_indices[0 +: 10];
    assign pipeline_top5_index1 = pipeline_top5_indices[10 +: 10];
    assign pipeline_top5_index2 = pipeline_top5_indices[20 +: 10];
    assign pipeline_top5_index3 = pipeline_top5_indices[30 +: 10];
    assign pipeline_top5_index4 = pipeline_top5_indices[40 +: 10];
    assign pipeline_top5_logit0_q6 = pipeline_top5_logits[0 +: 32];
    assign pipeline_top5_logit1_q6 = pipeline_top5_logits[32 +: 32];
    assign pipeline_top5_logit2_q6 = pipeline_top5_logits[64 +: 32];
    assign pipeline_top5_logit3_q6 = pipeline_top5_logits[96 +: 32];
    assign pipeline_top5_logit4_q6 = pipeline_top5_logits[128 +: 32];
    // These metrics are measured at the physical HP0 boundary after the
    // shell's response FIFO.  A run is reset before launch and the production
    // campaign is far below the 2^32-beat (32 GiB) counter range, so extending
    // the existing 32-bit beat ledger preserves the 64-bit DDR_BYTES ABI.
    assign physical_ddr_bytes = {29'd0, axi_read_beats_q, 3'b000};

    // Preserve the historical owner-wait interpretation for standalone
    // telemetry-enabled users.  The production configuration replaces two
    // internal 64-bit owner-wait counters and their summation with one small
    // physical AR-channel stall counter.
    generate
        if (ENABLE_HP0_TELEMETRY != 0) begin : g_pipeline_hp0_wait
            assign board_axi_wait_cycles = pipeline_axi_wait_cycles;
            always_comb physical_axi_wait_cycles_q = 32'd0;
        end else begin : g_physical_hp0_wait
            assign board_axi_wait_cycles =
                {32'd0, physical_axi_wait_cycles_q};
            always_ff @(posedge clk) begin
                if (!rst_n || soft_reset_pulse_q || start_pulse_q)
                    physical_axi_wait_cycles_q <= 32'd0;
                else if (physical_axi_ar_wait)
                    physical_axi_wait_cycles_q <=
                        physical_axi_wait_cycles_q + 32'd1;
            end
        end
    endgenerate

    function automatic logic [31:0] merge_wstrb(
        input logic [31:0] previous,
        input logic [31:0] update,
        input logic [3:0] strb
    );
        logic [31:0] merged;
        integer lane;
        begin
            merged = previous;
            for (lane = 0; lane < 4; lane = lane + 1)
                if (strb[lane])
                    merged[lane*8 +: 8] = update[lane*8 +: 8];
            return merged;
        end
    endfunction

    wire axi_aw_fire = s_axi_awvalid && s_axi_awready;
    wire axi_w_fire = s_axi_wvalid && s_axi_wready;
    // Commit only registered AW/W payloads.  This intentionally adds one
    // AXI-Lite cycle so PS7 WDATA cannot feed the production control cone in
    // the same cycle in which it is accepted.
    wire write_fire = !s_axi_bvalid && axi_aw_pending_q &&
        axi_w_pending_q;
    wire [AXI_CTRL_ADDR_W-1:0] write_addr = axi_awaddr_q;
    wire [31:0] write_data = axi_wdata_q;
    wire [3:0] write_strb = axi_wstrb_q;
    wire read_fire = s_axi_arvalid && s_axi_arready;
    wire axi_ar_fire = m_axi_arvalid && m_axi_arready;
    wire axi_r_fire = m_axi_rvalid && m_axi_rready;
    wire axi_rlast_fire = axi_r_fire && m_axi_rlast;
    wire hp_r_fifo_empty = !hp_r_nonempty_q;
    wire hp_r_fifo_full = (hp_r_count_q == 2);
    wire hp_r_push = axi_r_fire;
    wire hp_r_pop = pipeline_m_axi_rvalid && pipeline_m_axi_rready;
    // Transport-only event definitions.  RVALID gaps are counted only while
    // a burst is outstanding and the shell has response credit; this excludes
    // cycles intentionally hidden by local RREADY backpressure.  Conversely,
    // RREADY backpressure counts a response already offered by HP0 but not
    // accepted by this shell.  Neither counter alone claims critical-path
    // stall; compare them with RESULT_BP and result-II in the same run.
    wire hp0_rvalid_gap_event = (outstanding_bursts_q != 0) &&
        m_axi_rready && !m_axi_rvalid;
    wire hp0_rready_backpressure_event = (outstanding_bursts_q != 0) &&
        m_axi_rvalid && !m_axi_rready;
    // This is backpressure at the pipeline-to-shell result boundary, before
    // either shell FIFO can hide it from the compute pipeline.
    wire result_backpressure_event = pipeline_result_valid &&
        !pipeline_result_ready;
    wire pipeline_result_phase = (pipeline_phase == 4'd9);
    wire pipeline_start_fire = pipeline_start_pending_q &&
        pipeline_start_ready;
    wire clear_cmd_request = clear_cmd_pending_q &&
        clear_cmd_authorized_q;
    wire clear_cmd_pipeline_fire = clear_cmd_request &&
        pipeline_clear_ready;
    wire clear_cmd_reject = clear_cmd_pending_q &&
        !clear_cmd_authorized_q;
    wire clear_cmd_active = clear_cmd_busy_q;
    assign clear_status_pulse_q = clear_cmd_commit_q &&
        !clear_cmd_soft_q;
    assign soft_reset_pulse_q = clear_cmd_commit_q && clear_cmd_soft_q;

    wire start_contract_local_ok = !start_pulse_q &&
        !pipeline_start_pending_q && !clear_cmd_active &&
        !result_pending_q && !result_stage_valid_q && result_fifo_empty &&
        !done_latched_q && !control_fault_q && !pop_reject_sticky_q &&
        !pipeline_fault_latched_q &&
        (outstanding_bursts_q == 0) && hp_r_fifo_empty;
    wire start_contract_ready = start_contract_local_ok &&
        pipeline_start_ready && pipeline_clear_ready &&
        pipeline_idle_quiescent;
    wire continuous_clear_safe = !active_campaign_enable_q ||
        result_fifo_empty || control_fault_q || pipeline_fault_latched_q ||
        pop_reject_sticky_q;
    wire clear_contract_local_ok =
        !clear_cmd_active && !start_pulse_q && !pipeline_start_pending_q &&
        (!result_pending_q || (active_batch2 && done_latched_q)) &&
        continuous_clear_safe &&
        (outstanding_bursts_q == 0) && hp_r_fifo_empty;
    wire clear_contract_ready = clear_contract_local_ok &&
        pipeline_clear_ready && pipeline_idle_quiescent;
    wire control_write = write_fire && (write_addr == REG_CONTROL) &&
        write_strb[0];
    wire control_reserved_bits = |write_data[7:3] ||
        (write_strb[1] && (|write_data[15:8])) ||
        (write_strb[2] && (|write_data[23:16])) ||
        (write_strb[3] && (|write_data[31:24]));
    wire control_command_valid = (write_data[2:0] == 3'b000) ||
        (write_data[2:0] == 3'b001) ||
        (write_data[2:0] == 3'b010) ||
        (write_data[2:0] == 3'b100);
    wire clear_cmd_capture = control_write && !control_reserved_bits &&
        control_command_valid &&
        ((write_data[2:0] == 3'b010) ||
         (write_data[2:0] == 3'b100));
    wire [31:0] image_base_write_value =
        merge_wstrb(image_base_q, write_data, write_strb);
    wire runtime_prog_local_ok =
        !result_pending_q && !done_latched_q &&
        (outstanding_bursts_q == 0) && hp_r_fifo_empty &&
        !start_pulse_q && !pipeline_start_pending_q && !clear_cmd_active;
    wire runtime_programming_idle = runtime_prog_local_ok &&
        pipeline_idle_quiescent;
    wire [31:0] f23_mask_write_value =
        merge_wstrb({26'd0, f23_layer_enable_q}, write_data, write_strb);
    wire f23_mask_data_ok =
        !(|f23_mask_write_value[31:6]);
    wire f23_mask_write_valid = runtime_programming_idle && f23_mask_data_ok;
    wire [31:0] tf_support_scope_write_value =
        merge_wstrb({31'd0, tf_support_full_positions_q}, write_data, write_strb);
    wire tf_support_scope_data_ok =
        !(|tf_support_scope_write_value[31:1]);
    wire tf_support_scope_write_valid = runtime_programming_idle &&
        tf_support_scope_data_ok;
    wire [31:0] wino_abl_ctrl_write_value =
        merge_wstrb({28'd0, wino_abl_ctrl_q}, write_data, write_strb);
    wire wino_abl_ctrl_data_ok = !(|wino_abl_ctrl_write_value[31:4]);
    wire wino_abl_ctrl_write_valid = runtime_programming_idle && wino_abl_ctrl_data_ok;
    wire [31:0] stream_config_programmed_value =
        {stream_total_images_q, 15'd0, stream_ring_enable_q};
    wire [31:0] stream_config_write_value =
        merge_wstrb(stream_config_programmed_value, write_data, write_strb);
    wire stream_config_data_ok =
        !(|stream_config_write_value[15:1]) &&
        (!stream_config_write_value[0] ||
         ((stream_config_write_value[31:16] != 16'd0) &&
          (stream_config_write_value[31:16] != 16'hffff)));
    wire stream_config_write_valid = runtime_programming_idle &&
        stream_config_data_ok;
    wire stream_write_seq_write_valid = (write_strb == 4'hf);
    wire [15:0] effective_programmed_campaign_count =
        (campaign_enable_q && stream_ring_enable_q) ?
        stream_total_images_q : {8'd0, campaign_image_count_q};
    wire result_sel_local_ok =
        (!result_pending_q || done_latched_q) &&
        (outstanding_bursts_q == 0) && hp_r_fifo_empty &&
        !start_pulse_q && !pipeline_start_pending_q && !clear_cmd_active;
    wire result_selection_idle = result_sel_local_ok &&
        pipeline_idle_quiescent;
    wire image_base_data_ok =
        (image_base_write_value[5:0] == 6'd0) &&
        (image_base_write_value >= IMAGE_BASE_MIN) &&
        (image_base_write_value <= IMAGE_BASE_MAX);
    wire image_base_write_valid = runtime_programming_idle && image_base_data_ok;
    wire [31:0] image_base1_write_value =
        merge_wstrb(image_base1_q, write_data, write_strb);
    wire image_base1_data_ok =
        (image_base1_write_value[5:0] == 6'd0) &&
        (image_base1_write_value >= IMAGE_BASE_MIN) &&
        (image_base1_write_value <= IMAGE_BASE_MAX);
    wire image_base1_write_valid = runtime_programming_idle && image_base1_data_ok;
    wire [31:0] batch_config_write_value =
        merge_wstrb(32'h0000_0003, write_data, write_strb);
    wire batch_config_data_ok =
        (batch_config_write_value == 32'h0000_0003);
    wire batch_config_write_valid = runtime_programming_idle && batch_config_data_ok;
    wire [31:0] result_context_select_write_value =
        merge_wstrb({31'd0, result_context_select_q}, write_data,
                    write_strb);
    wire result_ctx_sel_write_data_ok =
        !active_campaign_enable_q &&
        !(|result_context_select_write_value[31:1]);
    wire result_context_select_write_valid = result_selection_idle &&
        result_ctx_sel_write_data_ok;
    wire [31:0] campaign_config_programmed_value =
        {16'd0, campaign_image_count_q, 7'd0, campaign_enable_q};
    wire [31:0] campaign_config_write_value =
        merge_wstrb(campaign_config_programmed_value, write_data, write_strb);
    wire campaign_config_data_ok =
        !(|campaign_config_write_value[31:16]) &&
        !(|campaign_config_write_value[7:1]) &&
        (((campaign_config_write_value[0] == 1'b0) &&
          (campaign_config_write_value[15:8] == 8'd2)) ||
         ((campaign_config_write_value[0] == 1'b1) &&
          (campaign_config_write_value[15:8] != 8'd0) &&
          (campaign_config_write_value[15:8] <=
           V8_MAX_CAMPAIGN_IMAGES)));
    wire campaign_config_write_valid = runtime_programming_idle &&
        campaign_config_data_ok;
    wire [31:0] image_stride_write_value =
        merge_wstrb(image_stride_q, write_data, write_strb);
    wire image_stride_data_ok =
        (image_stride_write_value[5:0] == 6'd0);
    wire image_stride_write_valid = runtime_programming_idle &&
        image_stride_data_ok;
    wire [31:0] campaign_last_image_base_write_value =
        merge_wstrb(campaign_last_image_base_q, write_data, write_strb);
    wire campaign_last_image_base_data_ok =
        (campaign_last_image_base_write_value[5:0] == 6'd0) &&
        (campaign_last_image_base_write_value >= IMAGE_BASE_MIN) &&
        (campaign_last_image_base_write_value <= IMAGE_BASE_MAX);
    wire campaign_last_image_base_write_valid = runtime_programming_idle &&
        campaign_last_image_base_data_ok;
    wire result_pop_write = write_fire &&
        (write_addr == REG_V8_RESULT_POP);
    wire result_pop_format_valid = active_campaign_enable_q &&
        (write_strb == 4'hf) && write_data[0] &&
        !(|write_data[7:1]) && !(|write_data[31:24]);
    wire slot0_pop_identity_c =
        (write_data[15:8] == result_generation0_q) &&
        (write_data[23:16] == result_image_index0_q[7:0]);
    wire slot1_pop_identity_c =
        (write_data[15:8] == result_generation1_q) &&
        (write_data[23:16] == result_image_index1_q[7:0]);
    wire slot0_head_integrity_c = top5_valid_mask_q[0] &&
        (result_generation0_q == active_generation_q) &&
        (result_nonce0_q == active_nonce_q) &&
        (result_image_index0_q == popped_results_q) &&
        (result_physical_context0_q == result_image_index0_q[0]) &&
        (result_tag0_q == (result_image_index0_q[0] ? 4'd11 : 4'd6));
    wire slot1_head_integrity_c = top5_valid_mask_q[1] &&
        (result_generation1_q == active_generation_q) &&
        (result_nonce1_q == active_nonce_q) &&
        (result_image_index1_q == popped_results_q) &&
        (result_physical_context1_q == result_image_index1_q[0]) &&
        (result_tag1_q == (result_image_index1_q[0] ? 4'd11 : 4'd6));
    wire result_pop_identity_valid = result_fifo_rd_ptr_q ?
        slot1_pop_identity_c : slot0_pop_identity_c;
    wire result_fifo_head_integrity_valid = !result_fifo_empty &&
        (result_fifo_rd_ptr_q ?
         slot1_head_integrity_c : slot0_head_integrity_c);
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    wire result_pop_identity_valid_ref =
        (write_data[15:8] == selected_result_generation) &&
        (write_data[23:16] == selected_result_image_index[7:0]);
    wire result_fifo_head_integrity_valid_ref = selected_result_valid &&
        (selected_result_generation == active_generation_q) &&
        (selected_result_nonce == active_nonce_q) &&
        (selected_result_image_index ==
         (accepted_results_q - {14'd0, result_fifo_count_q})) &&
        (selected_result_physical_context ==
         selected_result_image_index[0]) &&
        (selected_result_tag ==
         (selected_result_image_index[0] ? 4'd11 : 4'd6));
    always_ff @(posedge clk) if (rst_n && active_campaign_enable_q) begin
        if (popped_results_q !==
            (accepted_results_q - {14'd0, result_fifo_count_q}))
            $fatal(1, "TOP_POPPED_RESULTS_DRIFT");
        if ((result_pop_identity_valid !== result_pop_identity_valid_ref) ||
            (result_fifo_head_integrity_valid !==
             result_fifo_head_integrity_valid_ref))
            $fatal(1, "TOP_POP_HEAD_INTEGRITY_FACTOR_MISMATCH");
    end
    // synthesis translate_on
`endif
    wire result_fifo_pop_fire = result_pop_write &&
        result_pop_format_valid && !result_fifo_empty &&
        result_pop_identity_valid && result_fifo_head_integrity_valid &&
        !control_fault_q &&
        !pipeline_fault_latched_q;
    wire pipeline_result_write_slot = active_campaign_enable_q ?
        result_fifo_wr_ptr_q : result_stage_context_ordinal_q;
    wire pipeline_result_input_fire = pipeline_result_valid &&
        pipeline_result_ready;
    // The registered shell commit boundary deliberately excludes the raw
    // pipeline fault.  Raw fault is an immediate combinational visibility and
    // backpressure mask below; the existing sticky latch arbitrates every
    // sequential result/control update on the following edge.  Keeping these
    // two roles separate prevents the shared owner/fault tree from becoming
    // the CE of the shell's wide result and control banks.
    wire result_stage_commit_ready;
    // Downstream authentication consumes the registered token.  A full stage
    // can retire and be replaced by a new raw token on the same clock.
    wire pipeline_result_fire = result_stage_valid_q &&
        result_stage_commit_ready;
    wire batch_result_payload_valid = result_stage_top1_valid_q &&
        result_stage_top5_valid_q &&
        (result_stage_top1_index_q ==
         result_stage_top5_indices_q[0 +: 10]) &&
        (result_stage_top1_logit_q6_q ==
         result_stage_top5_logits_q[0 +: 32]);
    wire batch_result_ordinal_valid =
        active_campaign_enable_q ?
        ((result_stage_image_index_q == accepted_results_q) &&
         (result_stage_image_index_q < active_campaign_image_count_q) &&
         (result_stage_context_ordinal_q ==
          result_stage_image_index_q[0]) &&
         (result_stage_physical_context_q ==
          result_stage_image_index_q[0])) :
        (((top5_valid_mask_q == 2'b00) &&
          !result_stage_context_ordinal_q) ||
         ((top5_valid_mask_q == 2'b01) &&
          result_stage_context_ordinal_q));
    wire batch_result_tag_valid =
        active_campaign_enable_q ?
        (result_stage_tag_q ==
         (result_stage_image_index_q[0] ? 4'd11 : 4'd6)) :
        ((!result_stage_context_ordinal_q &&
          (result_stage_tag_q == 4'd6)) ||
         (result_stage_context_ordinal_q &&
          (result_stage_tag_q == 4'd11)));
    wire batch_result_accept_valid =
        (result_stage_generation_q == active_generation_q) &&
        batch_result_ordinal_valid && batch_result_tag_valid &&
        batch_result_payload_valid &&
        (!active_campaign_enable_q ||
         (result_stage_campaign_continuous_q &&
          (result_stage_campaign_image_count_q ==
           active_campaign_image_count_q) &&
          (result_stage_batch_results_emitted_q == accepted_results_q)));
    wire batch_terminal_accounting_valid =
        active_campaign_enable_q ?
        (pipeline_campaign_continuous_mode &&
         pipeline_campaign_compute_done &&
         (pipeline_campaign_active_image_count ==
          active_campaign_image_count_q) &&
         (accepted_results_q == active_campaign_image_count_q) &&
         (pipeline_logical_retires_full == expected_logical_retires_q) &&
         (pipeline_p4_launches_full == expected_p4_q) &&
         (pipeline_p4_completions_full == expected_p4_q) &&
         (pipeline_physical_load_launches_full ==
          active_campaign_image_count_q) &&
         (pipeline_physical_load_completions_full ==
          active_campaign_image_count_q) &&
         (pipeline_batch_results_emitted_full ==
          active_campaign_image_count_q) &&
         (pipeline_physical_command_launches_full ==
          expected_physical_commands_q) &&
         (pipeline_physical_command_completions_full ==
          expected_physical_commands_q) &&
         (pipeline_campaign_result_fifo_level == 2'd0)) :
        ((top5_valid_mask_q == 2'b11) &&
         (pipeline_logical_retires == 9'd168) &&
         (pipeline_p4_launches == 3'd6) &&
         (pipeline_physical_load_launches == 4'd2) &&
         (pipeline_physical_load_completions == 4'd2) &&
         (pipeline_batch_results_emitted == 2'd2) &&
         (pipeline_p4_completions == pipeline_p4_launches) &&
         (pipeline_physical_command_launches == 4'd10) &&
          (pipeline_physical_command_launches ==
           pipeline_physical_command_completions));
    wire batch_terminal_cert_capture =
        !clear_status_pulse_q && !start_pulse_q &&
        pipeline_result_phase && result_pending_q &&
        completion_armed_q && !write_fire &&
        !result_stage_valid_q &&
        !batch_terminal_accounting_cert_valid_q;
    // Combinational mirror of every new fail-stop shell/control fault.  It is
    // used only to invalidate a previously completed certificate on the same
    // edge that the new fault is latched; otherwise done and fault would both
    // be externally visible for one cycle and the simulation invariant would
    // report a false contradiction.
    wire result_certificate_fault_event = !clear_status_pulse_q &&
        active_batch2 && pipeline_result_fire && !control_fault_q &&
        !pipeline_fault_latched_q &&
        !batch_result_accept_valid;
    wire control_command_fault_event =
        (control_write && !control_fault_q &&
         (control_reserved_bits || !control_command_valid ||
          ((write_data[2:0] == 3'b001) && !start_contract_ready))) ||
        (clear_cmd_reject && !control_fault_q);
    wire runtime_prog_reg_targeted =
        (write_addr == REG_RUN_NONCE) ||
        (write_addr == REG_IMAGE_BASE) ||
        (write_addr == REG_IMAGE_BASE1) ||
        (write_addr == REG_BATCH_CONFIG) ||
        (write_addr == REG_V8_CAMPAIGN_CONFIG) ||
        (write_addr == REG_V8_IMAGE_STRIDE) ||
        (write_addr == REG_V8_LAST_IMAGE_BASE);
    wire runtime_prog_reg_data_invalid =
        ((write_addr == REG_IMAGE_BASE) &&
         !((image_base_write_value[5:0] == 6'd0) &&
           (image_base_write_value >= IMAGE_BASE_MIN) &&
           (image_base_write_value <= IMAGE_BASE_MAX))) ||
        ((write_addr == REG_IMAGE_BASE1) &&
         !((image_base1_write_value[5:0] == 6'd0) &&
           (image_base1_write_value >= IMAGE_BASE_MIN) &&
           (image_base1_write_value <= IMAGE_BASE_MAX))) ||
        ((write_addr == REG_BATCH_CONFIG) &&
         !(batch_config_write_value == 32'h0000_0003)) ||
        ((write_addr == REG_V8_CAMPAIGN_CONFIG) &&
         !(!(|campaign_config_write_value[31:16]) &&
           !(|campaign_config_write_value[7:1]) &&
           (((campaign_config_write_value[0] == 1'b0) &&
             (campaign_config_write_value[15:8] == 8'd2)) ||
            ((campaign_config_write_value[0] == 1'b1) &&
             (campaign_config_write_value[15:8] != 8'd0) &&
             (campaign_config_write_value[15:8] <=
              V8_MAX_CAMPAIGN_IMAGES))))) ||
        ((write_addr == REG_V8_IMAGE_STRIDE) &&
         !(image_stride_write_value[5:0] == 6'd0)) ||
        ((write_addr == REG_V8_LAST_IMAGE_BASE) &&
         !((campaign_last_image_base_write_value[5:0] == 6'd0) &&
           (campaign_last_image_base_write_value >= IMAGE_BASE_MIN) &&
           (campaign_last_image_base_write_value <= IMAGE_BASE_MAX)));
    wire result_ctx_sel_reg_targeted =
        (write_addr == REG_RESULT_CONTEXT_SELECT) &&
        !active_campaign_enable_q;
    wire result_ctx_sel_data_invalid =
        (|result_context_select_write_value[31:1]);
    wire programming_write_bad_data_event =
        write_fire && !control_fault_q &&
        ((runtime_prog_reg_targeted &&
          (!runtime_prog_local_ok || runtime_prog_reg_data_invalid)) ||
         (result_ctx_sel_reg_targeted &&
          (!result_sel_local_ok || result_ctx_sel_data_invalid)));
    wire programming_write_busy_check_targeted =
        write_fire && !control_fault_q &&
        (runtime_prog_reg_targeted || result_ctx_sel_reg_targeted);
    wire programming_write_fault_event =
        programming_write_bad_data_event ||
        (programming_write_busy_check_targeted &&
         !pipeline_idle_quiescent);
    logic [15:0] programming_write_fault_code_c;
    always_comb begin
        unique case (write_addr)
            REG_RUN_NONCE:             programming_write_fault_code_c = 16'h0013;
            REG_IMAGE_BASE:            programming_write_fault_code_c = 16'h0014;
            REG_IMAGE_BASE1:           programming_write_fault_code_c = 16'h0018;
            REG_BATCH_CONFIG:          programming_write_fault_code_c = 16'h0017;
            REG_RESULT_CONTEXT_SELECT: programming_write_fault_code_c = 16'h0019;
            REG_V8_CAMPAIGN_CONFIG:    programming_write_fault_code_c = 16'h0020;
            REG_V8_IMAGE_STRIDE:       programming_write_fault_code_c = 16'h0021;
            default:                   programming_write_fault_code_c = 16'h0022;
        endcase
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    wire programming_write_fault_event_ref = write_fire && !control_fault_q &&
        (((write_addr == REG_RUN_NONCE) && !runtime_programming_idle) ||
         ((write_addr == REG_IMAGE_BASE) && !image_base_write_valid) ||
         ((write_addr == REG_IMAGE_BASE1) && !image_base1_write_valid) ||
         ((write_addr == REG_BATCH_CONFIG) && !batch_config_write_valid) ||
         ((write_addr == REG_RESULT_CONTEXT_SELECT) &&
          !active_campaign_enable_q &&
          !result_context_select_write_valid) ||
         ((write_addr == REG_V8_CAMPAIGN_CONFIG) &&
          !campaign_config_write_valid) ||
         ((write_addr == REG_V8_IMAGE_STRIDE) &&
          !image_stride_write_valid) ||
         ((write_addr == REG_V8_LAST_IMAGE_BASE) &&
          !campaign_last_image_base_write_valid));
    always_ff @(posedge clk) if (rst_n && (programming_write_fault_event !== programming_write_fault_event_ref))
        $fatal(1, "TOP_PROGRAMMING_WRITE_FAULT_FACTOR_MISMATCH");
    // synthesis translate_on
`endif
    wire ctrl_wr_bad_cmd_c = control_write && !control_fault_q &&
        (control_reserved_bits || !control_command_valid);
    wire ctrl_wr_start_cmd_c = control_write && !control_fault_q &&
        !control_reserved_bits && control_command_valid &&
        (write_data[2:0] == 3'b001);
    wire ctrl_wr_start_local_fail_c = ctrl_wr_start_cmd_c &&
        !(start_contract_local_ok && pipeline_start_ready &&
          pipeline_clear_ready);
    wire clear_reject_fault_event_c = clear_cmd_reject && !control_fault_q;
    wire fault_busy_check_targeted_c = ctrl_wr_start_cmd_c ||
        programming_write_busy_check_targeted;
    wire shell_control_fault_local_c = result_certificate_fault_event ||
        ctrl_wr_bad_cmd_c || ctrl_wr_start_local_fail_c ||
        clear_reject_fault_event_c || programming_write_bad_data_event;
    wire shell_control_fault_event = shell_control_fault_local_c ||
        (fault_busy_check_targeted_c && !pipeline_idle_quiescent);
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n &&
        (shell_control_fault_event !==
         (result_certificate_fault_event || control_command_fault_event ||
          programming_write_fault_event)))
        $fatal(1, "TOP_SHELL_CONTROL_FAULT_FACTOR_MISMATCH");
    // synthesis translate_on
`endif
    // A shell/control certificate fault is already terminal for this run, but
    // must not strand the production pipeline behind its own result FIFO.
    // Drain and discard subsequent continuous tokens until P_RESULT; the
    // capture block is gated by !control_fault_q, so the authenticated board
    // ring remains intact for diagnosis.  A child/pipeline fault stays
    // fail-stop because its datapath can no longer be trusted to make progress.
    wire continuous_control_fault_drain = active_campaign_enable_q &&
        control_fault_q && !pipeline_fault_latched_q;
    assign result_stage_commit_ready = core_rst_n && !clear_cmd_active &&
        !write_fire && !pipeline_fault_latched_q &&
        (continuous_control_fault_drain ||
         (!control_fault_q &&
          (!active_batch2 ||
           (active_campaign_enable_q ? !result_fifo_full :
                                   (top5_valid_mask_q != 2'b11)))));
    // Raw pipeline fault is intentionally confined to combinational
    // fail-stop visibility.  All sequential state below consumes only the
    // sticky pipeline_fault_latched_q boundary (apart from the latch itself).
    wire pipeline_fault_active = pipeline_fault ||
                                 pipeline_fault_latched_q;
    wire shell_done_visible = done_latched_q && !pipeline_fault_active;
    wire shell_top5_visible = top5_latched_valid_q &&
                              !pipeline_fault_active;
    wire selected_result_public_valid = selected_result_valid &&
                                        !pipeline_fault_active;
    wire [1:0] public_top5_valid_mask = pipeline_fault_active ?
                                        2'b00 : top5_valid_mask_q;

    assign core_rst_n = rst_n && !soft_reset_pulse_q;
    assign s_axi_awready = rst_n && !clear_cmd_active &&
        !s_axi_bvalid && !axi_aw_pending_q;
    assign s_axi_wready = rst_n && !clear_cmd_active &&
        !s_axi_bvalid && !axi_w_pending_q;
    assign s_axi_bresp = f23_write_error_q ? 2'b10 : 2'b00;
    // Stall only the first raw-fault capture cycle.  On the following cycle
    // the sticky latch is authoritative and diagnostic reads resume normally.
    assign s_axi_arready = rst_n && !clear_cmd_active && !s_axi_rvalid &&
                           (!pipeline_fault || pipeline_fault_latched_q);
    assign s_axi_rresp = 2'b00;
    // A coincident AXI-Lite write is a one-cycle coherency/backpressure point:
    // write-generated faults are resolved before a result token enters or
    // leaves the registered relay.  Raw pipeline fault has combinational
    // fail-stop priority on the public pipeline handshake; the private relay
    // and all shell state still use the sticky fault boundary below so this
    // one-bit safety mask does not become the CE of the wide result banks.
    assign pipeline_result_ready = result_stage_commit_ready &&
                                   !pipeline_fault;

    assign m_axi_awaddr = 32'd0;
    assign m_axi_awlen = 8'd0;
    assign m_axi_awsize = 3'd3;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awvalid = 1'b0;
    assign m_axi_wdata = 64'd0;
    assign m_axi_wstrb = 8'd0;
    assign m_axi_wlast = 1'b1;
    assign m_axi_wvalid = 1'b0;
    assign m_axi_bready = 1'b1;

    // Do not accept an unsolicited response while no read burst is live.
    // outstanding_bursts_q is local registered state, so this still keeps
    // the PS7 ready pin independent of the deep pipeline ready tree.
    assign m_axi_rready = core_rst_n && !clear_cmd_active &&
        !hp_r_fifo_full &&
        (outstanding_bursts_q != 0);
    assign pipeline_m_axi_rvalid = hp_r_nonempty_q;
    assign hp_r_rd_ptr_q = hp_r_rd_ptr_meta_q;
    generate
        for (genvar hp_r_byte = 0; hp_r_byte < 8;
             hp_r_byte = hp_r_byte + 1) begin : g_hp_r_byte_mux
            assign pipeline_m_axi_rdata[hp_r_byte*8 +: 8] =
                hp_rdata_q[hp_r_rd_ptr_data_q[hp_r_byte]][
                    hp_r_byte*8 +: 8];
        end
    endgenerate
    assign pipeline_m_axi_rresp = hp_rresp_q[hp_r_rd_ptr_meta_q];
    assign pipeline_m_axi_rlast = hp_rlast_q[hp_r_rd_ptr_meta_q];

    // Registered-credit response FIFO.  A full FIFO deliberately deasserts
    // HP0 RREADY for one cycle even if its head is consumed in that cycle;
    // this keeps every external ready path independent of deep PL control.
    always_ff @(posedge clk) begin
        if (!core_rst_n) begin
            hp_r_wr_ptr_q <= 1'b0;
            for (integer hp_r_byte = 0; hp_r_byte < 8;
                 hp_r_byte = hp_r_byte + 1)
                hp_r_rd_ptr_data_q[hp_r_byte] <= 1'b0;
            hp_r_rd_ptr_meta_q <= 1'b0;
            hp_r_count_q <= 2'd0;
            hp_r_nonempty_q <= 1'b0;
            hp_rdata_q[0] <= 64'd0;
            hp_rdata_q[1] <= 64'd0;
            hp_rresp_q[0] <= 2'b00;
            hp_rresp_q[1] <= 2'b00;
            hp_rlast_q[0] <= 1'b0;
            hp_rlast_q[1] <= 1'b0;
        end else begin
            if (hp_r_push) begin
                hp_rdata_q[hp_r_wr_ptr_q] <= m_axi_rdata;
                hp_rresp_q[hp_r_wr_ptr_q] <= m_axi_rresp;
                hp_rlast_q[hp_r_wr_ptr_q] <= m_axi_rlast;
                hp_r_wr_ptr_q <= ~hp_r_wr_ptr_q;
            end
            if (hp_r_pop) begin
                for (integer hp_r_byte = 0; hp_r_byte < 8;
                     hp_r_byte = hp_r_byte + 1)
                    hp_r_rd_ptr_data_q[hp_r_byte] <=
                        ~hp_r_rd_ptr_data_q[hp_r_byte];
                hp_r_rd_ptr_meta_q <= ~hp_r_rd_ptr_meta_q;
            end
            unique case ({hp_r_push, hp_r_pop})
                2'b10: begin
                    hp_r_count_q <= hp_r_count_q + 2'd1;
                    hp_r_nonempty_q <= 1'b1;
                end
                2'b01: begin
                    hp_r_count_q <= hp_r_count_q - 2'd1;
                    hp_r_nonempty_q <= (hp_r_count_q != 2'd1);
                end
                default: begin end
            endcase
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    always_ff @(posedge clk) if (core_rst_n && (hp_r_nonempty_q !== (hp_r_count_q != 2'd0)))
        $fatal(1, "TOP_HP_R_NONEMPTY_DRIFT");
    // synthesis translate_on
`endif

    always_comb begin
        selected_result_slot = active_campaign_enable_q ?
            result_fifo_rd_ptr_q : result_context_select_q;
        selected_top1_index = selected_result_slot ?
            top5_ctx1_index0_q : top5_index0_q;
        selected_top1_logit = selected_result_slot ?
            top5_ctx1_logit0_q : top5_logit0_q;
        selected_result_generation = selected_result_slot ?
            result_generation1_q : result_generation0_q;
        selected_result_tag = selected_result_slot ?
            result_tag1_q : result_tag0_q;
        selected_result_image_index = selected_result_slot ?
            result_image_index1_q : result_image_index0_q;
        selected_result_physical_context = selected_result_slot ?
            result_physical_context1_q : result_physical_context0_q;
        selected_result_nonce = selected_result_slot ?
            result_nonce1_q : result_nonce0_q;
        selected_result_retire_cycles = selected_result_slot ?
            result_retire_cycles1_q : result_retire_cycles0_q;
        selected_result_valid = top5_valid_mask_q[selected_result_slot] &&
            (!active_campaign_enable_q || !result_fifo_empty);
        selected_top5_index = 10'd0;
        selected_top5_logit = 32'sd0;
        if (!selected_result_slot) begin
            unique case (top5_select_q)
                3'd0: begin selected_top5_index = top5_index0_q;
                            selected_top5_logit = top5_logit0_q; end
                3'd1: begin selected_top5_index = top5_index1_q;
                            selected_top5_logit = top5_logit1_q; end
                3'd2: begin selected_top5_index = top5_index2_q;
                            selected_top5_logit = top5_logit2_q; end
                3'd3: begin selected_top5_index = top5_index3_q;
                            selected_top5_logit = top5_logit3_q; end
                3'd4: begin selected_top5_index = top5_index4_q;
                            selected_top5_logit = top5_logit4_q; end
                default: begin end
            endcase
        end else begin
            unique case (top5_select_q)
                3'd0: begin selected_top5_index = top5_ctx1_index0_q;
                            selected_top5_logit = top5_ctx1_logit0_q; end
                3'd1: begin selected_top5_index = top5_ctx1_index1_q;
                            selected_top5_logit = top5_ctx1_logit1_q; end
                3'd2: begin selected_top5_index = top5_ctx1_index2_q;
                            selected_top5_logit = top5_ctx1_logit2_q; end
                3'd3: begin selected_top5_index = top5_ctx1_index3_q;
                            selected_top5_logit = top5_ctx1_logit3_q; end
                3'd4: begin selected_top5_index = top5_ctx1_index4_q;
                            selected_top5_logit = top5_ctx1_logit4_q; end
                default: begin end
            endcase
        end
    end

    logic [31:0] status_word;
    logic [31:0] fault_code_word;
    logic [63:0] fault_addr_word;
    logic [31:0] v8_campaign_status_word;
    logic [31:0] v8_result_head_word;
    // AXI-Lite readback uses the sticky fault boundary.  A read request is
    // held off for the single raw-fault capture cycle below, so this copy has
    // the same public fail-stop semantics without placing the live pipeline
    // fault tree on all 32 s_axi_rdata D inputs.
    logic [31:0] status_readback_word;
    logic [31:0] fault_code_readback_word;
    logic [63:0] fault_addr_readback_word;
    logic [31:0] v8_campaign_status_readback_word;
    logic [31:0] v8_result_head_readback_word;
    logic selected_result_readback_valid;
    logic shell_done_readback_visible;
    logic shell_top5_readback_visible;
    logic [1:0] public_top5_readback_mask;
    always_comb begin
        status_word = 32'd0;
        status_word[0] = start_contract_ready;
        status_word[1] = pipeline_busy;
        status_word[2] = shell_done_visible;
        status_word[3] = control_fault_q || pipeline_fault_active ||
                         pop_reject_sticky_q;
        status_word[4] = pipeline_weights_loaded;
        status_word[5] = (outstanding_bursts_q != 0);
        status_word[6] = shell_top5_visible;
        status_word[7] = (image_base_q[5:0] == 6'd0);
        status_word[11:8] = pipeline_phase;
        status_word[12] = core_rst_n;
        status_word[13] = shell_done_visible &&
                          (pipeline_done_nonce == active_nonce_q);
        status_word[14] = selected_result_public_valid &&
                          shell_top5_visible;
        status_word[15] = 1'b1; // physical DDR interface is read-only
        status_word[16] = active_batch2;
        status_word[17] = 1'b1;
        status_word[19:18] = public_top5_valid_mask;
        status_word[20] = pipeline_quiescent;
        status_word[21] = !pipeline_fault_active &&
            (active_campaign_enable_q ?
            (pipeline_logical_retires_full == expected_logical_retires_q) :
            (logical_retires_q == 9'd168));
        status_word[22] = !pipeline_fault_active && active_batch2 &&
            (active_campaign_enable_q ?
             (pipeline_p4_launches_full == expected_p4_q) :
             (p4_launches_q == 3'd6));
        status_word[23] = !pipeline_fault_active && active_batch2 &&
            (active_campaign_enable_q ?
             (accepted_results_q == active_campaign_image_count_q) :
             (top5_valid_mask_q == 2'b11));

        v8_campaign_status_word = 32'd0;
        v8_campaign_status_word[0] = active_campaign_enable_q;
        v8_campaign_status_word[1] = pipeline_campaign_compute_done &&
                                     !pipeline_fault_active;
        v8_campaign_status_word[2] = pipeline_busy;
        v8_campaign_status_word[3] = shell_done_visible;
        v8_campaign_status_word[4] = control_fault_q ||
                                     pipeline_fault_active ||
                                     pop_reject_sticky_q;
        v8_campaign_status_word[5] = active_campaign_enable_q &&
                                     !result_fifo_empty &&
                                     !pipeline_fault_active;
        v8_campaign_status_word[6] = active_campaign_enable_q &&
                                     result_fifo_full &&
                                     !pipeline_fault_active;
        v8_campaign_status_word[7] = pipeline_quiescent;
        v8_campaign_status_word[9:8] =
            (active_campaign_enable_q && !pipeline_fault_active) ?
            result_fifo_count_q : 2'd0;
        v8_campaign_status_word[11:10] =
            pipeline_campaign_result_fifo_level;
        v8_campaign_status_word[12] = start_contract_ready;
        v8_campaign_status_word[13] = campaign_enable_q;
        v8_campaign_status_word[14] = active_stream_ring_enable_q;
        v8_campaign_status_word[23:16] =
            (|active_campaign_image_count_q[15:8]) ? 8'hff :
            active_campaign_image_count_q[7:0];
        v8_campaign_status_word[31:24] =
            pipeline_batch_results_emitted_full[7:0];

        v8_result_head_word = 32'd0;
        if (active_campaign_enable_q && !result_fifo_empty &&
            !pipeline_fault_active) begin
            v8_result_head_word[0] = 1'b1;
            v8_result_head_word[4:1] = selected_result_tag;
            v8_result_head_word[5] = selected_result_physical_context;
            v8_result_head_word[15:8] = selected_result_generation;
            v8_result_head_word[23:16] = selected_result_image_index[7:0];
        end

        fault_code_word = 32'd0;
        fault_addr_word = 64'd0;
        if (control_fault_q) begin
            fault_code_word = {16'h0001, control_fault_code_q};
        end else if (pipeline_fault_active) begin
            fault_code_word = pipeline_fault_latched_q ?
                pipeline_fault_code_q :
                ((pipeline_fault_code != 0) ?
                 {16'h0003, pipeline_fault_code} : 32'h0003_0001);
            fault_addr_word = pipeline_fault_latched_q ?
                pipeline_fault_addr_q : last_axi_addr_q;
        end else if (pop_reject_sticky_q) begin
            fault_code_word = {16'h0001, pop_reject_code_q};
        end
    end

    always_comb begin
        shell_done_readback_visible = done_latched_q &&
                                      !pipeline_fault_latched_q;
        shell_top5_readback_visible = top5_latched_valid_q &&
                                      !pipeline_fault_latched_q;
        selected_result_readback_valid = selected_result_valid &&
                                         !pipeline_fault_latched_q;
        public_top5_readback_mask = pipeline_fault_latched_q ?
                                    2'b00 : top5_valid_mask_q;

        status_readback_word = 32'd0;
        status_readback_word[0] = start_contract_ready;
        status_readback_word[1] = pipeline_busy;
        status_readback_word[2] = shell_done_readback_visible;
        status_readback_word[3] = control_fault_q ||
                                  pipeline_fault_latched_q ||
                                  pop_reject_sticky_q;
        status_readback_word[4] = pipeline_weights_loaded;
        status_readback_word[5] = (outstanding_bursts_q != 0);
        status_readback_word[6] = shell_top5_readback_visible;
        status_readback_word[7] = (image_base_q[5:0] == 6'd0);
        status_readback_word[11:8] = pipeline_phase;
        status_readback_word[12] = core_rst_n;
        status_readback_word[13] = shell_done_readback_visible &&
            (pipeline_done_nonce == active_nonce_q);
        status_readback_word[14] = selected_result_readback_valid &&
            shell_top5_readback_visible;
        status_readback_word[15] = 1'b1;
        status_readback_word[16] = active_batch2;
        status_readback_word[17] = 1'b1;
        status_readback_word[19:18] = public_top5_readback_mask;
        status_readback_word[20] = pipeline_quiescent;
        status_readback_word[21] = !pipeline_fault_latched_q &&
            (active_campaign_enable_q ?
             (pipeline_logical_retires_full ==
              expected_logical_retires_q) :
             (logical_retires_q == 9'd168));
        status_readback_word[22] = !pipeline_fault_latched_q &&
            active_batch2 &&
            (active_campaign_enable_q ?
             (pipeline_p4_launches_full == expected_p4_q) :
             (p4_launches_q == 3'd6));
        status_readback_word[23] = !pipeline_fault_latched_q &&
            active_batch2 &&
            (active_campaign_enable_q ?
             (accepted_results_q == active_campaign_image_count_q) :
             (top5_valid_mask_q == 2'b11));

        v8_campaign_status_readback_word = 32'd0;
        v8_campaign_status_readback_word[0] = active_campaign_enable_q;
        v8_campaign_status_readback_word[1] =
            pipeline_campaign_compute_done &&
            !pipeline_fault_latched_q;
        v8_campaign_status_readback_word[2] = pipeline_busy;
        v8_campaign_status_readback_word[3] =
            shell_done_readback_visible;
        v8_campaign_status_readback_word[4] = control_fault_q ||
            pipeline_fault_latched_q || pop_reject_sticky_q;
        v8_campaign_status_readback_word[5] =
            active_campaign_enable_q && !result_fifo_empty &&
            !pipeline_fault_latched_q;
        v8_campaign_status_readback_word[6] =
            active_campaign_enable_q && result_fifo_full &&
            !pipeline_fault_latched_q;
        v8_campaign_status_readback_word[7] = pipeline_quiescent;
        v8_campaign_status_readback_word[9:8] =
            (active_campaign_enable_q && !pipeline_fault_latched_q) ?
            result_fifo_count_q : 2'd0;
        v8_campaign_status_readback_word[11:10] =
            pipeline_campaign_result_fifo_level;
        v8_campaign_status_readback_word[12] = start_contract_ready;
        v8_campaign_status_readback_word[13] = campaign_enable_q;
        v8_campaign_status_readback_word[14] = active_stream_ring_enable_q;
        v8_campaign_status_readback_word[23:16] =
            (|active_campaign_image_count_q[15:8]) ? 8'hff :
            active_campaign_image_count_q[7:0];
        v8_campaign_status_readback_word[31:24] =
            pipeline_batch_results_emitted_full[7:0];

        v8_result_head_readback_word = 32'd0;
        if (active_campaign_enable_q && !result_fifo_empty &&
            !pipeline_fault_latched_q) begin
            v8_result_head_readback_word[0] = 1'b1;
            v8_result_head_readback_word[4:1] = selected_result_tag;
            v8_result_head_readback_word[5] =
                selected_result_physical_context;
            v8_result_head_readback_word[15:8] =
                selected_result_generation;
            v8_result_head_readback_word[23:16] =
                selected_result_image_index[7:0];
        end

        fault_code_readback_word = 32'd0;
        fault_addr_readback_word = 64'd0;
        if (control_fault_q) begin
            fault_code_readback_word = {16'h0001, control_fault_code_q};
        end else if (pipeline_fault_latched_q) begin
            fault_code_readback_word = pipeline_fault_code_q;
            fault_addr_readback_word = pipeline_fault_addr_q;
        end else if (pop_reject_sticky_q) begin
            fault_code_readback_word = {16'h0001, pop_reject_code_q};
        end
    end

    // AXI-Lite transport: AW and W may arrive in either order.  Responses
    // remain stable under BREADY/RREADY backpressure.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            axi_aw_pending_q <= 1'b0;
            axi_awaddr_q <= '0;
            axi_w_pending_q <= 1'b0;
            axi_wdata_q <= 32'd0;
            axi_wstrb_q <= 4'd0;
            s_axi_bvalid <= 1'b0;
            f23_write_error_q <= 1'b0;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata <= 32'd0;
        end else begin
            if (write_fire) begin
                axi_aw_pending_q <= 1'b0;
                axi_w_pending_q <= 1'b0;
                s_axi_bvalid <= 1'b1;
                f23_write_error_q <=
                    ((write_addr == REG_V8_F23_MASK) && !f23_mask_write_valid) ||
                    ((write_addr == REG_TF_SUPPORT_SCOPE) && !tf_support_scope_write_valid) ||
                    (write_addr == REG_TF_SUPPORT_ACTIVE_SCOPE) ||
                    ((write_addr == REG_V8_WINO_ABL_CTRL) && !wino_abl_ctrl_write_valid) ||
                    (write_addr == REG_V8_WINO_ABL_ACTIVE) ||
                    ((write_addr == REG_STREAM_CONFIG) && !stream_config_write_valid) ||
                    ((write_addr >= REG_WEIGHT_TF_WORDS) && (write_addr <= REG_WEIGHT_TABLE_ADDR) && !runtime_programming_idle) ||
                    ((write_addr == REG_STREAM_WRITE_SEQ) && !stream_write_seq_write_valid);
            end else begin
                if (axi_aw_fire) begin
                    axi_aw_pending_q <= 1'b1;
                    axi_awaddr_q <= s_axi_awaddr;
                end
                if (axi_w_fire) begin
                    axi_w_pending_q <= 1'b1;
                    axi_wdata_q <= s_axi_wdata;
                    axi_wstrb_q <= s_axi_wstrb;
                end
                if (s_axi_bvalid && s_axi_bready)
                    s_axi_bvalid <= 1'b0;
            end

            if (read_fire) begin
                s_axi_rvalid <= 1'b1;
                unique case (s_axi_araddr)
                    REG_CONTROL: s_axi_rdata <= 32'd0;
                    REG_STATUS: s_axi_rdata <= status_readback_word;
                    REG_VERSION: s_axi_rdata <= VERSION_VALUE;
                    REG_BUILD_ID: s_axi_rdata <= BUILD_ID;
                    REG_RUN_NONCE: s_axi_rdata <= run_nonce_q;
                    REG_DONE_NONCE: s_axi_rdata <= pipeline_done_nonce;
                    REG_CAPABILITIES: s_axi_rdata <= CAPABILITIES_VALUE;
                    REG_TOP1_INDEX: s_axi_rdata <=
                        selected_result_readback_valid ?
                        {22'd0, selected_top1_index} : 32'd0;
                    REG_TOP1_LOGIT: s_axi_rdata <=
                        selected_result_readback_valid ?
                        selected_top1_logit : 32'd0;
                    REG_TOP5_COUNT: s_axi_rdata <=
                        selected_result_readback_valid ? 32'd5 : 32'd0;
                    REG_TOP5_SELECT: s_axi_rdata <= {29'd0, top5_select_q};
                    REG_TOP5_INDEX: s_axi_rdata <=
                        selected_result_readback_valid ?
                        {22'd0, selected_top5_index} : 32'd0;
                    REG_TOP5_LOGIT: s_axi_rdata <=
                        selected_result_readback_valid ?
                        selected_top5_logit : 32'd0;
                    REG_IMAGE_BASE: s_axi_rdata <= image_base_q;
                    REG_FAULT_CODE: s_axi_rdata <=
                        fault_code_readback_word;
                    REG_TOTAL_CYCLES_LO: s_axi_rdata <= total_cycles_q[31:0];
                    REG_TOTAL_CYCLES_HI: s_axi_rdata <= total_cycles_q[63:32];
                    REG_PRELOAD_CYCLES_LO: s_axi_rdata <= preload_cycles_q[31:0];
                    REG_PRELOAD_CYCLES_HI: s_axi_rdata <= preload_cycles_q[63:32];
                    REG_CONV_CYCLES_LO: s_axi_rdata <= conv_cycles_q[31:0];
                    REG_CONV_CYCLES_HI: s_axi_rdata <= conv_cycles_q[63:32];
                    REG_HANDOFF_CYCLES_LO: s_axi_rdata <= handoff_cycles_q[31:0];
                    REG_HANDOFF_CYCLES_HI: s_axi_rdata <= handoff_cycles_q[63:32];
                    REG_TRANS_CYCLES_LO: s_axi_rdata <= transformer_cycles_q[31:0];
                    REG_TRANS_CYCLES_HI: s_axi_rdata <= transformer_cycles_q[63:32];
                    REG_OWNER_CYCLES_LO: s_axi_rdata <= owner_cycles_q[31:0];
                    REG_OWNER_CYCLES_HI: s_axi_rdata <= owner_cycles_q[63:32];
                    REG_AXI_WAIT_CYCLES_LO: s_axi_rdata <= axi_wait_cycles_q[31:0];
                    REG_AXI_WAIT_CYCLES_HI: s_axi_rdata <= axi_wait_cycles_q[63:32];
                    REG_FAULT_ADDR_LO: s_axi_rdata <=
                        fault_addr_readback_word[31:0];
                    REG_FAULT_ADDR_HI: s_axi_rdata <=
                        fault_addr_readback_word[63:32];
                    REG_PHASE: s_axi_rdata <= {28'd0, pipeline_phase};
                    REG_IMAGE_BYTES: s_axi_rdata <= IMAGE_BYTES;
                    REG_DDR_BYTES_LO: s_axi_rdata <= ddr_bytes_q[31:0];
                    REG_DDR_BYTES_HI: s_axi_rdata <= ddr_bytes_q[63:32];
                    REG_AXI_READ_BURSTS: s_axi_rdata <= axi_read_bursts_q;
                    REG_AXI_READ_BEATS: s_axi_rdata <= axi_read_beats_q;
                    REG_BATCH_CONFIG: s_axi_rdata <= 32'h0000_0003;
                    REG_IMAGE_BASE1: s_axi_rdata <= image_base1_q;
                    REG_RESULT_CONTEXT_SELECT: s_axi_rdata <=
                        {31'd0, active_campaign_enable_q ?
                         selected_result_physical_context :
                         result_context_select_q};
                    REG_BATCH_CAPS: s_axi_rdata <= BATCH_CAPS_VALUE;
                    REG_RESULT_VALID_MASK: s_axi_rdata <=
                        {30'd0, public_top5_readback_mask};
                    REG_ACTIVE_GENERATION: s_axi_rdata <=
                        {24'd0, active_generation_q};
                    REG_RESULT_GENERATION: s_axi_rdata <=
                        selected_result_readback_valid ?
                        {24'd0, selected_result_generation} : 32'd0;
                    REG_RESULT_IDENTITY: s_axi_rdata <=
                        selected_result_readback_valid ?
                        {26'd0, selected_result_physical_context,
                         selected_result_tag, 1'b1} : 32'd0;
                    REG_LOGICAL_RETIRES: s_axi_rdata <=
                        {23'd0, logical_retires_q};
                    REG_P4_LAUNCHES: s_axi_rdata <=
                        {29'd0, p4_launches_q};
                    REG_ACTIVE_BATCH_CONFIG: s_axi_rdata <= 32'h0000_0003;
                    REG_ACTIVE_IMAGE_BASE0: s_axi_rdata <=
                        active_image_base0_q;
                    REG_ACTIVE_IMAGE_BASE1: s_axi_rdata <=
                        active_image_base1_q;
                    REG_SCHEDULER_CYCLES_LO: s_axi_rdata <=
                        scheduler_cycles_q[31:0];
                    REG_SCHEDULER_CYCLES_HI: s_axi_rdata <=
                        scheduler_cycles_q[63:32];
                    REG_PHYSICAL_LOADS: s_axi_rdata <=
                        {24'd0, physical_load_completions_q,
                         physical_load_launches_q};
                    REG_PHYSICAL_COMMANDS: s_axi_rdata <=
                        {24'd0, physical_command_completions_q,
                         physical_command_launches_q};
                    REG_BATCH_ACCOUNTING: s_axi_rdata <=
                        {27'd0, batch_results_emitted_q,
                         p4_completions_q};
                    REG_V8_CAMPAIGN_CAPS: s_axi_rdata <=
                        V8_CAMPAIGN_CAPS_VALUE;
                    REG_V8_CAMPAIGN_CONFIG: s_axi_rdata <=
                        campaign_config_programmed_value;
                    REG_V8_IMAGE_STRIDE: s_axi_rdata <= image_stride_q;
                    REG_V8_LAST_IMAGE_BASE: s_axi_rdata <=
                        campaign_last_image_base_q;
                    REG_V8_CAMPAIGN_STATUS: s_axi_rdata <=
                        v8_campaign_status_readback_word;
                    REG_V8_RESULT_HEAD: s_axi_rdata <=
                        v8_result_head_readback_word;
                    REG_V8_RESULT_POP: s_axi_rdata <= 32'd0;
                    REG_V8_RESULT_NONCE: s_axi_rdata <=
                        (active_campaign_enable_q && !result_fifo_empty &&
                         !pipeline_fault_latched_q) ?
                        selected_result_nonce : 32'd0;
                    REG_V8_RESULT_CYCLES_LO: s_axi_rdata <=
                        (active_campaign_enable_q && !result_fifo_empty &&
                         !pipeline_fault_latched_q) ?
                        selected_result_retire_cycles[31:0] : 32'd0;
                    REG_V8_RESULT_CYCLES_HI: s_axi_rdata <=
                        (active_campaign_enable_q && !result_fifo_empty &&
                         !pipeline_fault_latched_q) ?
                        selected_result_retire_cycles[63:32] : 32'd0;
                    REG_V8_DIAG_CAPS: s_axi_rdata <= V8_DIAG_CAPS_VALUE;
                    REG_V8_HP0_RVALID_GAPS: s_axi_rdata <=
                        hp0_rvalid_gap_cycles_q;
                    REG_V8_HP0_RREADY_BP: s_axi_rdata <=
                        hp0_rready_backpressure_cycles_q;
                    REG_V8_RESULT_BP: s_axi_rdata <=
                        result_backpressure_cycles_q;
                    REG_V8_LOAN_ACTIVE: s_axi_rdata <=
                        loan_active_cycles_q;
                    REG_V8_LOAN_ENTRIES: s_axi_rdata <=
                        {24'd0, loan_entries_q};
                    REG_V8_PROFILE_MAGIC: s_axi_rdata <= 32'h5638_4447;
                    REG_V8_F23_MAGIC: s_axi_rdata <= 32'h4632_3301;
                    REG_V8_F23_MASK: s_axi_rdata <= {26'd0, f23_layer_enable_q};
                    REG_V8_F23_ACTIVE_MASK: s_axi_rdata <=
                        {26'd0, pipeline_start_f23_layer_enable_q};
                    REG_TF_SUPPORT_SCOPE: s_axi_rdata <= {31'd0, tf_support_full_positions_q};
                    REG_TF_SUPPORT_ACTIVE_SCOPE: s_axi_rdata <=
                        {31'd0, pipeline_start_tf_support_full_positions_q};
                    REG_V8_WINO_ABL_CTRL: s_axi_rdata <= {28'd0, wino_abl_ctrl_q};
                    REG_V8_WINO_ABL_ACTIVE: s_axi_rdata <= {28'd0, pipeline_start_wino_abl_ctrl_q};
                    REG_HP0_WINDOW_MAGIC: s_axi_rdata <= 32'h4850_4f01;
                    REG_HP0_WINDOW_DEPTH: s_axi_rdata <= HP0_MAX_OUTSTANDING_BURSTS;
                    REG_HP0_WINDOW_PEAK: s_axi_rdata <= {23'd0, hp0_outstanding_peak_q};
                    REG_HP0_WINDOW_GT2_CYCLES: s_axi_rdata <= hp0_outstanding_gt2_cycles_q;
                    REG_WEIGHT_MAGIC: s_axi_rdata <= 32'h5754_5231;
                    REG_WEIGHT_TF_WORDS: s_axi_rdata <= {12'd0, weight_tf_words_q};
                    REG_WEIGHT_TABLE_COUNT: s_axi_rdata <= {16'd0, weight_table_count_q};
                    REG_STREAM_MAGIC: s_axi_rdata <= 32'h5354_524d;
                    REG_STREAM_CONFIG: s_axi_rdata <= stream_config_programmed_value;
                    REG_STREAM_WRITE_SEQ: s_axi_rdata <= stream_write_seq_q;
                    REG_STREAM_PROGRESS: s_axi_rdata <=
                        {popped_results_q[15:0], pipeline_stream_next_load_index};
                    REG_STREAM_RESULT_INDEX: s_axi_rdata <=
                        (active_campaign_enable_q && !result_fifo_empty &&
                         !pipeline_fault_latched_q) ?
                        {16'd0, selected_result_image_index} : 32'd0;
                    REG_STREAM_STARVE_CYCLES: s_axi_rdata <=
                        pipeline_stream_starve_cycles;
                    REG_STREAM_ACCEPTED_RESULTS: s_axi_rdata <=
                        {16'd0, accepted_results_q};
                    REG_V8_PROFILE_VERSION: s_axi_rdata <= 32'h0001_0010;
                    REG_V8_PROFILE_STATUS: s_axi_rdata <=
                        pipeline_campaign_diag_status;
                    REG_V8_PROFILE_WORDS + 'h00: s_axi_rdata <= pipeline_campaign_diag_words[0*32+:32];
                    REG_V8_PROFILE_WORDS + 'h04: s_axi_rdata <= pipeline_campaign_diag_words[1*32+:32];
                    REG_V8_PROFILE_WORDS + 'h08: s_axi_rdata <= pipeline_campaign_diag_words[2*32+:32];
                    REG_V8_PROFILE_WORDS + 'h0c: s_axi_rdata <= pipeline_campaign_diag_words[3*32+:32];
                    REG_V8_PROFILE_WORDS + 'h10: s_axi_rdata <= pipeline_campaign_diag_words[4*32+:32];
                    REG_V8_PROFILE_WORDS + 'h14: s_axi_rdata <= pipeline_campaign_diag_words[5*32+:32];
                    REG_V8_PROFILE_WORDS + 'h18: s_axi_rdata <= pipeline_campaign_diag_words[6*32+:32];
                    REG_V8_PROFILE_WORDS + 'h1c: s_axi_rdata <= pipeline_campaign_diag_words[7*32+:32];
                    REG_V8_PROFILE_WORDS + 'h20: s_axi_rdata <= pipeline_campaign_diag_words[8*32+:32];
                    REG_V8_PROFILE_WORDS + 'h24: s_axi_rdata <= pipeline_campaign_diag_words[9*32+:32];
                    REG_V8_PROFILE_WORDS + 'h28: s_axi_rdata <= pipeline_campaign_diag_words[10*32+:32];
                    REG_V8_PROFILE_WORDS + 'h2c: s_axi_rdata <= pipeline_campaign_diag_words[11*32+:32];
                    REG_V8_PROFILE_WORDS + 'h30: s_axi_rdata <= pipeline_campaign_diag_words[12*32+:32];
                    REG_V8_PROFILE_WORDS + 'h34: s_axi_rdata <= pipeline_campaign_diag_words[13*32+:32];
                    REG_V8_PROFILE_WORDS + 'h38: s_axi_rdata <= pipeline_campaign_diag_words[14*32+:32];
                    REG_V8_PROFILE_WORDS + 'h3c: s_axi_rdata <= pipeline_campaign_diag_words[15*32+:32];
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end

    // Writable ABI state and the START admission pulse.  Clear/reset commands
    // are captured by the dedicated held-valid boundary below.
    always_ff @(posedge clk) begin
        start_pulse_q <= 1'b0;
        if (!rst_n) begin
            run_nonce_q <= 32'd0;
            image_base_q <= IMAGE_BASE_RESET;
            image_base1_q <= IMAGE_BASE_RESET;
            result_context_select_q <= 1'b0;
            campaign_enable_q <= 1'b0;
            campaign_image_count_q <= 8'd2;
            image_stride_q <= 32'd0;
            campaign_last_image_base_q <= IMAGE_BASE_RESET;
            top5_select_q <= 3'd0;
            f23_layer_enable_q <= 6'h3f;
            tf_support_full_positions_q <= 1'b1;
            wino_abl_ctrl_q <= 4'd0;
            weight_tf_words_q <= 20'd0;     // no default: the host must load a weight set
            stream_ring_enable_q <= 1'b0;
            stream_total_images_q <= 16'd16;
            stream_write_seq_q <= 32'd0;
        end else if (write_fire) begin
            unique case (write_addr)
                REG_CONTROL: if (write_strb[0]) begin
                    if (!control_reserved_bits && control_command_valid) begin
                        unique case (write_data[2:0])
                            3'b001: if (start_contract_ready)
                                start_pulse_q <= 1'b1;
                            3'b010: begin end
                            3'b100: begin end
                            default: begin end
                        endcase
                    end
                end
                REG_RUN_NONCE: if (runtime_programming_idle) begin
                    run_nonce_q <= merge_wstrb(run_nonce_q,
                                               write_data, write_strb);
                end
                REG_IMAGE_BASE: if (image_base_write_valid)
                    image_base_q <= image_base_write_value;
                REG_IMAGE_BASE1: if (image_base1_write_valid)
                    image_base1_q <= image_base1_write_value;
                REG_BATCH_CONFIG: begin end
                REG_RESULT_CONTEXT_SELECT:
                    if (result_context_select_write_valid)
                        result_context_select_q <=
                            result_context_select_write_value[0];
                REG_TOP5_SELECT: if (write_strb[0])
                    top5_select_q <= write_data[2:0];
                REG_V8_CAMPAIGN_CONFIG:
                    if (campaign_config_write_valid) begin
                        campaign_enable_q <= campaign_config_write_value[0];
                        campaign_image_count_q <=
                            campaign_config_write_value[15:8];
                    end
                REG_V8_IMAGE_STRIDE:
                    if (image_stride_write_valid)
                        image_stride_q <= image_stride_write_value;
                REG_V8_LAST_IMAGE_BASE:
                    if (campaign_last_image_base_write_valid)
                        campaign_last_image_base_q <=
                            campaign_last_image_base_write_value;
                REG_V8_RESULT_POP: begin end
                REG_TF_SUPPORT_SCOPE: if (tf_support_scope_write_valid)
                    tf_support_full_positions_q <= tf_support_scope_write_value[0];
                REG_V8_WINO_ABL_CTRL: if (wino_abl_ctrl_write_valid)
                    wino_abl_ctrl_q <= wino_abl_ctrl_write_value[3:0];
                REG_V8_F23_MASK: if (f23_mask_write_valid)
                    f23_layer_enable_q <= f23_mask_write_value[5:0];
                REG_STREAM_CONFIG: if (stream_config_write_valid) begin
                    stream_ring_enable_q <= stream_config_write_value[0];
                    stream_total_images_q <= stream_config_write_value[31:16];
                end
                REG_STREAM_WRITE_SEQ: if (stream_write_seq_write_valid)
                    stream_write_seq_q <= write_data;
                REG_WEIGHT_TF_WORDS: if (runtime_programming_idle)
                    weight_tf_words_q <= write_data[19:0];
                default: begin end
            endcase
        end
    end

    // One Conv table record per TABLE_ADDR write, only while no campaign runs.
    always_ff @(posedge clk) begin
        if (write_fire) case (write_addr)
            REG_WEIGHT_TABLE_DATA0: weight_table_data_q[31:0] <= write_data;
            REG_WEIGHT_TABLE_DATA1: weight_table_data_q[63:32] <= write_data;
            REG_WEIGHT_TABLE_DATA2: weight_table_data_q[95:64] <= write_data;
            REG_WEIGHT_TABLE_DATA3: weight_table_data_q[127:96] <= write_data;
            REG_WEIGHT_TABLE_ADDR: weight_table_addr_q <= write_data[9:0];
            default: begin end
        endcase
        weight_table_we_q <= rst_n && write_fire && (write_addr == REG_WEIGHT_TABLE_ADDR) && runtime_programming_idle;
        if (!rst_n) weight_table_count_q <= 16'd0;
        else if (weight_table_we_q) weight_table_count_q <= weight_table_count_q + 16'd1;
    end

    // One-entry clear/reset command queue.  Authorization is sampled exactly
    // on the registered CONTROL write, preserving the existing reject-at-write
    // decision contract.  An authorized request is then held until the
    // pipeline clear tree acknowledges it.  The protected acknowledgement and
    // replicable shell commit are separate registers, so the deep readiness
    // cone cannot be retimed into hundreds of shell reset/enable pins.
    always_ff @(posedge clk) begin : clear_command_timing_boundary
        if (!rst_n) begin
            clear_cmd_pending_q <= 1'b0;
            clear_cmd_soft_q <= 1'b0;
            clear_cmd_authorized_q <= 1'b0;
            clear_cmd_ack_q <= 1'b0;
            clear_cmd_commit_q <= 1'b0;
            clear_cmd_busy_q <= 1'b0;
        end else begin
            clear_cmd_ack_q <= clear_cmd_pipeline_fire;
            clear_cmd_commit_q <= clear_cmd_ack_q;

            if (clear_cmd_capture) begin
                clear_cmd_pending_q <= 1'b1;
                clear_cmd_soft_q <= (write_data[2:0] == 3'b100);
                clear_cmd_authorized_q <= clear_contract_ready;
                clear_cmd_busy_q <= 1'b1;
            end else if (clear_cmd_reject || clear_cmd_pipeline_fire) begin
                clear_cmd_pending_q <= 1'b0;
                clear_cmd_authorized_q <= 1'b0;
            end

            if (!clear_cmd_capture &&
                (clear_cmd_reject || clear_cmd_commit_q))
                clear_cmd_busy_q <= 1'b0;
        end
    end

    // One-entry launch queue.  Software configuration is immutable after a
    // legal START, so spending this single cycle has no steady-state campaign
    // cost and lets the production pipeline consume a compact, local tuple.
    // VALID remains asserted if the downstream readiness contract ever
    // changes, even though the accepted START precondition normally makes the
    // transaction fire on its first presented cycle.
    always_ff @(posedge clk) begin : pipeline_start_elastic_boundary
        if (!rst_n) begin
            pipeline_start_pending_q <= 1'b0;
            pipeline_start_nonce_q <= 32'd0;
            pipeline_start_image_base0_q <= IMAGE_BASE_RESET;
            pipeline_start_image_base1_q <= IMAGE_BASE_RESET;
            pipeline_start_generation_q <= 8'd0;
            pipeline_start_continuous_q <= 1'b0;
            pipeline_start_stream_ring_q <= 1'b0;
            pipeline_start_image_count_q <= 16'd2;
            pipeline_start_image_stride_q <= 32'd0;
            pipeline_start_last_image_base_q <= IMAGE_BASE_RESET;
            pipeline_start_f23_layer_enable_q <= 6'h3f;
            pipeline_start_tf_support_full_positions_q <= 1'b1;
            pipeline_start_wino_abl_ctrl_q <= 4'd0;
        end else if (soft_reset_pulse_q || clear_status_pulse_q) begin
            pipeline_start_pending_q <= 1'b0;
        end else if (start_pulse_q) begin
            pipeline_start_pending_q <= 1'b1;
            pipeline_start_nonce_q <= run_nonce_q;
            pipeline_start_f23_layer_enable_q <= f23_layer_enable_q;
            pipeline_start_tf_support_full_positions_q <= tf_support_full_positions_q;
            pipeline_start_wino_abl_ctrl_q <= wino_abl_ctrl_q;
            pipeline_start_image_base0_q <= image_base_q;
            pipeline_start_image_base1_q <= image_base1_q;
            pipeline_start_generation_q <= next_start_generation;
            pipeline_start_continuous_q <= campaign_enable_q;
            pipeline_start_stream_ring_q <= campaign_enable_q && stream_ring_enable_q;
            pipeline_start_image_count_q <= campaign_enable_q ?
                effective_programmed_campaign_count : 16'd2;
            pipeline_start_image_stride_q <= image_stride_q;
            pipeline_start_last_image_base_q <=
                campaign_last_image_base_q;
        end else if (pipeline_start_fire) begin
            pipeline_start_pending_q <= 1'b0;
        end
    end

    // Timing-cut result relay.  The raw ready contract is intentionally the
    // historical shell sink-ready expression: write_fire, a full board ring,
    // clear, and fail-stop faults still backpressure the pipeline on exactly
    // the same cycles as before.  When ready is open, payload reload is
    // unconditional with respect to raw VALID, while the valid bit alone
    // records whether that payload is a real token.
    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q || clear_status_pulse_q ||
            start_pulse_q || pipeline_fault_latched_q ||
            (control_fault_q && !active_campaign_enable_q)) begin
            result_stage_valid_q <= 1'b0;
        end else if (result_stage_commit_ready) begin
            result_stage_valid_q <= pipeline_result_valid;
            result_stage_context_ordinal_q <=
                pipeline_result_context_ordinal;
            result_stage_generation_q <= pipeline_result_generation;
            result_stage_tag_q <= pipeline_result_tag;
            result_stage_image_index_q <= pipeline_result_image_index;
            result_stage_physical_context_q <=
                pipeline_result_physical_context;
            result_stage_top1_valid_q <= pipeline_top1_valid;
            result_stage_top1_index_q <= pipeline_top1_index;
            result_stage_top1_logit_q6_q <= pipeline_top1_logit_q6;
            result_stage_top5_valid_q <= pipeline_top5_valid;
            result_stage_top5_indices_q <= pipeline_top5_indices;
            result_stage_top5_logits_q <= pipeline_top5_logits;
            result_stage_campaign_continuous_q <=
                pipeline_campaign_continuous_mode;
            result_stage_campaign_image_count_q <=
                pipeline_campaign_active_image_count;
            result_stage_batch_results_emitted_q <=
                pipeline_batch_results_emitted_full;
            result_stage_total_cycles_q <= pipeline_total_cycles;
        end
    end

    // Completion/fault snapshots remain stable until explicit clear or the
    // next accepted start.  This prevents stale Top5/cycle acceptance.
    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q) begin
            active_nonce_q <= 32'd0;
            generation_counter_q <= 8'd0;
            active_generation_q <= 8'd0;
            active_image_base0_q <= IMAGE_BASE_RESET;
            active_image_base1_q <= IMAGE_BASE_RESET;
            active_campaign_enable_q <= 1'b0;
            active_stream_ring_enable_q <= 1'b0;
            active_campaign_image_count_q <= 16'd0;
            active_image_stride_q <= 32'd0;
            active_campaign_last_image_base_q <= IMAGE_BASE_RESET;
            done_latched_q <= 1'b0;
            result_pending_q <= 1'b0;
            batch_terminal_accounting_cert_q <= 1'b0;
            batch_terminal_pipeline_cert_q <= 1'b0;
            batch_terminal_accounting_cert_valid_q <= 1'b0;
            completion_armed_q <= 1'b0;
            pop_reject_sticky_q <= 1'b0;
            pop_reject_code_q <= 16'd0;
            pipeline_fault_latched_q <= 1'b0;
            pipeline_fault_code_q <= 32'd0;
            pipeline_fault_addr_q <= 64'd0;
            top5_latched_valid_q <= 1'b0;
            top5_index0_q <= 10'd0;
            top5_index1_q <= 10'd0;
            top5_index2_q <= 10'd0;
            top5_index3_q <= 10'd0;
            top5_index4_q <= 10'd0;
            top5_logit0_q <= 32'sd0;
            top5_logit1_q <= 32'sd0;
            top5_logit2_q <= 32'sd0;
            top5_logit3_q <= 32'sd0;
            top5_logit4_q <= 32'sd0;
            top5_ctx1_index0_q <= 10'd0;
            top5_ctx1_index1_q <= 10'd0;
            top5_ctx1_index2_q <= 10'd0;
            top5_ctx1_index3_q <= 10'd0;
            top5_ctx1_index4_q <= 10'd0;
            top5_ctx1_logit0_q <= 32'sd0;
            top5_ctx1_logit1_q <= 32'sd0;
            top5_ctx1_logit2_q <= 32'sd0;
            top5_ctx1_logit3_q <= 32'sd0;
            top5_ctx1_logit4_q <= 32'sd0;
            top5_valid_mask_q <= 2'b00;
            result_generation0_q <= 8'd0;
            result_generation1_q <= 8'd0;
            result_tag0_q <= 4'd0;
            result_tag1_q <= 4'd0;
            result_image_index0_q <= 16'd0;
            result_image_index1_q <= 16'd0;
            result_physical_context0_q <= 1'b0;
            result_physical_context1_q <= 1'b0;
            result_nonce0_q <= 32'd0;
            result_nonce1_q <= 32'd0;
            result_retire_cycles0_q <= 64'd0;
            result_retire_cycles1_q <= 64'd0;
            result_fifo_wr_ptr_q <= 1'b0;
            result_fifo_rd_ptr_q <= 1'b0;
            result_fifo_count_q <= 2'd0;
            accepted_results_q <= 16'd0;
            popped_results_q <= 16'd0;
            total_cycles_q <= 64'd0;
            preload_cycles_q <= 64'd0;
            conv_cycles_q <= 64'd0;
            handoff_cycles_q <= 64'd0;
            transformer_cycles_q <= 64'd0;
            owner_cycles_q <= 64'd0;
            axi_wait_cycles_q <= 64'd0;
            ddr_bytes_q <= 64'd0;
            logical_retires_q <= 9'd0;
            p4_launches_q <= 3'd0;
            scheduler_cycles_q <= 64'd0;
            physical_load_launches_q <= 4'd0;
            physical_load_completions_q <= 4'd0;
            physical_command_launches_q <= 4'd0;
            physical_command_completions_q <= 4'd0;
            p4_completions_q <= 3'd0;
            batch_results_emitted_q <= 2'd0;
            expected_logical_retires_q <= 16'd168;
            expected_physical_commands_q <= 8'd10;
            expected_p4_q <= 8'd6;
        end else begin
            if (clear_status_pulse_q) begin
                active_campaign_enable_q <= 1'b0;
                active_stream_ring_enable_q <= 1'b0;
                active_campaign_image_count_q <= 16'd0;
                active_image_stride_q <= 32'd0;
                active_campaign_last_image_base_q <= IMAGE_BASE_RESET;
                done_latched_q <= 1'b0;
                result_pending_q <= 1'b0;
                batch_terminal_accounting_cert_q <= 1'b0;
                batch_terminal_pipeline_cert_q <= 1'b0;
                batch_terminal_accounting_cert_valid_q <= 1'b0;
                completion_armed_q <= 1'b0;
                pop_reject_sticky_q <= 1'b0;
                pop_reject_code_q <= 16'd0;
                pipeline_fault_latched_q <= 1'b0;
                pipeline_fault_code_q <= 32'd0;
                pipeline_fault_addr_q <= 64'd0;
                top5_latched_valid_q <= 1'b0;
                top5_valid_mask_q <= 2'b00;
                result_fifo_wr_ptr_q <= 1'b0;
                result_fifo_rd_ptr_q <= 1'b0;
                result_fifo_count_q <= 2'd0;
                accepted_results_q <= 16'd0;
                popped_results_q <= 16'd0;
            end
            if (start_pulse_q) begin
                active_nonce_q <= run_nonce_q;
                generation_counter_q <= next_start_generation;
                active_generation_q <= next_start_generation;
                active_image_base0_q <= image_base_q;
                active_image_base1_q <= image_base1_q;
                active_campaign_enable_q <= campaign_enable_q;
                active_stream_ring_enable_q <=
                    campaign_enable_q && stream_ring_enable_q;
                active_campaign_image_count_q <= campaign_enable_q ?
                    effective_programmed_campaign_count : 16'd2;
                active_image_stride_q <= image_stride_q;
                active_campaign_last_image_base_q <=
                    campaign_last_image_base_q;
                done_latched_q <= 1'b0;
                result_pending_q <= 1'b0;
                batch_terminal_accounting_cert_q <= 1'b0;
                batch_terminal_pipeline_cert_q <= 1'b0;
                batch_terminal_accounting_cert_valid_q <= 1'b0;
                completion_armed_q <= 1'b1;
                pipeline_fault_latched_q <= 1'b0;
                pipeline_fault_code_q <= 32'd0;
                pipeline_fault_addr_q <= 64'd0;
                top5_latched_valid_q <= 1'b0;
                top5_valid_mask_q <= 2'b00;
                result_generation0_q <= 8'd0;
                result_generation1_q <= 8'd0;
                result_tag0_q <= 4'd0;
                result_tag1_q <= 4'd0;
                result_image_index0_q <= 16'd0;
                result_image_index1_q <= 16'd0;
                result_physical_context0_q <= 1'b0;
                result_physical_context1_q <= 1'b0;
                result_nonce0_q <= 32'd0;
                result_nonce1_q <= 32'd0;
                result_retire_cycles0_q <= 64'd0;
                result_retire_cycles1_q <= 64'd0;
                result_fifo_wr_ptr_q <= 1'b0;
                result_fifo_rd_ptr_q <= 1'b0;
                result_fifo_count_q <= 2'd0;
                accepted_results_q <= 16'd0;
                popped_results_q <= 16'd0;
                total_cycles_q <= 64'd0;
                preload_cycles_q <= 64'd0;
                conv_cycles_q <= 64'd0;
                handoff_cycles_q <= 64'd0;
                transformer_cycles_q <= 64'd0;
                owner_cycles_q <= 64'd0;
                axi_wait_cycles_q <= 64'd0;
                ddr_bytes_q <= 64'd0;
                logical_retires_q <= 9'd0;
                p4_launches_q <= 3'd0;
                scheduler_cycles_q <= 64'd0;
                physical_load_launches_q <= 4'd0;
                physical_load_completions_q <= 4'd0;
                physical_command_launches_q <= 4'd0;
                physical_command_completions_q <= 4'd0;
                p4_completions_q <= 3'd0;
                batch_results_emitted_q <= 2'd0;
                expected_logical_retires_q <= campaign_enable_q ?
                    ((effective_programmed_campaign_count << 6) +
                     (effective_programmed_campaign_count << 4) +
                     (effective_programmed_campaign_count << 2)) : 16'd168;
                expected_physical_commands_q <= campaign_enable_q ?
                    (effective_programmed_campaign_count[7:0] +
                     (effective_programmed_campaign_count[7:0] << 2)) : 8'd10;
                expected_p4_q <= campaign_enable_q ?
                    (effective_programmed_campaign_count[7:0] +
                     (effective_programmed_campaign_count[7:0] << 1)) : 8'd6;
            end

            if (active_batch2 &&
                (pipeline_busy || pipeline_result_phase ||
                 result_pending_q)) begin
                logical_retires_q <= pipeline_logical_retires;
                p4_launches_q <= pipeline_p4_launches;
                scheduler_cycles_q <= pipeline_scheduler_cycles;
                physical_load_launches_q <=
                    pipeline_physical_load_launches;
                physical_load_completions_q <=
                    pipeline_physical_load_completions;
                physical_command_launches_q <=
                    pipeline_physical_command_launches;
                physical_command_completions_q <=
                    pipeline_physical_command_completions;
                p4_completions_q <= pipeline_p4_completions;
                batch_results_emitted_q <=
                    pipeline_batch_results_emitted;
            end

            // P_RESULT is only a registered request to certify completion.
            // The certificate is sampled only after the result relay drains,
            // because accepted_results_q updates on the relay handshake edge.
            // Its explicit VALID preserves a captured false value and creates
            // a clean register wall before the wide completion/fault bank.
            if (!clear_status_pulse_q && !start_pulse_q) begin
                if (pipeline_result_phase &&
                    (!active_batch2 || completion_armed_q))
                    result_pending_q <= 1'b1;
                if (batch_terminal_cert_capture) begin
                    batch_terminal_accounting_cert_q <=
                        batch_terminal_accounting_valid;
                    batch_terminal_pipeline_cert_q <=
                        pipeline_idle_quiescent &&
                        (pipeline_done_nonce == active_nonce_q);
                    batch_terminal_accounting_cert_valid_q <= 1'b1;
                end
            end

            // Results are authenticated at their own valid/ready handshake.
            // Legacy N=2 keeps the fixed context banks.  Continuous mode
            // reuses those same physical banks as a two-slot host-drained
            // ring; no BRAM/DSP is added and write_fire prevents a same-cycle
            // POP/push bypass from entering the result-ready critical path.
            if (!clear_status_pulse_q && active_batch2 &&
                pipeline_result_fire && !control_fault_q &&
                !pipeline_fault_latched_q) begin
                if (result_stage_generation_q != active_generation_q) begin
                    if (!active_campaign_enable_q)
                        top5_valid_mask_q <= 2'b00;
                end else if (!batch_result_ordinal_valid) begin
                    if (!active_campaign_enable_q)
                        top5_valid_mask_q <= 2'b00;
                end else if (!batch_result_tag_valid) begin
                    if (!active_campaign_enable_q)
                        top5_valid_mask_q <= 2'b00;
                end else if (!batch_result_payload_valid) begin
                    if (!active_campaign_enable_q)
                        top5_valid_mask_q <= 2'b00;
                end else if (!batch_result_accept_valid) begin
                    // Detailed code/flag latched in dedicated control_fault_q block.
                end else if (!pipeline_result_write_slot) begin
                    top5_index0_q <= result_stage_top5_indices_q[0 +: 10];
                    top5_index1_q <= result_stage_top5_indices_q[10 +: 10];
                    top5_index2_q <= result_stage_top5_indices_q[20 +: 10];
                    top5_index3_q <= result_stage_top5_indices_q[30 +: 10];
                    top5_index4_q <= result_stage_top5_indices_q[40 +: 10];
                    top5_logit0_q <= result_stage_top5_logits_q[0 +: 32];
                    top5_logit1_q <= result_stage_top5_logits_q[32 +: 32];
                    top5_logit2_q <= result_stage_top5_logits_q[64 +: 32];
                    top5_logit3_q <= result_stage_top5_logits_q[96 +: 32];
                    top5_logit4_q <= result_stage_top5_logits_q[128 +: 32];
                    result_generation0_q <= result_stage_generation_q;
                    result_tag0_q <= result_stage_tag_q;
                    result_image_index0_q <= result_stage_image_index_q;
                    result_physical_context0_q <=
                        result_stage_physical_context_q;
                    result_nonce0_q <= active_nonce_q;
                    result_retire_cycles0_q <= result_stage_total_cycles_q;
                    top5_valid_mask_q[0] <= 1'b1;
                end else begin
                    top5_ctx1_index0_q <=
                        result_stage_top5_indices_q[0 +: 10];
                    top5_ctx1_index1_q <=
                        result_stage_top5_indices_q[10 +: 10];
                    top5_ctx1_index2_q <=
                        result_stage_top5_indices_q[20 +: 10];
                    top5_ctx1_index3_q <=
                        result_stage_top5_indices_q[30 +: 10];
                    top5_ctx1_index4_q <=
                        result_stage_top5_indices_q[40 +: 10];
                    top5_ctx1_logit0_q <=
                        result_stage_top5_logits_q[0 +: 32];
                    top5_ctx1_logit1_q <=
                        result_stage_top5_logits_q[32 +: 32];
                    top5_ctx1_logit2_q <=
                        result_stage_top5_logits_q[64 +: 32];
                    top5_ctx1_logit3_q <=
                        result_stage_top5_logits_q[96 +: 32];
                    top5_ctx1_logit4_q <=
                        result_stage_top5_logits_q[128 +: 32];
                    result_generation1_q <= result_stage_generation_q;
                    result_tag1_q <= result_stage_tag_q;
                    result_image_index1_q <= result_stage_image_index_q;
                    result_physical_context1_q <=
                        result_stage_physical_context_q;
                    result_nonce1_q <= active_nonce_q;
                    result_retire_cycles1_q <= result_stage_total_cycles_q;
                    top5_valid_mask_q[1] <= 1'b1;
                end
                if (active_campaign_enable_q &&
                    batch_result_accept_valid) begin
                    result_fifo_wr_ptr_q <= ~result_fifo_wr_ptr_q;
                    result_fifo_count_q <= result_fifo_count_q + 2'd1;
                    accepted_results_q <= accepted_results_q + 16'd1;
                end
            end

            if (!clear_status_pulse_q && !start_pulse_q &&
                result_fifo_pop_fire) begin
                top5_valid_mask_q[result_fifo_rd_ptr_q] <= 1'b0;
                result_fifo_rd_ptr_q <= ~result_fifo_rd_ptr_q;
                result_fifo_count_q <= result_fifo_count_q - 2'd1;
                popped_results_q <= popped_results_q + 16'd1;
            end

            if (!clear_status_pulse_q && pipeline_fault) begin
                if (!pipeline_fault_latched_q) begin
                    pipeline_fault_latched_q <= 1'b1;
                    pipeline_fault_code_q <= (pipeline_fault_code != 0) ?
                                             {16'h0003,
                                              pipeline_fault_code} :
                                             32'h0003_0001;
                    pipeline_fault_addr_q <= last_axi_addr_q;
                end else if (pipeline_fault_code != 0) begin
                    // The pipeline latches its detailed code on the same edge
                    // as the first fault event.  Upgrade the shell's generic
                    // first-cycle code once that registered detail is visible.
                    pipeline_fault_code_q <= {16'h0003,
                                              pipeline_fault_code};
                end
            end

            // control_write and programming_write_fault_event update
            // control_fault_q / control_fault_code_q in their dedicated block.

            // A rejected authenticated POP is recoverable.  Preserve the
            // first reject code for software diagnosis, leave the FIFO head
            // untouched, and keep result_ready live so a corrected POP can
            // drain the shell and the campaign can still reach P_RESULT.
            if (result_pop_write && !pop_reject_sticky_q &&
                !control_fault_q && !pipeline_fault_latched_q) begin
                if (!result_pop_format_valid) begin
                    pop_reject_sticky_q <= 1'b1;
                    pop_reject_code_q <= 16'h0023;
                end else if (result_fifo_empty) begin
                    pop_reject_sticky_q <= 1'b1;
                    pop_reject_code_q <= 16'h0024;
                end else if (!result_pop_identity_valid ||
                             !result_fifo_head_integrity_valid) begin
                    pop_reject_sticky_q <= 1'b1;
                    pop_reject_code_q <= 16'h0025;
                end
            end

            if (!clear_status_pulse_q &&
                batch_terminal_accounting_cert_valid_q && !write_fire) begin
                // All paths below retire this terminal certificate, including
                // an authenticated failure.  A new run/clear also resets it.
                batch_terminal_accounting_cert_valid_q <= 1'b0;
                result_pending_q <= 1'b0;
                total_cycles_q <= pipeline_total_cycles;
                preload_cycles_q <= pipeline_preload_cycles;
                conv_cycles_q <= pipeline_conv_cycles;
                handoff_cycles_q <= pipeline_handoff_cycles;
                transformer_cycles_q <= pipeline_transformer_cycles;
                owner_cycles_q <= pipeline_owner_cycles;
                axi_wait_cycles_q <= board_axi_wait_cycles;
                ddr_bytes_q <= physical_ddr_bytes;
                if (active_batch2) begin
                    if (!pipeline_fault_latched_q &&
                        !control_fault_q &&
                        batch_terminal_accounting_cert_q &&
                        batch_terminal_pipeline_cert_q &&
                        (active_campaign_enable_q ||
                         ((result_generation0_q == active_generation_q) &&
                          (result_generation1_q == active_generation_q) &&
                          (result_tag0_q == 4'd6) &&
                          (result_tag1_q == 4'd11))) &&
                        (outstanding_bursts_q == 0) && hp_r_fifo_empty) begin
                        // Legacy exposes the two fixed completion banks through
                        // status[6].  A continuous host may already have POPed
                        // every result by terminal time, so V8 uses HEAD/count
                        // and leaves the legacy aggregate-valid bit deasserted.
                        top5_latched_valid_q <=
                            !active_campaign_enable_q;
                        done_latched_q <= 1'b1;
                        completion_armed_q <= 1'b0;
                        result_pending_q <= 1'b0;
                        logical_retires_q <= pipeline_logical_retires;
                        p4_launches_q <= pipeline_p4_launches;
                        scheduler_cycles_q <= pipeline_scheduler_cycles;
                        physical_load_launches_q <=
                            pipeline_physical_load_launches;
                        physical_load_completions_q <=
                            pipeline_physical_load_completions;
                        physical_command_launches_q <=
                            pipeline_physical_command_launches;
                        physical_command_completions_q <=
                            pipeline_physical_command_completions;
                        p4_completions_q <= pipeline_p4_completions;
                        batch_results_emitted_q <=
                            pipeline_batch_results_emitted;
                    end else if (!control_fault_q &&
                                 !pipeline_fault_latched_q) begin
                        if (!active_campaign_enable_q)
                            top5_valid_mask_q <= 2'b00;
                        completion_armed_q <= 1'b0;
                        result_pending_q <= 1'b0;
                    end
                end else if (!pipeline_fault_latched_q &&
                    !control_fault_q &&
                    (pipeline_top1_index == pipeline_top5_index0) &&
                    (pipeline_top1_logit_q6 == pipeline_top5_logit0_q6) &&
                    batch_terminal_pipeline_cert_q &&
                    (outstanding_bursts_q == 0) && hp_r_fifo_empty) begin
                    top5_index0_q <= pipeline_top5_index0;
                    top5_index1_q <= pipeline_top5_index1;
                    top5_index2_q <= pipeline_top5_index2;
                    top5_index3_q <= pipeline_top5_index3;
                    top5_index4_q <= pipeline_top5_index4;
                    top5_logit0_q <= pipeline_top5_logit0_q6;
                    top5_logit1_q <= pipeline_top5_logit1_q6;
                    top5_logit2_q <= pipeline_top5_logit2_q6;
                    top5_logit3_q <= pipeline_top5_logit3_q6;
                    top5_logit4_q <= pipeline_top5_logit4_q6;
                    top5_valid_mask_q <= 2'b01;
                    result_generation0_q <= 8'd0;
                    result_tag0_q <= 4'd0;
                    top5_latched_valid_q <= 1'b1;
                    done_latched_q <= 1'b1;
                    completion_armed_q <= 1'b0;
                    result_pending_q <= 1'b0;
                end else if (!control_fault_q &&
                             !pipeline_fault_latched_q) begin
                    completion_armed_q <= 1'b0;
                    result_pending_q <= 1'b0;
                end
            end

            // A sticky shell-side fault is authoritative one cycle after a raw
            // same-edge P_RESULT/fault collision.  Give registered fault
            // rejection final priority over request/certificate handling;
            // never rebuild the raw pipeline-fault timing cone here.
            if (!clear_status_pulse_q && !start_pulse_q &&
                result_pending_q &&
                (pipeline_fault_latched_q || control_fault_q)) begin
                result_pending_q <= 1'b0;
                batch_terminal_accounting_cert_valid_q <= 1'b0;
            end

            // A rejected clear/reset is the final local control-fault decision
            // for this cycle.  Retire any terminal request that can no longer
            // be authenticated so a subsequent legal clear can always recover.
            if (clear_cmd_reject && !control_fault_q) begin
                result_pending_q <= 1'b0;
                batch_terminal_accounting_cert_valid_q <= 1'b0;
            end

            // Legacy faults invalidate both fixed result banks.  Continuous
            // faults retain the authenticated ring head for diagnosis until
            // explicit clear; they still invalidate completion.  Recoverable
            // POP rejects are intentionally excluded from this fail-stop path.
            if (control_fault_q || pipeline_fault_latched_q ||
                shell_control_fault_event) begin
                if (!active_campaign_enable_q)
                    top5_valid_mask_q <= 2'b00;
                top5_latched_valid_q <= 1'b0;
                done_latched_q <= 1'b0;
                completion_armed_q <= 1'b0;
            end
        end
    end

    logic [15:0] res_cert_fault_code_c;
    always_comb begin
        if (result_stage_generation_q != active_generation_q)
            res_cert_fault_code_c = active_campaign_enable_q ? 16'h0026 : 16'h001a;
        else if (!batch_result_ordinal_valid)
            res_cert_fault_code_c = active_campaign_enable_q ? 16'h0026 : 16'h001b;
        else if (!batch_result_tag_valid)
            res_cert_fault_code_c = active_campaign_enable_q ? 16'h0026 : 16'h001c;
        else if (!batch_result_payload_valid)
            res_cert_fault_code_c = active_campaign_enable_q ? 16'h0026 : 16'h001d;
        else
            res_cert_fault_code_c = 16'h0026;
    end
    wire term_cert_eval_c = !clear_status_pulse_q &&
        batch_terminal_accounting_cert_valid_q && !write_fire;
    wire term_cert_batch2_ok_c = !pipeline_fault_latched_q &&
        !control_fault_q && batch_terminal_accounting_cert_q &&
        batch_terminal_pipeline_cert_q &&
        (active_campaign_enable_q ||
         ((result_generation0_q == active_generation_q) &&
          (result_generation1_q == active_generation_q) &&
          (result_tag0_q == 4'd6) &&
          (result_tag1_q == 4'd11))) &&
        (outstanding_bursts_q == 0) && hp_r_fifo_empty;
    wire term_cert_single_ok_c = !pipeline_fault_latched_q &&
        !control_fault_q &&
        (pipeline_top1_index == pipeline_top5_index0) &&
        (pipeline_top1_logit_q6 == pipeline_top5_logit0_q6) &&
        batch_terminal_pipeline_cert_q &&
        (outstanding_bursts_q == 0) && hp_r_fifo_empty;
    wire term_cert_fault_event_c = term_cert_eval_c &&
        !control_fault_q && !pipeline_fault_latched_q &&
        (active_batch2 ? !term_cert_batch2_ok_c : !term_cert_single_ok_c);
    wire [15:0] term_cert_fault_code_c = active_batch2 ?
        (active_campaign_enable_q ? 16'h0027 : 16'h001e) : 16'h0012;
    logic [15:0] control_fault_code_candidate_c;
    always_comb begin
        if (clear_reject_fault_event_c)
            control_fault_code_candidate_c = clear_cmd_soft_q ? 16'h0010 : 16'h0016;
        else if (term_cert_fault_event_c)
            control_fault_code_candidate_c = term_cert_fault_code_c;
        else if (programming_write_busy_check_targeted)
            control_fault_code_candidate_c = programming_write_fault_code_c;
        else if (ctrl_wr_bad_cmd_c)
            control_fault_code_candidate_c = 16'h0015;
        else if (ctrl_wr_start_cmd_c)
            control_fault_code_candidate_c = 16'h0010;
        else
            control_fault_code_candidate_c = res_cert_fault_code_c;
    end
    wire control_fault_set_local_c = shell_control_fault_local_c ||
        term_cert_fault_event_c;
    wire control_fault_set_c = control_fault_set_local_c ||
        (fault_busy_check_targeted_c && !pipeline_idle_quiescent);
    wire control_fault_clear_c = clear_status_pulse_q || start_pulse_q;
    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q) begin
            control_fault_q <= 1'b0;
            control_fault_code_q <= 16'd0;
        end else if (control_fault_set_c) begin
            control_fault_q <= 1'b1;
            control_fault_code_q <= control_fault_code_candidate_c;
        end else if (control_fault_clear_c) begin
            control_fault_q <= 1'b0;
            control_fault_code_q <= 16'd0;
        end
    end
`ifdef V5_SIM_ASSERTS
    // synthesis translate_off
    logic ref_control_fault_q;
    logic [15:0] ref_control_fault_code_q;
    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q) begin
            ref_control_fault_q <= 1'b0;
            ref_control_fault_code_q <= 16'd0;
        end else begin
            if (clear_status_pulse_q) begin
                ref_control_fault_q <= 1'b0;
                ref_control_fault_code_q <= 16'd0;
            end
            if (start_pulse_q) begin
                ref_control_fault_q <= 1'b0;
                ref_control_fault_code_q <= 16'd0;
            end
            if (!clear_status_pulse_q && active_batch2 &&
                pipeline_result_fire && !ref_control_fault_q &&
                !pipeline_fault_latched_q && !batch_result_accept_valid) begin
                ref_control_fault_q <= 1'b1;
                ref_control_fault_code_q <= res_cert_fault_code_c;
            end
            if (control_write && !ref_control_fault_q) begin
                if (control_reserved_bits || !control_command_valid) begin
                    ref_control_fault_q <= 1'b1;
                    ref_control_fault_code_q <= 16'h0015;
                end else if ((write_data[2:0] == 3'b001) &&
                             !start_contract_ready) begin
                    ref_control_fault_q <= 1'b1;
                    ref_control_fault_code_q <= 16'h0010;
                end
            end
            if (programming_write_fault_event) begin
                ref_control_fault_q <= 1'b1;
                ref_control_fault_code_q <= programming_write_fault_code_c;
            end
            if (!clear_status_pulse_q &&
                batch_terminal_accounting_cert_valid_q && !write_fire) begin
                if (active_batch2) begin
                    if (!term_cert_batch2_ok_c && !ref_control_fault_q &&
                        !pipeline_fault_latched_q) begin
                        ref_control_fault_q <= 1'b1;
                        ref_control_fault_code_q <= active_campaign_enable_q ?
                            16'h0027 : 16'h001e;
                    end
                end else if (!term_cert_single_ok_c && !ref_control_fault_q &&
                             !pipeline_fault_latched_q) begin
                    ref_control_fault_q <= 1'b1;
                    ref_control_fault_code_q <= 16'h0012;
                end
            end
            if (clear_cmd_reject && !ref_control_fault_q) begin
                ref_control_fault_q <= 1'b1;
                ref_control_fault_code_q <= clear_cmd_soft_q ?
                    16'h0010 : 16'h0016;
            end
        end
        if (rst_n &&
            ((control_fault_q !== ref_control_fault_q) ||
             (control_fault_code_q !== ref_control_fault_code_q)))
            $fatal(1, "TOP_CONTROL_FAULT_DEDICATED_FF_MISMATCH");
    end
    // synthesis translate_on
`endif

    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q || start_pulse_q) begin
            outstanding_bursts_q <= 9'd0;
            axi_read_bursts_q <= 32'd0;
            axi_read_beats_q <= 32'd0;
            last_axi_addr_q <= 64'd0;
        end else begin
            unique case ({axi_ar_fire, axi_rlast_fire})
                2'b10: outstanding_bursts_q <= outstanding_bursts_q + 9'd1;
                2'b01: outstanding_bursts_q <= outstanding_bursts_q - 9'd1;
                default: begin end
            endcase
            if (axi_ar_fire)
                axi_read_bursts_q <= axi_read_bursts_q + 32'd1;
            if (axi_ar_fire)
                last_axi_addr_q <= {32'd0, m_axi_araddr};
            if (axi_r_fire)
                axi_read_beats_q <= axi_read_beats_q + 32'd1;
        end
    end

    // One START defines one diagnostic epoch.  A status-only CLEAR deliberately
    // preserves the completed snapshot, matching the existing physical burst
    // and beat ledgers; hard/software reset or the next accepted START clears
    // it.  Legal N<=16 campaigns are far below 2^32 cycles.  Counters are live
    // during execution and naturally freeze once no response, result wait, or
    // shared-compute loan remains active.
    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q || start_pulse_q) begin
            hp0_outstanding_peak_q <= 9'd0;
            hp0_outstanding_gt2_cycles_q <= 32'd0;
        end else begin
            if (outstanding_bursts_q > hp0_outstanding_peak_q)
                hp0_outstanding_peak_q <= outstanding_bursts_q;
            if (outstanding_bursts_q > 9'd2)
                hp0_outstanding_gt2_cycles_q <= hp0_outstanding_gt2_cycles_q + 32'd1;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q || start_pulse_q) begin
            hp0_rvalid_gap_cycles_q <= 32'd0;
            hp0_rready_backpressure_cycles_q <= 32'd0;
            result_backpressure_cycles_q <= 32'd0;
            result_backpressure_event_q <= 1'b0;
            loan_active_cycles_q <= 32'd0;
            loan_entries_q <= 8'd0;
            loan_active_d_q <= 1'b0;
        end else begin
            result_backpressure_event_q <= result_backpressure_event;
            if (hp0_rvalid_gap_event)
                hp0_rvalid_gap_cycles_q <=
                    hp0_rvalid_gap_cycles_q + 32'd1;
            if (hp0_rready_backpressure_event)
                hp0_rready_backpressure_cycles_q <=
                    hp0_rready_backpressure_cycles_q + 32'd1;
            if (result_backpressure_event_q)
                result_backpressure_cycles_q <=
                    result_backpressure_cycles_q + 32'd1;
            if (pipeline_attention_loan_active)
                loan_active_cycles_q <= loan_active_cycles_q + 32'd1;
            if (pipeline_attention_loan_active && !loan_active_d_q)
                loan_entries_q <= loan_entries_q + 8'd1;
            loan_active_d_q <= pipeline_attention_loan_active;
        end
    end

    // RESULT is accepted into a one-token registered relay.  The shell commits
    // its stable Top5/nonce/counter outputs from that relay one cycle later,
    // after same-edge faults have crossed the completion boundary; JTAG then
    // reads only shell snapshots while the real data plane can move onward.
    v5_p24_production_pipeline #(
        .ENABLE_R9_DSP_PAIR(ENABLE_R9_DSP_PAIR),
                .ENABLE_R8_ZERO_HOLD(ENABLE_R8_ZERO_HOLD),
        .ENABLE_R7_COARSE_CLOCK_GATING(ENABLE_R7_COARSE_CLOCK_GATING),
        .ENABLE_R8_TF_ZERO_ISOLATION(ENABLE_R8_TF_ZERO_ISOLATION),
        .ENABLE_R7_POSTPROCESS_HOLD(ENABLE_R7_POSTPROCESS_HOLD),
        .ATTENTION_LANES(ATTENTION_LANES),
        .TF_DW_TAPS_PER_PE(TF_DW_TAPS_PER_PE),
        .USE_SIGNED12_IDENTITY(USE_SIGNED12_IDENTITY),
        .CONV_DW_TAPS_PER_PE(CONV_DW_TAPS_PER_PE),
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
        .ENABLE_HP0_TELEMETRY(ENABLE_HP0_TELEMETRY),
        .HP0_MAX_OUTSTANDING_BURSTS(HP0_MAX_OUTSTANDING_BURSTS)
    ) u_pipeline (
        .clk(clk),
        // A software reset is accepted only under the same quiescent
        // contract as clear.  Deliver it through the pipeline's transactional
        // clear tree instead of turning one AXI-Lite pulse into a device-wide
        // synchronous reset net.  The external rst_n remains the sole hard
        // pipeline reset and preserves power-on behaviour.
        .rst_n(rst_n),
        .clear(clear_cmd_request),
        .clear_ready(pipeline_clear_ready),
        .start_valid(pipeline_start_pending_q),
        .start_ready(pipeline_start_ready),
        .start_nonce(pipeline_start_nonce_q),
        .winograd_layer_enable(pipeline_start_f23_layer_enable_q),
        .tf_support_full_positions(pipeline_start_tf_support_full_positions_q),
        .wino_abl_ctrl(pipeline_start_wino_abl_ctrl_q),
        .weight_table_we(weight_table_we_q), .weight_table_addr(weight_table_addr_q),
        .weight_table_data(weight_table_data_q), .tf_stream_words(weight_tf_words_q),
        .image_base_addr({32'd0, pipeline_start_image_base0_q}),
        .image_base_addr1({32'd0, pipeline_start_image_base1_q}),
        .batch_generation(pipeline_start_generation_q),
        .continuous_mode(pipeline_start_continuous_q),
        .stream_ring_mode(pipeline_start_stream_ring_q),
        .stream_write_seq(stream_write_seq_q),
        .campaign_image_count(pipeline_start_image_count_q),
        .image_stride({32'd0, pipeline_start_image_stride_q}),
        .campaign_last_image_base(
            {32'd0, pipeline_start_last_image_base_q}),
        .stream_starve_cycles(pipeline_stream_starve_cycles),
        .stream_next_load_index(pipeline_stream_next_load_index),
        .run_nonce(pipeline_run_nonce),
        .done_nonce(pipeline_done_nonce),
        .busy(pipeline_busy),
        .done(pipeline_done),
        .fault(pipeline_fault),
        .phase(pipeline_phase),
        .core_state(pipeline_core_state),
        .fault_code(pipeline_fault_code),
        .status(pipeline_status),
        .result_valid(pipeline_result_valid),
        .result_ready(pipeline_result_ready),
        .result_context_ordinal(pipeline_result_context_ordinal),
        .result_generation(pipeline_result_generation),
        .result_tag(pipeline_result_tag),
        .result_image_index(pipeline_result_image_index),
        .result_physical_context(pipeline_result_physical_context),
        .top1_valid(pipeline_top1_valid),
        .top1_index(pipeline_top1_index),
        .top1_logit_q6(pipeline_top1_logit_q6),
        .top5_valid(pipeline_top5_valid),
        .top5_indices(pipeline_top5_indices),
        .top5_logits(pipeline_top5_logits),
        .logical_retires(pipeline_logical_retires),
        .p4_launches(pipeline_p4_launches),
        .pipeline_quiescent(pipeline_quiescent),
        .pipeline_idle_quiescent(pipeline_idle_quiescent),
        .physical_load_launches(pipeline_physical_load_launches),
        .physical_load_completions(pipeline_physical_load_completions),
        .physical_command_launches(
            pipeline_physical_command_launches),
        .physical_command_completions(
            pipeline_physical_command_completions),
        .p4_completions(pipeline_p4_completions),
        .batch_results_emitted(pipeline_batch_results_emitted),
        .scheduler_cycles(pipeline_scheduler_cycles),
        .campaign_continuous_mode(pipeline_campaign_continuous_mode),
        .campaign_compute_done(pipeline_campaign_compute_done),
        .campaign_active_image_count(
            pipeline_campaign_active_image_count),
        .campaign_result_fifo_level(
            pipeline_campaign_result_fifo_level),
        .logical_retires_full(pipeline_logical_retires_full),
        .physical_load_launches_full(
            pipeline_physical_load_launches_full),
        .physical_load_completions_full(
            pipeline_physical_load_completions_full),
        .physical_command_launches_full(
            pipeline_physical_command_launches_full),
        .physical_command_completions_full(
            pipeline_physical_command_completions_full),
        .p4_launches_full(pipeline_p4_launches_full),
        .p4_completions_full(pipeline_p4_completions_full),
        .batch_results_emitted_full(
            pipeline_batch_results_emitted_full),
        .total_cycles(pipeline_total_cycles),
        .campaign_diag_words(pipeline_campaign_diag_words),
        .campaign_diag_status(pipeline_campaign_diag_status),
        .preload_phase_cycles(pipeline_preload_cycles),
        .owner_phase_cycles(pipeline_owner_cycles),
        .fullchain_phase_cycles(pipeline_fullchain_cycles),
        .result_wait_cycles(pipeline_result_wait_cycles),
        .conv_segment_cycles(pipeline_conv_cycles),
        .handoff_segment_cycles(pipeline_handoff_cycles),
        .transformer_segment_cycles(pipeline_transformer_cycles),
        .conv_reported_cycles(unused_conv_reported_cycles),
        .stem_cycles(unused_stem_cycles),
        .conv_replay_cycles(unused_conv_replay_cycles),
        .crop_cycles(unused_crop_cycles),
        .repacker_cycles(unused_repacker_cycles),
        .transformer_reported_cycles(unused_transformer_reported_cycles),
        .stem_static_loaded(pipeline_weights_loaded),
        .stem_ddr_commands(unused_stem_ddr_commands),
        .stem_ddr_responses(unused_stem_ddr_responses),
        .stem_image_records_loaded(unused_stem_image_records),
        .stem_weight_records_loaded(unused_stem_weight_records),
        .stem_bias_records_loaded(unused_stem_bias_records),
        .conv_weight_tiles(unused_conv_weight_tiles),
        .conv_weight_axi_bursts(unused_conv_weight_axi_bursts),
        .conv_weight_axi_beats(unused_conv_weight_axi_beats),
        .conv_activation_ddr_requests(unused_conv_activation_ddr_requests),
        .transformer_activation_ddr_requests(
            unused_transformer_activation_ddr_requests),
        .transformer_legacy_ddr_requests(
            unused_transformer_legacy_ddr_requests),
        .hp_owner_conv(unused_hp_owner_conv),
        .hp_owner_transformer(unused_hp_owner_transformer),
        .hp_transaction_outstanding(unused_hp_transaction_outstanding),
        .hp_owner_switches(unused_hp_owner_switches),
        .hp_owner_wait_cycles(pipeline_axi_wait_cycles),
        .hp_ar_transactions(unused_hp_ar_transactions),
        // Board byte/beat statistics come from the physical HP0 ledger.
        .hp_r_beats(),
        .hp_response_errors(unused_hp_response_errors),
        .inter_image_attention_loan_active(
            pipeline_attention_loan_active),
        .m_axi_tf_araddr(m_axi_tf_araddr), .m_axi_tf_arlen(m_axi_tf_arlen), .m_axi_tf_arsize(m_axi_tf_arsize), .m_axi_tf_arburst(m_axi_tf_arburst), .m_axi_tf_arvalid(m_axi_tf_arvalid), .m_axi_tf_arready(m_axi_tf_arready), .m_axi_tf_rdata(m_axi_tf_rdata), .m_axi_tf_rresp(m_axi_tf_rresp), .m_axi_tf_rvalid(m_axi_tf_rvalid), .m_axi_tf_rlast(m_axi_tf_rlast), .m_axi_tf_rready(m_axi_tf_rready),
        .m_axi_araddr(m_axi_araddr),
        .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst),
        .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready),
        .m_axi_rdata(pipeline_m_axi_rdata),
        .m_axi_rresp(pipeline_m_axi_rresp),
        .m_axi_rvalid(pipeline_m_axi_rvalid),
        .m_axi_rlast(pipeline_m_axi_rlast),
        .m_axi_rready(pipeline_m_axi_rready)
    );

    logic unused_axi_write_inputs;
    assign unused_axi_write_inputs = ^{m_axi_awready, m_axi_wready,
        m_axi_bresp, m_axi_bvalid, pipeline_run_nonce,
        pipeline_core_state, pipeline_status, pipeline_result_valid,
        pipeline_fullchain_cycles, pipeline_result_wait_cycles,
        unused_conv_reported_cycles, unused_stem_cycles,
        unused_conv_replay_cycles, unused_crop_cycles,
        unused_repacker_cycles, unused_transformer_reported_cycles,
        unused_stem_ddr_commands, unused_stem_ddr_responses,
        unused_stem_image_records, unused_stem_weight_records,
        unused_stem_bias_records, unused_conv_weight_tiles,
        unused_conv_weight_axi_bursts, unused_conv_weight_axi_beats,
        unused_conv_activation_ddr_requests,
        unused_transformer_activation_ddr_requests,
        unused_transformer_legacy_ddr_requests, unused_hp_owner_conv,
        unused_hp_owner_transformer, unused_hp_transaction_outstanding,
        unused_hp_owner_switches, unused_hp_ar_transactions,
        unused_hp_response_errors};

`ifdef V5_P24_SHELL_SIM_ASSERTS
`define V5_P24_SHELL_ASSERTIONS_ENABLED
`endif
`ifdef V5_SIM_ASSERTS
`define V5_P24_SHELL_ASSERTIONS_ENABLED
`endif
`ifdef V5_P24_SHELL_ASSERTIONS_ENABLED
    // synthesis translate_off
    logic clear_cmd_pipeline_fire_prev_q;
    logic clear_cmd_ack_prev_q;
    logic clear_cmd_request_stalled_prev_q;
    logic batch_terminal_cert_capture_prev_q;
    logic batch_terminal_pipeline_cert_expected_prev_q;
    logic batch_terminal_raw_fault_commit_prev_q;
    initial begin
        if ((USE_SIGNED12_IDENTITY != 0) &&
            (USE_SIGNED12_IDENTITY != 1))
            $fatal(1, "P24 shell signed12 parameter must be Boolean");
        if ((ENABLE_HP0_TELEMETRY != 0) &&
            (ENABLE_HP0_TELEMETRY != 1))
            $fatal(1, "P24 shell HP0 telemetry parameter must be Boolean");
        if ((HP0_MAX_OUTSTANDING_BURSTS != 1) &&
            (HP0_MAX_OUTSTANDING_BURSTS != 2) &&
            (HP0_MAX_OUTSTANDING_BURSTS != 4) &&
            (HP0_MAX_OUTSTANDING_BURSTS != 8))
            $fatal(1, "P24 shell HP0 outstanding depth must be 1 or 2");
        if ((CONV_DW_TAPS_PER_PE != 2) &&
            (CONV_DW_TAPS_PER_PE != 4) &&
            (CONV_DW_TAPS_PER_PE != 8) && (CONV_DW_TAPS_PER_PE != 16) && (CONV_DW_TAPS_PER_PE != 25))
            $fatal(1, "P24 shell DW taps parameter must be 2, 4, or 8");
        if ((CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 2) &&
            (CONV_RESULT_JOIN_INPUT_FIFO_DEPTH != 4))
            $fatal(1, "P24 shell result-join depth must be 2 or 4");
        if ((ENABLE_PHASE_MORPH_STEM != 0) &&
            (ENABLE_PHASE_MORPH_STEM != 1))
            $fatal(1, "P24 shell phase-morph parameter must be Boolean");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 1))
            $fatal(1, "P24 shell RSHR parameter must be Boolean");
        if ((ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION != 0) &&
            (ENABLE_PHASE_MORPH_STEM == 0))
            $fatal(1, "P24 shell RSHR requires phase-morph");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            (ENABLE_STEM_STAGE1_ROW_STREAMING != 1))
            $fatal(1, "P24 shell row streaming parameter must be Boolean");
        if ((ENABLE_STEM_STAGE1_ROW_STREAMING != 0) &&
            ((ENABLE_PHASE_MORPH_STEM == 0) ||
             (ENABLE_RSHR_RECEPTIVE_FIELD_CONTRACTION == 0)))
            $fatal(1, "P24 shell row streaming requires phase-morph RSHR");
        if ((STEM_TAPS_PER_CYCLE != 1) &&
            (STEM_TAPS_PER_CYCLE != 4))
            $fatal(1, "P24 shell Stem taps per cycle must be 1 or 4");
        if ((ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 0) &&
            (ENABLE_ACTIVATION_ZERO_GROUP_SKIP != 1))
            $fatal(1, "P24 shell zero-group skip parameter must be Boolean");
        if ((ENABLE_JOINT_SUPPORT_SKIP != 0) &&
            (ENABLE_JOINT_SUPPORT_SKIP != 1))
            $fatal(1, "P24 shell joint-support parameter must be Boolean");
        if ((ENABLE_CONTEXT_TILE_FUSION != 0) &&
            (ENABLE_CONTEXT_TILE_FUSION != 1))
            $fatal(1, "P24 shell context-tile parameter must be Boolean");
        if ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
            (ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 1))
            $fatal(1, "P24 shell KTV first-issue parameter must be Boolean");
        if ((ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 0) &&
            (ENABLE_QCTX_SLOT_RECYCLE_COISSUE != 1))
            $fatal(1, "P24 shell QCTX recycle parameter must be Boolean");
        if ((ENABLE_KTV_SUPPORT_FIRST_ISSUE_BYPASS != 0) &&
            (ENABLE_JOINT_SUPPORT_SKIP == 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT == 0))
            $fatal(1, "P24 shell KTV bypass requires exact support");
        if ((ENABLE_G2_EXACT_EVENT_SUPPORT != 0) &&
            (ENABLE_G2_EXACT_EVENT_SUPPORT != 1))
            $fatal(1, "P24 shell G2 exact-support parameter must be Boolean");
        if ((ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 0) &&
            (ENABLE_G3_LIFETIME_RESIDENT_COSCHED != 1))
            $fatal(1, "P24 shell G3 lifetime-resident parameter must be Boolean");
        if ((ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 0) &&
            (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION != 1))
            $fatal(1, "P24 shell G4 versioned-resident parameter must be Boolean");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            (ENABLE_G2_G4_COVERSIONED_SUPPORT != 1))
            $fatal(1, "P24 shell co-versioned support parameter must be Boolean");
        if ((ENABLE_G2_G4_COVERSIONED_SUPPORT != 0) &&
            ((ENABLE_G2_EXACT_EVENT_SUPPORT == 0) ||
             (ENABLE_G4_VERSIONED_RESIDENT_TRANSITION == 0)))
            $fatal(1, "P24 shell co-versioned support requires G2 and G4");
        if ((ENABLE_OP05_P24P8_E32 != 0) &&
            (ENABLE_OP05_P24P8_E32 != 1))
            $fatal(1, "P24 shell op05 P24P8 parameter must be Boolean");
        if ((ENABLE_EARLY_CONV_PRESTART != 0) &&
            (ENABLE_EARLY_CONV_PRESTART != 1))
            $fatal(1, "P24 shell early Conv prestart parameter must be Boolean");
        if ((ENABLE_PHASE_MORPH_STEM == 1) &&
            (USE_SIGNED12_IDENTITY == 0))
            $fatal(1, "P24 shell phase-morph requires signed12 identity");
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            clear_cmd_pipeline_fire_prev_q <= 1'b0;
            clear_cmd_ack_prev_q <= 1'b0;
            clear_cmd_request_stalled_prev_q <= 1'b0;
        end else begin
            if (clear_cmd_ack_q !== clear_cmd_pipeline_fire_prev_q)
                $fatal(1,
                    "P24 shell clear ACK does not match prior handshake");
            if (clear_cmd_commit_q !== clear_cmd_ack_prev_q)
                $fatal(1,
                    "P24 shell clear commit does not match prior ACK");
            if (clear_cmd_request_stalled_prev_q && !clear_cmd_request)
                $fatal(1, "P24 shell dropped a stalled clear request");
            if (clear_cmd_reject &&
                (clear_cmd_request || clear_cmd_ack_q ||
                 clear_cmd_commit_q ||
                 clear_status_pulse_q || soft_reset_pulse_q))
                $fatal(1, "P24 shell rejected clear reached commit path");
            if (clear_status_pulse_q && soft_reset_pulse_q)
                $fatal(1, "P24 shell clear and soft reset overlap");
            if (clear_cmd_request &&
                (start_pulse_q || pipeline_start_pending_q ||
                 pipeline_busy || !pipeline_quiescent ||
                 (outstanding_bursts_q != 0) || !hp_r_fifo_empty))
                $fatal(1, "P24 shell clear request lost quiescent contract");
            if (clear_cmd_active &&
                (axi_aw_fire || axi_w_fire || write_fire))
                $fatal(1, "P24 shell accepted AXI write during clear command");

            clear_cmd_pipeline_fire_prev_q <= clear_cmd_pipeline_fire;
            clear_cmd_ack_prev_q <= clear_cmd_ack_q;
            clear_cmd_request_stalled_prev_q <=
                clear_cmd_request && !pipeline_clear_ready;
        end
    end
    always_ff @(posedge clk) begin
        if (!rst_n || soft_reset_pulse_q || clear_status_pulse_q ||
            start_pulse_q) begin
            batch_terminal_cert_capture_prev_q <= 1'b0;
            batch_terminal_pipeline_cert_expected_prev_q <= 1'b0;
            batch_terminal_raw_fault_commit_prev_q <= 1'b0;
        end else begin
            if (batch_terminal_cert_capture_prev_q &&
                (!batch_terminal_accounting_cert_valid_q ||
                 (batch_terminal_pipeline_cert_q !==
                  batch_terminal_pipeline_cert_expected_prev_q)))
                $fatal(1,
                    "P24 shell terminal pipeline certificate capture failed");
            if (batch_terminal_raw_fault_commit_prev_q &&
                control_fault_q && (control_fault_code_q == 16'h0027))
                $fatal(1,
                    "V8 raw pipeline fault was recoded as shell fault 0027");

            batch_terminal_cert_capture_prev_q <=
                batch_terminal_cert_capture;
            batch_terminal_pipeline_cert_expected_prev_q <=
                pipeline_quiescent &&
                (pipeline_done_nonce == active_nonce_q);
            batch_terminal_raw_fault_commit_prev_q <=
                active_batch2 && active_campaign_enable_q &&
                batch_terminal_accounting_cert_valid_q &&
                batch_terminal_accounting_cert_q &&
                batch_terminal_pipeline_cert_q &&
                !write_fire && !control_fault_q &&
                !pipeline_fault_latched_q && pipeline_fault &&
                (outstanding_bursts_q == 0) && hp_r_fifo_empty;
        end
    end
    always_ff @(posedge clk) begin
        if (rst_n && m_axi_awvalid)
            $fatal(1, "P24 production shell must never issue DDR writes");
        if (rst_n && axi_rlast_fire && (outstanding_bursts_q == 0) &&
            !axi_ar_fire)
            $fatal(1, "P24 production shell observed RLAST without AR");
        if (rst_n && pipeline_result_phase &&
            (outstanding_bursts_q != 0))
            $fatal(1, "P24 production pipeline done with outstanding AXI read");
        if (rst_n && pipeline_result_phase && !hp_r_fifo_empty)
            $fatal(1, "P24 production pipeline done with buffered AXI data");
        if (rst_n && pipeline_done && pipeline_fault)
            $fatal(1, "P24 production pipeline asserted done and fault");
        if (rst_n && hp_r_push && hp_r_fifo_full)
            $fatal(1, "P24 production HP0 response FIFO overflow");
        if (rst_n && hp_r_pop && hp_r_fifo_empty)
            $fatal(1, "P24 production HP0 response FIFO underflow");
        if (rst_n && (hp_r_count_q > 2))
            $fatal(1, "P24 production HP0 response FIFO count out of range");
        if (rst_n && shell_done_visible &&
            (control_fault_q || pipeline_fault_active))
            $fatal(1, "P24 production shell exposed done and fault");
        if (rst_n && shell_top5_visible && !shell_done_visible)
            $fatal(1, "P24 production exposed Top5 without completion");
        if (rst_n && !clear_cmd_active && shell_done_visible &&
            (pipeline_done_nonce != active_nonce_q))
            $fatal(1, "P24 production completion nonce mismatch");
        if (rst_n && pipeline_top5_valid && pipeline_top1_valid &&
            ((pipeline_top1_index != pipeline_top5_index0) ||
             (pipeline_top1_logit_q6 != pipeline_top5_logit0_q6)))
            $fatal(1, "P24 production Top1 does not match Top5 rank zero");
        if (rst_n && top5_valid_mask_q[0] &&
            ((top5_logit0_q < top5_logit1_q) ||
             (top5_logit1_q < top5_logit2_q) ||
             (top5_logit2_q < top5_logit3_q) ||
             (top5_logit3_q < top5_logit4_q)))
            $fatal(1, "P24 production Top5 is not descending");
        if (rst_n && top5_valid_mask_q[1] &&
            ((top5_ctx1_logit0_q < top5_ctx1_logit1_q) ||
             (top5_ctx1_logit1_q < top5_ctx1_logit2_q) ||
             (top5_ctx1_logit2_q < top5_ctx1_logit3_q) ||
             (top5_ctx1_logit3_q < top5_ctx1_logit4_q)))
            $fatal(1, "P24 production context1 Top5 is not descending");
        if (rst_n && !active_campaign_enable_q &&
            top5_valid_mask_q[1] && !top5_valid_mask_q[0])
            $fatal(1, "P24 production result banks retired out of order");
        if (rst_n && active_campaign_enable_q &&
            (result_fifo_count_q > 2))
            $fatal(1, "V8 shell result FIFO count out of range");
        if (rst_n && active_campaign_enable_q && result_fifo_empty &&
            (top5_valid_mask_q != 2'b00))
            $fatal(1, "V8 shell empty result FIFO retains a valid bank");
        if (rst_n && active_campaign_enable_q && result_fifo_full &&
            (top5_valid_mask_q != 2'b11))
            $fatal(1, "V8 shell full result FIFO lacks two valid banks");
        if (rst_n && active_campaign_enable_q &&
            (result_fifo_count_q == 2'd1) &&
            (!top5_valid_mask_q[result_fifo_rd_ptr_q] ||
             top5_valid_mask_q[~result_fifo_rd_ptr_q]))
            $fatal(1, "V8 shell singleton FIFO head/tail invariant failed");
        if (rst_n && active_campaign_enable_q &&
            (accepted_results_q > active_campaign_image_count_q))
            $fatal(1, "V8 shell accepted more results than programmed");
        if (rst_n && active_campaign_enable_q && !result_fifo_empty &&
            !result_fifo_head_integrity_valid)
            $fatal(1, "V8 shell result FIFO head certificate failed");
        if (rst_n && active_campaign_enable_q && control_fault_q &&
            !clear_cmd_active &&
            !pipeline_fault_latched_q && !pipeline_fault &&
            pipeline_result_valid && !write_fire && !pipeline_result_ready)
            $fatal(1, "V8 shell control-fault drain blocked a result token");
        if (rst_n && !clear_cmd_active && shell_done_visible && active_batch2 &&
            !active_campaign_enable_q &&
            ((top5_valid_mask_q != 2'b11) ||
             (logical_retires_q != 9'd168) ||
             (p4_launches_q != 3'd6) ||
             !pipeline_quiescent))
            $fatal(1, "P24 production batch done without exact accounting");
        if (rst_n && !clear_cmd_active && shell_done_visible && active_campaign_enable_q &&
            (!pipeline_done || !pipeline_result_phase ||
             !pipeline_quiescent || !batch_terminal_accounting_valid ||
             (pipeline_done_nonce != active_nonce_q)))
            $fatal(1, "V8 campaign done without exact dynamic accounting");
    end
    // synthesis translate_on
`endif
`ifdef V5_P24_SHELL_ASSERTIONS_ENABLED
`undef V5_P24_SHELL_ASSERTIONS_ENABLED
`endif
endmodule
