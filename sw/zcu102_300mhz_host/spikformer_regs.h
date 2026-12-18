/* spikformer_regs.h - ZCU102 300 MHz control-window ABI (v8 p24 shell).
 *
 * Control window: 0xA000_0000 .. 0xA000_0FFF (4 KiB), M_AXI_HPM0_FPD.
 * DDR window    : 0x0000_0000 .. 0x3FFF_FFFF via S_AXI_HP0_FPD.
 *
 * The shell never writes DDR: software loads dense-packed 3-bit images
 * (IMAGE_BYTES = 0x31000) plus the model payload regions, clears the shell,
 * sets F23_MASK = 31 (Conv F23 enabled, TF program-61 F23 disabled) and
 * TF_SUPPORT_SCOPE = 1, programs REG_IMAGE_BASE / campaign descriptors, then
 * writes CONTROL[2:0] = 3'b001 to start.
 */
#ifndef SPIKFORMER_REGS_H
#define SPIKFORMER_REGS_H

#define SPK_CTRL_BASE              0xA0000000u

#define SPK_REG_CONTROL            0x000
#define SPK_REG_STATUS             0x004
#define SPK_REG_VERSION            0x008
#define SPK_REG_BUILD_ID           0x00C
#define SPK_REG_RUN_NONCE          0x010
#define SPK_REG_DONE_NONCE         0x014
#define SPK_REG_CAPABILITIES       0x018
#define SPK_REG_TOP1_INDEX         0x020
#define SPK_REG_TOP1_LOGIT         0x024
#define SPK_REG_TOP5_COUNT         0x028
#define SPK_REG_TOP5_SELECT        0x02C
#define SPK_REG_TOP5_INDEX         0x030
#define SPK_REG_TOP5_LOGIT         0x034
#define SPK_REG_IMAGE_BASE         0x038
#define SPK_REG_FAULT_CODE         0x03C
#define SPK_REG_TOTAL_CYCLES_LO    0x040
#define SPK_REG_TOTAL_CYCLES_HI    0x044
#define SPK_REG_PRELOAD_CYCLES_LO  0x048
#define SPK_REG_CONV_CYCLES_LO     0x050
#define SPK_REG_CONV_CYCLES_HI     0x054
#define SPK_REG_HANDOFF_CYCLES_LO  0x058
#define SPK_REG_TRANS_CYCLES_LO    0x060
#define SPK_REG_TRANS_CYCLES_HI    0x064
#define SPK_REG_AXI_WAIT_CYCLES_LO 0x070
#define SPK_REG_FAULT_ADDR         0x078
#define SPK_REG_PHASE              0x080
#define SPK_REG_IMAGE_BYTES        0x084
#define SPK_REG_HP0_BURSTS         0x090
#define SPK_REG_HP0_BEATS          0x094
#define SPK_REG_BATCH_CAPS         0x0A4
#define SPK_REG_V8_CAMPAIGN_CAPS   0x0E0
#define SPK_REG_V8_CAMPAIGN_CONFIG 0x0E4
#define SPK_REG_V8_IMAGE_STRIDE    0x0E8
#define SPK_REG_V8_LAST_IMAGE_BASE 0x0EC
#define SPK_REG_V8_CAMPAIGN_STATUS 0x0F0
#define SPK_REG_V8_RESULT_HEAD     0x0F4
#define SPK_REG_V8_RESULT_POP      0x0F8
#define SPK_REG_V8_RESULT_NONCE    0x0FC
#define SPK_REG_V8_RESULT_CYCLES_LO 0x100
#define SPK_REG_V8_RESULT_CYCLES_HI 0x104
#define SPK_REG_HP0_GAPS           0x10C
#define SPK_REG_HP0_BACKPRESSURE   0x110
#define SPK_REG_V8_RESULT_BP       0x114
#define SPK_REG_V8_F23_MAGIC       0x210
#define SPK_REG_V8_F23_MASK        0x214
#define SPK_REG_V8_F23_ACTIVE_MASK 0x218
#define SPK_REG_TF_SUPPORT_SCOPE   0x22C
#define SPK_REG_TF_SUPPORT_ACTIVE  0x230

/* Streaming Ring-Buffer Campaign extension (r10s+, 0x240..0x258) */
#define SPK_REG_STREAM_MAGIC            0x240
#define SPK_REG_STREAM_CONFIG           0x244
#define SPK_REG_STREAM_WRITE_SEQ        0x248
#define SPK_REG_STREAM_PROGRESS         0x24C
#define SPK_REG_STREAM_RESULT_INDEX     0x250
#define SPK_REG_STREAM_STARVE_CYCLES    0x254
#define SPK_REG_STREAM_ACCEPTED_RESULTS 0x258

#define SPK_STREAM_MAGIC_VALUE          0x5354524Du /* "STRM" */
#define SPK_STREAM_CFG(total, enable)   ((((unsigned)(total) & 0xFFFFu) << 16) | ((enable) ? 1u : 0u))

/* CONTROL[2:0] command encodings. */
#define SPK_CTRL_CMD_START         0x00000001u
#define SPK_CTRL_CMD_CLEAR         0x00000002u

/* Canonical runtime configuration matching golden weights/bpc.bin & tb_ten.sv:
 * F23_MASK = 31 (6'h1F: Conv F23 enabled [4:0], TF program-61 F23 [5] disabled).
 * TF_SUPPORT_SCOPE = 1 (full positions). */
#define SPK_DEFAULT_F23_MASK         0x0000001Fu
#define SPK_DEFAULT_TF_SUPPORT_SCOPE 0x00000001u

/* V8_CAMPAIGN_STATUS terminal completion mask:
 * bit 3 = done_visible, bit 7 = pipeline_quiescent. */
#define SPK_CAMPAIGN_TERMINAL_MASK   0x00000088u

#define SPK_IMAGE_BASE_MIN         0x10000000u
#define SPK_IMAGE_BASE_MAX         0x1F000000u
#define SPK_IMAGE_BYTES            0x00031000u   /* 200704 bytes */

/* V8 campaign: up to 16 images, config word layout.
 *   bit 0     campaign enable
 *   [15:8]    image count
 */
#define SPK_CAMPAIGN_ENABLE        0x00000001u
#define SPK_CAMPAIGN_COUNT(n)      (((unsigned)(n) & 0xFFu) << 8)

static inline void spk_write(unsigned off, unsigned val)
{
    *(volatile unsigned *)(uintptr_t)(SPK_CTRL_BASE + off) = val;
}

static inline unsigned spk_read(unsigned off)
{
    return *(volatile unsigned *)(uintptr_t)(SPK_CTRL_BASE + off);
}

#endif /* SPIKFORMER_REGS_H */
