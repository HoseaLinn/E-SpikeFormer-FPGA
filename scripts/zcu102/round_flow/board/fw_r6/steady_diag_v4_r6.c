/* V4 fixed-clock steady audit: START-anchored conservative tail bound.
 * Generated from the pinned V3 source; no clock writes are called.
 * Legacy unused profiler functions below are retained, not executed. */
/* zcu102_gopsw_diag_v2.c - Hardware-Exact ZCU102 GOPS/W, Golden Accuracy & Freq-Sweep Profiler
 *
 * Performs on live ZCU102 silicon:
 *   1) Exact 10-image Golden Top-1 (10/10) + Top-5 (50/50) bit-exact logit verification.
 *   2) Deep 300 MHz cycle/memory/shared-fabric profiling (N=2, N=10, N=16) reading ALL
 *      hardware counters + per-image retire timestamps + all 16 V8_PROFILE_WORDS.
 *   3) TI INA226 18-rail DC power + steady-state & wall-clock FPS/GOPS/GOPS-per-W at:
 *      - 300.00 MHz (DIV0=15): Idle, Active Tight-Poll, Active Low-Poll (200 us service interval)
 *      - 281.25 MHz (DIV0=16), 264.71 MHz (DIV0=17), 250.00 MHz (DIV0=18),
 *        225.00 MHz (DIV0=20), 204.55 MHz (DIV0=22): exact 10-img golden check + Idle + Active
 *      - 0.00 MHz (CLKACT=0): true silicon static floor
 *   4) Restores 300.00 MHz (DIV0=15) and re-verifies 10/10 Top-1 & 50/50 Top-5 exact logits.
 */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdint.h>
#include "screen_sha256.h"
#define SCREEN_ROUNDS 3u
#define SCREEN_WARMUP_CAMPAIGNS 128u
#define SCREEN_MEASURED_CAMPAIGNS 192u
#include "xparameters.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xil_io.h"
#include "xiicps.h"
#include "spikformer_regs.h"

#define REPORT_BASE_ADDR   0x0F200000u
#define REPORT_MAGIC_DONE  0x474F5057u  /* "GOPW" */
#define REPORT_MAX_TEXT    122880u
#define GOP_PER_IMAGE      3.823093

typedef struct {
    volatile uint32_t magic;
    volatile uint32_t stage;
    volatile uint32_t text_len;
    volatile uint32_t err_code;
    char text[REPORT_MAX_TEXT];
} ddr_report_t;

static ddr_report_t *const g_rep = (ddr_report_t *)(uintptr_t)REPORT_BASE_ADDR;
static uint32_t g_pos = 0;
static uint32_t g_report_overflow = 0;

static void rep_flush(void)
{
    g_rep->text_len = g_pos;
    Xil_DCacheFlushRange(REPORT_BASE_ADDR, (sizeof(ddr_report_t) + 63u) & ~63u);
}

static void rep_printf(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if ((size_t)n >= sizeof(buf)) { g_report_overflow=1; n=(int)(sizeof(buf)-1); }
    xil_printf("%s", buf);
    if (g_pos + (uint32_t)n < REPORT_MAX_TEXT - 1u) {
        memcpy(&g_rep->text[g_pos], buf, (size_t)n);
        g_pos += (uint32_t)n;
        g_rep->text[g_pos] = '\0';
    } else g_report_overflow=1;
}

static inline uint64_t rd_cntpct(void) { uint64_t v; __asm__ volatile("mrs %0, cntpct_el0" : "=r"(v)); return v; }
static inline uint32_t rd_cntfrq(void) { uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return (uint32_t)v; }

/* Bounds are explicit assumptions, not inferred from a CPU divider. */
#define V4_FCNT_MIN 99000000ull
#define V4_FCNT_MAX 101000000ull
#define V4_FPL_MAX  301000000ull
#define V4_TAIL_TICKS ((V4_FCNT_MAX*2ull)/1000ull)
static uint64_t g_start_before_host;

/* ISB after MRS keeps the following START write after the timestamp;
 * DSB/ISB before MRS makes sampling-end timestamps follow completed MMIO.
 * The memory clobber also prevents compiler movement across this boundary. */
static inline uint64_t rd_cntpct_ordered(void)
{
    uint64_t v;
    __asm__ volatile("dsb sy; isb; mrs %0, cntpct_el0; isb" : "=r"(v) :: "memory");
    return v;
}

static uint64_t v4_retire_lower_bound(uint64_t h0, uint64_t r13)
{
    /* Legal N<=16 campaigns are below 2^32 cycles; reject corrupt values.
     * Subtract one cycle to cover the preset/edge-count convention. */
    if (!r13 || r13>0xffffffffull) return 0;
    uint64_t dt=((r13-1ull)*V4_FCNT_MIN)/V4_FPL_MAX;
    if(h0>UINT64_MAX-dt) return 0;
    return h0+dt;
}

static uint32_t v4_host_offset(uint64_t host, uint64_t h0)
{
    return host>=h0 && host-h0<=UINT32_MAX ? (uint32_t)(host-h0) : UINT32_MAX;
}

static void delay_us(uint32_t us, uint32_t cntfrq)
{
    uint64_t t0 = rd_cntpct();
    uint64_t ticks = ((uint64_t)us * (uint64_t)cntfrq) / 1000000ull;
    while ((rd_cntpct() - t0) < ticks) { }
}

/* ---------------- Golden 10-Image Top-5 Reference ---------------- */
typedef struct {
    uint16_t idx;
    int16_t  logit;
} idx_logit_t;

static const idx_logit_t GOLDEN_T5[10][5] = {
    { {394, 312}, {390, 100}, {395, -13}, { 48, -24}, {  6, -50} },
    { {  0, 436}, {758, 274}, {391, 184}, {389, 181}, {395, 113} },
    { {  0, 239}, {621, 118}, {472,  75}, {391,  16}, {693,  -1} },
    { {  0, 465}, {389, 109}, {621,  87}, {391,  65}, { 36,  63} },
    { {  0, 472}, {621, 123}, {  1,  61}, {103,  58}, {758,  55} },
    { {  0, 414}, {389, 181}, {391, 165}, {150, 142}, {390, 116} },
    { {  0, 511}, {389, 207}, {394, 135}, {395,  90}, {997,  47} },
    { {  0, 506}, {389, 294}, {395, 189}, {394, 108}, {758, 104} },
    { {  0, 485}, {389, 225}, { 11,  91}, {621,  85}, { 50,  64} },
    { {  0, 509}, {389, 251}, { 11,  78}, {395,  75}, {997,  60} },
};

/* ---------------- TI INA226 18-Rail Driver ---------------- */
typedef struct {
    uint8_t     mux_ch;
    uint8_t     addr;
    uint32_t    r_shunt_uohm;
    const char *refdes;
    const char *rail;
    const char *domain;
} ina_rail_t;

static const ina_rail_t RAILS[] = {
    { 0, 0x40, 5000, "U76", "VCCPSINTFP",     "PS" },
    { 0, 0x41, 5000, "U77", "VCCPSINTLP",     "PS" },
    { 0, 0x42, 5000, "U78", "VCCPSAUX",       "PS" },
    { 0, 0x43, 5000, "U87", "VCCPSPLL",       "PS" },
    { 0, 0x44, 5000, "U85", "MGTRAVCC",       "PS" },
    { 0, 0x45, 5000, "U86", "MGTRAVTT",       "PS" },
    { 0, 0x46, 5000, "U93", "VCCO_PSDDR_504", "PS" },
    { 0, 0x47, 5000, "U88", "VCCOPS",         "PS" },
    { 0, 0x4A, 5000, "U15", "VCCOPS3",        "PS" },
    { 0, 0x4B, 5000, "U92", "VCCPSDDRPLL",    "PS" },
    { 1, 0x40, 2000, "U79", "VCCINT",         "PL" },
    { 1, 0x41, 5000, "U81", "VCCBRAM",        "PL" },
    { 1, 0x42, 5000, "U80", "VCCAUX",         "PL" },
    { 1, 0x43, 5000, "U84", "VCC1V2",         "PL" },
    { 1, 0x44, 5000, "U16", "VCC3V3",         "BOARD" },
    { 1, 0x45, 5000, "U65", "VADJ_FMC",       "PL" },
    { 1, 0x46, 5000, "U74", "MGTAVCC",        "PL" },
    { 1, 0x47, 5000, "U75", "MGTAVTT",        "PL" },
};
#define NUM_RAILS (sizeof(RAILS) / sizeof(RAILS[0]))

static XIicPs g_iic;
static int g_cur_mux = -1;
static uint32_t g_cntfrq_glob = 99990005u;

#define I2C0_BASE       0xFF020000u
#define RST_LPD_IOU2    0xFF5E0238u
#define I2C0_RST_BIT    (1u << 9)

static inline uint32_t i2c_rd(uint32_t off) { return Xil_In32(I2C0_BASE + off); }
static inline void     i2c_wr(uint32_t off, uint32_t v) { Xil_Out32(I2C0_BASE + off, v); }

static void i2c_hw_recover(void)
{
    uint32_t rst = Xil_In32(RST_LPD_IOU2);
    Xil_Out32(RST_LPD_IOU2, rst | I2C0_RST_BIT);
    delay_us(25u, g_cntfrq_glob);
    Xil_Out32(RST_LPD_IOU2, rst & ~I2C0_RST_BIT);
    delay_us(50u, g_cntfrq_glob);

    static XIicPs_Config i2c0_cfg = { "cdns,i2c-r1p14", 0xFF020000u, 99990005u, 0x4011u, 0xF9010000u, 0x3Du };
    XIicPs_CfgInitialize(&g_iic, &i2c0_cfg, i2c0_cfg.BaseAddress);
    XIicPs_SetSClk(&g_iic, 100000u);
    i2c_wr(XIICPS_TIME_OUT_OFFSET, 0xFFu);
    i2c_wr(XIICPS_IDR_OFFSET, XIICPS_IXR_ALL_INTR_MASK);
    i2c_wr(XIICPS_ISR_OFFSET, i2c_rd(XIICPS_ISR_OFFSET));
    g_cur_mux = -1;
}

static int i2c_wait_bus_idle_to(void)
{
    uint64_t t0 = rd_cntpct();
    uint64_t tmax = ((uint64_t)3000u * (uint64_t)g_cntfrq_glob) / 1000000ull;
    while ((i2c_rd(XIICPS_SR_OFFSET) & XIICPS_SR_BA_MASK) != 0u) {
        if ((rd_cntpct() - t0) > tmax) {
            i2c_hw_recover();
            return -1;
        }
    }
    return 0;
}

static int i2c_send_to(uint8_t addr, const uint8_t *buf, uint32_t len)
{
    if (i2c_wait_bus_idle_to() != 0) return -1;
    uint32_t cr = i2c_rd(XIICPS_CR_OFFSET) & (XIICPS_CR_DIV_A_MASK | XIICPS_CR_DIV_B_MASK);
    cr |= XIICPS_CR_ACKEN_MASK | XIICPS_CR_NEA_MASK | XIICPS_CR_MS_MASK;
    i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
    i2c_wr(XIICPS_ISR_OFFSET, i2c_rd(XIICPS_ISR_OFFSET));
    for (uint32_t i = 0; i < len; ++i) i2c_wr(XIICPS_DATA_OFFSET, (uint32_t)buf[i]);
    i2c_wr(XIICPS_ADDR_OFFSET, (uint32_t)addr);

    uint64_t t0 = rd_cntpct();
    uint64_t tmax = ((uint64_t)5000u * (uint64_t)g_cntfrq_glob) / 1000000ull;
    const uint32_t err_mask = XIICPS_IXR_NACK_MASK | XIICPS_IXR_ARB_LOST_MASK |
                              XIICPS_IXR_TX_OVR_MASK | XIICPS_IXR_TO_MASK;
    for (;;) {
        uint32_t isr = i2c_rd(XIICPS_ISR_OFFSET);
        if ((isr & err_mask) != 0u) {
            i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
            i2c_wr(XIICPS_ISR_OFFSET, isr);
            return -2;
        }
        if ((isr & XIICPS_IXR_COMP_MASK) != 0u) {
            i2c_wr(XIICPS_ISR_OFFSET, isr);
            i2c_wait_bus_idle_to();
            return 0;
        }
        if ((rd_cntpct() - t0) > tmax) { i2c_hw_recover(); return -3; }
    }
}

static int i2c_recv_to(uint8_t addr, uint8_t *buf, uint32_t len)
{
    if (i2c_wait_bus_idle_to() != 0) return -1;
    uint32_t cr = i2c_rd(XIICPS_CR_OFFSET) & (XIICPS_CR_DIV_A_MASK | XIICPS_CR_DIV_B_MASK);
    cr |= XIICPS_CR_ACKEN_MASK | XIICPS_CR_NEA_MASK | XIICPS_CR_MS_MASK | XIICPS_CR_RD_WR_MASK;
    i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
    i2c_wr(XIICPS_ISR_OFFSET, i2c_rd(XIICPS_ISR_OFFSET));
    i2c_wr(XIICPS_TRANS_SIZE_OFFSET, len);
    i2c_wr(XIICPS_ADDR_OFFSET, (uint32_t)addr);

    uint32_t got = 0;
    uint64_t t0 = rd_cntpct();
    uint64_t tmax = ((uint64_t)5000u * (uint64_t)g_cntfrq_glob) / 1000000ull;
    const uint32_t err_mask = XIICPS_IXR_NACK_MASK | XIICPS_IXR_ARB_LOST_MASK |
                              XIICPS_IXR_RX_OVR_MASK | XIICPS_IXR_RX_UNF_MASK | XIICPS_IXR_TO_MASK;
    for (;;) {
        uint32_t isr = i2c_rd(XIICPS_ISR_OFFSET);
        while (got < len && (i2c_rd(XIICPS_SR_OFFSET) & XIICPS_SR_RXDV_MASK) != 0u) {
            buf[got++] = (uint8_t)(i2c_rd(XIICPS_DATA_OFFSET) & 0xFFu);
        }
        if ((isr & err_mask) != 0u) {
            i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
            i2c_wr(XIICPS_ISR_OFFSET, isr);
            return -4;
        }
        if (got >= len && (isr & XIICPS_IXR_COMP_MASK) != 0u) {
            i2c_wr(XIICPS_ISR_OFFSET, isr);
            i2c_wait_bus_idle_to();
            return 0;
        }
        if ((rd_cntpct() - t0) > tmax) { i2c_hw_recover(); return -5; }
    }
}

static int mux_select(uint8_t ch)
{
    if (g_cur_mux == (int)ch) return 0;
    uint8_t cmd = (uint8_t)(0x04u | (ch & 0x03u));
    if (i2c_send_to(0x75, &cmd, 1u) != 0) { g_cur_mux = -1; return -2; }
    g_cur_mux = (int)ch;
    return 0;
}

static int ina_write16(uint8_t mux_ch, uint8_t addr, uint8_t reg, uint16_t val)
{
    if (mux_select(mux_ch) != 0) return -1;
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFFu) };
    return i2c_send_to(addr, buf, 3u);
}

static int ina_read16(uint8_t mux_ch, uint8_t addr, uint8_t reg, uint16_t *out)
{
    if (mux_select(mux_ch) != 0) return -1;
    uint8_t r = reg;
    uint8_t buf[2] = { 0, 0 };
    if (i2c_send_to(addr, &r, 1u) != 0) return -3;
    if (i2c_recv_to(addr, buf, 2u) != 0) return -5;
    *out = (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
    return 0;
}

static void ensure_mux_out_of_reset(uint32_t cntfrq)
{
    g_cur_mux = -1;
    if (mux_select(0) == 0) return;
    uint8_t reg, val_out = 0xFF, val_cfg = 0xFF;
    reg = 0x02;
    if (i2c_send_to(0x20, &reg, 1u) == 0) i2c_recv_to(0x20, &val_out, 1u);
    reg = 0x06;
    if (i2c_send_to(0x20, &reg, 1u) == 0) i2c_recv_to(0x20, &val_cfg, 1u);
    uint8_t cmd_out[2] = { 0x02, (uint8_t)(val_out | 0x20u) };
    uint8_t cmd_cfg[2] = { 0x06, (uint8_t)(val_cfg & ~0x20u) };
    i2c_send_to(0x20, cmd_out, 2u);
    i2c_send_to(0x20, cmd_cfg, 2u);
    delay_us(5000, cntfrq);
    g_cur_mux = -1;
}

/* ---------------- PL Shell & Campaign Helpers ---------------- */
#define IMG_STRIDE                0x00031000u
#define CAMPAIGN_BASE             0x10000000u

#define REG_OWNER_CYCLES_LO       0x068u
#define REG_DDR_BYTES_LO          0x088u
#define REG_IMAGE_BASE1           0x09Cu
#define REG_RESULT_CTX_SEL        0x0A0u
#define REG_SCHEDULER_CYCLES_LO   0x0CCu
#define REG_V8_DIAG_CAPS          0x108u
#define REG_V8_RESULT_BP          0x114u
#define REG_V8_LOAN_ACTIVE        0x118u
#define REG_V8_LOAN_ENTRIES       0x11Cu
#define REG_V8_PROFILE_MAGIC      0x120u
#define REG_V8_PROFILE_VERSION    0x124u
#define REG_V8_PROFILE_STATUS     0x128u
#define REG_V8_PROFILE_WORDS      0x140u
#define REG_HP0_WINDOW_DEPTH      0x220u
#define REG_HP0_WINDOW_PEAK       0x224u
#define REG_HP0_WINDOW_GT2_CYCLES 0x228u

static uint32_t g_nonce   = 0x60010000u;
static uint32_t g_cfg_f23 = 31u;
static uint32_t g_cfg_tf  = 1u;
static uint32_t g_cfg_cnt = 16u;

static inline uint32_t pl_rd(uint32_t off) { return Xil_In32(SPK_CTRL_BASE + off); }
static inline void     pl_wr(uint32_t off, uint32_t v) { Xil_Out32(SPK_CTRL_BASE + off, v); }
static inline uint64_t pl_rd64(uint32_t off_lo)
{
    uint32_t lo = pl_rd(off_lo);
    uint32_t hi = pl_rd(off_lo + 4u);
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

static void pl_clear_and_cfg(uint32_t f23_mask, uint32_t tf_scope)
{
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_CLEAR);
    uint32_t g = 0;
    while ((pl_rd(SPK_REG_STATUS) & 1u) == 0u && ++g < 2000000u) { }
    pl_wr(SPK_REG_V8_F23_MASK, f23_mask);
    pl_wr(SPK_REG_TF_SUPPORT_SCOPE, tf_scope);
}

/* Exact 10-image Golden Top-1 & Top-5 verification */
static int verify_golden10(const char *tag, uint32_t cntfrq)
{
    pl_clear_and_cfg(31u, 1u);
    uint32_t last = CAMPAIGN_BASE + 9u * IMG_STRIDE;
    pl_wr(SPK_REG_V8_IMAGE_STRIDE, IMG_STRIDE);
    pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
    pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(10u));
    pl_wr(SPK_REG_IMAGE_BASE, CAMPAIGN_BASE);
    pl_wr(SPK_REG_RUN_NONCE, ++g_nonce);
    uint32_t g = 0;
    while ((pl_rd(SPK_REG_STATUS) & 1u) == 0u && ++g < 2000000u) { }

    uint64_t t0 = rd_cntpct();
    uint64_t tmax = (uint64_t)cntfrq * 2ull;
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_START);

    uint32_t got = 0, t1_ok = 0, t5_ok = 0;
    for (;;) {
        uint32_t head = pl_rd(SPK_REG_V8_RESULT_HEAD);
        if ((head & 1u) != 0u) {
            uint32_t img = (head >> 16) & 0xFFu;
            uint32_t gen = (head >> 8) & 0xFFu;
            uint32_t i1  = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
            int32_t  l1  = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
            if (img < 10u) {
                if (i1 == (uint32_t)GOLDEN_T5[img][0].idx && l1 == (int32_t)GOLDEN_T5[img][0].logit) {
                    ++t1_ok;
                } else {
                    rep_printf("  MISMATCH_T1[%s] img=%u got=%u:%d exp=%u:%d\n",
                               tag, img, i1, (int)l1, GOLDEN_T5[img][0].idx, GOLDEN_T5[img][0].logit);
                }
                for (uint32_t k = 0; k < 5u; ++k) {
                    pl_wr(SPK_REG_TOP5_SELECT, k);
                    uint32_t ik = pl_rd(SPK_REG_TOP5_INDEX) & 0xFFFFu;
                    int32_t  lk = (int32_t)pl_rd(SPK_REG_TOP5_LOGIT);
                    if (ik == (uint32_t)GOLDEN_T5[img][k].idx && lk == (int32_t)GOLDEN_T5[img][k].logit) {
                        ++t5_ok;
                    } else {
                        rep_printf("  MISMATCH_T5[%s] img=%u k=%u got=%u:%d exp=%u:%d\n",
                                   tag, img, k, ik, (int)lk, GOLDEN_T5[img][k].idx, GOLDEN_T5[img][k].logit);
                    }
                }
            }
            pl_wr(SPK_REG_V8_RESULT_POP, (img << 16) | (gen << 8) | 1u);
            ++got;
        }
        if (got >= 10u) {
            uint32_t cs = pl_rd(SPK_REG_V8_CAMPAIGN_STATUS);
            if ((cs & 0x88u) == 0x88u) break;
        }
        if ((rd_cntpct() - t0) > tmax) break;
    }
    uint32_t flt = pl_rd(SPK_REG_FAULT_CODE);
    uint64_t cyc = pl_rd64(SPK_REG_TOTAL_CYCLES_LO);
    int pass = (got == 10u && t1_ok == 10u && t5_ok == 50u && flt == 0u);
    rep_printf("VERIFY10[%s]: %s got=%u/10 top1=%u/10 top5=%u/50 fault=0x%08x total_cyc=%u\n",
               tag, pass ? "PASS" : "FAIL", got, t1_ok, t5_ok, flt, (uint32_t)cyc);
    rep_flush();
    return pass ? 0 : -1;
}

static int run_profiled_campaign(const char *label, uint32_t n_imgs, uint32_t use_campaign,
                                 uint32_t f23_mask, uint32_t tf_scope, uint32_t cntfrq)
{
    uint64_t retire_cyc[16];
    uint32_t top1_idx[16];
    int32_t  top1_log[16];
    memset(retire_cyc, 0, sizeof(retire_cyc));
    memset(top1_idx, 0, sizeof(top1_idx));
    memset(top1_log, 0, sizeof(top1_log));

    pl_clear_and_cfg(f23_mask, tf_scope);

    if (use_campaign) {
        uint32_t last = CAMPAIGN_BASE + (n_imgs - 1u) * IMG_STRIDE;
        pl_wr(SPK_REG_V8_IMAGE_STRIDE, IMG_STRIDE);
        pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
        pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(n_imgs));
        pl_wr(SPK_REG_IMAGE_BASE, CAMPAIGN_BASE);
    } else {
        pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, 0u);
        pl_wr(SPK_REG_IMAGE_BASE, CAMPAIGN_BASE);
        pl_wr(REG_IMAGE_BASE1, CAMPAIGN_BASE + IMG_STRIDE);
    }
    pl_wr(SPK_REG_RUN_NONCE, ++g_nonce);
    uint32_t g = 0;
    while ((pl_rd(SPK_REG_STATUS) & 1u) == 0u && ++g < 2000000u) { }

    uint64_t t0 = rd_cntpct();
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_START);

    uint32_t got = 0;
    uint64_t tmax = (uint64_t)cntfrq * 2ull;
    if (use_campaign) {
        for (;;) {
            uint32_t head = pl_rd(SPK_REG_V8_RESULT_HEAD);
            if ((head & 1u) != 0u) {
                uint32_t img = (head >> 16) & 0xFFu;
                uint32_t gen = (head >> 8) & 0xFFu;
                uint64_t rcyc = pl_rd64(SPK_REG_V8_RESULT_CYCLES_LO);
                uint32_t t1i = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
                int32_t  t1l = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
                pl_wr(SPK_REG_V8_RESULT_POP, (img << 16) | (gen << 8) | 1u);
                if (img < 16u) {
                    retire_cyc[img] = rcyc;
                    top1_idx[img]   = t1i;
                    top1_log[img]   = t1l;
                }
                ++got;
            }
            if (got >= n_imgs) {
                uint32_t cs = pl_rd(SPK_REG_V8_CAMPAIGN_STATUS);
                if ((cs & 0x88u) == 0x88u) break;
            }
            if ((rd_cntpct() - t0) > tmax) break;
        }
    } else {
        for (;;) {
            uint32_t st = pl_rd(SPK_REG_STATUS);
            if ((st & (1u << 2)) != 0u && (st & (1u << 20)) != 0u) {
                pl_wr(REG_RESULT_CTX_SEL, 0u);
                top1_idx[0] = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
                top1_log[0] = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
                pl_wr(REG_RESULT_CTX_SEL, 1u);
                top1_idx[1] = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
                top1_log[1] = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
                got = 2u;
                break;
            }
            if ((rd_cntpct() - t0) > tmax) break;
        }
    }
    uint64_t t1 = rd_cntpct();
    delay_us(5u, cntfrq);

    uint32_t status     = pl_rd(SPK_REG_STATUS);
    uint32_t fault      = pl_rd(SPK_REG_FAULT_CODE);
    uint32_t caps       = pl_rd(SPK_REG_CAPABILITIES);
    uint32_t diag_caps  = pl_rd(REG_V8_DIAG_CAPS);
    uint32_t f23_act    = pl_rd(SPK_REG_V8_F23_ACTIVE_MASK);
    uint32_t tf_act     = pl_rd(SPK_REG_TF_SUPPORT_ACTIVE);

    uint64_t tot_cyc    = pl_rd64(SPK_REG_TOTAL_CYCLES_LO);
    uint64_t pre_cyc    = pl_rd64(SPK_REG_PRELOAD_CYCLES_LO);
    uint64_t conv_cyc   = pl_rd64(SPK_REG_CONV_CYCLES_LO);
    uint64_t hoff_cyc   = pl_rd64(SPK_REG_HANDOFF_CYCLES_LO);
    uint64_t tf_cyc     = pl_rd64(SPK_REG_TRANS_CYCLES_LO);
    uint64_t own_cyc    = pl_rd64(REG_OWNER_CYCLES_LO);
    uint64_t axiw_cyc   = pl_rd64(SPK_REG_AXI_WAIT_CYCLES_LO);
    uint64_t sched_cyc  = pl_rd64(REG_SCHEDULER_CYCLES_LO);
    uint64_t ddr_bytes  = pl_rd64(REG_DDR_BYTES_LO);

    uint32_t bursts     = pl_rd(SPK_REG_HP0_BURSTS);
    uint32_t beats      = pl_rd(SPK_REG_HP0_BEATS);
    uint32_t r_gaps     = pl_rd(SPK_REG_HP0_GAPS);
    uint32_t r_bp       = pl_rd(SPK_REG_HP0_BACKPRESSURE);
    uint32_t res_bp     = pl_rd(REG_V8_RESULT_BP);
    uint32_t loan_act   = pl_rd(REG_V8_LOAN_ACTIVE);
    uint32_t loan_ent   = pl_rd(REG_V8_LOAN_ENTRIES);
    uint32_t hp_depth   = pl_rd(REG_HP0_WINDOW_DEPTH);
    uint32_t hp_peak    = pl_rd(REG_HP0_WINDOW_PEAK);
    uint32_t hp_gt2     = pl_rd(REG_HP0_WINDOW_GT2_CYCLES);

    uint32_t prof_mag   = pl_rd(REG_V8_PROFILE_MAGIC);
    uint32_t prof_ver   = pl_rd(REG_V8_PROFILE_VERSION);
    uint32_t prof_st    = pl_rd(REG_V8_PROFILE_STATUS);
    uint32_t pw[16];
    for (uint32_t w = 0; w < 16u; ++w) {
        pw[w] = pl_rd(REG_V8_PROFILE_WORDS + 4u * w);
    }

    uint32_t wall_us = (uint32_t)(((t1 - t0) * 1000000ull) / (uint64_t)cntfrq);
    rep_printf("\n--- PROFILE [%s] N=%u camp=%u f23=0x%02x tf=%u ---\n",
               label, n_imgs, use_campaign, f23_act, tf_act);
    rep_printf("STATUS=0x%08x FAULT=0x%08x GOT=%u WALL_US=%u CAPS=0x%08x DIAG_CAPS=0x%08x\n",
               status, fault, got, wall_us, caps, diag_caps);
    rep_printf("CYCLES: TOTAL=%u PRELOAD=%u CONV_LAST=%u HANDOFF_LAST=%u TF_LAST=%u OWNER=%u AXI_ARWAIT=%u SCHED=%u\n",
               (uint32_t)tot_cyc, (uint32_t)pre_cyc, (uint32_t)conv_cyc, (uint32_t)hoff_cyc,
               (uint32_t)tf_cyc, (uint32_t)own_cyc, (uint32_t)axiw_cyc, (uint32_t)sched_cyc);
    rep_printf("HP0_DDR: BYTES=%u BURSTS=%u BEATS=%u RVALID_GAPS=%u RREADY_BP=%u RESULT_BP=%u LOAN_CYC=%u LOAN_ENT=%u WIN_DEPTH=%u WIN_PEAK=%u WIN_GT2_CYC=%u\n",
               (uint32_t)ddr_bytes, bursts, beats, r_gaps, r_bp, res_bp, loan_act, loan_ent,
               hp_depth, hp_peak, hp_gt2);
    rep_printf("V8_PROF: MAGIC=0x%08x VER=0x%08x STATUS=0x%08x | TICK_TOT=%u C0_OP_BUSY=%u C1_OP_BUSY=%u C0_COPY=%u C1_COPY=%u C0_IDLE_GRANT=%u C1_IDLE_GRANT=%u UNOWNED_IDLE=%u C0_STG_NONOP=%u C1_STG_NONOP=%u\n",
               prof_mag, prof_ver, prof_st,
               pw[0], pw[1], pw[2], pw[3], pw[4], pw[5], pw[6], pw[7], pw[8], pw[9]);
    rep_printf("V8_CMDS: SUM_CONV=%u SUM_HANDOFF=%u SUM_TF=%u SUM_RESTORE=%u CMD_COUNT=%u SNAP_TOT=%u\n",
               pw[10], pw[11], pw[12], pw[13], pw[14], pw[15]);
    if (use_campaign) {
        rep_printf("RETIRE_CYC:");
        for (uint32_t k = 0; k < n_imgs && k < 16u; ++k) {
            rep_printf(" [%u]=%u", k, (uint32_t)retire_cyc[k]);
        }
        rep_printf("\n");
        if (n_imgs >= 14u && retire_cyc[13] > retire_cyc[1]) {
            uint32_t int_avg = (uint32_t)((retire_cyc[13] - retire_cyc[1]) / 12ull);
            rep_printf("STEADY_INTERIOR_CYC[1..13]=%u AVG16_CYC=%u\n",
                       int_avg, (uint32_t)(tot_cyc / (uint64_t)n_imgs));
        }
    }
    rep_flush();
    return (fault == 0u && got == n_imgs) ? 0 : -1;
}

/* ---------------- Continuous Campaign Loop for Power Measurement ---------------- */
static uint32_t g_camp_got     = 0u;
static uint32_t g_camp_running = 0u;
static uint32_t g_total_imgs   = 0u;
static uint32_t g_total_camps  = 0u;
static uint64_t g_total_cycs   = 0ull;
static uint64_t g_cur_r1       = 0ull;
static uint64_t g_cur_r13      = 0ull;
static uint64_t g_int12_cycs   = 0ull;
static uint32_t g_int12_cnt    = 0u;
static uint32_t g_fault_seen   = 0u;

static const uint32_t EXPECT_IDX[64]={14,42,52,57,456,73,106,137,152,175,267,161,192,205,256,257,286,291,317,335,358,362,379,424,424,428,432,502,524,643,488,527,551,576,528,593,594,651,656,968,715,425,583,765,784,541,433,570,814,821,531,854,859,916,923,927,933,945,972,437,992,993,997,987};
static const int32_t EXPECT_LOG[64]={421,412,424,494,-179,386,469,468,450,211,362,173,432,444,193,238,463,291,409,393,285,364,259,276,107,236,-8,-17,344,-214,105,270,411,424,191,472,438,97,242,169,100,-83,219,307,383,-36,88,39,470,420,408,413,228,257,265,449,486,358,354,428,428,492,-19,452};
static uint32_t g_sample_offset=0, g_sample_base=CAMPAIGN_BASE, g_check_sample=0, g_compare_errors=0, g_compare_count=0;

static void pl_start_continuous(void)
{
    uint32_t use_ring = (g_cfg_cnt > 16u && pl_rd(SPK_REG_STREAM_MAGIC) == SPK_STREAM_MAGIC_VALUE) ? 1u : 0u;
    uint32_t last = g_sample_base + (g_cfg_cnt - 1u) * IMG_STRIDE;
    pl_clear_and_cfg(g_cfg_f23, g_cfg_tf);
    if (use_ring) {
        pl_wr(SPK_REG_STREAM_CONFIG, SPK_STREAM_CFG(g_cfg_cnt, 1u));
        pl_wr(SPK_REG_STREAM_WRITE_SEQ, g_cfg_cnt);
        pl_wr(SPK_REG_V8_IMAGE_STRIDE, IMG_STRIDE);
        pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
        pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(16u));
    } else {
        pl_wr(SPK_REG_STREAM_CONFIG, 0u);
        pl_wr(SPK_REG_STREAM_WRITE_SEQ, 0u);
        pl_wr(SPK_REG_V8_IMAGE_STRIDE, IMG_STRIDE);
        pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
        pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(g_cfg_cnt));
    }
    pl_wr(SPK_REG_IMAGE_BASE, g_sample_base);
    pl_wr(SPK_REG_RUN_NONCE, ++g_nonce);
    uint32_t g = 0;
    while ((pl_rd(SPK_REG_STATUS) & 1u) == 0u && ++g < 2000000u) { }
    g_camp_got = 0u;
    g_cur_r1 = 0ull;
    g_cur_r13 = 0ull;
    g_camp_running = 1u;
    g_start_before_host = rd_cntpct_ordered();
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_START);
    __asm__ volatile("dsb sy; isb" ::: "memory");
}

static uint64_t g_cur_r1_host, g_cur_r13_host;

static void pl_service_and_rearm(int allow_rearm)
{
    if (!g_camp_running) return;
    while (g_camp_got < g_cfg_cnt) {
        uint32_t head = pl_rd(SPK_REG_V8_RESULT_HEAD);
        if ((head & 1u) == 0u) break;
        uint32_t img = (head >> 16) & 0xFFu;
        uint32_t gen = (head >> 8) & 0xFFu;
        if (img == 1u) { g_cur_r1 = pl_rd64(SPK_REG_V8_RESULT_CYCLES_LO); g_cur_r1_host = rd_cntpct_ordered(); }
        else if (img == (g_cfg_cnt - 3u)) { g_cur_r13 = pl_rd64(SPK_REG_V8_RESULT_CYCLES_LO); g_cur_r13_host = rd_cntpct_ordered(); }
        uint32_t got_idx=pl_rd(SPK_REG_TOP1_INDEX)&0xffffu;
        int32_t got_log=(int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
        if(g_check_sample){
            uint32_t expected=(g_sample_offset+img)%64u;
            if(img!=g_camp_got || got_idx!=EXPECT_IDX[expected] || got_log!=EXPECT_LOG[expected])g_compare_errors++;
            g_compare_count++;
        }
        pl_wr(SPK_REG_V8_RESULT_POP, (img << 16) | (gen << 8) | 1u);
        ++g_camp_got;
        ++g_total_imgs;
    }
    if (g_camp_got >= g_cfg_cnt) {
        uint32_t cs = pl_rd(SPK_REG_V8_CAMPAIGN_STATUS);
        if ((cs & 0x88u) == 0x88u) {
            uint64_t cyc = pl_rd64(SPK_REG_TOTAL_CYCLES_LO);
            uint32_t flt = pl_rd(SPK_REG_FAULT_CODE);
            if (flt != 0u) g_fault_seen = flt;
            g_total_cycs += cyc;
            if (g_cur_r13 > g_cur_r1 && g_cur_r1 > 0ull) {
                g_int12_cycs += (g_cur_r13 - g_cur_r1);
                ++g_int12_cnt;
            }
            ++g_total_camps;
            g_camp_running = 0u;
            if (allow_rearm && g_fault_seen == 0u) {
                pl_start_continuous();
            }
        }
    }
}

typedef struct {
    double sum_v;
    double sum_a;
    double sum_w;
    uint32_t ok_cnt;
    uint32_t err_cnt;
} rail_stat_t;

typedef struct {
    double ps_w;
    double pl_w;
    double pspl_w;
    double all_w;
    double vccint_w;
    double vccint_a;
    double vccbram_w;
} power_summary_t;

static void sample_ina(rail_stat_t stats[NUM_RAILS], uint32_t sweeps, int active_pl,
                       uint32_t poll_sleep_us, uint32_t cntfrq)
{
    memset(stats, 0, sizeof(rail_stat_t) * NUM_RAILS);
    for (uint32_t s = 0; s < sweeps; ++s) {
        for (size_t i = 0; i < NUM_RAILS; ++i) {
            if (active_pl) pl_service_and_rearm(1);
            uint16_t raw_sh = 0, raw_bus = 0;
            int rc1 = ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0x01, &raw_sh);
            if (active_pl && poll_sleep_us == 0u) pl_service_and_rearm(1);
            int rc2 = ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0x02, &raw_bus);
            if (active_pl) pl_service_and_rearm(1);

            if (rc1 == 0 && rc2 == 0) {
                double v_sh_uv = (double)((int16_t)raw_sh) * 2.5;
                double v_bus   = (double)raw_bus * 0.00125;
                double curr_a  = v_sh_uv / (double)RAILS[i].r_shunt_uohm;
                if (curr_a < 0.0) curr_a = 0.0;
                stats[i].sum_v += v_bus;
                stats[i].sum_a += curr_a;
                stats[i].sum_w += v_bus * curr_a;
                stats[i].ok_cnt += 1u;
            } else {
                stats[i].err_cnt += 1u;
            }
        }
        uint64_t t0 = rd_cntpct();
        uint64_t wticks = ((uint64_t)1000u * (uint64_t)cntfrq) / 1000000ull;
        while ((rd_cntpct() - t0) < wticks) {
            if (active_pl) pl_service_and_rearm(1);
            if (poll_sleep_us > 0u) delay_us(poll_sleep_us, cntfrq);
        }
    }
}

static power_summary_t summarize_ina(const char *tag, const rail_stat_t stats[NUM_RAILS])
{
    double ps_w = 0.0, pl_w = 0.0, all_w = 0.0;
    double vccint_w = 0.0, vccint_a = 0.0, vccbram_w = 0.0, psddr_w = 0.0, psfp_w = 0.0;
    uint32_t tot_ok = 0, tot_err = 0;
    for (size_t i = 0; i < NUM_RAILS; ++i) {
        double n = (stats[i].ok_cnt > 0) ? (double)stats[i].ok_cnt : 1.0;
        double a = stats[i].sum_a / n;
        double w = stats[i].sum_w / n;
        if (strcmp(RAILS[i].domain, "PS") == 0) ps_w += w;
        else if (strcmp(RAILS[i].domain, "PL") == 0) pl_w += w;
        all_w += w;
        if (strcmp(RAILS[i].rail, "VCCINT") == 0) { vccint_w = w; vccint_a = a; }
        if (strcmp(RAILS[i].rail, "VCCBRAM") == 0) vccbram_w = w;
        if (strcmp(RAILS[i].rail, "VCCO_PSDDR_504") == 0) psddr_w = w;
        if (strcmp(RAILS[i].rail, "VCCPSINTFP") == 0) psfp_w = w;
        tot_ok  += stats[i].ok_cnt;
        tot_err += stats[i].err_cnt;
    }
    int vi_w = (int)(vccint_w * 10000.0 + 0.5);
    int vi_a = (int)(vccint_a * 10000.0 + 0.5);
    int vb_w = (int)(vccbram_w * 10000.0 + 0.5);
    int pd_w = (int)(psddr_w * 10000.0 + 0.5);
    int pf_w = (int)(psfp_w * 10000.0 + 0.5);
    int ps_i = (int)(ps_w * 10000.0 + 0.5);
    int pl_i = (int)(pl_w * 10000.0 + 0.5);
    int pp_i = (int)((ps_w + pl_w) * 10000.0 + 0.5);
    int al_i = (int)(all_w * 10000.0 + 0.5);

    rep_printf("INA226_%s: VCCINT=%d.%04dW(%d.%04dA) VCCBRAM=%d.%04dW PSDDR=%d.%04dW PSFP=%d.%04dW | PS10=%d.%04dW PL7=%d.%04dW PS+PL=%d.%04dW ALL18=%d.%04dW [ok=%u err=%u]\n",
               tag,
               vi_w / 10000, vi_w % 10000, vi_a / 10000, vi_a % 10000,
               vb_w / 10000, vb_w % 10000, pd_w / 10000, pd_w % 10000, pf_w / 10000, pf_w % 10000,
               ps_i / 10000, ps_i % 10000, pl_i / 10000, pl_i % 10000,
               pp_i / 10000, pp_i % 10000, al_i / 10000, al_i % 10000,
               tot_ok, tot_err);
    rep_flush();

    power_summary_t out;
    out.ps_w      = ps_w;
    out.pl_w      = pl_w;
    out.pspl_w    = ps_w + pl_w;
    out.all_w     = all_w;
    out.vccint_w  = vccint_w;
    out.vccint_a  = vccint_a;
    out.vccbram_w = vccbram_w;
    return out;
}

static void measure_active_mode(const char *tag, double pl_freq_mhz, uint32_t f23_mask,
                                uint32_t tf_scope, uint32_t sweeps, uint32_t poll_sleep_us,
                                uint32_t cntfrq)
{
    g_cfg_f23 = f23_mask;
    g_cfg_tf  = tf_scope;
    g_cfg_cnt = 16u;

    g_total_imgs = 0u;
    g_total_camps = 0u;
    g_total_cycs = 0ull;
    g_int12_cycs = 0ull;
    g_int12_cnt  = 0u;
    g_fault_seen = 0u;
    pl_start_continuous();

    uint64_t wt0 = rd_cntpct();
    uint64_t wmax = (uint64_t)cntfrq * 2ull;
    while (g_total_camps < 4u && g_fault_seen == 0u && (rd_cntpct() - wt0) < wmax) {
        pl_service_and_rearm(1);
    }

    uint32_t i0 = g_total_imgs, c0 = g_total_camps, ic0 = g_int12_cnt;
    uint64_t cyc0 = g_total_cycs, icyc0 = g_int12_cycs;
    uint64_t t0 = rd_cntpct();

    static rail_stat_t st[NUM_RAILS];
    sample_ina(st, sweeps, 1, poll_sleep_us, cntfrq);

    /* Freeze the host-retired result count before ending the INA sampling window.
     * Results retired while draining below belong only to the cycle statistics,
     * not to this window's wall-clock numerator. */
    uint32_t i1 = g_total_imgs;
    uint64_t t1 = rd_cntpct();
    uint32_t window_imgs = i1 - i0;
    uint64_t window_ticks = t1 - t0;
    double wall_seconds = (double)window_ticks / (double)cntfrq;
    uint64_t dt0 = rd_cntpct();
    while (g_camp_running && (rd_cntpct() - dt0) < (uint64_t)cntfrq) {
        pl_service_and_rearm(0);
    }

    uint32_t d_imgs  = g_total_imgs - i0;
    uint32_t drain_imgs = g_total_imgs - i1;
    uint32_t d_camps = g_total_camps - c0;
    uint64_t d_cycs  = g_total_cycs - cyc0;
    uint32_t d_icnt  = g_int12_cnt - ic0;
    uint64_t d_icycs = g_int12_cycs - icyc0;
    /* Milliseconds are display-only; FPS uses the full-resolution counter. */
    uint32_t wall_ms = (uint32_t)((window_ticks * 1000ull) / (uint64_t)cntfrq);
    uint32_t avg_cyc_per_camp = (d_camps > 0u) ? (uint32_t)(d_cycs / (uint64_t)d_camps) : 0u;
    uint32_t avg_cyc_per_img  = avg_cyc_per_camp / 16u;
    uint32_t int_cyc_per_img  = (d_icnt > 0u) ? (uint32_t)(d_icycs / (12ull * (uint64_t)d_icnt)) : avg_cyc_per_img;

    rep_printf("ACTIVE_WIN_%s: camps=%u imgs=%u avg_camp16_cycles=%u avg_img_cycles=%u steady_int_cycles=%u wall_ms=%u fault=0x%08x window_imgs=%u window_ticks=%llu cntfrq=%u drain_imgs=%u\n",
               tag, d_camps, d_imgs, avg_cyc_per_camp, avg_cyc_per_img, int_cyc_per_img, wall_ms, g_fault_seen,
               window_imgs, (unsigned long long)window_ticks, cntfrq, drain_imgs);
    power_summary_t pw = summarize_ina(tag, st);

    if (avg_cyc_per_camp > 0u && pw.pspl_w > 0.1) {
        double steady_fps  = (16.0 * pl_freq_mhz * 1000000.0) / (double)avg_cyc_per_camp;
        double steady_gops = steady_fps * GOP_PER_IMAGE;
        double inf_fps     = (int_cyc_per_img > 0u) ? ((pl_freq_mhz * 1000000.0) / (double)int_cyc_per_img) : steady_fps;
        double inf_gops    = inf_fps * GOP_PER_IMAGE;
        double wall_fps    = (window_ticks > 0ull) ? ((double)window_imgs / wall_seconds) : 0.0;
        double wall_gops   = wall_fps * GOP_PER_IMAGE;

        int sf_i  = (int)(steady_fps * 100.0 + 0.5);
        int sg_i  = (int)(steady_gops * 100.0 + 0.5);
        int if_i  = (int)(inf_fps * 100.0 + 0.5);
        int ig_i  = (int)(inf_gops * 100.0 + 0.5);
        int wf_i  = (int)(wall_fps * 100.0 + 0.5);
        int eff_pspl_st  = (int)((steady_gops / pw.pspl_w) * 100.0 + 0.5);
        int eff_pspl_inf = (int)((inf_gops    / pw.pspl_w) * 100.0 + 0.5);
        int eff_all_st   = (int)((steady_gops / pw.all_w)  * 100.0 + 0.5);
        int eff_pl_st    = (int)((steady_gops / pw.pl_w)   * 100.0 + 0.5);
        int eff_pl_inf   = (int)((inf_gops    / pw.pl_w)   * 100.0 + 0.5);
        int eff_pspl_wl  = (int)((wall_gops   / pw.pspl_w) * 100.0 + 0.5);

        rep_printf("PERF_EFF_%s: freq=%d.%02dMHz steady16_FPS=%d.%02d(%d.%02dGOPS) inf_FPS=%d.%02d(%d.%02dGOPS) wall_FPS=%d.%02d | GOPSW_PSPL=%d.%02d(inf=%d.%02d wall=%d.%02d) GOPSW_ALL18=%d.%02d GOPSW_PL7=%d.%02d(inf=%d.%02d)\n",
                   tag,
                   (int)pl_freq_mhz, (int)((pl_freq_mhz - (double)(int)pl_freq_mhz) * 100.0 + 0.5),
                   sf_i / 100, sf_i % 100, sg_i / 100, sg_i % 100,
                   if_i / 100, if_i % 100, ig_i / 100, ig_i % 100,
                   wf_i / 100, wf_i % 100,
                   eff_pspl_st  / 100, eff_pspl_st  % 100,
                   eff_pspl_inf / 100, eff_pspl_inf % 100,
                   eff_pspl_wl  / 100, eff_pspl_wl  % 100,
                   eff_all_st   / 100, eff_all_st   % 100,
                   eff_pl_st    / 100, eff_pl_st    % 100,
                   eff_pl_inf   / 100, eff_pl_inf   % 100);
        rep_flush();
    }
}

/* ---------------- PS -> PL Clock, Unused-FPD Trim & Reset Control ---------------- */
#define CRL_APB_PL0_REF_CTRL  0xFF5E00C0u
#define CRL_APB_ADMA_REF_CTRL 0xFF5E00B8u
#define CRF_APB_VPLL_CTRL     0xFD1A0038u
#define CRF_APB_PLL_STATUS    0xFD1A0044u
#define CRF_APB_ACPU_CTRL     0xFD1A0060u
#define CRF_APB_GPU_REF_CTRL  0xFD1A0084u
#define CRF_APB_GDMA_REF_CTRL 0xFD1A00B8u
#define CRF_APB_DPDMA_REF_CTRL 0xFD1A00BCu
#define GPIO_DIRM_5           0xFF0A0344u
#define GPIO_OEN_5            0xFF0A0348u
#define GPIO_DATA_5           0xFF0A0054u

typedef struct {
    uint32_t vpll;
    uint32_t acpu;
    uint32_t gpu;
    uint32_t gdma;
    uint32_t dpdma;
    uint32_t adma;
} ps_clk_snap_t;

static void ps_trim_unused_clocks(ps_clk_snap_t *s, uint32_t cntfrq)
{
    s->vpll  = Xil_In32(CRF_APB_VPLL_CTRL);
    s->acpu  = Xil_In32(CRF_APB_ACPU_CTRL);
    s->gpu   = Xil_In32(CRF_APB_GPU_REF_CTRL);
    s->gdma  = Xil_In32(CRF_APB_GDMA_REF_CTRL);
    s->dpdma = Xil_In32(CRF_APB_DPDMA_REF_CTRL);
    s->adma  = Xil_In32(CRL_APB_ADMA_REF_CTRL);

    /* Gate unused GPU+PP0+PP1, FPD GDMA, DPDMA, LPD ADMA */
    Xil_Out32(CRF_APB_GPU_REF_CTRL,   s->gpu   & ~0x07000000u);
    Xil_Out32(CRF_APB_GDMA_REF_CTRL,  s->gdma  & ~0x01000000u);
    Xil_Out32(CRF_APB_DPDMA_REF_CTRL, s->dpdma & ~0x01000000u);
    Xil_Out32(CRL_APB_ADMA_REF_CTRL,  s->adma  & ~0x01000000u);

    /* Bypass & assert reset on unused Video PLL (VPLL) */
    Xil_Out32(CRF_APB_VPLL_CTRL, s->vpll | 0x00000008u);
    delay_us(10u, cntfrq);
    Xil_Out32(CRF_APB_VPLL_CTRL, s->vpll | 0x00000009u);

    /* Scale Cortex-A53 from 1200 MHz (DIV0=2) to 200 MHz (DIV0=12) */
    Xil_Out32(CRF_APB_ACPU_CTRL, (s->acpu & ~0x00003F00u) | (12u << 8));
    delay_us(100u, cntfrq);
}

static void ps_restore_clocks(const ps_clk_snap_t *s, uint32_t cntfrq)
{
    Xil_Out32(CRF_APB_ACPU_CTRL, s->acpu);
    if ((s->vpll & 0x00000001u) == 0u) {
        Xil_Out32(CRF_APB_VPLL_CTRL, (s->vpll | 0x00000008u) & ~0x00000001u);
        uint32_t g = 0;
        while ((Xil_In32(CRF_APB_PLL_STATUS) & 0x4u) == 0u && ++g < 100000u) { }
        Xil_Out32(CRF_APB_VPLL_CTRL, s->vpll);
    } else {
        Xil_Out32(CRF_APB_VPLL_CTRL, s->vpll);
    }
    Xil_Out32(CRF_APB_GPU_REF_CTRL,   s->gpu);
    Xil_Out32(CRF_APB_GDMA_REF_CTRL,  s->gdma);
    Xil_Out32(CRF_APB_DPDMA_REF_CTRL, s->dpdma);
    Xil_Out32(CRL_APB_ADMA_REF_CTRL,  s->adma);
    delay_us(100u, cntfrq);
}

static void set_pl_clock_div0(uint32_t div0, int clk_enable, uint32_t cntfrq)
{
    Xil_Out32(GPIO_DIRM_5, 0x80000000u);
    Xil_Out32(GPIO_OEN_5,  0x80000000u);
    Xil_Out32(GPIO_DATA_5, 0x00000000u);
    delay_us(100u, cntfrq);

    uint32_t val = ((clk_enable ? 1u : 0u) << 24) | (1u << 16) | ((div0 & 0x3Fu) << 8) | 0u;
    Xil_Out32(CRL_APB_PL0_REF_CTRL, val);
    delay_us(200u, cntfrq);

    if (clk_enable) {
        Xil_Out32(GPIO_DATA_5, 0x80000000u);
        delay_us(10000u, cntfrq);
    }
}

typedef struct {
    uint32_t    div0;
    double      freq_mhz;
    const char *name;
} freq_pt_t;

static const freq_pt_t FREQ_SWEEP[] = {
    { 16u, 281.2500, "281P25MHZ" },
    { 17u, 264.7059, "264P71MHZ" },
    { 18u, 250.0000, "250MHZ"    },
    { 20u, 225.0000, "225MHZ"    },
    { 22u, 204.5455, "204P55MHZ" },
};
#define NUM_FREQ_SWEEP 0u /* fixed 300 MHz audit */

static const freq_pt_t OVERDRIVE_SWEEP[] = {
    { 14u, 321.4286, "321P43MHZ" },
    { 13u, 346.1538, "346P15MHZ" },
};
#define NUM_OVERDRIVE_SWEEP 0u /* fixed 300 MHz audit */


/* Sample only inside the settled middle of a campaign. 0x4327 gives four
 * averages of 1.1ms bus + 1.1ms shunt conversions: at an arbitrary read the
 * oldest contributing sample can be almost 17.6ms old. Require 20ms after
 * retirement #1, and 2ms before retirement #13. Rotate rail order each run.
 * This is an estimate of steady active power, not an integrated energy trace.
 */
static int measure_steady(uint32_t round, uint32_t campaigns, uint32_t cntfrq)
{
    static rail_stat_t stats[NUM_RAILS];
    memset(stats, 0, sizeof(stats));
    uint32_t accepted=0, rejected=0, errors=0;
    uint64_t valid_cycles=0, sample_ticks=0;
    static struct window_record {uint64_t cycles,h0,r13;uint32_t h1,a,b,h13,valid,fault,bp;} records[192];
    if(campaigns>192)return 1;
    memset(records,0,sizeof(records));
    g_cfg_f23=31u; g_cfg_tf=1u; g_cfg_cnt=(pl_rd(SPK_REG_STREAM_MAGIC)==SPK_STREAM_MAGIC_VALUE)?32u:16u;
    uint32_t intervals_per_camp = g_cfg_cnt - 4u;
    uint32_t max_off = (g_cfg_cnt <= 16u) ? 64u : (80u - g_cfg_cnt);
    g_total_imgs=0; g_total_camps=0; g_total_cycs=0;
    g_int12_cycs=0; g_int12_cnt=0; g_fault_seen=0;
    // Warm up with the same continuously rearmed resident workload. No UART
    // printing during warm-up or measured campaigns: logging must not change duty.
    for(uint32_t warm=0;warm<SCREEN_WARMUP_CAMPAIGNS;++warm){
        g_sample_offset=warm%max_off;g_sample_base=0x11000000u+g_sample_offset*IMG_STRIDE;
        pl_start_continuous();uint64_t wt=rd_cntpct();
        while(g_camp_running && rd_cntpct()-wt<cntfrq)pl_service_and_rearm(0);
        if(g_camp_running || g_fault_seen)return 1;
    }
    for (uint32_t c=0;c<campaigns;++c) {
        rail_stat_t local[NUM_RAILS];
        memset(local,0,sizeof(local));
        g_cur_r1_host=0; g_cur_r13_host=0;
        g_sample_offset=c%max_off;g_sample_base=0x11000000u+g_sample_offset*IMG_STRIDE;
        pl_start_continuous();
        uint64_t timeout=rd_cntpct();
        while (g_camp_running && g_camp_got<7u && rd_cntpct()-timeout<cntfrq) pl_service_and_rearm(0);
        while (g_camp_running && (!g_cur_r1_host || rd_cntpct()-g_cur_r1_host<((uint64_t)cntfrq*208ull)/10000ull) && rd_cntpct()-timeout<cntfrq) pl_service_and_rearm(0);
        if (!g_camp_running || g_camp_got<7u || !g_cur_r1_host) { errors++; break; }
        uint64_t sample_start=rd_cntpct_ordered();
        for (uint32_t j=0;j<NUM_RAILS;++j) {
            uint32_t i=(j+c+(round-1u)*192u)%NUM_RAILS;
            uint16_t sh=0,bus=0;
            pl_service_and_rearm(0);
            int a=ina_read16(RAILS[i].mux_ch,RAILS[i].addr,0x01,&sh);
            pl_service_and_rearm(0);
            int b=ina_read16(RAILS[i].mux_ch,RAILS[i].addr,0x02,&bus);
            pl_service_and_rearm(0);
            if (!a && !b) {
                double v=(double)bus*0.00125;
                double amp=(double)(int16_t)sh*2.5/(double)RAILS[i].r_shunt_uohm;
                if(amp<0)amp=0;
                local[i].sum_v=v;local[i].sum_a=amp;local[i].sum_w=v*amp;local[i].ok_cnt=1;
            } else {local[i].err_cnt=1;errors++;}
        }
        uint64_t sample_end=rd_cntpct_ordered();
        while(g_camp_running && rd_cntpct()-timeout<cntfrq) pl_service_and_rearm(0);
        uint32_t fault=pl_rd(SPK_REG_FAULT_CODE);
        uint64_t h0=g_start_before_host;
        uint64_t r13_lb=v4_retire_lower_bound(h0,g_cur_r13);
        int valid=!g_compare_errors && !g_camp_running && !fault && g_cur_r13>g_cur_r1 && g_cur_r1_host &&
            h0<=g_cur_r1_host && g_cur_r1_host<=sample_start && sample_start<sample_end &&
            sample_end<g_cur_r13_host && g_cur_r13_host-h0<UINT32_MAX &&
            sample_start>=g_cur_r1_host+(uint64_t)cntfrq*20u/1000u &&
            sample_end+(uint64_t)cntfrq*2u/1000u<=g_cur_r13_host &&
            sample_end<=r13_lb && r13_lb-sample_end>=V4_TAIL_TICKS;
        if(valid){
            accepted++;valid_cycles+=g_cur_r13-g_cur_r1;sample_ticks+=sample_end-sample_start;
            for(uint32_t i=0;i<NUM_RAILS;++i){
                stats[i].sum_v+=local[i].sum_v;stats[i].sum_a+=local[i].sum_a;
                stats[i].sum_w+=local[i].sum_w;stats[i].ok_cnt+=local[i].ok_cnt;stats[i].err_cnt+=local[i].err_cnt;
            }
        }else rejected++;
        records[c].cycles=g_cur_r13-g_cur_r1;records[c].h0=h0;records[c].r13=g_cur_r13;
        records[c].h1=v4_host_offset(g_cur_r1_host,h0);
        records[c].a=v4_host_offset(sample_start,h0);records[c].b=v4_host_offset(sample_end,h0);
        records[c].h13=v4_host_offset(g_cur_r13_host,h0);
        records[c].valid=valid;records[c].fault=fault;records[c].bp=pl_rd(0x114);
        if(fault || g_camp_running){errors++;break;}
    }
    for(uint32_t c=0;c<accepted+rejected;++c)rep_printf("SWIN r=%u c=%u ok=%u cyc=%llu h1=%u a=%u b=%u h13=%u fault=%u bp=%u h0=%llu r13=%llu\n",
        round,c,records[c].valid,records[c].cycles,records[c].h1,records[c].a,records[c].b,records[c].h13,records[c].fault,records[c].bp,records[c].h0,records[c].r13);
    char tag[32];snprintf(tag,sizeof(tag),"STEADY_R%u",round);
    power_summary_t power=summarize_ina(tag,stats);
    double fps=accepted?300000000.0*(double)intervals_per_camp*(double)accepted/(double)valid_cycles:0;
    double gops=fps*3.823092736;
    rep_printf("STEADY_SUMMARY r=%u accepted=%u rejected=%u errors=%u cycles=%llu intervals=%u sample_ticks=%llu cntfrq=%u fps_u=%llu gops_u=%llu pspl_uw=%llu eff_u=%llu\n",
        round,accepted,rejected,errors,valid_cycles,accepted*intervals_per_camp,sample_ticks,cntfrq,
        (unsigned long long)(fps*1000000+0.5),(unsigned long long)(gops*1000000+0.5),
        (unsigned long long)(power.pspl_w*1000000+0.5),
        (unsigned long long)(power.pspl_w>0?gops/power.pspl_w*1000000+0.5:0));
    for(uint32_t i=0;i<NUM_RAILS;++i)rep_printf("SRAIL r=%u i=%u name=%s domain=%s n=%u err=%u mean_uw=%llu\n",round,i,RAILS[i].rail,RAILS[i].domain,stats[i].ok_cnt,stats[i].err_cnt,(unsigned long long)(stats[i].ok_cnt?stats[i].sum_w/stats[i].ok_cnt*1000000+0.5:0));
    rep_printf("ENGINE_TOTAL magic=%08x total_cycles=%llu\n",pl_rd(0x300),pl_rd64(SPK_REG_TOTAL_CYCLES_LO));
    if(pl_rd(0x300)==0x454e4731u){
        rep_printf("ENGINE_DIAG ver=%08x status=%08x\n",pl_rd(0x304),pl_rd(0x308));
        for(uint32_t i=0;i<24;++i)rep_printf("ENGINE_WORD %u %u\n",i,pl_rd(0x310+i*4));
    }
    rep_flush();
    return errors || rejected || accepted!=campaigns;
}

static int v4_check_clocks(const char *phase)
{
    uint32_t acpu=Xil_In32(CRF_APB_ACPU_CTRL),apll=Xil_In32(0xFD1A0020u);
    uint32_t frac=Xil_In32(0xFD1A0028u),wprot=Xil_In32(0xFD1A0000u);
    uint32_t ddr=Xil_In32(0xFD1A0080u),topsw=Xil_In32(0xFD1A00C0u);
    uint32_t pl0=Xil_In32(CRL_APB_PL0_REF_CTRL),iopll=Xil_In32(0xFF5E0020u);
    uint32_t cntfrq=rd_cntfrq();
    int ok=acpu==0x03000100u && apll==0x00014800u && frac==0u && wprot==0u &&
        ddr==0x01000200u && topsw==0x01000203u && pl0==0x01010f00u &&
        iopll==0x00015a00u && cntfrq>=V4_FCNT_MIN && cntfrq<=V4_FCNT_MAX;
    rep_printf("V4_CLOCKS phase=%s acpu=%08x apll=%08x frac=%08x wprot=%08x ddr=%08x topsw=%08x pl0=%08x iopll=%08x cntfrq=%u ok=%u\n",
        phase,acpu,apll,frac,wprot,ddr,topsw,pl0,iopll,cntfrq,ok);
    return ok;
}


static int screen_payload_identity(void)
{
    char digest[65];
    screen_sha256((const uint8_t*)"abc",3,digest);
    int ok=!strcmp(digest,"ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    screen_sha256((const uint8_t*)"",0,digest);
    ok=ok && !strcmp(digest,"e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    rep_printf("SCREEN_HASH_SELFTEST ok=%u\n",ok);
    if(!ok)return 1;
    static const struct {const char *name;uint32_t address,bytes;const char *expected;} regions[]={
    {"STEM_W",0x1f040000u,3136u,"ce6f34e68c39b032b8a04527d3ce1b995bc505302f2499f703edc16575cc9b99"},
    {"STEM_B",0x1f041000u,128u,"84e52f9720c79ca01c6c66dbf34c305f61c5ef396f5e0df3a0f56b5bf31617e3"},
    {"CONV_W",0x20000000u,2074240u,"37b61b5671d848cdccda8504a54db98416946bc36fa32d0a5d996226c200c6cb"},
    {"CONV_B",0x201fc000u,7424u,"e9288546751be657dd604307f46c41e70c7c40797f1bb38228ac1b4b44430902"},
    {"TF_W",0x20200000u,6168960u,"036b66b8f6ebfbd655cf247aa0a919ff1b99f36d07133debac087f8f01d9394f"},
    {"TF_B",0x20800000u,83616u,"dfb5c71b2fa0625a11d95d63ba91196f8b99cd14c95b3163fcbacd042a799ae9"},
    {"BPC",0x24000000u,13642056u,"e96f603af36f9174f7aee2664d801a539d224d49480111040b1335267e6eb9b7"},
    {"CAMPAIGN10",0x10000000u,2007040u,"d5f1186678136dc11d1fd802674925990cc675a76fb73d8f283d5f90d7a8368e"},
    {"SAMPLE80",0x11000000u,16056320u,"65c6db9fe7faba64ee8975e136c04ec7c7337f84d81d569072d10df245c244ec"},
    };
    /* Existing run must be quiescent; never clear a live campaign to hash it.
     * bit0 is START-ready and may be 0 for a completed, uncleared campaign.
     * Use physical quiescence bit20 and exclude busy/fault/outstanding. */
    uint32_t status=pl_rd(SPK_REG_STATUS),fault=pl_rd(SPK_REG_FAULT_CODE);
    rep_printf("SCREEN_CACHE_QUIESCENT status=%08x fault=%08x\n",status,fault);
    if(!(status&(1u<<20)) || (status&0x2au) || fault)return 1;
    uint64_t total_start=rd_cntpct_ordered();
    for(uint32_t i=0;i<sizeof(regions)/sizeof(regions[0]);++i){
        Xil_DCacheInvalidateRange(regions[i].address,regions[i].bytes);
        __asm__ volatile("dsb sy; isb" ::: "memory");
        uint64_t begin=rd_cntpct_ordered();
        screen_sha256((const uint8_t*)(uintptr_t)regions[i].address,regions[i].bytes,digest);
        uint64_t end=rd_cntpct_ordered();
        ok=!strcmp(digest,regions[i].expected);
        rep_printf("SCREEN_PAYLOAD name=%s base=%08x bytes=%u sha256=%s ok=%u ticks=%llu\n",
            regions[i].name,regions[i].address,regions[i].bytes,digest,ok,(unsigned long long)(end-begin));
        rep_flush();
        if(!ok)return 1;
    }
    rep_printf("SCREEN_CACHE_VERIFIED regions=9 ticks=%llu\n",(unsigned long long)(rd_cntpct_ordered()-total_start));
    return 0;
}

int main(void)
{
    memset((void*)g_rep,0,sizeof(ddr_report_t));g_pos=0;g_rep->stage=1;rep_flush();
    uint32_t cntfrq=rd_cntfrq();g_cntfrq_glob=cntfrq;
    rep_printf("STEADY_PROTOCOL_V4_CLASS64_START_ANCHORED BUILD=%08x PL0=%08x CNTFRQ=%u GOP=3.823092736 power=P18_monitored nominal_hz=300000000\n",pl_rd(SPK_REG_BUILD_ID),Xil_In32(CRL_APB_PL0_REF_CTRL),cntfrq);
    rep_printf("V4_BOUNDS fcnt_min=99000000 fcnt_max=101000000 fpl_max=301000000 tail_ticks=202000 r13_bias=1 host_offsets=H0\n");
    if(!v4_check_clocks("BEGIN")){g_rep->err_code=1;g_rep->magic=REPORT_MAGIC_DONE;rep_flush();for(;;){}}
    memcpy((void*)(uintptr_t)(CAMPAIGN_BASE+10u*IMG_STRIDE),(const void*)(uintptr_t)CAMPAIGN_BASE,6u*IMG_STRIDE);
    Xil_DCacheFlushRange(CAMPAIGN_BASE,16u*IMG_STRIDE);
    i2c_hw_recover();ensure_mux_out_of_reset(cntfrq);
    int errors=0;
    for(uint32_t i=0;i<NUM_RAILS;++i){
        uint16_t cfg=0;
        if(ina_write16(RAILS[i].mux_ch,RAILS[i].addr,0,0x4327u))errors++;
        if(ina_read16(RAILS[i].mux_ch,RAILS[i].addr,0,&cfg) || cfg!=0x4327u)errors++;
        rep_printf("INA_CFG i=%u value=%04x\n",i,cfg);
    }
    delay_us(30000,cntfrq);
    if(verify_golden10("STEADY_INIT",cntfrq))errors++;
    run_profiled_campaign("STEADY_CAMP16",16,1,31,1,cntfrq);
    g_check_sample=1;
    for(uint32_t r=1;r<=SCREEN_ROUNDS && !errors;++r){g_rep->stage=20+r;rep_flush();errors+=measure_steady(r,SCREEN_MEASURED_CAMPAIGNS,cntfrq);}
    g_check_sample=0;g_sample_base=CAMPAIGN_BASE;
    rep_printf("REPRESENTATIVE_EXACT checks=%u mismatch=%u\n",g_compare_count,g_compare_errors);
    if(g_compare_errors)errors++;
    if(!v4_check_clocks("END"))errors++;
    if(verify_golden10("STEADY_FINAL",cntfrq))errors++;
    if(g_report_overflow)errors++;
    rep_printf("REPORT_STORAGE used=%u capacity=%u overflow=%u\n",g_pos,REPORT_MAX_TEXT,g_report_overflow);
    rep_printf("STEADY_COMPLETE errors=%u\n",errors);
    g_rep->stage=99;g_rep->err_code=errors+g_report_overflow;g_rep->magic=REPORT_MAGIC_DONE;rep_flush();
    for(;;){}
}
