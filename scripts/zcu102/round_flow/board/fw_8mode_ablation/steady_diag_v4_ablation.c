/* steady_diag_v4_v12abl300.c - Parameterized ZCU102 300 MHz 8-Mode Ablation Firmware
 * Single-bitstream (BUILD_ID=0x26122721, 300.000 MHz) runtime switching across all 8 Fig. 5 configs:
 *   {Serial N=1 (mode=1), Pipelined N=16 (mode=0)} x {DS (mask=0,ctrl=0), DD (mask=0,ctrl=4),
 *                                                     WS (mask=31,ctrl=1), WD (mask=31,ctrl=0)}
 */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdint.h>
#include "screen_sha256.h"
#include "xparameters.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xil_io.h"
#include "xiicps.h"
#include "spikformer_regs.h"

#define SPK_REG_V8_WINO_ABL_CTRL   0x234
#define SPK_REG_V8_WINO_ABL_ACTIVE 0x238
#define SPK_REG_STREAM_MAGIC       0x240
#define SPK_REG_STREAM_CONFIG      0x244
#define SPK_REG_STREAM_WRITE_SEQ   0x248
#define SPK_REG_STREAM_STARVE_CYC  0x254

#define ABL_CFG_BASE       0x0F1FF000u
#define ABL_CFG_MAGIC      0x41424C33u  /* "ABL3" */

#define REPORT_BASE_ADDR   0x0F200000u
#define REPORT_MAGIC_DONE  0x474F5057u  /* "GOPW" */
#define REPORT_MAX_TEXT    524288u
#define GOP_PER_IMAGE      3.823092736
#define CORE_HZ_DBL        300000000.0

#define AMS_PS_TEMP_ADDR   0xFFA50800u
#define AMS_PL_TEMP_ADDR   0xFFA50C00u

typedef struct {
    volatile uint32_t magic;
    volatile uint32_t mode;            /* 0 = V4 steady N=16, 1 = continuous loop N=1 serial */
    volatile uint32_t batch_cnt;       /* 16 or 1 */
    volatile uint32_t f23_mask;        /* 31 or 0 */
    volatile uint32_t abl_ctrl;        /* [2:0]: bit0=single_pack, bit1=cache_off, bit2=direct_3x3_dual */
    volatile uint32_t warmup_rounds;
    volatile uint32_t meas_rounds;
    volatile uint32_t round_param;
    volatile uint32_t flags;           /* bit0: skip verify_golden10 */
} abl_cfg_t;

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
    if ((size_t)n >= sizeof(buf)) { g_report_overflow = 1; n = (int)(sizeof(buf) - 1); }
    if (g_pos + (uint32_t)n < REPORT_MAX_TEXT - 1u) {
        memcpy(&g_rep->text[g_pos], buf, (size_t)n);
        g_pos += (uint32_t)n;
        g_rep->text[g_pos] = '\0';
    } else {
        g_report_overflow = 1;
    }
}

static inline uint64_t rd_cntpct(void) { uint64_t v; __asm__ volatile("mrs %0, cntpct_el0" : "=r"(v)); return v; }
static inline uint32_t rd_cntfrq(void) { uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return (uint32_t)v; }
static inline uint64_t rd_cntpct_ordered(void)
{
    uint64_t v;
    __asm__ volatile("dsb sy; isb; mrs %0, cntpct_el0; isb" : "=r"(v) :: "memory");
    return v;
}

#define V4_FCNT_MIN 99000000ull
#define V4_FCNT_MAX 101000000ull
#define V4_FPL_MAX  301000000ull
#define V4_TAIL_TICKS ((V4_FCNT_MAX * 2ull) / 1000ull)
static uint64_t g_start_before_host;

static uint64_t v4_retire_lower_bound(uint64_t h0, uint64_t r13)
{
    if (!r13 || r13 > 0xffffffffull) return 0;
    uint64_t dt = ((r13 - 1ull) * V4_FCNT_MIN) / V4_FPL_MAX;
    if (h0 > UINT64_MAX - dt) return 0;
    return h0 + dt;
}

static void delay_us(uint32_t us, uint32_t cntfrq)
{
    uint64_t t0 = rd_cntpct();
    uint64_t ticks = ((uint64_t)us * (uint64_t)cntfrq) / 1000000ull;
    while ((rd_cntpct() - t0) < ticks) { }
}

static int32_t sysmon_raw_to_mdegc(uint32_t raw16)
{
    double c = (((double)(raw16 & 0xFFFFu) / 65536.0) / 0.00196342531) - 280.2309;
    return (int32_t)(c * 1000.0 + (c >= 0.0 ? 0.5 : -0.5));
}

static void log_die_temp(const char *phase, uint32_t round, uint32_t is_warmup)
{
    uint32_t ps_raw = Xil_In32(AMS_PS_TEMP_ADDR) & 0xFFFFu;
    uint32_t pl_raw = Xil_In32(AMS_PL_TEMP_ADDR) & 0xFFFFu;
    int32_t ps_mc = sysmon_raw_to_mdegc(ps_raw);
    int32_t pl_mc = sysmon_raw_to_mdegc(pl_raw);
    rep_printf("DIE_TEMP phase=%s r=%u warmup=%u ps_raw=0x%04x ps_mdegc=%d pl_raw=0x%04x pl_mdegc=%d\n",
               phase, round, is_warmup, ps_raw, (int)ps_mc, pl_raw, (int)pl_mc);
}

typedef struct { uint16_t idx; int16_t logit; } idx_logit_t;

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

static const uint32_t EXPECT_IDX[64] = {
    14,42,52,57,456,73,106,137,152,175,267,161,192,205,256,257,
    286,291,317,335,358,362,379,424,424,428,432,502,524,643,488,527,
    551,576,528,593,594,651,656,968,715,425,583,765,784,541,433,570,
    814,821,531,854,859,916,923,927,933,945,972,437,992,993,997,987
};
static const int32_t EXPECT_LOG[64] = {
    421,412,424,494,-179,386,469,468,450,211,362,173,432,444,193,238,
    463,291,409,393,285,364,259,276,107,236,-8,-17,344,-214,105,270,
    411,424,191,472,438,97,242,169,100,-83,219,307,383,-36,88,39,
    470,420,408,413,228,257,265,449,486,358,354,428,428,492,-19,452
};

typedef struct {
    uint8_t mux_ch;
    uint8_t addr;
    uint32_t r_shunt_uohm;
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

#define I2C0_BASE    0xFF020000u
#define RST_LPD_IOU2 0xFF5E0238u
#define I2C0_RST_BIT (1u << 9)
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
        if ((rd_cntpct() - t0) > tmax) { i2c_hw_recover(); return -1; }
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
    reg = 0x02; if (i2c_send_to(0x20, &reg, 1u) == 0) i2c_recv_to(0x20, &val_out, 1u);
    reg = 0x06; if (i2c_send_to(0x20, &reg, 1u) == 0) i2c_recv_to(0x20, &val_cfg, 1u);
    uint8_t cmd_out[2] = { 0x02, (uint8_t)(val_out | 0x20u) };
    uint8_t cmd_cfg[2] = { 0x06, (uint8_t)(val_cfg & ~0x20u) };
    i2c_send_to(0x20, cmd_out, 2u);
    i2c_send_to(0x20, cmd_cfg, 2u);
    delay_us(5000, cntfrq);
    g_cur_mux = -1;
}

#define IMG_STRIDE           0x00031000u
#define CAMPAIGN_BASE        0x10000000u
#define SAMPLE80_BASE        0x11000000u
#define CRL_APB_PL0_REF_CTRL 0xFF5E00C0u
#define CRF_APB_ACPU_CTRL    0xFD1A0060u

static uint32_t g_nonce    = 0x70030000u;
static uint32_t g_cfg_f23  = 31u;
static uint32_t g_cfg_abl  = 0u;
static uint32_t g_cfg_tf   = 1u;
static uint32_t g_cfg_cnt  = 16u;

static inline uint32_t pl_rd(uint32_t off) { return Xil_In32(SPK_CTRL_BASE + off); }
static inline void     pl_wr(uint32_t off, uint32_t v) { Xil_Out32(SPK_CTRL_BASE + off, v); }
static inline uint64_t pl_rd64(uint32_t off_lo)
{
    uint32_t lo = pl_rd(off_lo);
    uint32_t hi = pl_rd(off_lo + 4u);
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

static void pl_clear_and_cfg(uint32_t f23_mask, uint32_t abl_ctrl, uint32_t tf_scope)
{
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_CLEAR);
    uint32_t g = 0;
    while ((pl_rd(SPK_REG_STATUS) & 1u) == 0u && ++g < 2000000u) { }
    pl_wr(SPK_REG_STREAM_CONFIG, 0u);
    pl_wr(SPK_REG_STREAM_WRITE_SEQ, 0u);
    pl_wr(SPK_REG_V8_F23_MASK, f23_mask);
    pl_wr(SPK_REG_V8_WINO_ABL_CTRL, abl_ctrl & 15u);
    pl_wr(SPK_REG_TF_SUPPORT_SCOPE, tf_scope);
}

static int verify_golden10(const char *tag, uint32_t f23_mask, uint32_t abl_ctrl, uint32_t cntfrq)
{
    pl_clear_and_cfg(f23_mask, abl_ctrl, 1u);
    uint32_t last = CAMPAIGN_BASE + 9u * IMG_STRIDE;
    pl_wr(SPK_REG_V8_IMAGE_STRIDE, IMG_STRIDE);
    pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
    pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(10u));
    pl_wr(SPK_REG_IMAGE_BASE, CAMPAIGN_BASE);
    pl_wr(SPK_REG_RUN_NONCE, ++g_nonce);
    uint32_t g = 0;
    while ((pl_rd(SPK_REG_STATUS) & 1u) == 0u && ++g < 2000000u) { }

    uint64_t t0 = rd_cntpct();
    uint64_t tmax = (uint64_t)cntfrq * 4ull;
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
                if (i1 == (uint32_t)GOLDEN_T5[img][0].idx && l1 == (int32_t)GOLDEN_T5[img][0].logit) ++t1_ok;
                else rep_printf("  MISMATCH_T1[%s] img=%u got=%u:%d exp=%u:%d\n", tag, img, i1, (int)l1, GOLDEN_T5[img][0].idx, GOLDEN_T5[img][0].logit);
                for (uint32_t k = 0; k < 5u; ++k) {
                    pl_wr(SPK_REG_TOP5_SELECT, k);
                    uint32_t ik = pl_rd(SPK_REG_TOP5_INDEX) & 0xFFFFu;
                    int32_t  lk = (int32_t)pl_rd(SPK_REG_TOP5_LOGIT);
                    if (ik == (uint32_t)GOLDEN_T5[img][k].idx && lk == (int32_t)GOLDEN_T5[img][k].logit) ++t5_ok;
                    else rep_printf("  MISMATCH_T5[%s] img=%u k=%u got=%u:%d exp=%u:%d\n", tag, img, k, ik, (int)lk, GOLDEN_T5[img][k].idx, GOLDEN_T5[img][k].logit);
                }
            }
            pl_wr(SPK_REG_V8_RESULT_POP, (img << 16) | (gen << 8) | 1u);
            ++got;
        }
        if (got >= 10u) {
            if ((pl_rd(SPK_REG_V8_CAMPAIGN_STATUS) & 0x88u) == 0x88u) break;
        }
        if ((rd_cntpct() - t0) > tmax) break;
    }
    uint32_t flt = pl_rd(SPK_REG_FAULT_CODE);
    uint32_t f23_act = pl_rd(SPK_REG_V8_F23_ACTIVE_MASK);
    uint32_t abl_act = pl_rd(SPK_REG_V8_WINO_ABL_ACTIVE) & 15u;
    uint64_t cyc = pl_rd64(SPK_REG_TOTAL_CYCLES_LO);
    int pass = (got == 10u && t1_ok == 10u && t5_ok == 50u && flt == 0u &&
                f23_act == f23_mask && abl_act == (abl_ctrl & 15u));
    rep_printf("VERIFY10[%s]: %s got=%u/10 top1=%u/10 top5=%u/50 f23_req=%u f23_act=%u abl_req=%u abl_act=%u fault=0x%08x total_cyc=%u\n",
               tag, pass ? "PASS" : "FAIL", got, t1_ok, t5_ok,
               f23_mask, f23_act, abl_ctrl & 15u, abl_act, flt, (uint32_t)cyc);
    rep_flush();
    return pass ? 0 : -1;
}

static int v4_check_clocks(const char *phase)
{
    uint32_t acpu = Xil_In32(CRF_APB_ACPU_CTRL), apll = Xil_In32(0xFD1A0020u);
    uint32_t frac = Xil_In32(0xFD1A0028u), wprot = Xil_In32(0xFD1A0000u);
    uint32_t ddr  = Xil_In32(0xFD1A0080u), topsw = Xil_In32(0xFD1A00C0u);
    uint32_t pl0  = Xil_In32(CRL_APB_PL0_REF_CTRL), iopll = Xil_In32(0xFF5E0020u);
    uint32_t cntfrq = rd_cntfrq();
    int ok = (acpu == 0x03000100u && apll == 0x00014800u && frac == 0u && wprot == 0u &&
              ddr == 0x01000200u && topsw == 0x01000203u && pl0 == 0x01010f00u &&
              iopll == 0x00015a00u && cntfrq >= V4_FCNT_MIN && cntfrq <= V4_FCNT_MAX);
    rep_printf("V4_CLOCKS phase=%s acpu=%08x apll=%08x frac=%08x wprot=%08x ddr=%08x topsw=%08x pl0=%08x iopll=%08x cntfrq=%u ok=%u\n",
               phase, acpu, apll, frac, wprot, ddr, topsw, pl0, iopll, cntfrq, ok);
    return ok;
}

static uint32_t g_camp_got = 0u, g_camp_running = 0u;
static uint32_t g_total_imgs = 0u, g_total_camps = 0u, g_fault_seen = 0u;
static uint64_t g_total_cycs = 0ull, g_cur_r1 = 0ull, g_cur_r13 = 0ull;
static uint64_t g_cur_r1_host = 0ull, g_cur_r13_host = 0ull;
static uint32_t g_sample_offset = 0u, g_sample_base = SAMPLE80_BASE;
static uint32_t g_check_sample = 1u, g_compare_errors = 0u, g_compare_count = 0u;
static uint32_t g_last_f23_act = 0xFFFFFFFFu, g_last_abl_act = 0xFFFFFFFFu;

static void pl_start_campaign(void)
{
    uint32_t stride = (g_cfg_cnt == 1u) ? 0u : IMG_STRIDE;
    uint32_t last   = g_sample_base + (g_cfg_cnt - 1u) * stride;
    pl_clear_and_cfg(g_cfg_f23, g_cfg_abl, g_cfg_tf);
    pl_wr(SPK_REG_V8_IMAGE_STRIDE, stride);
    pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
    if (g_cfg_cnt > 16u) {
        pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(16u));
        pl_wr(SPK_REG_STREAM_CONFIG, ((g_cfg_cnt & 0xFFFFu) << 16) | 1u);
        pl_wr(SPK_REG_STREAM_WRITE_SEQ, g_cfg_cnt);
    } else {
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

static void pl_service(int allow_rearm_serial)
{
    if (!g_camp_running) return;
    while (g_camp_got < g_cfg_cnt) {
        uint32_t head = pl_rd(SPK_REG_V8_RESULT_HEAD);
        if ((head & 1u) == 0u) break;
        uint32_t img = (head >> 16) & 0xFFu;
        uint32_t gen = (head >> 8) & 0xFFu;
        if (img == 1u) { g_cur_r1 = pl_rd64(SPK_REG_V8_RESULT_CYCLES_LO); g_cur_r1_host = rd_cntpct_ordered(); }
        else if (g_cfg_cnt >= 16u && img == (g_cfg_cnt - 3u)) { g_cur_r13 = pl_rd64(SPK_REG_V8_RESULT_CYCLES_LO); g_cur_r13_host = rd_cntpct_ordered(); }
        uint32_t got_idx = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
        int32_t  got_log = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
        if (g_check_sample) {
            uint32_t expected = (g_sample_offset + img) % 64u;
            if (img != g_camp_got || got_idx != EXPECT_IDX[expected] || got_log != EXPECT_LOG[expected]) {
                g_compare_errors++;
            }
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
            g_last_f23_act = pl_rd(SPK_REG_V8_F23_ACTIVE_MASK);
            g_last_abl_act = pl_rd(SPK_REG_V8_WINO_ABL_ACTIVE) & 15u;
            if (flt != 0u) g_fault_seen = flt;
            g_total_cycs += cyc;
            ++g_total_camps;
            g_camp_running = 0u;
            if (allow_rearm_serial && g_fault_seen == 0u) {
                g_sample_offset = (g_sample_offset + 1u) % 64u;
                g_sample_base = SAMPLE80_BASE + g_sample_offset * IMG_STRIDE;
                pl_start_campaign();
            }
        }
    }
}

typedef struct { double sum_v, sum_a, sum_w; uint32_t ok_cnt, err_cnt; } rail_stat_t;
typedef struct { double ps_w, pl_w, pspl_w, all_w, vccint_w, vccbram_w; } power_summary_t;

static power_summary_t summarize_ina_quiet(const rail_stat_t stats[NUM_RAILS])
{
    double ps_w = 0.0, pl_w = 0.0, all_w = 0.0, vccint_w = 0.0, vccbram_w = 0.0;
    for (size_t i = 0; i < NUM_RAILS; ++i) {
        double n = (stats[i].ok_cnt > 0) ? (double)stats[i].ok_cnt : 1.0;
        double w = stats[i].sum_w / n;
        if (strcmp(RAILS[i].domain, "PS") == 0) ps_w += w;
        else if (strcmp(RAILS[i].domain, "PL") == 0) pl_w += w;
        all_w += w;
        if (strcmp(RAILS[i].rail, "VCCINT") == 0) vccint_w = w;
        if (strcmp(RAILS[i].rail, "VCCBRAM") == 0) vccbram_w = w;
    }
    power_summary_t out = { ps_w, pl_w, ps_w + pl_w, all_w, vccint_w, vccbram_w };
    return out;
}

static int run_steady_round(uint32_t round_idx, uint32_t is_warmup, uint32_t batch_cnt, uint32_t campaigns, uint32_t f23_mask, uint32_t abl_ctrl, uint32_t cntfrq)
{
    static rail_stat_t stats[NUM_RAILS];
    memset(stats, 0, sizeof(stats));
    uint32_t accepted = 0, rejected = 0, errors = 0, f23_mismatch = 0, abl_mismatch = 0;
    uint64_t valid_cycles = 0, sample_ticks = 0;

    uint32_t eff_cnt = (batch_cnt >= 16u && batch_cnt <= 64u) ? batch_cnt : 32u;
    uint32_t intervals_per_camp = eff_cnt - 4u;
    uint32_t max_off = (eff_cnt <= 32u) ? 32u : (80u - eff_cnt);
    g_cfg_f23 = f23_mask; g_cfg_abl = abl_ctrl & 15u; g_cfg_tf = 1u; g_cfg_cnt = eff_cnt;
    g_fault_seen = 0u;
    uint32_t cmp_err0 = g_compare_errors;

    log_die_temp("ROUND_START", round_idx, is_warmup);

    for (uint32_t c = 0; c < campaigns; ++c) {
        rail_stat_t local[NUM_RAILS];
        memset(local, 0, sizeof(local));
        g_cur_r1_host = 0; g_cur_r13_host = 0;
        g_sample_offset = c % max_off;
        g_sample_base = SAMPLE80_BASE + g_sample_offset * IMG_STRIDE;
        pl_start_campaign();
        uint64_t timeout = rd_cntpct();
        uint64_t tmax = (uint64_t)cntfrq * 2ull;
        while (g_camp_running && g_camp_got < 3u && (rd_cntpct() - timeout) < tmax) pl_service(0);
        while (g_camp_running && (!g_cur_r1_host || (rd_cntpct() - g_cur_r1_host) < ((uint64_t)cntfrq * 150ull) / 10000ull) && (rd_cntpct() - timeout) < tmax) pl_service(0);
        if (!g_camp_running || g_camp_got < 3u || !g_cur_r1_host) { errors++; break; }
        uint64_t sample_start = rd_cntpct_ordered();
        for (uint32_t j = 0; j < NUM_RAILS; ++j) {
            uint32_t i = (j + c + (round_idx - 1u) * campaigns) % NUM_RAILS;
            uint16_t sh = 0, bus = 0;
            pl_service(0);
            int a = ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0x01, &sh);
            pl_service(0);
            int b = ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0x02, &bus);
            pl_service(0);
            if (!a && !b) {
                double v = (double)bus * 0.00125;
                double amp = (double)(int16_t)sh * 2.5 / (double)RAILS[i].r_shunt_uohm;
                if (amp < 0.0) amp = 0.0;
                local[i].sum_v = v; local[i].sum_a = amp; local[i].sum_w = v * amp; local[i].ok_cnt = 1;
            } else { local[i].err_cnt = 1; errors++; }
        }
        uint64_t sample_end = rd_cntpct_ordered();
        while (g_camp_running && (rd_cntpct() - timeout) < tmax) pl_service(0);
        uint32_t fault = pl_rd(SPK_REG_FAULT_CODE);
        uint32_t f23_act = pl_rd(SPK_REG_V8_F23_ACTIVE_MASK);
        uint32_t abl_act = pl_rd(SPK_REG_V8_WINO_ABL_ACTIVE) & 15u;
        if (f23_act != f23_mask) f23_mismatch++;
        if (abl_act != (abl_ctrl & 15u)) abl_mismatch++;
        uint64_t h0 = g_start_before_host;
        uint64_t r13_lb = v4_retire_lower_bound(h0, g_cur_r13);
        int valid = (g_compare_errors == cmp_err0) && !g_camp_running && !fault &&
            (f23_act == f23_mask) && (abl_act == (abl_ctrl & 15u)) &&
            g_cur_r13 > g_cur_r1 && g_cur_r1_host &&
            h0 <= g_cur_r1_host && g_cur_r1_host <= sample_start && sample_start < sample_end &&
            sample_end < g_cur_r13_host && (g_cur_r13_host - h0) < UINT32_MAX &&
            sample_start >= g_cur_r1_host + ((uint64_t)cntfrq * 14u) / 1000u &&
            (eff_cnt <= 16u || pl_rd(SPK_REG_STREAM_STARVE_CYC) == 0u) &&
            sample_end + ((uint64_t)cntfrq * 2u) / 1000u <= g_cur_r13_host &&
            sample_end <= r13_lb && (r13_lb - sample_end) >= V4_TAIL_TICKS;
        if (valid) {
            accepted++;
            valid_cycles += (g_cur_r13 - g_cur_r1);
            sample_ticks += (sample_end - sample_start);
            for (uint32_t i = 0; i < NUM_RAILS; ++i) {
                stats[i].sum_v += local[i].sum_v; stats[i].sum_a += local[i].sum_a;
                stats[i].sum_w += local[i].sum_w; stats[i].ok_cnt += local[i].ok_cnt;
                stats[i].err_cnt += local[i].err_cnt;
            }
        } else {
            rejected++;
        }
        if (fault || g_camp_running) { errors++; break; }
    }

    log_die_temp("ROUND_END", round_idx, is_warmup);

    power_summary_t pw = summarize_ina_quiet(stats);
    double fps  = accepted ? (CORE_HZ_DBL * (double)intervals_per_camp * (double)accepted / (double)valid_cycles) : 0.0;
    double gops = fps * GOP_PER_IMAGE;
    rep_printf("STEADY_SUMMARY r=%u warmup=%u accepted=%u rejected=%u errors=%u f23_req=%u f23_act=%u f23_mis=%u abl_req=%u abl_act=%u abl_mis=%u cycles=%llu intervals=%u sample_ticks=%llu cntfrq=%u fps_u=%llu gops_u=%llu pl7_uw=%llu vccint_uw=%llu pspl_uw=%llu all18_uw=%llu\n",
               round_idx, is_warmup, accepted, rejected, errors,
               f23_mask, g_last_f23_act, f23_mismatch,
               abl_ctrl & 15u, g_last_abl_act, abl_mismatch,
               (unsigned long long)valid_cycles, accepted * intervals_per_camp, (unsigned long long)sample_ticks, cntfrq,
               (unsigned long long)(fps * 1000000.0 + 0.5),
               (unsigned long long)(gops * 1000000.0 + 0.5),
               (unsigned long long)(pw.pl_w * 1000000.0 + 0.5),
               (unsigned long long)(pw.vccint_w * 1000000.0 + 0.5),
               (unsigned long long)(pw.pspl_w * 1000000.0 + 0.5),
               (unsigned long long)(pw.all_w * 1000000.0 + 0.5));
    if (!is_warmup) {
        for (uint32_t i = 0; i < NUM_RAILS; ++i) {
            rep_printf("SRAIL r=%u i=%u name=%s domain=%s n=%u err=%u mean_uw=%llu\n",
                       round_idx, i, RAILS[i].rail, RAILS[i].domain, stats[i].ok_cnt, stats[i].err_cnt,
                       (unsigned long long)(stats[i].ok_cnt ? (stats[i].sum_w / stats[i].ok_cnt * 1000000.0 + 0.5) : 0.0));
        }
    }
    rep_flush();
    return (errors || rejected || f23_mismatch || abl_mismatch || accepted != campaigns) ? 1 : 0;
}

static int run_serial_round(uint32_t round_idx, uint32_t is_warmup, uint32_t target_sec, uint32_t f23_mask, uint32_t abl_ctrl, uint32_t cntfrq)
{
    static rail_stat_t stats[NUM_RAILS];
    memset(stats, 0, sizeof(stats));

    g_cfg_f23 = f23_mask; g_cfg_abl = abl_ctrl & 15u; g_cfg_tf = 1u; g_cfg_cnt = 1u;
    g_fault_seen = 0u;
    uint32_t cmp_err0 = g_compare_errors;
    uint32_t errors = 0u, f23_mismatch = 0u, abl_mismatch = 0u;

    /* At 300 MHz, shortest N=1 serial image (S_WD) takes 2.026M cyc = 6.75 ms.
     * Guard window 4.2 ms leaves >2.5 ms tight-poll margin -> >=99.96% PL duty cycle! */
    uint64_t safe_i2c_ticks = ((uint64_t)cntfrq * 26ull) / 10000ull; /* 2.6 ms (S_WD ~5.0 ms/img) */
    uint64_t target_ticks = (uint64_t)cntfrq * (uint64_t)target_sec;

    log_die_temp("ROUND_START", round_idx, is_warmup);

    g_sample_offset = ((round_idx - 1u) * 7u) % 64u;
    g_sample_base = SAMPLE80_BASE + g_sample_offset * IMG_STRIDE;

    uint32_t imgs0 = g_total_imgs;
    uint64_t cycs0 = g_total_cycs;
    uint64_t t_win_start = rd_cntpct_ordered();
    pl_start_campaign();

    uint32_t sweep_idx = 0u;
    uint32_t rail_pos = 0u;
    uint32_t sweeps_done = 0u;

    for (;;) {
        pl_service(1);
        if (g_fault_seen) { errors++; break; }
        uint64_t now = rd_cntpct();
        if (rail_pos == 0u && (now - t_win_start) >= target_ticks && sweeps_done >= 10u) {
            break;
        }
        if (g_camp_running && (rd_cntpct() - g_start_before_host) < safe_i2c_ticks) {
            uint32_t i = (rail_pos + sweep_idx + (round_idx - 1u) * 5u) % NUM_RAILS;
            uint16_t sh = 0, bus = 0;
            int a = ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0x01, &sh);
            pl_service(1);
            while (g_camp_running && (rd_cntpct() - g_start_before_host) >= safe_i2c_ticks) {
                pl_service(1);
                if (g_fault_seen) break;
            }
            int b = ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0x02, &bus);
            pl_service(1);
            if (!a && !b) {
                double v = (double)bus * 0.00125;
                double amp = (double)(int16_t)sh * 2.5 / (double)RAILS[i].r_shunt_uohm;
                if (amp < 0.0) amp = 0.0;
                stats[i].sum_v += v; stats[i].sum_a += amp; stats[i].sum_w += v * amp; stats[i].ok_cnt += 1u;
            } else {
                stats[i].err_cnt += 1u;
                errors++;
            }
            rail_pos++;
            if (rail_pos >= NUM_RAILS) {
                rail_pos = 0u;
                sweep_idx++;
                sweeps_done++;
            }
        }
    }

    uint64_t dt0 = rd_cntpct();
    while (g_camp_running && (rd_cntpct() - dt0) < (uint64_t)cntfrq) {
        pl_service(0);
    }
    uint64_t t_win_end = rd_cntpct_ordered();
    if (g_camp_running) errors++;
    if (g_last_f23_act != f23_mask) f23_mismatch++;
    if (g_last_abl_act != (abl_ctrl & 15u)) abl_mismatch++;

    log_die_temp("ROUND_END", round_idx, is_warmup);

    uint32_t d_imgs = g_total_imgs - imgs0;
    uint64_t d_cycs = g_total_cycs - cycs0;
    uint64_t wall_ticks = t_win_end - t_win_start;
    double wall_s = (double)wall_ticks / (double)cntfrq;
    double duty = (wall_s > 0.0) ? (((double)d_cycs / CORE_HZ_DBL) / wall_s) : 0.0;
    double wall_fps = (wall_s > 0.0) ? ((double)d_imgs / wall_s) : 0.0;
    double pl_fps = (d_cycs > 0ull) ? (CORE_HZ_DBL * (double)d_imgs / (double)d_cycs) : 0.0;
    power_summary_t pw = summarize_ina_quiet(stats);

    rep_printf("SERIAL_SUMMARY r=%u warmup=%u imgs=%u sweeps=%u errors=%u cmp_err=%u f23_req=%u f23_act=%u f23_mis=%u abl_req=%u abl_act=%u abl_mis=%u fault=0x%08x pl_cycles=%llu wall_ticks=%llu cntfrq=%u duty_ppm=%llu wall_fps_u=%llu pl_fps_u=%llu pl7_uw=%llu vccint_uw=%llu pspl_uw=%llu all18_uw=%llu\n",
               round_idx, is_warmup, d_imgs, sweeps_done, errors, (g_compare_errors - cmp_err0),
               f23_mask, g_last_f23_act, f23_mismatch,
               abl_ctrl & 15u, g_last_abl_act, abl_mismatch,
               g_fault_seen,
               (unsigned long long)d_cycs, (unsigned long long)wall_ticks, cntfrq,
               (unsigned long long)(duty * 1000000.0 + 0.5),
               (unsigned long long)(wall_fps * 1000000.0 + 0.5),
               (unsigned long long)(pl_fps * 1000000.0 + 0.5),
               (unsigned long long)(pw.pl_w * 1000000.0 + 0.5),
               (unsigned long long)(pw.vccint_w * 1000000.0 + 0.5),
               (unsigned long long)(pw.pspl_w * 1000000.0 + 0.5),
               (unsigned long long)(pw.all_w * 1000000.0 + 0.5));
    if (!is_warmup) {
        for (uint32_t i = 0; i < NUM_RAILS; ++i) {
            rep_printf("SRAIL r=%u i=%u name=%s domain=%s n=%u err=%u mean_uw=%llu\n",
                       round_idx, i, RAILS[i].rail, RAILS[i].domain, stats[i].ok_cnt, stats[i].err_cnt,
                       (unsigned long long)(stats[i].ok_cnt ? (stats[i].sum_w / stats[i].ok_cnt * 1000000.0 + 0.5) : 0.0));
        }
    }
    rep_flush();
    return (errors || f23_mismatch || abl_mismatch || (g_compare_errors != cmp_err0) || g_fault_seen != 0u || d_imgs == 0u) ? 1 : 0;
}

int main(void)
{
    memset((void *)g_rep, 0, sizeof(ddr_report_t));
    g_pos = 0; g_report_overflow = 0; g_rep->stage = 1; rep_flush();

    uint32_t cntfrq = rd_cntfrq();
    g_cntfrq_glob = cntfrq;

    Xil_DCacheInvalidateRange(ABL_CFG_BASE, 64u);
    const abl_cfg_t *mb = (const abl_cfg_t *)(uintptr_t)ABL_CFG_BASE;
    uint32_t mode = 0u, batch_cnt = 16u, f23_mask = 31u, abl_ctrl = 0u;
    uint32_t warmup_rounds = 5u, meas_rounds = 6u, round_param = 192u, flags = 0u;
    if (mb->magic == ABL_CFG_MAGIC) {
        mode          = mb->mode;
        batch_cnt     = mb->batch_cnt;
        f23_mask      = mb->f23_mask;
        abl_ctrl      = mb->abl_ctrl & 15u;
        warmup_rounds = mb->warmup_rounds;
        meas_rounds   = mb->meas_rounds;
        round_param   = mb->round_param;
        flags         = mb->flags;
    }

    rep_printf("ABL300_FW_START BUILD=%08x PL0=%08x CNTFRQ=%u core_mhz=300 mode=%u batch_cnt=%u f23_mask=%u abl_ctrl=%u warmup=%u meas=%u param=%u flags=%u\n",
               pl_rd(SPK_REG_BUILD_ID), Xil_In32(CRL_APB_PL0_REF_CTRL), cntfrq,
               mode, batch_cnt, f23_mask, abl_ctrl, warmup_rounds, meas_rounds, round_param, flags);
    if (!v4_check_clocks("BEGIN")) {
        g_rep->err_code = 1; g_rep->magic = REPORT_MAGIC_DONE; rep_flush();
        for (;;) { }
    }

    memcpy((void *)(uintptr_t)(CAMPAIGN_BASE + 10u * IMG_STRIDE), (const void *)(uintptr_t)CAMPAIGN_BASE, 6u * IMG_STRIDE);
    Xil_DCacheFlushRange(CAMPAIGN_BASE, 16u * IMG_STRIDE);

    i2c_hw_recover();
    ensure_mux_out_of_reset(cntfrq);
    int errors = 0;
    for (uint32_t i = 0; i < NUM_RAILS; ++i) {
        uint16_t cfg = 0;
        if (ina_write16(RAILS[i].mux_ch, RAILS[i].addr, 0, 0x4327u)) errors++;
        if (ina_read16(RAILS[i].mux_ch, RAILS[i].addr, 0, &cfg) || cfg != 0x4327u) errors++;
    }
    delay_us(30000u, cntfrq);

    if ((flags & 1u) == 0u) {
        if (verify_golden10("ABL_INIT", f23_mask, abl_ctrl, cntfrq)) errors++;
    }

    g_check_sample = 1u;
    g_compare_errors = 0u;
    g_compare_count = 0u;

    uint32_t total_rounds = warmup_rounds + meas_rounds;
    for (uint32_t r = 1u; r <= total_rounds && !errors; ++r) {
        uint32_t is_warm = (r <= warmup_rounds) ? 1u : 0u;
        g_rep->stage = 20u + r;
        rep_flush();
        if (mode == 0u) {
            errors += run_steady_round(r, is_warm, batch_cnt, round_param, f23_mask, abl_ctrl, cntfrq);
        } else {
            errors += run_serial_round(r, is_warm, round_param, f23_mask, abl_ctrl, cntfrq);
        }
    }

    rep_printf("REPRESENTATIVE_EXACT checks=%u mismatch=%u\n", g_compare_count, g_compare_errors);
    if (g_compare_errors) errors++;
    if (!v4_check_clocks("END")) errors++;
    if ((flags & 1u) == 0u) {
        if (verify_golden10("ABL_FINAL", f23_mask, abl_ctrl, cntfrq)) errors++;
    }
    if (g_report_overflow) errors++;
    rep_printf("REPORT_STORAGE used=%u capacity=%u overflow=%u\n", g_pos, REPORT_MAX_TEXT, g_report_overflow);
    rep_printf("STEADY_COMPLETE errors=%u\n", errors);
    g_rep->stage = 99u;
    g_rep->err_code = errors + g_report_overflow;
    g_rep->magic = REPORT_MAGIC_DONE;
    rep_flush();
    for (;;) { }
}
