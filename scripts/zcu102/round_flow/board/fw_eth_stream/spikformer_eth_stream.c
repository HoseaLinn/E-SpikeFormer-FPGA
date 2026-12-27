/* spikformer_eth_stream.c - ZCU102 Bare-Metal Gigabit Ethernet (PS GEM3 RJ45)
 * Zero-Bubble Continuous Cross-Image Ring-Buffer Streaming Firmware (300 MHz).
 *
 * Hardware & Architecture:
 *   - PS GEM3 @ 0xFF0E0000 (MIO 64..77 RGMII -> TI DP83867IRPAP PHY -> RJ45 J73).
 *   - Direct bare-metal XEmacPs 512-entry RX / 64-entry TX DMA BD rings in
 *     Normal Non-Cacheable DDR (0x0E80_0000 .. 0x0EBF_FFFF).
 *   - Responds natively to ARP, ICMP Echo (ping), and Spikformer Reliable
 *     Sliding-Window UDP Streaming Protocol (UDP port 9999, magic "SPKE") —
 *     requiring ZERO third-party drivers (standard Python UDP socket on Windows).
 *   - 1,024-slot (196.0 MB) DDR Ring Buffer at 0x1000_0000 .. 0x1C3C_F000 mapped
 *     as Normal Non-Cacheable (NORM_NONCACHE | INNER_SHAREABLE) so incoming UDP
 *     slices copy straight from GEM3 RX buffers into PL's ring slot with zero
 *     intermediate copies and zero per-image DCacheFlush overhead.
 *   - Launches ONE single N = 50,000 continuous cross-image campaign on streaming-ring
 *     (REG_STREAM_MAGIC == 0x5354524D "STRM") so images 1..49,998 run with zero
 *     inter-campaign startup/drain bubbles (~239.28 FPS / ~914.81 GOPS live),
 *     while maintaining automatic 16-image ping-pong fallback for legacy bitstreams.
 */

#include <stdint.h>
#include <string.h>
#include "xil_types.h"
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_mmu.h"
#include "xil_printf.h"
#include "xemacps.h"
#include "xemacps_bdring.h"
#include "xiicps.h"
#include "spikformer_regs.h"

/* ---- Memory Map ---- */
#define NONCACHE_DMA_BASE      0x0E000000UL  /* 2 MB MMU block: 0x0E00_0000 .. 0x0E1F_FFFF (BDs + TX buffers) */
#define NONCACHE_DMA_BYTES     0x00200000UL
#define RX_BD_SPACE_ADDR       0x0E000000UL  /* 128 KB (2048 BDs) */
#define TX_BD_SPACE_ADDR       0x0E020000UL  /* 64 KB  (128 BDs) */
#define TERM_BD_RX_ADDR        0x0E03F000UL  /* 64 B */
#define TERM_BD_TX_ADDR        0x0E03F100UL  /* 64 B */
#define TX_PKT_BUF_BASE        0x0E040000UL  /* 128 * 2048 = 256 KB (Non-Cacheable) */
#define RX_PKT_BUF_BASE        0x0E200000UL  /* 2048 * 2048 = 4 MB (0x0E20_0000..0x0E5F_FFFF, Cacheable + batch dc ivac) */

#define RXBD_CNT               2048u
#define TXBD_CNT               128u
#define PKT_BUF_STRIDE         2048u

#define SPK_ETH_OVR_ADDR       0x0EFF0000UL
#define SPK_ETH_OVR_MAGIC      0x53504B45u   /* "SPKE" */

#define SPK_SUMMARY_ADDR       0x0F000000UL
#define SPK_SUMMARY_MAGIC      0x53504B38u   /* "SPK8" */
#define SPK_RESULTS_DDR_ADDR   0x0F010000UL  /* 55,000 * 12 B = 660,000 B (ends 0x0F0B1220) */
#define SPK_CUMHITS_DDR_ADDR   0x0F0C0000UL  /* 55,000 *  4 B = 220,000 B (ends 0x0F0F5B60) */
#define SPK_CYCLES_DDR_ADDR    0x0F100000UL
#define SPK_LABELS_DDR_ADDR    0x0F110000UL  /* 55,000 *  2 B = 110,000 B (ends 0x0F12ADB0) */
#define SPK_IMGCYC64_DDR_ADDR  0x0F140000UL  /* 55,000 *  8 B = 440,000 B (ends 0x0F1AB6C0) */
#define SPK_PWR_TELEM_DDR_ADDR 0x0F1B0000UL  /* 64 B hdr + 2048 * 128 B = 256.06 KB (ends 0x0F1F0040) */
#define NONCACHE_SUMMARY_BASE  0x0F000000UL  /* 2 MB MMU block: 0x0F00_0000 .. 0x0F1F_FFFF */

#define SPK_PWR_MAGIC          0x50575231u   /* "PWR1" */
#define SPK_PWR_VERSION        1u
#define SPK_PWR_MAX_RECORDS    2048u
#define SPK_PWR_NUM_RAILS      18u
#define SPK_PWR_PERIOD_MS      1000u
#define SPK_PWR_STEP_MS        25u           /* 36 I2C micro-steps * 25 ms = 900 ms per 1.00 Hz sweep */

/* ---- ZynqMP PS I2C0 (INA226 PMBus) & AMS SYSMON Constants ---- */
#define I2C0_BASE              0xFF020000UL
#define RST_LPD_IOU2           0xFF5E0238UL
#define I2C0_RST_BIT           (1u << 9)
#define AMS_PS_TEMP_ADDR       0xFFA50800UL  /* Xilinx UG580/xsysmonpsu PS die temp */
#define AMS_PL_TEMP_ADDR       0xFFA50C00UL  /* Xilinx UG580/xsysmonpsu PL die temp */

#define RING_DDR_BASE          0x10000000UL
#define RING_NONCACHE_END      0x1F000000UL  /* 240 MB = 120 x 2MB MMU blocks */
#define IMAGE_BYTES            0x00031000u   /* 200,704 B */
#define RING_SLOTS             1024u         /* Power of 2: 1024 * 200,704 = 196.0 MB */
#define RING_SLOT_MASK         (RING_SLOTS - 1u)
#define RING_DDR_LAST          (RING_DDR_BASE + (uint32_t)(RING_SLOTS - 1u) * IMAGE_BYTES) /* 0x1C3CF000 */

#define MAX_RECORDED_IMAGES    55000u

/* ---- Image UDP Slice Geometry ---- */
#define IMG_CHUNK_STRIDE       1408u         /* 22 * 64B cacheline-aligned */
#define IMG_CHUNKS_PER_IMAGE   143u          /* 142 * 1408 + 1 * 768 = 200,704 B */
#define IMG_LAST_CHUNK_BYTES   768u
#define RX_WIN_IMAGES          32u
#define RX_WIN_MASK            (RX_WIN_IMAGES - 1u)

/* ---- Default Network Identity (overridable via JTAG 0x0EFF0000) ---- */
#define DEFAULT_BOARD_IP       0xC0A8660Au   /* 192.168.102.10 (host order) */
#define DEFAULT_UDP_PORT       9999u

/* ---- ZynqMP PS GEM3 & PHY Hardware Constants ---- */
#define ZYNQMP_GEM3_BASE       0xFF0E0000UL
#define CRL_APB_GEM3_REF_CTRL  0xFF5E005CUL
#define CRL_APB_GEM_TSU_CTRL   0xFF5E0100UL
#define CRL_APB_RST_LPD_IOU0   0xFF5E0230UL
#define IOU_SLCR_BASE          0xFF180000UL
#define IOU_SEC_SLCR_WPRTCN    0xFF240000UL
#define IOU_SEC_SLCR_RPRTCN    0xFF240004UL

#define PHY_BMCR               0x00u
#define PHY_BMSR               0x01u
#define PHY_ID1                0x02u
#define PHY_ID2                0x03u
#define PHY_AUTONEG_ADV        0x04u
#define PHY_1000_CTRL          0x09u
#define PHY_REGCR              0x0Du
#define PHY_ADDAR              0x0Eu
#define PHY_TI_PHYCR           0x10u
#define PHY_TI_PHYSTS          0x11u
#define PHY_TI_CTRL            0x1Fu
#define PHY_TI_CFG4            0x31u
#define PHY_TI_RGMIICTL        0x32u
#define PHY_TI_RGMIIDCTL       0x86u

#define PHY_REGCR_ADDR         0x001Fu
#define PHY_REGCR_DATA         0x401Fu
#define PHY_TI_ID1_VALUE       0x2000u

/* ---- Spikformer UDP Protocol Commands ---- */
#define SPK_UDP_MAGIC          0x53504B45u   /* "SPKE" */
#define CMD_HELLO              0x0001u
#define CMD_MEM_WRITE          0x0002u
#define CMD_MEM_READ           0x0003u
#define CMD_IMG_CHUNK          0x0004u
#define CMD_QUERY_STATUS       0x0005u

#define CMD_STATUS_ACK         0x0081u
#define CMD_MEM_WRITE_ACK      0x0082u
#define CMD_MEM_READ_ACK       0x0083u

#define HELLO_FLAG_RESET       0x0001u

/* ---- Data Structures ---- */
typedef struct {
    uint32_t magic;            /* 0x00: 0x53504B45 "SPKE" */
    uint32_t total_images;     /* 0x04: default 50000 */
    uint32_t prefill_images;   /* 0x08: default 512 */
    uint32_t board_ip_host;    /* 0x0C: e.g. 0xC0A8660A = 192.168.102.10 */
    uint32_t udp_port;         /* 0x10: default 9999 */
    uint32_t flags;            /* 0x14 */
} spk_eth_override_t;

typedef struct {
    uint32_t magic;              /* 0x00 */
    uint32_t images;             /* 0x04 */
    uint32_t status;             /* 0x08: 1=boot, 2=eth_up, 3=prefill, 4=running, 9=done, 0xEE=fault */
    uint32_t fault;              /* 0x0C */
    uint32_t top1_index[16];     /* 0x10..0x4F */
    uint32_t top1_logit[16];     /* 0x50..0x8F */
    uint32_t chunks_done;        /* 0x90: images_done in stream mode */
    uint32_t chunks_target;      /* 0x94: total_images in stream mode */
    uint32_t labels_loaded;      /* 0x98 */
    uint32_t top1_hits;          /* 0x9C */
    uint32_t last_chunk_cycles;  /* 0xA0: latest delta cycles/img */
    uint32_t min_chunk_cycles;   /* 0xA4: min steady cycles/img */
    uint32_t max_chunk_cycles;   /* 0xA8: max steady cycles/img */
    uint32_t f23_active_mask;    /* 0xAC */
    uint32_t total_cycles_lo;    /* 0xB0 */
    uint32_t total_cycles_hi;    /* 0xB4 */
    uint32_t elapsed_ms;         /* 0xB8 */
    uint32_t boot_write_sum;     /* 0xBC */
    /* Extended Ethernet & Ring-Buffer Telemetry (0xC0..0xEC) */
    uint32_t eth_link_speed;     /* 0xC0 */
    uint32_t eth_phy_addr;       /* 0xC4 */
    uint32_t eth_board_ip;       /* 0xC8 */
    uint32_t eth_rx_packets;     /* 0xCC */
    uint32_t eth_tx_packets;     /* 0xD0 */
    uint32_t stream_mode_hw;     /* 0xD4: 1 = HW streaming ring, 0 = legacy 16-img fallback */
    uint32_t stream_write_seq;   /* 0xD8 */
    uint32_t stream_starve_cyc;  /* 0xDC */
    uint32_t stream_result_bp;   /* 0xE0 */
    uint32_t phy_bmsr_physts;    /* 0xE4: (bmsr << 16) | physts */
} spk_summary_t;

typedef struct {
    uint32_t img_idx;
    uint32_t top1_index;
    int32_t  top1_logit;
} spk_img_rec_t;

typedef struct {
    uint32_t magic;              /* 0x00: 0x50575231 "PWR1" */
    uint32_t version;            /* 0x04: 1 */
    uint32_t max_records;        /* 0x08: 2048 */
    uint32_t count;              /* 0x0C: committed in-run records in current campaign */
    uint32_t i2c_ok_reads;       /* 0x10: cumulative successful 16-bit INA226 reads */
    uint32_t i2c_err_reads;      /* 0x14: cumulative failed 16-bit INA226 reads */
    uint32_t ina_cfg_ok_mask;    /* 0x18: 18-bit mask of rails verified at 0x4327 (expect 0x3FFFF) */
    uint32_t sample_period_ms;   /* 0x1C: nominal sampling period (1000 ms) */
    uint32_t latest_pl7_mw;      /* 0x20: latest 7-rail PL power (mW) */
    uint32_t latest_vccint_mw;   /* 0x24: latest VCCINT power (mW) */
    uint32_t latest_ps10_mw;     /* 0x28: latest 10-rail PS power (mW) */
    uint32_t latest_all18_mw;    /* 0x2C: latest all-18-rail power (mW) */
    int32_t  latest_pl_temp_mc;  /* 0x30: latest AMS SYSMON PL die temp (millideg C) */
    int32_t  latest_ps_temp_mc;  /* 0x34: latest AMS SYSMON PS die temp (millideg C) */
    uint32_t latest_elapsed_ms;  /* 0x38: campaign elapsed ms of latest sweep */
    uint32_t total_sweeps;       /* 0x3C: total completed 18-rail sweeps since boot */
} spk_pwr_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t elapsed_ms;         /* 0x00: campaign elapsed ms at sweep commit */
    uint32_t popped_images;      /* 0x04: PL retired images at sweep commit */
    uint32_t write_seq;          /* 0x08: DDR ring write_seq at sweep commit */
    uint32_t pl_state;           /* 0x0C: firmware state (2=RUNNING) */
    uint64_t pl_cycles;          /* 0x10: latest_pl_cycles at sweep commit */
    uint32_t starve_cycles;      /* 0x18: live REG_STREAM_STARVE_CYCLES */
    uint32_t result_bp_cycles;   /* 0x1C: live REG_V8_RESULT_BP */
    uint32_t pl_temp_raw;        /* 0x20: raw 16-bit AMS_PL_TEMP_ADDR */
    uint32_t ps_temp_raw;        /* 0x24: raw 16-bit AMS_PS_TEMP_ADDR */
    uint32_t i2c_err_mask;       /* 0x28: bit i set if rail i failed shunt or bus read */
    uint32_t sweep_start_ms;     /* 0x2C: campaign elapsed ms when rail 0 of this sweep began */
    int16_t  shunt_raw[18];      /* 0x30..0x53: signed 16-bit reg 0x01 (2.5 uV/LSB) */
    uint16_t bus_raw[18];        /* 0x54..0x77: unsigned 16-bit reg 0x02 (1.25 mV/LSB) */
    uint32_t pl7_mw;             /* 0x78: computed 7-rail PL power (mW) */
    uint32_t ps10_mw;            /* 0x7C: computed 10-rail PS power (mW) */
} spk_pwr_rec_t;

_Static_assert(sizeof(spk_pwr_hdr_t) == 64u,  "spk_pwr_hdr_t must be 64 bytes");
_Static_assert(sizeof(spk_pwr_rec_t) == 128u, "spk_pwr_rec_t must be 128 bytes");

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t cmd;
    uint16_t flags;
    uint32_t session_id;
    uint32_t total_images;
    uint32_t prefill_images;
    uint32_t nonce;
    uint32_t reserved[2];
} pkt_hello_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t cmd;
    uint16_t len;
    uint32_t seq;
    uint32_t ddr_addr;
    uint32_t total_region_bytes;
    uint32_t region_offset;
} pkt_mem_write_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t cmd;
    uint16_t len;
    uint32_t seq;
    uint32_t ddr_addr;
} pkt_mem_ack_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t cmd;
    uint16_t req_len;
    uint32_t seq;
    uint32_t ddr_addr;
    uint32_t flags;
} pkt_mem_read_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t cmd;
    uint16_t payload_len;
    uint32_t img_idx;
    uint16_t chunk_id;
    uint16_t ack_req;
} pkt_img_chunk_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t cmd;
    uint16_t mode;
    uint32_t session_id;
    uint32_t state;
    uint32_t write_seq;
    uint32_t popped_images;
    uint32_t top1_hits;
    uint32_t total_images;
    uint32_t bmap0[5];
    uint32_t pl_build_id;
    uint32_t pl_status;
    uint32_t pl_fault;
    uint32_t starve_cycles;
    uint32_t result_bp_cycles;
    uint64_t latest_pl_cycles;
    uint32_t fw_elapsed_ms;
    uint32_t link_speed_mbps;
} spk_eth_ack_t;

/* ---- Boot Signature at fixed symbol so JTAG/debug can spot-check ELF ---- */
__attribute__((used, section(".rodata")))
const uint32_t g_eth_fw_signature[4] = {
    0x53504B45u, 0x26120901u, 0x31303030u, 0x47454D33u
};

/* ---- Globals ---- */
static volatile spk_eth_override_t *const g_ovr      = (volatile spk_eth_override_t *)SPK_ETH_OVR_ADDR;
static spk_summary_t               *const g_summary  = (spk_summary_t *)SPK_SUMMARY_ADDR;
static spk_img_rec_t               *const g_results  = (spk_img_rec_t *)SPK_RESULTS_DDR_ADDR;
static uint32_t                    *const g_cumhits  = (uint32_t *)SPK_CUMHITS_DDR_ADDR;
static uint16_t                    *const g_labels   = (uint16_t *)SPK_LABELS_DDR_ADDR;
static uint64_t                    *const g_imgcyc64 = (uint64_t *)SPK_IMGCYC64_DDR_ADDR;
static volatile spk_pwr_hdr_t      *const g_pwr_hdr  = (volatile spk_pwr_hdr_t *)SPK_PWR_TELEM_DDR_ADDR;
static spk_pwr_rec_t               *const g_pwr_recs = (spk_pwr_rec_t *)(SPK_PWR_TELEM_DDR_ADDR + sizeof(spk_pwr_hdr_t));

static XEmacPs g_emac;
static const uint8_t g_board_mac[6] = { 0x00, 0x0A, 0x35, 0x01, 0x02, 0x03 };
static uint32_t g_board_ip          = DEFAULT_BOARD_IP;  /* host byte order */
static uint16_t g_udp_port          = DEFAULT_UDP_PORT;
static uint32_t g_phy_addr          = 12u;
static uint32_t g_link_speed        = 0u;
static uint32_t g_tx_buf_idx        = 0u;
static uint16_t g_ip_ident          = 1u;

/* Peer address learned from latest incoming UDP command */
static uint8_t  g_peer_mac[6]       = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static uint32_t g_peer_ip           = 0u;  /* host byte order */
static uint16_t g_peer_port         = 0u;  /* host byte order */

/* Streaming & Campaign State */
static uint32_t g_cntfrq            = 100000000u;
static uint32_t g_hw_ring_supported = 0u;
static uint32_t g_session_id        = 0u;
static uint32_t g_state             = 0u;  /* 0=IDLE, 1=PREFILL, 2=RUNNING, 9=DONE, 0xEE=FAULT */
static uint32_t g_total_images      = 50000u;
static uint32_t g_prefill_images    = 512u;
static uint32_t g_run_nonce         = 0x26120901u;
static uint32_t g_write_seq         = 0u;
static uint32_t g_popped            = 0u;
static uint32_t g_hits              = 0u;
static uint32_t g_labels_count      = 0u;
static uint32_t g_campaign_started  = 0u;
static uint64_t g_sweep_t0          = 0u;
static uint64_t g_latest_pl_cycles  = 0u;
static uint32_t g_prev_retire_cyc32 = 0u;

/* Legacy 16-image fallback state (when running on non-streaming bitstreams) */
static uint32_t g_leg_active        = 0u;
static uint32_t g_leg_base_img      = 0u;
static uint32_t g_leg_count         = 0u;
static uint32_t g_leg_got           = 0u;
static uint32_t g_leg_nonce         = 1u;
static uint64_t g_leg_cycles_sum    = 0u;

/* 16-image sliding RX assembly window */
static uint32_t g_win_bmap[RX_WIN_IMAGES][5];
static uint16_t g_win_cnt[RX_WIN_IMAGES];

/* ---- Low-Level Helpers ---- */
static inline uint64_t rd_cntpct(void) { uint64_t v; __asm__ volatile("mrs %0, cntpct_el0" : "=r"(v)); return v; }
static inline uint32_t rd_cntfrq(void) { uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return (uint32_t)v; }
static inline uint32_t align64(uint32_t n) { return (n + 63u) & ~63u; }

static void delay_us(uint32_t us)
{
    uint64_t t0 = rd_cntpct();
    uint64_t ticks = ((uint64_t)g_cntfrq * (uint64_t)us) / 1000000ULL;
    if (ticks == 0u) ticks = 1u;
    while ((rd_cntpct() - t0) < ticks) { }
}

static inline uint16_t bswap16(uint16_t x) { return (uint16_t)((x >> 8) | (x << 8)); }
static inline uint32_t bswap32(uint32_t x) { return __builtin_bswap32(x); }

static inline uint16_t rd_be16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
static inline uint32_t rd_be32(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
static inline void wr_be16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void wr_be32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

static inline void rmw32(uintptr_t addr, uint32_t mask, uint32_t val)
{
    uint32_t cur = Xil_In32(addr);
    Xil_Out32(addr, (cur & ~mask) | (val & mask));
}

static inline uint32_t pl_rd(uint32_t off) { return *(volatile uint32_t *)(uintptr_t)(SPK_CTRL_BASE + off); }
static inline void     pl_wr(uint32_t off, uint32_t v) { *(volatile uint32_t *)(uintptr_t)(SPK_CTRL_BASE + off) = v; }

static void flush_summary(void)
{
    Xil_DCacheFlushRange((uintptr_t)g_summary, align64(sizeof(*g_summary)));
}

static void set_summary_stage(uint32_t s)
{
    g_summary->status = s;
    flush_summary();
}

/* ---- Non-Cacheable MMU Setup for Zero-Flush GEM3 DMA & 1024-Slot Ring Buffer ---- */
static void configure_noncache_regions(void)
{
    /* 8 MB for GEM3 2048-RX / 128-TX BD rings and packet buffers: 0x0E00_0000 .. 0x0E7F_FFFF */
    for (uintptr_t a = NONCACHE_DMA_BASE; a < (NONCACHE_DMA_BASE + NONCACHE_DMA_BYTES); a += 0x00200000UL) {
        Xil_SetTlbAttributes(a, NORM_NONCACHE | INNER_SHAREABLE);
    }
    /* 2 MB for live summary, results, labels, cumulative hits & 64-bit retire cycles: 0x0F00_0000 .. 0x0F1F_FFFF */
    Xil_SetTlbAttributes(NONCACHE_SUMMARY_BASE, NORM_NONCACHE | INNER_SHAREABLE);
    /* 240 MB for 1,024-slot PL Image DDR Ring Buffer: 0x1000_0000 .. 0x1EFF_FFFF */
    for (uintptr_t a = RING_DDR_BASE; a < RING_NONCACHE_END; a += 0x00200000UL) {
        Xil_SetTlbAttributes(a, NORM_NONCACHE | INNER_SHAREABLE);
    }
    __asm__ volatile("dsb sy; isb" ::: "memory");
}

/* ---- ZCU102 Optional I2C0 TCA6416A (0x20) GEM3_EXP_RESET_B Release ---- */
static void release_zcu102_i2c_phy_reset(void)
{
    /* On ZCU102 Rev 1.0/1.1, U61 PCA9544A (0x75) ch0 -> U97 TCA6416A (0x20) P0_6
     * controls GEM3_EXP_RESET_B (active low). Best-effort release if held low. */
    static XIicPs iic;
    static XIicPs_Config i2c0_cfg = { "cdns,i2c-r1p14", 0xFF020000u, 99990005u, 0x4011u, 0xF9010000u, 0x3Du };
    if (XIicPs_CfgInitialize(&iic, &i2c0_cfg, i2c0_cfg.BaseAddress) != XST_SUCCESS) return;
    XIicPs_SetSClk(&iic, 100000u);

    uint8_t mux_ch0 = 0x04u; /* PCA9544A enable channel 0 */
    if (XIicPs_MasterSendPolled(&iic, &mux_ch0, 1, 0x75u) != XST_SUCCESS) return;
    while (XIicPs_BusIsBusy(&iic)) { }

    uint8_t reg_out0 = 0x02u, out0_val = 0xFFu;
    uint8_t reg_cfg0 = 0x06u, cfg0_val = 0xFFu;
    if (XIicPs_MasterSendPolled(&iic, &reg_out0, 1, 0x20u) == XST_SUCCESS) {
        while (XIicPs_BusIsBusy(&iic)) { }
        (void)XIicPs_MasterRecvPolled(&iic, &out0_val, 1, 0x20u);
        while (XIicPs_BusIsBusy(&iic)) { }
    }
    if (XIicPs_MasterSendPolled(&iic, &reg_cfg0, 1, 0x20u) == XST_SUCCESS) {
        while (XIicPs_BusIsBusy(&iic)) { }
        (void)XIicPs_MasterRecvPolled(&iic, &cfg0_val, 1, 0x20u);
        while (XIicPs_BusIsBusy(&iic)) { }
    }
    /* Drive P0_6 high (deassert GEM3_EXP_RESET_B) without disturbing other bits */
    uint8_t wr_out[2] = { 0x02u, (uint8_t)(out0_val | 0x40u) };
    uint8_t wr_cfg[2] = { 0x06u, (uint8_t)(cfg0_val & ~0x40u) };
    (void)XIicPs_MasterSendPolled(&iic, wr_out, 2, 0x20u);
    while (XIicPs_BusIsBusy(&iic)) { }
    (void)XIicPs_MasterSendPolled(&iic, wr_cfg, 2, 0x20u);
    while (XIicPs_BusIsBusy(&iic)) { }
}

/* ---- ZCU102 PS GEM3 MIO 64..77, Clock & Reset Hardware Bring-Up ---- */
static void gem3_ps_mio_and_clock_init(void)
{
    /* 1. Put GEM3 in reset while configuring MIO & reference clocks */
    rmw32(CRL_APB_RST_LPD_IOU0, 0x00000008u, 0x00000008u);
    delay_us(50);

    /* 2. Configure 125 MHz RGMII clock (IOPLL 1500 MHz / 12 / 1) & 250 MHz TSU clock */
    rmw32(CRL_APB_GEM3_REF_CTRL, 0x063F3F07u, 0x06010C00u);
    rmw32(CRL_APB_GEM_TSU_CTRL,  0x013F3F07u, 0x01010600u);

    /* 3. Route MIO 64..75 -> GEM3 RGMII (L0_SEL=1 => 0x02) and MIO 76..77 -> MDIO3 (L3_SEL=6 => 0xC0) */
    for (uint32_t pin = 64u; pin <= 75u; ++pin) {
        rmw32(IOU_SLCR_BASE + pin * 4u, 0x000000FEu, 0x00000002u);
    }
    rmw32(IOU_SLCR_BASE + 76u * 4u, 0x000000FEu, 0x000000C0u);
    rmw32(IOU_SLCR_BASE + 77u * 4u, 0x000000FEu, 0x000000C0u);

    /* 4. Tri-state MIO[75:70] (RGMII RX inputs = 1), outputs MIO[69:64] & MDC/MDIO[77:76] = 0 */
    rmw32(IOU_SLCR_BASE + 0x20Cu, 0x00003FFFu, 0x00000FC0u);

    /* 5. Bank 2 (MIO[77:52]) drive/pull/slew for bits [25:12] = MIO[77:64] */
    rmw32(IOU_SLCR_BASE + 0x170u, 0x03FFF000u, 0x03FFF000u); /* DRIVE0 = 1 */
    rmw32(IOU_SLCR_BASE + 0x174u, 0x03FFF000u, 0x03FFF000u); /* DRIVE1 = 1 */
    rmw32(IOU_SLCR_BASE + 0x178u, 0x03FFF000u, 0x00000000u); /* CMOS input */
    rmw32(IOU_SLCR_BASE + 0x17Cu, 0x03FFF000u, 0x03FFF000u); /* Pull-up */
    rmw32(IOU_SLCR_BASE + 0x180u, 0x03FFF000u, 0x03FFF000u); /* Pull enable */
    rmw32(IOU_SLCR_BASE + 0x184u, 0x03FFF000u, 0x00000000u); /* Fast slew */

    /* 6. Non-Secure AXI DMA attributes for GEM3 (bits [11:9] = 010b) */
    rmw32(IOU_SEC_SLCR_WPRTCN, 0x00000E00u, 0x00000400u);
    rmw32(IOU_SEC_SLCR_RPRTCN, 0x00000E00u, 0x00000400u);

    /* 7. Release GEM3 reset and external TI DP83867 PHY reset */
    rmw32(CRL_APB_RST_LPD_IOU0, 0x00000008u, 0x00000000u);
    delay_us(500);
    release_zcu102_i2c_phy_reset();
    delay_us(5000);
}

/* ---- TI DP83867 Extended MDIO Register Helpers ---- */
static void ti_phy_ext_write(XEmacPs *emac, uint32_t phy, uint16_t reg, uint16_t val)
{
    (void)XEmacPs_PhyWrite(emac, phy, PHY_REGCR, PHY_REGCR_ADDR);
    (void)XEmacPs_PhyWrite(emac, phy, PHY_ADDAR, reg);
    (void)XEmacPs_PhyWrite(emac, phy, PHY_REGCR, PHY_REGCR_DATA);
    (void)XEmacPs_PhyWrite(emac, phy, PHY_ADDAR, val);
}

static uint16_t ti_phy_ext_read(XEmacPs *emac, uint32_t phy, uint16_t reg)
{
    uint16_t val = 0u;
    (void)XEmacPs_PhyWrite(emac, phy, PHY_REGCR, PHY_REGCR_ADDR);
    (void)XEmacPs_PhyWrite(emac, phy, PHY_ADDAR, reg);
    (void)XEmacPs_PhyWrite(emac, phy, PHY_REGCR, PHY_REGCR_DATA);
    (void)XEmacPs_PhyRead(emac, phy, PHY_ADDAR, &val);
    return val;
}

static uint32_t detect_and_init_ti_phy(XEmacPs *emac)
{
    uint16_t id1 = 0u, id2 = 0u;
    uint32_t found_addr = 32u;

    /* Prefer ZCU102 canonical PHY addr 12 (0x0C) first, then scan 0..31 */
    if (XEmacPs_PhyRead(emac, 12u, PHY_ID1, &id1) == XST_SUCCESS &&
        XEmacPs_PhyRead(emac, 12u, PHY_ID2, &id2) == XST_SUCCESS &&
        id1 != 0x0000u && id1 != 0xFFFFu) {
        found_addr = 12u;
    } else {
        for (uint32_t a = 0u; a < 32u; ++a) {
            if (XEmacPs_PhyRead(emac, a, PHY_ID1, &id1) == XST_SUCCESS &&
                XEmacPs_PhyRead(emac, a, PHY_ID2, &id2) == XST_SUCCESS &&
                id1 != 0x0000u && id1 != 0xFFFFu && id2 != 0xFFFFu) {
                found_addr = a;
                break;
            }
        }
    }

    g_phy_addr = found_addr;
    g_summary->eth_phy_addr = found_addr;
    flush_summary();
    if (found_addr >= 32u) {
        return 0u;
    }

    uint16_t ctrl = 0u;
    if (id1 == PHY_TI_ID1_VALUE) {
        /* Official Xilinx ZCU102 TI DP83867IRPAP RGMII tuning sequence */
        (void)XEmacPs_PhyRead(emac, found_addr, PHY_TI_CTRL, &ctrl);
        (void)XEmacPs_PhyWrite(emac, found_addr, PHY_TI_CTRL, (uint16_t)(ctrl | 0x4000u));
        delay_us(2000);

        (void)XEmacPs_PhyRead(emac, found_addr, PHY_BMCR, &ctrl);
        (void)XEmacPs_PhyWrite(emac, found_addr, PHY_BMCR, (uint16_t)(ctrl | 0x8000u));
        delay_us(20000);
        for (uint32_t w = 0u; w < 200u; ++w) {
            (void)XEmacPs_PhyRead(emac, found_addr, PHY_BMCR, &ctrl);
            if ((ctrl & 0x8000u) == 0u) break;
            delay_us(1000);
        }

        /* FIFO depth + Auto-MDIX (0x5048), RGMII delay skew (0xA8), RGMII TX/RX delay enable (0xD3) */
        (void)XEmacPs_PhyWrite(emac, found_addr, PHY_TI_PHYCR, 0x5048u);
        ti_phy_ext_write(emac, found_addr, PHY_TI_RGMIIDCTL, 0x00A8u);
        ti_phy_ext_write(emac, found_addr, PHY_TI_RGMIICTL,  0x00D3u);

        /* Xilinx lwIP CFG4 strap-mode stability fix */
        uint16_t cfg4 = ti_phy_ext_read(emac, found_addr, PHY_TI_CFG4);
        cfg4 &= (uint16_t)~0x0080u;
        ti_phy_ext_write(emac, found_addr, PHY_TI_CFG4, cfg4);
    }

    /* Advertise 10/100/1000 Full-Duplex + Pause & restart Auto-Negotiation */
    uint16_t adv = 0u;
    (void)XEmacPs_PhyRead(emac, found_addr, PHY_AUTONEG_ADV, &adv);
    adv |= 0x0DE1u; /* 10/100 FD/HD + Symmetric/Asymmetric Pause */
    (void)XEmacPs_PhyWrite(emac, found_addr, PHY_AUTONEG_ADV, adv);

    uint16_t gadv = 0u;
    (void)XEmacPs_PhyRead(emac, found_addr, PHY_1000_CTRL, &gadv);
    gadv |= 0x0300u; /* 1000BASE-T Full/Half */
    (void)XEmacPs_PhyWrite(emac, found_addr, PHY_1000_CTRL, gadv);

    (void)XEmacPs_PhyRead(emac, found_addr, PHY_BMCR, &ctrl);
    ctrl &= (uint16_t)~0x4000u; /* Ensure loopback bit OFF */
    ctrl |= 0x1200u;            /* Auto-Negotiation Enable + Restart */
    (void)XEmacPs_PhyWrite(emac, found_addr, PHY_BMCR, ctrl);

    /* Wait up to 30 seconds for RJ45 cable link + Auto-Negotiation complete */
    uint16_t bmsr = 0u, physts = 0u;
    for (uint32_t ms = 0u; ms < 30000u; ms += 25u) {
        (void)XEmacPs_PhyRead(emac, found_addr, PHY_BMSR, &bmsr);
        (void)XEmacPs_PhyRead(emac, found_addr, PHY_BMSR, &bmsr); /* Read twice: latched low bit */
        (void)XEmacPs_PhyRead(emac, found_addr, PHY_TI_PHYSTS, &physts);
        g_summary->phy_bmsr_physts = ((uint32_t)bmsr << 16) | (uint32_t)physts;
        if ((ms & 255u) == 0u) flush_summary();

        if ((bmsr & 0x0024u) == 0x0024u || (physts & 0x0400u) != 0u) {
            break;
        }
        delay_us(25000);
    }

    uint32_t speed = 1000u;
    if ((physts & 0xC000u) == 0x8000u) {
        speed = 1000u;
        rmw32(CRL_APB_GEM3_REF_CTRL, 0x003F3F00u, (1u << 16) | (12u << 8)); /* 125 MHz */
    } else if ((physts & 0xC000u) == 0x4000u) {
        speed = 100u;
        rmw32(CRL_APB_GEM3_REF_CTRL, 0x003F3F00u, (1u << 16) | (60u << 8)); /* 25 MHz */
    } else {
        speed = 10u;
        rmw32(CRL_APB_GEM3_REF_CTRL, 0x003F3F00u, (10u << 16) | (60u << 8)); /* 2.5 MHz */
    }
    return ((bmsr & 0x0004u) != 0u || (physts & 0x0400u) != 0u) ? speed : 0u;
}

static int gem3_init(void)
{
    gem3_ps_mio_and_clock_init();

    static XEmacPs_Config gem3_cfg = {
        "cdns,zynqmp-gem",
        ZYNQMP_GEM3_BASE,
        0u,          /* IsCacheCoherent = 0 (we use NORM_NONCACHE MMU pages!) */
        0x403Fu,
        0xF9010000UL,
        125000000u,
        "rgmii-id",
        12u,
        ZYNQMP_GEM3_BASE,
        0u,
        12u, 1u,     /* 1000 Mbps: 1500 / 12 / 1 = 125 MHz */
        60u, 1u,     /*  100 Mbps: 1500 / 60 / 1 =  25 MHz */
        60u, 10u     /*   10 Mbps: 1500 / 60 /10 = 2.5 MHz */
    };

    if (XEmacPs_CfgInitialize(&g_emac, &gem3_cfg, gem3_cfg.BaseAddress) != XST_SUCCESS) {
        return -1;
    }

    XEmacPs_SetMdioDivisor(&g_emac, MDC_DIV_224);
    delay_us(1000);

    if (XEmacPs_SetMacAddress(&g_emac, (void *)g_board_mac, 1) != XST_SUCCESS) {
        return -2;
    }
    (void)XEmacPs_SetOptions(&g_emac, XEMACPS_PROMISC_OPTION | XEMACPS_BROADCAST_OPTION |
                                      XEMACPS_FCS_STRIP_OPTION);

    uint32_t speed = detect_and_init_ti_phy(&g_emac);
    g_link_speed = speed;
    g_summary->eth_link_speed = speed;
    flush_summary();
    if (speed == 0u) {
        return -3;
    }
    XEmacPs_SetOperatingSpeed(&g_emac, (uint16_t)speed);
    delay_us(2000);

    /* Setup 512-entry RX BD Ring in Non-Cacheable DDR */
    XEmacPs_BdRing *rx_ring = &XEmacPs_GetRxRing(&g_emac);
    XEmacPs_BdRing *tx_ring = &XEmacPs_GetTxRing(&g_emac);
    XEmacPs_Bd bd_tmpl;

    XEmacPs_BdClear(&bd_tmpl);
    if (XEmacPs_BdRingCreate(rx_ring, RX_BD_SPACE_ADDR, RX_BD_SPACE_ADDR,
                             XEMACPS_BD_ALIGNMENT, RXBD_CNT) != XST_SUCCESS) return -4;
    if (XEmacPs_BdRingClone(rx_ring, &bd_tmpl, XEMACPS_RECV) != XST_SUCCESS) return -5;

    XEmacPs_Bd *rx_bds = NULL;
    if (XEmacPs_BdRingAlloc(rx_ring, RXBD_CNT, &rx_bds) != XST_SUCCESS) return -6;
    XEmacPs_Bd *cur = rx_bds;
    for (uint32_t i = 0u; i < RXBD_CNT; ++i) {
        uintptr_t buf_addr = RX_PKT_BUF_BASE + (uintptr_t)i * PKT_BUF_STRIDE;
        XEmacPs_BdSetAddressRx(cur, buf_addr);
        XEmacPs_BdClearRxNew(cur);
        XEmacPs_BdWrite(cur, XEMACPS_BD_STAT_OFFSET, 0u);
        cur = XEmacPs_BdRingNext(rx_ring, cur);
    }
    if (XEmacPs_BdRingToHw(rx_ring, RXBD_CNT, rx_bds) != XST_SUCCESS) return -7;

    /* Setup 64-entry TX BD Ring in Non-Cacheable DDR */
    XEmacPs_BdClear(&bd_tmpl);
    XEmacPs_BdSetStatus(&bd_tmpl, XEMACPS_TXBUF_USED_MASK);
    if (XEmacPs_BdRingCreate(tx_ring, TX_BD_SPACE_ADDR, TX_BD_SPACE_ADDR,
                             XEMACPS_BD_ALIGNMENT, TXBD_CNT) != XST_SUCCESS) return -8;
    if (XEmacPs_BdRingClone(tx_ring, &bd_tmpl, XEMACPS_SEND) != XST_SUCCESS) return -9;

    /* Park unused priority queues (Queue 1..MaxQueues-1) on terminate descriptors */
    XEmacPs_Bd *term_rx = (XEmacPs_Bd *)TERM_BD_RX_ADDR;
    XEmacPs_Bd *term_tx = (XEmacPs_Bd *)TERM_BD_TX_ADDR;
    XEmacPs_BdClear(term_rx);
    XEmacPs_BdSetAddressRx(term_rx, XEMACPS_RXBUF_NEW_MASK | XEMACPS_RXBUF_WRAP_MASK);
    XEmacPs_BdClear(term_tx);
    XEmacPs_BdSetStatus(term_tx, XEMACPS_TXBUF_USED_MASK | XEMACPS_TXBUF_WRAP_MASK);

    for (uint8_t q = 1u; q < (uint8_t)g_emac.MaxQueues; ++q) {
        XEmacPs_SetQueuePtr(&g_emac, (UINTPTR)term_rx, q, XEMACPS_RECV);
        XEmacPs_SetQueuePtr(&g_emac, (UINTPTR)term_tx, q, XEMACPS_SEND);
    }
    /* Bind active Queue 0 to our RX and TX BD rings */
    XEmacPs_SetQueuePtr(&g_emac, rx_ring->BaseBdAddr, 0u, XEMACPS_RECV);
    XEmacPs_SetQueuePtr(&g_emac, tx_ring->BaseBdAddr, 0u, XEMACPS_SEND);

    /* Ensure zero stale cache lines in cacheable RX DMA packet buffer region */
    Xil_DCacheInvalidateRange(RX_PKT_BUF_BASE, (INTPTR)RXBD_CNT * PKT_BUF_STRIDE);

    __asm__ volatile("dsb sy" ::: "memory");
    XEmacPs_Start(&g_emac);

    /* Mask all GEM interrupts: we run 100% zero-jitter polled BD-ring DMA */
    XEmacPs_WriteReg(g_emac.Config.BaseAddress, XEMACPS_IDR_OFFSET, XEMACPS_IXR_ALL_MASK);
    for (uint8_t q = 1u; q < (uint8_t)g_emac.MaxQueues; ++q) {
        XEmacPs_IntQiDisable(&g_emac, q, XEMACPS_INTQ_IXR_ALL_MASK);
    }
    return 0;
}

/* ---- Polled Ethernet TX Helpers ---- */
static void gem3_reclaim_tx(void)
{
    XEmacPs_BdRing *tx_ring = &XEmacPs_GetTxRing(&g_emac);
    XEmacPs_Bd *done_bds = NULL;
    uint32_t n = XEmacPs_BdRingFromHwTx(tx_ring, TXBD_CNT, &done_bds);
    if (n > 0u) {
        (void)XEmacPs_BdRingFree(tx_ring, n, done_bds);
    }
    /* Clear sticky TXSR status bits */
    uint32_t txsr = XEmacPs_ReadReg(g_emac.Config.BaseAddress, XEMACPS_TXSR_OFFSET);
    if (txsr != 0u) {
        XEmacPs_WriteReg(g_emac.Config.BaseAddress, XEMACPS_TXSR_OFFSET, txsr);
    }
}

static uint8_t *gem3_alloc_tx_buf(void)
{
    uint32_t idx = g_tx_buf_idx;
    g_tx_buf_idx = (g_tx_buf_idx + 1u) & (TXBD_CNT - 1u);
    return (uint8_t *)(TX_PKT_BUF_BASE + (uintptr_t)idx * PKT_BUF_STRIDE);
}

static void gem3_send_frame(const uint8_t *frame, uint32_t len)
{
    gem3_reclaim_tx();
    XEmacPs_BdRing *tx_ring = &XEmacPs_GetTxRing(&g_emac);
    XEmacPs_Bd *bd = NULL;
    if (XEmacPs_BdRingAlloc(tx_ring, 1u, &bd) != XST_SUCCESS) {
        return;
    }
    if (len < 60u) len = 60u;
    XEmacPs_BdSetAddressTx(bd, (UINTPTR)frame);
    __asm__ volatile("dsb sy" ::: "memory");
    /* Single atomic 32-bit control store: preserves WRAP, clears sticky status & USED, sets LAST + length */
    uint32_t keep_wrap = XEmacPs_BdRead(bd, XEMACPS_BD_STAT_OFFSET) & XEMACPS_TXBUF_WRAP_MASK;
    XEmacPs_BdWrite(bd, XEMACPS_BD_STAT_OFFSET,
                    keep_wrap | XEMACPS_TXBUF_LAST_MASK | (len & XEMACPS_TXBUF_LEN_MASK));
    __asm__ volatile("dsb sy" ::: "memory");
    if (XEmacPs_BdRingToHw(tx_ring, 1u, bd) == XST_SUCCESS) {
        __asm__ volatile("dsb sy" ::: "memory");
        XEmacPs_Transmit(&g_emac);
        g_summary->eth_tx_packets += 1u;
    }
}

static uint16_t ipv4_checksum(const uint8_t *hdr, uint32_t len)
{
    uint32_t sum = 0u;
    for (uint32_t i = 0u; i < len; i += 2u) {
        sum += ((uint32_t)hdr[i] << 8) | (uint32_t)hdr[i + 1u];
    }
    while ((sum >> 16) != 0u) {
        sum = (sum & 0xFFFFu) + (sum >> 16);
    }
    return (uint16_t)(~sum);
}

static void send_udp_reply(const void *payload, uint32_t payload_len)
{
    if (g_peer_ip == 0u || g_peer_port == 0u) return;

    uint8_t *frm = gem3_alloc_tx_buf();
    uint32_t udp_len = 8u + payload_len;
    uint32_t ip_len  = 20u + udp_len;
    uint32_t frm_len = 14u + ip_len;

    /* Ethernet Header (14 B) */
    memcpy(frm + 0, g_peer_mac, 6);
    memcpy(frm + 6, g_board_mac, 6);
    wr_be16(frm + 12, 0x0800u);

    /* IPv4 Header (20 B) */
    uint8_t *ip = frm + 14;
    ip[0] = 0x45u;
    ip[1] = 0x00u;
    wr_be16(ip + 2, (uint16_t)ip_len);
    wr_be16(ip + 4, g_ip_ident++);
    wr_be16(ip + 6, 0x4000u); /* Don't Fragment */
    ip[8] = 64u;
    ip[9] = 17u;              /* UDP */
    wr_be16(ip + 10, 0u);
    wr_be32(ip + 12, g_board_ip);
    wr_be32(ip + 16, g_peer_ip);
    wr_be16(ip + 10, ipv4_checksum(ip, 20u));

    /* UDP Header (8 B, checksum = 0 valid in IPv4 UDP RFC 768) */
    uint8_t *udp = ip + 20;
    wr_be16(udp + 0, g_udp_port);
    wr_be16(udp + 2, g_peer_port);
    wr_be16(udp + 4, (uint16_t)udp_len);
    wr_be16(udp + 6, 0u);

    memcpy(udp + 8, payload, payload_len);
    if (frm_len < 60u) {
        memset(frm + frm_len, 0, 60u - frm_len);
        frm_len = 60u;
    }
    gem3_send_frame(frm, frm_len);
}

/* ---- Non-Blocking TI INA226 (18-Rail PMBus) & ZynqMP AMS SYSMON Telemetry ---- */
#define PWR_DOM_PS    0u
#define PWR_DOM_PL    1u
#define PWR_DOM_BOARD 2u

typedef struct {
    uint8_t  mux_ch;
    uint8_t  addr;
    uint8_t  domain;
    uint8_t  is_vccint;
    uint32_t r_shunt_uohm;
} pwr_rail_cfg_t;

static const pwr_rail_cfg_t PWR_RAILS[SPK_PWR_NUM_RAILS] = {
    { 0u, 0x40u, PWR_DOM_PS,    0u, 5000u }, /* 00: U76 VCCPSINTFP */
    { 0u, 0x41u, PWR_DOM_PS,    0u, 5000u }, /* 01: U77 VCCPSINTLP */
    { 0u, 0x42u, PWR_DOM_PS,    0u, 5000u }, /* 02: U78 VCCPSAUX */
    { 0u, 0x43u, PWR_DOM_PS,    0u, 5000u }, /* 03: U87 VCCPSPLL */
    { 0u, 0x44u, PWR_DOM_PS,    0u, 5000u }, /* 04: U85 MGTRAVCC */
    { 0u, 0x45u, PWR_DOM_PS,    0u, 5000u }, /* 05: U86 MGTRAVTT */
    { 0u, 0x46u, PWR_DOM_PS,    0u, 5000u }, /* 06: U93 VCCO_PSDDR_504 */
    { 0u, 0x47u, PWR_DOM_PS,    0u, 5000u }, /* 07: U88 VCCOPS */
    { 0u, 0x4Au, PWR_DOM_PS,    0u, 5000u }, /* 08: U15 VCCOPS3 */
    { 0u, 0x4Bu, PWR_DOM_PS,    0u, 5000u }, /* 09: U92 VCCPSDDRPLL */
    { 1u, 0x40u, PWR_DOM_PL,    1u, 2000u }, /* 10: U79 VCCINT (2 mOhm) */
    { 1u, 0x41u, PWR_DOM_PL,    0u, 5000u }, /* 11: U81 VCCBRAM */
    { 1u, 0x42u, PWR_DOM_PL,    0u, 5000u }, /* 12: U80 VCCAUX */
    { 1u, 0x43u, PWR_DOM_PL,    0u, 5000u }, /* 13: U84 VCC1V2 */
    { 1u, 0x44u, PWR_DOM_BOARD, 0u, 5000u }, /* 14: U16 VCC3V3 */
    { 1u, 0x45u, PWR_DOM_PL,    0u, 5000u }, /* 15: U65 VADJ_FMC */
    { 1u, 0x46u, PWR_DOM_PL,    0u, 5000u }, /* 16: U74 MGTAVCC */
    { 1u, 0x47u, PWR_DOM_PL,    0u, 5000u }, /* 17: U75 MGTAVTT */
};

static XIicPs   g_pwr_iic;
static int      g_pwr_cur_mux         = -1;
static uint32_t g_pwr_step            = 0u;
static uint32_t g_pwr_sweep_in_run    = 0u;
static uint32_t g_pwr_sweep_start_ms  = 0u;
static uint32_t g_pwr_err_mask        = 0u;
static uint64_t g_pwr_sweep_next_tick = 0u;
static uint64_t g_pwr_step_next_tick  = 0u;
static int16_t  g_pwr_cur_shunt[SPK_PWR_NUM_RAILS];
static uint16_t g_pwr_cur_bus[SPK_PWR_NUM_RAILS];

static void pl_service_nonblocking(void);

static inline uint32_t pwr_i2c_rd(uint32_t off) { return Xil_In32(I2C0_BASE + off); }
static inline void     pwr_i2c_wr(uint32_t off, uint32_t v) { Xil_Out32(I2C0_BASE + off, v); }

static int32_t pwr_sysmon_raw_to_mdegc(uint32_t raw16)
{
    double c = (((double)(raw16 & 0xFFFFu) / 65536.0) / 0.00196342531) - 280.2309;
    return (int32_t)(c * 1000.0 + (c >= 0.0 ? 0.5 : -0.5));
}

static void pwr_i2c_recover(void)
{
    uint32_t rst = Xil_In32(RST_LPD_IOU2);
    Xil_Out32(RST_LPD_IOU2, rst | I2C0_RST_BIT);
    delay_us(25u);
    Xil_Out32(RST_LPD_IOU2, rst & ~I2C0_RST_BIT);
    delay_us(50u);

    static XIicPs_Config i2c0_cfg = { "cdns,i2c-r1p14", 0xFF020000u, 99990005u, 0x4011u, 0xF9010000u, 0x3Du };
    (void)XIicPs_CfgInitialize(&g_pwr_iic, &i2c0_cfg, i2c0_cfg.BaseAddress);
    (void)XIicPs_SetSClk(&g_pwr_iic, 100000u);
    pwr_i2c_wr(XIICPS_TIME_OUT_OFFSET, 0xFFu);
    pwr_i2c_wr(XIICPS_IDR_OFFSET, XIICPS_IXR_ALL_INTR_MASK);
    pwr_i2c_wr(XIICPS_ISR_OFFSET, pwr_i2c_rd(XIICPS_ISR_OFFSET));
    g_pwr_cur_mux = -1;
}

static int pwr_i2c_wait_idle(void)
{
    uint64_t t0 = rd_cntpct();
    uint64_t tmax = ((uint64_t)2000u * (uint64_t)g_cntfrq) / 1000000ULL;
    while ((pwr_i2c_rd(XIICPS_SR_OFFSET) & XIICPS_SR_BA_MASK) != 0u) {
        if ((rd_cntpct() - t0) > tmax) {
            pwr_i2c_recover();
            return -1;
        }
    }
    return 0;
}

static int pwr_i2c_send(uint8_t addr, const uint8_t *buf, uint32_t len)
{
    if (pwr_i2c_wait_idle() != 0) return -1;
    uint32_t cr = pwr_i2c_rd(XIICPS_CR_OFFSET) & (XIICPS_CR_DIV_A_MASK | XIICPS_CR_DIV_B_MASK);
    cr |= XIICPS_CR_ACKEN_MASK | XIICPS_CR_NEA_MASK | XIICPS_CR_MS_MASK;
    pwr_i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
    pwr_i2c_wr(XIICPS_ISR_OFFSET, pwr_i2c_rd(XIICPS_ISR_OFFSET));
    for (uint32_t i = 0u; i < len; ++i) pwr_i2c_wr(XIICPS_DATA_OFFSET, (uint32_t)buf[i]);
    pwr_i2c_wr(XIICPS_ADDR_OFFSET, (uint32_t)addr);

    uint64_t t0 = rd_cntpct();
    uint64_t tmax = ((uint64_t)3000u * (uint64_t)g_cntfrq) / 1000000ULL;
    const uint32_t err_mask = XIICPS_IXR_NACK_MASK | XIICPS_IXR_ARB_LOST_MASK |
                              XIICPS_IXR_TX_OVR_MASK | XIICPS_IXR_TO_MASK;
    for (;;) {
        uint32_t isr = pwr_i2c_rd(XIICPS_ISR_OFFSET);
        if ((isr & err_mask) != 0u) {
            pwr_i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
            pwr_i2c_wr(XIICPS_ISR_OFFSET, isr);
            return -2;
        }
        if ((isr & XIICPS_IXR_COMP_MASK) != 0u) {
            pwr_i2c_wr(XIICPS_ISR_OFFSET, isr);
            (void)pwr_i2c_wait_idle();
            return 0;
        }
        if ((rd_cntpct() - t0) > tmax) { pwr_i2c_recover(); return -3; }
    }
}

static int pwr_i2c_recv(uint8_t addr, uint8_t *buf, uint32_t len)
{
    if (pwr_i2c_wait_idle() != 0) return -1;
    uint32_t cr = pwr_i2c_rd(XIICPS_CR_OFFSET) & (XIICPS_CR_DIV_A_MASK | XIICPS_CR_DIV_B_MASK);
    cr |= XIICPS_CR_ACKEN_MASK | XIICPS_CR_NEA_MASK | XIICPS_CR_MS_MASK | XIICPS_CR_RD_WR_MASK;
    pwr_i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
    pwr_i2c_wr(XIICPS_ISR_OFFSET, pwr_i2c_rd(XIICPS_ISR_OFFSET));
    pwr_i2c_wr(XIICPS_TRANS_SIZE_OFFSET, len);
    pwr_i2c_wr(XIICPS_ADDR_OFFSET, (uint32_t)addr);

    uint32_t got = 0u;
    uint64_t t0 = rd_cntpct();
    uint64_t tmax = ((uint64_t)3000u * (uint64_t)g_cntfrq) / 1000000ULL;
    const uint32_t err_mask = XIICPS_IXR_NACK_MASK | XIICPS_IXR_ARB_LOST_MASK |
                              XIICPS_IXR_RX_OVR_MASK | XIICPS_IXR_RX_UNF_MASK | XIICPS_IXR_TO_MASK;
    for (;;) {
        uint32_t isr = pwr_i2c_rd(XIICPS_ISR_OFFSET);
        while (got < len && (pwr_i2c_rd(XIICPS_SR_OFFSET) & XIICPS_SR_RXDV_MASK) != 0u) {
            buf[got++] = (uint8_t)(pwr_i2c_rd(XIICPS_DATA_OFFSET) & 0xFFu);
        }
        if ((isr & err_mask) != 0u) {
            pwr_i2c_wr(XIICPS_CR_OFFSET, cr | XIICPS_CR_CLR_FIFO_MASK);
            pwr_i2c_wr(XIICPS_ISR_OFFSET, isr);
            return -4;
        }
        if (got >= len && (isr & XIICPS_IXR_COMP_MASK) != 0u) {
            pwr_i2c_wr(XIICPS_ISR_OFFSET, isr);
            (void)pwr_i2c_wait_idle();
            return 0;
        }
        if ((rd_cntpct() - t0) > tmax) { pwr_i2c_recover(); return -5; }
    }
}

static int pwr_mux_select(uint8_t ch)
{
    if (g_pwr_cur_mux == (int)ch) return 0;
    uint8_t cmd = (uint8_t)(0x04u | (ch & 0x03u));
    if (pwr_i2c_send(0x75u, &cmd, 1u) != 0) { g_pwr_cur_mux = -1; return -2; }
    g_pwr_cur_mux = (int)ch;
    return 0;
}

static int pwr_ina_write16(uint8_t mux_ch, uint8_t addr, uint8_t reg, uint16_t val)
{
    if (pwr_mux_select(mux_ch) != 0) return -1;
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFFu) };
    return pwr_i2c_send(addr, buf, 3u);
}

static int pwr_ina_read16(uint8_t mux_ch, uint8_t addr, uint8_t reg, uint16_t *out)
{
    if (pwr_mux_select(mux_ch) != 0) return -1;
    uint8_t r = reg;
    uint8_t buf[2] = { 0u, 0u };
    if (pwr_i2c_send(addr, &r, 1u) != 0) return -3;
    if (pwr_i2c_recv(addr, buf, 2u) != 0) return -5;
    *out = (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
    return 0;
}

static void pwr_ensure_mux_ready(void)
{
    g_pwr_cur_mux = -1;
    if (pwr_mux_select(0u) == 0) return;
    /* Preserve P0_6 (GEM3_EXP_RESET_B) while releasing P0_5 (IIC_MUX_RESET_B) on TCA6416A 0x20 */
    uint8_t reg, val_out = 0xFFu, val_cfg = 0xFFu;
    reg = 0x02u;
    if (pwr_i2c_send(0x20u, &reg, 1u) == 0) (void)pwr_i2c_recv(0x20u, &val_out, 1u);
    reg = 0x06u;
    if (pwr_i2c_send(0x20u, &reg, 1u) == 0) (void)pwr_i2c_recv(0x20u, &val_cfg, 1u);
    uint8_t cmd_out[2] = { 0x02u, (uint8_t)(val_out | 0x60u) };
    uint8_t cmd_cfg[2] = { 0x06u, (uint8_t)(val_cfg & ~0x60u) };
    (void)pwr_i2c_send(0x20u, cmd_out, 2u);
    (void)pwr_i2c_send(0x20u, cmd_cfg, 2u);
    delay_us(5000u);
    g_pwr_cur_mux = -1;
}

static void pwr_telem_init(void)
{
    memset((void *)g_pwr_hdr, 0, sizeof(*g_pwr_hdr));
    g_pwr_hdr->magic            = SPK_PWR_MAGIC;
    g_pwr_hdr->version          = SPK_PWR_VERSION;
    g_pwr_hdr->max_records      = SPK_PWR_MAX_RECORDS;
    g_pwr_hdr->sample_period_ms = SPK_PWR_PERIOD_MS;

    pwr_i2c_recover();
    pwr_ensure_mux_ready();

    /* Configure all 18 ZCU102 TI INA226 rails to 0x4B27:
     * 256x hardware avg, 1.1 ms VBUS + 1.1 ms VSHUNT (563.2 ms = ~149 images/sample),
     * continuous shunt & bus conversion — eliminates intra-image phase aliasing while
     * guaranteeing fresh, non-overlapping hardware averages at 1.00 Hz readback. */
    uint32_t cfg_ok_mask = 0u;
    for (uint32_t i = 0u; i < SPK_PWR_NUM_RAILS; ++i) {
        uint16_t cfg = 0u;
        int rc_w = pwr_ina_write16(PWR_RAILS[i].mux_ch, PWR_RAILS[i].addr, 0x00u, 0x4B27u);
        int rc_r = pwr_ina_read16(PWR_RAILS[i].mux_ch, PWR_RAILS[i].addr, 0x00u, &cfg);
        if (rc_w == 0 && rc_r == 0 && cfg == 0x4B27u) {
            cfg_ok_mask |= (1u << i);
        }
    }
    g_pwr_hdr->ina_cfg_ok_mask = cfg_ok_mask;
    delay_us(25000u);

    uint64_t now = rd_cntpct();
    g_pwr_step            = 0u;
    g_pwr_sweep_in_run    = 0u;
    g_pwr_sweep_start_ms  = 0u;
    g_pwr_err_mask        = 0u;
    g_pwr_sweep_next_tick = now;
    g_pwr_step_next_tick  = now;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void pwr_telem_reset_campaign(uint32_t clear_count, uint32_t start_delay_ms)
{
    if (clear_count != 0u) {
        g_pwr_hdr->count = 0u;
    }
    uint64_t now = rd_cntpct();
    uint64_t dt  = ((uint64_t)g_cntfrq * (uint64_t)start_delay_ms) / 1000ULL;
    g_pwr_step            = 0u;
    g_pwr_sweep_in_run    = 0u;
    g_pwr_sweep_start_ms  = 0u;
    g_pwr_err_mask        = 0u;
    g_pwr_sweep_next_tick = now + dt;
    g_pwr_step_next_tick  = now + dt;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void pwr_telem_tick(void)
{
    uint64_t now = rd_cntpct();
    if (g_pwr_step == 0u) {
        if ((int64_t)(now - g_pwr_sweep_next_tick) < 0) return;
        uint64_t period_ticks = ((uint64_t)g_cntfrq * (uint64_t)SPK_PWR_PERIOD_MS) / 1000ULL;
        g_pwr_sweep_next_tick += period_ticks;
        if ((int64_t)(now - g_pwr_sweep_next_tick) >= 0) {
            g_pwr_sweep_next_tick = now + period_ticks;
        }
        g_pwr_sweep_in_run   = (g_campaign_started != 0u && g_state == 2u) ? 1u : 0u;
        g_pwr_sweep_start_ms = (g_campaign_started != 0u)
                                   ? (uint32_t)(((now - g_sweep_t0) * 1000ULL) / g_cntfrq)
                                   : 0u;
        g_pwr_err_mask       = 0u;
    } else {
        if ((int64_t)(now - g_pwr_step_next_tick) < 0) return;
    }

    uint32_t rail   = g_pwr_step >> 1;
    uint32_t is_bus = g_pwr_step & 1u;
    uint16_t raw    = 0u;

    pl_service_nonblocking();
    int rc = pwr_ina_read16(PWR_RAILS[rail].mux_ch, PWR_RAILS[rail].addr, is_bus ? 0x02u : 0x01u, &raw);
    pl_service_nonblocking();

    if (rc == 0) {
        g_pwr_hdr->i2c_ok_reads += 1u;
        if (is_bus != 0u) g_pwr_cur_bus[rail]   = raw;
        else              g_pwr_cur_shunt[rail] = (int16_t)raw;
    } else {
        g_pwr_hdr->i2c_err_reads += 1u;
        g_pwr_err_mask |= (1u << rail);
        if (is_bus != 0u) g_pwr_cur_bus[rail]   = 0u;
        else              g_pwr_cur_shunt[rail] = 0;
    }

    g_pwr_step += 1u;
    g_pwr_step_next_tick = rd_cntpct() + ((uint64_t)g_cntfrq * (uint64_t)SPK_PWR_STEP_MS) / 1000ULL;

    if (g_pwr_step >= (SPK_PWR_NUM_RAILS * 2u)) {
        uint32_t pl_raw = Xil_In32(AMS_PL_TEMP_ADDR) & 0xFFFFu;
        uint32_t ps_raw = Xil_In32(AMS_PS_TEMP_ADDR) & 0xFFFFu;
        int32_t  pl_mc  = pwr_sysmon_raw_to_mdegc(pl_raw);
        int32_t  ps_mc  = pwr_sysmon_raw_to_mdegc(ps_raw);

        double pl7_w = 0.0, vccint_w = 0.0, ps10_w = 0.0, all18_w = 0.0;
        for (uint32_t i = 0u; i < SPK_PWR_NUM_RAILS; ++i) {
            if ((g_pwr_err_mask & (1u << i)) != 0u) continue;
            double v_sh_uv = (double)g_pwr_cur_shunt[i] * 2.5;
            double v_bus   = (double)g_pwr_cur_bus[i] * 0.00125;
            double curr_a  = v_sh_uv / (double)PWR_RAILS[i].r_shunt_uohm;
            if (curr_a < 0.0) curr_a = 0.0;
            double w = v_bus * curr_a;
            all18_w += w;
            if (PWR_RAILS[i].domain == PWR_DOM_PL) pl7_w += w;
            else if (PWR_RAILS[i].domain == PWR_DOM_PS) ps10_w += w;
            if (PWR_RAILS[i].is_vccint != 0u) vccint_w = w;
        }

        uint32_t pl7_mw    = (uint32_t)(pl7_w    * 1000.0 + 0.5);
        uint32_t vccint_mw = (uint32_t)(vccint_w * 1000.0 + 0.5);
        uint32_t ps10_mw   = (uint32_t)(ps10_w   * 1000.0 + 0.5);
        uint32_t all18_mw  = (uint32_t)(all18_w  * 1000.0 + 0.5);
        uint32_t el_ms     = (g_campaign_started != 0u)
                                 ? (uint32_t)(((rd_cntpct() - g_sweep_t0) * 1000ULL) / g_cntfrq)
                                 : 0u;

        g_pwr_hdr->latest_pl7_mw     = pl7_mw;
        g_pwr_hdr->latest_vccint_mw  = vccint_mw;
        g_pwr_hdr->latest_ps10_mw    = ps10_mw;
        g_pwr_hdr->latest_all18_mw   = all18_mw;
        g_pwr_hdr->latest_pl_temp_mc = pl_mc;
        g_pwr_hdr->latest_ps_temp_mc = ps_mc;
        g_pwr_hdr->latest_elapsed_ms = el_ms;
        g_pwr_hdr->total_sweeps     += 1u;

        if (g_pwr_sweep_in_run != 0u && g_campaign_started != 0u && g_state == 2u) {
            uint32_t idx = g_pwr_hdr->count;
            if (idx < SPK_PWR_MAX_RECORDS) {
                spk_pwr_rec_t *rec    = &g_pwr_recs[idx];
                rec->elapsed_ms       = el_ms;
                rec->popped_images    = g_popped;
                rec->write_seq        = g_write_seq;
                rec->pl_state         = g_state;
                rec->pl_cycles        = g_latest_pl_cycles;
                rec->starve_cycles    = g_hw_ring_supported ? pl_rd(SPK_REG_STREAM_STARVE_CYCLES) : 0u;
                rec->result_bp_cycles = pl_rd(SPK_REG_V8_RESULT_BP);
                rec->pl_temp_raw      = pl_raw;
                rec->ps_temp_raw      = ps_raw;
                rec->i2c_err_mask     = g_pwr_err_mask;
                rec->sweep_start_ms   = g_pwr_sweep_start_ms;
                for (uint32_t i = 0u; i < SPK_PWR_NUM_RAILS; ++i) {
                    rec->shunt_raw[i] = g_pwr_cur_shunt[i];
                    rec->bus_raw[i]   = g_pwr_cur_bus[i];
                }
                rec->pl7_mw           = pl7_mw;
                rec->ps10_mw          = ps10_mw;
                __asm__ volatile("dsb sy" ::: "memory");
                g_pwr_hdr->count = idx + 1u;
            }
        }
        __asm__ volatile("dsb sy" ::: "memory");
        g_pwr_step = 0u;
    }
}

/* ---- PL Campaign Launch & Non-Blocking Result Drain ---- */
static void pl_clear_shell(void)
{
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_CLEAR);
    for (uint32_t g = 0u; g < 50000000u; ++g) {
        uint32_t st = pl_rd(SPK_REG_STATUS);
        if ((st & 1u) != 0u && (st & 4u) == 0u) break;
    }
}

static void pl_launch_hw_ring_campaign(void)
{
    pl_clear_shell();
    pl_wr(SPK_REG_V8_F23_MASK, SPK_DEFAULT_F23_MASK);
    pl_wr(SPK_REG_TF_SUPPORT_SCOPE, SPK_DEFAULT_TF_SUPPORT_SCOPE);

    pl_wr(SPK_REG_IMAGE_BASE, (uint32_t)RING_DDR_BASE);
    pl_wr(SPK_REG_V8_IMAGE_STRIDE, IMAGE_BYTES);
    pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, (uint32_t)RING_DDR_LAST);
    pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, 0x00001001u); /* campaign_enable = 1 */
    pl_wr(SPK_REG_STREAM_CONFIG, SPK_STREAM_CFG(g_total_images, 1u));
    __asm__ volatile("dsb sy" ::: "memory");
    pl_wr(SPK_REG_STREAM_WRITE_SEQ, g_write_seq);
    pl_wr(SPK_REG_RUN_NONCE, g_run_nonce);

    for (uint32_t g = 0u; g < 50000000u; ++g) {
        if ((pl_rd(SPK_REG_STATUS) & 1u) != 0u) break;
    }
    g_sweep_t0          = rd_cntpct();
    g_prev_retire_cyc32 = 0u;
    g_campaign_started  = 1u;
    g_state             = 2u;
    g_summary->status   = 4u;
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_START);
    pwr_telem_reset_campaign(0u, 50u);
}

static void pl_launch_legacy_batch(uint32_t start_img, uint32_t count)
{
    /* Legacy 16-image fallback: requires contiguous slots without wrapping RING_SLOTS */
    uint32_t slot = start_img & RING_SLOT_MASK;
    if (slot + count > RING_SLOTS) {
        count = RING_SLOTS - slot;
    }
    uint32_t base   = (uint32_t)RING_DDR_BASE + slot * IMAGE_BYTES;
    uint32_t stride = (count <= 1u) ? 0u : IMAGE_BYTES;
    uint32_t last   = base + (count > 1u ? (count - 1u) * IMAGE_BYTES : 0u);

    pl_clear_shell();
    pl_wr(SPK_REG_V8_F23_MASK, SPK_DEFAULT_F23_MASK);
    pl_wr(SPK_REG_TF_SUPPORT_SCOPE, SPK_DEFAULT_TF_SUPPORT_SCOPE);
    pl_wr(SPK_REG_V8_IMAGE_STRIDE, stride);
    pl_wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
    pl_wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(count));
    pl_wr(SPK_REG_IMAGE_BASE, base);
    pl_wr(SPK_REG_RUN_NONCE, g_leg_nonce++);
    __asm__ volatile("dsb sy" ::: "memory");

    for (uint32_t g = 0u; g < 50000000u; ++g) {
        if ((pl_rd(SPK_REG_STATUS) & 1u) != 0u) break;
    }
    if (!g_campaign_started) {
        g_sweep_t0         = rd_cntpct();
        g_campaign_started = 1u;
        g_state            = 2u;
        g_summary->status  = 4u;
        pwr_telem_reset_campaign(0u, 50u);
    }
    g_leg_active   = 1u;
    g_leg_base_img = start_img;
    g_leg_count    = count;
    g_leg_got      = 0u;
    pl_wr(SPK_REG_CONTROL, SPK_CTRL_CMD_START);
}

static void pl_service_nonblocking(void)
{
    if (g_state == 0u || g_state == 9u || g_state == 0xEEu) {
        return;
    }

    if (g_hw_ring_supported) {
        if (!g_campaign_started) {
            return;
        }
        /* Drain 2-entry hardware result FIFO continuously so PL never backpressures */
        while (g_popped < g_total_images) {
            uint32_t head = pl_rd(SPK_REG_V8_RESULT_HEAD);
            if ((head & 1u) == 0u) break;

            uint32_t img8   = (head >> 16) & 0xFFu;
            uint32_t gen    = (head >> 8)  & 0xFFu;
            uint32_t t1i    = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
            int32_t  t1l    = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
            uint32_t cyc_lo = pl_rd(SPK_REG_V8_RESULT_CYCLES_LO);
            uint32_t cyc_hi = pl_rd(SPK_REG_V8_RESULT_CYCLES_HI);

            /* Pop immediately to release the hardware context slot! */
            pl_wr(SPK_REG_V8_RESULT_POP, (img8 << 16) | (gen << 8) | 1u);

            uint32_t global_img = g_popped;
            uint64_t cyc64 = ((uint64_t)cyc_hi << 32) | (uint64_t)cyc_lo;
            g_latest_pl_cycles = cyc64;

            if (global_img < g_labels_count && t1i == (uint32_t)g_labels[global_img]) {
                g_hits += 1u;
            }
            if (global_img < MAX_RECORDED_IMAGES) {
                g_results[global_img].img_idx    = global_img;
                g_results[global_img].top1_index = t1i;
                g_results[global_img].top1_logit = t1l;
                g_cumhits[global_img]            = g_hits;
                g_imgcyc64[global_img]           = cyc64;
            }
            if (global_img > 0u) {
                uint32_t dcyc = cyc_lo - g_prev_retire_cyc32;
                g_summary->last_chunk_cycles = dcyc;
                if (global_img >= 4u) {
                    if (dcyc < g_summary->min_chunk_cycles) g_summary->min_chunk_cycles = dcyc;
                    if (dcyc > g_summary->max_chunk_cycles) g_summary->max_chunk_cycles = dcyc;
                }
            }
            g_prev_retire_cyc32 = cyc_lo;
            g_popped += 1u;
        }

        uint32_t fc = pl_rd(SPK_REG_FAULT_CODE);
        if ((fc & 0xFFFFu) != 0u) {
            g_summary->fault  = fc;
            g_state           = 0xEEu;
            g_summary->status = 0xEEu;
            flush_summary();
            return;
        }

        if (g_popped == g_total_images) {
            /* Wait for terminal DONE + QUIESCENT certificate (0x88) */
            for (uint32_t g = 0u; g < 50000000u; ++g) {
                if ((pl_rd(SPK_REG_V8_CAMPAIGN_STATUS) & SPK_CAMPAIGN_TERMINAL_MASK) == SPK_CAMPAIGN_TERMINAL_MASK) break;
                if ((pl_rd(SPK_REG_FAULT_CODE) & 0xFFFFu) != 0u) break;
            }
            uint32_t t_lo = pl_rd(SPK_REG_TOTAL_CYCLES_LO);
            uint32_t t_hi = pl_rd(SPK_REG_TOTAL_CYCLES_HI);
            g_latest_pl_cycles           = ((uint64_t)t_hi << 32) | (uint64_t)t_lo;
            g_summary->f23_active_mask   = pl_rd(SPK_REG_V8_F23_ACTIVE_MASK);
            g_summary->stream_starve_cyc = pl_rd(SPK_REG_STREAM_STARVE_CYCLES);
            g_summary->stream_result_bp  = pl_rd(SPK_REG_V8_RESULT_BP);
            g_summary->fault             = pl_rd(SPK_REG_FAULT_CODE);

            __asm__ volatile("dsb sy" ::: "memory");

            g_state = ((g_summary->fault & 0xFFFFu) == 0u) ? 9u : 0xEEu;
            g_summary->status = g_state;
        }
    } else {
        /* Legacy 16-image campaign fallback for non-streaming bitstreams */
        if (g_leg_active) {
            while (g_leg_got < g_leg_count) {
                uint32_t head = pl_rd(SPK_REG_V8_RESULT_HEAD);
                if ((head & 1u) == 0u) break;
                uint32_t img8 = (head >> 16) & 0xFFu;
                uint32_t gen  = (head >> 8)  & 0xFFu;
                uint32_t t1i  = pl_rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
                int32_t  t1l  = (int32_t)pl_rd(SPK_REG_TOP1_LOGIT);
                uint32_t clo  = pl_rd(SPK_REG_V8_RESULT_CYCLES_LO);
                uint32_t chi  = pl_rd(SPK_REG_V8_RESULT_CYCLES_HI);
                pl_wr(SPK_REG_V8_RESULT_POP, (img8 << 16) | (gen << 8) | 1u);

                uint32_t global_img = g_leg_base_img + img8;
                uint64_t bcyc64 = g_leg_cycles_sum + (((uint64_t)chi << 32) | (uint64_t)clo);
                if (global_img < g_labels_count && t1i == (uint32_t)g_labels[global_img]) {
                    g_hits += 1u;
                }
                if (global_img < MAX_RECORDED_IMAGES) {
                    g_results[global_img].img_idx    = global_img;
                    g_results[global_img].top1_index = t1i;
                    g_results[global_img].top1_logit = t1l;
                    g_cumhits[global_img]            = g_hits;
                    g_imgcyc64[global_img]           = bcyc64;
                }
                g_leg_got += 1u;
                g_popped  += 1u;
            }
            if (g_leg_got == g_leg_count) {
                for (uint32_t g = 0u; g < 50000000u; ++g) {
                    if ((pl_rd(SPK_REG_V8_CAMPAIGN_STATUS) & SPK_CAMPAIGN_TERMINAL_MASK) == SPK_CAMPAIGN_TERMINAL_MASK) break;
                }
                uint32_t tlo = pl_rd(SPK_REG_TOTAL_CYCLES_LO);
                uint32_t thi = pl_rd(SPK_REG_TOTAL_CYCLES_HI);
                g_leg_cycles_sum  += (((uint64_t)thi << 32) | (uint64_t)tlo);
                g_latest_pl_cycles = g_leg_cycles_sum;
                g_leg_active       = 0u;
                if (g_popped == g_total_images) {
                    __asm__ volatile("dsb sy" ::: "memory");
                    g_state           = 9u;
                    g_summary->status = 9u;
                }
            }
        }
        if (!g_leg_active && g_popped < g_total_images) {
            if (!g_campaign_started && g_write_seq < g_prefill_images && g_write_seq < g_total_images) {
                return;
            }
            uint32_t avail = g_write_seq - g_popped;
            uint32_t rem   = g_total_images - g_popped;
            uint32_t batch = (rem < 16u) ? rem : 16u;
            if (avail >= batch) {
                pl_launch_legacy_batch(g_popped, batch);
            }
        }
    }

    g_summary->images           = g_popped;
    g_summary->chunks_done      = g_popped;
    g_summary->chunks_target    = g_total_images;
    g_summary->top1_hits        = g_hits;
    g_summary->total_cycles_lo  = (uint32_t)(g_latest_pl_cycles & 0xFFFFFFFFULL);
    g_summary->total_cycles_hi  = (uint32_t)(g_latest_pl_cycles >> 32);
    g_summary->stream_write_seq = g_write_seq;
    if (g_campaign_started) {
        g_summary->elapsed_ms = (uint32_t)(((rd_cntpct() - g_sweep_t0) * 1000ULL) / g_cntfrq);
    }
}

static void send_status_ack(void)
{
    spk_eth_ack_t ack;
    memset(&ack, 0, sizeof(ack));
    ack.magic            = SPK_UDP_MAGIC;
    ack.cmd              = CMD_STATUS_ACK;
    ack.mode             = (uint16_t)g_hw_ring_supported;
    ack.session_id       = g_session_id;
    ack.state            = g_state;
    ack.write_seq        = g_write_seq;
    ack.popped_images    = g_popped;
    ack.top1_hits        = g_hits;
    ack.total_images     = g_total_images;
    if (g_write_seq < g_total_images) {
        uint32_t wslot = g_write_seq & RX_WIN_MASK;
        for (uint32_t k = 0u; k < 5u; ++k) {
            ack.bmap0[k] = g_win_bmap[wslot][k];
        }
    }
    ack.pl_build_id      = pl_rd(SPK_REG_BUILD_ID);
    ack.pl_status        = pl_rd(SPK_REG_STATUS);
    ack.pl_fault         = pl_rd(SPK_REG_FAULT_CODE);
    ack.starve_cycles    = g_hw_ring_supported ? pl_rd(SPK_REG_STREAM_STARVE_CYCLES) : 0u;
    ack.result_bp_cycles = pl_rd(SPK_REG_V8_RESULT_BP);
    ack.latest_pl_cycles = g_latest_pl_cycles;
    ack.fw_elapsed_ms    = g_summary->elapsed_ms;
    ack.link_speed_mbps  = g_link_speed;
    send_udp_reply(&ack, sizeof(ack));
}

/* ---- UDP Command Handler ---- */
static void handle_spk_udp(const uint8_t *payload, uint32_t len)
{
    if (len < 8u) return;
    uint32_t magic = *(const uint32_t *)payload;
    if (magic != SPK_UDP_MAGIC) return;
    uint16_t cmd = *(const uint16_t *)(payload + 4);

    if (cmd == CMD_HELLO && len >= sizeof(pkt_hello_t)) {
        const pkt_hello_t *h = (const pkt_hello_t *)payload;
        if ((h->flags & HELLO_FLAG_RESET) != 0u || h->session_id != g_session_id) {
            pl_clear_shell();
            if (g_hw_ring_supported) {
                pl_wr(SPK_REG_STREAM_CONFIG, 0u);
                pl_wr(SPK_REG_STREAM_WRITE_SEQ, 0u);
            }
            memset(g_win_bmap, 0, sizeof(g_win_bmap));
            memset(g_win_cnt,  0, sizeof(g_win_cnt));
            g_session_id       = h->session_id;
            g_total_images     = (h->total_images > 0u) ? h->total_images : 50000u;
            g_prefill_images   = (h->prefill_images > 0u) ? h->prefill_images : 512u;
            if (g_prefill_images > g_total_images) g_prefill_images = g_total_images;
            if (g_prefill_images > (RING_SLOTS - 32u)) g_prefill_images = RING_SLOTS - 32u;
            g_run_nonce        = (h->nonce != 0u) ? h->nonce : 0x26120901u;
            g_write_seq        = 0u;
            g_popped           = 0u;
            g_hits             = 0u;
            g_campaign_started = 0u;
            g_leg_active       = 0u;
            g_leg_cycles_sum   = 0u;
            g_latest_pl_cycles = 0u;
            g_state            = 1u;
            g_summary->images  = 0u;
            g_summary->fault   = 0u;
            g_summary->top1_hits = 0u;
            g_summary->chunks_done = 0u;
            g_summary->chunks_target = g_total_images;
            g_summary->min_chunk_cycles = 0xFFFFFFFFu;
            g_summary->max_chunk_cycles = 0u;
            pwr_telem_reset_campaign(1u, 0u);
            set_summary_stage(3u);
        }
        send_status_ack();
    } else if (cmd == CMD_MEM_WRITE && len >= sizeof(pkt_mem_write_hdr_t)) {
        const pkt_mem_write_hdr_t *mw = (const pkt_mem_write_hdr_t *)payload;
        if (sizeof(pkt_mem_write_hdr_t) + mw->len <= len && mw->len > 0u) {
            memcpy((void *)(uintptr_t)mw->ddr_addr, payload + sizeof(pkt_mem_write_hdr_t), mw->len);
            if ((mw->ddr_addr < NONCACHE_DMA_BASE     || mw->ddr_addr >= (NONCACHE_DMA_BASE + NONCACHE_DMA_BYTES)) &&
                (mw->ddr_addr < NONCACHE_SUMMARY_BASE || mw->ddr_addr >= (NONCACHE_SUMMARY_BASE + 0x00200000UL)) &&
                (mw->ddr_addr < RING_DDR_BASE         || mw->ddr_addr >= RING_NONCACHE_END)) {
                Xil_DCacheFlushRange((uintptr_t)mw->ddr_addr, align64(mw->len));
            }
            if ((mw->region_offset + mw->len) >= mw->total_region_bytes) {
                uint32_t base_addr = mw->ddr_addr - mw->region_offset;
                if (base_addr == (uint32_t)SPK_LABELS_DDR_ADDR) {
                    g_labels_count = mw->total_region_bytes / sizeof(uint16_t);
                    g_summary->labels_loaded = g_labels_count;
                    flush_summary();
                }
            }
        }
        pkt_mem_ack_hdr_t mack = { SPK_UDP_MAGIC, CMD_MEM_WRITE_ACK, mw->len, mw->seq, mw->ddr_addr };
        send_udp_reply(&mack, sizeof(mack));
    } else if (cmd == CMD_MEM_READ && len >= sizeof(pkt_mem_read_t)) {
        const pkt_mem_read_t *mr = (const pkt_mem_read_t *)payload;
        uint16_t rlen = (mr->req_len <= 1408u) ? mr->req_len : 1408u;
        static uint8_t rbuf[sizeof(pkt_mem_ack_hdr_t) + 1408u];
        pkt_mem_ack_hdr_t *rh = (pkt_mem_ack_hdr_t *)rbuf;
        rh->magic    = SPK_UDP_MAGIC;
        rh->cmd      = CMD_MEM_READ_ACK;
        rh->len      = rlen;
        rh->seq      = mr->seq;
        rh->ddr_addr = mr->ddr_addr;
        memcpy(rbuf + sizeof(pkt_mem_ack_hdr_t), (const void *)(uintptr_t)mr->ddr_addr, rlen);
        send_udp_reply(rbuf, sizeof(pkt_mem_ack_hdr_t) + rlen);
    } else if (cmd == CMD_IMG_CHUNK && len >= sizeof(pkt_img_chunk_hdr_t)) {
        const pkt_img_chunk_hdr_t *ic = (const pkt_img_chunk_hdr_t *)payload;
        uint32_t img_idx  = ic->img_idx;
        uint32_t chunk_id = ic->chunk_id;
        uint32_t plen     = ic->payload_len;
        uint32_t prev_wr  = g_write_seq;

        if (sizeof(pkt_img_chunk_hdr_t) + plen <= len &&
            chunk_id < IMG_CHUNKS_PER_IMAGE &&
            img_idx >= g_write_seq &&
            img_idx < (g_write_seq + RX_WIN_IMAGES) &&
            img_idx < g_total_images &&
            (img_idx - g_popped) < (RING_SLOTS - 8u)) {

            uint32_t exp_len = (chunk_id + 1u == IMG_CHUNKS_PER_IMAGE) ? IMG_LAST_CHUNK_BYTES : IMG_CHUNK_STRIDE;
            if (plen == exp_len) {
                /* Direct 64B NEON burst copy from L1-cached RX buf into Non-Cacheable PL DDR Ring Slot */
                uintptr_t dst = RING_DDR_BASE +
                                (uintptr_t)(img_idx & RING_SLOT_MASK) * IMAGE_BYTES +
                                (uintptr_t)chunk_id * IMG_CHUNK_STRIDE;
                const uint8_t *src = payload + sizeof(pkt_img_chunk_hdr_t);
                uint8_t *dp = (uint8_t *)dst;
                uint32_t rem = plen;
                while (rem >= 64u) {
                    __asm__ volatile(
                        "ldp q0, q1, [%[s]]\n\t"
                        "ldp q2, q3, [%[s], #32]\n\t"
                        "stp q0, q1, [%[d]]\n\t"
                        "stp q2, q3, [%[d], #32]\n\t"
                        :
                        : [s] "r"(src), [d] "r"(dp)
                        : "q0", "q1", "q2", "q3", "memory"
                    );
                    src += 64u;
                    dp  += 64u;
                    rem -= 64u;
                }
                if (rem > 0u) memcpy(dp, src, rem);

                uint32_t wslot = img_idx & RX_WIN_MASK;
                uint32_t word  = chunk_id >> 5;
                uint32_t mask  = 1u << (chunk_id & 31u);
                if ((g_win_bmap[wslot][word] & mask) == 0u) {
                    g_win_bmap[wslot][word] |= mask;
                    g_win_cnt[wslot] += 1u;
                }

                while (g_write_seq < g_total_images &&
                       g_win_cnt[g_write_seq & RX_WIN_MASK] == IMG_CHUNKS_PER_IMAGE) {
                    uint32_t cslot = g_write_seq & RX_WIN_MASK;
                    g_win_cnt[cslot] = 0u;
                    for (uint32_t k = 0u; k < 5u; ++k) g_win_bmap[cslot][k] = 0u;
                    g_write_seq += 1u;
                }

                if (g_write_seq != prev_wr) {
                    __asm__ volatile("dsb sy" ::: "memory");
                    if (!g_campaign_started) {
                        if (g_write_seq >= g_prefill_images || g_write_seq == g_total_images) {
                            if (g_hw_ring_supported) {
                                pl_launch_hw_ring_campaign();
                            } else {
                                pl_service_nonblocking();
                            }
                        }
                    } else if (g_hw_ring_supported && g_state == 2u) {
                        pl_wr(SPK_REG_STREAM_WRITE_SEQ, g_write_seq);
                    }
                }
            }
        }
        if (ic->ack_req != 0u || g_write_seq != prev_wr) {
            pl_service_nonblocking();
            send_status_ack();
        }
    } else if (cmd == CMD_QUERY_STATUS) {
        pl_service_nonblocking();
        send_status_ack();
    }
}

/* ---- Raw Ethernet Frame Parser (ARP + IPv4/ICMP + IPv4/UDP) ---- */
static void process_rx_frame(const uint8_t *frm, uint32_t len)
{
    if (len < 42u) return;
    uint16_t eth_type = rd_be16(frm + 12);

    if (eth_type == 0x0806u) {
        /* ARP Request (htype=1, ptype=0x0800, hlen=6, plen=4, oper=1) */
        const uint8_t *arp = frm + 14;
        if (rd_be16(arp + 0) == 1u && rd_be16(arp + 2) == 0x0800u &&
            rd_be16(arp + 6) == 1u && rd_be32(arp + 24) == g_board_ip) {
            uint8_t *rep = gem3_alloc_tx_buf();
            memcpy(rep + 0, arp + 8, 6);
            memcpy(rep + 6, g_board_mac, 6);
            wr_be16(rep + 12, 0x0806u);

            uint8_t *ra = rep + 14;
            wr_be16(ra + 0, 1u);
            wr_be16(ra + 2, 0x0800u);
            ra[4] = 6u;
            ra[5] = 4u;
            wr_be16(ra + 6, 2u); /* ARP Reply */
            memcpy(ra + 8, g_board_mac, 6);
            wr_be32(ra + 14, g_board_ip);
            memcpy(ra + 18, arp + 8, 6);
            memcpy(ra + 24, arp + 14, 4);
            memset(rep + 42, 0, 18);
            gem3_send_frame(rep, 60u);
        }
        return;
    }

    if (eth_type != 0x0800u) return;

    const uint8_t *ip = frm + 14;
    if ((ip[0] >> 4) != 4u) return;
    uint32_t ihl = (uint32_t)(ip[0] & 0x0Fu) * 4u;
    if (ihl < 20u || len < 14u + ihl) return;
    uint32_t ip_tot = rd_be16(ip + 2);
    if (14u + ip_tot > len) return;

    uint32_t dst_ip = rd_be32(ip + 16);
    if (dst_ip != g_board_ip && dst_ip != 0xFFFFFFFFu) return;

    uint8_t proto = ip[9];
    if (proto == 1u && ip_tot >= ihl + 8u) {
        /* ICMP Echo Request (ping) -> Echo Reply */
        const uint8_t *icmp = ip + ihl;
        uint32_t icmp_len = ip_tot - ihl;
        if (icmp[0] == 8u && icmp[1] == 0u && (14u + 20u + icmp_len) <= 1518u) {
            uint8_t *rep = gem3_alloc_tx_buf();
            memcpy(rep + 0, frm + 6, 6);
            memcpy(rep + 6, g_board_mac, 6);
            wr_be16(rep + 12, 0x0800u);

            uint8_t *rip = rep + 14;
            memcpy(rip, ip, 20u);
            rip[0] = 0x45u;
            wr_be16(rip + 2, (uint16_t)(20u + icmp_len));
            wr_be16(rip + 10, 0u);
            wr_be32(rip + 12, g_board_ip);
            memcpy(rip + 16, ip + 12, 4u);
            wr_be16(rip + 10, ipv4_checksum(rip, 20u));

            uint8_t *ricmp = rip + 20;
            memcpy(ricmp, icmp, icmp_len);
            ricmp[0] = 0u; /* Echo Reply */
            wr_be16(ricmp + 2, 0u);
            uint16_t csum = ipv4_checksum(ricmp, (icmp_len & ~1u));
            if ((icmp_len & 1u) != 0u) {
                /* Odd-byte ICMP tail fix */
                uint8_t tmp[1500];
                memcpy(tmp, ricmp, icmp_len);
                tmp[icmp_len] = 0u;
                csum = ipv4_checksum(tmp, icmp_len + 1u);
            }
            wr_be16(ricmp + 2, csum);
            gem3_send_frame(rep, 14u + 20u + icmp_len);
        }
        return;
    }

    if (proto == 17u && ip_tot >= ihl + 8u) {
        const uint8_t *udp = ip + ihl;
        uint16_t dst_port = rd_be16(udp + 2);
        if (dst_port != g_udp_port) return;
        uint16_t udp_len = rd_be16(udp + 4);
        if (udp_len < 8u || ihl + udp_len > ip_tot) return;

        /* Latch peer address for reply */
        memcpy(g_peer_mac, frm + 6, 6);
        g_peer_ip   = rd_be32(ip + 12);
        g_peer_port = rd_be16(udp + 0);

        handle_spk_udp(udp + 8, (uint32_t)udp_len - 8u);
    }
}

static void gem3_poll_rx(void)
{
    XEmacPs_BdRing *rx_ring = &XEmacPs_GetRxRing(&g_emac);
    XEmacPs_Bd *rx_bds = NULL;
    uint32_t n = XEmacPs_BdRingFromHwRx(rx_ring, 128u, &rx_bds);
    if (n == 0u) {
        uint32_t rxsr = XEmacPs_ReadReg(g_emac.Config.BaseAddress, XEMACPS_RXSR_OFFSET);
        if (rxsr != 0u) {
            XEmacPs_WriteReg(g_emac.Config.BaseAddress, XEMACPS_RXSR_OFFSET, rxsr);
        }
        return;
    }

    XEmacPs_Bd *cur = rx_bds;
    uintptr_t saved_addrs[128];
    uint32_t  saved_lens[128];
    /* Batch-invalidate L1/L2 cache lines for all received DMA buffers with a single dsb sy */
    for (uint32_t i = 0u; i < n; ++i) {
        uintptr_t buf_addr = (uintptr_t)(XEmacPs_BdRead(cur, XEMACPS_BD_ADDR_OFFSET) & XEMACPS_RXBUF_ADD_MASK);
        uint32_t flen = (uint32_t)XEmacPs_GetRxFrameSize(&g_emac, cur);
        saved_addrs[i] = buf_addr;
        saved_lens[i]  = flen;
        if (flen >= 42u && flen <= PKT_BUF_STRIDE) {
            uintptr_t end = (buf_addr + flen + 63u) & ~(uintptr_t)63u;
            for (uintptr_t p = buf_addr & ~(uintptr_t)63u; p < end; p += 64u) {
                __asm__ volatile("dc ivac, %0" :: "r"(p) : "memory");
            }
        }
        cur = XEmacPs_BdRingNext(rx_ring, cur);
    }
    __asm__ volatile("dsb sy" ::: "memory");

    for (uint32_t i = 0u; i < n; ++i) {
        g_summary->eth_rx_packets += 1u;
        if (saved_lens[i] >= 42u && saved_lens[i] <= PKT_BUF_STRIDE) {
            process_rx_frame((const uint8_t *)saved_addrs[i], saved_lens[i]);
        }
    }

    (void)XEmacPs_BdRingFree(rx_ring, n, rx_bds);

    XEmacPs_Bd *re_bds = NULL;
    if (XEmacPs_BdRingAlloc(rx_ring, n, &re_bds) == XST_SUCCESS) {
        cur = re_bds;
        for (uint32_t i = 0u; i < n; ++i) {
            XEmacPs_BdWrite(cur, XEMACPS_BD_STAT_OFFSET, 0u);
            XEmacPs_BdSetAddressRx(cur, saved_addrs[i]);
            __asm__ volatile("dmb oshst" ::: "memory");
            XEmacPs_BdClearRxNew(cur);
            cur = XEmacPs_BdRingNext(rx_ring, cur);
        }
        __asm__ volatile("dsb sy" ::: "memory");
        (void)XEmacPs_BdRingToHw(rx_ring, n, re_bds);
    }
}

int main(void)
{
    g_cntfrq = rd_cntfrq();
    if (g_cntfrq == 0u) g_cntfrq = 100000000u;

    configure_noncache_regions();

    memset((void *)g_summary, 0, sizeof(*g_summary));
    g_summary->magic            = SPK_SUMMARY_MAGIC;
    g_summary->min_chunk_cycles = 0xFFFFFFFFu;
    set_summary_stage(1u);

    /* Check optional JTAG override mailbox at 0x0EFF0000 */
    Xil_DCacheInvalidateRange(SPK_ETH_OVR_ADDR, 64u);
    if (g_ovr->magic == SPK_ETH_OVR_MAGIC) {
        if (g_ovr->total_images > 0u)   g_total_images   = g_ovr->total_images;
        if (g_ovr->prefill_images > 0u) g_prefill_images = g_ovr->prefill_images;
        if (g_ovr->board_ip_host != 0u) g_board_ip       = g_ovr->board_ip_host;
        if (g_ovr->udp_port != 0u)      g_udp_port       = (uint16_t)g_ovr->udp_port;
        g_ovr->magic = 0u;
        Xil_DCacheFlushRange(SPK_ETH_OVR_ADDR, 64u);
    }

    g_hw_ring_supported       = (pl_rd(SPK_REG_STREAM_MAGIC) == SPK_STREAM_MAGIC_VALUE) ? 1u : 0u;
    g_summary->stream_mode_hw = g_hw_ring_supported;
    g_summary->eth_board_ip   = g_board_ip;
    g_summary->chunks_target  = g_total_images;
    flush_summary();

    pl_clear_shell();
    if (g_hw_ring_supported) {
        pl_wr(SPK_REG_STREAM_CONFIG, 0u);
        pl_wr(SPK_REG_STREAM_WRITE_SEQ, 0u);
    }

    if (gem3_init() != 0) {
        g_summary->fault = 0xE740u; /* Ethernet link / PHY init failed */
        set_summary_stage(0xEEu);
        for (;;) { }
    }

    pwr_telem_init();

    set_summary_stage(2u); /* Stage 2 = GEM3 Gigabit Ethernet Link UP & INA226 Telemetry Ready! */

    uint64_t last_flush = rd_cntpct();
    uint64_t flush_period = g_cntfrq / 20u; /* 50 ms JTAG summary mirror refresh */

    for (;;) {
        gem3_poll_rx();
        pl_service_nonblocking();
        gem3_reclaim_tx();
        pwr_telem_tick();

        uint64_t now = rd_cntpct();
        if ((now - last_flush) >= flush_period) {
            flush_summary();
            last_flush = now;
        }
    }
    return 0;
}
