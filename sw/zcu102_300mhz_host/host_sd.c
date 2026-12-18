/* host_sd.c - ZCU102 standalone SD-card runner for the Spikformer 300 MHz shell.
 *
 * Boot chain: BOOT.BIN = FSBL + bitstream + this ELF. The FSBL configures the
 * PL and releases its reset, so the shell is alive when main() starts.
 * Also supports direct JTAG launch (`dow spikformer_sd.elf; con`) with optional
 * override block at SPK_OVERRIDE_ADDR (0x0EFF0000).
 *
 * Key V8 hardware & throughput invariants enforced here:
 *   1. F23_MASK (0x214) = 31 (Conv F23 on, TF program-61 F23 off) and
 *      TF_SUPPORT_SCOPE (0x22C) = 1 programmed after shell CLEAR.
 *   2. One-pass FAT32 directory pre-indexing of /IMAGES/C0000..C4999.BIN plus
 *      pre-opening next chunk BEFORE campaign_start(), eliminating O(N^2) FAT32
 *      directory scans and preventing any f_open() stall during PL execution.
 *   3. Non-blocking result FIFO service interleaved between 32 KiB SD DMA slices
 *      so the 2-entry hardware result FIFO never backpressures PL execution.
 *   4. Terminal campaign completion wait ((CAMPAIGN_STATUS & 0x88) == 0x88)
 *      before latching REG_TOTAL_CYCLES_LO (0x040) or issuing next CLEAR (2),
 *      eliminating busy-clear fault 0x00010016 and reporting exact PL cycles.
 *   5. DCache invalidate before SD ADMA2 reads and DCache flush after reads.
 *   6. All predictions & chunk cycles buffered in DDR (0x0F010000 / 0x0F100000)
 *      and flushed to /RESULTS.TXT in a single buffered sequential write pass.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "xil_types.h"
#include "xil_printf.h"
#include "xil_cache.h"
#include "xil_io.h"
#include "ff.h"
#include "spikformer_regs.h"

#define IMAGE_BYTES           0x00031000u
#define SD_SLICE_BYTES        32768u
#define MAX_RECORDED_IMAGES   55000u
#define MAX_RECORDED_CHUNKS   5500u

/* Optional JTAG override block at 0x0EFF0000 (one-shot, cleared on read). */
#define SPK_OVERRIDE_ADDR     0x0EFF0000u
#define SPK_OVERRIDE_MAGIC    0x53504B4Fu  /* "SPKO" */
#define SPK_BOOTUPD_MAGIC     0x424F4F54u  /* "BOOT" */
#define SPK_BOOT_STAGE_ADDR   0x30000000u

#define SPK_OVR_SKIP_PAYLOADS 0x01u
#define SPK_OVR_SKIP_RESULTS  0x02u
#define SPK_OVR_QUIET_IMG     0x04u

typedef struct {
    uint32_t magic;
    uint32_t chunks;
    uint32_t per_chunk;
    uint32_t chunk_stride;
    uint32_t start_chunk;
    uint32_t flags;
    uint32_t boot_bytes;
    uint32_t boot_checksum;
} spk_override_t;

/* Summary block at 0x0F000000 (preserves legacy 36-word prefix at 0x00..0x8F). */
#define SPK_SUMMARY_ADDR      0x0F000000u
#define SPK_SUMMARY_MAGIC     0x53504B38u  /* "SPK8" */

typedef struct {
    unsigned magic;              /* 0x00 */
    unsigned images;             /* 0x04 */
    unsigned status;             /* 0x08 */
    unsigned fault;              /* 0x0C */
    unsigned top1_index[16];     /* 0x10..0x4F */
    unsigned top1_logit[16];     /* 0x50..0x8F */
    unsigned chunks_done;        /* 0x90 */
    unsigned chunks_target;      /* 0x94 */
    unsigned labels_loaded;      /* 0x98 */
    unsigned top1_hits;          /* 0x9C */
    unsigned last_chunk_cycles;  /* 0xA0 */
    unsigned min_chunk_cycles;   /* 0xA4 */
    unsigned max_chunk_cycles;   /* 0xA8 */
    unsigned f23_active_mask;    /* 0xAC */
    unsigned total_cycles_lo;    /* 0xB0 */
    unsigned total_cycles_hi;    /* 0xB4 */
    unsigned elapsed_ms;         /* 0xB8 */
    unsigned boot_write_sum;     /* 0xBC */
} spk_summary_t;

typedef struct {
    uint32_t img_idx;
    uint32_t top1_index;
    int32_t  top1_logit;
} spk_img_rec_t;

#define SPK_RESULTS_DDR_ADDR  0x0F010000u
#define SPK_CYCLES_DDR_ADDR   0x0F100000u
#define SPK_LABELS_DDR_ADDR   0x0F110000u
#define SPK_SCLUST_DDR_ADDR   0x0F140000u
#define SPK_FSIZE_DDR_ADDR    0x0F150000u

static volatile spk_override_t *const g_override = (volatile spk_override_t *)(uintptr_t)SPK_OVERRIDE_ADDR;
static spk_summary_t           *const g_summary  = (spk_summary_t *)(uintptr_t)SPK_SUMMARY_ADDR;
static spk_img_rec_t           *const g_results  = (spk_img_rec_t *)(uintptr_t)SPK_RESULTS_DDR_ADDR;
static uint32_t                *const g_cycles   = (uint32_t *)(uintptr_t)SPK_CYCLES_DDR_ADDR;
static uint16_t                *const g_labels   = (uint16_t *)(uintptr_t)SPK_LABELS_DDR_ADDR;
static uint32_t                *const g_sclust   = (uint32_t *)(uintptr_t)SPK_SCLUST_DDR_ADDR;
static uint32_t                *const g_fsize    = (uint32_t *)(uintptr_t)SPK_FSIZE_DDR_ADDR;

typedef struct {
    const char *path;
    uint32_t    addr;
    uint32_t    bytes;
} payload_t;

static const payload_t PAYLOAD_TABLE[] = {
    { "PAYLOAD/STEM_W.BIN",  0x1F040000u,     3136u },
    { "PAYLOAD/STEM_B.BIN",  0x1F041000u,      128u },
    { "PAYLOAD/CONV_W.BIN",  0x20000000u,  2074240u },
    { "PAYLOAD/CONV_B.BIN",  0x201FC000u,     7424u },
    { "PAYLOAD/TF_W.BIN",    0x20200000u,  6168960u },
    { "PAYLOAD/TF_B.BIN",    0x20800000u,    83616u },
    { "PAYLOAD/BPC.BIN",     0x24000000u, 13642056u },
};

#define PAYLOAD_COUNT (sizeof(PAYLOAD_TABLE) / sizeof(PAYLOAD_TABLE[0]))

static FATFS    g_fs;
static FIL      g_tmpl_fil;
static unsigned g_fast_open_ok    = 0u;
static unsigned g_per_chunk       = 10u;
static unsigned g_last_cycles     = 0u;
static unsigned g_last_us         = 0u;
static unsigned g_chunk_base_img  = 0u;
static unsigned g_campaign_count  = 0u;
static unsigned g_campaign_got    = 0u;
static unsigned g_campaign_active = 0u;
static uint64_t g_campaign_t0     = 0u;
static uint32_t g_cntfrq          = 100000000u;
static unsigned g_recorded_count  = 0u;
static unsigned g_labels_count    = 0u;
static unsigned g_verbose_top5    = 0u;
static unsigned g_quiet_img       = 0u;

static inline uint64_t rd_cntpct(void) { uint64_t v; __asm__ volatile("mrs %0, cntpct_el0" : "=r"(v)); return v; }
static inline uint32_t rd_cntfrq(void) { uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return (uint32_t)v; }

static inline uint32_t align64(uint32_t n) { return (n + 63u) & ~63u; }

static unsigned rd(unsigned off) { return *(volatile unsigned *)(uintptr_t)(SPK_CTRL_BASE + off); }
static void wr(unsigned off, unsigned v) { *(volatile unsigned *)(uintptr_t)(SPK_CTRL_BASE + off) = v; }

static void flush_summary(void)
{
    Xil_DCacheFlushRange((uintptr_t)g_summary, align64(sizeof(*g_summary)));
}

static void stage(unsigned s)
{
    g_summary->status = s;
    flush_summary();
}

static void pop_result(unsigned img, unsigned gen)
{
    wr(SPK_REG_V8_RESULT_POP, (img << 16) | (gen << 8) | 1u);
}

/* Drain any ready entries from the 2-slot hardware result FIFO without blocking. */
static void campaign_service_nonblocking(void)
{
    if (!g_campaign_active) return;

    while (g_campaign_got < g_campaign_count) {
        unsigned head = rd(SPK_REG_V8_RESULT_HEAD);
        if ((head & 1u) == 0u) break;

        unsigned img = (head >> 16) & 0xFFu;
        unsigned gen = (head >> 8) & 0xFFu;
        unsigned global_img = g_chunk_base_img + img;
        unsigned t1i = rd(SPK_REG_TOP1_INDEX) & 0xFFFFu;
        int32_t  t1l = (int32_t)rd(SPK_REG_TOP1_LOGIT);

        unsigned t5i[5];
        int32_t  t5l[5];
        if (g_verbose_top5) {
            for (unsigned k = 0; k < 5u; ++k) {
                wr(SPK_REG_TOP5_SELECT, k);
                t5i[k] = rd(SPK_REG_TOP5_INDEX) & 0xFFFFu;
                t5l[k] = (int32_t)rd(SPK_REG_TOP5_LOGIT);
            }
        }

        /* Pop immediately to release the hardware context slot for PL. */
        pop_result(img, gen);

        if (img < 16u) {
            g_summary->top1_index[img] = t1i;
            g_summary->top1_logit[img] = (unsigned)t1l;
        }
        if (g_recorded_count < MAX_RECORDED_IMAGES) {
            g_results[g_recorded_count].img_idx    = global_img;
            g_results[g_recorded_count].top1_index = t1i;
            g_results[g_recorded_count].top1_logit = t1l;
            ++g_recorded_count;
        }
        if (global_img < g_labels_count && t1i == (unsigned)g_labels[global_img]) {
            g_summary->top1_hits += 1u;
        }
        g_summary->images += 1u;

        if (!g_quiet_img) {
            xil_printf("[spk] IMG %u TOP1 %u %d\r\n", global_img, t1i, (int)t1l);
            if (g_verbose_top5) {
                for (unsigned k = 0; k < 5u; ++k) {
                    xil_printf("[spk]   TOP5 %u %u %d\r\n", k, t5i[k], (int)t5l[k]);
                }
            }
        }
        ++g_campaign_got;
    }
}

/* Read an already-open FIL into 64B-aligned DDR with 32 KiB slices & FIFO service. */
static int read_opened_file(FIL *fil, const char *label, uint32_t addr, uint32_t expect, unsigned quiet_ok)
{
    UINT br = 0;
    uint32_t done = 0;

    Xil_DCacheInvalidateRange(addr, align64(expect));

    while (done < expect) {
        UINT want = (expect - done) > SD_SLICE_BYTES ? SD_SLICE_BYTES : (expect - done);
        FRESULT fr = f_read(fil, (void *)(uintptr_t)(addr + done), want, &br);
        campaign_service_nonblocking();
        if (fr != FR_OK || br == 0) break;
        done += br;
    }
    f_close(fil);
    Xil_DCacheFlushRange(addr, align64(done > 0 ? done : 64u));

    if (!quiet_ok) {
        xil_printf("[spk] load %s %u/%u\r\n", label, done, expect);
    }
    if (done != expect) {
        xil_printf("[spk] short %s %u/%u\r\n", label, done, expect);
        return -2;
    }
    return 0;
}

static int load_file(const char *path, uint32_t addr, uint32_t expect, unsigned quiet_ok)
{
    FIL fil;
    if (f_open(&fil, path, FA_READ) != FR_OK) {
        xil_printf("[spk] missing %s\r\n", path);
        return -1;
    }
    return read_opened_file(&fil, path, addr, expect, quiet_ok);
}

/* Scan /IMAGES once to index start clusters of C0000.BIN..C4999.BIN in O(N),
 * self-validated against f_open("IMAGES/C0000.BIN"). Eliminates O(N^2) FAT32
 * directory scans across 5,000 chunks. */
static void index_image_chunks(void)
{
    memset(g_sclust, 0, MAX_RECORDED_CHUNKS * sizeof(uint32_t));
    memset(g_fsize,  0, MAX_RECORDED_CHUNKS * sizeof(uint32_t));
    g_fast_open_ok = 0u;

    if (f_open(&g_tmpl_fil, "IMAGES/C0000.BIN", FA_READ) != FR_OK) {
        return;
    }

    DIR dir;
    FILINFO fno;
    if (f_opendir(&dir, "IMAGES") != FR_OK) {
        f_close(&g_tmpl_fil);
        return;
    }

    unsigned indexed = 0;
    while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0] != 0) {
        const char *fn = fno.fname;
        if ((fn[0] == 'C' || fn[0] == 'c') &&
            fn[1] >= '0' && fn[1] <= '9' &&
            fn[2] >= '0' && fn[2] <= '9' &&
            fn[3] >= '0' && fn[3] <= '9' &&
            fn[4] >= '0' && fn[4] <= '9' &&
            fn[5] == '.') {
            unsigned idx = (unsigned)(fn[1] - '0') * 1000u +
                           (unsigned)(fn[2] - '0') * 100u +
                           (unsigned)(fn[3] - '0') * 10u +
                           (unsigned)(fn[4] - '0');
            if (idx < MAX_RECORDED_CHUNKS && dir.dir != NULL) {
                const BYTE *de = dir.dir;
                uint32_t hi = (uint32_t)de[20] | ((uint32_t)de[21] << 8);
                uint32_t lo = (uint32_t)de[26] | ((uint32_t)de[27] << 8);
                uint32_t sc = (hi << 16) | lo;
                if (sc >= 2u) {
                    g_sclust[idx] = sc;
                    g_fsize[idx]  = (uint32_t)fno.fsize;
                    ++indexed;
                }
            }
        }
    }
    f_closedir(&dir);

    /* Activate fast-open ONLY if C0000.BIN's extracted cluster & size match f_open()! */
    if (indexed > 0u &&
        g_sclust[0] == g_tmpl_fil.obj.sclust &&
        g_fsize[0]  == (uint32_t)g_tmpl_fil.obj.objsize) {
        g_fast_open_ok = 1u;
        xil_printf("[spk] indexed %u chunks in IMAGES/ (O(1) fast-open verified)\r\n", indexed);
    } else {
        f_close(&g_tmpl_fil);
    }
}

/* Open a chunk file BEFORE campaign_start() so zero directory I/O occurs during PL run. */
static int open_chunk_file(FIL *out_fil, unsigned chunk_id, char *name_out, size_t name_sz)
{
    snprintf(name_out, name_sz, "IMAGES/C%04u.BIN", chunk_id);
    if (g_fast_open_ok && chunk_id < MAX_RECORDED_CHUNKS && g_sclust[chunk_id] >= 2u) {
        *out_fil = g_tmpl_fil;
        out_fil->obj.sclust  = g_sclust[chunk_id];
        out_fil->obj.objsize = g_fsize[chunk_id];
        out_fil->fptr        = 0u;
        out_fil->clust       = 0u;
        out_fil->sect        = 0u;
        out_fil->err         = 0u;
        return 0;
    }
    if (f_open(out_fil, name_out, FA_READ) == FR_OK) return 0;
    if (chunk_id < 1000u) {
        snprintf(name_out, name_sz, "IMAGES/CHUNK%03u.BIN", chunk_id);
        if (f_open(out_fil, name_out, FA_READ) == FR_OK) return 0;
    }
    xil_printf("[spk] missing chunk %u\r\n", chunk_id);
    return -1;
}

/* Optional label loader (/LABELS/LABELS.TXT) for live on-board Top-1 accuracy. */
static void try_load_labels(void)
{
    static char lbuf[65536];
    FIL f;
    if (f_open(&f, "LABELS/LABELS.TXT", FA_READ) != FR_OK) return;

    unsigned count = 0;
    unsigned cur_val = 0;
    unsigned in_num = 0;
    for (;;) {
        UINT br = 0;
        if (f_read(&f, lbuf, sizeof(lbuf), &br) != FR_OK || br == 0) break;
        for (UINT i = 0; i < br; ++i) {
            char c = lbuf[i];
            if (c >= '0' && c <= '9') {
                cur_val = cur_val * 10u + (unsigned)(c - '0');
                in_num = 1u;
            } else if (c == '\n' || c == '\r') {
                if (in_num && count < MAX_RECORDED_IMAGES) {
                    g_labels[count++] = (uint16_t)cur_val;
                }
                cur_val = 0u;
                in_num = 0u;
            } else if (c == ' ' || c == '\t') {
                cur_val = 0u;
                in_num = 0u;
            }
        }
    }
    if (in_num && count < MAX_RECORDED_IMAGES) {
        g_labels[count++] = (uint16_t)cur_val;
    }
    f_close(&f);
    g_labels_count = count;
    g_summary->labels_loaded = count;
    xil_printf("[spk] loaded %u labels from LABELS/LABELS.TXT\r\n", count);
}

static void campaign_start(unsigned count, unsigned nonce, uint32_t base)
{
    unsigned stride = (count <= 1u) ? 0u : IMAGE_BYTES;
    unsigned last   = base + (count > 1u ? (count - 1u) * IMAGE_BYTES : 0u);

    wr(SPK_REG_CONTROL, SPK_CTRL_CMD_CLEAR);
    {
        unsigned settle = 0;
        while ((rd(SPK_REG_STATUS) & 1u) == 0u) {
            if (++settle > 200000000u) {
                xil_printf("[spk] clear did not re-arm status=0x%08x\r\n", rd(SPK_REG_STATUS));
                break;
            }
        }
    }

    wr(SPK_REG_V8_F23_MASK, SPK_DEFAULT_F23_MASK);
    wr(SPK_REG_TF_SUPPORT_SCOPE, SPK_DEFAULT_TF_SUPPORT_SCOPE);

    wr(SPK_REG_V8_IMAGE_STRIDE, stride);
    wr(SPK_REG_V8_LAST_IMAGE_BASE, last);
    wr(SPK_REG_V8_CAMPAIGN_CONFIG, SPK_CAMPAIGN_ENABLE | SPK_CAMPAIGN_COUNT(count));
    wr(SPK_REG_IMAGE_BASE, base);
    wr(SPK_REG_RUN_NONCE, nonce);

    unsigned guard = 0;
    while ((rd(SPK_REG_STATUS) & 1u) == 0u) {
        if (++guard > 100000000u) {
            xil_printf("[spk] shell not start-ready 0x%08x\r\n", rd(SPK_REG_STATUS));
            return;
        }
    }

    g_campaign_count  = count;
    g_campaign_got    = 0u;
    g_campaign_active = 1u;
    g_campaign_t0     = rd_cntpct();
    wr(SPK_REG_CONTROL, SPK_CTRL_CMD_START);
}

static unsigned campaign_finish(void)
{
    unsigned misses = 0;
    while (g_campaign_got < g_campaign_count) {
        unsigned before = g_campaign_got;
        campaign_service_nonblocking();
        if (g_campaign_got != before) {
            misses = 0;
            continue;
        }
        unsigned fc = rd(SPK_REG_FAULT_CODE);
        if ((fc & 0xFFFFu) != 0u) {
            xil_printf("[spk] FAULT 0x%08x FADDR 0x%08x\r\n", fc, rd(SPK_REG_FAULT_ADDR));
            g_summary->fault = fc;
            break;
        }
        if (++misses > 200000000u) {
            xil_printf("[spk] drain stall status=0x%08x camp=0x%08x\r\n",
                       rd(SPK_REG_STATUS), rd(SPK_REG_V8_CAMPAIGN_STATUS));
            break;
        }
    }

    unsigned term_guard = 0;
    while ((rd(SPK_REG_V8_CAMPAIGN_STATUS) & SPK_CAMPAIGN_TERMINAL_MASK) != SPK_CAMPAIGN_TERMINAL_MASK) {
        if ((rd(SPK_REG_FAULT_CODE) & 0xFFFFu) != 0u) break;
        if (++term_guard > 50000000u) {
            xil_printf("[spk] terminal wait timeout camp=0x%08x\r\n", rd(SPK_REG_V8_CAMPAIGN_STATUS));
            break;
        }
    }

    uint64_t dt = rd_cntpct() - g_campaign_t0;
    g_last_us = (g_cntfrq > 0u) ? (unsigned)((dt * 1000000ULL) / g_cntfrq) : 0u;
    g_last_cycles = rd(SPK_REG_TOTAL_CYCLES_LO);
    g_summary->f23_active_mask = rd(SPK_REG_V8_F23_ACTIVE_MASK);
    g_campaign_active = 0u;
    return g_campaign_got;
}

/* Write all collected predictions to /RESULTS.TXT in a single buffered pass. */
static void write_all_results_to_sd(void)
{
    static char wbuf[65536];
    FIL f;
    if (f_open(&f, "RESULTS.TXT", FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) {
        xil_printf("[spk] WARNING could not create RESULTS.TXT\r\n");
        return;
    }
    unsigned used = 0;
    UINT bw = 0;
    for (unsigned i = 0; i < g_recorded_count; ++i) {
        int n = snprintf(wbuf + used, sizeof(wbuf) - used, "%u %u %d\r\n",
                         g_results[i].img_idx, g_results[i].top1_index, (int)g_results[i].top1_logit);
        if (n > 0) used += (unsigned)n;
        if (used > (sizeof(wbuf) - 128u)) {
            f_write(&f, wbuf, used, &bw);
            used = 0;
        }
    }
    if (used > 0u) {
        f_write(&f, wbuf, used, &bw);
    }
    f_close(&f);
    xil_printf("[spk] wrote %u lines to RESULTS.TXT\r\n", g_recorded_count);
}

/* Optional JTAG helper: write staged BOOT.BIN at 0x30000000 to 0:/BOOT.BIN & verify. */
static int update_sd_boot_bin(uint32_t bytes, uint32_t expected_sum)
{
    static uint8_t vbuf[65536];
    Xil_DCacheInvalidateRange(SPK_BOOT_STAGE_ADDR, align64(bytes));
    const uint8_t *src = (const uint8_t *)(uintptr_t)SPK_BOOT_STAGE_ADDR;
    uint32_t sum = 0;
    for (uint32_t i = 0; i < bytes; ++i) sum += src[i];
    if (sum != expected_sum) {
        xil_printf("[spk] BOOT stage checksum mismatch got=0x%08x exp=0x%08x\r\n", sum, expected_sum);
        return -1;
    }

    FIL f;
    if (f_open(&f, "BOOT.BIN", FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) {
        xil_printf("[spk] BOOT.BIN open for write failed\r\n");
        return -2;
    }
    uint32_t done = 0;
    while (done < bytes) {
        UINT chunk = (bytes - done) > 65536u ? 65536u : (bytes - done);
        UINT bw = 0;
        if (f_write(&f, src + done, chunk, &bw) != FR_OK || bw != chunk) {
            f_close(&f);
            xil_printf("[spk] BOOT.BIN write failed at %u\r\n", done);
            return -3;
        }
        done += bw;
    }
    f_close(&f);

    if (f_open(&f, "BOOT.BIN", FA_READ) != FR_OK) return -4;
    uint32_t rsum = 0;
    uint32_t rdone = 0;
    while (rdone < bytes) {
        UINT want = (bytes - rdone) > sizeof(vbuf) ? sizeof(vbuf) : (bytes - rdone);
        UINT br = 0;
        if (f_read(&f, vbuf, want, &br) != FR_OK || br == 0) break;
        for (UINT i = 0; i < br; ++i) rsum += vbuf[i];
        rdone += br;
    }
    f_close(&f);
    g_summary->boot_write_sum = rsum;
    if (rdone != bytes || rsum != expected_sum) {
        xil_printf("[spk] BOOT.BIN verify failed bytes=%u/%u sum=0x%08x\r\n", rdone, bytes, rsum);
        return -5;
    }
    xil_printf("[spk] BOOT.BIN updated and verified (%u bytes, sum=0x%08x)\r\n", bytes, rsum);
    return 0;
}

int main(void)
{
    unsigned chunks       = 1u;
    unsigned per_chunk    = 10u;
    unsigned chunk_stride = 1u;
    unsigned start_chunk  = 0u;
    unsigned ovr_flags    = 0u;
    unsigned has_ovr      = 0u;
    FIL cfg;

    g_cntfrq = rd_cntfrq();
    if (g_cntfrq == 0u) g_cntfrq = 100000000u;

    memset((void *)g_summary, 0, sizeof(*g_summary));
    g_summary->magic = SPK_SUMMARY_MAGIC;
    g_summary->min_chunk_cycles = 0xFFFFFFFFu;
    stage(1);

    /* Check one-shot JTAG override header at 0x0EFF0000. */
    Xil_DCacheInvalidateRange(SPK_OVERRIDE_ADDR, 64u);
    uint32_t ovr_magic = g_override->magic;
    if (ovr_magic == SPK_OVERRIDE_MAGIC || ovr_magic == SPK_BOOTUPD_MAGIC) {
        chunks       = g_override->chunks;
        per_chunk    = g_override->per_chunk;
        chunk_stride = g_override->chunk_stride ? g_override->chunk_stride : 1u;
        start_chunk  = g_override->start_chunk;
        ovr_flags    = g_override->flags;
        uint32_t b_bytes = g_override->boot_bytes;
        uint32_t b_sum   = g_override->boot_checksum;
        g_override->magic = 0u;
        Xil_DCacheFlushRange(SPK_OVERRIDE_ADDR, 64u);

        if (ovr_magic == SPK_BOOTUPD_MAGIC) {
            xil_printf("\r\n[spk] ZCU102 BOOT.BIN SD updater\r\n");
            if (f_mount(&g_fs, "0:/", 1) != FR_OK) {
                g_summary->fault = 0xB001u;
                stage(0xEEu);
                xil_printf("[spk] BYE\r\n");
                return -1;
            }
            int rc = update_sd_boot_bin(b_bytes, b_sum);
            g_summary->fault = (rc == 0) ? 0u : (unsigned)(-rc);
            stage(rc == 0 ? 9u : 0xEEu);
            xil_printf("[spk] BYE\r\n");
            return rc;
        }
        has_ovr = 1u;
    }

    xil_printf("\r\n[spk] ZCU102 Spikformer 300 MHz SD runner\r\n");
    xil_printf("[spk] BUILD 0x%08x VERSION 0x%08x F23_TARGET 0x%02x\r\n",
               rd(SPK_REG_BUILD_ID), rd(SPK_REG_VERSION), SPK_DEFAULT_F23_MASK);

    stage(2);
    unsigned sd_ok = (f_mount(&g_fs, "0:/", 1) == FR_OK);
    if (sd_ok) {
        xil_printf("[spk] SD mounted\r\n");
    } else {
        xil_printf("[spk] no SD card: using DDR content already present\r\n");
    }

    if (!has_ovr && sd_ok && f_open(&cfg, "CFG.TXT", FA_READ) == FR_OK) {
        char line[64] = {0};
        UINT br = 0;
        f_read(&cfg, line, sizeof(line) - 1, &br);
        f_close(&cfg);
        sscanf(line, "chunks=%u per_chunk=%u", &chunks, &per_chunk);
        xil_printf("[spk] cfg chunks=%u per_chunk=%u\r\n", chunks, per_chunk);
    } else if (has_ovr) {
        xil_printf("[spk] jtag_ovr chunks=%u per_chunk=%u stride=%u start=%u flags=0x%x\r\n",
                   chunks, per_chunk, chunk_stride, start_chunk, ovr_flags);
    }

    if (per_chunk == 0u || per_chunk > 16u) per_chunk = 10u;
    g_per_chunk    = per_chunk;
    g_verbose_top5 = (chunks <= 5u) ? 1u : 0u;
    g_quiet_img    = (ovr_flags & SPK_OVR_QUIET_IMG) ? 1u : 0u;
    g_summary->chunks_target = chunks;

    if (sd_ok) {
        try_load_labels();
        index_image_chunks();
    }

    stage(3);
    unsigned loaded = 0;
    if (sd_ok && !(ovr_flags & SPK_OVR_SKIP_PAYLOADS)) {
        for (unsigned i = 0; i < PAYLOAD_COUNT; ++i) {
            if (load_file(PAYLOAD_TABLE[i].path, PAYLOAD_TABLE[i].addr, PAYLOAD_TABLE[i].bytes, 0u) == 0) {
                ++loaded;
            }
        }
        if (loaded != PAYLOAD_COUNT) {
            xil_printf("[spk] WARNING only %u/%u payloads loaded, using DDR content\r\n",
                       loaded, (unsigned)PAYLOAD_COUNT);
        }
    } else {
        loaded = PAYLOAD_COUNT;
        xil_printf("[spk] using resident DDR payloads\r\n");
    }

    stage(4);
    uint64_t sweep_t0 = rd_cntpct();
    uint64_t total_cycles_sum = 0;
    unsigned total = 0;
    unsigned nonce = 1u;
    const uint32_t buf_addr[2] = { SPK_IMAGE_BASE_MIN, SPK_IMAGE_BASE_MIN + 0x00400000u };
    unsigned cur = 0;
    uint32_t chunk_bytes = per_chunk * IMAGE_BYTES;

    if (sd_ok && loaded == PAYLOAD_COUNT && chunks > 0u) {
        FIL fil0;
        char cname0[32];
        if (open_chunk_file(&fil0, start_chunk, cname0, sizeof(cname0)) != 0 ||
            read_opened_file(&fil0, cname0, buf_addr[0], chunk_bytes, 1u) != 0) {
            xil_printf("[spk] ERROR failed loading initial chunk %u\r\n", start_chunk);
            chunks = 0u;
        }
    }

    for (unsigned c = 0; c < chunks; ++c) {
        unsigned phys_chunk = start_chunk + c * chunk_stride;
        g_chunk_base_img = phys_chunk * per_chunk;

        FIL next_fil;
        char next_name[32];
        unsigned has_next = 0u;
        if (sd_ok && loaded == PAYLOAD_COUNT && (c + 1u) < chunks) {
            unsigned next_phys = start_chunk + (c + 1u) * chunk_stride;
            if (open_chunk_file(&next_fil, next_phys, next_name, sizeof(next_name)) == 0) {
                has_next = 1u;
            } else {
                xil_printf("[spk] ERROR opening chunk %u\r\n", next_phys);
                chunks = c + 1u;
            }
        }

        campaign_start(per_chunk, nonce++, buf_addr[cur]);

        if (has_next) {
            if (read_opened_file(&next_fil, next_name, buf_addr[1u - cur], chunk_bytes, 1u) != 0) {
                (void)campaign_finish();
                break;
            }
        }

        unsigned got = campaign_finish();
        cur ^= 1u;
        total += got;

        if (c < MAX_RECORDED_CHUNKS) {
            g_cycles[c] = g_last_cycles;
        }
        if (g_last_cycles > 0u) {
            if (g_last_cycles < g_summary->min_chunk_cycles) g_summary->min_chunk_cycles = g_last_cycles;
            if (g_last_cycles > g_summary->max_chunk_cycles) g_summary->max_chunk_cycles = g_last_cycles;
            total_cycles_sum += (uint64_t)g_last_cycles;
        }

        g_summary->chunks_done       = c + 1u;
        g_summary->last_chunk_cycles = g_last_cycles;
        g_summary->total_cycles_lo   = (unsigned)(total_cycles_sum & 0xFFFFFFFFu);
        g_summary->total_cycles_hi   = (unsigned)(total_cycles_sum >> 32);
        g_summary->elapsed_ms        = (unsigned)(((rd_cntpct() - sweep_t0) * 1000ULL) / g_cntfrq);
        flush_summary();

        if (!g_quiet_img || ((c + 1u) % 50u == 0u) || (c + 1u == chunks)) {
            xil_printf("[spk] chunk %u done %u/%u cycles %u us %u\r\n",
                       phys_chunk, got, per_chunk, g_last_cycles, g_last_us);
        }
        if (got != per_chunk) break;
    }

    if (sd_ok && !(ovr_flags & SPK_OVR_SKIP_RESULTS) && g_recorded_count > 0u) {
        stage(8);
        write_all_results_to_sd();
    }

    if (g_recorded_count > 0u) {
        Xil_DCacheFlushRange(SPK_RESULTS_DDR_ADDR, align64(g_recorded_count * sizeof(spk_img_rec_t)));
    }
    if (g_summary->chunks_done > 0u) {
        Xil_DCacheFlushRange(SPK_CYCLES_DDR_ADDR, align64(g_summary->chunks_done * sizeof(uint32_t)));
    }

    g_summary->images     = total;
    g_summary->fault      = rd(SPK_REG_FAULT_CODE);
    g_summary->elapsed_ms = (unsigned)(((rd_cntpct() - sweep_t0) * 1000ULL) / g_cntfrq);
    stage(9);

    if (g_labels_count > 0u && total > 0u) {
        unsigned pct100 = (unsigned)(((uint64_t)g_summary->top1_hits * 10000ULL + (total / 2u)) / total);
        xil_printf("[spk] ACCURACY top1=%u/%u (%u.%02u%%)\r\n",
                   g_summary->top1_hits, total, pct100 / 100u, pct100 % 100u);
    }
    if (g_summary->chunks_done > 0u && total > 0u) {
        unsigned avg_cyc = (unsigned)(total_cycles_sum / (uint64_t)total);
        xil_printf("[spk] CYCLES_PER_IMG avg=%u min_chunk=%u max_chunk=%u elapsed_ms=%u\r\n",
                   avg_cyc, g_summary->min_chunk_cycles, g_summary->max_chunk_cycles, g_summary->elapsed_ms);
    }
    xil_printf("[spk] TOTAL %u images\r\n", total);
    xil_printf("[spk] BYE\r\n");
    return 0;
}
