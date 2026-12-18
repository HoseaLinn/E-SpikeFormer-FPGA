/* host_app.c - ZCU102 bare-metal host for the Spikformer V8 300 MHz shell.
 *
 * Build: Vitis 2025.1 standalone (psu_cortexa53_0), BSP = zcu102_system_300mhz.
 * The PL is programmed by the FSBL (BOOT.BIN contains the bitstream) or, in the
 * JTAG flow, by xsct before this ELF is downloaded.
 *
 * Two image-source modes:
 *   default        image already resident in DDR at SPK_IMAGE_BASE (loaded over
 *                  JTAG or by a previous stage);
 *   SPK_USE_FATFS  image is read from the SD card root as IMAGE.BIN.
 */
#include <stdio.h>
#include <string.h>
#include "xil_printf.h"
#include "xil_cache.h"
#include "xil_io.h"
#include "spikformer_regs.h"

#ifdef SPK_USE_FATFS
#include "ff.h"
static FATFS g_fs;
#endif

#define SPK_UART "\r\n[spk] "

static void spk_fail(const char *msg, unsigned code)
{
    xil_printf("%sFAIL %s code=0x%08x\r\n", SPK_UART, msg, code);
    for (;;) { }
}

static void spk_dump_abi(void)
{
    unsigned cap = spk_read(SPK_REG_CAPABILITIES);
    unsigned cam = spk_read(SPK_REG_V8_CAMPAIGN_CAPS);
    xil_printf("%sVERSION    = 0x%08x\r\n", SPK_UART, spk_read(SPK_REG_VERSION));
    xil_printf("%sBUILD_ID   = 0x%08x\r\n", SPK_UART, spk_read(SPK_REG_BUILD_ID));
    xil_printf("%sCAPS       = 0x%08x\r\n", SPK_UART, cap);
    xil_printf("%sCAMPAIGN   = 0x%08x\r\n", SPK_UART, cam);
    xil_printf("%sIMAGE_BYTES= 0x%08x\r\n", SPK_UART, spk_read(SPK_REG_IMAGE_BYTES));
    xil_printf("%sF23_MAGIC  = 0x%08x\r\n", SPK_UART, spk_read(SPK_REG_V8_F23_MAGIC));
    xil_printf("%sFAULT      = 0x%08x\r\n", SPK_UART, spk_read(SPK_REG_FAULT_CODE));
}

static void spk_prepare_shell(void)
{
    spk_write(SPK_REG_CONTROL, SPK_CTRL_CMD_CLEAR);
    unsigned guard = 0;
    while ((spk_read(SPK_REG_STATUS) & 1u) == 0u) {
        if (++guard > 200000000u) spk_fail("shell clear timeout", spk_read(SPK_REG_STATUS));
    }
    spk_write(SPK_REG_V8_CAMPAIGN_CONFIG, 0u);
    spk_write(SPK_REG_V8_F23_MASK, SPK_DEFAULT_F23_MASK);
    spk_write(SPK_REG_TF_SUPPORT_SCOPE, SPK_DEFAULT_TF_SUPPORT_SCOPE);
    if (spk_read(SPK_REG_V8_F23_MASK) != SPK_DEFAULT_F23_MASK) {
        spk_fail("F23_MASK write rejected", spk_read(SPK_REG_V8_F23_MASK));
    }
    if (spk_read(SPK_REG_TF_SUPPORT_SCOPE) != SPK_DEFAULT_TF_SUPPORT_SCOPE) {
        spk_fail("TF_SUPPORT_SCOPE write rejected", spk_read(SPK_REG_TF_SUPPORT_SCOPE));
    }
}

static void spk_program_image_base(unsigned base)
{
    if (base < SPK_IMAGE_BASE_MIN || base > SPK_IMAGE_BASE_MAX) {
        spk_fail("IMAGE_BASE out of range", base);
    }
    spk_write(SPK_REG_IMAGE_BASE, base);
    if (spk_read(SPK_REG_IMAGE_BASE) != base) {
        spk_fail("IMAGE_BASE write rejected", base);
    }
}

/* Run one image. STATUS[0] is start_contract_ready, STATUS[13] is
 * done-seen-and-nonce-matches, STATUS[3] is a sticky fault. */
static void spk_run_one(unsigned base, unsigned nonce)
{
    spk_prepare_shell();
    spk_program_image_base(base);
    spk_write(SPK_REG_RUN_NONCE, nonce);

    unsigned guard = 0;
    while ((spk_read(SPK_REG_STATUS) & 1u) == 0u) {
        if (++guard > 200000000u) spk_fail("shell never became start-ready", spk_read(SPK_REG_STATUS));
    }

    spk_write(SPK_REG_CONTROL, SPK_CTRL_CMD_START);

    for (;;) {
        unsigned st = spk_read(SPK_REG_STATUS);
        if ((st & 0x8u) != 0u) spk_fail("DUT fault", spk_read(SPK_REG_FAULT_CODE));
        if ((st & 0x2000u) != 0u) break;
        if (++guard > 400000000u) spk_fail("run timeout", st);
    }

    unsigned lo = spk_read(SPK_REG_TOTAL_CYCLES_LO);
    unsigned hi = spk_read(SPK_REG_TOTAL_CYCLES_HI);
    xil_printf("%sTOTAL_CYCLES lo=0x%08x (%u) hi=0x%08x\r\n", SPK_UART, lo, lo, hi);
    xil_printf("%sCONV cylo=0x%08x TF cylo=0x%08x F23_ACTIVE=0x%08x\r\n", SPK_UART,
               spk_read(SPK_REG_CONV_CYCLES_LO), spk_read(SPK_REG_TRANS_CYCLES_LO),
               spk_read(SPK_REG_V8_F23_ACTIVE_MASK));
}

static void spk_report_results(void)
{
    unsigned top1i = spk_read(SPK_REG_TOP1_INDEX);
    unsigned top1l = spk_read(SPK_REG_TOP1_LOGIT);
    xil_printf("%sTOP1 index=%u logit=%d\r\n", SPK_UART, top1i & 0xFFFFu, (int)top1l);
    unsigned cnt = spk_read(SPK_REG_TOP5_COUNT);
    xil_printf("%sTOP5 count=%u\r\n", SPK_UART, cnt);
    for (unsigned k = 0; k < 5u; ++k) {
        spk_write(SPK_REG_TOP5_SELECT, k);
        unsigned idx = spk_read(SPK_REG_TOP5_INDEX);
        unsigned logit = spk_read(SPK_REG_TOP5_LOGIT);
        xil_printf("%s  [%u] index=%u logit=%d\r\n", SPK_UART, k, idx & 0xFFFFu, (int)logit);
    }
}

#ifdef SPK_USE_FATFS
static unsigned spk_load_image_from_sd(unsigned base)
{
    FIL f;
    if (f_mount(&g_fs, "0:/", 1) != FR_OK) spk_fail("SD mount", 0);
    if (f_open(&f, "IMAGE.BIN", FA_READ) != FR_OK) spk_fail("IMAGE.BIN open", 0);
    Xil_DCacheInvalidateRange(base, SPK_IMAGE_BYTES);
    unsigned char *dst = (unsigned char *)(uintptr_t)base;
    unsigned total = 0;
    for (;;) {
        UINT got = 0;
        if (f_read(&f, dst + total, 65536, &got) != FR_OK) spk_fail("IMAGE.BIN read", 0);
        if (got == 0) break;
        total += got;
        if (total >= SPK_IMAGE_BYTES) break;
    }
    f_close(&f);
    Xil_DCacheFlushRange(base, SPK_IMAGE_BYTES);
    return total;
}
#endif

int main(void)
{
    xil_printf("%sZCU102 Spikformer V8 shell host\r\n", SPK_UART);
    xil_printf("%scontrol window 0x%08x\r\n", SPK_UART, (unsigned)SPK_CTRL_BASE);
    spk_dump_abi();

    unsigned base = SPK_IMAGE_BASE_MIN;
#ifdef SPK_USE_FATFS
    unsigned loaded = spk_load_image_from_sd(base);
    xil_printf("%sloaded %u bytes from SD\r\n", SPK_UART, loaded);
#else
    Xil_DCacheFlushRange(base, SPK_IMAGE_BYTES);
    xil_printf("%susing preloaded image at 0x%08x\r\n", SPK_UART, base);
#endif

    unsigned nonce = spk_read(SPK_REG_RUN_NONCE) + 1u;
    if (nonce == 0u) nonce = 1u;
    spk_run_one(base, nonce);
    xil_printf("%sdone nonce=%u\r\n", SPK_UART, nonce);
    spk_report_results();
    xil_printf("%sBYE\r\n", SPK_UART);
    return 0;
}
