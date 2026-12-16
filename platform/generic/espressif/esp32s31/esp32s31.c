/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * ESP32-S31 platform_override module.
 *
 */

#include <sbi/riscv_asm.h>
#include <sbi/riscv_io.h>
#include <sbi/sbi_console.h>
#include <sbi/sbi_domain.h>
#include <sbi/sbi_ecall_interface.h>
#include <sbi/sbi_error.h>
#include <sbi/sbi_heap.h>
#include <sbi/sbi_scratch.h>
#include <sbi/sbi_system.h>
#include <libfdt.h>
#include <platform_override.h>
#include <sbi_utils/fdt/fdt_helper.h>
#include <sbi_utils/serial/esp_uart.h>

#include "cache_mmu.h"
#include "config.h"
#include "flash.h"
#include "platform.h"

/* Espressif PMA (Physical Memory Attributes) CSR base addresses — custom
 * extension on top of standard PMP. 16 entries each: bit 0 = EN, bit 2 =
 * X, bit 3 = W, bit 4 = R, bit 29 = L, bits 30-31 = address-mode A
 * field. */
#define ESP32S31_PMACFG0_CSR         0xBC0
#define ESP32S31_PMAADDR0_CSR        0xBD0

#define ESP32S31_PMA_EN              (1U << 0)
#define ESP32S31_PMA_X               (1U << 2)
#define ESP32S31_PMA_W               (1U << 3)
#define ESP32S31_PMA_R               (1U << 4)
#define ESP32S31_PMA_NAPOT           0xC0000000U

/* PSRAM XIP window. Size is power-of-2 and the base is naturally
 * aligned, so the range is NAPOT-encodable. */
#define ESP32S31_PMA_PSRAM_BASE      0x50000000U
#define ESP32S31_PMA_PSRAM_SIZE      0x04000000U
#define ESP32S31_PMA_PSRAM_NAPOT_ADDR \
	((ESP32S31_PMA_PSRAM_BASE | ((ESP32S31_PMA_PSRAM_SIZE >> 1) - 1U)) >> 2)
#define ESP32S31_PMA_PSRAM_CFG \
	(ESP32S31_PMA_NAPOT | ESP32S31_PMA_R | ESP32S31_PMA_W | \
	 ESP32S31_PMA_X | ESP32S31_PMA_EN)

/* Entry index used for the PSRAM overlay. */
#define ESP32S31_PMA_PSRAM_ENTRY     7

/* Slack over the source dtb for the generic platform's in-place fixups. */
#define S31_FIXUP_FDT_SIZE	0x3000

/* Full digital-system reset used by the ROM software_reset() routine. */
#define LP_SYSTEM_SYS_CTRL_REG	0x20700008U
#define LP_SYSTEM_SYS_SW_RST	(1U << 1)

static int s31_system_reset_check(u32 type, u32 reason)
{
	switch (type) {
	case SBI_SRST_RESET_TYPE_COLD_REBOOT:
	case SBI_SRST_RESET_TYPE_WARM_REBOOT:
		return 1;
	}
	return 0;
}

static void s31_system_reset(u32 type, u32 reason)
{
	writel(readl((void *)LP_SYSTEM_SYS_CTRL_REG) | LP_SYSTEM_SYS_SW_RST,
	       (void *)LP_SYSTEM_SYS_CTRL_REG);

	while (1)
		__asm__ __volatile__("wfi");
}

static struct sbi_system_reset_device s31_reset = {
	.name               = "esp32s31-reset",
	.system_reset_check = s31_system_reset_check,
	.system_reset       = s31_system_reset,
};

/* Add higher-priority PMA entry 7 (NAPOT, RWX) over the PSRAM XIP window. */
static void s31_pma_init(void)
{
	csr_write(ESP32S31_PMAADDR0_CSR + ESP32S31_PMA_PSRAM_ENTRY,
		  ESP32S31_PMA_PSRAM_NAPOT_ADDR);
	csr_write(ESP32S31_PMACFG0_CSR + ESP32S31_PMA_PSRAM_ENTRY,
		  ESP32S31_PMA_PSRAM_CFG);
}

/*
 * Internal SRAM between the end of this firmware (stacks and heap included)
 * and the next 64 KiB boundary is inside the firmware's M-mode RW region,
 * which PMP rounds up to a power of two. A smaller region at the top of that
 * range gives the part nothing here uses back to S-mode, for the radio
 * driver's heap. The largest naturally aligned block that ends at
 * S31_SRAM_GIVE_END and starts at or above the firmware end is taken. The
 * vendor SBI function S31_SBI_SRAM_FREE_BASE tells S-mode where it starts.
 */
#define S31_SRAM_GIVE_END	0x2F030000UL
#define S31_SRAM_GIVE_MIN	0x1000UL
#define S31_SBI_SRAM_FREE_BASE	0x20

static unsigned long s31_sram_free_base;

static void s31_sram_give(const struct sbi_scratch *scratch)
{
	unsigned long fw_end = scratch->fw_start + scratch->fw_size;
	unsigned long size, best = 0;
	int rc;

	for (size = S31_SRAM_GIVE_MIN; size <= HP_RAM_SIZE; size <<= 1) {
		unsigned long base = S31_SRAM_GIVE_END - size;

		if ((base & (size - 1)) || base < fw_end)
			break;
		best = size;
	}
	if (!best || fw_end > S31_SRAM_GIVE_END)
		return;
	rc = sbi_domain_root_add_memrange(S31_SRAM_GIVE_END - best, best, best,
					  SBI_DOMAIN_MEMREGION_SHARED_SURW_MRW);
	if (rc) {
		sbi_printf("OpenSBI: ESP32-S31 SRAM above 0x%lx not given to S-mode (%d)\n",
			   fw_end, rc);
		return;
	}
	s31_sram_free_base = S31_SRAM_GIVE_END - best;
}

/* The U-Boot dtb (the SPL FIT's fdt-1) as received in a1. early_init
 * redirects OpenSBI's own root.next_arg1 to a writable heap copy for its
 * fixups; this holds the original PSRAM dtb so final_init can hand it back
 * to U-Boot (which S-mode can read). */
static unsigned long s31_uboot_dtb;

static int esp32s31_early_init(bool cold_boot, const void *fdt,
			       const struct fdt_match *match)
{
	void *fbuf;

	s31_pma_init();

	if (!cold_boot)
		return 0;

	sbi_printf("OpenSBI: ESP32-S31 firmware active\n");

	s31_uboot_dtb = root.next_arg1;
	fbuf = sbi_malloc(S31_FIXUP_FDT_SIZE);
	if (fbuf && !fdt_open_into((void *)root.next_arg1, fbuf,
				   S31_FIXUP_FDT_SIZE))
		root.next_arg1 = (unsigned long)fbuf;

	s31_sram_give(sbi_scratch_thishart_ptr());
	s31_apm_init();
	sbi_system_reset_add_device(&s31_reset);
	s31_hsm_register();

	return 0;
}

static int esp32s31_final_init(bool cold_boot, void *fdt,
			       const struct fdt_match *match)
{
	if (!cold_boot)
		return 0;

	s31_tee_supervisor_priv_sel_to_m();

	/* Hand U-Boot the PSRAM dtb the SPL passed us. OpenSBI's own FDT
	 * (root.next_arg1) was redirected to a heap copy for the fixups, but
	 * that copy sits in the domain's M-only OpenSBI data region, which
	 * S-mode can't read; the PSRAM FIT dtb is S/U-accessible. */
	sbi_scratch_thishart_ptr()->next_arg1 = s31_uboot_dtb;
	return 0;
}

/* Vendor SBI extension: DMA cache maintenance. */
#define S31_SBI_CACHE_WBACK        0
#define S31_SBI_CACHE_INVAL        1
#define S31_SBI_CACHE_WBACK_INVAL  2
#define S31_SBI_ICACHE_SYNC        3
#define S31_SBI_ICACHE_SYNC_RANGE  4
#define S31_SBI_DCACHE_WBACK_ALL   5

static int esp32s31_vendor_ext_provider(long funcid,
					struct sbi_trap_regs *regs,
					struct sbi_ecall_return *out,
					const struct fdt_match *match)
{
	u32 vaddr = (u32)regs->a0;
	u32 size  = (u32)regs->a1;

	/* Where the SRAM given to S-mode starts (s31_sram_give). */
	if (funcid == S31_SBI_SRAM_FREE_BASE) {
		if (!s31_sram_free_base)
			return SBI_ENOTSUPP;
		out->value = s31_sram_free_base;
		return 0;
	}

	/* Flash commands for S-mode: flash.c does its own argument checks. */
	if (funcid >= S31_SBI_FLASH_FIRST && funcid <= S31_SBI_FLASH_LAST)
		return s31_flash_ecall(funcid, regs, out);

	/* Reject out-of-window ranges from S-mode: an address outside the
	 * flash/PSRAM windows faults M-mode inside the ROM Cache_*_Addr
	 * helpers. The whole-cache sync (funcid 3) takes no address. */
	switch (funcid) {
	case S31_SBI_CACHE_WBACK:
	case S31_SBI_CACHE_INVAL:
	case S31_SBI_CACHE_WBACK_INVAL:
	case S31_SBI_ICACHE_SYNC_RANGE:
		if (!s31_cache_range_valid(vaddr, size))
			return SBI_ERR_INVALID_PARAM;
		break;
	}

	switch (funcid) {
	case S31_SBI_CACHE_WBACK:
		s31_dcache_writeback(vaddr, size);
		break;
	case S31_SBI_CACHE_INVAL:
		s31_dcache_invalidate(vaddr, size);
		break;
	case S31_SBI_CACHE_WBACK_INVAL:
		s31_dcache_writeback_invalidate(vaddr, size);
		break;
	case S31_SBI_ICACHE_SYNC:
		s31_icache_sync_all();
		break;
	case S31_SBI_ICACHE_SYNC_RANGE:
		s31_icache_sync_range(vaddr, size);
		break;
	case S31_SBI_DCACHE_WBACK_ALL:
		s31_dcache_writeback_all();
		break;
	default:
		return SBI_ENOTSUPP;
	}

	out->value = 0;
	return 0;
}

static const struct fdt_match esp32s31_match[] = {
	{ .compatible = "espressif,esp32s31" },
	{ /* sentinel */ }
};

const struct platform_override esp32s31 = {
	.match_table		= esp32s31_match,
	.early_init		= esp32s31_early_init,
	.final_init		= esp32s31_final_init,
	.vendor_ext_provider	= esp32s31_vendor_ext_provider,
};
