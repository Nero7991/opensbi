/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * ESP32-S31 flash command primitive: function ids of the vendor SBI
 * extension and the layout of the result words. The Linux driver
 * (drivers/mtd/devices/esp32s31_flash.c) carries the same numbers.
 */

#ifndef _ESP32S31_FLASH_H_
#define _ESP32S31_FLASH_H_

#include <sbi/sbi_types.h>

struct sbi_trap_regs;
struct sbi_ecall_return;

/* Function ids 0 to 5 are the cache maintenance calls (esp32s31.c). */
#define S31_SBI_FLASH_FIRST		0x10
#define S31_SBI_FLASH_CAPS		0x10	/* a0: 0 caps, 1 window base, 2 window size,
						 * 3 writable base, 4 writable size */
#define S31_SBI_FLASH_PREPARE		0x11	/* a0: hart to be held */
#define S31_SBI_FLASH_PARK		0x12	/* called on the hart to be held */
#define S31_SBI_FLASH_PARK_STATUS	0x13	/* a0: hart; bit 0 entered, bit 1 left */
#define S31_SBI_FLASH_RELEASE		0x14	/* a0: hart, a1: 1 if the call was queued */
#define S31_SBI_FLASH_INFO		0x15	/* JEDEC ID, status registers, register dump */
#define S31_SBI_FLASH_READ		0x16	/* a0: flash offset, a1: length (1..64) */
#define S31_SBI_FLASH_RESULT		0x17	/* a0: index of a result word */
#define S31_SBI_FLASH_STAGE		0x18	/* a0: word index (0..15), a1: data to program */
#define S31_SBI_FLASH_ERASE4K		0x19	/* a0: flash offset of a 4 KiB sector */
#define S31_SBI_FLASH_PROGRAM		0x1a	/* a0: flash offset, a1: length (1..64) */
#define S31_SBI_FLASH_LAST		0x1f

/* Word 0 of FLASH_CAPS: interface version in the upper half, what this
 * build can do in the lower. */
#define S31_FLASH_CAP_INFO		(1U << 0)
#define S31_FLASH_CAP_READ		(1U << 1)
#define S31_FLASH_CAP_WRITE		(1U << 2)	/* erase and program */
#define S31_FLASH_CAPS_WORD		((1U << 16) | S31_FLASH_CAP_INFO | \
					 S31_FLASH_CAP_READ | S31_FLASH_CAP_WRITE)

/*
 * The storage window: the only part of the flash a command with an address
 * may name. It is the top 4 MiB of the 32 MB part, above everything the
 * boot chain, the kernel and the root filesystem use, mapped by the SPL at
 * 0x41b00000. Compile-time constants: nothing S-mode passes can move them.
 */
#define S31_FLASH_WINDOW_BASE		0x01c00000U
#define S31_FLASH_WINDOW_SIZE		0x00400000U
#define S31_FLASH_CHUNK			64U	/* the controller's data buffer */

/*
 * What erase and program accept. Stage 2: the storage window, all of it and
 * nothing else (an MTD device and a filesystem live there). flash.c checks
 * at build time that the two ranges are the same and that they lie above
 * 16 MB and above the end of the root filesystem slot.
 */
#define S31_FLASH_WRITABLE_BASE		0x01c00000U
#define S31_FLASH_WRITABLE_SIZE		0x00400000U
#define S31_FLASH_SECTOR		0x1000U
#define S31_FLASH_PAGE			0x100U

/*
 * What must never be written from here: everything below the storage
 * window. The root filesystem slot of the 32 MB layout ends where the
 * window starts; the flash itself ends where the window ends.
 */
#define S31_FLASH_ROOTFS_END		0x01c00000U
#define S31_FLASH_SIZE			0x02000000U

/* The SPL maps flash 0x100000 and up at 0x40000000. */
#define S31_FLASH_MAP_BASE		0x40000000U
#define S31_FLASH_MAP_OFFSET		0x00100000U

/* Result words of the last INFO or READ, fetched with FLASH_RESULT. */
#define S31_FLASH_RES_SEQ		0	/* operations since boot */
#define S31_FLASH_RES_FUNC		1
#define S31_FLASH_RES_STEP		2	/* 0, or the step that failed */
#define S31_FLASH_RES_FLAGS		3
#define S31_FLASH_RES_JEDEC		4
#define S31_FLASH_RES_SR1		5
#define S31_FLASH_RES_SR2		6
#define S31_FLASH_RES_SR3		7
/* After ERASE4K or PROGRAM, in place of the four words above: */
#define S31_FLASH_RES_W_SR_WEL		4	/* status register 1 after the write enable */
#define S31_FLASH_RES_W_SR_END		5	/* status register 1 when the flash was idle again */
#define S31_FLASH_RES_W_CYC_CMD		6	/* cycles until the controller's command bit cleared */
#define S31_FLASH_RES_W_CYC_WIP		7	/* cycles from the command until WIP was clear */
#define S31_FLASH_RES_SPI1		8	/* 12 words: CMD CTRL CLOCK USER USER1 USER2 MISC
						 * CACHE_FCTRL WAITI_CTRL SUS_CTRL SUS_CMD SUS_STATUS */
#define S31_FLASH_RES_SPI0_BEFORE	20	/* 6 words: CTRL USER USER1 USER2 RD_STATUS CACHE_FCTRL */
#define S31_FLASH_RES_SPI0_AFTER	26
#define S31_FLASH_RES_MHCR		32
#define S31_FLASH_RES_STALL_REG		33
#define S31_FLASH_RES_STALLED_ST	34
#define S31_FLASH_RES_AUTOLOAD		35	/* 3 words: what the three suspend calls returned */
#define S31_FLASH_RES_CYC_STALL		38	/* CPU cycles: predictor off until the peer is stalled */
#define S31_FLASH_RES_CYC_WBACK		39	/* data cache write-back */
#define S31_FLASH_RES_CYC_SUSPEND	40	/* the three suspend calls */
#define S31_FLASH_RES_CYC_CMDS		41	/* the SPIMEM1 sequence */
#define S31_FLASH_RES_CYC_RESUME	42	/* the three resume calls */
#define S31_FLASH_RES_CYC_CACHE_OFF	43	/* first suspend call until the last resume returned */
#define S31_FLASH_RES_CYC_TOTAL		44
#define S31_FLASH_RES_SPI1_DIFF		45	/* SPIMEM1 registers that did not read back as saved */
#define S31_FLASH_RES_DATA_LEN		46
#define S31_FLASH_RES_W_POLLS		47	/* status reads until WIP was clear */
#define S31_FLASH_RES_DATA		48	/* 16 words, first byte in bits 7:0 of the first */
#define S31_FLASH_RES_WORDS		64

#define S31_FLASH_FLAG_PEER_STALLED	(1U << 0)	/* other hart held and stalled */
#define S31_FLASH_FLAG_PEER_STOPPED	(1U << 1)	/* other hart was offline */
#define S31_FLASH_FLAG_SUS_AUTO		(1U << 2)	/* auto suspend was on, switched off meanwhile */
#define S31_FLASH_FLAG_SPI0_DIFF	(1U << 3)	/* the cache's controller changed: must not happen */
#define S31_FLASH_FLAG_SPI1_DIFF	(1U << 4)	/* SPIMEM1 not restored: must not happen */
#define S31_FLASH_FLAG_NO_CYCLES	(1U << 5)	/* the cycle counter does not count */

int s31_flash_ecall(long funcid, struct sbi_trap_regs *regs,
		    struct sbi_ecall_return *out);

#endif /* _ESP32S31_FLASH_H_ */
