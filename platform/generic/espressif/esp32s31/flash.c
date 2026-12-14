/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * ESP32-S31 flash command primitive for S-mode, stage 1: read commands,
 * and erase and program of one scratch sector.
 *
 * The flash is read all the time through the cache (SPIMEM0, the mapped
 * window at 0x40000000). Commands go through the second controller on the
 * same pins (SPIMEM1). While a command sequence runs nothing may fetch from
 * the external-memory cache, so the sequence is run here, in M-mode, from
 * internal SRAM (all of OpenSBI lives there), with:
 *
 *   - the other hart held in the loop of s31_flash_park() (internal SRAM,
 *     branch predictor off) and then stalled through the PMU, or stopped
 *     through the HSM extension;
 *   - the branch predictor of this hart off (it issues speculative cache
 *     requests);
 *   - the data cache written back and the three caches suspended through
 *     the mask ROM, which also cuts off PSRAM: nothing in here may touch
 *     PSRAM between suspend and resume, so no pointer is taken from S-mode
 *     at all. Results are kept in SRAM and fetched word by word.
 *
 * Read commands: 9Fh (JEDEC ID), 05h/35h/15h (status registers 1 to 3)
 * and 0Ch (fast read with a 4-byte address, inside the storage window
 * only; SPIMEM1 runs at the flash core clock, 80 MHz, which is the limit
 * of the plain read 13h).
 *
 * Write commands: 06h (write enable), 21h (4 KiB sector erase, 4-byte
 * address) and 12h (page program, 4-byte address), accepted only for
 * addresses inside S31_FLASH_WRITABLE_*, compile-time constants checked
 * here whatever S-mode passes, once when the call arrives and once more
 * directly before the opcode is sent. 04h (write disable) is sent only if
 * the flash left its write enable latch set after such a command. The 4-byte opcodes take four address bytes
 * in either address mode of the flash, so the flash's address mode, its
 * extended address register and its status registers are never written:
 * there is no status write, no B7h/E9h/C5h and no chip or block erase
 * opcode in this file, and no way for S-mode to choose an opcode.
 */

#include <sbi/riscv_asm.h>
#include <sbi/riscv_io.h>
#include <sbi/sbi_domain.h>
#include <sbi/sbi_ecall.h>
#include <sbi/sbi_ecall_interface.h>
#include <sbi/sbi_error.h>
#include <sbi/sbi_hsm.h>
#include <sbi/sbi_trap.h>
#include <sbi/sbi_types.h>

#include "cache_mmu.h"
#include "flash.h"
#include "rom.h"

/* SPIMEM1, the command controller. */
#define SPI1_BASE		0x20501000U
#define SPI1_CMD		(SPI1_BASE + 0x00U)
#define SPI1_ADDR		(SPI1_BASE + 0x04U)
#define SPI1_CTRL		(SPI1_BASE + 0x08U)
#define SPI1_CLOCK		(SPI1_BASE + 0x14U)
#define SPI1_USER		(SPI1_BASE + 0x18U)
#define SPI1_USER1		(SPI1_BASE + 0x1cU)
#define SPI1_USER2		(SPI1_BASE + 0x20U)
#define SPI1_MOSI_DLEN		(SPI1_BASE + 0x24U)
#define SPI1_MISO_DLEN		(SPI1_BASE + 0x28U)
#define SPI1_MISC		(SPI1_BASE + 0x34U)
#define SPI1_CACHE_FCTRL	(SPI1_BASE + 0x3cU)
#define SPI1_W0			(SPI1_BASE + 0x58U)
#define SPI1_FLASH_WAITI_CTRL	(SPI1_BASE + 0x98U)
#define SPI1_FLASH_SUS_CTRL	(SPI1_BASE + 0x9cU)
#define SPI1_FLASH_SUS_CMD	(SPI1_BASE + 0xa0U)
#define SPI1_SUS_STATUS		(SPI1_BASE + 0xa4U)

#define SPI1_CMD_USR		(1U << 18)
#define SPI1_CMD_FLASH_PE	(1U << 17)	/* with USR: a program or erase */
#define SPI1_CTRL_WP		(1U << 21)	/* WP pin high, single line */
#define SPI1_USER_COMMAND	(1U << 31)
#define SPI1_USER_ADDR		(1U << 30)
#define SPI1_USER_DUMMY		(1U << 29)
#define SPI1_USER_MISO		(1U << 28)
#define SPI1_USER_MOSI		(1U << 27)
#define SPI1_USER1_ADDR32	(31U << 26)
#define SPI1_USER1_DUMMY8	7U		/* dummy cycles minus 1 */
#define SPI1_USER2_CMD8		(7U << 28)
#define SPI1_FCTRL_ADDR_4BYTE	(1U << 1)
#define SPI1_SUS_AUTO		((1U << 4) | (1U << 5))	/* PES_PER_EN, FLASH_PES_EN */

/* SPIMEM0, the cache's controller: looked at, never written. */
#define SPI0_BASE		0x20500000U
#define SPI0_CTRL		(SPI0_BASE + 0x08U)
#define SPI0_USER		(SPI0_BASE + 0x18U)
#define SPI0_USER1		(SPI0_BASE + 0x1cU)
#define SPI0_USER2		(SPI0_BASE + 0x20U)
#define SPI0_RD_STATUS		(SPI0_BASE + 0x2cU)
#define SPI0_CACHE_FCTRL	(SPI0_BASE + 0x3cU)

/* Hart stall (see hsm.c) and its status, HP_SYSTEM_CPU_CORESTALLED_ST. */
#define PMU_CPU_STALL_SW	0x207041ecU
#define PMU_STALL_CODE		0x86U
#define PMU_UNSTALL_CODE	0xffU
#define HP_CORESTALLED_ST	0x20586064U

/* Branch predictor control, a machine CSR of this core. */
#define CSR_S31_MHCR		0x7c1
#define MHCR_PREDICTOR		((1UL << 4) | (1UL << 5) | (1UL << 12))

/* The flash commands. There are no others. */
#define FLASH_CMD_RDID		0x9f
#define FLASH_CMD_RDSR1		0x05
#define FLASH_CMD_RDSR2		0x35
#define FLASH_CMD_RDSR3		0x15
#define FLASH_CMD_FAST_READ4	0x0c	/* 4-byte address, 8 dummy cycles */
#define FLASH_CMD_WREN		0x06
#define FLASH_CMD_WRDI		0x04
#define FLASH_CMD_SE4		0x21	/* 4 KiB sector erase, 4-byte address */
#define FLASH_CMD_PP4		0x12	/* page program, 4-byte address */

#define FLASH_SR1_WIP		(1U << 0)
#define FLASH_SR1_WEL		(1U << 1)

/* Loop limits. A register poll takes a handful of cycles; these are far
 * beyond any read command (tens of microseconds). */
#define GUARD_CMD		4000000U
/*
 * A program or erase is waited for by the clock: status polls for up to
 * WIP_LIMIT_CYCLES (about 5 s at 320 MHz, more at a lower CPU clock; the
 * longest sector erase in the data sheet is 0.8 s). A flash that is still
 * busy then cannot be left: the kernel's root filesystem is unreadable
 * while it is. The system is reset instead.
 */
#define WIP_LIMIT_CYCLES	1600000000U
#define GUARD_WIP_POLLS		20000000U	/* if the cycle counter failed */
#define GUARD_PE_CMD		2000000000U	/* likewise, register polls */
#define GUARD_STALL		4000000U
#define GUARD_PEER		400000000U

/* Steps, reported in S31_FLASH_RES_STEP when an operation fails. */
#define STEP_STALL		1
#define STEP_CMD		2
#define STEP_UNSTALL		3
#define STEP_WEL		4	/* write enable not taken: nothing was sent */
#define STEP_BUSY		5	/* flash busy before the command: nothing was sent */
#define STEP_GATE		6	/* address refused at the point of sending: nothing was sent */
#define STEP_WEL_LEFT		7	/* write enable still set afterwards: the flash did
					 * not take the command */

/* Full digital-system reset, as esp32s31.c does it. */
#define LP_SYSTEM_SYS_CTRL_REG	0x20700008U
#define LP_SYSTEM_SYS_SW_RST	(1U << 1)

struct s31_flash_peer {
	volatile u32 prepared;
	volatile u32 entered;
	volatile u32 release;
	volatile u32 exited;
};

static struct s31_flash_peer s31_flash_peers[2];
static u32 s31_flash_res[S31_FLASH_RES_WORDS];
static u32 s31_flash_seq;
static u32 s31_flash_stage[S31_FLASH_CHUNK / 4];

static inline u32 s31_cycles(void)
{
	return csr_read(CSR_CYCLE);
}

/*
 * Called on the hart that is to be held, from the function Linux queued on
 * it. Stays here, in SRAM with the predictor off, until the other hart
 * releases it.
 */
static int s31_flash_park(u32 hart)
{
	struct s31_flash_peer *st = &s31_flash_peers[hart];
	unsigned long pred;
	u32 guard = GUARD_PEER;

	if (!st->prepared)
		return SBI_EINVAL;

	pred = csr_read_clear(CSR_S31_MHCR, MHCR_PREDICTOR) & MHCR_PREDICTOR;
	st->entered = 1;
	while (!st->release && --guard)
		;
	csr_set(CSR_S31_MHCR, pred);
	st->exited = 1;

	return guard ? 0 : SBI_ETIMEOUT;
}

static bool s31_flash_peer_parked(u32 peer)
{
	struct s31_flash_peer *st = &s31_flash_peers[peer];

	return st->prepared && st->entered && !st->release && !st->exited;
}

static int s31_flash_peer_ctl(long funcid, u32 hart, u32 peer, u32 queued,
			      struct sbi_ecall_return *out)
{
	struct s31_flash_peer *st;
	u32 guard = GUARD_PEER;

	if (peer > 1 || peer == hart)
		return SBI_EINVAL;
	st = &s31_flash_peers[peer];

	switch (funcid) {
	case S31_SBI_FLASH_PREPARE:
		/* A call queued earlier and not yet run still owns the words. */
		if (st->prepared && !st->exited)
			return SBI_EALREADY;
		st->entered = 0;
		st->release = 0;
		st->exited = 0;
		st->prepared = 1;
		break;
	case S31_SBI_FLASH_PARK_STATUS:
		out->value = st->entered | (st->exited << 1);
		break;
	case S31_SBI_FLASH_RELEASE:
		st->release = 1;
		if (!queued) {
			/* Linux could not queue the call: none will arrive. */
			st->exited = 1;
		} else if (st->entered) {
			while (!st->exited && --guard)
				;
			if (!guard)
				return SBI_ETIMEOUT;
		}
		/* A queued call that has not entered yet sees release set and
		 * leaves at once; PREPARE refuses until it has. */
		break;
	default:
		return SBI_ENOTSUPP;
	}

	return 0;
}

/*
 * One single-line command on SPIMEM1: opcode, optionally a 32-bit address
 * (and 8 dummy cycles when data is read after it), then either tx_bytes
 * written from tx[] or rx_bytes (0 to 64) read into rx[]. cmd_bits is
 * SPI1_CMD_USR, plus SPI1_CMD_FLASH_PE for a program or erase. The caller
 * has saved the registers written here. Returns false if the controller
 * did not finish a command that cannot have changed the flash. With
 * SPI1_CMD_FLASH_PE the controller may hold its command bit until the flash
 * is idle again (FLASH_WAITI_CTRL), which can take as long as an erase; if
 * the bit is still set after WIP_LIMIT_CYCLES no further command can be
 * sent and the flash may be busy, so the system is reset.
 */
static void __noreturn s31_flash_reset_system(void);

static bool s31_spi1_cmd(u8 opcode, bool has_addr, u32 addr, u32 tx_bytes,
			 const u32 *tx, u32 rx_bytes, u32 *rx, u32 cmd_bits)
{
	u32 user = SPI1_USER_COMMAND;
	u32 user1 = 0;
	u32 fctrl = readl((void *)SPI1_CACHE_FCTRL);
	u32 guard = GUARD_CMD;
	u32 i;

	writel(SPI1_CTRL_WP, (void *)SPI1_CTRL);
	writel(SPI1_USER2_CMD8 | opcode, (void *)SPI1_USER2);
	if (has_addr) {
		user |= SPI1_USER_ADDR;
		user1 = SPI1_USER1_ADDR32;
		if (rx_bytes) {
			user |= SPI1_USER_DUMMY;
			user1 |= SPI1_USER1_DUMMY8;
		}
		writel(fctrl | SPI1_FCTRL_ADDR_4BYTE, (void *)SPI1_CACHE_FCTRL);
		writel(addr, (void *)SPI1_ADDR);
	} else {
		writel(fctrl & ~SPI1_FCTRL_ADDR_4BYTE, (void *)SPI1_CACHE_FCTRL);
	}
	writel(user1, (void *)SPI1_USER1);
	if (tx_bytes) {
		user |= SPI1_USER_MOSI;
		writel(tx_bytes * 8 - 1, (void *)SPI1_MOSI_DLEN);
		for (i = 0; i < (tx_bytes + 3) / 4; i++)
			writel(tx[i], (void *)(SPI1_W0 + 4 * i));
	} else if (rx_bytes) {
		user |= SPI1_USER_MISO;
		writel(rx_bytes * 8 - 1, (void *)SPI1_MISO_DLEN);
	}
	writel(user, (void *)SPI1_USER);
	writel(cmd_bits, (void *)SPI1_CMD);
	if (cmd_bits & SPI1_CMD_FLASH_PE) {
		u32 t0 = s31_cycles();

		guard = GUARD_PE_CMD;
		while (readl((void *)SPI1_CMD) & cmd_bits)
			if (s31_cycles() - t0 > WIP_LIMIT_CYCLES || !--guard)
				s31_flash_reset_system();
	} else {
		while ((readl((void *)SPI1_CMD) & cmd_bits) && --guard)
			;
		if (!guard)
			return false;
	}

	for (i = 0; i < (rx_bytes + 3) / 4; i++)
		rx[i] = readl((void *)(SPI1_W0 + 4 * i));

	return true;
}

static bool s31_spi1_read_cmd(u8 opcode, bool has_addr, u32 addr,
			      u32 rx_bytes, u32 *rx)
{
	return s31_spi1_cmd(opcode, has_addr, addr, 0, NULL, rx_bytes, rx,
			    SPI1_CMD_USR);
}

static bool s31_flash_read_sr1(u32 *sr)
{
	*sr = 0;
	if (!s31_spi1_read_cmd(FLASH_CMD_RDSR1, false, 0, 1, sr))
		return false;
	*sr &= 0xffU;
	return true;
}

static void __noreturn s31_flash_reset_system(void)
{
	writel(readl((void *)LP_SYSTEM_SYS_CTRL_REG) | LP_SYSTEM_SYS_SW_RST,
	       (void *)LP_SYSTEM_SYS_CTRL_REG);
	while (1)
		wfi();
}

static bool s31_flash_write_ok(long funcid, u32 off, u32 len);

/*
 * Status polls until the flash is idle. The caches cannot be resumed while
 * it is busy (the kernel's root filesystem would read garbage), so if it
 * stays busy past the limit, counted from t0, the system is reset.
 */
static u32 s31_flash_wait_idle(u32 t0, u32 *polls)
{
	u32 sr = 0, n = 0;

	do {
		if (s31_flash_read_sr1(&sr) && !(sr & FLASH_SR1_WIP))
			break;
		if (s31_cycles() - t0 > WIP_LIMIT_CYCLES ||
		    ++n > GUARD_WIP_POLLS)
			s31_flash_reset_system();
	} while (1);
	if (polls)
		*polls = n;

	return sr;
}

/*
 * Erase one sector or program up to 64 bytes. Order: the flash must be
 * idle; the address is checked again; write enable; the write enable latch
 * must read back set (if not, the flash refused and nothing more is sent);
 * the command; status polls until the flash is idle again; the write
 * enable latch must be clear again (the flash clears it when it has run a
 * program or erase; if it is still set the command was not taken).
 */
static bool s31_flash_write_cmd(long funcid, u32 off, u32 len, u32 *res)
{
	u32 sr, t0, polls = 0;
	bool ok;

	if (!s31_flash_read_sr1(&sr))
		return false;
	if (sr & FLASH_SR1_WIP) {
		/* Nobody else sends commands, so this should not happen.
		 * Nothing is sent, but the flash must be idle before the
		 * caches come back. */
		res[S31_FLASH_RES_W_SR_WEL] = sr;
		res[S31_FLASH_RES_W_SR_END] =
			s31_flash_wait_idle(s31_cycles(), &polls);
		res[S31_FLASH_RES_W_POLLS] = polls;
		res[S31_FLASH_RES_STEP] = STEP_BUSY;
		return false;
	}
	/* The gate again, where the opcode is sent: a caller added later
	 * cannot get past it. */
	if (!s31_flash_write_ok(funcid, off, len)) {
		res[S31_FLASH_RES_STEP] = STEP_GATE;
		return false;
	}
	if (!s31_spi1_cmd(FLASH_CMD_WREN, false, 0, 0, NULL, 0, NULL,
			  SPI1_CMD_USR) ||
	    !s31_flash_read_sr1(&sr))
		return false;
	res[S31_FLASH_RES_W_SR_WEL] = sr;
	if ((sr & (FLASH_SR1_WEL | FLASH_SR1_WIP)) != FLASH_SR1_WEL) {
		res[S31_FLASH_RES_STEP] = STEP_WEL;
		return false;
	}

	t0 = s31_cycles();
	if (funcid == S31_SBI_FLASH_ERASE4K)
		ok = s31_spi1_cmd(FLASH_CMD_SE4, true, off, 0, NULL, 0, NULL,
				  SPI1_CMD_USR | SPI1_CMD_FLASH_PE);
	else
		ok = s31_spi1_cmd(FLASH_CMD_PP4, true, off, len,
				  s31_flash_stage, 0, NULL,
				  SPI1_CMD_USR | SPI1_CMD_FLASH_PE);
	res[S31_FLASH_RES_W_CYC_CMD] = s31_cycles() - t0;

	/* From here the flash may be busy, whatever the controller said. */
	sr = s31_flash_wait_idle(t0, &polls);
	res[S31_FLASH_RES_W_CYC_WIP] = s31_cycles() - t0;
	res[S31_FLASH_RES_W_POLLS] = polls;
	res[S31_FLASH_RES_W_SR_END] = sr;

	if (sr & FLASH_SR1_WEL) {
		/* Do not leave the latch set for whatever comes next. */
		s31_spi1_cmd(FLASH_CMD_WRDI, false, 0, 0, NULL, 0, NULL,
			     SPI1_CMD_USR);
		res[S31_FLASH_RES_STEP] = STEP_WEL_LEFT;
		return false;
	}

	return ok;
}

static void s31_spi0_snapshot(u32 *dst)
{
	dst[0] = readl((void *)SPI0_CTRL);
	dst[1] = readl((void *)SPI0_USER);
	dst[2] = readl((void *)SPI0_USER1);
	dst[3] = readl((void *)SPI0_USER2);
	dst[4] = readl((void *)SPI0_RD_STATUS);
	dst[5] = readl((void *)SPI0_CACHE_FCTRL);
}

/* The command sequence itself, caches suspended. */
static bool s31_flash_commands(long funcid, u32 off, u32 len, u32 *res)
{
	static const u32 saved_reg[] = {
		SPI1_CTRL, SPI1_USER, SPI1_USER1, SPI1_USER2,
		SPI1_MISO_DLEN, SPI1_ADDR, SPI1_CACHE_FCTRL, SPI1_MOSI_DLEN,
	};
	u32 saved[array_size(saved_reg)];
	u32 sus = readl((void *)SPI1_FLASH_SUS_CTRL);
	u32 i, w;
	bool ok;

	res[S31_FLASH_RES_SPI1 + 0] = readl((void *)SPI1_CMD);
	res[S31_FLASH_RES_SPI1 + 1] = readl((void *)SPI1_CTRL);
	res[S31_FLASH_RES_SPI1 + 2] = readl((void *)SPI1_CLOCK);
	res[S31_FLASH_RES_SPI1 + 3] = readl((void *)SPI1_USER);
	res[S31_FLASH_RES_SPI1 + 4] = readl((void *)SPI1_USER1);
	res[S31_FLASH_RES_SPI1 + 5] = readl((void *)SPI1_USER2);
	res[S31_FLASH_RES_SPI1 + 6] = readl((void *)SPI1_MISC);
	res[S31_FLASH_RES_SPI1 + 7] = readl((void *)SPI1_CACHE_FCTRL);
	res[S31_FLASH_RES_SPI1 + 8] = readl((void *)SPI1_FLASH_WAITI_CTRL);
	res[S31_FLASH_RES_SPI1 + 9] = sus;
	res[S31_FLASH_RES_SPI1 + 10] = readl((void *)SPI1_FLASH_SUS_CMD);
	res[S31_FLASH_RES_SPI1 + 11] = readl((void *)SPI1_SUS_STATUS);
	s31_spi0_snapshot(&res[S31_FLASH_RES_SPI0_BEFORE]);

	for (i = 0; i < array_size(saved_reg); i++)
		saved[i] = readl((void *)saved_reg[i]);
	/* The controller must not send a suspend or resume on its own. */
	if (sus & SPI1_SUS_AUTO) {
		writel(sus & ~SPI1_SUS_AUTO, (void *)SPI1_FLASH_SUS_CTRL);
		res[S31_FLASH_RES_FLAGS] |= S31_FLASH_FLAG_SUS_AUTO;
	}

	if (funcid == S31_SBI_FLASH_INFO) {
		w = 0;
		ok = s31_spi1_read_cmd(FLASH_CMD_RDID, false, 0, 3, &w);
		res[S31_FLASH_RES_JEDEC] = w & 0xffffffU;
		w = 0;
		ok = ok && s31_spi1_read_cmd(FLASH_CMD_RDSR1, false, 0, 1, &w);
		res[S31_FLASH_RES_SR1] = w & 0xffU;
		w = 0;
		ok = ok && s31_spi1_read_cmd(FLASH_CMD_RDSR2, false, 0, 1, &w);
		res[S31_FLASH_RES_SR2] = w & 0xffU;
		w = 0;
		ok = ok && s31_spi1_read_cmd(FLASH_CMD_RDSR3, false, 0, 1, &w);
		res[S31_FLASH_RES_SR3] = w & 0xffU;
	} else if (funcid == S31_SBI_FLASH_READ) {
		ok = s31_spi1_read_cmd(FLASH_CMD_FAST_READ4, true, off, len,
				       &res[S31_FLASH_RES_DATA]);
		res[S31_FLASH_RES_DATA_LEN] = len;
	} else if (funcid == S31_SBI_FLASH_ERASE4K ||
		   funcid == S31_SBI_FLASH_PROGRAM) {
		ok = s31_flash_write_cmd(funcid, off, len, res);
		res[S31_FLASH_RES_DATA_LEN] = len;
	} else {
		ok = false;
	}

	if (sus & SPI1_SUS_AUTO)
		writel(sus, (void *)SPI1_FLASH_SUS_CTRL);
	for (i = 0; i < array_size(saved_reg); i++)
		writel(saved[i], (void *)saved_reg[i]);
	for (i = 0; i < array_size(saved_reg); i++)
		if (readl((void *)saved_reg[i]) != saved[i])
			res[S31_FLASH_RES_SPI1_DIFF] |= 1U << i;
	if (res[S31_FLASH_RES_SPI1_DIFF])
		res[S31_FLASH_RES_FLAGS] |= S31_FLASH_FLAG_SPI1_DIFF;

	s31_spi0_snapshot(&res[S31_FLASH_RES_SPI0_AFTER]);
	for (i = 0; i < 6; i++)
		if (res[S31_FLASH_RES_SPI0_BEFORE + i] !=
		    res[S31_FLASH_RES_SPI0_AFTER + i])
			res[S31_FLASH_RES_FLAGS] |= S31_FLASH_FLAG_SPI0_DIFF;

	return ok;
}

static int s31_flash_op(long funcid, u32 hart, u32 off, u32 len)
{
	u32 peer = hart ^ 1U;
	u32 stall_shift = peer ? 16 : 24;
	u32 stall_mask = 0xffU << stall_shift;
	u32 stall_bit = 1U << peer;
	u32 *res = s31_flash_res;
	u32 stall_saved, guard, t0, t1, t2, t3, t4, t5, ic0, ic1, dc, i;
	unsigned long pred;
	bool stalled = false;
	int ret = 0;

	/* The other hart must be out of the way before anything is done:
	 * held by s31_flash_park(), or stopped (its clock is off then). */
	if (s31_flash_peer_parked(peer))
		stalled = true;
	else if (sbi_hsm_hart_get_state(sbi_domain_thishart_ptr(), peer) !=
		 SBI_HSM_STATE_STOPPED)
		return SBI_EDENIED;

	for (i = 0; i < S31_FLASH_RES_WORDS; i++)
		res[i] = 0;
	res[S31_FLASH_RES_SEQ] = ++s31_flash_seq;
	res[S31_FLASH_RES_FUNC] = funcid;
	res[S31_FLASH_RES_FLAGS] = stalled ? S31_FLASH_FLAG_PEER_STALLED :
					     S31_FLASH_FLAG_PEER_STOPPED;
	stall_saved = readl((void *)PMU_CPU_STALL_SW);
	res[S31_FLASH_RES_STALL_REG] = stall_saved;
	res[S31_FLASH_RES_STALLED_ST] = readl((void *)HP_CORESTALLED_ST);

	t0 = s31_cycles();
	pred = csr_read_clear(CSR_S31_MHCR, MHCR_PREDICTOR);
	res[S31_FLASH_RES_MHCR] = pred;
	pred &= MHCR_PREDICTOR;

	if (stalled) {
		writel((stall_saved & ~stall_mask) |
		       (PMU_STALL_CODE << stall_shift),
		       (void *)PMU_CPU_STALL_SW);
		guard = GUARD_STALL;
		while (!(readl((void *)HP_CORESTALLED_ST) & stall_bit) &&
		       --guard)
			;
		if (!guard) {
			res[S31_FLASH_RES_STEP] = STEP_STALL;
			ret = SBI_ETIMEOUT;
			goto unstall;
		}
	}
	t1 = s31_cycles();

	/* Dirty PSRAM lines first: whether a suspend keeps them is not
	 * documented. */
	s31_dcache_writeback_all();
	t2 = s31_cycles();
	ic0 = ROM_Cache_Suspend_L1_CORE0_ICache();
	ic1 = ROM_Cache_Suspend_L1_CORE1_ICache();
	dc = ROM_Cache_Suspend_L1_DCache();
	t3 = s31_cycles();

	if (!s31_flash_commands(funcid, off, len, res)) {
		if (!res[S31_FLASH_RES_STEP])
			res[S31_FLASH_RES_STEP] = STEP_CMD;
		ret = SBI_EIO;
	}
	t4 = s31_cycles();

	ROM_Cache_Resume_L1_DCache(dc);
	ROM_Cache_Resume_L1_CORE0_ICache(ic0);
	ROM_Cache_Resume_L1_CORE1_ICache(ic1);
	/* What the data cache holds of the changed range is stale now. The
	 * range is widened to whole 256-byte flash pages (a multiple of the
	 * cache line), so that the ROM never sees an unaligned request; a
	 * program does not cross a page, an erase is a whole sector. Lines of
	 * the flash window are never dirty, so dropping more is harmless. */
	if (funcid == S31_SBI_FLASH_ERASE4K ||
	    funcid == S31_SBI_FLASH_PROGRAM) {
		u32 first = off & ~(S31_FLASH_PAGE - 1);
		u32 end = (off + len + S31_FLASH_PAGE - 1) &
			  ~(S31_FLASH_PAGE - 1);

		s31_dcache_invalidate(S31_FLASH_MAP_BASE + first -
				      S31_FLASH_MAP_OFFSET, end - first);
	}
	t5 = s31_cycles();

	res[S31_FLASH_RES_AUTOLOAD + 0] = ic0;
	res[S31_FLASH_RES_AUTOLOAD + 1] = ic1;
	res[S31_FLASH_RES_AUTOLOAD + 2] = dc;
	res[S31_FLASH_RES_CYC_STALL] = t1 - t0;
	res[S31_FLASH_RES_CYC_WBACK] = t2 - t1;
	res[S31_FLASH_RES_CYC_SUSPEND] = t3 - t2;
	res[S31_FLASH_RES_CYC_CMDS] = t4 - t3;
	res[S31_FLASH_RES_CYC_RESUME] = t5 - t4;
	res[S31_FLASH_RES_CYC_CACHE_OFF] = t5 - t2;

unstall:
	if (stalled) {
		/* The release code, as hsm.c and ESP-IDF write it, whatever
		 * the field held before. */
		writel((readl((void *)PMU_CPU_STALL_SW) & ~stall_mask) |
		       (PMU_UNSTALL_CODE << stall_shift),
		       (void *)PMU_CPU_STALL_SW);
		guard = GUARD_STALL;
		while ((readl((void *)HP_CORESTALLED_ST) & stall_bit) &&
		       --guard)
			;
		if (!guard && !ret) {
			res[S31_FLASH_RES_STEP] = STEP_UNSTALL;
			ret = SBI_ETIMEOUT;
		}
	}
	csr_set(CSR_S31_MHCR, pred);
	t5 = s31_cycles();
	res[S31_FLASH_RES_CYC_TOTAL] = t5 - t0;
	if (t5 == t0)
		res[S31_FLASH_RES_FLAGS] |= S31_FLASH_FLAG_NO_CYCLES;

	return ret;
}

/* True iff [off, off + len) lies inside [base, base + size). */
static bool s31_flash_in_range(u32 off, u32 len, u32 base, u32 size)
{
	return len && off >= base && len <= size && off - base <= size - len;
}

static bool s31_flash_in_window(u32 off, u32 len)
{
	return s31_flash_in_range(off, len, S31_FLASH_WINDOW_BASE,
				  S31_FLASH_WINDOW_SIZE);
}

/*
 * The one gate for every address that an erase or program is sent with.
 * The writable range must itself lie inside the storage window, which is
 * above 16 MB: checked at build time.
 */
_Static_assert(S31_FLASH_WINDOW_BASE >= 0x01000000U &&
	       S31_FLASH_WRITABLE_BASE >= S31_FLASH_WINDOW_BASE &&
	       S31_FLASH_WRITABLE_SIZE <= S31_FLASH_WINDOW_SIZE &&
	       S31_FLASH_WRITABLE_BASE - S31_FLASH_WINDOW_BASE <=
	       S31_FLASH_WINDOW_SIZE - S31_FLASH_WRITABLE_SIZE &&
	       !(S31_FLASH_WRITABLE_BASE % S31_FLASH_SECTOR) &&
	       !(S31_FLASH_WRITABLE_SIZE % S31_FLASH_SECTOR),
	       "writable range outside the storage window");

/*
 * Stage 1 is a test of the primitive on scratch sectors: the range is a few
 * sectors at most, and it does not touch the two address patterns left at
 * the top of the window (S31_FLASH_KEEP*), which the read test uses.
 */
#define S31_RANGES_APART(b1, s1, b2, s2) \
	((b1) + (s1) <= (b2) || (b2) + (s2) <= (b1))
_Static_assert(S31_FLASH_WRITABLE_SIZE <= S31_FLASH_WRITABLE_MAX,
	       "writable range larger than stage 1 allows");
_Static_assert(S31_RANGES_APART(S31_FLASH_WRITABLE_BASE, S31_FLASH_WRITABLE_SIZE,
				S31_FLASH_KEEP0_BASE, S31_FLASH_KEEP_SIZE) &&
	       S31_RANGES_APART(S31_FLASH_WRITABLE_BASE, S31_FLASH_WRITABLE_SIZE,
				S31_FLASH_KEEP1_BASE, S31_FLASH_KEEP_SIZE),
	       "writable range overlaps a pattern that must stay");

static bool s31_flash_writable(u32 off, u32 len)
{
	return s31_flash_in_range(off, len, S31_FLASH_WRITABLE_BASE,
				  S31_FLASH_WRITABLE_SIZE);
}

/*
 * Everything an erase or program request must satisfy. Used when the call
 * arrives and again directly before the opcode goes out.
 */
static bool s31_flash_write_ok(long funcid, u32 off, u32 len)
{
	switch (funcid) {
	case S31_SBI_FLASH_ERASE4K:
		return len == S31_FLASH_SECTOR && !(off % S31_FLASH_SECTOR) &&
		       s31_flash_writable(off, len);
	case S31_SBI_FLASH_PROGRAM:
		/* At most one chunk, and not across a 256-byte page of the
		 * flash (the address would wrap inside the page). */
		return len <= S31_FLASH_CHUNK && s31_flash_writable(off, len) &&
		       (off % S31_FLASH_PAGE) + len <= S31_FLASH_PAGE;
	}
	return false;
}

int s31_flash_ecall(long funcid, struct sbi_trap_regs *regs,
		    struct sbi_ecall_return *out)
{
	u32 hart = current_hartid();
	u32 a0 = (u32)regs->a0;
	u32 a1 = (u32)regs->a1;

	if (hart > 1)
		return SBI_EINVAL;

	out->value = 0;
	switch (funcid) {
	case S31_SBI_FLASH_CAPS:
		switch (a0) {
		case 0:
			out->value = S31_FLASH_CAPS_WORD;
			break;
		case 1:
			out->value = S31_FLASH_WINDOW_BASE;
			break;
		case 2:
			out->value = S31_FLASH_WINDOW_SIZE;
			break;
		case 3:
			out->value = S31_FLASH_WRITABLE_BASE;
			break;
		case 4:
			out->value = S31_FLASH_WRITABLE_SIZE;
			break;
		default:
			return SBI_EINVAL;
		}
		return 0;
	case S31_SBI_FLASH_PARK:
		return s31_flash_park(hart);
	case S31_SBI_FLASH_PREPARE:
	case S31_SBI_FLASH_PARK_STATUS:
	case S31_SBI_FLASH_RELEASE:
		return s31_flash_peer_ctl(funcid, hart, a0, a1, out);
	case S31_SBI_FLASH_INFO:
		return s31_flash_op(funcid, hart, 0, 0);
	case S31_SBI_FLASH_READ:
		if (a1 > S31_FLASH_CHUNK || !s31_flash_in_window(a0, a1))
			return SBI_EINVAL;
		return s31_flash_op(funcid, hart, a0, a1);
	case S31_SBI_FLASH_STAGE:
		if (a0 >= array_size(s31_flash_stage))
			return SBI_EINVAL;
		s31_flash_stage[a0] = a1;
		return 0;
	case S31_SBI_FLASH_ERASE4K:
		if (!s31_flash_write_ok(funcid, a0, S31_FLASH_SECTOR))
			return SBI_EINVAL;
		return s31_flash_op(funcid, hart, a0, S31_FLASH_SECTOR);
	case S31_SBI_FLASH_PROGRAM:
		if (!s31_flash_write_ok(funcid, a0, a1))
			return SBI_EINVAL;
		return s31_flash_op(funcid, hart, a0, a1);
	case S31_SBI_FLASH_RESULT:
		if (a0 >= S31_FLASH_RES_WORDS)
			return SBI_EINVAL;
		out->value = s31_flash_res[a0];
		return 0;
	}

	return SBI_ENOTSUPP;
}
