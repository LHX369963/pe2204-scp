// SPDX-License-Identifier: GPL-2.0-only
/* PE2204 reset controller, CPU entry/release, system reset, and boot storage reinit. */
#include "scp.h"

#define CLUSTER2		(*(volatile u8 *)(SE_PWR_BASE + 0x302u))
#define PERIPH0			REG(SE_PWR_BASE + 0x304u)
#define PERIPH1			REG(SE_PWR_BASE + 0x308u)
#define SHARED			BIT(2)
#define CORES			3u

#define RESET_CAUSE		REG(SE_SCMI_SHMEM_BASE + 0x1804u)
#define CONFIG_OFFSET		REG(SE_BOOT_SRAM_BASE + 0xf004u)
#define BOOT_CPU		0x380f401cu
#define CPU_ENTRY		0x38040000u
#define LSD_CONFIG_BASE		0x2807e000u
#define LSD_NAND_MMCSD_HADDR	(LSD_CONFIG_BASE + 0xc0u)
#define GICD_ISPENDR2		0x30800208u
#define KEY_IRQ			20u
#define KEY_PIN			0u

struct reset_group;
typedef int (*reset_op)(const struct reset_group *, u32);

struct reset_group {
	u32 address;
	reset_op reset;
	reset_op release;
	u32 mask;
};

static int release_single(const struct reset_group *g, u32 req)
{
	volatile u8 *reg = (volatile u8 *)g->address;

	if (req & 1u) {
		*reg |= 1u;
		delay_units(2u);
		*reg |= 8u;
		*reg |= 4u;
		*reg |= 2u;
		delay_units(2u);
		*reg |= 16u;
	}
	return 0;
}

static int reset_single(const struct reset_group *g, u32 req)
{
	volatile u8 *reg = (volatile u8 *)g->address;

	if (req & 1u) {
		*reg &= (u8)~1u;
		*reg &= (u8)~16u;
		*reg &= (u8)~8u;
		*reg &= (u8)~4u;
		*reg &= (u8)~2u;
	}
	return 0;
}

static int release_dual(const struct reset_group *g, u32 req)
{
	volatile u8 *reg = (volatile u8 *)g->address;

	req &= SHARED | CORES;
	if (!req)
		return 0;
	if (!(req & SHARED) && (!(CLUSTER2 & 1u) || !(CLUSTER2 & 64u) || !(CLUSTER2 & 32u)))
		return -1;
	if (req & SHARED) {
		*reg |= 1u;
		delay_units(2u);
		*reg |= 32u;
	}
	*reg |= (u8)((req & CORES) << 3);
	*reg |= (u8)((req & CORES) << 1);
	if (req & SHARED) {
		delay_units(2u);
		*reg |= 64u;
	}
	return 0;
}

static int reset_dual(const struct reset_group *g, u32 req)
{
	volatile u8 *reg = (volatile u8 *)g->address;

	req &= SHARED | CORES;
	if (!req)
		return 0;
	if ((req & SHARED) && (req & CORES) != CORES)
		return -1;
	if (req & SHARED) {
		*reg &= (u8)~1u;
		*reg &= (u8)~64u;
		*reg &= (u8)~32u;
	}
	*reg &= (u8)~((req & CORES) << 3);
	*reg &= (u8)~((req & CORES) << 1);
	return 0;
}

static int reset_media(const struct reset_group *g UNUSED, u32 req)
{
	u32 first = req & 0x6fu;
	u32 second = (req & 0x1f80u) << 4;

	if (!first && !second)
		return 0;
	if (second)
		PERIPH1 &= ~second;
	if (first)
		PERIPH0 &= ~first;
	return 0;
}

static int release_media(const struct reset_group *g UNUSED, u32 req)
{
	u32 first = req & 0x6fu;
	u32 second = (req & 0x1f80u) << 4;

	if (first)
		PERIPH0 |= first;
	if (second)
		PERIPH1 |= second;
	return 0;
}

static const struct reset_group groups[] = {
	{ 0x40100300u, reset_single, release_single, 0x1fu },
	{ 0x40100301u, reset_single, release_single, 0x1fu },
	{ 0x40100302u, reset_dual,   release_dual,   0x7fu },
	{ 0x40100304u, NULL,         NULL,           0x1ffe0000u },
	{ 0x40100308u, NULL,         NULL,           0x7eu },
	{ 0x40100304u, NULL,         NULL,           0x1ff00u },
	{ 0x40100308u, NULL,         NULL,           0x700u },
	{ 0x40100308u, NULL,         NULL,           0x80u },
	{ 0x40100308u, NULL,         NULL,           0x1u },
	{ 0x40100304u, reset_media,  release_media,  0x1fefu },
	{ 0x40100304u, NULL,         NULL,           0x80u },
};

static inline u32 bank_bits(u32 mask, u32 req)
{
	return (req * (mask & (0u - mask))) & mask;
}

int reset_set(u32 id, u32 req)
{
	const struct reset_group *g;

	if (!req)
		return 0;
	if (id >= ARRAY_SIZE(groups))
		return -1;
	g = &groups[id];
	if (g->release)
		return g->release(g, req);
	REG(g->address) |= bank_bits(g->mask, req);
	return 0;
}

int reset_clear(u32 id, u32 req)
{
	const struct reset_group *g;

	if (!req)
		return 0;
	if (id >= ARRAY_SIZE(groups))
		return -1;
	g = &groups[id];
	if (g->reset)
		return g->reset(g, req);
	REG(g->address) &= ~bank_bits(g->mask, req);
	return 0;
}

void reset_device_line(u8 bit, int device)
{
	u32 mask = BIT(bit & 31u);

	if (device == 18)
		return;
	if (device <= 3 || device == 24)
		PERIPH1 &= ~mask;
	else
		PERIPH0 &= ~mask;
}

void set_cpu_entry(u64 address)
{
	for (int i = 3; i >= 0; i--) {
		REG(SE_SYS_BASE + 0x200u + 8u * (u32)i) = (u32)(address >> 32);
		REG(SE_SYS_BASE + 0x204u + 8u * (u32)i) = (u32)address;
	}
}

void get_cpu_entry(u64 *address)
{
	u32 high = REG(SE_SYS_BASE + 0x200u);
	u32 low = REG(SE_SYS_BASE + 0x204u);

	*address = ((u64)high << 32) | low;
}

void release_cpu(u32 mpidr)
{
	switch (mpidr) {
	case 0u:
	case 0x100u:
		reset_set(mpidr >> 8, 1u);
		break;
	case 0x200u:
	case 0x201u:
		reset_set(2u, SHARED | BIT(mpidr & 1u));
		break;
	default:
		break;
	}
}

static u32 image_offset(void)
{
	u32 slot = CONFIG_OFFSET;

	if (slot > 3u)
		return 0u;
	return (u32)(*(volatile u8 *)(SE_EFUSE_BASE + 0x58u + slot)) << 20;
}

static void reset_clusters(u32 cause)
{
	RESET_CAUSE = cause;
	for (u32 i = 0; i < 3u; i++)
		*(volatile u8 *)(SE_PWR_BASE + 0x300u + i) = 0u;
	set_cpu_entry(CPU_ENTRY + image_offset());
}

static void setup_core_windows(void)
{
	for (u32 i = 0; i < 4u; i++)
		window_write(1u, 0x33004000u + i * 0x1000u, i ? 3u : 2u);
}

static void release_group(u32 id)
{
	delay_units(2u);
	reset_set(id, ~0u);
}

void system_reset(u32 cause)
{
	u32 boot_cpu;

	reset_clusters(cause);
	PERIPH1 = 0x604u;
	PERIPH0 = 2u;
	release_group(10u);
	release_group(6u);
	release_group(8u);
	release_group(3u);
	release_group(5u);
	release_group(4u);
	release_group(7u);
	PERIPH0 |= 16u;
	release_group(9u);
	delay_units(2u);
	setup_core_windows();
	restore_lsd_configuration();
	clear_power_state();
	restore_boot_mode();
	window_write(1u, LSD_NAND_MMCSD_HADDR, 7u);
	boot_cpu = window_read(1u, BOOT_CPU + image_offset());
	dc_reset_state();
	power_reset_state(boot_cpu);
	scmi_reset_state();
	poweron_only_one_core(boot_cpu);
	release_cpu(boot_cpu);
}

void restart_application_cpus(void)
{
	u32 boot_cpu = window_read(1u, BOOT_CPU + image_offset());
	u32 ctrl;

	delay_units(1000000u);
	window_read(1u, 0u);
	reset_clusters(3u);
	PERIPH0 &= ~0x60u;
	PERIPH0 |= 0x60u;
	ctrl = window_read(1u, LSD_CONFIG_BASE);
	window_write(1u, LSD_CONFIG_BASE, ctrl & ~32u);
	window_write(1u, LSD_CONFIG_BASE, ctrl | 32u);
	setup_core_windows();
	clear_power_state();
	power_reset_state(boot_cpu);
	poweron_only_one_core(boot_cpu);
	release_cpu(boot_cpu);
	window_read(1u, 0u);
}

static void reset_irq(void *arg UNUSED)
{
	system_reset(128u);
}

void init_reset_irqs(void)
{
	for (u32 irq = 1u; irq <= 2u; irq++) {
		irq_register(irq, reset_irq, NULL);
		irq_enable(irq);
	}
}

/* Bare-metal reset key debounce (40 ticks = 500 ms at 80 Hz) */
static volatile u8 key_enabled;
static volatile u8 key_pending;
static volatile u32 key_deadline;

static void reset_key_isr(void *arg UNUSED)
{
	if (gpio_get_int(KEY_PIN) && key_enabled) {
		irq_disable(KEY_IRQ);
		key_deadline = get_tick_count() + 40u;
		key_pending = 1u;
	}
	for (u32 pin = 0; pin < 32u; pin++)
		gpio_clr_int(pin);
}

void init_reset_key(void)
{
	if (key_enabled)
		return;
	gpio_init_as_int(KEY_PIN);
	configure_pad_zero();
	irq_ack(KEY_IRQ);
	irq_register(KEY_IRQ, reset_key_isr, NULL);
	irq_enable(KEY_IRQ);
	key_enabled = 1u;
}

void reset_key_poll(void)
{
	if (!key_pending)
		return;
	if ((int)(get_tick_count() - key_deadline) < 0)
		return;
	key_pending = 0u;
	window_write(1u, GICD_ISPENDR2, BIT(8));
	gpio_clr_int(KEY_PIN);
	irq_ack(KEY_IRQ);
	irq_enable(KEY_IRQ);
}

/* ==================== Boot Storage Reinit (SD/eMMC IACC) ==================== */
#define SELECT_WIN	REG(0x43000000u)
#define STORAGE_PAGE	0x2005u
#define SD_RESET	REG(0xc007e000u)
#define SD_CLOCKS	REG(0xc007e0c0u)
#define IACC_BASE	0xc0052000u
#define DMA_TABLE	0x28052300u
#define RETRIES		30000u
#define LONG_RETRIES	300000u
#define CARD_INIT_MS	250u

enum host_reg {
	H_CTRL = 0x00, H_PWR = 0x04, H_DIV = 0x08, H_CLKEN = 0x10,
	H_TMOUT = 0x14, H_WIDTH = 0x18, H_BLKSZ = 0x20, H_BYTCNT = 0x24,
	H_ARG = 0x28, H_CMD = 0x2c, H_RESP = 0x30, H_RINT = 0x44,
	H_STATUS = 0x48, H_FIFOTH = 0x4c, H_CLKST = 0x58, H_BMOD = 0x80,
	H_DBADDRL = 0x88, H_DBADDRH = 0x8c, H_IDSTS = 0x90, H_TIMING = 0x108,
};

#define HOST(r)		REG(base + (u32)(r))
#define CMD_DONE	BIT(2)
#define DATA_BUSY	BIT(9)
#define START_CMD	BIT(31)
#define OCR_READY	BIT(31)
#define UPDATE_CLK	(START_CMD | BIT(21))
#define SEND_CMD	(START_CMD | BIT(29))
#define SHORT_RESP	BIT(6)
#define LONG_RESP	(SHORT_RESP | BIT(7))
#define CHECK_RESP	BIT(8)
#define R1_CMD		(SHORT_RESP | CHECK_RESP)
#define R2_CMD		(LONG_RESP | CHECK_RESP)
#define SEND_INIT	BIT(15)
#define DATA_EXP	BIT(9)
#define RCA_MASK	0xffff0000u
#define CIU_CLK(c)	(((c) << 8) | BIT(1))
#define CARD_CLK(s, d, f) (((s) << 16) | ((d) << 8) | (f))

static int sd_poll(volatile u32 *reg, u32 mask, u32 expected, u32 left)
{
	while ((*reg & mask) != expected && left)
		left--;
	return left ? 0 : -1;
}

static int sd_issue(u32 base, u32 cmd, u32 limit)
{
	int rc;

	HOST(H_CMD) = SEND_CMD | cmd;
	rc = sd_poll(&HOST(H_RINT), CMD_DONE, CMD_DONE, limit);
	HOST(H_RINT) = 0xfffffu;
	return rc;
}

static void sd_set_clock(u32 base, int transfer)
{
	u32 board_src = REG(SE_EFUSE_BASE + 0x4cu);
	u32 board_div = REG(SE_EFUSE_BASE + 0x48u);

	HOST(H_TIMING) = 0u;
	HOST(H_TIMING) = (transfer && board_src) ? board_src
						 : (transfer ? CIU_CLK(2u) : CIU_CLK(5u));
	sd_poll(&HOST(H_CLKST), 1u, 1u, RETRIES);
	HOST(H_CLKEN) = 0u;
	if (!transfer)
		HOST(H_DIV) = 0u;
	HOST(H_DIV) = (transfer && board_div) ? board_div
					      : (transfer ? CARD_CLK(5u, 4u, 8u)
							  : CARD_CLK(126u, 125u, 250u));
	HOST(H_CLKEN) = 1u;
	HOST(H_CMD) = UPDATE_CLK;
	sd_poll(&HOST(H_CMD), START_CMD, 0u, RETRIES);
}

static u32 identify_sd(u32 base)
{
	u32 left = CARD_INIT_MS, rca;

	sd_issue(base, SEND_INIT, RETRIES);
	HOST(H_ARG) = 0x1aau;
	sd_issue(base, R1_CMD | 8u, RETRIES);
	do {
		HOST(H_ARG) = 0u;
		if (sd_issue(base, R1_CMD | 55u, LONG_RETRIES) < 0)
			break;
		HOST(H_ARG) = 0x41ff8000u;
		if (sd_issue(base, SHORT_RESP | 41u, LONG_RETRIES) < 0)
			break;
		if (HOST(H_RESP) & OCR_READY)
			break;
		delay_units(1000u);
		left--;
	} while (left);
	sd_issue(base, R2_CMD | 2u, RETRIES);
	HOST(H_ARG) = 0u;
	sd_issue(base, R1_CMD | 3u, RETRIES);
	rca = HOST(H_RESP) & RCA_MASK;
	HOST(H_ARG) = (HOST(H_ARG) & ~RCA_MASK) | rca;
	sd_issue(base, R1_CMD | 7u, RETRIES);
	return rca;
}

static void identify_emmc(u32 base)
{
	u32 left = CARD_INIT_MS;

	delay_units(1500u);
	sd_issue(base, SEND_INIT, RETRIES);
	do {
		HOST(H_ARG) = 0x40ff8080u;
		if (sd_issue(base, SHORT_RESP | 1u, LONG_RETRIES) < 0)
			break;
		if (HOST(H_RESP) & OCR_READY)
			break;
		delay_units(1000u);
		left--;
	} while (left);
	HOST(H_ARG) = 0u;
	sd_issue(base, R2_CMD | 2u, RETRIES);
	HOST(H_ARG) = 1u << 16;
	sd_issue(base, R1_CMD | 3u, RETRIES);
	HOST(H_ARG) = 1u << 16;
	sd_issue(base, R2_CMD | 9u, RETRIES);
	HOST(H_ARG) = 1u << 16;
	sd_issue(base, R1_CMD | 7u, RETRIES);
}

static void program_iacc_reader(u32 port)
{
	u32 bus = 0x28000000u + port;

	REG(IACC_BASE) = 0u;
	REG(IACC_BASE + 4u) = 5u;
	REG(IACC_BASE + 0x100u) = 1u;
	REG(IACC_BASE + 8u) = 2u;
	REG(IACC_BASE + 12u) = port ? 0x20u : 0x10u;
	REG(IACC_BASE + 0x300u) = 0x8000002cu;
	REG(IACC_BASE + 0x304u) = 0u;
	REG(IACC_BASE + 0x308u) = 512u;
	if (port) {
		REG(IACC_BASE + 0x30cu) = 0u;
		REG(IACC_BASE + 0x310u) = 0x10a0u;
		REG(IACC_BASE + 0x314u) = 0u;
		REG(IACC_BASE + 0x318u) = 0u;
		REG(IACC_BASE + 0x31cu) = 0u;
	}
	REG(IACC_BASE + 0x200u) = ~0u;
	REG(IACC_BASE + 0x204u) = 0u;
	REG(IACC_BASE + 0x208u) = 0x31000000u;
	REG(IACC_BASE + 0x210u) = ~0u;
	REG(IACC_BASE + 0x214u) = 0u;
	REG(IACC_BASE + 0x218u) = 0x31000000u;
	REG(IACC_BASE + 0x220u) = ~0u;
	REG(IACC_BASE + 0x224u) = bus + H_ARG;
	REG(IACC_BASE + 0x228u) = 0x2100000fu;
	REG(IACC_BASE + 0x230u) = SEND_CMD | DATA_EXP | R1_CMD | 17u;
	REG(IACC_BASE + 0x234u) = bus + H_CMD;
	REG(IACC_BASE + 0x238u) = 0x2000000fu;
	REG(IACC_BASE + 0x240u) = 0u;
	REG(IACC_BASE + 0x244u) = port;
	REG(IACC_BASE + 0x248u) = 0x32000000u;
	REG(IACC_BASE + 0x250u) = ~0u;
	REG(IACC_BASE + 0x254u) = bus + H_RINT;
	REG(IACC_BASE + 0x258u) = 0x2000000fu;
}

static void sd_reinit(u32 mode)
{
	u32 port = (mode & 1u) << 12;
	u32 base = 0xc0000000u + port;
	u32 reset, rca = 0u;

	SELECT_WIN = STORAGE_PAGE;
	reset = SD_RESET;
	SD_RESET = reset & ~3u;
	delay_units(100000u);
	SD_RESET = reset | 3u;
	HOST(H_RINT) = 0xffffeu;
	HOST(H_IDSTS) = ~0u;
	HOST(H_CTRL) |= 4u;
	sd_poll(&HOST(H_CTRL), 4u, 0u, LONG_RETRIES);
	HOST(H_CTRL) |= 1u;
	HOST(H_CTRL) = 0u;
	sd_poll(&HOST(H_CTRL), 1u, 0u, RETRIES);
	SD_CLOCKS = 7u;
	HOST(H_PWR) = 0u;
	delay_units(100000u);
	HOST(H_PWR) = 1u;
	HOST(H_BMOD) = 0x80u;
	HOST(H_CTRL) = 0x02000010u;
	HOST(H_FIFOTH) = 0x607f0080u;
	HOST(H_TMOUT) = ~0u;
	sd_set_clock(base, 0);

	if (mode <= 5u)
		rca = identify_sd(base);
	else
		identify_emmc(base);

	sd_set_clock(base, 1);
	HOST(H_WIDTH) = 1u;
	if (mode <= 5u) {
		HOST(H_ARG) = (HOST(H_ARG) & ~RCA_MASK) | rca;
		sd_issue(base, R1_CMD | 55u, RETRIES);
		HOST(H_ARG) = 2u;
		sd_issue(base, R1_CMD | 6u, RETRIES);
	} else {
		HOST(H_ARG) = (3u << 24) | (183u << 16) | (1u << 8);
		sd_issue(base, R1_CMD | 6u, RETRIES);
		sd_poll(&HOST(H_STATUS), DATA_BUSY, 0u, RETRIES);
	}
	HOST(H_ARG) = 512u;
	sd_issue(base, R1_CMD | 16u, RETRIES);
	HOST(H_BYTCNT) = 8u;
	HOST(H_DBADDRL) = DMA_TABLE;
	HOST(H_DBADDRH) = 0u;
	HOST(H_BLKSZ) = 512u;
	program_iacc_reader(port);
}

void restore_boot_mode(void)
{
	u32 mode = get_boot_mode();

	if (mode < 4u || mode > 7u)
		return;
	sd_reinit(mode);
	REG(SE_CODE_WIN_BASE) = 0x2007u;
	REG(SE_SYS_BASE + 0x58u) = 8u;
}
