// SPDX-License-Identifier: GPL-2.0-only
/* PE2204 SCP early clock and QSPI setup, executed from flash before SRAM relocation. */
#include "scp.h"

#define QSPI_READ_CFG		(0x28008000ULL + 4)
#define QSPI_READ_D_BUFFER	BIT(3)
#define SCP_IO_WINDOW		1u
#define BOOT_STRAP_REG		(SE_EFUSE_BASE + 0x30u)
#define UPDATE_REQUEST		BIT(1)
#define UPDATE_READY_MASK	0x7ffu
#define GATE_REG		(SE_SYS_BASE + 0x120u)
#define PULSE_REG		(SE_PWR_BASE + 0x74u)
#define SYS_LATCH_REG		(SE_PWR_BASE + 0x24u)

struct clock_regs {
	u32 config;
	u32 bypass;
};

struct update_regs {
	u32 control;
	u32 reserved;
	u32 status;
};

struct boot_regs {
	u32 reserved[7];
	u32 mode : 1;
	u32 reserved_mode : 31;
};

#define CLOCK	((volatile struct clock_regs *)SE_PLL_BASE)
#define UPDATE	((volatile struct update_regs *)(SE_PLL_BASE + 0x210u))
#define BOOT	((volatile struct boot_regs *)(SE_EFUSE_BASE + 0x48u))

/*
 * Gate the clock-update control latch via 0x40100024 before toggling bit 0
 * of UPDATE->control. Keep the three stores back-to-back in .latch.
 */
static __attribute__((noinline, section(".latch"))) void latch_control(u32 enabled)
{
	volatile u32 *sys_latch = (volatile u32 *)SYS_LATCH_REG;
	u32 next = UPDATE->control & ~1u;
	u32 set = 1u;
	u32 clear = 0u;

	if (enabled)
		next |= 1u;
	__asm__ volatile("" : "+r"(next), "+r"(set), "+r"(clear) :: "memory");
	*sys_latch = set;
	UPDATE->control = next;
	*sys_latch = clear;
}

static void pulse_control(void)
{
	mmio_write_32(GATE_REG, 0);
	mmio_write_32(PULSE_REG, 10);
	mmio_write_32(PULSE_REG, 2);
	mmio_write_32(GATE_REG, 1);
}

void scp_early(void)
{
	u32 retries = 65535;
	u32 saved = mmio_read_32(GATE_REG);
	u32 value;

	mmio_write_32(GATE_REG, 0);
	value = window_read(SCP_IO_WINDOW, QSPI_READ_CFG);
	window_write(SCP_IO_WINDOW, QSPI_READ_CFG, value | QSPI_READ_D_BUFFER);
	window_write(SCP_IO_WINDOW, 0x28007140ULL, 0xf0a01);

	latch_control(1);
	UPDATE->control |= UPDATE_REQUEST;
	CLOCK->bypass &= ~1u;
	if (mmio_read_32(BOOT_STRAP_REG) && !BOOT->mode)
		CLOCK->config = 0x81802;
	else
		CLOCK->config = 0x40c02;
	UPDATE->control &= ~UPDATE_REQUEST;
	while ((UPDATE->status & UPDATE_READY_MASK) != UPDATE_READY_MASK && retries)
		retries--;
	CLOCK->bypass &= ~2u;
	latch_control(0);
	mmio_write_32(GATE_REG, saved);
	pulse_control();
}
