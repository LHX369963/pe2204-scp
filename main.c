// SPDX-License-Identifier: GPL-2.0-only
/* Bare-metal PE2204 RV32 SCP main loop, IRQs, timers, console, and AP release. */
#include "scp.h"

#define SE_CLOCK		7u
#define TICK_IRQ		18u
#define IRQ_ENABLE		REG(SE_INTC_BASE)
#define IRQ_ACK			REG(SE_INTC_BASE + 0x0cu)
#define REPORT(off)		REG(SE_SCMI_SHMEM_BASE + 0x1800u + (off))
#define RECOVERY_SLOT		REG(SE_BOOT_SRAM_BASE + 0xf004u)
#define SLOT_MIB(id)		(*(volatile u8 *)(SE_EFUSE_BASE + 0x58u + (id)))
#define TIMEOUT_VAL		1000u

struct irq_entry {
	void (*handler)(void *);
	void *arg;
};

struct counter_regs {
	u32 control;
	u32 reload;
	u32 current;
	u32 reserved;
};

struct uart_regs {
	u32 data;
	u32 reserved[5];
	u32 flags;
	u32 reserved2[2];
	u32 integer;
	u32 fractional;
	u32 line;
	u32 control;
	u32 fifo;
	u32 interrupts;
};

#define TIMERS	((volatile struct counter_regs *)SE_TIMER_BASE)
#define CONSOLE	((volatile struct uart_regs *)SE_UART_BASE)
#define BAUD	115200u

/* PL011 UART flag / control bits */
#define UART_FR_TXFF		BIT(5)
#define UART_LCR_8N1_FIFO	0x70u
#define UART_IMSC_RXIM		BIT(4)
#define UART_CR_ENABLE		(BIT(9) | BIT(8) | BIT(0))

/* 5.0 s WS0 / 10.0 s WS1 at 300 MHz TIMERS[2] clock */
#define WDT0_WOR_5S		0x59682f00u

static volatile struct irq_entry irq_vectors[32];
static volatile u32 tick_count;
static volatile u8 thermal_due;
static u32 se_mhz = 50u;

/* Minimal string/memory utilities (no libc dependency) */
void *memcpy(void *dst, const void *src, size_t n)
{
	u8 *d = dst;
	const u8 *s = src;

	while (n--)
		*d++ = *s++;
	return dst;
}

void *memset(void *dst, int c, size_t n)
{
	u8 *d = dst;

	while (n--)
		*d++ = (u8)c;
	return dst;
}

char *scp_strncpy(char *dst, const char *src, u32 n)
{
	u32 i = 0;

	for (; i < n && src[i]; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}

/* PL011 management UART console */
static void console_putc(u8 ch)
{
	if (ch == '\n') {
		while (CONSOLE->flags & UART_FR_TXFF)
			;
		CONSOLE->data = '\r';
	}
	while (CONSOLE->flags & UART_FR_TXFF)
		;
	CONSOLE->data = ch;
}

void console_puts(const char *s)
{
	while (*s)
		console_putc((u8)*s++);
}

void console_hex(u32 val)
{
	static const char hex[] = "0123456789abcdef";

	for (int shift = 28; shift >= 0; shift -= 4)
		console_putc((u8)hex[(val >> shift) & 0xfu]);
}

static void console_init(void)
{
	u32 khz, hz, integer;

	CONSOLE->control &= ~1u;
	read_clock_rate(SE_CLOCK, &khz);
	hz = khz * 1000u;
	integer = hz / (16u * BAUD);
	CONSOLE->integer = integer;
	CONSOLE->fractional = (4u * (hz % (16u * BAUD)) + BAUD / 2u) / BAUD;
	CONSOLE->line = UART_LCR_8N1_FIFO;
	CONSOLE->interrupts = UART_IMSC_RXIM;
	CONSOLE->control = UART_CR_ENABLE;
}

static void se_wdt0_ws0_isr(void *arg UNUSED)
{
	/* Clear WS0 and restore 5.0 s timeout before WS1 so TF-card reboot completes cleanly. */
	REG(SE_WDT0_CTRL + SBSA_WDT_WOR_OFF) = WDT0_WOR_5S;
	REG(SE_WDT0_BASE + SBSA_WDT_WRR_OFF) = 0u;
	console_puts("[SCP-BARE] SE_WDT0 WS0 -> system_reset()\n");
	system_reset(128u);
}

static void se_wdt_start(void)
{
	/* TIMERS[2] clocks SE_WDT0 sys_cnt (~300 MHz); fed every 100 ms in main loop. */
	TIMERS[2].control |= 1u;
	REG(SE_WDT0_CTRL + SBSA_WDT_WOR_OFF) = WDT0_WOR_5S;
	REG(SE_WDT0_CTRL + SBSA_WDT_WCS_OFF) = 1u;
	irq_register(SE_WDT0_WS0_IRQ, se_wdt0_ws0_isr, NULL);
	irq_enable(SE_WDT0_WS0_IRQ);
}

static void se_wdt_feed(void)
{
	REG(SE_WDT0_BASE + SBSA_WDT_WRR_OFF) = 0u;
}

/* Local hardware timers */
static void start_counter(u32 reload, u32 id)
{
	TIMERS[id].control &= ~1u;
	TIMERS[id].reload = reload;
	TIMERS[id].current = reload;
	TIMERS[id].control |= 1u;
}

void se_clock_refresh_mhz(void)
{
	u32 khz = 0u;

	if (read_clock_rate(SE_CLOCK, &khz) == 0 && khz >= 1000u)
		se_mhz = khz / 1000u;
}

void delay_units(u32 us)
{
	u32 reload = TIMERS[1].reload;
	u32 mhz = se_mhz;
	u32 max_us = (~reload - mhz) / mhz;

	while (us > 0u) {
		u32 chunk = us > max_us ? max_us : us;
		u32 ticks = chunk * mhz;
		u32 start = TIMERS[1].current;
		u32 target = start + ticks;
		u32 now;

		if (target < start) {
			target += reload + 1u;
			do {
				now = TIMERS[1].current;
			} while (now < target || now >= start);
		} else {
			do {
				now = TIMERS[1].current;
			} while (now < target && now >= start);
		}
		us -= chunk;
	}
}

u32 get_tick_count(void)
{
	return tick_count;
}

/* Interrupt controller */
static void unused_irq(void *arg UNUSED)
{
}

static void init_irqs(void)
{
	__asm__ volatile("csrc mie, %0" : : "r"(BIT(11) | BIT(7)) : "memory");
	for (u32 i = 0; i < 32u; i++) {
		irq_vectors[i].handler = unused_irq;
		irq_vectors[i].arg = NULL;
	}
	IRQ_ENABLE = 0;
	REG(SE_SYS_BASE + 0x18u) = 0;
	IRQ_ACK = 255u;
}

void irq_register(u32 irq, void (*handler)(void *), void *arg)
{
	u32 flags;

	if (irq >= 32u)
		return;
	flags = irq_save();
	IRQ_ACK |= BIT(irq);
	irq_vectors[irq].handler = handler;
	irq_vectors[irq].arg = arg;
	irq_restore(flags);
}

void irq_enable(u32 irq)
{
	u32 flags = irq_save();

	IRQ_ENABLE |= BIT(irq);
	irq_restore(flags);
}

void irq_disable(u32 irq)
{
	u32 flags = irq_save();

	IRQ_ENABLE &= ~BIT(irq);
	irq_restore(flags);
}

void irq_ack(u32 irq)
{
	IRQ_ACK |= BIT(irq);
}

void scp_irq_handler(u32 irq)
{
	if (irq == TICK_IRQ) {
		IRQ_ACK |= BIT(TICK_IRQ);
		tick_count++;
		if ((tick_count & 7u) == 0u)
			thermal_due = 1;
		return;
	}
	if (irq >= 32u)
		return;
	if (irq_vectors[irq].handler == unused_irq) {
		IRQ_ENABLE &= ~BIT(irq);
		IRQ_ACK |= BIT(irq);
		IRQ_ACK |= BIT(irq);
		return;
	}
	IRQ_ACK |= BIT(irq);
	if (irq_vectors[irq].handler)
		irq_vectors[irq].handler(irq_vectors[irq].arg);
	/* Hardware requires two trailing acknowledge writes. */
	IRQ_ACK |= BIT(irq);
	IRQ_ACK |= BIT(irq);
}

u32 scp_exception_handler(u32 cause, u32 epc)
{
	console_puts("SCP TRAP mcause=0x");
	console_hex(cause);
	console_puts(" mepc=0x");
	console_hex(epc);
	console_puts("\n");
	for (;;)
		__asm__ volatile("wfi" ::: "memory");
}

/* Per-bank timeout restoration (resume_system) */
static void restore_pad_bank(u32 enables, u32 limits)
{
	for (u32 i = 0; i < 26u; i++)
		window_write(1, limits + i * 4u, TIMEOUT_VAL);
	window_write(1, enables, 0xfu);
	window_write(1, enables + 4u, 0x3fu);
	window_write(1, enables + 8u, 0x1fu);
	window_write(1, enables + 12u, 0x1ffu);
}

static void restore_four_channels(u32 base)
{
	for (u32 i = 0; i < 4u; i++) {
		window_write(1, base + 8u * i, TIMEOUT_VAL);
		window_write(1, base + 8u * i + 4u, 1u);
	}
}

static void restore_local_bank(volatile u32 *enable, volatile u32 *regs)
{
	*enable = 0x1ffu;
	regs[4] = TIMEOUT_VAL;
	regs[5] = TIMEOUT_VAL;
	regs[3] = 3u;
	regs[0] |= 0x1ffu;
	regs[2] = TIMEOUT_VAL;
	regs[1] = 1u;
}

void resume_system(void)
{
	static const u32 channels[4] = {
		0x2807e1b0u, 0x2807e1c0u, 0x2807e1d0u, 0x2807e1e0u,
	};

	restore_pad_bank(0x32b39008u, 0x32b39020u);
	restore_four_channels(0x31a42080u);
	restore_local_bank((volatile u32 *)0x4090005cu, (volatile u32 *)0x40900100u);
	REG(0x40000834u) = 31u;

	for (u32 i = 0; i < 4u; i++) {
		window_write(1, channels[i] + 4u, TIMEOUT_VAL);
		window_write(1, channels[i], 1u);
	}
	for (u32 i = 0; i < 4u; i++) {
		window_write(1, 0x2807e1f4u + 8u * i, TIMEOUT_VAL);
		window_write(1, 0x2807e1f0u + 8u * i, 1u);
	}
	if (!(REG(0x40600014u) & 4u))
		window_write(1, 0x280022f0u, 0x1fffu);
	if (!(REG(0x40600014u) & 32u)) {
		window_write(1, 0x2805201cu, 255u);
		window_write(1, 0x28052018u, 1u);
	}
	window_write(1, 0x28008834u, 31u);
	set_sensor_control();
}

/* Early SoC configuration and AP bring-up */
static void setup_board_block(void)
{
	REG(0x40d03544u) = 0x7f0000b0u;
	REG(0x40d03584u) = 0x7f0000b0u;
	REG(0x40d03540u) = 0x7f000070u;
	REG(0x40d03580u) = 0x7f000070u;
	REG(0x40d0338cu) = 0x4444u;
	REG(0x40d03390u) = 0x4000u;
	REG(0x40d03718u) |= 0x0f000000u;
	REG(0x40d03708u) |= 3u;
	REG(0x40d03380u) |= 1u;
	for (u32 i = 0; i < 8u; i++)
		REG(0x40d03620u + 4u * i) = REG(0x40600090u + 4u * i);
	REG(0x40d0361cu) = 16u;
}

static void publish_configuration(void)
{
	REG(0x40600914u) = 0x23832u;
	REG(0x40600910u) = 0x23832u;
	for (u32 i = 0; i < 22u; i++)
		REPORT(0x14u + 4u * i) = REG(0x40600014u + 4u * i);
}

u32 get_boot_mode(void)
{
	return REG(SE_BOOT_SRAM_BASE) & 7u;
}

static void start_application_cpus(void)
{
	u32 slot, slot_off = 0, mpidr;

	window_write(1, 0x28007140u, 0xf0a01u);
	window_write(1, 0x33004000u, 2u);
	for (u32 i = 0; i < 3u; i++)
		window_write(1, 0x33005000u + (i << 12), 3u);
	window_write(1, 0x30000020u, 0u);
	window_write(1, 0x30008020u, 0u);
	window_write(1, 0x30000044u, 0x80001000u);
	window_write(1, 0x30008044u, 0x80001000u);

	REG(0x40900260u) = 0x08028000u;
	REG(0x40900264u) = 0x01400000u;
	REG(0x40900268u) = 0x08028000u;
	REG(0x4090026cu) = 0x01400000u;
	REG(0x4090022cu) = 0x02801200u;
	REG(0x40900238u) &= ~0x30u;
	REG(0x4090023cu) &= ~0x40u;
	REG(0x40900240u) &= ~0x40u;
	REG(0x401000f4u) = 1u;
	setup_board_block();

	slot = RECOVERY_SLOT;
	if (slot <= 3u) {
		slot_off = (u32)SLOT_MIB(slot) << 20;
		set_cpu_entry(0x38040000u + slot_off);
	}
	resume_system();
	publish_configuration();
	REPORT(4u) = 1u;
	mpidr = window_read(1, 0x380f401cu + slot_off);
	poweron_only_one_core(mpidr);
	release_cpu(mpidr);
	REPORT(0x6cu) = 0x37302e31u; /* "1.07" */
}

static void start_tick(void)
{
	u32 khz;

	read_clock_rate(SE_CLOCK, &khz);
	start_counter(khz * 1000u / 80u, 0);
	irq_ack(TICK_IRQ);
	irq_enable(TICK_IRQ);
}

void scp_main(void)
{
	start_counter(100u, 1u);
	se_clock_refresh_mhz();
	REG(SE_WDT0_CTRL + SBSA_WDT_WCS_OFF) = 0u;
	REG(SE_WDT1_CTRL + SBSA_WDT_WCS_OFF) = 0u;
	REG(SE_BOOT_SRAM_BASE + 4u) = 0u;
	init_irqs();
	console_init();
	console_puts("\n[SCP-BARE] PE2204 bare-metal RV32 SCP ready\n");
	thermal_init();
	clock_init();
	power_init();
	init_reset_irqs();
	REPORT(12u) = REG(SE_BOOT_SRAM_BASE);
	mhu_init();
	__asm__ volatile("csrw mtvec, %0" : : "r"((u32)scp_vectors) : "memory");
	start_application_cpus();

	REG(SE_BOOT_SRAM_BASE + 0x200u) = 36u;
	start_tick();
	se_wdt_start();
	enable_interrupts();
	REPORT(8u) = 0xabcdefu;
	console_puts("[SCP-BARE] AP released, SCMI+WDT0 online\n");

	for (;;) {
		scmi_poll();
		power_poll();
		dc_rearm();
		if (thermal_due) {
			thermal_due = 0;
			se_wdt_feed();
			thermal_tick();
		}
		reset_key_poll();

		disable_interrupts();
		if (!scmi_has_pending() && !power_has_pending() &&
		    !dc_has_pending() && !thermal_due)
			__asm__ volatile("wfi" ::: "memory");
		enable_interrupts();
	}
}
