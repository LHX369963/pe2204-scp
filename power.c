// SPDX-License-Identifier: GPL-2.0-only
/* PE2204 power domains, core WFI/wake events, peripheral isolation, and GPIO. */
#include "scp.h"

#define CONTROL_BASE	SE_PWR_BASE
#define POWER_CONTROL	(SE_PWR_BASE + 0x400u)
#define CLUSTER_GATE	REG(SE_SYS_BASE + 0x270u)
#define BUSY		REG(SE_PWR_BASE + 0x550u)
#define SLEEP_MODE	REG(SE_SCMI_SHMEM_BASE + 0x1800u)
#define WAKE_STATUS	REG(SE_SCMI_SHMEM_BASE + 0x1804u)
#define WAKE_GPIO	BIT(6)
#define WAKE_SHARED	0xbcu
#define LSD_BASE	0x2807e000u

enum { RUNNING = 0u, POWER_DOWN = 2u, EVENT_SHIFT = 5u };
enum { SWITCH_OFF, SWITCH_ON, CHECK_OFF };

struct power_domain {
	u32 id;
	u32 isolation;
	u32 control;
	u32 mask;
	u32 shared;
	int (*special)(u32, u32);
};

struct core_info {
	const struct power_domain *domain;
	u32 on_irq;
	u32 off_irq;
	u32 id;
};

static int special_power(u32 request, u32 action);
static void gpio14_init(void);
static void gpio14_set(u32 high);

#define BANK(id, off, mask, shared, fn) \
	{ (id), SE_PWR_BASE + 0x500u + (off), POWER_CONTROL + (off), (mask), (shared), (fn) }

static const struct power_domain power_domains[11] = {
	BANK(0u,  0u,   1u, 1u, NULL),
	BANK(1u,  0u,   2u, 2u, NULL),
	BANK(2u,  0u,  28u, 4u, NULL),
	BANK(3u,  4u, 255u, 1u, NULL),
	BANK(4u,  8u,  31u, 1u, NULL),
	BANK(5u, 12u,  63u, 1u, NULL),
	BANK(6u, 16u,   3u, 1u, NULL),
	BANK(7u, 16u,   4u, 4u, NULL),
	BANK(8u, 16u,   8u, 8u, NULL),
	BANK(9u, 16u,  48u, 1u, special_power),
	BANK(10u, 20u,  2u, 2u, NULL),
};

static const struct core_info cores[5] = {
	{ &power_domains[0],  8u, 3u, 0u },
	{ &power_domains[1],  9u, 4u, 1u },
	{ &power_domains[2], 10u, 5u, 2u },
	{ &power_domains[2], 11u, 6u, 3u },
	{ &power_domains[2],  0u, 7u, 4u },
};

static const u32 busy_bits[4] = { BIT(3), BIT(7), BIT(13), BIT(14) };
static const u32 mpidrs[4] = { 0u, 0x100u, 0x200u, 0x201u };

static volatile u32 core_states[5];
static volatile u32 pending_power_events;

static u32 core_mask(u32 id)
{
	return id == 2u ? 2u : id == 3u ? 4u : 1u;
}

static void set_cluster(u32 cluster, u32 mode)
{
	window_write(1u, 0x33005000u + cluster * 4096u, mode);
}

static void peripheral_gate(const struct power_domain *d, u32 mask, int enable)
{
	volatile u32 *gate;

	if (d->control == POWER_CONTROL + 8u && (mask & 30u)) {
		gate = (volatile u32 *)0x40100038u;
		mask = (mask & 30u) >> 1;
	} else if (d->control == POWER_CONTROL + 12u && (mask & 48u)) {
		gate = (volatile u32 *)0x40100040u;
		mask = (mask & 48u) >> 4;
	} else {
		return;
	}
	if (enable)
		*gate |= mask;
	else
		*gate &= ~mask;
}

static void disable_clusters(u32 addr, u32 mask)
{
	if (addr != POWER_CONTROL)
		return;
	if (mask & 1u)
		set_cluster(0u, 0u);
	if (mask & 2u)
		set_cluster(1u, 0u);
	if (((~REG(addr) | mask) & 28u) == 28u)
		set_cluster(2u, 0u);
}

static void ungate_clusters(u32 addr, u32 mask)
{
	if (addr != POWER_CONTROL)
		return;
	if (mask & 1u)
		CLUSTER_GATE &= ~1u;
	if (mask & 2u)
		CLUSTER_GATE &= ~2u;
	if (mask & 24u)
		CLUSTER_GATE &= ~4u;
}

static void enable_clusters(u32 addr, u32 mask)
{
	if (addr != POWER_CONTROL)
		return;
	if (mask & 1u)
		set_cluster(0u, 3u);
	if (mask & 2u)
		set_cluster(1u, 3u);
	if (mask & 28u)
		set_cluster(2u, 3u);
}

static int switch_off(const struct power_domain *d, u32 request)
{
	u32 mask = (request << lowest_set_bit(d->mask)) & d->mask;
	u32 left = 255u;

	if (!mask)
		return 0;
	if (d->id <= 2u && (((REG(d->control) & ~mask) & d->mask) == (d->shared & d->mask)))
		mask |= d->shared;
	peripheral_gate(d, mask, 1);
	disable_clusters(d->control, mask);
	REG(d->isolation) |= mask;
	delay_units(20u);
	REG(d->control) &= ~mask;
	while ((REG(d->control) & (mask << 16)) && left) {
		left--;
		delay_units(2u);
	}
	return left ? 0 : -1;
}

static int ocn_check(u32 request)
{
	if (request & ~7u)
		return -1;
	if (request & 4u) {
		for (u32 i = 0; i < 11u; i++)
			if (i != 9u && read_power_domain(i))
				return -1;
	}
	return 0;
}

static int special_power(u32 request, u32 action)
{
	if (action == CHECK_OFF)
		return ocn_check(request);
	if (action == SWITCH_OFF) {
		if (ocn_check(request))
			return -1;
		request &= 3u;
		if (request & 1u)
			window_write(1u, 0x33004000u, 0u);
		return request ? switch_off(&power_domains[9], request) : 0;
	}
	return SCMI_NOT_SUPPORTED;
}

static int check_off(const struct power_domain *d, u32 request)
{
	u32 mask;

	if (d->special)
		return d->special(request, CHECK_OFF);
	mask = request << lowest_set_bit(d->mask);
	if ((mask & d->shared) && (REG(d->control) & ~mask & d->mask))
		return -1;
	return (mask & ~d->mask) ? -1 : 0;
}

static int poweroff(const struct power_domain *d, u32 request)
{
	if (!request)
		return 0;
	if (d->special)
		return d->special(request, SWITCH_OFF);
	if (check_off(d, request) < 0)
		return -1;
	return switch_off(d, request);
}

static u32 cluster_resets(u32 mask)
{
	return (mask & 4u) ? 7u : ((mask >> 3) & 3u);
}

static int poweron(const struct power_domain *d, u32 request)
{
	u32 mask, resets, left = 255u;

	if (!request)
		return 0;
	if (d->special)
		return d->special(request, SWITCH_ON);
	mask = request << lowest_set_bit(d->mask);
	if (mask & ~d->mask)
		return -1;
	if (!mask)
		return 0;
	if (!(REG(d->control) & d->shared))
		mask |= d->shared;
	resets = (REG(d->control) & d->shared) ? mask : (mask | d->mask);
	REG(d->control) |= mask;
	delay_units(100u);
	while ((REG(d->control) & (mask << 16)) != (mask << 16) && left) {
		left--;
		delay_units(2u);
	}
	peripheral_gate(d, mask, 0);
	reset_clear(d->id, d == &power_domains[2] ? cluster_resets(resets) : ~0u);
	ungate_clusters(d->control, mask);
	delay_units(2u);
	REG(d->isolation) &= ~mask;
	delay_units(2u);
	reset_set(d->id, d == &power_domains[2] ? cluster_resets(resets) : ~0u);
	enable_clusters(d->control, mask);
	return left ? 0 : -1;
}

/* ==================== Core WFI / Wake Event State Machine ==================== */
static int wait_core_idle(u32 id)
{
	u32 bits;

	if (id < 4u)
		bits = busy_bits[id];
	else if (id == 4u)
		bits = busy_bits[2] | busy_bits[3];
	else
		return -1;
	for (u32 left = 255u; left > 0u; left--) {
		if (!(BUSY & bits))
			return 0;
		delay_units(10u);
	}
	return -1;
}

static int can_gate_cluster(u32 id)
{
	if (id < 2u)
		return 0;
	if (id == 2u && !(REG(POWER_CONTROL) & BIT(4)))
		return 0;
	if (id == 3u && !(REG(POWER_CONTROL) & BIT(3)))
		return 0;
	if (id == 4u && !(REG(POWER_CONTROL) & BIT(3)) && !(REG(POWER_CONTROL) & BIT(4)))
		return 0;
	return -1;
}

static void poweroff_event(const struct core_info *c)
{
	u32 id = c->id;
	u32 cluster = id < 2u ? id : 2u;

	core_states[id] = POWER_DOWN;
	if (wait_core_idle(id))
		return;
	if (!can_gate_cluster(id)) {
		CLUSTER_GATE |= BIT(cluster);
		set_cluster(cluster, 0u);
	}
	poweroff(c->domain, core_mask(id));
	if (c->on_irq) {
		irq_ack(c->on_irq);
		irq_enable(c->on_irq);
	}
}

static void poweron_event(const struct core_info *c)
{
	u32 id = c->id;

	irq_disable(c->on_irq);
	irq_ack(c->on_irq);
	if (core_states[id] != POWER_DOWN)
		return;
	core_states[id] = RUNNING;
	WAKE_STATUS = 2u;
	poweron(c->domain, core_mask(id));
	set_cluster(id < 2u ? id : 2u, 3u);
}

static void poweroff_irq(void *arg)
{
	const struct core_info *c = arg;

	irq_disable(c->off_irq);
	irq_ack(c->off_irq);
	if (core_states[c->id] != RUNNING)
		return;
	core_states[c->id] = POWER_DOWN;
	pending_power_events |= BIT(c->id);
}

static void poweron_irq(void *arg)
{
	const struct core_info *c = arg;

	irq_disable(c->on_irq);
	irq_ack(c->on_irq);
	pending_power_events |= BIT(EVENT_SHIFT + c->id);
}

int power_has_pending(void)
{
	return (pending_power_events & 0x1ffu) != 0u;
}

void power_poll(void)
{
	u32 events, flags;

	if (!pending_power_events)
		return;
	flags = irq_save();
	events = pending_power_events & 0x1ffu;
	pending_power_events &= ~0x1ffu;
	irq_restore(flags);

	for (u32 id = 0; id < 5u; id++)
		if (events & BIT(id))
			poweroff_event(&cores[id]);
	for (u32 id = 0; id < 4u; id++)
		if (events & BIT(id + EVENT_SHIFT))
			poweron_event(&cores[id]);
}

void power_reset_state(u32 boot_mpidr)
{
	u32 flags = irq_save();

	pending_power_events = 0u;
	for (u32 i = 0; i < 4u; i++)
		core_states[i] = (mpidrs[i] == boot_mpidr) ? RUNNING : POWER_DOWN;
	core_states[4] = (core_states[2] && core_states[3]) ? POWER_DOWN : RUNNING;
	for (u32 i = 0; i < 5u; i++) {
		const struct core_info *c = &cores[i];

		if (c->on_irq)
			irq_disable(c->on_irq);
		irq_disable(c->off_irq);
	}
	irq_restore(flags);
}

void power_init(void)
{
	for (u32 i = 0; i < 5u; i++) {
		const struct core_info *c = &cores[i];

		if (c->on_irq) {
			irq_register(c->on_irq, poweron_irq, (void *)c);
			irq_disable(c->on_irq);
		}
		irq_register(c->off_irq, poweroff_irq, (void *)c);
		irq_disable(c->off_irq);
	}
	*(volatile u16 *)(SE_PWR_BASE + 0x560u) |= 1u;
	SLEEP_MODE = 0u;
	gpio14_init();
}

u32 read_power_domain(u32 id)
{
	const struct power_domain *d = &power_domains[id];
	u32 powered = REG(d->control) & d->shared;
	u32 members = REG(d->control) & d->mask;

	return powered ? (members >> lowest_set_bit(d->mask)) : 0u;
}

static int wfi_enable_ch(u32 cluster, u32 mask)
{
	u32 irq;

	if (!mask || (mask & (mask - 1u)) || cluster > 2u)
		return -1;
	if (cluster < 2u)
		irq = 3u + cluster;
	else if (mask == 1u)
		irq = 7u;
	else if (mask == 2u)
		irq = 5u;
	else if (mask == 4u)
		irq = 6u;
	else
		return -1;
	irq_ack(irq);
	irq_enable(irq);
	return 0;
}

int request_poweroff(u32 id, u32 request)
{
	return id < 3u ? wfi_enable_ch(id, request) : poweroff(&power_domains[id], request);
}

int request_poweron(u32 id, u32 request)
{
	if (!request)
		return 0;
	if (id < 3u) {
		u32 bits = (id == 2u) ? ((request & 6u) << 6)
				      : ((request & 1u) ? BIT(EVENT_SHIFT + id) : 0u);
		u32 flags;

		if (!bits)
			return 0;
		flags = irq_save();
		pending_power_events |= bits;
		irq_restore(flags);
		return 0;
	}
	if (id == 6u && !(request & ~2u))
		return -1;
	return poweron(&power_domains[id], request);
}

int check_poweroff(u32 id, u32 request)
{
	return check_off(&power_domains[id], request);
}

int pack_power_states(u32 *result)
{
	u32 value = 0u;

	core_states[4] = (core_states[3] && core_states[2]) ? POWER_DOWN : RUNNING;
	for (u32 i = 5u; i; i--)
		value = (value << 2) | core_states[i - 1u];
	*result = value;
	return 0;
}

int set_power_state(u32 id, u32 state)
{
	if (id >= 5u || (state != RUNNING && state != POWER_DOWN))
		return -1;
	core_states[id] = state;
	return 0;
}

void poweron_only_one_core(u32 mpidr)
{
	for (u32 i = 0; i < 4u; i++) {
		if (mpidr != mpidrs[i]) {
			poweroff_event(&cores[i]);
		} else if (REG(SE_EFUSE_BASE + 0x30u) && (REG(SE_EFUSE_BASE + 0x5cu) & 0xf00u) &&
			   !(REG(SE_EFUSE_BASE + 0x5cu) & BIT(8u + i))) {
			for (;;)
				__asm__ volatile("wfi" ::: "memory");
		}
	}
}

static void power_device_line(u8 offset, u8 bit, int device)
{
	if (device == 8 || device == 28)
		return;
	if (offset && offset <= 16u && !(offset & 3u))
		REG(POWER_CONTROL + offset) &= ~BIT(bit & 31u);
}

/* ==================== System Sleep / Wake Sources ==================== */
static struct sleep_request sleep_req;

static void wake_irq(void *ctx)
{
	struct sleep_request *s = ctx;

	if (!s->mode)
		return;
	irq_disable(25u);
	irq_disable(20u);
	s->mode = 0u;
	WAKE_STATUS = 1u;
	resume_system();
}

static void gpio_wake_irq(void *ctx)
{
	struct sleep_request *s = ctx;
	int match = 0;

	if (!s->mode)
		return;
	for (u32 pin = 0; pin < 32u; pin++) {
		if (!gpio_get_int(pin))
			continue;
		gpio_clr_int(pin);
		if (s->pins & BIT(pin))
			match = 1;
	}
	if (match)
		wake_irq(s);
}

int prepare_sleep(struct sleep_request *sleep)
{
	if (sleep->mode < 1u || sleep->mode > 3u)
		return -1;
	if (sleep->mode != 1u)
		sleep->sources = WAKE_GPIO;
	SLEEP_MODE = sleep->mode;
	sleep_req = *sleep;
	if (sleep->sources & WAKE_GPIO) {
		irq_register(20u, gpio_wake_irq, &sleep_req);
		irq_enable(20u);
	} else {
		irq_disable(20u);
	}
	if (sleep->sources & WAKE_SHARED) {
		irq_register(25u, wake_irq, &sleep_req);
		irq_enable(25u);
	} else {
		irq_disable(25u);
	}
	gpio14_set(1u);
	if (sleep->sources & WAKE_GPIO) {
		for (u32 pin = 0; pin < 32u; pin++)
			if (sleep->pins & BIT(pin))
				gpio_init_as_int(pin);
	}
	if (sleep->sources & BIT(7))
		REG(SE_SYS_BASE + 0x1cu) = 0u;
	return 0;
}

/* ==================== Peripheral Isolation ==================== */
struct iso_selection {
	u32 lsd[2];
	u32 devices;
};

struct iso_field {
	u8 offset, mask, shift;
};

struct lsd_route {
	struct iso_field reset, clock;
};

struct dev_route {
	struct iso_field reset, gate, power;
};

static struct iso_selection iso_cfg;

#define ROUTE(r, c, m, s) {{(r), (m), (s)}, {(c), (m), (s)}}
#define PIN(r, s) ROUTE(r, r, 1, s)
#define QUAD(r, s) ROUTE(r, r, 15, s)
static const struct lsd_route lsd_routes[63] = {
	PIN(0, 0), PIN(0, 1), PIN(0, 2), PIN(0, 3), PIN(4, 0),
	PIN(0, 4), PIN(0, 5), PIN(0, 6), PIN(0, 10), PIN(0, 11),
	QUAD(0, 16), PIN(0, 20), PIN(0, 21), PIN(0, 22), PIN(0, 23),
	PIN(0, 24), PIN(0, 25), PIN(0, 26), PIN(0, 27),
	ROUTE(4, 0, 15, 16), ROUTE(4, 0, 15, 20),
	ROUTE(4, 0, 15, 24), ROUTE(4, 0, 15, 28),
	PIN(12, 8), PIN(12, 9), PIN(12, 10), PIN(12, 11), PIN(12, 12), PIN(12, 13),
	PIN(4, 1), PIN(4, 3), PIN(0, 31),
	PIN(0, 12), PIN(0, 13), PIN(0, 14), PIN(0, 15),
	PIN(0, 28), PIN(0, 29), PIN(0, 30), PIN(4, 4), PIN(0, 8), PIN(0, 9),
	PIN(4, 5), PIN(4, 6), PIN(4, 7), PIN(4, 8),
	PIN(4, 12), PIN(4, 13), PIN(4, 14), PIN(4, 15),
	QUAD(8, 0), QUAD(8, 4), QUAD(8, 8), QUAD(8, 12),
	QUAD(8, 16), QUAD(8, 20), QUAD(8, 24), QUAD(8, 28),
	QUAD(12, 0), ROUTE(12, 12, 3, 4), PIN(4, 9), PIN(4, 10), PIN(4, 11),
};

#define DEV(r, b, m, g, p, s) {{(r), 1, (b)}, {0, (m), (g)}, {(p), 1, (s)}}
#define UNUSED_DEV DEV(0, 1, 1, 1, 0, 1)
static const struct dev_route dev_routes[31] = {
	DEV(8, 6, 1, 3, 8, 4), DEV(8, 5, 1, 2, 8, 3),
	DEV(8, 4, 1, 1, 8, 2), DEV(8, 3, 1, 0, 8, 1),
	UNUSED_DEV, UNUSED_DEV, UNUSED_DEV, UNUSED_DEV,
	DEV(4, 12, 15, 0, 12, 1), DEV(4, 10, 1, 1, 12, 2),
	DEV(4, 10, 1, 1, 12, 3), DEV(4, 11, 1, 1, 12, 17),
	DEV(4, 16, 1, 1, 12, 5), DEV(4, 15, 1, 1, 12, 4),
	UNUSED_DEV, UNUSED_DEV,
	DEV(4, 26, 1, 1, 4, 3), DEV(4, 1, 1, 8, 4, 2),
	DEV(4, 1, 1, 9, 4, 2), DEV(4, 25, 1, 1, 4, 1),
	DEV(4, 21, 1, 1, 4, 4), DEV(4, 22, 1, 1, 4, 5),
	DEV(4, 23, 1, 1, 4, 6), DEV(4, 24, 1, 1, 4, 7),
	DEV(8, 7, 1, 1, 16, 2),
	UNUSED_DEV, UNUSED_DEV, UNUSED_DEV,
	DEV(4, 5, 1, 1, 4, 1), DEV(8, 15, 1, 1, 8, 1),
	DEV(8, 16, 1, 1, 8, 1),
};

static void gate_device(u32 mask, u32 shift, u32 id)
{
	u32 offset = 0x20u;

	if (id <= 3u)
		offset = 0x38u;
	else if (id == 12u || id == 13u)
		offset = 0x40u;
	else if (id == 17u || id == 18u)
		offset = 0x1cu;
	REG(CONTROL_BASE + offset) |= mask << (shift & 31u);
}

static void isolate_line(u32 offset, u32 bit, u32 id)
{
	if (id != 8u && id != 28u && offset && offset <= 16u && !(offset & 3u))
		REG(CONTROL_BASE + 0x500u + offset) |= BIT(bit & 31u);
}

static void restore_route(const struct lsd_route *r)
{
	u32 addr = LSD_BASE + r->reset.offset;
	u32 bits = (u32)r->reset.mask << r->reset.shift;

	window_write(1u, addr, window_read(1u, addr) & ~bits);
	addr = LSD_BASE + 0x10u + r->clock.offset;
	bits = (u32)r->clock.mask << r->clock.shift;
	window_write(1u, addr, window_read(1u, addr) | bits);
}

int restore_lsd_configuration(void)
{
	if (iso_cfg.lsd[0] & BIT(2)) {
		REG(CONTROL_BASE + 0x410u) |= BIT(1);
		REG(CONTROL_BASE + 0x510u) |= BIT(1);
	}
	for (u32 bit = 0; bit < 32u; bit++) {
		if (iso_cfg.lsd[0] & BIT(bit))
			restore_route(&lsd_routes[bit]);
		if ((iso_cfg.lsd[1] & BIT(bit)) && bit < 31u)
			restore_route(&lsd_routes[32u + bit]);
	}
	return 0;
}

int apply_isolation(const u32 *words, int count)
{
	u32 *dst = (u32 *)&iso_cfg;

	for (int i = 0; i < count; i++)
		dst[i] = words[i];
	if (iso_cfg.lsd[0] || iso_cfg.lsd[1])
		restore_lsd_configuration();

	if (iso_cfg.devices & BIT(17))
		gate_device(1u, 8u, 17u);
	if (iso_cfg.devices & BIT(18))
		gate_device(1u, 9u, 18u);
	if ((iso_cfg.devices & BIT(17)) && (iso_cfg.devices & BIT(18))) {
		power_device_line(4u, 2u, 17);
		isolate_line(4u, 2u, 17u);
	}
	for (u32 id = 0; id <= 30u; id++) {
		const struct dev_route *r = &dev_routes[id];

		if (!r->reset.offset || id == 17u || id == 18u)
			continue;
		if (!(iso_cfg.devices & BIT(id)))
			continue;
		reset_device_line(r->reset.shift, (int)id);
		if (id != 8u && id != 28u) {
			power_device_line(r->power.offset, r->power.shift, (int)id);
			isolate_line(r->power.offset, r->power.shift, id);
		}
		if (id <= 3u || id == 8u || id == 12u || id == 13u)
			gate_device(r->gate.mask, r->gate.shift, id);
	}
	return 0;
}

/* ==================== Management-Core GPIO ==================== */
struct gpio_regs {
	u32 data, direction, ext_port, reserved[3], enable, mask;
	u32 trigger, polarity, reserved2, pending, reserved3[2], acknowledge;
};

#define GPIO_LOW	((volatile struct gpio_regs *)SE_GPIO0_BASE)
#define GPIO_HIGH	((volatile struct gpio_regs *)SE_GPIO1_BASE)

int gpio_init_as_int(u32 pin)
{
	volatile struct gpio_regs *r = pin >= 16u ? GPIO_HIGH : GPIO_LOW;
	u32 bit = BIT(pin & 15u);

	if (pin >= 32u)
		return -1;
	r->direction &= ~bit;
	r->mask &= ~bit;
	r->trigger |= bit;
	r->polarity &= ~bit;
	r->acknowledge = bit;
	r->enable |= bit;
	return 0;
}

int gpio_clr_int(u32 pin)
{
	volatile struct gpio_regs *r = pin >= 16u ? GPIO_HIGH : GPIO_LOW;

	if (pin >= 32u)
		return -1;
	r->acknowledge = BIT(pin & 15u);
	return 0;
}

u32 gpio_get_int(u32 pin)
{
	volatile struct gpio_regs *r = pin >= 16u ? GPIO_HIGH : GPIO_LOW;

	if (pin >= 32u)
		return ~0u;
	return r->pending & BIT(pin & 15u);
}

int gpio_rw(u32 write, u32 pin, u32 high)
{
	volatile struct gpio_regs *r = pin >= 16u ? GPIO_HIGH : GPIO_LOW;
	u32 bit = BIT(pin & 15u);

	if (pin >= 32u)
		return -1;
	if (!write)
		return !!(r->ext_port & bit);
	if (high)
		r->data |= bit;
	else
		r->data &= ~bit;
	return 0;
}

static void configure_pad_pullup(u32 offset)
{
	/* Function 0, pull-up (2 << 8). */
	window_write(1u, 0x32b30000ULL + offset, 2u << 8);
}

static void gpio14_init(void)
{
	configure_pad_pullup(0x6cu);
	GPIO_LOW->data &= ~BIT(14);
	GPIO_LOW->direction |= BIT(14);
}

static void gpio14_set(u32 high)
{
	gpio_rw(1u, 14u, high);
}

void configure_pad_zero(void)
{
	configure_pad_pullup(0u);
}
