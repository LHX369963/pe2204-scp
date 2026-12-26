// SPDX-License-Identifier: GPL-2.0-only
/* PE2204 PLL, cluster DVFS, DMU, OCN, DC, and SE clock management. */
#include "scp.h"

#define CPU_BYPASS		REG(SE_PWR_BASE + 0x58u)
#define CPU1_SOURCE		REG(SE_PWR_BASE + 0x50u)
#define CPU0_DIV		REG(SE_PWR_BASE + 0x98u)
#define CPU1_DIV		REG(SE_PWR_BASE + 0x9cu)
#define CPU2_DIV		REG(SE_PWR_BASE + 0x94u)
#define OCN_BYPASS		REG(SE_PWR_BASE + 0x5cu)
#define DIV_LOAD		BIT(4)

#define PLL_CONFIG(id)		REG(SE_PLL_BASE + 16u * (id))
#define PLL_CONTROL(id)		REG(SE_PLL_BASE + 4u + 16u * (id))
#define PLL_RESET		BIT(0)
#define PLL_BYPASS		BIT(1)
#define PLL_LOCKED		BIT(2)
#define PLL_INTEGER		BIT(3)
#define FRACTION_BITS		24u
#define FRACTION_MASK		((1u << FRACTION_BITS) - 1u)
#define VCO_MIN_HZ		1600000000ULL
#define VCO_MAX_50M_HZ		3200000000ULL
#define VCO_MAX_100M_HZ		6400000000ULL

#define DMU_CONFIG		REG(SE_PLL_BASE + 0x1c0u)
#define DMU_DIVIDER		(*(volatile u16 *)(SE_PLL_BASE + 0x1c4u))
#define DMU_CONTROL		REG(SE_PLL_BASE + 0x1ccu)
#define DMU_RESET		BIT(2)
#define DMU_LOCKED		BIT(24)
#define DMU_SOURCE_MASK		(15u << 16)
#define DMU_OUTPUT_DIV		REG(SE_PWR_BASE + 0x90u)
#define DMU_LOW_SPEED		REG(SE_PWR_BASE + 0xf0u)
#define DMU_LOW_HZ		11000000u

#define SE_SOURCE		REG(SE_SYS_BASE + 0x120u)
#define PLL_BANK_CONTROL	REG(SE_PLL_BASE + 0x210u)
#define PLL_BANK_STATUS		REG(SE_PLL_BASE + 0x218u)
#define PLL_COUNT		11u
#define ALL_LOCKED		((1u << PLL_COUNT) - 1u)

#define DC_REQUEST_BASE		(SE_PWR_BASE + 0x200u)
#define DC_KHZ_MASK		0x1fffffu
#define DC_REQUEST_BIT		BIT(30)
#define DC_COMPLETE		BIT(31)
#define DC_IRQ			26u

enum clock_id {
	CLK_CLUSTER0, CLK_CLUSTER1, CLK_CLUSTER2, CLK_OCN, CLK_DMU,
	CLK_DC0, CLK_DC1, CLK_SE, CLK_INIT_PLL6,
};

struct dmu_preset {
	u32 hz;
	u16 code;
	u16 mode;
	u16 divider;
};

static const struct dmu_preset dmu_presets[] = {
	{ 400000000u, 0x2800u, 0u, 0x2400u },
	{ 467000000u, 0x4ab8u, 1u, 0x1c00u },
	{ 533000000u, 0x4a9eu, 1u, 0x1800u },
	{ 600000000u, 0x4800u, 1u, 0x1400u },
	{ 667000000u, 0x42b3u, 1u, 0x1000u },
	{ 733000000u, 0x4955u, 1u, 0x1000u },
	{ 800000000u, 0x2800u, 0u, 0x1000u },
	{ DMU_LOW_HZ, 0x4f33u, 1u, 0x5c00u },
};

#define PLL_PRESET(fb, p1, p2) (2u | ((fb) << 6) | ((p1) << 16) | ((p2) << 18))
static const u32 initial_pll_cfg[PLL_COUNT] = {
	PLL_PRESET(48u, 0u, 1u), PLL_PRESET(60u, 0u, 0u), PLL_PRESET(40u, 0u, 0u),
	PLL_PRESET(36u, 0u, 0u), PLL_PRESET(48u, 0u, 0u), PLL_PRESET(40u, 0u, 2u),
	PLL_PRESET(32u, 1u, 2u), PLL_PRESET(50u, 1u, 2u), PLL_PRESET(41u, 0u, 2u),
	PLL_PRESET(41u, 0u, 2u), PLL_PRESET(24u, 0u, 0u),
};

static u8 cpu1_half_ratio;
static u32 cluster_rates[3][4];
static u32 cluster_max_index[3] = { 3u, 3u, 3u };
static u64 vco_max_hz = VCO_MAX_100M_HZ;
static volatile u32 dc_masked_mask;

static inline u32 last_index(u32 cluster)
{
	return cluster_max_index[cluster];
}

static inline int use_50mhz_ref(void)
{
	return REG(SE_EFUSE_BASE + 0x30u) && !(REG(SE_EFUSE_BASE + 0x64u) & 1u);
}

static void pll6_switch(u32 enabled)
{
	if (enabled)
		REG(SE_PWR_BASE + 0x48u) &= ~15u;
	else
		REG(SE_PWR_BASE + 0x48u) |= 15u;
}

static void pll_bank_switch(u32 enabled)
{
	REG(SE_PWR_BASE + 0x24u) = enabled;
}

static u32 pll_rate_khz(u32 pll)
{
	volatile const u32 *cfg = (volatile const u32 *)(SE_PLL_BASE + 16u * pll);
	const u64 ref_hz = use_50mhz_ref() ? 50000000ULL : 100000000ULL;
	u32 ref_div = cfg[0] & 0x3fu;
	u32 post1 = (cfg[0] >> 16) & 3u;
	u32 post2 = (cfg[0] >> 18) & 3u;
	u32 frac_hz = 0u;
	u64 hz;

	if (!ref_div)
		return 0u;
	if (!(cfg[1] & PLL_INTEGER))
		frac_hz = (u32)((((u64)((cfg[1] >> 4) & FRACTION_MASK)) * ref_hz) >> 24);
	hz = ((u64)((cfg[0] >> 6) & 0xffu)) * ref_hz + frac_hz;
	hz /= (u64)(ref_div << (post1 + post2));
	return ((u32)hz + 10u) / 1000u;
}

static int set_feedback(u64 vco, u32 pll, int ref_50mhz)
{
	u32 ratio, feedback, ref_div = 2u;

	if (vco < VCO_MIN_HZ || vco > vco_max_hz)
		return -1;
	ratio = (u32)((vco << FRACTION_BITS) / (ref_50mhz ? 50000000u : 100000000u));
	feedback = (ratio * ref_div) >> FRACTION_BITS;
	if ((ratio >> FRACTION_BITS) * ref_div > 252u) {
		ref_div = 0u;
		feedback = 0u;
	}
	PLL_CONTROL(pll) &= ~PLL_INTEGER;
	PLL_CONTROL(pll) = (PLL_CONTROL(pll) & ~(FRACTION_MASK << 4)) |
			   (((ratio * ref_div) & FRACTION_MASK) << 4);
	PLL_CONFIG(pll) = (PLL_CONFIG(pll) & ~0x3fu) | ref_div;
	PLL_CONFIG(pll) = (PLL_CONFIG(pll) & ~(0xffu << 6)) | (feedback << 6);
	return 0;
}

static int pll_dynamic_set(u64 hz, u32 pll)
{
	int ref_50mhz = use_50mhz_ref();
	u64 vco = ref_50mhz ? hz : hz * 2u;
	u32 exp = 0u, post1, post2;

	while (vco <= VCO_MIN_HZ && exp < 6u) {
		vco *= 2u;
		exp++;
	}
	if (set_feedback(vco, pll, ref_50mhz))
		return -1;
	post1 = exp >= 3u ? 3u : 0u;
	post2 = exp - post1;
	PLL_CONFIG(pll) = (PLL_CONFIG(pll) & ~(3u << 16)) | (post1 << 16);
	PLL_CONFIG(pll) = (PLL_CONFIG(pll) & ~(3u << 18)) | (post2 << 18);
	return 0;
}

static int wait_lock(u32 pll)
{
	u32 retries = 500u;

	while (!(PLL_CONTROL(pll) & PLL_LOCKED) && retries) {
		retries--;
		delay_units(10u);
	}
	return retries ? 0 : -1;
}

static int program_pll(u32 pll, u32 hz)
{
	int rc;

	PLL_CONTROL(pll) |= PLL_BYPASS;
	PLL_CONTROL(pll) |= PLL_RESET;
	rc = pll_dynamic_set(hz, pll);
	PLL_CONTROL(pll) &= ~PLL_RESET;
	if (rc == 0)
		rc = wait_lock(pll);
	if (rc == 0)
		PLL_CONTROL(pll) &= ~PLL_BYPASS;
	return rc;
}

static void populate_rates(u32 cluster, u32 hz)
{
	for (u32 shift = 0; shift < 4u; shift++)
		cluster_rates[cluster][3u - shift] = (hz >> shift) / 1000u;
}

static int setup_cluster(u32 cluster, u32 hz)
{
	volatile u32 *divider = cluster == 0u ? &CPU0_DIV : &CPU2_DIV;
	int rc;

	CPU_BYPASS |= BIT(cluster);
	rc = program_pll(cluster == 0u ? 1u : 2u, hz);
	if (rc >= 0) {
		*divider = DIV_LOAD | 1u;
		*divider = 1u;
		REG(SE_PWR_BASE + 0x4cu + 4u * cluster) = 5u + cluster;
		CPU_BYPASS &= ~BIT(cluster);
		populate_rates(cluster, hz);
	}
	return rc;
}

static int set_cluster1_hz(u64 hz)
{
	u32 shift = 0u, divisor, post2;
	int rc;

	cpu1_half_ratio = hz >= VCO_MIN_HZ;
	while (hz < VCO_MIN_HZ && shift < 4u) {
		hz *= 2u;
		shift++;
	}
	if (hz < VCO_MIN_HZ || hz > vco_max_hz)
		return -1;
	divisor = 1u << shift;
	CPU_BYPASS |= 2u;
	PLL_CONTROL(3u) |= PLL_BYPASS;
	PLL_CONTROL(3u) |= PLL_RESET;
	rc = set_feedback(hz, 3u, use_50mhz_ref());
	if (rc < 0) {
		PLL_CONTROL(3u) &= ~PLL_RESET;
		return rc;
	}
	PLL_CONFIG(3u) = (PLL_CONFIG(3u) & ~(3u << 16)) |
			 ((cpu1_half_ratio ? 1u : 2u) << 16);
	post2 = use_50mhz_ref() ? 2u : 1u;
	PLL_CONFIG(3u) = (PLL_CONFIG(3u) & ~(3u << 18)) | (post2 << 18);
	PLL_CONTROL(3u) &= ~PLL_RESET;
	rc = wait_lock(3u);
	if (rc < 0)
		return -1;
	PLL_CONTROL(3u) &= ~PLL_BYPASS;
	cluster_max_index[1] = shift ? 4u - shift : 3u;
	if (divisor == 16u) {
		CPU1_SOURCE = 4u;
	} else {
		CPU1_DIV = divisor | DIV_LOAD;
		CPU1_DIV = divisor;
		CPU1_SOURCE = 6u;
	}
	CPU_BYPASS &= ~2u;
	populate_rates(CLK_CLUSTER1, (u32)(cpu1_half_ratio ? hz : hz / 2u));
	return 0;
}

static int set_ocn(u32 hz)
{
	int rc;

	OCN_BYPASS = 1u;
	rc = program_pll(4u, hz);
	if (rc < 0)
		return -1;
	REG(SE_PWR_BASE + 0x60u) = 0u;
	OCN_BYPASS = 0u;
	return 0;
}

static int read_dmu(u32 *khz)
{
	for (u32 i = 0; i < ARRAY_SIZE(dmu_presets); i++) {
		const struct dmu_preset *p = &dmu_presets[i];

		if (((DMU_CONFIG >> 16) & 0x7fffu) == p->code &&
		    (DMU_CONFIG & 15u) == p->mode && DMU_DIVIDER == p->divider) {
			*khz = p->hz / 1000u;
			return 0;
		}
	}
	return -1;
}

static int set_dmu(u32 hz)
{
	u32 divisor = (hz == DMU_LOW_HZ) ? 15u : 1u;
	u32 retries = 255u;
	const struct dmu_preset *p = NULL;

	for (u32 i = 0; i < ARRAY_SIZE(dmu_presets); i++) {
		if (dmu_presets[i].hz == hz) {
			p = &dmu_presets[i];
			break;
		}
	}
	if (!p)
		return -1;
	DMU_CONTROL = (DMU_CONTROL & ~DMU_SOURCE_MASK) | BIT(16);
	DMU_CONTROL |= DMU_RESET;
	DMU_OUTPUT_DIV = 0x80u | divisor;
	DMU_OUTPUT_DIV = divisor;
	DMU_LOW_SPEED = (hz == DMU_LOW_HZ);
	DMU_CONFIG = (DMU_CONFIG & 0x8000ffffu) | ((u32)p->code << 16);
	DMU_CONFIG = (DMU_CONFIG & ~15u) | p->mode;
	DMU_DIVIDER = p->divider;
	DMU_CONTROL &= ~DMU_RESET;
	while (!(DMU_CONTROL & DMU_LOCKED) && retries) {
		retries--;
		delay_units(2u);
	}
	DMU_CONTROL &= ~DMU_SOURCE_MASK;
	return retries ? 0 : -1;
}

static int init_pll6(void)
{
	pll6_switch(0u);
	PLL_CONTROL(6u) |= PLL_BYPASS;
	PLL_CONTROL(6u) |= PLL_RESET;
	PLL_CONFIG(6u) = PLL_PRESET(50u, 1u, 2u);
	PLL_CONTROL(6u) &= ~PLL_RESET;
	wait_lock(6u);
	PLL_CONTROL(6u) &= ~PLL_BYPASS;
	REG(SE_PLL_BASE + 0x300u) = 0u;
	pll6_switch(1u);
	return 0;
}

int read_clock_rate(u32 id, u32 *khz)
{
	if (!khz)
		return -1;
	switch (id) {
	case CLK_CLUSTER0:
		*khz = (CPU_BYPASS & 1u) ? 600000u : pll_rate_khz(1u) / CPU0_DIV;
		return 0;
	case CLK_CLUSTER1:
		if (CPU_BYPASS & 2u)
			*khz = 600000u;
		else if (CPU1_SOURCE == 4u)
			*khz = pll_rate_khz(3u);
		else
			*khz = pll_rate_khz(3u) * (cpu1_half_ratio ? 8u : 16u) / CPU1_DIV;
		return 0;
	case CLK_CLUSTER2:
		*khz = (CPU_BYPASS & 4u) ? 600000u : pll_rate_khz(2u) / CPU2_DIV;
		return 0;
	case CLK_OCN:
		*khz = (OCN_BYPASS == 1u) ? 600000u : pll_rate_khz(4u);
		return 0;
	case CLK_DMU:
		return read_dmu(khz);
	case CLK_DC0:
	case CLK_DC1:
		*khz = pll_rate_khz(id == CLK_DC1 ? 9u : 8u);
		return 0;
	case CLK_SE:
		*khz = (SE_SOURCE & 1u) ? pll_rate_khz(0u) / (REG(SE_PWR_BASE + 0x74u) & 15u) : 50000u;
		return 0;
	default:
		return -1;
	}
}

int set_clock_rate(u32 id, u32 hz)
{
	switch (id) {
	case CLK_CLUSTER0:
		return setup_cluster(CLK_CLUSTER0, hz);
	case CLK_CLUSTER1:
		return set_cluster1_hz(hz);
	case CLK_CLUSTER2:
		return setup_cluster(CLK_CLUSTER2, hz);
	case CLK_OCN:
		return set_ocn(hz);
	case CLK_DMU:
		return set_dmu(hz);
	case CLK_DC0:
	case CLK_DC1:
		return program_pll(8u + (id - CLK_DC0), hz);
	case CLK_INIT_PLL6:
		return init_pll6();
	default:
		return -1;
	}
}

static int set_divider(u32 cluster, u32 index)
{
	u32 limit = last_index(cluster);
	u32 bypass = BIT(cluster);

	if (index > limit || index > 3u)
		return -1;
	CPU_BYPASS |= bypass;
	if (cluster == 1u && index == 0u) {
		CPU1_SOURCE = 4u;
	} else {
		volatile u32 *reg = (cluster == 1u) ? &CPU1_DIV :
				    (cluster == 2u) ? &CPU2_DIV : &CPU0_DIV;
		u32 divisor = 8u >> index;

		if (cluster == 1u && !cpu1_half_ratio)
			divisor *= 2u;
		*reg = divisor | DIV_LOAD;
		*reg = divisor;
		if (cluster == 1u)
			CPU1_SOURCE = 6u;
	}
	CPU_BYPASS &= ~bypass;
	return 0;
}

int set_cluster_rate(u32 cluster, u32 khz)
{
	if (cluster >= 3u)
		return -1;
	for (u32 i = 0; i < 4u; i++) {
		if (cluster_rates[cluster][i] == khz)
			return set_divider(cluster, i);
	}
	return -1;
}

int rate_count(u32 cluster)
{
	return cluster < 3u ? (int)(last_index(cluster) + 1u) : -1;
}

int rate_at(u32 cluster, u32 *khz, u32 index)
{
	if (cluster >= 3u || index > last_index(cluster))
		return -1;
	if (cluster == 0u)
		index += 3u - last_index(0u);
	*khz = cluster_rates[cluster][index];
	return 0;
}

u32 max_level(u32 cluster)
{
	return cluster < 3u ? last_index(cluster) : 0u;
}

u32 power_cost(u32 cluster, u32 khz)
{
	if (cluster < 2u)
		return khz >= 2000000u ? 839u : khz >= 1000000u ? 409u :
		       khz >= 500000u ? 197u : 79u;
	if (cluster == 2u)
		return khz >= 1500000u ? 125u : khz >= 750000u ? 55u :
		       khz >= 375000u ? 9u : 1u;
	return 0u;
}

int clk_get_range(struct clock_range *range)
{
	u32 id = range->id;

	if (id < 3u || id > 6u)
		return -1;
	range->id = 0u;
	range->min_hz = 25000000u;
	range->max_hz = id == 3u ? 1200000000u : id == 4u ? 800000000u : 300000000u;
	range->step_hz = 1000000u;
	return 0;
}

static void pll_reg_init(void)
{
	u32 saved = SE_SOURCE;
	u32 retries = 65535u;

	SE_SOURCE = 0u;
	pll_bank_switch(1u);
	PLL_BANK_CONTROL |= 1u;
	pll_bank_switch(0u);
	PLL_BANK_CONTROL |= 2u;
	for (u32 i = 0; i < PLL_COUNT; i++)
		PLL_CONTROL(i) &= ~PLL_RESET;
	for (u32 i = 0; i < PLL_COUNT; i++)
		PLL_CONFIG(i) = initial_pll_cfg[i];
	PLL_BANK_CONTROL &= ~2u;
	while ((PLL_BANK_STATUS & ALL_LOCKED) != ALL_LOCKED && retries) {
		retries--;
		delay_units(2u);
	}
	for (u32 i = 0; i < PLL_COUNT; i++)
		PLL_CONTROL(i) &= ~PLL_BYPASS;
	pll_bank_switch(1u);
	PLL_BANK_CONTROL &= ~1u;
	pll_bank_switch(0u);
	SE_SOURCE = saved;
}

static void dc_clk_isr(void *arg)
{
	volatile u32 *reg = arg;
	u32 ch = ((u32)reg - DC_REQUEST_BASE) / 4u;
	u32 val = *reg;
	u32 cmd = (val >> 28) & 3u;

	if (!(val & DC_REQUEST_BIT))
		return;
	if (cmd == 0u && (val & DC_KHZ_MASK)) {
		set_clock_rate(CLK_DC0 + ch, (val & DC_KHZ_MASK) * 1000u);
	} else if (cmd == 3u) {
		reset_clear(3u, 256u);
		reset_set(3u, 256u);
	}
	*reg = val | DC_COMPLETE;
	dc_masked_mask |= BIT(ch);
	irq_disable(DC_IRQ + ch);
}

int dc_has_pending(void)
{
	return dc_masked_mask != 0u;
}

void dc_reset_state(void)
{
	u32 flags = irq_save();

	dc_masked_mask = 0u;
	for (u32 ch = 0; ch < 2u; ch++) {
		REG(DC_REQUEST_BASE + ch * 4u) &= ~(DC_REQUEST_BIT | DC_COMPLETE);
		irq_ack(DC_IRQ + ch);
		irq_enable(DC_IRQ + ch);
	}
	irq_restore(flags);
}

void dc_rearm(void)
{
	for (u32 ch = 0; ch < 2u; ch++) {
		volatile u32 *reg = (volatile u32 *)(DC_REQUEST_BASE + ch * 4u);

		if (!(dc_masked_mask & BIT(ch)))
			continue;
		if (!(*reg & DC_REQUEST_BIT)) {
			u32 flags = irq_save();

			dc_masked_mask &= ~BIT(ch);
			irq_ack(DC_IRQ + ch);
			irq_enable(DC_IRQ + ch);
			__asm__ volatile("fence rw, rw" ::: "memory");
			*reg &= ~DC_COMPLETE;
			irq_restore(flags);
		}
	}
}

void clock_init(void)
{
	dc_masked_mask = 0u;
	for (u32 ch = 0; ch < 2u; ch++) {
		irq_register(DC_IRQ + ch, dc_clk_isr, (void *)(DC_REQUEST_BASE + ch * 4u));
		irq_enable(DC_IRQ + ch);
	}
	if (use_50mhz_ref()) {
		vco_max_hz = VCO_MAX_50M_HZ;
	} else {
		pll_reg_init();
		vco_max_hz = VCO_MAX_100M_HZ;
	}
	CPU_BYPASS = 7u;
	OCN_BYPASS = 1u;
	DMU_CONFIG &= ~15u;
	DMU_CONFIG = (DMU_CONFIG & 0x8000ffffu) | (0x1800u << 16);
	DMU_DIVIDER = 0x0c00u;
	for (u32 i = 0; i < 3u; i++)
		*(volatile u16 *)(SE_PLL_BASE + 0x1c6u + i * 2u) = 0xf0ffu;
	REG(SE_PLL_BASE + 0x304u) = 1u;
	se_clock_refresh_mhz();
}
