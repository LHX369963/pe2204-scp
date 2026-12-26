// SPDX-License-Identifier: GPL-2.0-only
/* Phytium vendor SCMI protocol (0x81) handlers. */
#include "scp.h"

#define VENDOR_MAX_WORDS	14u

static volatile u32 pll_ready;
static volatile u8 isolation_set;

static const u32 wfi_irqs[5] = { 3u, 4u, 5u, 6u, 7u };

static int range_overlaps(u32 addr, u32 end, u32 lo, u32 hi)
{
	return addr < hi && end > lo;
}

static int mmio_range_ok(u32 addr, u32 words)
{
	u32 end;

	if (words == 0u || words > VENDOR_MAX_WORDS || (addr & 3u))
		return 0;
	end = addr + words * 4u;
	if (end < addr)
		return 0;
	if (range_overlaps(addr, end, SE_SRAM_BASE, SE_SRAM_MIRROR_END) ||
	    range_overlaps(addr, end, SE_AP_HANG_SLOT_START, SE_AP_HANG_SLOT_END) ||
	    range_overlaps(addr, end, SE_AP_HANG_MIRROR_START, SE_AP_HANG_MIRROR_END))
		return 0;
	return 1;
}

static int vendor_init_plls(const struct scmi_req *req, struct scmi_reply *reply)
{
	const u32 *arg = req->msg->payload;

	reply->status = SCMI_SUCCESS;
	if (pll_ready) {
		if (set_clock_rate(4u, arg[4] * 1000u) < 0)
			reply->status = SCMI_GENERIC_ERROR;
		return 0;
	}
	pll_ready = 1u;
	for (u32 i = 0; i < 5u; i++) {
		if (set_clock_rate(i, arg[i] * 1000u) < 0)
			reply->status = SCMI_GENERIC_ERROR;
	}
	set_clock_rate(8u, 156000000u);
	return 0;
}

static int vendor_enable_wfi(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	if (id > 4u) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	irq_ack(wfi_irqs[id]);
	irq_enable(wfi_irqs[id]);
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_control_domains(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 action = req->msg->payload[0];
	u32 bits = req->msg->payload[1];
	u8 masks[11] = {
		(u8)(bits & 1u), (u8)((bits >> 1) & 1u), (u8)((bits >> 2) & 7u),
		(u8)((bits >> 5) & 255u), (u8)((bits >> 13) & 31u), (u8)((bits >> 18) & 63u),
		(u8)((bits >> 24) & 3u), (u8)((bits >> 26) & 1u), (u8)((bits >> 27) & 1u),
		(u8)(bits >> 29), (u8)((bits >> 28) & 1u),
	};

	if (action != 1u && action != 2u) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	if (action == 2u) {
		for (u32 i = 0; i < 11u; i++) {
			if (check_poweroff(i, masks[i]) < 0) {
				reply->status = SCMI_NOT_SUPPORTED;
				return 0;
			}
		}
	}
	for (u32 i = 0; i < 11u; i++) {
		if (action == 1u)
			request_poweron(i, masks[i]);
		else
			request_poweroff(i, masks[i]);
	}
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_get_core_states(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	pack_power_states(reply->payload);
	reply->length = 4u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_update_core_state(const struct scmi_req *req, struct scmi_reply *reply)
{
	reply->status = set_power_state(req->msg->payload[0], req->msg->payload[1])
			? SCMI_INVALID : SCMI_SUCCESS;
	return 0;
}

static int vendor_configure_wake(const struct scmi_req *req, struct scmi_reply *reply)
{
	reply->status = prepare_sleep((struct sleep_request *)req->msg->payload)
			? SCMI_INVALID : SCMI_SUCCESS;
	return 0;
}

static int vendor_read(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 *out = reply->payload;
	u32 addr = req->msg->payload[0];
	u32 count = req->msg->payload[1];
	volatile u32 *src = (volatile u32 *)addr;

	if (!mmio_range_ok(addr, count)) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	for (u32 i = 0; i < count; i++)
		out[i + 1u] = src[i];
	out[0] = count;
	reply->length = (count + 1u) * 4u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_write(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 addr = req->msg->payload[0];

	if (!mmio_range_ok(addr, 1u)) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	if (addr >= SE_EFUSE_BASE && addr < SE_EFUSE_END)
		REG(SE_EFUSE_BASE + SE_EFUSE_UNLOCK_OFF) = SE_EFUSE_UNLOCK_KEY;
	REG(addr) = req->msg->payload[1];
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_transfer(const struct scmi_req *req, struct scmi_reply *reply)
{
	const u32 *arg = req->msg->payload;
	u32 *out = reply->payload;
	u32 addr = arg[0];
	u32 count = arg[1] & 0x7fffffffu;
	volatile u32 *regs = (volatile u32 *)addr;

	if (!mmio_range_ok(addr, count)) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	if (arg[1] & 0x80000000u) {
		if (req->msg->length != (2u + count) * 4u) {
			reply->status = SCMI_PROTOCOL_ERROR;
			return 0;
		}
		for (u32 i = 0; i < count; i++)
			regs[i] = arg[2u + i];
		reply->length = 4u;
	} else {
		if (req->msg->length != 8u) {
			reply->status = SCMI_PROTOCOL_ERROR;
			return 0;
		}
		for (u32 i = 0; i < count; i++)
			out[1u + i] = regs[i];
		reply->length = (count + 1u) * 4u;
	}
	out[0] = count;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_cpu_entry(const struct scmi_req *req, struct scmi_reply *reply)
{
	const u32 *arg = req->msg->payload;

	if (arg[0]) {
		set_cpu_entry(((u64)arg[2] << 32) | arg[1]);
	} else {
		get_cpu_entry(reply->payload);
		reply->length = 8u;
	}
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_boot_mode(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	restore_boot_mode();
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_gpio(const struct scmi_req *req, struct scmi_reply *reply)
{
	const u32 *arg = req->msg->payload;
	int val = gpio_rw(!!arg[0], arg[1], arg[2]);

	if (val < 0) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	if (!arg[0]) {
		*(u32 *)reply->payload = (u32)val;
		reply->length = 4u;
	}
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_restart_cpus(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	restart_application_cpus();
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_isolate(const struct scmi_req *req, struct scmi_reply *reply)
{
	if (isolation_set) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	isolation_set = 1u;
	apply_isolation(req->msg->payload, 3);
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int vendor_enable_reset_key(const struct scmi_req *req, struct scmi_reply *reply)
{
	if (req->msg->payload[0])
		init_reset_key();
	reply->status = SCMI_SUCCESS;
	return 0;
}

void clear_power_state(void)
{
	isolation_set = 0u;
	pll_ready = 0u;
}

static const struct scmi_cmd vendor_cmds[19] = {
	{ vendor_init_plls, 20 }, { vendor_enable_wfi, 4 }, { vendor_control_domains, 8 },
	{ vendor_get_core_states, 0 }, { vendor_update_core_state, 8 }, { vendor_configure_wake, 12 },
	{ vendor_read, 8 }, { vendor_write, 8 }, { vendor_transfer, SCMI_MIN_LEN(8) },
	{ NULL, 0 }, { vendor_cpu_entry, 12 }, { vendor_boot_mode, 0 },
	{ NULL, 0 }, { vendor_gpio, 12 }, { vendor_restart_cpus, 0 },
	{ NULL, 0 }, { vendor_isolate, 12 }, { NULL, 0 }, { vendor_enable_reset_key, 4 },
};

int scmi_vendor_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	if (req->channel_id != 0u) {
		reply->status = SCMI_DENIED;
		return 0;
	}
	return scmi_dispatch(req, reply, vendor_cmds, ARRAY_SIZE(vendor_cmds));
}
