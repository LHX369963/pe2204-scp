// SPDX-License-Identifier: GPL-2.0-only
/* Bare-metal PE2204 MHU transport and SCMI protocols (0x10..0x16, 0x81). */
#include "scp.h"

#define CHANNELS		3u
#define NOTIFY_CHANNEL		2u
#define CLUSTERS		3u
#define DOMAIN_COUNT		11u
#define SHARED_CLUSTER		2u
#define FIRST_CLOCK		3u

struct mhu_packet {
	u32 length;
	u32 header;
	u8 data[];
};

struct mhu_shmem {
	u32 reserved;
	u32 status;
	u32 reserved1[2];
	u32 flags;
	struct mhu_packet packet;
};

struct mhu_doorbell {
	u32 status;
	u32 clear;
	u32 set;
};

struct mhu_rx_irq {
	u32 status;
	u32 reserved[3];
	u32 clear;
};

struct mhu_channel {
	struct mhu_shmem *rx;
	u32 rx_size;
	struct mhu_shmem *shmem;
	u32 size;
	volatile struct mhu_rx_irq *rx_irq;
	volatile struct mhu_doorbell *tx;
	u32 irq;
	u32 agent_id;
};

#define MHU_CH(buf, reg, irq_num, agent) {				\
	.rx = (struct mhu_shmem *)((buf) + 0x400u),			\
	.rx_size = 0x400u,						\
	.shmem = (struct mhu_shmem *)(buf),				\
	.size = 0x400u,							\
	.rx_irq = (volatile struct mhu_rx_irq *)((reg) + 0x100u),	\
	.tx = (volatile struct mhu_doorbell *)(reg),			\
	.irq = (irq_num),						\
	.agent_id = (agent),						\
}

static const struct mhu_channel channels[CHANNELS] = {
	MHU_CH(SE_SCMI_SHMEM_BASE + 0x0000u, SE_MHU_BASE + 0x200u, 24u, 2u), /* Secure / TF-A (PSCI) */
	MHU_CH(SE_SCMI_SHMEM_BASE + 0x0800u, SE_MHU_BASE + 0x020u, 23u, 1u), /* Non-secure / Linux (OSPM) */
	MHU_CH(SE_SCMI_SHMEM_BASE + 0x1000u, SE_MHU_BASE + 0x000u, 22u, 1u), /* Notify */
};

static volatile u32 pending_channels;

enum { SHMEM_FREE = 1u, SHMEM_ERROR = 2u, SHMEM_IRQ = 1u };

static void mhu_ack(const struct mhu_channel *ch)
{
	ch->rx_irq->clear = ~0u;
	irq_ack(ch->irq);
	irq_enable(ch->irq);
}

static void mhu_ring(const struct mhu_channel *ch)
{
	ch->tx->set |= 1u;
}

static int mhu_wait_free(u32 id)
{
	volatile struct mhu_doorbell *tx = channels[id].tx;
	u32 retries = 100u;

	while (tx->status && retries) {
		delay_units(2u);
		retries--;
	}
	return retries ? 0 : -1;
}

static void mhu_isr(void *arg)
{
	const struct mhu_channel *ch = arg;
	volatile struct mhu_rx_irq *rx = ch->rx_irq;
	u32 id = (u32)(ch - channels);

	if (!(rx->status & 0x7fffffffu))
		return;
	pending_channels |= BIT(id);
	irq_disable(ch->irq);
}

void mhu_init(void)
{
	for (u32 i = 0; i < CHANNELS; i++) {
		irq_register(channels[i].irq, mhu_isr, (void *)&channels[i]);
		irq_enable(channels[i].irq);
	}
	REG(SE_MHU_BASE + 0x500u) = 1u;
	REG(SE_MHU_BASE + 0x504u) = 1u;
	REG(SE_MHU_BASE + 0x510u) = 1u;
}

void scmi_reset_state(void)
{
	u32 flags = irq_save();

	pending_channels = 0u;
	for (u32 i = 0; i < CHANNELS; i++) {
		channels[i].rx->status |= SHMEM_FREE;
		mhu_ack(&channels[i]);
	}
	irq_restore(flags);
}

int scmi_has_pending(void)
{
	return pending_channels != 0u;
}

int scmi_send_notification(u32 protocol, u32 event, const void *data, u32 size)
{
	const struct mhu_channel *ch = &channels[NOTIFY_CHANNEL];
	struct mhu_shmem *shmem = ch->shmem;

	if (size > 92u)
		return -1;
	if (mhu_wait_free(NOTIFY_CHANNEL) < 0)
		return -1;
	*(volatile u32 *)&shmem->status = 0u;
	*(volatile u32 *)&shmem->flags = SHMEM_IRQ;
	*(volatile u32 *)&shmem->packet.length = size + 4u;
	*(volatile u32 *)&shmem->packet.header =
		(event & 0xffu) | (3u << 8) | ((protocol & 0xffu) << 10);
	memcpy(shmem->packet.data, data, size);
	__asm__ volatile("fence rw, rw" ::: "memory");
	mhu_ring(ch);
	return 0;
}

int scmi_dispatch(const struct scmi_req *req, struct scmi_reply *reply,
		  const struct scmi_cmd *cmds, u32 count)
{
	u32 id = req->msg->command;
	u32 expected;

	if (id >= count || !cmds[id].handle) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	expected = cmds[id].length;
	if (expected & 0x80000000u) {
		if (req->msg->length < (expected & 0x7fffffffu)) {
			reply->status = SCMI_PROTOCOL_ERROR;
			return 0;
		}
	} else if (req->msg->length != expected) {
		reply->status = SCMI_PROTOCOL_ERROR;
		return 0;
	}
	return cmds[id].handle(req, reply);
}

static int word_reply(struct scmi_reply *reply, u32 val)
{
	*(u32 *)reply->payload = val;
	reply->length = 4u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

/* Forward protocol handlers */
static int base_proc(const struct scmi_req *req, struct scmi_reply *reply);
static int clock_proc(const struct scmi_req *req, struct scmi_reply *reply);
static int perf_proc(const struct scmi_req *req, struct scmi_reply *reply);
static int reset_proc(const struct scmi_req *req, struct scmi_reply *reply);
static int power_proc(const struct scmi_req *req, struct scmi_reply *reply);

struct scmi_protocol {
	u32 id;
	scmi_handler_t handle;
};

static const struct scmi_protocol protocols[] = {
	{ 0x10u, base_proc },
	{ 0x14u, clock_proc },
	{ 0x13u, perf_proc },
	{ 0x81u, scmi_vendor_proc },
	{ 0x15u, scmi_sensor_proc },
	{ 0x16u, reset_proc },
	{ 0x11u, power_proc },
};

static void respond(const struct mhu_channel *ch, struct scmi_reply *reply)
{
	struct mhu_shmem *rx = ch->rx;
	struct mhu_packet *pkt = &rx->packet;
	u32 max_reply = ch->rx_size - sizeof(struct mhu_shmem) - 4u;

	if (reply->status != SCMI_SUCCESS)
		reply->length = 0u;
	if (reply->length > max_reply) {
		reply->status = SCMI_PROTOCOL_ERROR;
		reply->length = 0u;
	}
	*(volatile int *)pkt->data = reply->status;
	if (reply->length && reply->payload) {
		volatile u8 *dst = pkt->data + 4u;
		const u8 *src = reply->payload;

		if (dst != src) {
			for (u32 i = 0; i < reply->length; i++)
				dst[i] = src[i];
		}
	}
	*(volatile u32 *)&pkt->length = reply->length + 8u;
	mhu_ack(ch);
	__asm__ volatile("fence rw, rw" ::: "memory");
	*(volatile u32 *)&rx->status |= SHMEM_FREE;
	__asm__ volatile("fence rw, rw" ::: "memory");
	if (*(volatile u32 *)&rx->flags & SHMEM_IRQ)
		mhu_ring(ch);
}

static void process_channel(u32 id)
{
	const struct mhu_channel *ch = &channels[id];
	struct mhu_shmem *rx = ch->rx;
	struct scmi_reply reply = { 0 };
	u32 pkt_len, payload_len, proto;
	scmi_handler_t run = NULL;

	if (*(volatile u32 *)&rx->status & SHMEM_FREE) {
		mhu_ack(ch);
		return;
	}
	pkt_len = *(volatile u32 *)&rx->packet.length;
	if (pkt_len < 4u || (pkt_len & 3u) ||
	    pkt_len - 4u > (ch->rx_size - sizeof(struct mhu_shmem)) / 2u) {
		*(volatile u32 *)&rx->status |= SHMEM_ERROR;
		reply.status = SCMI_PROTOCOL_ERROR;
		respond(ch, &reply);
		return;
	}
	payload_len = pkt_len - 4u;
	rx->packet.length = payload_len;
	proto = (rx->packet.header >> 10) & 0xffu;
	for (u32 i = 0; i < ARRAY_SIZE(protocols); i++) {
		if (protocols[i].id == proto) {
			run = protocols[i].handle;
			break;
		}
	}
	if (!run) {
		reply.status = SCMI_NOT_SUPPORTED;
	} else {
		struct scmi_req req = {
			.msg = (struct scmi_msg *)&rx->packet,
			.channel_id = id,
			.agent_id = ch->agent_id,
			.max_reply = ch->rx_size - sizeof(struct mhu_shmem) - payload_len - 4u,
		};

		reply.payload = rx->packet.data + payload_len + 4u;
		run(&req, &reply);
	}
	respond(ch, &reply);
}

void scmi_poll(void)
{
	for (u32 id = 0; id < CHANNELS; id++) {
		u32 bit = BIT(id);

		if (!(pending_channels & bit))
			continue;
		u32 flags = irq_save();

		pending_channels &= ~bit;
		irq_restore(flags);
		process_channel(id);
	}
}

/* ==================== Protocol 0x10: Base ==================== */
static const struct scmi_cmd base_cmds[8];

static int base_version(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 0x20000u);
}

static int base_attributes(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, (3u << 8) | 6u);
}

static int base_msg_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	word_reply(reply, 0u);
	if (id >= ARRAY_SIZE(base_cmds) || !base_cmds[id].handle) {
		reply->status = SCMI_NOT_FOUND;
		reply->length = 0u;
	}
	return 0;
}

static int base_vendor(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	scp_strncpy(reply->payload, "Phytium", 15u);
	((char *)reply->payload)[15] = '\0';
	reply->length = 16u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int base_subvendor(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	scp_strncpy(reply->payload, "E2000", 15u);
	((char *)reply->payload)[15] = '\0';
	reply->length = 16u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int base_revision(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 0x02050000u);
}

static int base_protocols(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 skip = req->msg->payload[0];
	u32 found = 0, count = 0;
	u8 *out = reply->payload;

	if (req->max_reply <= 4u) {
		reply->status = SCMI_PROTOCOL_ERROR;
		return 0;
	}
	if (skip >= ARRAY_SIZE(protocols) - 1u) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	for (u32 i = 0; i < ARRAY_SIZE(protocols) && count < req->max_reply - 4u; i++) {
		if (protocols[i].id == 0x10u || !protocols[i].handle)
			continue;
		if (found++ >= skip)
			out[4u + count++] = (u8)protocols[i].id;
	}
	*(u32 *)out = count;
	reply->length = (count + 7u) & ~3u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int base_agent(const struct scmi_req *req, struct scmi_reply *reply)
{
	static const char *const names[4] = { "platform", "OSPM", "PSCI", "MANAGEMENT" };
	u32 id = req->msg->payload[0];
	u32 *out = reply->payload;

	if (id == 0xffffffffu)
		id = req->agent_id;
	if (id > 3u) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	out[0] = id;
	scp_strncpy((char *)(out + 1), names[id], 15u);
	((char *)(out + 1))[15] = '\0';
	reply->length = 20u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static const struct scmi_cmd base_cmds[8] = {
	{ base_version, 0 }, { base_attributes, 0 }, { base_msg_attr, 4 },
	{ base_vendor, 0 }, { base_subvendor, 0 }, { base_revision, 0 },
	{ base_protocols, 4 }, { base_agent, 4 },
};

static int base_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	return scmi_dispatch(req, reply, base_cmds, ARRAY_SIZE(base_cmds));
}

/* ==================== Protocol 0x14: Clock ==================== */
static const char *const clock_names[4] = { "OCN", "DMU", "DC1", "DC2" };
static const struct scmi_cmd clock_cmds[8];

static int clk_version(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 0x10000u);
}

static int clk_attributes(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 4u);
}

static int clk_msg_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	word_reply(reply, 0u);
	if (id >= ARRAY_SIZE(clock_cmds) || !clock_cmds[id].handle) {
		reply->status = SCMI_NOT_FOUND;
		reply->length = 0u;
	}
	return 0;
}

static int clk_info(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	if (id >= 4u) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	word_reply(reply, 1u);
	scp_strncpy((char *)reply->payload + 4, clock_names[id], 15u);
	((char *)reply->payload)[19] = '\0';
	reply->length = 20u;
	return 0;
}

static int clk_describe_rates(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 rate_index = req->msg->payload[1];
	struct clock_range range = { .id = id + FIRST_CLOCK };
	u32 *out = reply->payload;

	if (id >= 4u) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (rate_index != 0u || req->max_reply < 28u) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	clk_get_range(&range);
	out[0] = 0x1003u;
	out[1] = range.min_hz;
	out[3] = range.max_hz;
	out[5] = range.step_hz;
	out[2] = out[4] = out[6] = 0u;
	reply->length = 28u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int clk_rate_set(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 flags = req->msg->payload[0];
	u32 id = req->msg->payload[1];

	if (id >= 4u) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if ((flags & 1u) || id == 0u) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	if (req->msg->payload[3]) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	reply->status = set_clock_rate(id + FIRST_CLOCK, req->msg->payload[2])
			? SCMI_GENERIC_ERROR : SCMI_SUCCESS;
	return 0;
}

static int clk_rate_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 khz;

	if (id >= 4u) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (read_clock_rate(id + FIRST_CLOCK, &khz)) {
		reply->status = SCMI_GENERIC_ERROR;
		return 0;
	}
	((u32 *)reply->payload)[0] = khz * 1000u;
	((u32 *)reply->payload)[1] = 0u;
	reply->length = 8u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int clk_config_set(const struct scmi_req *req, struct scmi_reply *reply)
{
	reply->status = req->msg->payload[0] >= 4u ? SCMI_NOT_FOUND : SCMI_NOT_SUPPORTED;
	return 0;
}

static const struct scmi_cmd clock_cmds[8] = {
	{ clk_version, 0 }, { clk_attributes, 0 }, { clk_msg_attr, 4 },
	{ clk_info, 4 }, { clk_describe_rates, 8 }, { clk_rate_set, 16 },
	{ clk_rate_get, 4 }, { clk_config_set, 8 },
};

static int clock_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	return scmi_dispatch(req, reply, clock_cmds, ARRAY_SIZE(clock_cmds));
}

/* ==================== Protocol 0x13: Performance ==================== */
struct perf_domain_attr {
	u32 flags;
	u32 rate_limit_us;
	u32 sustained_khz;
	u32 sustained_level;
	char name[16];
};

struct perf_level {
	u32 khz;
	u32 power;
	u32 latency_us;
};

struct perf_levels_reply {
	u32 counts;
	struct perf_level entries[];
};

static const char *const cluster_names[CLUSTERS] = { "CLUSTER0", "CLUSTER1", "CLUSTER2" };
static const struct scmi_cmd perf_cmds[10];

static int perf_version(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 0x10000u);
}

static int perf_attributes(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	u32 *out = reply->payload;

	out[0] = CLUSTERS | BIT(16);
	out[1] = out[2] = out[3] = 0u;
	reply->length = 16u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int perf_msg_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	*(u32 *)reply->payload = 0u;
	reply->length = 4u;
	reply->status = (id < ARRAY_SIZE(perf_cmds) && perf_cmds[id].handle)
			? SCMI_SUCCESS : SCMI_NOT_FOUND;
	return 0;
}

static int perf_domain_attributes(const struct scmi_req *req, struct scmi_reply *reply)
{
	struct perf_domain_attr *out = reply->payload;
	u32 id = req->msg->payload[0];
	u32 sustained;

	if (id >= CLUSTERS) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (rate_at(id, &sustained, max_level(id))) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	out->flags = ((req->agent_id == 1u || req->agent_id == 2u) ? BIT(30) : 0u) | BIT(29);
	out->rate_limit_us = 1000u;
	out->sustained_khz = sustained;
	out->sustained_level = sustained;
	scp_strncpy(out->name, cluster_names[id], sizeof(out->name) - 1u);
	out->name[sizeof(out->name) - 1u] = '\0';
	reply->length = sizeof(*out);
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int perf_describe_levels(const struct scmi_req *req, struct scmi_reply *reply)
{
	struct perf_levels_reply *out = reply->payload;
	u32 id = req->msg->payload[0];
	u32 first = req->msg->payload[1];
	u32 count, remaining;
	int total;

	if (req->max_reply < sizeof(*out) + sizeof(struct perf_level)) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	if (id >= CLUSTERS) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	total = rate_count(id);
	if (total < 0) {
		reply->status = SCMI_GENERIC_ERROR;
		return 0;
	}
	if (first >= (u32)total) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	count = (req->max_reply - sizeof(*out)) / sizeof(struct perf_level);
	if (count > (u32)total - first)
		count = (u32)total - first;
	remaining = (u32)total - first - count;
	for (u32 i = 0; i < count; i++) {
		u32 khz;

		if (rate_at(id, &khz, first + i)) {
			reply->status = SCMI_NOT_SUPPORTED;
			return 0;
		}
		out->entries[i].khz = khz;
		out->entries[i].power = power_cost(id, khz);
		out->entries[i].latency_us = 1000u;
	}
	out->counts = (remaining << 16) | (count & 0xfffu);
	reply->length = sizeof(*out) + count * sizeof(struct perf_level);
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int perf_limits_set(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	reply->status = SCMI_NOT_SUPPORTED;
	return 0;
}

static int perf_limits_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 *out = reply->payload;
	u32 id = req->msg->payload[0];
	u32 min_khz, max_khz;

	if (id >= CLUSTERS) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (rate_at(id, &min_khz, 0u) || rate_at(id, &max_khz, max_level(id))) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	out[0] = max_khz;
	out[1] = min_khz;
	reply->length = 8u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int perf_notify_limits(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	if (id >= CLUSTERS) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int perf_level_set(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	if (id >= CLUSTERS) {
		reply->status = SCMI_NOT_FOUND;
	} else if (req->agent_id != 1u && req->agent_id != 2u) {
		reply->status = SCMI_DENIED;
	} else if (set_cluster_rate(id, req->msg->payload[1]) < 0) {
		reply->status = SCMI_OUT_OF_RANGE;
	} else {
		reply->status = SCMI_SUCCESS;
	}
	return 0;
}

static int perf_level_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 khz;

	if (id >= CLUSTERS) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (read_clock_rate(id, &khz) < 0) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	return word_reply(reply, khz);
}

static const struct scmi_cmd perf_cmds[10] = {
	{ perf_version, 0 }, { perf_attributes, 0 }, { perf_msg_attr, 4 },
	{ perf_domain_attributes, 4 }, { perf_describe_levels, 8 },
	{ perf_limits_set, 12 }, { perf_limits_get, 4 },
	{ perf_level_set, 8 }, { perf_level_get, 4 },
	{ perf_notify_limits, 8 },
};

static int perf_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	return scmi_dispatch(req, reply, perf_cmds, ARRAY_SIZE(perf_cmds));
}

/* ==================== Protocol 0x16: Reset & 0x11: Power ==================== */
static const char *const domain_names[DOMAIN_COUNT] = {
	"clust0", "clust1", "clust2", "gsd", "peu", "psu",
	"lsd", "vpu", "dmu", "ocn", "sce",
};

static const struct scmi_cmd reset_cmds[6];
static const struct scmi_cmd power_cmds[6];

static int reset_version(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 0x20000u);
}

static int reset_attributes(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, DOMAIN_COUNT);
}

static int reset_msg_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	*(u32 *)reply->payload = 0u;
	reply->length = 4u;
	reply->status = (id < ARRAY_SIZE(reset_cmds) && reset_cmds[id].handle)
			? SCMI_SUCCESS : SCMI_NOT_FOUND;
	return 0;
}

static int reset_domain_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 *out = reply->payload;

	reply->length = 24u;
	if (id >= DOMAIN_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	out[0] = 0u;
	out[1] = ~0u;
	scp_strncpy((char *)(out + 2), domain_names[id], 15u);
	((char *)(out + 2))[15] = '\0';
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int reset_do(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 flags = req->msg->payload[1];
	u32 state = req->msg->payload[2];
	u32 mask = state & ~BIT(31);
	int rc;

	if (id >= DOMAIN_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (flags & 4u) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	if (!(state & BIT(31))) {
		if (mask) {
			reply->status = SCMI_GENERIC_ERROR;
			return 0;
		}
		mask = ~0u;
	}
	if (flags & 1u) {
		rc = reset_clear(id, mask);
		rc += reset_set(id, mask);
	} else if (flags & 2u) {
		rc = reset_clear(id, mask);
	} else {
		rc = reset_set(id, mask);
	}
	reply->status = rc ? SCMI_GENERIC_ERROR : SCMI_SUCCESS;
	return 0;
}

static const struct scmi_cmd reset_cmds[6] = {
	{ reset_version, 0 }, { reset_attributes, 0 }, { reset_msg_attr, 4 },
	{ reset_domain_attr, 4 }, { reset_do, 12 }, { NULL, 0 },
};

static int reset_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	return scmi_dispatch(req, reply, reset_cmds, ARRAY_SIZE(reset_cmds));
}

static int power_version(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	return word_reply(reply, 0x21000u);
}

static int power_attributes(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	u32 *out = reply->payload;

	out[0] = DOMAIN_COUNT;
	out[1] = out[2] = out[3] = 0u;
	reply->length = 16u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int power_msg_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	*(u32 *)reply->payload = 0u;
	reply->length = 4u;
	reply->status = (id < ARRAY_SIZE(power_cmds) && power_cmds[id].handle)
			? SCMI_SUCCESS : SCMI_NOT_FOUND;
	return 0;
}

static int power_domain_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 *out = reply->payload;

	if (id >= DOMAIN_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	out[0] = BIT(29);
	scp_strncpy((char *)(out + 1), domain_names[id], 15u);
	((char *)(out + 1))[15] = '\0';
	reply->length = 20u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int power_state_set(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 flags = req->msg->payload[0];
	u32 id = req->msg->payload[1];
	u32 state = req->msg->payload[2];
	u32 mask = state & 0x0fffffffu;
	int rc;

	if (flags) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	if (id >= DOMAIN_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (id == SHARED_CLUSTER) {
		if (mask > 7u) {
			reply->status = SCMI_INVALID;
			return 0;
		}
		mask = ((mask << 1) | (mask >> 2)) & 7u;
	}
	rc = (state & BIT(30)) ? request_poweron(id, mask) : request_poweroff(id, mask);
	reply->status = rc < 0 ? SCMI_INVALID : SCMI_SUCCESS;
	return 0;
}

static int power_state_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 mask;

	if (id >= DOMAIN_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	mask = read_power_domain(id);
	if (id == SHARED_CLUSTER)
		mask = ((mask >> 1) | (mask << 2)) & 7u;
	return word_reply(reply, mask & 0x0fffffffu);
}

static const struct scmi_cmd power_cmds[6] = {
	{ power_version, 0 }, { power_attributes, 0 }, { power_msg_attr, 4 },
	{ power_domain_attr, 4 }, { power_state_set, 12 }, { power_state_get, 4 },
};

static int power_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	return scmi_dispatch(req, reply, power_cmds, ARRAY_SIZE(power_cmds));
}
