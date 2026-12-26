// SPDX-License-Identifier: GPL-2.0-only
/* PE2204 PVT thermal sensors, calibration, and SCMI Sensor protocol (0x15). */
#include "scp.h"

#define EFUSE_SENSOR0_TRIM	(SE_EFUSE_BASE + 0x40u)
#define EFUSE_SENSOR1_TRIM	(SE_EFUSE_BASE + 0x44u)
#define THERMAL_IRQ_CTRL_REG	(SE_SYS_BASE + 0x04u)
#define THERMAL_IRQ_ENABLE	0x23u
#define TEMPERATURE_REPORT	(*(volatile int *)(SE_BOOT_SRAM_BASE + 0xf008u))

#define SENSOR_STATE_MASK	0x0fu
#define SENSOR_STATE_IDLE	0u
#define SENSOR_STATE_READY	2u
#define SENSOR_CMD_ENABLE	4u
#define SENSOR_CMD_RESET	5u
#define SENSOR_CMD_START	7u
#define SENSOR_CTRL_AUTO	0x300u
#define SENSOR_CTRL_REARM	0x200u
#define SENSOR_ALL_CHANNELS	0x0fu
#define SENSOR_RETRIES		255u
#define SENSOR_SAMPLE_MASK	0xfffu
#define SENSOR_ZERO_CODE	2720
#define SENSOR_SLOPE_NUM	100
#define SENSOR_SLOPE_DEN	223

#define SENSOR_COUNT		2u
#define TRIPS_PER_SENSOR	2u
#define SENSOR_ENABLED		1u
#define TRIP_NOTIFY		2u
#define NO_EVENT		(-1)
#define RISING			1u
#define FALLING			2u

struct calibration {
	u16 magnitude;
	u16 reserved : 14;
	u16 negative : 1;
	u16 valid : 1;
};

struct sensor_regs {
	u32 command;
	u32 request;
	u32 channels;
	u32 control;
	u32 reserved[3];
	u32 counter;
	u32 status;
	u32 sample;
};

static volatile struct sensor_regs *const sensor_regs[SENSOR_COUNT] = {
	(volatile struct sensor_regs *)SE_SENSOR0_BASE,
	(volatile struct sensor_regs *)SE_SENSOR1_BASE,
};

static int temperature_offset(u32 sensor)
{
	volatile const struct calibration *trim =
		(volatile const struct calibration *)(sensor ? EFUSE_SENSOR1_TRIM
							     : EFUSE_SENSOR0_TRIM);

	if (!trim->valid)
		return 0;
	return trim->negative ? -(int)trim->magnitude : (int)trim->magnitude;
}

static void request_sample(volatile struct sensor_regs *regs)
{
	u32 retries = SENSOR_RETRIES;

	while ((regs->request & 1u) && retries)
		retries--;
	regs->request = 1u;
}

static void configure_sensor(volatile struct sensor_regs *regs)
{
	u32 retries = SENSOR_RETRIES;

	while ((regs->status & SENSOR_STATE_MASK) != SENSOR_STATE_READY &&
	       (regs->status & SENSOR_STATE_MASK) != SENSOR_STATE_IDLE && retries)
		retries--;
	retries = SENSOR_RETRIES;
	regs->command = SENSOR_CMD_RESET;
	while ((regs->status & SENSOR_STATE_MASK) != SENSOR_STATE_IDLE && retries)
		retries--;
	retries = SENSOR_RETRIES;
	regs->command = SENSOR_CMD_ENABLE;
	while ((regs->status & SENSOR_STATE_MASK) != SENSOR_STATE_READY && retries)
		retries--;
	regs->control |= SENSOR_CTRL_AUTO;
	regs->counter = 0u;
	regs->channels = SENSOR_ALL_CHANNELS;
	regs->command = SENSOR_CMD_START;
}

void thermal_init(void)
{
	configure_sensor(sensor_regs[0]);
	configure_sensor(sensor_regs[1]);
	request_sample(sensor_regs[0]);
	request_sample(sensor_regs[1]);
	REG(THERMAL_IRQ_CTRL_REG) = THERMAL_IRQ_ENABLE;
}

void set_sensor_control(void)
{
	sensor_regs[0]->control |= SENSOR_CTRL_REARM;
	sensor_regs[1]->control |= SENSOR_CTRL_REARM;
}

int read_millidegrees(u32 sensor)
{
	int raw = (int)(sensor_regs[sensor]->sample & SENSOR_SAMPLE_MASK);
	int degrees = (raw - SENSOR_ZERO_CODE) * SENSOR_SLOPE_NUM / SENSOR_SLOPE_DEN -
		      temperature_offset(sensor);

	TEMPERATURE_REPORT = degrees * 1000;
	return degrees * 1000;
}

/* ==================== SCMI Sensor Protocol (0x15) ==================== */
struct trip {
	u8 edges;
	u8 wait_falling;
	u8 active;
	int threshold;
};

struct trip_sensor {
	u32 flags;
	struct trip trips[TRIPS_PER_SENSOR];
};

struct trip_event {
	u32 agent_id;
	u32 sensor_id;
	u32 point : 8;
	u32 reserved : 8;
	u32 direction : 1;
	u32 upper : 15;
};

_Static_assert(sizeof(struct trip_event) == 12, "SCMI trip event size");

struct sensor_desc {
	u32 id;
	u32 attr_low;
	u32 attr_high;
	char name[16];
};

static const struct sensor_desc sensor_descs[SENSOR_COUNT] = {
	{ 0, TRIPS_PER_SENSOR, 2, "TS0" },
	{ 1, TRIPS_PER_SENSOR, 2, "TS1" },
};

static struct trip_sensor sensors[SENSOR_COUNT];

void thermal_tick(void)
{
	struct trip_event ev = { 0 };

	for (u32 id = 0; id < SENSOR_COUNT; id++) {
		struct trip_sensor *s = &sensors[id];
		int degrees;

		if (!(s->flags & SENSOR_ENABLED) || !(s->flags & TRIP_NOTIFY))
			continue;
		degrees = read_millidegrees(id) / 1000;
		ev.sensor_id = id;
		for (u32 i = 0; i < TRIPS_PER_SENSOR; i++) {
			struct trip *t = &s->trips[i];
			int dir = NO_EVENT;

			if (!t->active)
				continue;
			if (!t->wait_falling) {
				if (degrees >= t->threshold) {
					t->wait_falling = 1;
					if (t->edges & RISING)
						dir = 1;
				}
			} else if (degrees <= t->threshold) {
				t->wait_falling = 0;
				if (t->edges & FALLING)
					dir = 0;
			}
			if (dir != NO_EVENT) {
				ev.point = i;
				ev.direction = (u32)dir;
				scmi_send_notification(0x15u, 0u, &ev, sizeof(ev));
			}
		}
	}
}

static const struct scmi_cmd sensor_cmds[12];

static int sensor_version(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	*(u32 *)reply->payload = 0x20000u;
	reply->length = 4u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_attributes(const struct scmi_req *req UNUSED, struct scmi_reply *reply)
{
	u32 *out = reply->payload;

	out[0] = SENSOR_COUNT;
	out[1] = out[2] = out[3] = 0u;
	reply->length = 16u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_msg_attr(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	*(u32 *)reply->payload = 0u;
	reply->length = 4u;
	if (id >= ARRAY_SIZE(sensor_cmds))
		reply->status = SCMI_NOT_FOUND;
	else if (!sensor_cmds[id].handle)
		reply->status = SCMI_NOT_SUPPORTED;
	else
		reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_desc_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 first = req->msg->payload[0];
	u32 *out = reply->payload;
	struct sensor_desc *dst = (struct sensor_desc *)(out + 1);
	u32 returned;

	if (first >= SENSOR_COUNT) {
		reply->status = SCMI_INVALID;
		reply->length = 4u;
		return 0;
	}
	returned = SENSOR_COUNT - first;
	out[0] = returned & 0xfffu;
	for (u32 i = 0; i < returned; i++)
		dst[i] = sensor_descs[first + i];
	reply->length = 4u + returned * sizeof(struct sensor_desc);
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_trip_notify(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 flags = req->msg->payload[1];

	if (id >= SENSOR_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (flags & 1u)
		sensors[id].flags |= TRIP_NOTIFY;
	else
		sensors[id].flags &= ~TRIP_NOTIFY;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_trip_config(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 cfg = req->msg->payload[1];
	u32 point = (cfg >> 4) & 0xffu;
	struct trip_sensor *s;
	struct trip *t;

	if (id >= SENSOR_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (point >= TRIPS_PER_SENSOR) {
		reply->status = SCMI_INVALID;
		return 0;
	}
	s = &sensors[id];
	t = &s->trips[point];
	t->edges = (u8)(cfg & 3u);
	t->threshold = (int)req->msg->payload[2];
	t->wait_falling = 0;
	t->active = 1;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_reading_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 flags = req->msg->payload[1];
	int *out = reply->payload;
	int sample;

	if (id >= SENSOR_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (flags & 1u) {
		reply->status = SCMI_NOT_SUPPORTED;
		return 0;
	}
	sample = read_millidegrees(id);
	out[0] = sample / 1000;
	out[1] = sample >= 0 ? 0 : -1;
	reply->length = 8u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_config_get(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];

	if (id >= SENSOR_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	*(u32 *)reply->payload = sensors[id].flags & SENSOR_ENABLED;
	reply->length = 4u;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static int sensor_config_set(const struct scmi_req *req, struct scmi_reply *reply)
{
	u32 id = req->msg->payload[0];
	u32 flags = req->msg->payload[1];

	if (id >= SENSOR_COUNT) {
		reply->status = SCMI_NOT_FOUND;
		return 0;
	}
	if (flags & 1u)
		sensors[id].flags |= SENSOR_ENABLED;
	else
		sensors[id].flags &= ~SENSOR_ENABLED;
	reply->status = SCMI_SUCCESS;
	return 0;
}

static const struct scmi_cmd sensor_cmds[12] = {
	[0]  = { sensor_version, 0 },
	[1]  = { sensor_attributes, 0 },
	[2]  = { sensor_msg_attr, 4 },
	[3]  = { sensor_desc_get, 4 },
	[4]  = { sensor_trip_notify, 8 },
	[5]  = { sensor_trip_config, 16 },
	[6]  = { sensor_reading_get, 8 },
	[9]  = { sensor_config_get, 4 },
	[10] = { sensor_config_set, 8 },
};

int scmi_sensor_proc(const struct scmi_req *req, struct scmi_reply *reply)
{
	return scmi_dispatch(req, reply, sensor_cmds, ARRAY_SIZE(sensor_cmds));
}
