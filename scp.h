/* SPDX-License-Identifier: GPL-2.0-only */
/* Common definitions and interfaces for bare-metal PE2204 RV32 SCP firmware. */
#ifndef PE2204_SCP_H
#define PE2204_SCP_H

#include <stddef.h>
#include <stdint.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define BIT(n)		(1u << (n))
#define REG(addr)	(*(volatile u32 *)(addr))
#define ARRAY_SIZE(a)	(sizeof(a) / sizeof((a)[0]))
#define UNUSED		__attribute__((unused))

/* Core MMIO helpers */
static inline u32 mmio_read_32(u32 addr)
{
	return *(volatile u32 *)addr;
}

static inline void mmio_write_32(u32 addr, u32 val)
{
	*(volatile u32 *)addr = val;
}

static inline u32 lowest_set_bit(u32 mask)
{
	return (u32)__builtin_ctz(mask);
}

/* RV32 32-bit address map (silicon verified on PE2204 V3) */
#define SE_BOOTROM_BASE		0x00000000u	/* 64 KiB Mask BootROM (mirrored at 0x90000000+) */
#define SE_SRAM_BASE		0x20000000u	/* 128 KiB RV32 SRAM (mirrored across 0x20000000..0x2fffffff) */
#define SE_SRAM_MIRROR_END	0x30000000u
#define SE_MHU_BASE		0x32a00000u	/* AP-SCP MHU mailbox */
#define SE_SCMI_SHMEM_BASE	0x32a10000u	/* 8 KiB SCMI shared memory & report SRAM */
#define SE_BOOT_SRAM_BASE	0x32a20000u	/* Boot / recovery / temperature report SRAM */
#define SE_SHARED_MISC_BASE	0x32a30000u	/* Shared alias of SE_MISC_BASE (0x40d00000) */
#define SE_TRNG_BASE		0x32a36000u	/* Hardware TRNG (ctrl +0x00, status +0x08, data +0x0c) */

/* RV32 SE local APB peripheral map (0x40000000..0x40ffffff, mirrored at 0x41000000..0x41ffffff) */
#define SE_QSPI_BASE		0x40000000u	/* Independent QSPI CoreFlash */
#define SE_PWR_BASE		0x40100000u	/* Power / Reset / Clock gating / Isolation */
#define SE_PLL_BASE		0x40200000u	/* 11 main PLLs + DMU PLL */
#define SE_AP_HANG_SLOT_START	0x40300000u	/* Unmapped/gated APB slot: reading stalls RV32 bus */
#define SE_AP_HANG_SLOT_END	0x40400000u
#define SE_AP_HANG_MIRROR_START	0x41300000u
#define SE_AP_HANG_MIRROR_END	0x41400000u
#define SE_SENSOR0_BASE		0x40400000u	/* On-die thermal sensor 0 */
#define SE_SENSOR1_BASE		0x40500000u	/* On-die thermal sensor 1 */
#define SE_EFUSE_BASE		0x40600000u	/* OTP / eFuse / secure boot status */
#define SE_EFUSE_END		0x40601000u
#define SE_EFUSE_UNLOCK_OFF	0x0900u
#define SE_EFUSE_UNLOCK_KEY	0x12344321u
#define SE_WDT0_BASE		0x40700000u	/* ARM SBSA Generic Watchdog #0 refresh */
#define SE_WDT0_CTRL		0x40701000u	/* ARM SBSA Generic Watchdog #0 control */
#define SE_INTC_BASE		0x40800000u	/* RV32 local interrupt controller */
#define SE_SYS_BASE		0x40900000u	/* SE system control (+0xf000 aux status) */
#define SE_TIMER_BASE		0x40901010u	/* 4x 32-bit 300 MHz local counters (TIMERS[0..3]) */
#define SE_UART_BASE		0x40a00000u	/* ARM PL011 r1p5 (SE_UART) */
#define SE_I2C_BASE		0x40b00000u	/* Synopsys DW I2C/SMBus v1.15a (-0x20 shift, SMBus ext at +0xa8..+0xb8) */
#define SE_GPIO0_BASE		0x40c00000u	/* Synopsys DW APB GPIO v2.08a bank 0 */
#define SE_GPIO1_BASE		0x40c08000u	/* Synopsys DW APB GPIO v2.08a bank 1 */
#define SE_MISC_BASE		0x40d00000u	/* SE board/security block (128 KiB stride, aliased at 0x32a30000) */
#define SE_BOARD_BLOCK_BASE	0x40d03000u	/* TrustEngine (TE) SM2/hash crypto & board security block */
#define SE_WDT1_BASE		0x40e00000u	/* ARM SBSA Generic Watchdog #1 refresh */
#define SE_WDT1_CTRL		0x40e01000u	/* ARM SBSA Generic Watchdog #1 control */
#define SE_SLOT_F_BASE		0x40f00000u	/* SE 128-bit hardware PUF/HUK block (+0x00..+0x3c) */
#define SE_CODE_WIN_BASE	0x42000000u	/* Boot/Code AXI window selector (maps 0x60000000+) */

/* Hardware TRNG register offsets (relative to SE_TRNG_BASE) */
#define SE_TRNG_CTRL_OFF	0x0000u
#define SE_TRNG_STATUS_OFF	0x0008u
#define SE_TRNG_DATA_OFF	0x000cu

/* SE_SYS auxiliary status offset */
#define SE_SYS_AUX_STATUS_OFF	0xf000u

/* SE_INTC (0x40800000) silicon-verified peripheral IRQ numbers */
#define SE_TIMER1_IRQ		12u		/* TIMERS[1] (0x40901020) */
#define SE_WDT0_WS0_IRQ		13u		/* SE_WDT0 stage-1 (WS0) timeout */
#define SE_UART_IRQ		14u		/* SE_UART (0x40a00000, PL011) */
#define SE_I2C_IRQ		17u		/* SE_I2C/SMBus (0x40b00000, DW I2C) */

/* SBSA Generic Watchdog register offsets (relative to refresh/control frame) */
#define SBSA_WDT_WRR_OFF	0x0000u
#define SBSA_WDT_WCS_OFF	0x0000u
#define SBSA_WDT_WOR_OFF	0x0008u
#define SBSA_WDT_WCVL_OFF	0x0010u
#define SBSA_WDT_WCVH_OFF	0x0014u
#define SBSA_WDT_IIDR_OFF	0x0fccu

/* SE_I2C/SMBus (Synopsys DW I2C v1.15a with PE2204 -0x20 register offset shift) */
#define SE_I2C_CON_OFF			0x0000u
#define SE_I2C_TAR_OFF			0x0004u
#define SE_I2C_DATA_CMD_OFF		0x0010u
#define SE_I2C_RAW_INTR_STAT_OFF	0x0034u
#define SE_I2C_CLR_INTR_OFF		0x0040u
#define SE_I2C_ENABLE_OFF		0x006cu
#define SE_I2C_STATUS_OFF		0x0070u
#define SE_I2C_TX_ABRT_SOURCE_OFF	0x0080u
#define SE_I2C_ENABLE_STATUS_OFF	0x009cu
#define SE_I2C_SMBCLK_LOW_MEXT_OFF	0x00a8u
#define SE_I2C_SMBCLK_LOW_TIMEOUT_OFF	0x00acu
#define SE_I2C_SMBCLK_STUCK_TIMEOUT_OFF	0x00b0u
#define SE_I2C_SMBDAT_STUCK_TIMEOUT_OFF	0x00b4u
#define SE_I2C_SMBCLK_LOW_SEXT_OFF	0x00b8u
#define SE_I2C_COMP_PARAM_1_OFF		0x00d4u
#define SE_I2C_COMP_VERSION_OFF		0x00d8u
#define SE_I2C_COMP_TYPE_OFF		0x00dcu

/* SE_SLOT_F (128-bit hardware key/PUF/security engine at 0x40f00000) */
#define SE_SLOT_F_CTRL_OFF		0x0000u
#define SE_SLOT_F_CLEAR_OFF		0x0004u
#define SE_SLOT_F_TRIG_STAT_OFF		0x0008u
#define SE_SLOT_F_OUT0_OFF		0x0030u

/* SE_GPIO (Synopsys DW APB GPIO v2.08a) */
#define SE_GPIO_VER_ID_OFF	0x006cu

/* RV32 128 MiB system address window (0x43000000 selector -> 0xc0000000+) */
#define SCP_WINDOW_SELECT_BASE	0x43000000u
#define SCP_WINDOW_SHIFT	27u
#define SCP_WINDOW_MASK		((1u << SCP_WINDOW_SHIFT) - 1u)
#define SCP_WINDOW_BASE(n)	(((0xc0000000u >> SCP_WINDOW_SHIFT) + (n)) << SCP_WINDOW_SHIFT)

static inline u32 window_read(u32 index, u64 address)
{
	u32 low = (u32)address;
	u32 high = (u32)(address >> 32);
	u32 page = (high << (32u - SCP_WINDOW_SHIFT)) | (low >> SCP_WINDOW_SHIFT);
	u32 offset = low & SCP_WINDOW_MASK;
	u32 mstatus, value;

	__asm__ volatile("csrrci %0, mstatus, 8" : "=r"(mstatus) :: "memory");
	mmio_write_32(SCP_WINDOW_SELECT_BASE + 4u * index, page);
	value = mmio_read_32(SCP_WINDOW_BASE(index) + offset);
	if (mstatus & 8u)
		__asm__ volatile("csrsi mstatus, 8" ::: "memory");
	return value;
}

static inline void window_write(u32 index, u64 address, u32 value)
{
	u32 low = (u32)address;
	u32 high = (u32)(address >> 32);
	u32 page = (high << (32u - SCP_WINDOW_SHIFT)) | (low >> SCP_WINDOW_SHIFT);
	u32 offset = low & SCP_WINDOW_MASK;
	u32 mstatus;

	__asm__ volatile("csrrci %0, mstatus, 8" : "=r"(mstatus) :: "memory");
	mmio_write_32(SCP_WINDOW_SELECT_BASE + 4u * index, page);
	mmio_write_32(SCP_WINDOW_BASE(index) + offset, value);
	if (mstatus & 8u)
		__asm__ volatile("csrsi mstatus, 8" ::: "memory");
}

/* Interrupt control */
static inline u32 irq_save(void)
{
	u32 mstatus;

	__asm__ volatile("csrrci %0, mstatus, 8" : "=r"(mstatus) :: "memory");
	return mstatus;
}

static inline void irq_restore(u32 mstatus)
{
	if (mstatus & 8u)
		__asm__ volatile("csrsi mstatus, 8" ::: "memory");
}

static inline void enable_interrupts(void)
{
	__asm__ volatile("csrsi mstatus, 8" ::: "memory");
}

static inline void disable_interrupts(void)
{
	__asm__ volatile("csrci mstatus, 8" ::: "memory");
}

/* SCMI status codes */
enum scmi_status {
	SCMI_SUCCESS        = 0,
	SCMI_NOT_SUPPORTED  = -1,
	SCMI_INVALID        = -2,
	SCMI_DENIED         = -3,
	SCMI_NOT_FOUND      = -4,
	SCMI_OUT_OF_RANGE   = -5,
	SCMI_GENERIC_ERROR  = -8,
	SCMI_PROTOCOL_ERROR = -10,
};

#define SCMI_MIN_LEN(n)		((n) | 0x80000000u)

struct scmi_msg {
	u32 length;
	u32 command  : 8;
	u32 type     : 2;
	u32 protocol : 8;
	u32 token    : 10;
	u32 reserved : 4;
	u32 payload[];
};

struct scmi_req {
	struct scmi_msg *msg;
	u32 channel_id;
	u32 agent_id;
	u32 max_reply;
};

struct scmi_reply {
	void *payload;
	u32 length;
	int status;
};

typedef int (*scmi_handler_t)(const struct scmi_req *req, struct scmi_reply *reply);

struct scmi_cmd {
	scmi_handler_t handle;
	u32 length;
};

struct clock_range {
	u32 id;
	u32 min_hz;
	u32 max_hz;
	u32 step_hz;
};

struct sleep_request {
	u32 mode;
	u32 sources;
	u32 pins;
};

/* early.c */
void scp_early(void);

/* vectors.S */
extern void scp_vectors(void);

/* main.c */
void scp_main(void);
void scp_irq_handler(u32 irq);
u32 scp_exception_handler(u32 cause, u32 epc);
void irq_register(u32 irq, void (*handler)(void *), void *arg);
void irq_enable(u32 irq);
void irq_disable(u32 irq);
void irq_ack(u32 irq);
void delay_units(u32 us);
void se_clock_refresh_mhz(void);
u32 get_tick_count(void);
u32 get_boot_mode(void);
void console_puts(const char *s);
void console_hex(u32 val);
void resume_system(void);
void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
char *scp_strncpy(char *dst, const char *src, u32 n);

/* scmi.c */
void mhu_init(void);
void scmi_reset_state(void);
int scmi_has_pending(void);
void scmi_poll(void);
int scmi_dispatch(const struct scmi_req *req, struct scmi_reply *reply,
		  const struct scmi_cmd *cmds, u32 count);
int scmi_send_notification(u32 protocol, u32 event, const void *data, u32 size);

/* clock.c */
void clock_init(void);
int dc_has_pending(void);
void dc_reset_state(void);
void dc_rearm(void);
int read_clock_rate(u32 id, u32 *khz);
int set_clock_rate(u32 id, u32 hz);
int set_cluster_rate(u32 cluster, u32 khz);
int rate_count(u32 cluster);
int rate_at(u32 cluster, u32 *khz, u32 index);
u32 max_level(u32 cluster);
u32 power_cost(u32 cluster, u32 khz);
int clk_get_range(struct clock_range *range);

/* power.c */
void power_init(void);
void power_reset_state(u32 boot_mpidr);
int power_has_pending(void);
void power_poll(void);
u32 read_power_domain(u32 id);
int request_poweron(u32 id, u32 request);
int request_poweroff(u32 id, u32 request);
int check_poweroff(u32 id, u32 request);
int pack_power_states(u32 *result);
int set_power_state(u32 id, u32 state);
void poweron_only_one_core(u32 mpidr);
int prepare_sleep(struct sleep_request *sleep);
int apply_isolation(const u32 *words, int count);
int restore_lsd_configuration(void);
int gpio_init_as_int(u32 pin);
int gpio_clr_int(u32 pin);
u32 gpio_get_int(u32 pin);
int gpio_rw(u32 write, u32 pin, u32 high);
void configure_pad_zero(void);

/* reset.c */
void init_reset_irqs(void);
void init_reset_key(void);
void reset_key_poll(void);
int reset_set(u32 id, u32 request);
int reset_clear(u32 id, u32 request);
void reset_device_line(u8 bit, int device);
void set_cpu_entry(u64 address);
void get_cpu_entry(u64 *address);
void release_cpu(u32 mpidr);
void system_reset(u32 cause);
void restart_application_cpus(void);
void restore_boot_mode(void);

/* thermal.c */
void thermal_init(void);
void thermal_tick(void);
void set_sensor_control(void);
int read_millidegrees(u32 sensor);
int scmi_sensor_proc(const struct scmi_req *req, struct scmi_reply *reply);

/* vendor.c */
int scmi_vendor_proc(const struct scmi_req *req, struct scmi_reply *reply);
void clear_power_state(void);

#endif
