// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Host tests for the RISC-V trace stream capture                        *
 *   Copyright (C) 2026 Espressif Systems Ltd.                             *
 ***************************************************************************/

/*
 * The production sources are compiled into this test, which provides the target access, firmware calls,
 * timers and logging they use. A simulated target holds the debug stubs table, the RVOC and RVTS descriptors
 * and the trace banks. A firmware model runs the start and stop functions and publishes banks. Faults are
 * injected into target reads and writes, and into the trace file writes and flushes.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

#include "../esp_riscv_trace_desc.c"

static size_t sim_fwrite(const void *buf, size_t size, size_t count, FILE *file);
static int sim_fflush(FILE *file);

#define fwrite sim_fwrite
#define fflush sim_fflush
#include "../esp_riscv_trace_file.c"
#undef fwrite
#undef fflush

#include "../esp_riscv_trace.c"

#include <helper/nvp.c>

#define SIM_MEM_BASE 0x40800000u
#define SIM_MEM_SIZE 0x2000u
#define SIM_STUBS_ADDR SIM_MEM_BASE
#define SIM_RVOC_ADDR (SIM_MEM_BASE + 0x100)
#define SIM_RVTS_ADDR (SIM_MEM_BASE + 0x200)
#define SIM_RVTS_CORES_ADDR (SIM_MEM_BASE + 0x240)
#define SIM_SHA_ADDR (SIM_MEM_BASE + 0x300)
#define SIM_PARAMS_ADDR (SIM_MEM_BASE + 0x340)
#define SIM_TRAMP_ADDR (SIM_MEM_BASE + 0x400)
#define SIM_STACK_ADDR (SIM_MEM_BASE + 0x800)
#define SIM_BANKS_ADDR (SIM_MEM_BASE + 0x1000)
#define SIM_BANK_SIZE 64
#define SIM_BANKS_SIZE (ESP_RISCV_TRACE_MAX_CORES * RVOC_BANK_COUNT * SIM_BANK_SIZE)
/* A full bank leaves out the last word, which the encoder overwrites */
#define SIM_FULL_LEN (SIM_BANK_SIZE - 4)
#define SIM_PART_LEN 20
#define SIM_START_FUNC 0x42000100u
#define SIM_STOP_FUNC 0x42000200u
#define SIM_MAX_FAULTS 4
#define SIM_MAX_RESULTS 4
#define SIM_MAX_ACKS 16
#define SIM_MAX_RECS 32

#define SIM_RVOC_CORE(core) (SIM_RVOC_ADDR + RVOC_HDR_SIZE + (core) * RVOC_CORE_SIZE)
#define SIM_RVTS_CORE(core) (SIM_RVTS_CORES_ADDR + (core) * RVTS_CORE_DESC_SIZE)
#define SIM_BANK_ADDR(core, bank) (SIM_BANKS_ADDR + ((core) * RVOC_BANK_COUNT + (bank)) * SIM_BANK_SIZE)

struct sim_fault {
	uint32_t addr;
	uint32_t size;
	bool write;
	unsigned int skip; /* Accesses that succeed before the fault */
	int count;         /* Accesses left to fail, -1 for every access, 0 when unused */
};

struct sim_ack {
	unsigned int core;
	uint32_t seq;
	bool ok;
};

static struct {
	uint8_t mem[SIM_MEM_SIZE];
	struct target target;
	struct esp_riscv_common esp_riscv;
	struct esp_algorithm_hw algo_hw;
	unsigned int cores;
	struct sim_fault faults[SIM_MAX_FAULTS];
	int32_t stop_results[SIM_MAX_RESULTS]; /* Results of the next stop calls, then RVOC_ERR_OK */
	unsigned int stop_result_count;
	unsigned int stop_result_next;
	uint32_t stop_publish_len;             /* Bytes the stop publishes in the bank in use, 0 for none */
	void (*on_resume)(void);               /* Firmware activity at the next resume */
	bool fw_gone;                          /* The firmware panicked or the target reset */
	unsigned int start_calls;
	unsigned int stop_calls;
	unsigned int resumes;
	unsigned int gdb_halts;
	int gdb_pause;
	bool halt_fails;                       /* The next halt fails */
	void (*on_halt)(void);                 /* Event handler activity at the next halt */
	unsigned int bank_reads;
	bool file_limited;                     /* The next trace file write past file_room bytes is cut short */
	size_t file_room;
	bool flush_fails;                      /* The next trace file flush fails */
	struct sim_ack acks[SIM_MAX_ACKS];
	unsigned int ack_count;
	int (*poll_cb)(void *priv);
	unsigned int poll_ms;
	int64_t now_ms;
	char out[1024];
	char log[8192];
} sim;

static const char *test_name;
static bool test_failed;
static char test_path[512];

static bool expect(bool ok, const char *what, const char *file, int line)
{
	if (!ok) {
		fprintf(stderr, "%s:%d: %s: check failed: %s\n", file, line, test_name, what);
		test_failed = true;
	}
	return ok;
}

#define EXPECT(cond) expect((cond), #cond, __FILE__, __LINE__)
#define CHECK(cond) do { if (!EXPECT(cond)) return; } while (0)

static void append(char *buf, size_t size, const char *format, va_list ap)
{
	size_t len = strlen(buf);
	if (len + 1 < size)
		vsnprintf(buf + len, size - len, format, ap);
}

static void append_text(char *buf, size_t size, const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	append(buf, size, format, ap);
	va_end(ap);
}

static uint8_t *sim_mem(target_addr_t addr, uint32_t size)
{
	if (addr < SIM_MEM_BASE || size > SIM_MEM_SIZE || addr - SIM_MEM_BASE > SIM_MEM_SIZE - size)
		return NULL;
	return &sim.mem[addr - SIM_MEM_BASE];
}

static void sim_put_u8(uint32_t addr, uint8_t value)
{
	*sim_mem(addr, 1) = value;
}

static void sim_put_u16(uint32_t addr, uint16_t value)
{
	h_u16_to_le(sim_mem(addr, 2), value);
}

static void sim_put_u32(uint32_t addr, uint32_t value)
{
	h_u32_to_le(sim_mem(addr, 4), value);
}

static uint8_t sim_get_u8(uint32_t addr)
{
	return *sim_mem(addr, 1);
}

static uint16_t sim_get_u16(uint32_t addr)
{
	return le_to_h_u16(sim_mem(addr, 2));
}

static uint32_t sim_get_u32(uint32_t addr)
{
	return le_to_h_u32(sim_mem(addr, 4));
}

static uint8_t sim_pattern(unsigned int core, uint32_t seq, uint32_t i)
{
	return (uint8_t)(core * 101 + seq * 13 + i + 1);
}

/* Ends a snapshot update, leaving write_seq even */
static void sim_snapshot_updated(void)
{
	sim_put_u32(SIM_RVTS_ADDR + RVTS_OFF_WRITE_SEQ, (sim_get_u32(SIM_RVTS_ADDR + RVTS_OFF_WRITE_SEQ) | 1) + 1);
}

static void sim_fw_start(uint32_t core_mask, uint32_t mode, uint32_t tag)
{
	sim_put_u16(SIM_RVOC_ADDR + RVOC_HDR_OFF_SESSION_TAG, tag);
	for (unsigned int core = 0; core < sim.cores; core++) {
		if (!(core_mask & BIT(core)))
			continue;
		uint32_t entry = SIM_RVOC_CORE(core);
		for (unsigned int b = 0; b < RVOC_BANK_COUNT; b++) {
			sim_put_u32(entry + RVOC_CORE_OFF_BANK_LEN + b * 4, 0);
			sim_put_u32(entry + RVOC_CORE_OFF_BANK_SEQ + b * 4, 0);
		}
		sim_put_u32(entry + RVOC_CORE_OFF_SEQ, 0);
		sim_put_u32(entry + RVOC_CORE_OFF_ACK_SEQ, 0);
		sim_put_u8(entry + RVOC_CORE_OFF_MODE, mode);
		sim_put_u8(entry + RVOC_CORE_OFF_STATE, mode == RVOC_MODE_STREAM ? RVOC_STATE_STREAMING : RVOC_STATE_LOOPING);
		sim_put_u8(entry + RVOC_CORE_OFF_ERROR, RVOC_CORE_ERR_NONE);
		sim_put_u8(entry + RVOC_CORE_OFF_ACTIVE_BANK, 0);
		sim_put_u8(SIM_RVTS_CORE(core) + RVTS_CORE_OFF_STATE, RVTS_STATE_CAPTURING);
	}
	sim_snapshot_updated();
}

/* Writes len pattern bytes to the bank in use of a core and publishes it as seq. bank_len may exceed the bank. */
static void sim_fw_publish_seq(unsigned int core, uint32_t seq, uint32_t len)
{
	uint32_t entry = SIM_RVOC_CORE(core);
	uint8_t b = sim_get_u8(entry + RVOC_CORE_OFF_ACTIVE_BANK);
	for (uint32_t i = 0; i < len && i < SIM_BANK_SIZE; i++)
		sim_put_u8(SIM_BANK_ADDR(core, b) + i, sim_pattern(core, seq, i));
	sim_put_u32(entry + RVOC_CORE_OFF_BANK_LEN + b * 4, len);
	sim_put_u32(entry + RVOC_CORE_OFF_BANK_SEQ + b * 4, seq);
	sim_put_u32(entry + RVOC_CORE_OFF_SEQ, seq);
	sim_put_u8(entry + RVOC_CORE_OFF_ACTIVE_BANK, b ^ 1);
}

static void sim_fw_publish(unsigned int core, uint32_t len)
{
	sim_fw_publish_seq(core, sim_get_u32(SIM_RVOC_CORE(core) + RVOC_CORE_OFF_SEQ) + 1, len);
}

static void sim_fw_stop(uint32_t core_mask)
{
	for (unsigned int core = 0; core < sim.cores; core++) {
		uint32_t entry = SIM_RVOC_CORE(core);
		if (!(core_mask & BIT(core)) || sim_get_u8(entry + RVOC_CORE_OFF_STATE) != RVOC_STATE_STREAMING)
			continue;
		if (sim.stop_publish_len)
			sim_fw_publish(core, sim.stop_publish_len);
		sim_put_u8(entry + RVOC_CORE_OFF_STATE, RVOC_STATE_STOPPED);
		sim_put_u8(SIM_RVTS_CORE(core) + RVTS_CORE_OFF_STATE, RVTS_STATE_STOPPED);
	}
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_CAPTURE_REASON, RVTS_REASON_EXPLICIT_STOP);
	sim_snapshot_updated();
}

/* Like the ESP-IDF panic handler with OpenOCD attached: it publishes the bank in use of each streaming core,
 * freezes the capturing cores in the snapshot, then marks the streaming cores STOPPED, and the target halts at
 * the panic breakpoint. */
static void sim_fw_panic(void)
{
	uint32_t streaming = 0;
	for (unsigned int core = 0; core < sim.cores; core++) {
		if (sim_get_u8(SIM_RVOC_CORE(core) + RVOC_CORE_OFF_STATE) == RVOC_STATE_STREAMING) {
			sim_fw_publish(core, SIM_PART_LEN);
			streaming |= BIT(core);
		}
		if (sim_get_u8(SIM_RVTS_CORE(core) + RVTS_CORE_OFF_STATE) == RVTS_STATE_CAPTURING)
			sim_put_u8(SIM_RVTS_CORE(core) + RVTS_CORE_OFF_STATE, RVTS_STATE_FROZEN);
	}
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_CAPTURE_REASON, RVTS_REASON_PANIC);
	sim_snapshot_updated();
	for (unsigned int core = 0; core < sim.cores; core++) {
		if (streaming & BIT(core))
			sim_put_u8(SIM_RVOC_CORE(core) + RVOC_CORE_OFF_STATE, RVOC_STATE_STOPPED);
	}
	sim.fw_gone = true;
	sim.target.state = TARGET_HALTED;
}

/* The hart reports the reset, and the rebooted firmware sets up idle descriptors */
static void sim_fw_reset(void)
{
	sim.esp_riscv.reset_count++;
	sim.fw_gone = true;
	sim_put_u16(SIM_RVOC_ADDR + RVOC_HDR_OFF_SESSION_TAG, RVOC_SESSION_TAG_NONE);
	for (unsigned int core = 0; core < sim.cores; core++) {
		sim_put_u32(SIM_RVOC_CORE(core) + RVOC_CORE_OFF_SEQ, 0);
		sim_put_u8(SIM_RVOC_CORE(core) + RVOC_CORE_OFF_STATE, RVOC_STATE_IDLE);
		sim_put_u8(SIM_RVTS_CORE(core) + RVTS_CORE_OFF_STATE, RVTS_STATE_READY);
	}
}

static void sim_fw_snapshot_busy(void)
{
	sim_put_u32(SIM_RVTS_ADDR + RVTS_OFF_WRITE_SEQ, sim_get_u32(SIM_RVTS_ADDR + RVTS_OFF_WRITE_SEQ) | 1);
}

static void sim_fault(uint32_t addr, uint32_t size, bool write, unsigned int skip, int count)
{
	for (unsigned int i = 0; i < SIM_MAX_FAULTS; i++) {
		if (sim.faults[i].count == 0) {
			sim.faults[i] = (struct sim_fault){
				.addr = addr, .size = size, .write = write, .skip = skip, .count = count
			};
			return;
		}
	}
	EXPECT(!"too many faults");
}

static void sim_fault_snapshot(void)
{
	sim_fault(SIM_RVTS_ADDR, RVTS_DESC_SIZE, false, 0, -1);
}

/* The frozen snapshot reads once after the panic, then its core descriptors cannot be read */
static void sim_fw_panic_then_snapshot_fails(void)
{
	sim_fw_panic();
	sim_fault(SIM_RVTS_CORES_ADDR, sim.cores * RVTS_CORE_DESC_SIZE, false, 1, -1);
}

static bool sim_fault_hit(target_addr_t addr, uint32_t size, bool write)
{
	for (unsigned int i = 0; i < SIM_MAX_FAULTS; i++) {
		struct sim_fault *f = &sim.faults[i];
		if (f->count == 0 || f->write != write || addr >= f->addr + f->size || f->addr >= addr + size)
			continue;
		if (f->skip) {
			f->skip--;
			return false;
		}
		if (f->count > 0)
			f->count--;
		return true;
	}
	return false;
}

static void sim_stop_result(int32_t ret)
{
	if (EXPECT(sim.stop_result_count < SIM_MAX_RESULTS))
		sim.stop_results[sim.stop_result_count++] = ret;
}

static int sim_run_onboard_func(struct target *target, struct esp_algorithm_run_data *run, uint32_t func_addr,
	uint32_t num_args, ...)
{
	va_list ap;
	va_start(ap, num_args);
	uint32_t core_mask = va_arg(ap, uint32_t);
	uint32_t mode = va_arg(ap, uint32_t);
	uint32_t tag = va_arg(ap, uint32_t);
	va_end(ap);

	/* Firmware functions run only on a halted target, and never on firmware that panicked or reset */
	EXPECT(num_args == 3);
	EXPECT(target->state == TARGET_HALTED);
	EXPECT(!sim.fw_gone);
	run->ret_code = RVOC_ERR_OK;
	if (func_addr == SIM_START_FUNC) {
		sim.start_calls++;
		sim_fw_start(core_mask, mode, tag);
	} else if (func_addr == SIM_STOP_FUNC) {
		sim.stop_calls++;
		if (sim.stop_result_next < sim.stop_result_count)
			run->ret_code = sim.stop_results[sim.stop_result_next++];
		if (run->ret_code == RVOC_ERR_OK)
			sim_fw_stop(core_mask);
	} else {
		EXPECT(!"unknown firmware function");
		return ERROR_FAIL;
	}
	return ERROR_OK;
}

static void sim_init(unsigned int cores)
{
	memset(&sim, 0, sizeof(sim));
	sim.cores = cores;
	sim.target.state = TARGET_RUNNING;
	sim.target.arch_info = &sim.esp_riscv;
	sim.algo_hw.run_onboard_func = sim_run_onboard_func;
	sim.esp_riscv.esp.algo_hw = &sim.algo_hw;
	sim.esp_riscv.esp.dbg_stubs.base = SIM_STUBS_ADDR;
	sim.esp_riscv.esp.dbg_stubs.ctl_data.tramp_addr = SIM_TRAMP_ADDR;
	sim.esp_riscv.esp.dbg_stubs.ctl_data.min_stack_addr = SIM_STACK_ADDR;

	sim_put_u32(SIM_STUBS_ADDR + ESP_DBG_STUB_TABLE_SIZE * 4, ESP_DBG_STUB_ENTRY_MAX);
	sim_put_u32(SIM_STUBS_ADDR + ESP_DBG_STUB_ENTRY_RISCV_TRACE * 4, SIM_RVOC_ADDR);

	sim_put_u32(SIM_RVOC_ADDR + RVOC_HDR_OFF_MAGIC, RVOC_MAGIC);
	sim_put_u8(SIM_RVOC_ADDR + RVOC_HDR_OFF_ABI_VERSION, RVOC_ABI_VERSION);
	sim_put_u8(SIM_RVOC_ADDR + RVOC_HDR_OFF_CORE_COUNT, cores);
	sim_put_u32(SIM_RVOC_ADDR + RVOC_HDR_OFF_SNAPSHOT, SIM_RVTS_ADDR);
	sim_put_u32(SIM_RVOC_ADDR + RVOC_HDR_OFF_START, SIM_START_FUNC);
	sim_put_u32(SIM_RVOC_ADDR + RVOC_HDR_OFF_STOP, SIM_STOP_FUNC);

	sim_put_u32(SIM_RVTS_ADDR + RVTS_OFF_MAGIC, RVTS_MAGIC);
	sim_put_u32(SIM_RVTS_ADDR + RVTS_OFF_CORES_ADDR, SIM_RVTS_CORES_ADDR);
	sim_put_u32(SIM_RVTS_ADDR + RVTS_OFF_APP_ELF_SHA256_ADDR, SIM_SHA_ADDR);
	sim_put_u32(SIM_RVTS_ADDR + RVTS_OFF_ENCODER_PARAMS_ADDR, SIM_PARAMS_ADDR);
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_ABI_MAJOR, RVTS_ABI_MAJOR);
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_SNAPSHOT_DESC_SIZE, RVTS_DESC_SIZE);
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_CORE_DESC_SIZE, RVTS_CORE_DESC_SIZE);
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_CORE_COUNT, cores);
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_APP_ELF_SHA256_SIZE, RVTS_SHA256_SIZE);
	sim_put_u8(SIM_RVTS_ADDR + RVTS_OFF_ENCODER_PARAMS_SIZE, RVTS_PARAMS_SIZE);
	sim_put_u8(SIM_PARAMS_ADDR + RVTS_PARAMS_OFF_VERSION, RVTS_PARAMS_VERSION);
	sim_put_u8(SIM_PARAMS_ADDR + RVTS_PARAMS_OFF_SIZE, RVTS_PARAMS_SIZE);
	for (unsigned int i = 0; i < RVTS_SHA256_SIZE; i++)
		sim_put_u8(SIM_SHA_ADDR + i, i);

	for (unsigned int core = 0; core < cores; core++) {
		uint32_t entry = SIM_RVOC_CORE(core);
		for (unsigned int b = 0; b < RVOC_BANK_COUNT; b++)
			sim_put_u32(entry + RVOC_CORE_OFF_BANK_ADDR + b * 4, SIM_BANK_ADDR(core, b));
		sim_put_u32(entry + RVOC_CORE_OFF_BANK_SIZE, SIM_BANK_SIZE);

		uint32_t desc = SIM_RVTS_CORE(core);
		sim_put_u32(desc + RVTS_CORE_OFF_BUFFER_ADDR, SIM_BANK_ADDR(core, 0));
		sim_put_u32(desc + RVTS_CORE_OFF_CAPACITY, RVOC_BANK_COUNT * SIM_BANK_SIZE);
		sim_put_u8(desc + RVTS_CORE_OFF_CORE_ID, core);
		sim_put_u8(desc + RVTS_CORE_OFF_STATE, RVTS_STATE_READY);
		sim_put_u8(desc + RVTS_CORE_OFF_PACKET_FORMAT, RVTS_PACKET_FORMAT_ET20);
		sim_put_u8(desc + RVTS_CORE_OFF_HEAD_VALID, 1);
		sim_put_u8(desc + RVTS_CORE_OFF_FIFO_EMPTY, 1);
	}
}

/* OpenOCD functions the production code calls */

int debug_level = LOG_LVL_INFO;

void log_printf_lf(enum log_levels level, const char *file, unsigned int line, const char *function,
	const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	append(sim.log, sizeof(sim.log), format, ap);
	va_end(ap);
	append_text(sim.log, sizeof(sim.log), "\n");
	if (getenv("ESP_RISCV_TRACE_TEST_VERBOSE")) {
		va_start(ap, format);
		vfprintf(stderr, format, ap);
		va_end(ap);
		fprintf(stderr, "\n");
	}
}

void alive_sleep(uint64_t ms)
{
	sim.now_ms += ms;
}

int64_t timeval_ms(void)
{
	return sim.now_ms;
}

void command_print_sameline(struct command_invocation *cmd, const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	append(sim.out, sizeof(sim.out), format, ap);
	va_end(ap);
}

void command_print(struct command_invocation *cmd, const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	append(sim.out, sizeof(sim.out), format, ap);
	va_end(ap);
	append_text(sim.out, sizeof(sim.out), "\n");
}

int parse_u32(const char *str, uint32_t *ul)
{
	char *end;
	errno = 0;
	unsigned long long value = strtoull(str, &end, 0);
	if (!*str || *end || errno || value > UINT32_MAX)
		return ERROR_COMMAND_ARGUMENT_INVALID;
	*ul = value;
	return ERROR_OK;
}

struct target *get_current_target(struct command_context *cmd_ctx)
{
	return &sim.target;
}

struct target *esp_common_dbg_stubs_target(struct target *target)
{
	return target;
}

int esp_common_halt_target(struct target *target, enum target_state *old_state)
{
	*old_state = target->state;
	if (sim.halt_fails) {
		sim.halt_fails = false;
		return ERROR_FAIL;
	}
	target->state = TARGET_HALTED;
	void (*activity)(void) = sim.on_halt;
	sim.on_halt = NULL;
	if (activity)
		activity();
	return ERROR_OK;
}

int esp_common_restore_target_state(struct target *target, enum target_state old_state)
{
	if (old_state != TARGET_RUNNING)
		return ERROR_OK;
	target->state = TARGET_RUNNING;
	sim.resumes++;
	void (*activity)(void) = sim.on_resume;
	sim.on_resume = NULL;
	if (activity)
		activity();
	return ERROR_OK;
}

void esp_common_pause_gdb_event_callbacks(struct target *target, bool pause)
{
	sim.gdb_pause += pause ? 1 : -1;
}

int target_call_event_callbacks(struct target *target, enum target_event event)
{
	if (event == TARGET_EVENT_GDB_HALT)
		sim.gdb_halts++;
	return ERROR_OK;
}

int target_register_timer_callback(int (*callback)(void *priv), unsigned int time_ms, enum target_timer_type type,
	void *priv)
{
	if (type == TARGET_TIMER_TYPE_PERIODIC) {
		sim.poll_cb = callback;
		sim.poll_ms = time_ms;
	}
	return ERROR_OK;
}

int target_unregister_timer_callback(int (*callback)(void *priv), void *priv)
{
	if (callback == sim.poll_cb)
		sim.poll_cb = NULL;
	return ERROR_OK;
}

int target_register_reset_callback(int (*callback)(struct target *target, enum target_reset_mode reset_mode,
	void *priv), void *priv)
{
	return ERROR_OK;
}

int target_read_buffer(struct target *target, target_addr_t address, uint32_t size, uint8_t *buffer)
{
	if (address >= SIM_BANKS_ADDR && address < SIM_BANKS_ADDR + SIM_BANKS_SIZE)
		sim.bank_reads++;
	const uint8_t *src = sim_mem(address, size);
	if (sim_fault_hit(address, size, false) || !src)
		return ERROR_FAIL;
	memcpy(buffer, src, size);
	return ERROR_OK;
}

int target_read_u32(struct target *target, target_addr_t address, uint32_t *value)
{
	uint8_t buf[4];
	int res = target_read_buffer(target, address, sizeof(buf), buf);
	if (res == ERROR_OK)
		*value = le_to_h_u32(buf);
	return res;
}

int target_write_u32(struct target *target, target_addr_t address, uint32_t value)
{
	uint8_t *dst = sim_mem(address, 4);
	bool ok = !sim_fault_hit(address, 4, true) && dst;
	for (unsigned int core = 0; core < sim.cores; core++) {
		if (address == SIM_RVOC_CORE(core) + RVOC_CORE_OFF_ACK_SEQ && EXPECT(sim.ack_count < SIM_MAX_ACKS))
			sim.acks[sim.ack_count++] = (struct sim_ack){ .core = core, .seq = value, .ok = ok };
	}
	if (!ok)
		return ERROR_FAIL;
	h_u32_to_le(dst, value);
	return ERROR_OK;
}

int target_write_u16(struct target *target, target_addr_t address, uint16_t value)
{
	uint8_t *dst = sim_mem(address, 2);
	if (sim_fault_hit(address, 2, true) || !dst)
		return ERROR_FAIL;
	h_u16_to_le(dst, value);
	return ERROR_OK;
}

uint32_t target_buffer_get_u32(struct target *target, const uint8_t *buffer)
{
	return le_to_h_u32(buffer);
}

uint16_t target_buffer_get_u16(struct target *target, const uint8_t *buffer)
{
	return le_to_h_u16(buffer);
}

/* A failed write or flush fails once, so any later write would still reach the file */
static size_t sim_fwrite(const void *buf, size_t size, size_t count, FILE *file)
{
	if (!sim.file_limited)
		return fwrite(buf, size, count, file);
	if (size * count <= sim.file_room) {
		sim.file_room -= size * count;
		return fwrite(buf, size, count, file);
	}
	size_t written = fwrite(buf, 1, sim.file_room, file);
	sim.file_limited = false;
	errno = ENOSPC;
	return written / size;
}

static int sim_fflush(FILE *file)
{
	if (!sim.flush_fails)
		return fflush(file);
	sim.flush_fails = false;
	errno = EIO;
	return EOF;
}

/* Only the loop capture writes through fileio */
int fileio_open(struct fileio **fileio, const char *url, enum fileio_access access_type, enum fileio_type type)
{
	return ERROR_FAIL;
}

int fileio_close(struct fileio *fileio)
{
	return ERROR_FAIL;
}

int fileio_write(struct fileio *fileio, size_t size, const void *buffer, size_t *size_written)
{
	*size_written = 0;
	return ERROR_FAIL;
}

/* Test steps */

static int sim_cmd(int (*handler)(struct command_invocation *cmd), unsigned int argc, const char **argv)
{
	struct command_invocation cmd = { .argc = argc, .argv = argv };
	sim.out[0] = '\0';
	int res = handler(&cmd);
	EXPECT(sim.gdb_pause == 0);
	return res;
}

static int sim_start_cmd(uint32_t core_mask)
{
	char mask[16];
	snprintf(mask, sizeof(mask), "0x%" PRIx32, core_mask);
	const char *argv[4] = { "stream", test_path, "-cores", mask };
	return sim_cmd(esp_riscv_trace_cmd_start, ARRAY_SIZE(argv), argv);
}

static bool sim_start_stream(uint32_t core_mask)
{
	int res = sim_start_cmd(core_mask);
	return EXPECT(res == ERROR_OK) && EXPECT(strstr(sim.out, "stream capture started")) &&
		EXPECT(sim.poll_cb) && EXPECT(sim.target.state == TARGET_RUNNING);
}

static int sim_stop(void)
{
	return sim_cmd(esp_riscv_trace_cmd_stop, 0, NULL);
}

static void sim_poll(void)
{
	if (EXPECT(sim.poll_cb))
		sim.poll_cb(NULL);
}

/* The trace file as records, read back after the production code wrote it */

struct sim_rec {
	uint8_t type;
	uint8_t core;
	uint32_t len;
	const uint8_t *payload;
};

struct sim_file {
	uint8_t blob[4096];
	size_t size;
	struct sim_rec recs[SIM_MAX_RECS];
	unsigned int count;
	size_t tail; /* Bytes of a record cut short at the end */
};

static bool sim_read_file(struct sim_file *f)
{
	memset(f, 0, sizeof(*f));
	FILE *fp = fopen(test_path, "rb");
	if (!EXPECT(fp))
		return false;
	f->size = fread(f->blob, 1, sizeof(f->blob), fp);
	fclose(fp);
	if (!EXPECT(f->size >= ESPTRACE_HDR_SIZE && f->size < sizeof(f->blob)) ||
		!EXPECT(le_to_h_u32(f->blob + ESPTRACE_OFF_MAGIC) == ESPTRACE_MAGIC) ||
		!EXPECT(le_to_h_u16(f->blob + ESPTRACE_OFF_VERSION) == ESPTRACE_VERSION_STREAM))
		return false;

	size_t pos = ESPTRACE_HDR_SIZE;
	while (pos < f->size && EXPECT(f->count < SIM_MAX_RECS)) {
		size_t left = f->size - pos;
		if (left < ESPTRACE_REC_HDR_SIZE || le_to_h_u32(f->blob + pos + ESPTRACE_REC_OFF_LEN) >
			left - ESPTRACE_REC_HDR_SIZE) {
			f->tail = left;
			break;
		}
		struct sim_rec *r = &f->recs[f->count++];
		r->type = f->blob[pos + ESPTRACE_REC_OFF_TYPE];
		r->core = f->blob[pos + ESPTRACE_REC_OFF_CORE];
		r->len = le_to_h_u32(f->blob + pos + ESPTRACE_REC_OFF_LEN);
		r->payload = f->blob + pos + ESPTRACE_REC_HDR_SIZE;
		pos += ESPTRACE_REC_HDR_SIZE + r->len;
	}
	return true;
}

static bool sim_is_core_desc(const struct sim_file *f, unsigned int i, unsigned int core)
{
	return i < f->count && f->recs[i].type == ESPTRACE_REC_CORE_DESC && f->recs[i].core == core;
}

/* True when record i is the EPOCH of seq on a core, with the bytes the firmware published */
static bool sim_is_epoch(const struct sim_file *f, unsigned int i, unsigned int core, uint32_t seq, uint32_t len)
{
	if (i >= f->count)
		return false;
	const struct sim_rec *r = &f->recs[i];
	if (r->type != ESPTRACE_REC_EPOCH || r->core != core || r->len != ESPTRACE_EPOCH_HDR_SIZE + len ||
		le_to_h_u32(r->payload + ESPTRACE_EPOCH_OFF_SEQ) != seq)
		return false;
	for (uint32_t b = 0; b < len; b++)
		if (r->payload[ESPTRACE_EPOCH_HDR_SIZE + b] != sim_pattern(core, seq, b))
			return false;
	return true;
}

static bool sim_is_terminal(const struct sim_file *f, unsigned int i, uint32_t status, unsigned int count)
{
	if (i >= f->count)
		return false;
	const struct sim_rec *r = &f->recs[i];
	return r->type == ESPTRACE_REC_TERMINAL && r->len == ESPTRACE_TERM_HDR_SIZE + count * ESPTRACE_ENTRY_SIZE &&
		le_to_h_u32(r->payload + ESPTRACE_TERM_OFF_STATUS) == status &&
		le_to_h_u32(r->payload + ESPTRACE_TERM_OFF_COUNT) == count;
}

/* True when entry n of the TERMINAL record i holds core, state, error and last_seq */
static bool sim_is_terminal_entry(const struct sim_file *f, unsigned int i, unsigned int n, unsigned int core,
	uint8_t state, uint8_t error, uint32_t last_seq)
{
	const uint8_t *entry = f->recs[i].payload + ESPTRACE_TERM_HDR_SIZE + n * ESPTRACE_ENTRY_SIZE;
	return entry[ESPTRACE_ENTRY_OFF_CORE] == core && entry[ESPTRACE_ENTRY_OFF_STATE] == state &&
		entry[ESPTRACE_ENTRY_OFF_ERROR] == error && le_to_h_u32(entry + ESPTRACE_ENTRY_OFF_SEQ) == last_seq;
}

/* Tests */

static void test_stream_stop(void)
{
	sim_init(2);
	if (!sim_start_stream(0x3))
		return;
	CHECK(sim.start_calls == 1);

	sim_fw_publish(0, SIM_FULL_LEN);
	sim_fw_publish(1, SIM_FULL_LEN);
	sim_poll();
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim.stop_publish_len = SIM_PART_LEN;
	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 1);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(!s_session.active);
	CHECK(sim_get_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ACK_SEQ) == 3);
	CHECK(sim_get_u32(SIM_RVOC_CORE(1) + RVOC_CORE_OFF_ACK_SEQ) == 2);
	CHECK(sim_get_u16(SIM_RVOC_ADDR + RVOC_HDR_OFF_SESSION_TAG) == RVOC_SESSION_TAG_NONE);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 8 && f.tail == 0);
	CHECK(sim_is_core_desc(&f, 0, 0) && sim_is_core_desc(&f, 1, 1));
	CHECK(sim_is_epoch(&f, 2, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 3, 1, 1, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 4, 0, 2, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 5, 0, 3, SIM_PART_LEN));
	CHECK(sim_is_epoch(&f, 6, 1, 2, SIM_PART_LEN));
	CHECK(sim_is_terminal(&f, 7, ESPTRACE_TERM_STOP, 2));
	CHECK(sim_is_terminal_entry(&f, 7, 0, 0, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 3));
	CHECK(sim_is_terminal_entry(&f, 7, 1, 1, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 2));
}

static void test_stop_tag_mismatch(void)
{
	sim_init(1);
	if (!sim_start_stream(1))
		return;
	uint32_t addr = SIM_RVOC_ADDR + RVOC_HDR_OFF_SESSION_TAG;
	uint16_t replacement = s_session.tag == 1 ? 2 : 1;
	sim_put_u16(addr, replacement);
	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim_get_u16(addr) == replacement);
	CHECK(sim.stop_calls == 0 && !s_session.active);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 2 && f.tail == 0);
	CHECK(sim_is_terminal(&f, 1, ESPTRACE_TERM_TAG_MISMATCH, 1));
	CHECK(sim_is_terminal_entry(&f, 1, 0, 0, ESPTRACE_TERM_UNKNOWN, ESPTRACE_TERM_UNKNOWN, 0));
}

static void test_stop_descriptor_read_retry(void)
{
	sim_init(1);
	if (!sim_start_stream(1))
		return;
	uint32_t addr = SIM_RVOC_ADDR + RVOC_HDR_OFF_SESSION_TAG;
	uint16_t tag = sim_get_u16(addr);
	sim_fault(SIM_RVOC_ADDR, RVOC_HDR_SIZE + RVOC_CORE_SIZE, false, 0, 1);
	CHECK(sim_stop() != ERROR_OK);
	CHECK(sim_get_u16(addr) == tag && s_session.tag == tag);
	CHECK(sim.stop_calls == 0 && s_session.active);

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim_get_u16(addr) == RVOC_SESSION_TAG_NONE);
	CHECK(sim.stop_calls == 1 && !s_session.active);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 2 && f.tail == 0);
	CHECK(sim_is_terminal(&f, 1, ESPTRACE_TERM_STOP, 1));
}

/* A timed stream whose finish fails before the session tag is cleared ends at a later poll */
static void test_duration_finish_retry(void)
{
	sim_init(1);
	const char *argv[4] = { "stream", test_path, "-duration", "100" };
	CHECK(sim_cmd(esp_riscv_trace_cmd_start, ARRAY_SIZE(argv), argv) == ERROR_OK);
	uint32_t addr = SIM_RVOC_ADDR + RVOC_HDR_OFF_SESSION_TAG;
	uint16_t tag = sim_get_u16(addr);
	sim_poll();
	CHECK(sim.stop_calls == 0 && s_session.active);

	sim.now_ms += 100;
	sim_fault(SIM_RVOC_ADDR, RVOC_HDR_SIZE + RVOC_CORE_SIZE, false, 0, 1);
	sim_poll();
	CHECK(sim_get_u16(addr) == tag && s_session.tag == tag);
	CHECK(sim.stop_calls == 0 && s_session.active);

	sim_poll();
	CHECK(sim_get_u16(addr) == RVOC_SESSION_TAG_NONE);
	CHECK(sim.stop_calls == 1 && !s_session.active && !sim.poll_cb);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 2 && f.tail == 0);
	CHECK(sim_is_terminal(&f, 1, ESPTRACE_TERM_STOP, 1));
}

/* A core left streaming, and the finish that the poll started fails after it cleared the session tag. Later
 * polls leave the retry to the stop command, so the firmware is not called again. */
static void test_poll_finish_failure_left_to_stop(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	/* On a halted target the stop function is not retried */
	sim.target.state = TARGET_HALTED;
	sim_put_u8(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_STATE, RVOC_STATE_ERROR);
	sim_put_u8(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ERROR, RVOC_CORE_ERR_FIFO_TIMEOUT);
	sim_stop_result(RVOC_ERR_NOT_FINISHED);

	sim_poll();
	CHECK(sim.stop_calls == 1 && s_session.active);
	CHECK(s_session.tag == RVOC_SESSION_TAG_NONE);
	CHECK(strstr(sim.log, "a core is halted inside the trace bank switch interrupt"));
	CHECK(!strstr(sim.log, "esp_err"));
	for (unsigned int i = 0; i < 3; i++)
		sim_poll();
	CHECK(sim.stop_calls == 1 && s_session.active);

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 2 && !s_session.active);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_STOP, 1));
	CHECK(sim_is_terminal_entry(&f, 2, 0, 0, RVOC_STATE_ERROR, RVOC_CORE_ERR_FIFO_TIMEOUT, 1));
}

/* The published sequence number of a core goes back, which the firmware never does within a capture */
static void test_sequence_went_back(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_put_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_SEQ, 1);

	sim_poll();
	CHECK(sim.stop_calls == 1 && !s_session.active);
	CHECK(strstr(sim.log, "sequence went back from 2 to 1"));
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 4 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 2, 0, 2, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 3, ESPTRACE_TERM_PROTOCOL, 1));
	CHECK(sim_is_terminal_entry(&f, 3, 0, 0, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 2));
}

/* A streaming core reads back in a state the firmware never sets during a stream, so the descriptor is corrupt.
 * The capture ends with PROTOCOL, and the bank that core published since the last poll is not read. */
static void test_unexpected_core_state(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_put_u8(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_STATE, RVOC_STATE_LOOPING);

	sim_poll();
	CHECK(sim.stop_calls == 1 && !s_session.active);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_PROTOCOL, 1));
	CHECK(sim_is_terminal_entry(&f, 2, 0, 0, RVOC_STATE_LOOPING, RVOC_CORE_ERR_NONE, 1));
}

/* A halted event handler runs a reset command. OpenOCD's own reset does not raise the reset count, so only the
 * reset callback reports it, and the rebooted firmware must not be called. */
static void sim_reset_command(void)
{
	sim_fw_reset();
	sim.esp_riscv.reset_count--;
	session_reset_cb(&sim.target, RESET_RUN, NULL);
}

/* A reset command during the halt of a stream finish ends the capture once the finish no longer uses it */
static void test_reset_command_during_stream_finish(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim.on_halt = sim_reset_command;

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 0 && !s_session.active);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_RESET, 1));
}

/* The same during the halt of a loop finish drops the capture */
static void test_reset_command_during_loop_finish(void)
{
	sim_init(1);
	const char *argv[2] = { "loop", test_path };
	CHECK(sim_cmd(esp_riscv_trace_cmd_start, ARRAY_SIZE(argv), argv) == ERROR_OK);
	CHECK(s_session.active && !s_session.stream);
	sim.on_halt = sim_reset_command;

	CHECK(sim_stop() != ERROR_OK);
	CHECK(sim.stop_calls == 0 && !s_session.active);
	CHECK(strstr(sim.log, "was dropped"));
}

/* A snapshot core without an RVOC entry makes the descriptors inconsistent, so no capture starts */
static void test_snapshot_core_without_rvoc_entry(void)
{
	sim_init(2);
	sim_put_u8(SIM_RVOC_ADDR + RVOC_HDR_OFF_CORE_COUNT, 1);
	CHECK(sim_start_cmd(0x3) != ERROR_OK);
	CHECK(strstr(sim.out, "Snapshot has core 1, RVOC has 1 cores"));
	CHECK(sim.start_calls == 0 && !s_session.active);
}

/* A panic, and a final bank that is longer than the bank. The panic is the end status. */
static void sim_fw_panic_bad_bank(void)
{
	sim_fw_panic();
	uint32_t entry = SIM_RVOC_CORE(0);
	uint32_t seq = sim_get_u32(entry + RVOC_CORE_OFF_SEQ);
	for (unsigned int b = 0; b < RVOC_BANK_COUNT; b++)
		if (sim_get_u32(entry + RVOC_CORE_OFF_BANK_SEQ + b * 4) == seq)
			sim_put_u32(entry + RVOC_CORE_OFF_BANK_LEN + b * 4, SIM_BANK_SIZE + 4);
}

static void test_panic_with_inconsistent_final_bank(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_fw_panic_bad_bank();

	sim_poll();
	CHECK(sim.stop_calls == 0 && !s_session.active);
	CHECK(sim.target.state == TARGET_HALTED);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_PANIC, 1));
}

/* The start command cannot halt the target, so no capture starts */
static void test_start_halt_failure(void)
{
	sim_init(1);
	sim.halt_fails = true;
	CHECK(sim_start_cmd(0x1) != ERROR_OK);
	CHECK(sim.start_calls == 0 && !s_session.active);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(access(test_path, F_OK) != 0);
}

/* A stream file that cannot be created fails the start before the target halts */
static void test_unwritable_stream_file(void)
{
	sim_init(1);
	char path[sizeof(test_path) + 16];
	snprintf(path, sizeof(path), "%s.d/trace", test_path);
	const char *argv[2] = { "stream", path };
	CHECK(sim_cmd(esp_riscv_trace_cmd_start, ARRAY_SIZE(argv), argv) != ERROR_OK);
	CHECK(strstr(sim.log, "Failed to open"));
	CHECK(sim.start_calls == 0 && sim.stop_calls == 0 && sim.resumes == 0);
	CHECK(!s_session.active && sim.target.state == TARGET_RUNNING);
}

/* The stop command cannot halt the target, so the capture stays open until a later stop */
static void test_stop_halt_failure(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim.halt_fails = true;
	CHECK(sim_stop() != ERROR_OK);
	CHECK(sim.stop_calls == 0 && s_session.active);
	CHECK(sim.target.state == TARGET_RUNNING);

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 1 && !s_session.active);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 2 && f.tail == 0);
	CHECK(sim_is_terminal(&f, 1, ESPTRACE_TERM_STOP, 1));
}

static void check_panic_file(void)
{
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 4 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 2, 0, 2, SIM_PART_LEN));
	CHECK(sim_is_terminal(&f, 3, ESPTRACE_TERM_PANIC, 1));
	CHECK(sim_is_terminal_entry(&f, 3, 0, 0, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 2));
}

/* The stop function asks for a retry, and the app panics while the target runs for it */
static void check_panic_during_stop_retry(void (*panic)(void))
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_stop_result(RVOC_ERR_NOT_FINISHED);
	sim.on_resume = panic;
	unsigned int resumes = sim.resumes;

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 1);
	CHECK(sim.resumes == resumes + 1);
	CHECK(sim.target.state == TARGET_HALTED);
	CHECK(sim.gdb_halts == 1);
	CHECK(!s_session.active);
	check_panic_file();
}

static void test_panic_during_stop_retry(void)
{
	check_panic_during_stop_retry(sim_fw_panic);
}

/* The panic seen after the retry resume ends the capture, though later snapshot reads fail */
static void test_panic_kept_after_snapshot_failure(void)
{
	check_panic_during_stop_retry(sim_fw_panic_then_snapshot_fails);
}

/* A panic while streaming stops the cores, and the next poll ends the capture without the firmware */
static void test_panic_while_streaming(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	unsigned int resumes = sim.resumes;
	sim_fw_panic();

	sim_poll();
	CHECK(sim.stop_calls == 0);
	CHECK(sim.resumes == resumes);
	CHECK(sim.target.state == TARGET_HALTED);
	CHECK(sim.gdb_halts == 0);
	CHECK(!s_session.active);
	check_panic_file();
}

/* The snapshot cannot be read after the retry resume, so a panic cannot be ruled out */
static void test_failed_panic_check(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_stop_result(RVOC_ERR_NOT_FINISHED);
	sim.on_resume = sim_fault_snapshot;

	CHECK(sim_stop() != ERROR_OK);
	CHECK(sim.stop_calls == 1);
	CHECK(sim.target.state == TARGET_HALTED);
	CHECK(sim.gdb_halts == 1);
	CHECK(s_session.active && s_session.stream);
	CHECK(strstr(sim.log, "Cannot check RISC-V trace panic state"));

	/* The capture stays open, and a stop once the snapshot reads again ends it on the halted target */
	memset(sim.faults, 0, sizeof(sim.faults));
	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 2);
	CHECK(sim.target.state == TARGET_HALTED);
	CHECK(sim.gdb_halts == 1);
	CHECK(!s_session.active);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_STOP, 1));
}

/* A snapshot update in progress after the retry resume does not end the retries */
static void test_snapshot_busy_during_stop_retry(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_stop_result(RVOC_ERR_NOT_FINISHED);
	sim.on_resume = sim_fw_snapshot_busy;

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 2);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(sim.gdb_halts == 0);
	CHECK(!s_session.active);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 2 && sim_is_terminal(&f, 1, ESPTRACE_TERM_STOP, 1));
}

/* The target resets while it runs for a retry of the stop function */
static void test_reset_during_stop_retry(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_stop_result(RVOC_ERR_NOT_FINISHED);
	sim.on_resume = sim_fw_reset;

	CHECK(sim_stop() == ERROR_OK);
	CHECK(sim.stop_calls == 1);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(!s_session.active);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_RESET, 1));
	CHECK(sim_is_terminal_entry(&f, 2, 0, 0, ESPTRACE_TERM_UNKNOWN, ESPTRACE_TERM_UNKNOWN, 1));
}

static void test_bank_read_failure(void)
{
	sim_init(2);
	if (!sim_start_stream(0x3))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_fw_publish(1, SIM_FULL_LEN);
	sim_fault(SIM_BANK_ADDR(0, 0), SIM_BANK_SIZE, false, 0, 1);

	/* Core 1 makes progress while core 0 waits for a retry */
	sim_poll();
	CHECK(sim.ack_count == 1);
	CHECK(sim.acks[0].core == 1 && sim.acks[0].seq == 1 && sim.acks[0].ok);
	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && sim_is_epoch(&f, 2, 1, 1, SIM_FULL_LEN));

	sim_poll();
	CHECK(sim.ack_count == 2);
	CHECK(sim.acks[1].core == 0 && sim.acks[1].seq == 1 && sim.acks[1].ok);
	CHECK(sim_stop() == ERROR_OK);

	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 5 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 2, 1, 1, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 3, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 4, ESPTRACE_TERM_STOP, 2));
}

/* A bank of core 0 that cannot be read at the stop leaves the end of core 0 unknown, and core 1 is still
 * collected */
static void test_final_bank_read_failure(void)
{
	sim_init(2);
	if (!sim_start_stream(0x3))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_fw_publish(1, SIM_FULL_LEN);
	sim_fault(SIM_BANK_ADDR(0, 0), SIM_BANK_SIZE, false, 0, -1);

	CHECK(sim_stop() != ERROR_OK);
	CHECK(strstr(sim.log, "core 0 final banks were not read"));
	CHECK(sim.stop_calls == 1);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(!s_session.active);
	CHECK(sim.ack_count == 1 && sim.acks[0].core == 1 && sim.acks[0].seq == 1 && sim.acks[0].ok);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 4 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 2, 1, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 3, ESPTRACE_TERM_STOP, 2));
	CHECK(sim_is_terminal_entry(&f, 3, 0, 0, ESPTRACE_TERM_UNKNOWN, ESPTRACE_TERM_UNKNOWN, 0));
	CHECK(sim_is_terminal_entry(&f, 3, 1, 1, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 1));
}

static void check_ack_failure(uint32_t last)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	if (last) {
		sim_fw_publish_seq(0, last, SIM_FULL_LEN);
		sim_put_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ACK_SEQ, last);
		s_session.last_read_seq[0] = last;
		s_session.last_acked_seq[0] = last;
	}
	uint32_t seq = last + 1;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_fault(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ACK_SEQ, 4, true, 0, 1);

	sim_poll();
	CHECK(sim.ack_count == 1 && sim.acks[0].seq == seq && !sim.acks[0].ok);
	CHECK(sim_get_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ACK_SEQ) == last);

	/* The next poll acknowledges the bank again without writing it again */
	sim_poll();
	CHECK(sim.ack_count == 2 && sim.acks[1].seq == seq && sim.acks[1].ok);
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	CHECK(sim.ack_count == 3 && sim.acks[2].seq == seq + 1 && sim.acks[2].ok);
	CHECK(sim_stop() == ERROR_OK);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 4 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 0, seq, SIM_FULL_LEN));
	CHECK(sim_is_epoch(&f, 2, 0, seq + 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 3, ESPTRACE_TERM_STOP, 1));
}

static void test_ack_failure(void)
{
	check_ack_failure(0);
}

static void test_ack_failure_at_wrap(void)
{
	check_ack_failure(UINT32_MAX);
}

/* Banks 2 and 3 are pending when the EPOCH record of bank 2 fails. The file grows by the bytes stdio
 * accepted before the failure, which reach the file when it is closed. */
static void check_output_failure(bool flush_fails, size_t file_room, const char *message, off_t new_bytes)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	struct stat st;
	CHECK(stat(test_path, &st) == 0);
	off_t size = st.st_size;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_fw_publish(0, SIM_FULL_LEN);
	sim.flush_fails = flush_fails;
	sim.file_limited = !flush_fails;
	sim.file_room = file_room;
	unsigned int bank_reads = sim.bank_reads;

	/* The capture stops without reading bank 3 or writing any record after the failed one */
	sim_poll();
	CHECK(strstr(sim.log, message));
	CHECK(sim.bank_reads == bank_reads + 1);
	CHECK(sim.ack_count == 2 && sim.acks[1].seq == 2);
	CHECK(sim.stop_calls == 1);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(!s_session.active);
	CHECK(stat(test_path, &st) == 0);
	CHECK(st.st_size == size + new_bytes);
}

static void test_short_write_in_record_header(void)
{
	check_output_failure(false, 4, "Failed to write the trace file, wrote 4 of 8 bytes", 4);
}

static void test_short_write_in_bank_data(void)
{
	check_output_failure(false, ESPTRACE_REC_HDR_SIZE + ESPTRACE_EPOCH_HDR_SIZE + 4,
		"Failed to write the trace file, wrote 4 of", ESPTRACE_REC_HDR_SIZE + ESPTRACE_EPOCH_HDR_SIZE + 4);
}

static void test_flush_failure(void)
{
	check_output_failure(true, 0, "Failed to flush the trace file",
		ESPTRACE_REC_HDR_SIZE + ESPTRACE_EPOCH_HDR_SIZE + SIM_FULL_LEN);
}

static void check_protocol_end(unsigned int epochs)
{
	unsigned int bank_reads = sim.bank_reads;
	sim_poll();
	CHECK(strstr(sim.log, "published an inconsistent bank"));
	CHECK(sim.bank_reads == bank_reads);
	CHECK(sim.stop_calls == 1);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(!s_session.active);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == epochs + 2 && f.tail == 0);
	CHECK(sim_is_terminal(&f, epochs + 1, ESPTRACE_TERM_PROTOCOL, 1));
	CHECK(sim_is_terminal_entry(&f, epochs + 1, 0, 0, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, epochs));
}

static void test_sequence_gap(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_fw_publish_seq(0, 3, SIM_FULL_LEN);
	check_protocol_end(1);
	CHECK(sim_get_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ACK_SEQ) == 1);
}

static void test_bank_longer_than_bank_size(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_BANK_SIZE + 4);
	check_protocol_end(0);
}

/* A corrupted bank field that leaves the trace buffer ends the capture before the bank is read */
static void check_bank_outside_buffer(uint32_t field, uint32_t value, uint32_t len)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_put_u32(SIM_RVOC_CORE(0) + field, value);
	sim_fw_publish(0, len);
	check_protocol_end(0);
}

static void test_bank_outside_buffer(void)
{
	check_bank_outside_buffer(RVOC_CORE_OFF_BANK_SIZE, UINT32_MAX - 3, UINT32_MAX - 3);
	check_bank_outside_buffer(RVOC_CORE_OFF_BANK_ADDR, UINT32_MAX - 3, SIM_FULL_LEN);
}

static void test_protocol_error_other_core(void)
{
	sim_init(2);
	if (!sim_start_stream(0x3))
		return;
	sim_fw_publish(0, SIM_BANK_SIZE + 4);
	sim_fw_publish(1, SIM_FULL_LEN);
	sim_poll();
	CHECK(!s_session.active && sim.bank_reads == 1);
	CHECK(sim.ack_count == 1 && sim.acks[0].core == 1 && sim.acks[0].seq == 1 && sim.acks[0].ok);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 4 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 2, 1, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 3, ESPTRACE_TERM_PROTOCOL, 2));
	CHECK(sim_is_terminal_entry(&f, 3, 0, 0, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 0));
	CHECK(sim_is_terminal_entry(&f, 3, 1, 1, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 1));
}

/* A descriptor of another ABI fails the start before any firmware call or file write */
static void check_abi_mismatch(uint8_t abi_version, const char *message)
{
	sim_init(1);
	sim_put_u8(SIM_RVOC_ADDR + RVOC_HDR_OFF_ABI_VERSION, abi_version);
	CHECK(sim_start_cmd(0x1) != ERROR_OK);
	CHECK(strstr(sim.log, message));
	CHECK(sim.start_calls == 0);
	CHECK(sim.target.state == TARGET_RUNNING);
	CHECK(!s_session.active);
	CHECK(access(test_path, F_OK) != 0);
}

static void test_older_abi(void)
{
	check_abi_mismatch(RVOC_ABI_VERSION - 1, "The application needs a newer ESP-IDF.");
}

static void test_newer_abi(void)
{
	check_abi_mismatch(RVOC_ABI_VERSION + 1, "Update OpenOCD.");
}

static void test_core1_only(void)
{
	sim_init(2);
	if (!sim_start_stream(BIT(1)))
		return;
	sim_fw_publish(1, SIM_FULL_LEN);
	sim_poll();
	CHECK(sim_get_u32(SIM_RVOC_CORE(1) + RVOC_CORE_OFF_ACK_SEQ) == 1);
	CHECK(sim_stop() == ERROR_OK);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_epoch(&f, 1, 1, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal_entry(&f, 2, 0, 1, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 1));
}

/* A single-core app on a dual-core chip leaves the snapshot entry of core 1 zeroed, so its core_id reads as 0.
 * The stream must keep the buffer of core 0. */
static void test_untraced_zeroed_core(void)
{
	sim_init(2);
	memset(sim_mem(SIM_RVTS_CORE(1), RVTS_CORE_DESC_SIZE), 0, RVTS_CORE_DESC_SIZE);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	CHECK(s_session.active);
	CHECK(sim_get_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_ACK_SEQ) == 1);
	CHECK(sim_stop() == ERROR_OK);

	struct sim_file f;
	if (!sim_read_file(&f))
		return;
	CHECK(f.count == 3 && f.tail == 0);
	CHECK(sim_is_core_desc(&f, 0, 0));
	CHECK(sim_is_epoch(&f, 1, 0, 1, SIM_FULL_LEN));
	CHECK(sim_is_terminal(&f, 2, ESPTRACE_TERM_STOP, 1));
	CHECK(sim_is_terminal_entry(&f, 2, 0, 0, RVOC_STATE_STOPPED, RVOC_CORE_ERR_NONE, 1));
}

static void test_poll_period(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	CHECK(sim.poll_ms == 10);
	CHECK(sim_stop() == ERROR_OK);

	sim_init(1);
	const char *argv[4] = { "stream", test_path, "-poll", "1" };
	CHECK(sim_cmd(esp_riscv_trace_cmd_start, ARRAY_SIZE(argv), argv) == ERROR_OK);
	CHECK(sim.poll_ms == 1);
	CHECK(sim_stop() == ERROR_OK);
}

static void check_poll_refused(const char *mode, const char *poll, const char *message)
{
	sim_init(1);
	const char *argv[4] = { mode, test_path, "-poll", poll };
	CHECK(sim_cmd(esp_riscv_trace_cmd_start, ARRAY_SIZE(argv), argv) != ERROR_OK);
	CHECK(strstr(sim.out, message));
	CHECK(sim.start_calls == 0);
	CHECK(!sim.poll_cb);
	CHECK(!s_session.active);
	CHECK(access(test_path, F_OK) != 0);
}

static void test_zero_poll(void)
{
	check_poll_refused("stream", "0", "Option '-poll' must be at least 1 ms");
}

static void test_poll_in_loop_capture(void)
{
	check_poll_refused("loop", "5", "Option '-poll' applies to a stream capture only");
}

static void test_seq_without_bank(void)
{
	sim_init(1);
	if (!sim_start_stream(0x1))
		return;
	sim_fw_publish(0, SIM_FULL_LEN);
	sim_poll();
	sim_put_u32(SIM_RVOC_CORE(0) + RVOC_CORE_OFF_SEQ, 3);
	check_protocol_end(1);
}

static const struct {
	const char *name;
	void (*run)(void);
} tests[] = {
	{ "stream_stop", test_stream_stop },
	{ "stop_tag_mismatch", test_stop_tag_mismatch },
	{ "stop_descriptor_read_retry", test_stop_descriptor_read_retry },
	{ "duration_finish_retry", test_duration_finish_retry },
	{ "poll_finish_failure_left_to_stop", test_poll_finish_failure_left_to_stop },
	{ "sequence_went_back", test_sequence_went_back },
	{ "unexpected_core_state", test_unexpected_core_state },
	{ "reset_command_during_stream_finish", test_reset_command_during_stream_finish },
	{ "reset_command_during_loop_finish", test_reset_command_during_loop_finish },
	{ "snapshot_core_without_rvoc_entry", test_snapshot_core_without_rvoc_entry },
	{ "panic_with_inconsistent_final_bank", test_panic_with_inconsistent_final_bank },
	{ "start_halt_failure", test_start_halt_failure },
	{ "unwritable_stream_file", test_unwritable_stream_file },
	{ "stop_halt_failure", test_stop_halt_failure },
	{ "panic_during_stop_retry", test_panic_during_stop_retry },
	{ "panic_kept_after_snapshot_failure", test_panic_kept_after_snapshot_failure },
	{ "panic_while_streaming", test_panic_while_streaming },
	{ "failed_panic_check", test_failed_panic_check },
	{ "snapshot_busy_during_stop_retry", test_snapshot_busy_during_stop_retry },
	{ "reset_during_stop_retry", test_reset_during_stop_retry },
	{ "bank_read_failure", test_bank_read_failure },
	{ "final_bank_read_failure", test_final_bank_read_failure },
	{ "ack_failure", test_ack_failure },
	{ "ack_failure_at_wrap", test_ack_failure_at_wrap },
	{ "short_write_in_record_header", test_short_write_in_record_header },
	{ "short_write_in_bank_data", test_short_write_in_bank_data },
	{ "flush_failure", test_flush_failure },
	{ "sequence_gap", test_sequence_gap },
	{ "bank_longer_than_bank_size", test_bank_longer_than_bank_size },
	{ "bank_outside_buffer", test_bank_outside_buffer },
	{ "protocol_error_other_core", test_protocol_error_other_core },
	{ "seq_without_bank", test_seq_without_bank },
	{ "older_abi", test_older_abi },
	{ "newer_abi", test_newer_abi },
	{ "core1_only", test_core1_only },
	{ "untraced_zeroed_core", test_untraced_zeroed_core },
	{ "poll_period", test_poll_period },
	{ "zero_poll", test_zero_poll },
	{ "poll_in_loop_capture", test_poll_in_loop_capture },
};

int main(void)
{
	const char *tmp = getenv("TMPDIR");
	char dir[256];
	snprintf(dir, sizeof(dir), "%s/esp_riscv_trace_test.XXXXXX", tmp && *tmp ? tmp : "/tmp");
	if (!mkdtemp(dir)) {
		perror("mkdtemp");
		return 99;
	}

	unsigned int failures = 0;
	printf("1..%zu\n", ARRAY_SIZE(tests));
	for (size_t i = 0; i < ARRAY_SIZE(tests); i++) {
		test_name = tests[i].name;
		test_failed = false;
		snprintf(test_path, sizeof(test_path), "%s/%s.esptrace", dir, test_name);
		tests[i].run();
		if (s_session.active)
			session_clear();
		if (test_failed)
			fprintf(stderr, "%s log:\n%s", test_name, sim.log);
		remove(test_path);
		printf("%s %zu - %s\n", test_failed ? "not ok" : "ok", i + 1, test_name);
		failures += test_failed;
	}
	rmdir(dir);
	return failures ? 1 : 0;
}
