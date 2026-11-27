// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   RISC-V trace encoder control for Espressif chips                      *
 *   Copyright (C) 2026 Espressif Systems Ltd.                             *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <helper/log.h>
#include <helper/nvp.h>
#include <helper/time_support.h>
#include <target/target.h>
#include "esp.h"
#include "esp_algorithm.h"
#include "esp_riscv.h"
#include "esp_riscv_trace.h"
#include "esp_riscv_trace_desc.h"
#include "esp_riscv_trace_file.h"

#define ESP_RISCV_TRACE_STUB_STACK_SIZE 1024
#define ESP_RISCV_TRACE_STUB_ARGS       3
#define ESP_RISCV_TRACE_STUB_RETRIES    5
#define ESP_RISCV_TRACE_STUB_RETRY_MS   10
#define ESP_RISCV_TRACE_UNKNOWN_MS      (-1)
#define ESP_RISCV_TRACE_STREAM_POLL_MS  10
/* start takes the mode and the file, then options with one value each */
#define ESP_RISCV_TRACE_START_POS_ARGS  2
#define ESP_RISCV_TRACE_START_OPT_ARGS  2

/* PT 1.0 encoder trigger register, the same on every PT 1.0 chip (ESP32-C6, ESP32-H2, ESP32-H21) */
#define ESP_RISCV_TRACE_PT10_TRIGGER_REG         0x600C0020
#define ESP_RISCV_TRACE_PT10_TRIGGER_ON          BIT(0)
#define ESP_RISCV_TRACE_PT10_TRIGGER_OFF         BIT(1)
#define ESP_RISCV_TRACE_PT10_TRIGGER_RESTART_ENA BIT(3)
/* Twice the firmware FIFO timeout, so a running switch interrupt ends before the second trigger off */
#define ESP_RISCV_TRACE_PT10_STOP_WAIT_MS        4

/* One OpenOCD capture at a time. */
struct esp_riscv_trace_session {
	bool active;
	bool timer_registered; /* Duration timer is still registered */
	struct target *target; /* Target that runs the firmware start/stop functions */
	char *file;
	uint32_t core_mask;    /* BIT(core_id) for every captured core */
	uint32_t stop_func;
	uint32_t duration_ms;  /* 0 = until the stop command */
	int64_t start_ms;      /* Host time when the capture started */
	/* PT 1.0 requires stopping the encoder before halting the hart. */
	bool stop_encoder_before_halt;
	FILE *stream;          /* Stream capture output, NULL for a loop capture */
	bool poll_registered;  /* Stream poll timer is registered */
	uint32_t ocd_addr;     /* Address of the RVOC descriptor */
	uint8_t ocd_cores;     /* Number of RVOC core entries */
	uint16_t tag;          /* Expected RVOC session tag, 0 once the end is requested */
	bool output_failed;    /* A file write failed, so nothing more is written */
	uint32_t invalid_core_mask; /* Cores whose stream banks cannot be trusted */
	uint32_t reset_count;  /* Target reset count before the start, see session_reset_seen() */
	/* A finish is running. Its halt runs the event handlers, and their commands run the timers and may reset. */
	bool finishing;
	bool reset_requested;  /* A reset command ran during a finish, see session_reset_seen() */
	/* seq of the last bank read per core, 0 when none */
	uint32_t last_read_seq[ESP_RISCV_TRACE_MAX_CORES];
	/* seq of the last acknowledged bank per core, behind last_read_seq while an acknowledgment is pending */
	uint32_t last_acked_seq[ESP_RISCV_TRACE_MAX_CORES];
	/* Trace buffer per core at the start. The firmware splits it into the stream banks. */
	uint32_t buffer_addr[ESP_RISCV_TRACE_MAX_CORES];
	uint32_t capacity[ESP_RISCV_TRACE_MAX_CORES];
};

static struct esp_riscv_trace_session s_session;

static const char *const s_ocd_mode_str[] = {
	[RVOC_MODE_NONE] = "none",
	[RVOC_MODE_STREAM] = "stream",
	[RVOC_MODE_LOOP] = "loop",
};
static const char *const s_ocd_state_str[] = {
	[RVOC_STATE_IDLE] = "idle",
	[RVOC_STATE_STREAMING] = "streaming",
	[RVOC_STATE_LOOPING] = "looping",
	[RVOC_STATE_STOPPED] = "stopped",
	[RVOC_STATE_ERROR] = "error",
};
static const char *const s_ocd_error_str[] = {
	[RVOC_CORE_ERR_NONE] = "none",
	[RVOC_CORE_ERR_FIFO_OVF] = "fifo-overflow",
	[RVOC_CORE_ERR_HEAD_INVALID] = "head-invalid",
	[RVOC_CORE_ERR_FIFO_TIMEOUT] = "fifo-timeout",
	[RVOC_CORE_ERR_BANK_LOST] = "bank-lost",
};
static const char *const s_snap_state_str[] = {
	[RVTS_STATE_UNAVAILABLE] = "unavailable",
	[RVTS_STATE_READY] = "ready",
	[RVTS_STATE_CAPTURING] = "capturing",
	[RVTS_STATE_STOPPED] = "stopped",
	[RVTS_STATE_FROZEN] = "frozen",
};
static const char *const s_snap_mem_mode_str[] = {
	[RVTS_MEMORY_MODE_UNKNOWN] = "unknown",
	[RVTS_MEMORY_MODE_LINEAR] = "linear",
	[RVTS_MEMORY_MODE_LOOP] = "loop",
};
static const char *const s_snap_reason_str[] = {
	[RVTS_REASON_UNKNOWN] = "unknown",
	[RVTS_REASON_EXPLICIT_STOP] = "explicit-stop",
	[RVTS_REASON_PANIC] = "panic",
};

enum start_option {
	START_OPT_DURATION,
	START_OPT_CORES,
	START_OPT_POLL,
	START_OPT_COUNT,
};
static const struct nvp s_start_options[] = {
	{ .name = "-duration", .value = START_OPT_DURATION },
	{ .name = "-cores", .value = START_OPT_CORES },
	{ .name = "-poll", .value = START_OPT_POLL },
	{ .name = NULL, .value = START_OPT_COUNT },
};

/* Returns the name of an enum value, or "?" when the table has no name for it. */
static const char *enum_str(const char *const *names, size_t count, unsigned int value)
{
	if (value >= count || !names[value])
		return "?";
	return names[value];
}

/* Describes the resync setting, e.g. "resync every 64 packets". */
static void format_resync(char *buf, size_t size, const struct esp_riscv_trace_snapshot_core_desc *core)
{
	switch (core->resync_mode) {
	case RVTS_RESYNC_PACKET:
		snprintf(buf, size, "resync every %" PRIu32 " packets", core->resync_threshold);
		break;
	case RVTS_RESYNC_CYCLE:
		snprintf(buf, size, "resync every %" PRIu32 " cycles", core->resync_threshold);
		break;
	case RVTS_RESYNC_DISABLED:
		snprintf(buf, size, "no periodic resync");
		break;
	default:
		snprintf(buf, size, "resync unknown");
		break;
	}
}

/* Formats bytes per second as "N B/s" or "N.N KiB/s". */
static void format_rate(char *buf, size_t size, uint64_t bytes, int64_t ms)
{
	uint64_t bps = bytes * 1000 / (uint64_t)ms;
	if (bps < 1024)
		snprintf(buf, size, "%" PRIu64 " B/s", bps);
	else
		snprintf(buf, size, "%" PRIu64 ".%" PRIu64 " KiB/s", bps / 1024, bps % 1024 * 10 / 1024);
}

/* Logs one core of a written trace file. The rate is shown only when captured_ms is known. */
static void log_core_stats(const struct esp_riscv_trace_snapshot_core_desc *core, bool wrapped, int64_t captured_ms)
{
	const char *lost = core->fifo_overflow ? ", FIFO overflow: packets were lost" : "";
	char resync[40];
	char rate[32] = "";

	format_resync(resync, sizeof(resync), core);
	if (!core->head_valid) {
		LOG_INFO("  core %u: head unknown, %" PRIu32 " bytes written as is, %s%s",
			core->core_id, core->capacity, resync, lost);
	} else if (wrapped) {
		LOG_INFO("  core %u: head %" PRIu32 "/%" PRIu32 ", wrapped, %s%s",
			core->core_id, core->head_offset, core->capacity, resync, lost);
	} else {
		if (captured_ms > 0)
			format_rate(rate, sizeof(rate), core->head_offset, captured_ms);
		LOG_INFO("  core %u: head %" PRIu32 "/%" PRIu32 ", %" PRIu32 "%% full%s%s, %s%s",
			core->core_id, core->head_offset, core->capacity,
			(uint32_t)((uint64_t)core->head_offset * 100 / core->capacity),
			captured_ms > 0 ? ", " : "", rate, resync, lost);
	}
}

/* Writes the stopped cores of core_mask to an .esptrace file and logs per-core stats. captured_ms is
 * the capture time, or ESP_RISCV_TRACE_UNKNOWN_MS. */
static int write_trace_file(struct target *target, const char *path, uint32_t core_mask, uint32_t end_status,
	int64_t captured_ms)
{
	struct esp_riscv_trace_target_state state;
	int res = esp_riscv_trace_read_target_state(target, &state, NULL);
	if (res != ERROR_OK)
		return res;

	uint32_t written_mask = 0;
	uint32_t wrapped_mask = 0;
	res = esp_riscv_trace_file_write(target, &state, path, core_mask, end_status, &written_mask, &wrapped_mask);
	if (res != ERROR_OK)
		return res;

	for (unsigned int i = 0; i < state.snap.core_count; i++) {
		const struct esp_riscv_trace_snapshot_core_desc *core = &state.cores[i];
		if (core->buffer_addr && (written_mask & BIT(core->core_id)))
			log_core_stats(core, wrapped_mask & BIT(core->core_id), captured_ms);
	}
	return ERROR_OK;
}

static const char *packet_format_str(uint8_t format)
{
	switch (format) {
	case RVTS_PACKET_FORMAT_PT10: return "PT10";
	case RVTS_PACKET_FORMAT_ET20: return "ET20";
	default: return "unknown";
	}
}

/* Returns how many resets the target reported. A start or stop compares it with the count from before its halt. */
static uint32_t target_reset_count(struct target *target)
{
	return target_to_esp_riscv(target)->reset_count;
}

/* Runs a firmware function on the halted target. */
static int stub_run(struct target *target, uint32_t func_addr, uint32_t core_mask, uint32_t mode,
	uint32_t session_tag, int32_t *ret_code)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	const struct esp_dbg_stubs_ctl_data *ctl = &esp_riscv->esp.dbg_stubs.ctl_data;
	*ret_code = 0;
	if (ctl->tramp_addr == 0 || ctl->min_stack_addr == 0) {
		LOG_ERROR("Debug stubs have no trampoline or stack");
		return ERROR_FAIL;
	}

	struct esp_algorithm_run_data run = { 0 };
	run.hw = esp_riscv->esp.algo_hw;
	run.stack_size = ESP_RISCV_TRACE_STUB_STACK_SIZE;
	run.on_board.min_stack_addr = ctl->min_stack_addr;
	run.on_board.min_stack_size = ESP_DBG_STUBS_STACK_MIN_SIZE;
	run.on_board.code_buf_addr = ctl->tramp_addr;
	run.on_board.code_buf_size = ESP_DBG_STUBS_CODE_BUF_SIZE;
	int res = run.hw->run_onboard_func(target, &run, func_addr, ESP_RISCV_TRACE_STUB_ARGS, core_mask, mode,
		session_tag);
	*ret_code = run.ret_code;
	return res;
}

/* Reads which cores of core_mask a panic froze, which are stopped or frozen, and which of those left
 * data in the FIFO. */
static int trace_read_frozen(struct target *target, uint32_t core_mask, uint32_t *frozen, uint32_t *stopped,
	uint32_t *fifo_mask, bool *snapshot_busy)
{
	struct esp_riscv_trace_target_state state;
	int res = esp_riscv_trace_read_target_state(target, &state, snapshot_busy);
	if (res != ERROR_OK)
		return res;

	*frozen = 0;
	*stopped = 0;
	*fifo_mask = 0;
	for (unsigned int i = 0; i < state.snap.core_count; i++) {
		const struct esp_riscv_trace_snapshot_core_desc *core = &state.cores[i];
		uint32_t bit = BIT(core->core_id);
		bool core_stopped = esp_riscv_trace_core_is_stopped(core);
		if (core->buffer_addr == 0 || !(core_mask & bit) || !core_stopped)
			continue;
		*stopped |= bit;
		if (core->state == RVTS_STATE_FROZEN)
			*frozen |= bit;
		if (!core->fifo_empty)
			*fifo_mask |= bit;
	}
	return ERROR_OK;
}

/* What the retries of stub_call() found. The snapshot fields come from the read that found a panic, so the
 * caller needs no second read. */
struct stub_call_state {
	uint32_t frozen;
	uint32_t stopped;
	uint32_t fifo_mask;
	bool keep_halted; /* A panic froze a core, or the target ran and a panic cannot be ruled out */
	bool reset;       /* The target reset before or during the call */
};

/*
 * Runs a firmware start/stop function on the target halted by trace_halt(). resets is the reset count from
 * before trace_halt(), so a reset invalidates the firmware address. Retries briefly resume a target that was
 * running, to let pending firmware work finish. The caller must not resume the target if state->keep_halted
 * is set.
 */
static int stub_call(struct target *target, enum target_state old_state, uint32_t resets, uint32_t func_addr,
	uint32_t core_mask, uint32_t mode, uint32_t session_tag, int32_t *ret_code, struct stub_call_state *state)
{
	*ret_code = RVOC_ERR_OK;
	memset(state, 0, sizeof(*state));
	int res = ERROR_FAIL;
	if (target_reset_count(target) == resets)
		res = stub_run(target, func_addr, core_mask, mode, session_tag, ret_code);
	for (int attempt = 1; res == ERROR_OK && *ret_code == RVOC_ERR_NOT_FINISHED &&
		old_state == TARGET_RUNNING && attempt < ESP_RISCV_TRACE_STUB_RETRIES; attempt++) {
		res = esp_common_restore_target_state(target, TARGET_RUNNING);
		if (res != ERROR_OK)
			break;
		alive_sleep(ESP_RISCV_TRACE_STUB_RETRY_MS);
		enum target_state retry_state;
		res = esp_common_halt_target(target, &retry_state);
		if (target_reset_count(target) != resets) {
			res = ERROR_FAIL;
			break;
		}
		if (res != ERROR_OK) {
			state->keep_halted = (target->state == TARGET_HALTED);
			return res;
		}
		bool snapshot_busy;
		res = trace_read_frozen(target, core_mask, &state->frozen, &state->stopped, &state->fifo_mask,
			&snapshot_busy);
		if (res != ERROR_OK && !snapshot_busy) {
			state->keep_halted = true;
			LOG_ERROR("Cannot check RISC-V trace panic state. The target stays halted.");
			return res;
		}
		if (res == ERROR_OK && state->frozen) {
			state->keep_halted = true;
			return ERROR_FAIL;
		}
		/* A known snapshot update is handled by the firmware's NOT_FINISHED result. */
		res = stub_run(target, func_addr, core_mask, mode, session_tag, ret_code);
	}
	state->reset = (target_reset_count(target) != resets);
	return res;
}

/* Halts the target for a firmware call. GDB is not told, so it keeps seeing the state it had. Every call is
 * followed by trace_resume() or trace_end_halt(), also when it fails, since a halt that timed out may still land. */
static int trace_halt(struct target *target, enum target_state *old_state)
{
	esp_common_pause_gdb_event_callbacks(target, true);
	return esp_common_halt_target(target, old_state);
}

/* Ends the halt started by trace_halt() and resumes the target if it was running. A target that is no longer
 * halted, because it reset, is left as it is. */
static int trace_resume(struct target *target, enum target_state old_state)
{
	int res = ERROR_OK;
	if (target->state == TARGET_HALTED)
		res = esp_common_restore_target_state(target, old_state);
	esp_common_pause_gdb_event_callbacks(target, false);
	return res;
}

/* Tells GDB about a halt it was not told about */
static void trace_report_halt(struct target *target)
{
	struct target *gdb_target = target->gdb_service ? target->gdb_service->target : target;
	target_call_event_callbacks(gdb_target, TARGET_EVENT_GDB_HALT);
}

/* Ends the halt started by trace_halt() while keeping the target halted. GDB is told if it was running. */
static void trace_end_halt(struct target *target, enum target_state old_state)
{
	trace_resume(target, TARGET_HALTED);
	if (old_state == TARGET_RUNNING)
		trace_report_halt(target);
}

static int session_timer_cb(void *priv);
static int session_reset_cb(struct target *target, enum target_reset_mode reset_mode, void *priv);
static int stream_poll_cb(void *priv);
static void stream_end_detached(uint32_t status, const char *reason);

static void session_clear(void)
{
	if (s_session.timer_registered)
		target_unregister_timer_callback(session_timer_cb, NULL);
	if (s_session.poll_registered)
		target_unregister_timer_callback(stream_poll_cb, NULL);
	if (s_session.stream)
		fclose(s_session.stream);
	free(s_session.file);
	memset(&s_session, 0, sizeof(s_session));
}

/* A reset or reflash ends the capture. The old firmware functions must not be called again.
 * Registered once and never removed, because the reset callback list cannot drop entries while it runs. */
static int session_reset_cb(struct target *target, enum target_reset_mode reset_mode, void *priv)
{
	/* A running finish still uses the session, so it ends the capture itself. */
	if (s_session.active && s_session.finishing) {
		s_session.reset_requested = true;
		return ERROR_OK;
	}
	if (s_session.stream) {
		stream_end_detached(ESPTRACE_TERM_RESET, "target reset");
	} else if (s_session.active) {
		LOG_WARNING("Target reset. RISC-V trace capture to %s was dropped.", s_session.file);
		session_clear();
	}
	return ERROR_OK;
}

/* True when the target reported a reset after the start. A reset the target does itself, such as a watchdog or
 * esp_restart(), is seen by a poll, also inside a halt, so a running finish or the next poll ends the capture. */
static bool session_reset_seen(void)
{
	return s_session.reset_requested || target_reset_count(s_session.target) != s_session.reset_count;
}

/* Ends a capture whose target reset, without calling the firmware that runs after the reset. A stream gets a
 * TERMINAL RESET record, and a loop capture is dropped. */
static int session_end_reset(struct target *target, enum target_state old_state)
{
	trace_resume(target, old_state);
	if (s_session.stream) {
		stream_end_detached(ESPTRACE_TERM_RESET, "target reset");
		return ERROR_OK;
	}
	LOG_WARNING("Target reset. RISC-V trace capture to %s was dropped.", s_session.file);
	session_clear();
	return ERROR_FAIL;
}

static void session_begin(struct target *target, char *file, FILE *stream, uint16_t tag,
	const struct esp_riscv_trace_target_state *state, uint32_t core_mask, uint32_t duration_ms, uint32_t resets)
{
	static bool reset_cb_registered;

	s_session.active = true;
	s_session.target = target;
	s_session.reset_count = resets;
	s_session.file = file;
	s_session.stream = stream;
	s_session.tag = tag;
	s_session.ocd_addr = state->ocd_addr;
	s_session.ocd_cores = state->ocd.hdr.core_count;
	s_session.stop_func = state->ocd.hdr.stop;
	s_session.core_mask = core_mask;
	s_session.duration_ms = duration_ms;
	s_session.start_ms = timeval_ms();
	s_session.stop_encoder_before_halt = false;
	for (unsigned int i = 0; i < state->snap.core_count; i++) {
		const struct esp_riscv_trace_snapshot_core_desc *core = &state->cores[i];
		/* The descriptor of an untraced core is zeroed, so its core_id reads as 0. */
		if (core->buffer_addr == 0 || !(core_mask & BIT(core->core_id)))
			continue;
		if (core->packet_format == RVTS_PACKET_FORMAT_PT10)
			s_session.stop_encoder_before_halt = true;
		s_session.buffer_addr[core->core_id] = core->buffer_addr;
		s_session.capacity[core->core_id] = core->capacity;
	}
	if (!reset_cb_registered) {
		int res = target_register_reset_callback(session_reset_cb, NULL);
		reset_cb_registered = (res == ERROR_OK);
	}
}

/* Maps a stub stop result to the released and stopped core masks and logs the outcome.
 * The firmware ends every OpenOCD capture it stops, so the result applies to all of them. */
static void session_stop_result(int res, int32_t ret, uint32_t *released, uint32_t *stopped,
	bool *fifo_not_empty)
{
	*released = 0;
	*stopped = 0;
	*fifo_not_empty = false;
	if (res == ERROR_OK && (ret == RVOC_ERR_OK || ret == RVOC_ERR_TIMEOUT)) {
		*released = s_session.core_mask;
		*stopped = *released;
		*fifo_not_empty = (ret == RVOC_ERR_TIMEOUT);
	} else if (res == ERROR_OK && ret == RVOC_ERR_INVALID_STATE) {
		LOG_WARNING("RISC-V trace cores 0x%" PRIx32 " are no longer in an OpenOCD capture. The capture is lost.",
			s_session.core_mask);
		*released = s_session.core_mask;
	} else if (res == ERROR_OK) {
		LOG_ERROR("RISC-V trace stop failed (esp_err 0x%" PRIx32 ")", (uint32_t)ret);
	}
}

/* How the finish of a capture left the session cores */
struct session_stop {
	uint32_t frozen;     /* Cores a panic froze */
	uint32_t released;   /* Cores no longer in the capture, 0 when the session must stay */
	uint32_t stopped;    /* Released cores whose trace can be written */
	bool fifo_not_empty; /* A stopped core left data in its FIFO */
	bool report_halt;    /* GDB must be told about the halt */
	bool in_switch;      /* The target was halted with a core inside a bank switch interrupt */
	bool reset;          /* The halt or the stop found a target reset */
};

/* Halts the target with trace_halt() and stops the session cores. After a panic the firmware must not run,
 * so the frozen cores are released without the stop function, and old_state becomes TARGET_HALTED, since
 * resuming would run the faulting code again. When a panic cannot be ruled out, old_state also becomes
 * TARGET_HALTED, and the cores stay in the capture. After a reset the firmware is not called either. */
static int session_halt_and_stop(struct target *target, enum target_state *old_state, struct session_stop *stop)
{
	uint32_t fifo_mask;
	bool snapshot_busy;

	memset(stop, 0, sizeof(*stop));
	int res = trace_halt(target, old_state);
	stop->reset = session_reset_seen();
	if (res != ERROR_OK || stop->reset)
		return res;
	res = trace_read_frozen(target, s_session.core_mask, &stop->frozen, &stop->stopped, &fifo_mask,
		&snapshot_busy);
	if (res != ERROR_OK) {
		if (!snapshot_busy) {
			stop->report_halt = (*old_state == TARGET_RUNNING);
			*old_state = TARGET_HALTED;
			LOG_ERROR("Cannot check RISC-V trace panic state. The target stays halted.");
		}
		return res;
	}
	if (!stop->frozen) {
		int32_t ret;
		struct stub_call_state state;
		res = stub_call(target, *old_state, s_session.reset_count, s_session.stop_func, s_session.core_mask,
			RVOC_MODE_NONE, RVOC_SESSION_TAG_NONE, &ret, &state);
		stop->reset = state.reset;
		if (stop->reset)
			return res;
		/* The snapshot was not busy and a halted target is not resumed for a retry, so the firmware waits for
		 * a bank switch interrupt that the halt stopped. */
		stop->in_switch = (res == ERROR_OK && ret == RVOC_ERR_NOT_FINISHED && *old_state != TARGET_RUNNING);
		if (state.keep_halted) {
			stop->report_halt = (*old_state == TARGET_RUNNING);
			*old_state = TARGET_HALTED;
		}
		if (state.frozen) {
			stop->frozen = state.frozen;
			stop->stopped = state.stopped;
			fifo_mask = state.fifo_mask;
			res = ERROR_OK;
		} else if (!stop->in_switch) {
			session_stop_result(res, ret, &stop->released, &stop->stopped, &stop->fifo_not_empty);
		}
	}
	if (stop->frozen) {
		stop->released = s_session.core_mask;
		stop->fifo_not_empty = (fifo_mask != 0);
		stop->report_halt |= (*old_state == TARGET_RUNNING);
		*old_state = TARGET_HALTED;
	}
	if (stop->fifo_not_empty)
		LOG_WARNING("RISC-V trace FIFO did not empty. The capture tail may be incomplete.");
	return res;
}

/* Stops a PT 1.0 encoder while the target runs, so tracing during the coming halt does not overwrite
 * the capture. PT 1.0 chips are single-core. A failure is logged and the stop function still stops the
 * encoder. */
static void session_stop_pt10_encoder(struct target *target)
{
	uint32_t trigger;
	int res = target_read_u32(target, ESP_RISCV_TRACE_PT10_TRIGGER_REG, &trigger);
	if (res != ERROR_OK) {
		LOG_WARNING("Cannot read the RISC-V trace trigger register. The halt may overwrite the capture.");
		return;
	}
	trigger &= ~(ESP_RISCV_TRACE_PT10_TRIGGER_ON | ESP_RISCV_TRACE_PT10_TRIGGER_RESTART_ENA);
	trigger |= ESP_RISCV_TRACE_PT10_TRIGGER_OFF;
	res = target_write_u32(target, ESP_RISCV_TRACE_PT10_TRIGGER_REG, trigger);
	if (res != ERROR_OK)
		LOG_WARNING("Cannot write the RISC-V trace trigger register. The halt may overwrite the capture.");
}

/* True when seq a comes after seq b modulo 2^32. */
static bool seq_after(uint32_t a, uint32_t b)
{
	return (int32_t)(a - b) > 0;
}

/* Returns the next session tag, never RVOC_SESSION_TAG_NONE. */
static uint16_t stream_next_tag(void)
{
	static uint16_t counter;

	counter++;
	if (counter == RVOC_SESSION_TAG_NONE)
		counter++;
	return counter;
}

/* Stops a stream that the start command could not set up, then ends the halt started by trace_halt(). Session
 * tag 0 comes first, so a core whose stop fails ends its stream at the next bank switch instead of waiting for
 * OpenOCD with interrupts masked. After a reset nothing is left to stop. A panic also ends the stream, and the
 * target stays halted. */
static void stream_cancel_start(struct target *target, enum target_state old_state, uint32_t resets,
	uint32_t ocd_addr, uint32_t stop_func, uint32_t core_mask)
{
	int32_t ret;
	struct stub_call_state state;
	int res = target_write_u16(target, ocd_addr + RVOC_HDR_OFF_SESSION_TAG, RVOC_SESSION_TAG_NONE);
	int stop_res = stub_call(target, old_state, resets, stop_func, core_mask, RVOC_MODE_NONE,
		RVOC_SESSION_TAG_NONE, &ret, &state);
	if (state.keep_halted)
		trace_end_halt(target, old_state);
	else
		trace_resume(target, old_state);
	if (state.frozen || state.reset)
		return;
	if (stop_res == ERROR_OK && (ret == RVOC_ERR_OK || ret == RVOC_ERR_TIMEOUT))
		return;
	if (stop_res == ERROR_OK)
		LOG_ERROR("RISC-V trace stop failed (esp_err 0x%" PRIx32 ")", (uint32_t)ret);
	LOG_ERROR("RISC-V trace cores 0x%" PRIx32 " may still be streaming%s. Reset the target.", core_mask,
		res == ERROR_OK ? "" : ", and the application stops at the next full bank");
}

/* Frees the path of a start that failed and removes the stream file created for it, if any. */
static void start_drop_file(char *file, FILE *stream)
{
	esp_riscv_trace_stream_file_discard(stream, file);
	free(file);
}

/* Acknowledges the last bank read of a core. On failure the acknowledgment stays pending. */
static int stream_ack(struct target *target, unsigned int core_id)
{
	uint32_t seq = s_session.last_read_seq[core_id];
	uint32_t entry = RVOC_CORE_ADDR(s_session.ocd_addr, core_id);
	int res = target_write_u32(target, entry + RVOC_CORE_OFF_ACK_SEQ, seq);
	if (res != ERROR_OK) {
		LOG_WARNING("RISC-V trace core %u bank %" PRIu32 " acknowledgment failed, retrying at the next poll",
			core_id, seq);
		return res;
	}
	s_session.last_acked_seq[core_id] = seq;
	return ERROR_OK;
}

/* A failed read leaves the bank unacknowledged. A failed file write ends output. */
static int stream_write_bank(struct target *target, unsigned int core_id,
	const struct esp_riscv_trace_ocd_core *entry, int b)
{
	uint32_t len = entry->bank_len[b];
	uint32_t bank_seq = entry->bank_seq[b];
	uint8_t *data = NULL;

	if (len) {
		data = malloc(len);
		if (!data) {
			LOG_ERROR("Out of memory");
			return ERROR_FAIL;
		}
		int res = target_read_buffer(target, entry->bank_addr[b], len, data);
		if (res != ERROR_OK) {
			free(data);
			return res;
		}
	}
	/* The bank is in host memory, so firmware may reuse it before the file write. */
	s_session.last_read_seq[core_id] = bank_seq;
	stream_ack(target, core_id);
	int res = esp_riscv_trace_stream_write_epoch(s_session.stream, core_id, bank_seq, data, len);
	free(data);
	if (res != ERROR_OK)
		s_session.output_failed = true;
	return res;
}

/* Bank fields come from target memory, so a corrupted descriptor must not make the host read beyond the trace
 * buffer of the core. */
static bool stream_bank_valid(unsigned int core_id, const struct esp_riscv_trace_ocd_core *entry, int b)
{
	uint64_t start = s_session.buffer_addr[core_id];
	uint64_t end = start + s_session.capacity[core_id];
	return entry->bank_size <= s_session.capacity[core_id] / RVOC_BANK_COUNT &&
		entry->bank_len[b] <= entry->bank_size &&
		entry->bank_addr[b] >= start && entry->bank_addr[b] + (uint64_t)entry->bank_size <= end;
}

/* Reads, acknowledges and writes the banks of a core after last_read_seq up to seq, oldest first. */
static int stream_collect_core(struct target *target, unsigned int core_id, uint32_t seq, bool *protocol)
{
	if (seq == s_session.last_read_seq[core_id])
		return ERROR_OK;
	/* Within a capture the firmware only moves seq forward. */
	if (!seq_after(seq, s_session.last_read_seq[core_id])) {
		LOG_ERROR("RISC-V trace core %u sequence went back from %" PRIu32 " to %" PRIu32, core_id,
			s_session.last_read_seq[core_id], seq);
		*protocol = true;
		return ERROR_FAIL;
	}

	/* The bank fields are trusted up to seq only from a read that started after seq was seen. */
	struct esp_riscv_trace_ocd_core entry;
	int res = esp_riscv_trace_read_ocd_core(target, s_session.ocd_addr, core_id, &entry);
	while (res == ERROR_OK && seq_after(seq, s_session.last_read_seq[core_id])) {
		uint32_t next = s_session.last_read_seq[core_id] + 1;
		int b = 0;
		while (b < RVOC_BANK_COUNT && entry.bank_seq[b] != next)
			b++;
		if (b == RVOC_BANK_COUNT || !stream_bank_valid(core_id, &entry, b)) {
			LOG_ERROR("RISC-V trace core %u published an inconsistent bank (seq %" PRIu32 ")", core_id, seq);
			*protocol = true;
			return ERROR_FAIL;
		}
		res = stream_write_bank(target, core_id, &entry, b);
	}
	return res;
}

/* Returns the TERMINAL status for a core that left STREAMING. Firmware moves a streaming core only to STOPPED
 * or ERROR. Any other state, such as IDLE after a reset OpenOCD did not see, is a protocol error. */
static uint32_t stream_end_status(uint8_t state)
{
	if (state == RVOC_STATE_STOPPED)
		return ESPTRACE_TERM_STOP;
	if (state == RVOC_STATE_ERROR)
		return ESPTRACE_TERM_TARGET_ERROR;
	return ESPTRACE_TERM_PROTOCOL;
}

/* Ends a stream with a TERMINAL record of unknown core states, without target access. */
static void stream_end_detached(uint32_t status, const char *reason)
{
	struct esptrace_terminal_core term[ESP_RISCV_TRACE_MAX_CORES];
	unsigned int count = 0;

	for (unsigned int core_id = 0; core_id < ESP_RISCV_TRACE_MAX_CORES; core_id++) {
		if (!(s_session.core_mask & BIT(core_id)))
			continue;
		term[count].core_id = core_id;
		term[count].state = ESPTRACE_TERM_UNKNOWN;
		term[count].error = ESPTRACE_TERM_UNKNOWN;
		term[count].last_seq = s_session.last_read_seq[core_id];
		count++;
	}
	if (!s_session.output_failed)
		esp_riscv_trace_stream_write_terminal(s_session.stream, status, term, count);
	LOG_WARNING("RISC-V trace stream capture to %s ended (%s). Banks not read before are lost.",
		s_session.file, reason);
	for (unsigned int i = 0; i < count; i++)
		LOG_INFO("  core %u: last epoch %" PRIu32, term[i].core_id, term[i].last_seq);
	session_clear();
}

static bool stream_check_session(const struct esp_riscv_trace_ocd_hdr *hdr)
{
	if (hdr->magic == RVOC_MAGIC && hdr->session_tag == s_session.tag)
		return true;

	LOG_WARNING("RISC-V trace descriptor magic 0x%08" PRIx32 " tag %u, expected tag %u",
		hdr->magic, hdr->session_tag, s_session.tag);
	stream_end_detached(ESPTRACE_TERM_TAG_MISMATCH, "session tag mismatch");
	return false;
}

/* Ends a stream with a TERMINAL record, none after a file write failed. If the halt or the stop fails,
 * the poll goes on with tag 0. After a panic the firmware must not run and the target stays halted. */
static int stream_finish(uint32_t status, const char *reason)
{
	struct target *target = s_session.target;

	if (s_session.finishing)
		return ERROR_OK;
	if (session_reset_seen()) {
		stream_end_detached(ESPTRACE_TERM_RESET, "target reset");
		return ERROR_OK;
	}

	struct esp_riscv_trace_ocd ocd;
	int res = esp_riscv_trace_read_ocd(target, s_session.ocd_addr, s_session.ocd_cores, &ocd);
	if (res != ERROR_OK)
		return res;
	if (!stream_check_session(&ocd.hdr))
		return ERROR_OK;

	/* A zero tag keeps the switch interrupts from restarting the encoder. */
	res = target_write_u16(target, s_session.ocd_addr + RVOC_HDR_OFF_SESSION_TAG, RVOC_SESSION_TAG_NONE);
	if (res != ERROR_OK)
		return res;
	s_session.tag = RVOC_SESSION_TAG_NONE;
	if (s_session.stop_encoder_before_halt && target->state == TARGET_RUNNING) {
		/* A switch interrupt that read the tag before it became 0 can restart the encoder once. */
		session_stop_pt10_encoder(target);
		alive_sleep(ESP_RISCV_TRACE_PT10_STOP_WAIT_MS);
		session_stop_pt10_encoder(target);
	}

	enum target_state old_state;
	struct session_stop stop;
	s_session.finishing = true;
	res = session_halt_and_stop(target, &old_state, &stop);
	/* The banks of the firmware that runs after a reset are not read. */
	if (stop.reset)
		return session_end_reset(target, old_state);
	if (!stop.released) {
		trace_resume(target, old_state);
		if (stop.report_halt)
			trace_report_halt(target);
		s_session.finishing = false;
		if (res != ERROR_OK) {
			LOG_ERROR("RISC-V trace capture is still open. Run 'esp riscv_trace stop' to retry.");
			return res;
		}
		LOG_ERROR("RISC-V trace cores 0x%" PRIx32 " are still streaming%s. "
			"Resume the target, then run 'esp riscv_trace stop' again.", s_session.core_mask,
			stop.in_switch ? ": a core is halted inside the trace bank switch interrupt" : "");
		return ERROR_FAIL;
	}
	if (s_session.invalid_core_mask)
		status = ESPTRACE_TERM_PROTOCOL;

	/* The target is halted and stopped, so one read gives every core's final seq. stream_collect_core() then
	 * reads the entry of a core with banks to collect, as the poll does. */
	int read_res = esp_riscv_trace_read_ocd(target, s_session.ocd_addr, s_session.ocd_cores, &ocd);
	struct esptrace_terminal_core term[ESP_RISCV_TRACE_MAX_CORES];
	unsigned int count = 0;
	res = read_res;
	for (unsigned int core_id = 0; core_id < ESP_RISCV_TRACE_MAX_CORES; core_id++) {
		if (!(s_session.core_mask & BIT(core_id)))
			continue;
		const struct esp_riscv_trace_ocd_core *oc = &ocd.cores[core_id];
		bool protocol = false;
		int core_res = read_res;
		if (core_res == ERROR_OK && !(s_session.invalid_core_mask & BIT(core_id)) && !s_session.output_failed)
			core_res = stream_collect_core(target, core_id, oc->seq, &protocol);
		if (protocol)
			status = ESPTRACE_TERM_PROTOCOL;
		/* An unknown state in the TERMINAL record marks a core whose last banks may be missing. */
		bool unknown = read_res != ERROR_OK || (core_res != ERROR_OK && !protocol);
		if (unknown && !s_session.output_failed)
			LOG_WARNING("RISC-V trace core %u final banks were not read. The capture tail may be missing.",
				core_id);
		if (res == ERROR_OK)
			res = core_res;
		term[count].core_id = core_id;
		term[count].state = unknown ? ESPTRACE_TERM_UNKNOWN : oc->state;
		term[count].error = unknown ? ESPTRACE_TERM_UNKNOWN : oc->error;
		term[count].last_seq = s_session.last_read_seq[core_id];
		count++;
	}
	/* A panic often explains an inconsistent descriptor, and it is why the target stays halted. */
	if (stop.frozen) {
		status = ESPTRACE_TERM_PANIC;
		reason = "panic";
	}
	int term_res = ERROR_FAIL;
	if (!s_session.output_failed)
		term_res = esp_riscv_trace_stream_write_terminal(s_session.stream, status, term, count);
	int resume_res = trace_resume(target, old_state);
	if (stop.report_halt)
		trace_report_halt(target);

	int64_t captured_ms = timeval_ms() - s_session.start_ms;
	LOG_INFO("RISC-V trace stream capture to %s ended (%s), %" PRId64 ".%03" PRId64 " s captured",
		s_session.file, reason, captured_ms / 1000, captured_ms % 1000);
	for (unsigned int i = 0; i < count; i++)
		LOG_INFO("  core %u: last epoch %" PRIu32, term[i].core_id, term[i].last_seq);
	session_clear();
	if (res == ERROR_OK)
		res = term_res;
	if (res == ERROR_OK)
		res = resume_res;
	return res;
}

/* Collects the banks every session core published since the last poll. */
static int stream_poll_cb(void *priv)
{
	if (s_session.finishing)
		return ERROR_OK;
	if (session_reset_seen()) {
		stream_end_detached(ESPTRACE_TERM_RESET, "target reset");
		return ERROR_OK;
	}
	/* After a file write failure, or a finish that failed after it cleared the tag, only 'esp riscv_trace stop'
	 * or a reset can end the session. With the tag cleared the firmware stops streaming by itself. */
	if (s_session.output_failed || s_session.tag == RVOC_SESSION_TAG_NONE)
		return ERROR_OK;

	if (s_session.duration_ms && timeval_ms() - s_session.start_ms >= s_session.duration_ms) {
		stream_finish(ESPTRACE_TERM_STOP, "duration elapsed");
		return ERROR_OK;
	}

	struct target *target = s_session.target;
	struct esp_riscv_trace_ocd ocd;
	int res = esp_riscv_trace_read_ocd(target, s_session.ocd_addr, s_session.ocd_cores, &ocd);
	if (res != ERROR_OK)
		return ERROR_OK;
	if (!stream_check_session(&ocd.hdr))
		return ERROR_OK;

	if (s_session.invalid_core_mask) {
		stream_finish(ESPTRACE_TERM_PROTOCOL, "inconsistent trace descriptor");
		return ERROR_OK;
	}
	for (unsigned int core_id = 0; core_id < ESP_RISCV_TRACE_MAX_CORES; core_id++) {
		if (!(s_session.core_mask & BIT(core_id)))
			continue;
		const struct esp_riscv_trace_ocd_core *oc = &ocd.cores[core_id];
		if (oc->state != RVOC_STATE_STREAMING) {
			uint32_t status = stream_end_status(oc->state);
			/* The bank fields of a core in an unexpected state cannot be trusted. */
			if (status == ESPTRACE_TERM_PROTOCOL)
				s_session.invalid_core_mask |= BIT(core_id);
			LOG_WARNING("RISC-V trace core %u left streaming (state %s, error %s)", core_id,
				enum_str(s_ocd_state_str, ARRAY_SIZE(s_ocd_state_str), oc->state),
				enum_str(s_ocd_error_str, ARRAY_SIZE(s_ocd_error_str), oc->error));
			stream_finish(status, "core left streaming");
			return ERROR_OK;
		}
		bool ack_pending = s_session.last_acked_seq[core_id] != s_session.last_read_seq[core_id];
		if (ack_pending)
			stream_ack(target, core_id);
		bool protocol = false;
		stream_collect_core(target, core_id, oc->seq, &protocol);
		if (protocol) {
			s_session.invalid_core_mask |= BIT(core_id);
			stream_finish(ESPTRACE_TERM_PROTOCOL, "inconsistent trace descriptor");
			return ERROR_OK;
		}
		if (s_session.output_failed) {
			stream_finish(ESPTRACE_TERM_STOP, "trace file write failed");
			return ERROR_OK;
		}
	}
	return ERROR_OK;
}

/* Stops the session cores and writes the file while the target stays halted, so the app cannot
 * restart tracing before the buffers are copied. If the stop function fails, the session stays and
 * the stop can be run again. After a panic the firmware must not run, so frozen cores are written
 * without the stop function. */
static int session_finish(const char *reason)
{
	if (s_session.timer_registered) {
		target_unregister_timer_callback(session_timer_cb, NULL);
		s_session.timer_registered = false;
	}
	if (s_session.stream)
		return stream_finish(ESPTRACE_TERM_STOP, reason);

	struct target *target = s_session.target;
	if (s_session.stop_encoder_before_halt && target->state == TARGET_RUNNING)
		session_stop_pt10_encoder(target);

	int64_t captured_ms = timeval_ms() - s_session.start_ms;
	enum target_state old_state;
	struct session_stop stop;
	s_session.finishing = true;
	int res = session_halt_and_stop(target, &old_state, &stop);
	if (stop.reset)
		return session_end_reset(target, old_state);
	if (stop.frozen) {
		if (stop.released & ~stop.stopped)
			LOG_WARNING("RISC-V trace cores 0x%" PRIx32 " did not stop at the panic. Their data is lost.",
				stop.released & ~stop.stopped);
		/* The target sat halted at the panic, so the capture time is not known. */
		captured_ms = ESP_RISCV_TRACE_UNKNOWN_MS;
	}

	int write_res = ERROR_OK;
	if (stop.stopped) {
		if (stop.frozen)
			LOG_INFO("RISC-V trace loop capture on cores 0x%" PRIx32 " was frozen by a panic (%s)",
				stop.frozen, reason);
		else
			LOG_INFO("RISC-V trace loop capture stopped (%s), %" PRId64 ".%03" PRId64 " s captured", reason,
				captured_ms / 1000, captured_ms % 1000);
		write_res = write_trace_file(target, s_session.file, stop.stopped,
			stop.fifo_not_empty ? ESPTRACE_END_FIFO_NOT_EMPTY : ESPTRACE_END_OK, captured_ms);
	}

	int resume_res = trace_resume(target, old_state);
	if (stop.report_halt)
		trace_report_halt(target);
	if (res == ERROR_OK)
		res = write_res;
	if (res == ERROR_OK)
		res = resume_res;

	if (!stop.released) {
		s_session.finishing = false;
		LOG_ERROR("RISC-V trace cores 0x%" PRIx32 " are still capturing. Run 'esp riscv_trace stop' again.",
			s_session.core_mask);
		return ERROR_FAIL;
	}
	session_clear();
	/* Released cores with nothing written mean the capture is lost */
	if (res == ERROR_OK && !stop.stopped)
		res = ERROR_FAIL;
	return res;
}

static int session_timer_cb(void *priv)
{
	/* One-shot timers are unregistered by the caller after this returns. */
	s_session.timer_registered = false;
	session_finish("duration elapsed");
	return ERROR_OK;
}

static struct target *get_trace_target(struct command_invocation *cmd)
{
	struct target *target = esp_common_dbg_stubs_target(get_current_target(cmd->ctx));
	if (!target)
		command_print(cmd, "Debug stubs table not found. Reset the target with OpenOCD connected.");
	return target;
}

/* Parses the start options after the mode and the file, each at most once. */
static COMMAND_HELPER(parse_start_options, uint32_t mode, uint32_t *duration_ms, uint32_t *core_mask,
	bool *cores_given, uint32_t *poll_ms)
{
	bool given[START_OPT_COUNT] = { false };
	for (unsigned int i = ESP_RISCV_TRACE_START_POS_ARGS; i < CMD_ARGC; i += ESP_RISCV_TRACE_START_OPT_ARGS) {
		const char *name = CMD_ARGV[i];
		const struct nvp *opt = nvp_name2value(s_start_options, name);
		if (!opt->name) {
			command_print(CMD, "Unknown option '%s'", name);
			return ERROR_COMMAND_ARGUMENT_INVALID;
		}
		if (given[opt->value]) {
			command_print(CMD, "Option '%s' is given more than once", name);
			return ERROR_COMMAND_ARGUMENT_INVALID;
		}
		if (i + 1 >= CMD_ARGC) {
			command_print(CMD, "Option '%s' needs a value", name);
			return ERROR_COMMAND_ARGUMENT_INVALID;
		}
		given[opt->value] = true;

		if (opt->value == START_OPT_POLL && mode != RVOC_MODE_STREAM) {
			command_print(CMD, "Option '%s' applies to a stream capture only", name);
			return ERROR_COMMAND_ARGUMENT_INVALID;
		}
		uint32_t value;
		int res = parse_u32(CMD_ARGV[i + 1], &value);
		if (res != ERROR_OK) {
			command_print(CMD, "%s option value ('%s') is not valid", opt->name + 1, CMD_ARGV[i + 1]);
			return res;
		}
		switch (opt->value) {
		case START_OPT_DURATION:
			*duration_ms = value;
			break;
		case START_OPT_CORES:
			*core_mask = value;
			break;
		case START_OPT_POLL:
			if (value == 0) {
				command_print(CMD, "Option '%s' must be at least 1 ms", name);
				return ERROR_COMMAND_ARGUMENT_INVALID;
			}
			*poll_ms = value;
			break;
		}
	}
	*cores_given = given[START_OPT_CORES];
	return ERROR_OK;
}

COMMAND_HANDLER(esp_riscv_trace_cmd_dump)
{
	if (CMD_ARGC != 1)
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (s_session.active) {
		command_print(CMD, "Cannot dump: an OpenOCD capture to %s is active.", s_session.file);
		command_print(CMD, "Run 'esp riscv_trace stop' to write it.");
		return ERROR_FAIL;
	}

	struct target *target = get_trace_target(CMD);
	if (!target)
		return ERROR_FAIL;
	return write_trace_file(target, CMD_ARGV[0], UINT32_MAX, ESPTRACE_END_OK, ESP_RISCV_TRACE_UNKNOWN_MS);
}

COMMAND_HANDLER(esp_riscv_trace_cmd_stop)
{
	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;
	if (!s_session.active) {
		command_print(CMD, "Nothing to stop: no RISC-V trace capture was started");
		return ERROR_FAIL;
	}
	return session_finish("stop command");
}

COMMAND_HANDLER(esp_riscv_trace_cmd_start)
{
	if (CMD_ARGC < ESP_RISCV_TRACE_START_POS_ARGS)
		return ERROR_COMMAND_SYNTAX_ERROR;

	if (s_session.active) {
		command_print(CMD, "Cannot start: a RISC-V trace capture is already running. Stop it first.");
		return ERROR_FAIL;
	}

	uint32_t mode;
	if (!strcmp(CMD_ARGV[0], "loop")) {
		mode = RVOC_MODE_LOOP;
	} else if (!strcmp(CMD_ARGV[0], "stream")) {
		mode = RVOC_MODE_STREAM;
	} else {
		return ERROR_COMMAND_SYNTAX_ERROR;
	}

	uint32_t duration_ms = 0;
	uint32_t core_mask = UINT32_MAX;
	bool cores_given;
	uint32_t poll_ms = ESP_RISCV_TRACE_STREAM_POLL_MS;
	int res = CALL_COMMAND_HANDLER(parse_start_options, mode, &duration_ms, &core_mask, &cores_given, &poll_ms);
	if (res != ERROR_OK)
		return res;

	struct target *target = get_trace_target(CMD);
	if (!target)
		return ERROR_FAIL;

	/* The descriptors give the firmware functions, which a later reset makes invalid. */
	uint32_t resets = target_reset_count(target);
	struct esp_riscv_trace_target_state state;
	res = esp_riscv_trace_read_target_state(target, &state, NULL);
	if (res != ERROR_OK)
		return res;
	if (state.ocd.hdr.start == 0) {
		command_print(CMD, "RISC-V trace start/stop is disabled in firmware (ESP_RISCV_TRACE_AUTOSTART).");
		command_print(CMD, "Use 'esp riscv_trace dump' to read the trace.");
		return ERROR_FAIL;
	}

	uint32_t traced_mask = 0;
	for (unsigned int i = 0; i < state.snap.core_count; i++) {
		if (!state.cores[i].buffer_addr)
			continue;
		if (state.cores[i].core_id >= state.ocd.hdr.core_count) {
			command_print(CMD, "Inconsistent RISC-V trace descriptors. Snapshot has core %u, RVOC has %u cores",
				state.cores[i].core_id, state.ocd.hdr.core_count);
			return ERROR_FAIL;
		}
		traced_mask |= BIT(state.cores[i].core_id);
	}
	if (cores_given && (core_mask & ~traced_mask)) {
		command_print(CMD, "Core mask 0x%" PRIx32 " includes cores that are not traced (traced 0x%" PRIx32 ")",
			core_mask, traced_mask);
		return ERROR_FAIL;
	}
	core_mask &= traced_mask;
	if (core_mask == 0) {
		command_print(CMD, "No traced core to capture");
		return ERROR_FAIL;
	}

	char *file = strdup(CMD_ARGV[1]);
	if (!file) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}

	/* A path that cannot be written fails here, before the target halts. The header comes after the start. */
	FILE *stream = NULL;
	if (mode == RVOC_MODE_STREAM) {
		res = esp_riscv_trace_stream_file_create(file, &stream);
		if (res != ERROR_OK) {
			free(file);
			return res;
		}
	}

	enum target_state old_state;
	res = trace_halt(target, &old_state);
	if (res != ERROR_OK) {
		trace_resume(target, old_state);
		start_drop_file(file, stream);
		return res;
	}

	uint16_t tag = RVOC_SESSION_TAG_NONE;
	if (mode == RVOC_MODE_STREAM)
		tag = stream_next_tag();
	int32_t ret;
	struct stub_call_state call_state;
	res = stub_call(target, old_state, resets, state.ocd.hdr.start, core_mask, mode, tag, &ret, &call_state);
	if (call_state.reset) {
		command_print(CMD, "RISC-V trace start failed: the target reset.");
		trace_resume(target, old_state);
		start_drop_file(file, stream);
		return ERROR_FAIL;
	}
	if (call_state.keep_halted) {
		command_print(CMD, "RISC-V trace start failed: %s. The target stays halted.",
			call_state.frozen ? "the target panicked" : "the panic state could not be read");
		trace_end_halt(target, old_state);
		start_drop_file(file, stream);
		return ERROR_FAIL;
	}
	if (res != ERROR_OK || ret != RVOC_ERR_OK) {
		/* The firmware starts all cores or none. A failed run leaves the target state unknown. */
		if (res == ERROR_OK)
			command_print(CMD, "RISC-V trace start failed (esp_err 0x%" PRIx32 ")", (uint32_t)ret);
		else
			command_print(CMD, "RISC-V trace start failed, target state unknown. Reset the target.");
		trace_resume(target, old_state);
		start_drop_file(file, stream);
		return res != ERROR_OK ? res : ERROR_FAIL;
	}

	/* The file header holds the descriptors as the stream start left them. */
	if (stream) {
		uint32_t ocd_addr = state.ocd_addr;
		uint32_t stop_func = state.ocd.hdr.stop;
		res = esp_riscv_trace_read_target_state(target, &state, NULL);
		if (res == ERROR_OK)
			res = esp_riscv_trace_stream_write_header(target, &state, stream, core_mask);
		if (res != ERROR_OK) {
			stream_cancel_start(target, old_state, resets, ocd_addr, stop_func, core_mask);
			start_drop_file(file, stream);
			return res;
		}
	}
	session_begin(target, file, stream, tag, &state, core_mask, duration_ms, resets);

	res = trace_resume(target, old_state);
	if (res == ERROR_OK && stream) {
		res = target_register_timer_callback(stream_poll_cb, poll_ms, TARGET_TIMER_TYPE_PERIODIC, NULL);
		if (res == ERROR_OK)
			s_session.poll_registered = true;
	}
	/* The stream poll ends a timed stream. */
	if (res == ERROR_OK && duration_ms && !stream) {
		res = target_register_timer_callback(session_timer_cb, duration_ms, TARGET_TIMER_TYPE_ONESHOT, NULL);
		if (res == ERROR_OK)
			s_session.timer_registered = true;
	}
	if (res != ERROR_OK) {
		session_finish("start failed");
		return res;
	}

	command_print(CMD, "RISC-V trace %s capture started on cores 0x%" PRIx32 "%s", CMD_ARGV[0], core_mask,
		duration_ms ? "" : ". Run 'esp riscv_trace stop' to write the file.");
	return ERROR_OK;
}

COMMAND_HANDLER(esp_riscv_trace_cmd_info)
{
	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct target *target = get_trace_target(CMD);
	if (!target)
		return ERROR_FAIL;

	struct esp_riscv_trace_target_state state;
	int res = esp_riscv_trace_read_target_state(target, &state, NULL);
	if (res != ERROR_OK)
		return res;

	bool control = state.ocd.hdr.start != 0;
	command_print(CMD, "OpenOCD control (RVOC) ABI %u @ 0x%08" PRIx32 ", start/stop %s", state.ocd.hdr.abi_version,
		state.ocd_addr, control ? "available" : "disabled in firmware");
	command_print(CMD, "trace snapshot  (RVTS) ABI %u.%u @ 0x%08" PRIx32, state.snap.abi_major, state.snap.abi_minor,
		state.ocd.hdr.snapshot);
	/* The capture reason is recorded only at stop or panic freeze. */
	bool recorded = false;
	for (unsigned int i = 0; i < state.snap.core_count; i++)
		if (esp_riscv_trace_core_is_stopped(&state.cores[i]))
			recorded = true;
	if (recorded)
		command_print(CMD, "chip id %u rev %u, capture reason %s", state.snap.target_id, state.snap.chip_revision,
			enum_str(s_snap_reason_str, ARRAY_SIZE(s_snap_reason_str), state.snap.capture_reason));
	else
		command_print(CMD, "chip id %u rev %u", state.snap.target_id, state.snap.chip_revision);

	uint8_t sha[RVTS_SHA256_SIZE];
	res = esp_riscv_trace_read_app_sha256(target, &state.snap, sha);
	if (res == ERROR_OK) {
		char sha_str[2 * RVTS_SHA256_SIZE + 1];
		for (unsigned int i = 0; i < sizeof(sha); i++)
			sprintf(&sha_str[2 * i], "%02x", sha[i]);
		command_print(CMD, "app ELF SHA-256 %s", sha_str);
	} else {
		command_print(CMD, "app ELF SHA-256 not available");
	}

	if (s_session.active) {
		int64_t elapsed_ms = timeval_ms() - s_session.start_ms;
		command_print(CMD, "OpenOCD capture: %s, cores 0x%" PRIx32 ", file %s", s_session.stream ? "stream" : "loop",
			s_session.core_mask, s_session.file);
		if (s_session.duration_ms)
			command_print(CMD, "        elapsed %" PRId64 " ms, remaining %" PRId64 " ms", elapsed_ms,
				MAX((int64_t)s_session.duration_ms - elapsed_ms, 0));
		else
			command_print(CMD, "        elapsed %" PRId64 " ms, until stop", elapsed_ms);
	}

	for (unsigned int i = 0; i < state.snap.core_count; i++) {
		const struct esp_riscv_trace_snapshot_core_desc *sc = &state.cores[i];
		if (sc->buffer_addr == 0) {
			command_print(CMD, "core %u: not traced", i);
			continue;
		}
		char resync[40];
		format_resync(resync, sizeof(resync), sc);
		command_print(CMD, "core %u: buffer 0x%08" PRIx32 " size %" PRIu32 ", %s, %s, %s, %s",
			sc->core_id, sc->buffer_addr, sc->capacity,
			enum_str(s_snap_state_str, ARRAY_SIZE(s_snap_state_str), sc->state),
			enum_str(s_snap_mem_mode_str, ARRAY_SIZE(s_snap_mem_mode_str), sc->memory_mode),
			packet_format_str(sc->packet_format), resync);
		if (esp_riscv_trace_core_is_stopped(sc))
			command_print(CMD, "        head %" PRIu32 "%s, fifo %s%s%s",
				sc->head_offset, sc->head_valid ? "" : " (invalid)",
				sc->fifo_empty ? "empty" : "not-empty",
				sc->memory_full ? ", memory full" : "",
				sc->fifo_overflow ? ", overflowed" : "");

		if (sc->core_id >= state.ocd.hdr.core_count)
			continue;
		const struct esp_riscv_trace_ocd_core *oc = &state.ocd.cores[sc->core_id];
		/* A panic freezes the snapshot but leaves the RVOC state as it was. */
		command_print(CMD, "        mode %s, state %s, error %s%s",
			enum_str(s_ocd_mode_str, ARRAY_SIZE(s_ocd_mode_str), oc->mode),
			enum_str(s_ocd_state_str, ARRAY_SIZE(s_ocd_state_str), oc->state),
			enum_str(s_ocd_error_str, ARRAY_SIZE(s_ocd_error_str), oc->error),
			sc->state == RVTS_STATE_FROZEN ? ", frozen by panic" : "");
		if (oc->bank_size)
			command_print(CMD, "        banks 0x%08" PRIx32 "/0x%08" PRIx32 " size %" PRIu32
				", active %u, seq %" PRIu32 ", ack %" PRIu32,
				oc->bank_addr[0], oc->bank_addr[1], oc->bank_size,
				oc->active_bank, oc->seq, oc->ack_seq);
		bool streamed = s_session.stream && (s_session.core_mask & BIT(sc->core_id));
		if (streamed)
			command_print(CMD, "        host last_read_seq %" PRIu32 ", last_acked_seq %" PRIu32,
				s_session.last_read_seq[sc->core_id], s_session.last_acked_seq[sc->core_id]);
	}

	return ERROR_OK;
}

static const struct command_registration esp_riscv_trace_subcommand_handlers[] = {
	{
		.name = "info",
		.handler = esp_riscv_trace_cmd_info,
		.mode = COMMAND_EXEC,
		.help = "Show RISC-V trace encoder state",
		.usage = "",
	},
	{
		.name = "start",
		.handler = esp_riscv_trace_cmd_start,
		.mode = COMMAND_EXEC,
		.help = "Start a RISC-V trace capture from OpenOCD",
		.usage = "<loop|stream> <file> [-duration <ms>] [-cores <mask>] [-poll <ms>]",
	},
	{
		.name = "stop",
		.handler = esp_riscv_trace_cmd_stop,
		.mode = COMMAND_EXEC,
		.help = "Stop the RISC-V trace capture and write its file",
		.usage = "",
	},
	{
		.name = "dump",
		.handler = esp_riscv_trace_cmd_dump,
		.mode = COMMAND_EXEC,
		.help = "Write the stopped RISC-V trace buffers to an .esptrace file",
		.usage = "<file>",
	},
	COMMAND_REGISTRATION_DONE
};

const struct command_registration esp_riscv_trace_command_handlers[] = {
	{
		.name = "riscv_trace",
		.mode = COMMAND_ANY,
		.help = "RISC-V trace encoder commands",
		.usage = "",
		.chain = esp_riscv_trace_subcommand_handlers,
	},
	COMMAND_REGISTRATION_DONE
};
