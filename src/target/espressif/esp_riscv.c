/* SPDX-License-Identifier: GPL-2.0-or-later */

/***************************************************************************
 *   ESP RISCV common definitions for OpenOCD                              *
 *   Copyright (C) 2021 Espressif Systems Ltd.                             *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif


#include <stdbool.h>
#include <stdint.h>

#include <helper/bits.h>
#include <helper/align.h>
#include <target/target.h>
#include <target/target_type.h>
#include <target/smp.h>
#include <target/semihosting_common.h>
#include <rtos/rtos.h>
#include <target/riscv/program.h>
#include <target/riscv/riscv.h>
#include <target/riscv/riscv_reg.h>
#include <target/riscv/encoding.h>

#include "esp_riscv.h"
#include "esp_semihosting.h"

/* Argument indexes for ESP_SEMIHOSTING_SYS_BREAKPOINT_SET */
enum {
	ESP_RISCV_SET_BREAKPOINT_ARG_SET,
	ESP_RISCV_SET_BREAKPOINT_ARG_ID,
	ESP_RISCV_SET_BREAKPOINT_ARG_ADDR,	/* missed if `set` is false */
	ESP_RISCV_SET_BREAKPOINT_ARG_MAX
};

/* Argument indexes for ESP_SEMIHOSTING_SYS_WATCHPOINT_SET */
enum {
	ESP_RISCV_SET_WATCHPOINT_ARG_SET,
	ESP_RISCV_SET_WATCHPOINT_ARG_ID,
	ESP_RISCV_SET_WATCHPOINT_ARG_ADDR,	/* missed if `set` is false */
	ESP_RISCV_SET_WATCHPOINT_ARG_SIZE,	/* missed if `set` is false */
	ESP_RISCV_SET_WATCHPOINT_ARG_FLAGS,	/* missed if `set` is false */
	ESP_RISCV_SET_WATCHPOINT_ARG_MAX
};

#define ESP_RISCV_STRAP_READ_TIMEOUT_MS	1000

#define ESP_RISCV_LOAD_FP     0x07
#define ESP_RISCV_STORE_FP    0x27
#define ESP_RISCV_OP_FP       0x53

#define ESP_SEMIHOSTING_WP_FLG_RD   (1UL << 0)
#define ESP_SEMIHOSTING_WP_FLG_WR   (1UL << 1)

#define ESP_RISCV_DBGSTUBS_UPDATE_DATA_ENTRY(_e_) \
	do { \
		(_e_) = buf_get_u32((uint8_t *)&(_e_), 0, 32); \
		if ((_e_) == 0) { \
			LOG_WARNING("No valid stub data entry found (0x%x)!", (uint32_t)(_e_));	\
		} \
	} while (0)

#define ESP_RISCV_DBGSTUBS_UPDATE_CODE_ENTRY(_e_) \
	do { \
		(_e_) = buf_get_u32((uint8_t *)&(_e_), 0, 32); \
		if ((_e_) == 0) { \
			LOG_WARNING("No valid stub code entry found (0x%x)!", (uint32_t)(_e_));	\
		} \
	} while (0)

static int esp_riscv_debug_stubs_info_init(struct target *target,
	target_addr_t ctrl_addr);

const char *esp_riscv_get_exception_reason(uint32_t exception_code)
{
	switch (ESP_RISCV_EXCEPTION_CAUSE(exception_code)) {
	case CAUSE_MISALIGNED_FETCH:
		return "Instruction address misaligned";
	case CAUSE_FETCH_ACCESS:
		return "PMP Instruction access fault";
	case CAUSE_ILLEGAL_INSTRUCTION:
		return "Illegal Instruction";
	case CAUSE_BREAKPOINT:
		return "Hardware Breakpoint/Watchpoint or EBREAK";
	case CAUSE_MISALIGNED_LOAD:
		return "Load address misaligned";
	case CAUSE_LOAD_ACCESS:
		return "PMP Load access fault";
	case CAUSE_MISALIGNED_STORE:
		return "Store address misaligned";
	case CAUSE_STORE_ACCESS:
		return "PMP Store access fault";
	case CAUSE_USER_ECALL:
		return "ECALL from U-mode";
	case CAUSE_SUPERVISOR_ECALL:
		return "ECALL from S-mode";
	case CAUSE_MACHINE_ECALL:
		return "ECALL from M-mode";
	case CAUSE_FETCH_PAGE_FAULT:
		return "Instruction page fault";
	case CAUSE_LOAD_PAGE_FAULT:
		return "Load page fault";
	case CAUSE_STORE_PAGE_FAULT:
		return "Store page fault";
	}
	return "Unknown exception cause";
}

static void esp_riscv_print_exception_reason(struct target *target)
{
	if (target->state != TARGET_HALTED)
		return;

	if (target->halt_issued)
		/* halted upon `halt` request. This is not an exception */
		return;

	if (esp_common_read_pseudo_ex_reason(target) == ERROR_OK)
		return;

	riscv_reg_t mcause;
	int result = riscv_reg_get(target, &mcause, GDB_REGNO_MCAUSE);
	if (result != ERROR_OK) {
		LOG_ERROR("Failed to read mcause register. Unknown exception reason!");
		return;
	}

	/* Exception ID 0x0 (instruction access misaligned) is not present because CPU always masks the lowest
	* bit of the address during instruction fetch.
	* And (mcause(31) is 1 for interrupts and 0 for exceptions). We will print only exception reasons */
	LOG_TARGET_DEBUG(target, "mcause=0x%" PRIx64, mcause);
	if (mcause & BIT(31) || ESP_RISCV_EXCEPTION_CAUSE(mcause) == 0)
		return;

	if (ESP_RISCV_EXCEPTION_CAUSE(mcause) == CAUSE_ILLEGAL_INSTRUCTION) {
		riscv_reg_t mtval;
		result = riscv_reg_get(target, &mtval, CSR_MTVAL + GDB_REGNO_CSR0);
		if (result != ERROR_OK) {
			LOG_ERROR("Failed to read mtval register!");
			return;
		}
		uint32_t opcode = (mtval >> 0) & ((1U << 7) - 1);
		LOG_TARGET_DEBUG(target, "mtval=0x%" PRIx64 " opcode=0x%" PRIx32, mtval, opcode);
		/*
			These floating point instruction faults are handled in the idf _panic_handler and returned
			without terminating the program.
			Therefore, printing the exception cause here could provide incorrect information to users.
		*/
		if (opcode == ESP_RISCV_LOAD_FP || opcode == ESP_RISCV_STORE_FP || opcode == ESP_RISCV_OP_FP)
			return;
	}

	LOG_TARGET_INFO(target, "Halt cause (%d) - (%s)", (int)ESP_RISCV_EXCEPTION_CAUSE(mcause),
		esp_riscv_get_exception_reason(mcause));
}

static bool esp_riscv_is_wp_set_by_program(struct target *target)
{
	if (target->debug_reason != DBG_REASON_WATCHPOINT)
		return false;

	RISCV_INFO(r);

	for (struct watchpoint *wp = target->watchpoints; wp; wp = wp->next) {
		if (wp->unique_id == r->trigger_hit) {
			struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
			/* check if wp set via semihosting call by target application */
			for (unsigned int id = 0; id < esp_riscv->max_wp_num; ++id) {
				if (esp_riscv->target_wp_addr[id] == wp->address) {
					LOG_TARGET_DEBUG(target, "wp[%d] set by program", id);
					return true;
				}
			}
		}
	}

	return false;
}

static bool esp_riscv_is_bp_set_by_program(struct target *target)
{
	if (target->debug_reason != DBG_REASON_BREAKPOINT)
		return false;

	RISCV_INFO(r);

	for (struct breakpoint *bp = target->breakpoints; bp; bp = bp->next) {
		if (bp->unique_id == r->trigger_hit) {
			struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
			/* check if bp set via semihosting call by target application */
			for (unsigned int id = 0; id < esp_riscv->max_bp_num; ++id) {
				if (esp_riscv->target_bp_addr[id] == bp->address) {
					LOG_TARGET_DEBUG(target, "bp[%d] set by program", id);
					return true;
				}
			}
		}
	}

	return false;
}

int esp_riscv_insn_set(struct command_invocation *cmd, struct target *target, const char **insn_set)
{
	*insn_set = "esp_riscv";
	return ERROR_OK;
}

/* General purpose registers */
static const char *esp_riscv_gprs[] = {
	"zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "fp", "s1",
	"a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "s2", "s3", "s4",
	"s5", "s6", "s7", "s8", "s9", "s10", "s11", "t3", "t4", "t5", "t6",
	"pc", "priv",
};

/* Floating point registers */
static const char *esp_riscv_fprs[] = {
	"ft0", "ft1", "ft2", "ft3", "ft4", "ft5", "ft6", "ft7", "fs0", "fs1",
	"fa0", "fa1", "fa2", "fa3", "fa4", "fa5", "fa6", "fa7", "fs2", "fs3",
	"fs4", "fs5", "fs6", "fs7", "fs8", "fs9", "fs10", "fs11", "ft8", "ft9",
	"ft10", "ft11",
};

/* Common CSRs for all chips */
static const char *esp_riscv_csrs[] = {
	"mstatus", "misa", "mtvec", "mscratch", "mepc", "mcause", "mtval",
	"pmpcfg0", "pmpcfg1", "pmpcfg2", "pmpcfg3",
	"pmpaddr0", "pmpaddr1", "pmpaddr2", "pmpaddr3", "pmpaddr4", "pmpaddr5", "pmpaddr6", "pmpaddr7",
	"pmpaddr8", "pmpaddr9", "pmpaddr10", "pmpaddr11", "pmpaddr12", "pmpaddr13", "pmpaddr14", "pmpaddr15",
	"tselect", "tdata1", "tdata2", "tcontrol",
	"dcsr", "dpc", "dscratch0", "dscratch1",
	"mvendorid", "marchid", "mimpid", "mhartid",
};

static const char *esp_riscv_hwloop_csrs[] = {
	"uhwloop0_start_addr", "uhwloop0_end_addr", "uhwloop0_count",
	"uhwloop1_start_addr", "uhwloop1_end_addr", "uhwloop1_count",
	"shwloop0_start_addr", "shwloop0_end_addr", "shwloop0_count",
	"shwloop1_start_addr", "shwloop1_end_addr", "shwloop1_count",
	"mhwloop0_start_addr", "mhwloop0_end_addr", "mhwloop0_count",
	"mhwloop1_start_addr", "mhwloop1_end_addr", "mhwloop1_count",
};

static const char *esp_riscv_fpu_csrs[] = {
	"fxcr",
};

static const char *esp_riscv_pie_movx_regs[] = {
	"sar", "sar_byte", "fft_bit_width", "cfg",
};

static const char *esp_riscv_pie_vec_regs[] = {
	"qacc_l_l", "qacc_l_h", "qacc_h_l", "qacc_h_h", "ua_state",
	"q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7",
};

static const char *esp_riscv_pie_xacc_regs[] = {
	"xacc",
};

int esp_riscv_csr_access_enable(struct reg *reg, uint8_t *buf, enum gdb_regno enable_reg,
	riscv_reg_t enable_field_mask, riscv_reg_t enable_field_off, riscv_reg_t enable_field_on)
{
	struct target *target = ((riscv_reg_info_t *)(reg->arch_info))->target;
	riscv_reg_t reg_val;
	riscv_reg_get(target, &reg_val, enable_reg);
	riscv_reg_t state = get_field(reg_val, enable_field_mask);
	if (state == enable_field_off)
		riscv_reg_set(target, enable_reg, set_field(reg_val, enable_field_mask, enable_field_on));
	int ret;
	if (buf)
		ret = target->reg_cache->reg_list[GDB_REGNO_A0].type->set(reg, buf);
	else
		ret = target->reg_cache->reg_list[GDB_REGNO_A0].type->get(reg);
	if (state == enable_field_off)
		riscv_reg_set(target, enable_reg, reg_val);
	return ret;
}

static int esp_riscv_user_counter_get(struct reg *reg)
{
	unsigned int mcounteren_bit = 1 << ((reg->number - GDB_REGNO_CSR0) & 0x1f);
	return esp_riscv_csr_access_enable(reg, NULL, GDB_REGNO_CSR0 + CSR_MCOUNTEREN, mcounteren_bit, 0, 1);
}

static int esp_riscv_user_counter_set(struct reg *reg, uint8_t *buf)
{
	unsigned int mcounteren_bit = 1 << ((reg->number - GDB_REGNO_CSR0) & 0x1f);
	return esp_riscv_csr_access_enable(reg, buf, GDB_REGNO_CSR0 + CSR_MCOUNTEREN, mcounteren_bit, 0, 1);
}

struct reg_arch_type esp_riscv_user_counter_type = {
	.get = esp_riscv_user_counter_get,
	.set = esp_riscv_user_counter_set
};

static int esp_riscv_fpu_csr_get(struct reg *reg)
{
	return esp_riscv_csr_access_enable(reg, NULL, GDB_REGNO_MSTATUS, MSTATUS_FS, 0, 1);
}

static int esp_riscv_fpu_csr_set(struct reg *reg, uint8_t *buf)
{
	return esp_riscv_csr_access_enable(reg, buf, GDB_REGNO_MSTATUS, MSTATUS_FS, 0, 1);
}

static struct reg_arch_type esp_riscv_fpu_csr_type = {
	.get = esp_riscv_fpu_csr_get,
	.set = esp_riscv_fpu_csr_set
};

#define HWLOOP_STATE_OFF      0
#define HWLOOP_STATE_INIT     1
#define HWLOOP_STATE_MASK     3
#define CSR_MHWLOOP_STATE_REG 2033

static int esp_riscv_hwloop_csr_get(struct reg *reg)
{
	return esp_riscv_csr_access_enable(reg, NULL, GDB_REGNO_CSR0 + CSR_MHWLOOP_STATE_REG,
		HWLOOP_STATE_MASK, HWLOOP_STATE_OFF, HWLOOP_STATE_INIT);
}

static int esp_riscv_hwloop_csr_set(struct reg *reg, uint8_t *buf)
{
	return esp_riscv_csr_access_enable(reg, buf, GDB_REGNO_CSR0 + CSR_MHWLOOP_STATE_REG,
		HWLOOP_STATE_MASK, HWLOOP_STATE_OFF, HWLOOP_STATE_INIT);
}

static struct reg_arch_type esp_riscv_hwloop_reg_type = {
	.get = esp_riscv_hwloop_csr_get,
	.set = esp_riscv_hwloop_csr_set
};

#define PIE_STATE_OFF		0
#define PIE_STATE_INIT		1
#define PIE_STATE_MASK		3
#define CSR_MEXT_PIE_STATUS 2034

struct pie_inst_table {
	const char *name;
	riscv_insn_t write_inst;
	riscv_insn_t read_inst;
	bool is_ldst_inst;
};

/*
Bellow tables contain instruction values for PIE register access.
Instructions using register s0 were selected:

ESP.MOVX.[W|R].[CFG|SAR|SAR.BYTES|FFT.BIT.WIDTH] s0
ESP.[LD|ST].UA.STATE.IP s0, 0
ESP.[LD|ST].QACC.[H|L].[H|L].128.IP s0, 0
ESP.[ST.U.XACC|LD.XACC].IP s0, 0
ESP.[VLD|VST].128.IP q[0-7], s0, 0

Can regenerate using tooolchain with xespv support e.g.:
riscv32-esp-elf-as -march=rv32imac_xespv -mespv-spec=[2p1|2p2] tmp.S -o tmp.elf
*/

static const struct pie_inst_table pie_v2p1_regs[] = {
	{ "sar", 0x90b0005f, 0x80b0005f, false },
	{ "sar_byte", 0x98b0005f, 0x88b0005f, false },
	{ "fft_bit_width", 0x94d0005f, 0x84d0005f, false },
	{ "cfg", 0x90d0005f, 0x80d0005f, false },
	{ "ua_state", 0x2000413b, 0xa000413b, true },
	{ "xacc", 0x2000433b, 0x200041bb, true },
	{ "qacc_h_l", 0x6000403b, 0xe000403b, true },
	{ "qacc_h_h", 0x4000403b, 0xc000403b, true },
	{ "qacc_l_l", 0x2000403b, 0xa000403b, true },
	{ "qacc_l_h", 0x0000403b, 0x8000403b, true },
	{ "q0", 0x0200203b, 0x8200203b, true },
	{ "q1", 0x0200243b, 0x8200243b, true },
	{ "q2", 0x0200283b, 0x8200283b, true },
	{ "q3", 0x02002c3b, 0x82002c3b, true },
	{ "q4", 0x0200303b, 0x8200303b, true },
	{ "q5", 0x0200343b, 0x8200343b, true },
	{ "q6", 0x0200383b, 0x8200383b, true },
	{ "q7", 0x02003c3b, 0x82003c3b, true },
	{ 0 },
};

static const struct pie_inst_table pie_v2p2_regs[] = {
	{ "sar", 0x90c0201b, 0x80c0201b, false },
	{ "sar_byte", 0x98c0201b, 0x88c0201b, false },
	{ "fft_bit_width", 0x9480201b, 0x8480201b, false },
	{ "cfg", 0x9080201b, 0x8080201b, false },
	{ "ua_state", 0x0010011f, 0x1010011f, true },
	{ "xacc", 0x0010031f, 0x0010019f, true },
	{ "qacc_h_l", 0x0810001f, 0x1810001f, true },
	{ "qacc_h_h", 0x0800001f, 0x1800001f, true },
	{ "qacc_l_l", 0x0010001f, 0x1010001f, true },
	{ "qacc_l_h", 0x0000001f, 0x1000001f, true },
	{ "q0", 0x0310001f, 0x8310001f, true },
	{ "q1", 0x0310041f, 0x8310041f, true },
	{ "q2", 0x0310081f, 0x8310081f, true },
	{ "q3", 0x03100c1f, 0x83100c1f, true },
	{ "q4", 0x0310101f, 0x8310101f, true },
	{ "q5", 0x0310141f, 0x8310141f, true },
	{ "q6", 0x0310181f, 0x8310181f, true },
	{ "q7", 0x03101c1f, 0x83101c1f, true },
	{ 0 },
};

static int execute_pie_inst(struct target *target, riscv_insn_t inst)
{
	struct riscv_program program;
	riscv_program_init(&program, target);
	if (riscv_program_insert(&program, inst) != ERROR_OK)
		return ERROR_FAIL;
	return riscv_program_exec(&program, target);
}

static int pie_movx_access(struct target *target, struct reg *reg, uint8_t *buf, riscv_insn_t inst)
{
	riscv_reg_t reg_val;
	if (buf) {
		reg_val = buf_get_u64(buf, 0, riscv_xlen(target));
		riscv_reg_set(target, GDB_REGNO_S0, reg_val);
		riscv_reg_flush_all(target);
	}
	int ret = execute_pie_inst(target, inst);
	if (ret != ERROR_OK)
		return ret;
	if (!buf) {
		target->reg_cache->reg_list[GDB_REGNO_S0].valid = false;
		target->reg_cache->reg_list[GDB_REGNO_S0].dirty = false;
		riscv_reg_get(target, &reg_val, GDB_REGNO_S0);
	}
	buf_set_u64(reg->value, 0, reg->size, reg_val);
	return ERROR_OK;
}

static int pie_ldst_access(struct target *target, struct reg *reg, uint8_t *buf, riscv_insn_t inst)
{
	uint8_t saved_mem[16];
	target_addr_t temp_mem = target->working_area_phys;
	riscv_reg_set(target, GDB_REGNO_S0, temp_mem);
	riscv_reg_flush_all(target);
	target_read_memory(target, temp_mem, 4, 4, saved_mem);
	if (buf)
		target_write_memory(target, temp_mem, 1, DIV_ROUND_UP(reg->size, 8), buf);
	int ret = execute_pie_inst(target, inst);
	if (ret == ERROR_OK) {
		target_read_memory(target, temp_mem, 1, DIV_ROUND_UP(reg->size, 8), reg->value);
		reg->valid = true; // these can be set cacheable
	}
	target_write_memory(target, temp_mem, 4, 4, saved_mem);
	return ret;
}

static int esp_riscv_pie_access(struct reg *reg, uint8_t *buf)
{
	struct target *target = ((riscv_reg_info_t *)(reg->arch_info))->target;
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	const struct pie_inst_table *pie_inst_table = esp_riscv->pie_version == PIE_V2P1 ? pie_v2p1_regs : pie_v2p2_regs;
	riscv_insn_t inst = 0;
	bool is_ldst_inst = false;
	for (size_t i = 0; pie_inst_table[i].name; i++) {
		if (!strcmp(reg->name, pie_inst_table[i].name)) {
			inst = buf ? pie_inst_table[i].write_inst : pie_inst_table[i].read_inst;
			is_ldst_inst = pie_inst_table[i].is_ldst_inst;
			break;
		}
	}
	if (inst == 0)
		return ERROR_FAIL;

	riscv_reg_t reg_val_s0, reg_val_pie;
	riscv_reg_get(target, &reg_val_s0, GDB_REGNO_S0);
	riscv_reg_get(target, &reg_val_pie, GDB_REGNO_CSR0 + CSR_MEXT_PIE_STATUS);
	int state = get_field(reg_val_pie, PIE_STATE_MASK);
	if (state == PIE_STATE_OFF)
		riscv_reg_set(target, GDB_REGNO_CSR0 + CSR_MEXT_PIE_STATUS, reg_val_pie | PIE_STATE_INIT);

	int ret = (is_ldst_inst ? pie_ldst_access : pie_movx_access) (target, reg, buf, inst);

	riscv_reg_set(target, GDB_REGNO_S0, reg_val_s0);
	if (state == PIE_STATE_OFF)
		riscv_reg_set(target, GDB_REGNO_CSR0 + CSR_MEXT_PIE_STATUS, reg_val_pie);
	return ret;
}

static int esp_riscv_pie_get(struct reg *reg)
{
	return esp_riscv_pie_access(reg, NULL);
}

static int esp_riscv_pie_set(struct reg *reg, uint8_t *buf)
{
	return esp_riscv_pie_access(reg, buf);
}

static struct reg_arch_type esp_riscv_pie_reg_type = {
	.get = esp_riscv_pie_get,
	.set = esp_riscv_pie_set
};

static struct reg_data_type type_int8 = { .type = REG_TYPE_INT8, .id = "int8" };
static struct reg_data_type type_int32 = { .type = REG_TYPE_INT32, .id = "int32" };
static struct reg_data_type type_int64 = { .type = REG_TYPE_INT64, .id = "int64" };
static struct reg_data_type type_uint128 = { .type = REG_TYPE_UINT128, .id = "uint128" };

static struct reg_data_type_vector type_v5i8 = {
	.type = &type_int8,
	.count = 5
};

static struct reg_data_type_vector type_v4i32 = {
	.type = &type_int32,
	.count = 4
};

static struct reg_data_type_vector type_v2i64 = {
	.type = &type_int64,
	.count = 2
};

static struct reg_data_type reg_type_v5i8 = {
	.type = REG_TYPE_ARCH_DEFINED,
	.id = "v5_int8",
	.type_class = REG_TYPE_CLASS_VECTOR,
	.reg_type_vector = &type_v5i8,
};

static struct reg_data_type reg_type_v4i32 = {
	.type = REG_TYPE_ARCH_DEFINED,
	.id = "v4_int32",
	.type_class = REG_TYPE_CLASS_VECTOR,
	.reg_type_vector = &type_v4i32,
};

static struct reg_data_type reg_type_v2i64 = {
	.type = REG_TYPE_ARCH_DEFINED,
	.id = "v2_int64",
	.type_class = REG_TYPE_CLASS_VECTOR,
	.reg_type_vector = &type_v2i64,
};

static struct reg_data_type_union_field type_vec40[] = {
	{"v5_int8", &reg_type_v5i8, type_vec40 + 1},
	{"int64", &type_int64, NULL},
};

static struct reg_data_type_union_field type_vec128[] = {
	{"v4_int32", &reg_type_v4i32, type_vec128 + 1},
	{"v2_int64", &reg_type_v2i64, type_vec128 + 2},
	{"uint128", &type_uint128, NULL},
};

static struct reg_data_type_union type_vec40_union = {
	.fields = type_vec40
};

static struct reg_data_type_union type_vec128_union = {
	.fields = type_vec128
};

static struct reg_data_type reg_type_vector40 = {
	.type = REG_TYPE_ARCH_DEFINED,
	.id = "vector40",
	.type_class = REG_TYPE_CLASS_UNION,
	.reg_type_union = &type_vec40_union,
};

static struct reg_data_type reg_type_vector128 = {
	.type = REG_TYPE_ARCH_DEFINED,
	.id = "vector128",
	.type_class = REG_TYPE_CLASS_UNION,
	.reg_type_union = &type_vec128_union,
};

static const struct esp_riscv_reg_class *esp_riscv_find_reg_class(const char *reg_name,
	const struct esp_riscv_reg_class *classes, unsigned int num_classes)
{
	for (unsigned int i = 0; i < num_classes; i++)
		for (unsigned int j = 0; j < classes[i].reg_array_size; j++)
			if (!strcmp(reg_name, classes[i].reg_array[j]))
				return &classes[i];
	return NULL;
}

int esp_riscv_examine(struct target *target)
{
	int ret = riscv_target.examine(target);
	if (ret != ERROR_OK)
		return ret;

	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	esp_riscv->pie_version = PIE_V2P2;
	if (esp_riscv->examine_end)
		esp_riscv->examine_end(target);

	/*
		RISCV code initializes all registers upon target examination.
		Espressif chips don't support all of them.
		Disable not supported registers and avoid writing to read only registers during algorithm run
	*/

	struct esp_riscv_reg_class esp_riscv_registers[] = {
		{
			.reg_array = esp_riscv_gprs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_gprs),
		},
		{
			.reg_array = esp_riscv_fprs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_fprs),
		},
		{
			.reg_array = esp_riscv_csrs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_csrs),
		},
		{
			.reg_array = esp_riscv_fpu_csrs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_fpu_csrs),
			.reg_arch_type = &esp_riscv_fpu_csr_type
		},
		{
			.reg_array = esp_riscv_hwloop_csrs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_hwloop_csrs),
			.reg_arch_type = &esp_riscv_hwloop_reg_type
		},
		{
			.reg_array = esp_riscv_pie_movx_regs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_pie_movx_regs),
			.reg_arch_type = &esp_riscv_pie_reg_type
		},
		{
			.reg_array = esp_riscv_pie_xacc_regs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_pie_xacc_regs),
			.reg_width = 64,
			.reg_arch_type = &esp_riscv_pie_reg_type,
			.reg_data_type = &reg_type_vector40
		},
		{
			.reg_array = esp_riscv_pie_vec_regs,
			.reg_array_size = ARRAY_SIZE(esp_riscv_pie_vec_regs),
			.reg_width = 128,
			.reg_arch_type = &esp_riscv_pie_reg_type,
			.reg_data_type = &reg_type_vector128
		},
	};

	for (unsigned int i = 0; i < target->reg_cache->num_regs; i++) {
		if (target->reg_cache->reg_list[i].exist) {
			struct reg *reg = &target->reg_cache->reg_list[i];
			if (!reg->custom && reg->number < GDB_REGNO_COUNT)
				reg->exist = false;
			const struct esp_riscv_reg_class *reg_class = esp_riscv_find_reg_class(reg->name,
				esp_riscv->chip_specific_registers, esp_riscv->chip_specific_registers_size);
			if (!reg_class)
				reg_class = esp_riscv_find_reg_class(reg->name, esp_riscv_registers, ARRAY_SIZE(esp_riscv_registers));
			if (!reg_class)
				continue;
			reg->exist = true;
			if (reg_class->reg_arch_type)
				reg->type = reg_class->reg_arch_type;
			if (reg_class->reg_width) {
				reg->size = reg_class->reg_width;
				free(reg->value);
				reg->value = calloc(1, DIV_ROUND_UP(reg->size, 8));
			}
			if (reg_class->reg_data_type)
				reg->reg_data_type = reg_class->reg_data_type;
		}
	}

	for (unsigned int i = 0; i < target->reg_cache->num_regs; i++) {
		struct reg *reg = &target->reg_cache->reg_list[i];
		if (!reg->exist) {
			free(reg->value);
			reg->value = NULL;
		}
	}

	return ERROR_OK;
}

bool esp_riscv_skip_halt_set_dcsr_config(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	uint32_t strap_reg_val = 0;

	if (esp_riscv->boot_mode.cached != ESP_RISCV_BOOT_MODE_UNKNOWN)
		return esp_riscv->boot_mode.cached != ESP_RISCV_BOOT_MODE_SPI;

	int res = target_read_u32(target, esp_riscv->boot_mode.gpio_strap_reg, &strap_reg_val);
	if (res != ERROR_OK) {
		int64_t now = timeval_ms();
		if (!esp_riscv->boot_mode.strap_read_fail_ms)
			esp_riscv->boot_mode.strap_read_fail_ms = now;
		if (now - esp_riscv->boot_mode.strap_read_fail_ms < ESP_RISCV_STRAP_READ_TIMEOUT_MS) {
			LOG_TARGET_DEBUG(target, "Failed to read GPIO_STRAP_REG (%d), retry on the next poll", res);
			return true;
		}
		/* Stop retrying: an unresponsive debug module (e.g. after a USB-JTAG drop)
		 * would otherwise make every poll wait for a full access timeout. */
		LOG_TARGET_WARNING(target,
			"Failed to read GPIO_STRAP_REG (%d), not halting to set dcsr until the next reset. "
			"Until the target is halted and resumed, hitting a software breakpoint will not halt it", res);
		esp_riscv->boot_mode.cached = ESP_RISCV_BOOT_MODE_UNREADABLE;
		return true;
	}

	if (esp_riscv->boot_mode.is_download_boot(strap_reg_val)) {
		LOG_TARGET_DEBUG(target,
			"Download boot mode (GPIO_STRAP_REG=0x%08" PRIx32 "), not halting to set dcsr",
			strap_reg_val);
		esp_riscv->boot_mode.cached = ESP_RISCV_BOOT_MODE_DOWNLOAD;
		return true;
	}

	LOG_TARGET_DEBUG(target, "SPI boot mode (GPIO_STRAP_REG=0x%08" PRIx32 ")", strap_reg_val);
	esp_riscv->boot_mode.cached = ESP_RISCV_BOOT_MODE_SPI;
	return false;
}

int esp_riscv_poll(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	int res = ERROR_OK;

	if (target->state == TARGET_HALTED && target->smp && target->gdb_service && !target->gdb_service->target) {
		target->gdb_service->target = esp_common_get_halted_target(target, target->gdb_service->core[1]);
		LOG_INFO("Switch GDB target to '%s'", target_name(target->gdb_service->target));
		target_call_event_callbacks(target, TARGET_EVENT_HALTED);
		return ERROR_OK;
	}

	if (esp_riscv->was_reset) {
		if (esp_riscv->print_reset_reason) {
			uint32_t reset_reason_reg_val = 0;
			res = target_read_u32(target, esp_riscv->rtccntl_reset_state_reg, &reset_reason_reg_val);
			if (res != ERROR_OK)
				LOG_TARGET_WARNING(target, "Failed to read reset cause register (%d)!", res);
			else
				esp_riscv->print_reset_reason(target, reset_reason_reg_val);
		}

		if (esp_riscv->semi_ops->post_reset)
			esp_riscv->semi_ops->post_reset(target);

		/* Clear memory which is used by RTOS layer to get the task count */
		if (target->rtos && target->rtos->type->post_reset_cleanup) {
			res = (*target->rtos->type->post_reset_cleanup)(target);
			if (res != ERROR_OK)
				LOG_WARNING("Failed to do rtos-specific cleanup (%d)", res);
		}
		esp_riscv->was_reset = false;
	}

	return riscv_openocd_poll(target);
}

int esp_riscv_alloc_trigger_addr(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);

	esp_riscv->target_bp_addr = calloc(esp_riscv->max_bp_num, sizeof(*esp_riscv->target_bp_addr));
	if (!esp_riscv->target_bp_addr)
		return ERROR_FAIL;

	esp_riscv->target_wp_addr = calloc(esp_riscv->max_wp_num, sizeof(*esp_riscv->target_wp_addr));
	if (!esp_riscv->target_wp_addr)
		return ERROR_FAIL;

	return ERROR_OK;
}

static void esp_riscv_set_bp_wp_address(struct target *target, int id, target_addr_t address, bool is_bp)
{
	if (target->smp) {
		struct target_list *head;
		foreach_smp_target(head, target->smp_targets) {
			struct esp_riscv_common *esp_riscv = target_to_esp_riscv(head->target);
			target_addr_t *target_bp_wp_addr = is_bp ? esp_riscv->target_bp_addr : esp_riscv->target_wp_addr;
			target_bp_wp_addr[id] = address;
		}
		return;
	}

	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	target_addr_t *target_bp_wp_addr = is_bp ? esp_riscv->target_bp_addr : esp_riscv->target_wp_addr;
	target_bp_wp_addr[id] = address;
}

static int esp_riscv_set_bp(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	/* Enough space to hold 3 long words for both riscv32 and riscv64 archs. */
	uint8_t fields[ESP_RISCV_SET_BREAKPOINT_ARG_MAX * sizeof(uint64_t)];
	int res = semihosting_read_fields(target, ESP_RISCV_SET_BREAKPOINT_ARG_MAX, fields);
	if (res != ERROR_OK)
		return res;
	int id = semihosting_get_field(target, ESP_RISCV_SET_BREAKPOINT_ARG_ID, fields);
	if (id >= esp_riscv->max_bp_num) {
		LOG_ERROR("Unsupported breakpoint ID (%d)!", id);
		return ERROR_FAIL;
	}
	int set = semihosting_get_field(target, ESP_RISCV_SET_BREAKPOINT_ARG_SET, fields);
	LOG_TARGET_DEBUG(target, "set:%d target_bp_addr[%d]:" TARGET_ADDR_FMT, set, id, esp_riscv->target_bp_addr[id]);
	/* Remove existing bp if present. */
	if (esp_riscv->target_bp_addr[id]) {
		breakpoint_remove(target, esp_riscv->target_bp_addr[id]);
		esp_riscv_set_bp_wp_address(target, id, 0, true);
	}
	if (set) {
		target_addr_t address = semihosting_get_field(target, ESP_RISCV_SET_BREAKPOINT_ARG_ADDR, fields);
		res = breakpoint_add(target, address, 2, BKPT_HARD);
		if (res == ERROR_OK)
			esp_riscv_set_bp_wp_address(target, id, address, true);
	}
	return res;
}

static int esp_riscv_set_wp(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	/* Enough space to hold 5 long words for both riscv32 and riscv64 archs. */
	uint8_t fields[ESP_RISCV_SET_WATCHPOINT_ARG_MAX * sizeof(uint64_t)];
	int res = semihosting_read_fields(target, ESP_RISCV_SET_WATCHPOINT_ARG_MAX, fields);
	if (res != ERROR_OK)
		return res;
	int id = semihosting_get_field(target, ESP_RISCV_SET_WATCHPOINT_ARG_ID, fields);
	if (id >= esp_riscv->max_wp_num) {
		LOG_ERROR("Unsupported watchpoint ID (%d)!", id);
		return ERROR_FAIL;
	}
	int set = semihosting_get_field(target, ESP_RISCV_SET_WATCHPOINT_ARG_SET, fields);
	LOG_TARGET_DEBUG(target, "set:%d target_wp_addr[%d]:" TARGET_ADDR_FMT, set, id, esp_riscv->target_wp_addr[id]);
	/* Remove existing wp if present. */
	if (esp_riscv->target_wp_addr[id]) {
		watchpoint_remove(target, esp_riscv->target_wp_addr[id]);
		esp_riscv_set_bp_wp_address(target, id, 0, false);
	}
	if (set) {
		target_addr_t address = semihosting_get_field(target, ESP_RISCV_SET_WATCHPOINT_ARG_ADDR, fields);
		int size = semihosting_get_field(target, ESP_RISCV_SET_WATCHPOINT_ARG_SIZE, fields);
		int flags = semihosting_get_field(target, ESP_RISCV_SET_WATCHPOINT_ARG_FLAGS, fields);
		enum watchpoint_rw wp_type;
		switch (flags & (ESP_SEMIHOSTING_WP_FLG_RD | ESP_SEMIHOSTING_WP_FLG_WR)) {
		case ESP_SEMIHOSTING_WP_FLG_RD:
			wp_type = WPT_READ;
			break;
		case ESP_SEMIHOSTING_WP_FLG_WR:
			wp_type = WPT_WRITE;
			break;
		case ESP_SEMIHOSTING_WP_FLG_RD | ESP_SEMIHOSTING_WP_FLG_WR:
			wp_type = WPT_ACCESS;
			break;
		default:
			LOG_ERROR("Unsupported watchpoint type (0x%x)!", flags);
			return ERROR_FAIL;
		}
		res = watchpoint_add(target, address, size, wp_type, 0, WATCHPOINT_IGNORE_DATA_VALUE_MASK);
		if (res == ERROR_OK)
			esp_riscv_set_bp_wp_address(target, id, address, false);
	}
	return res;
}

int esp_riscv_semihosting(struct target *target)
{
	int res = ERROR_OK;
	struct semihosting *semihosting = target->semihosting;

	/*
		If a bp/wp set request comes from Core1, the other cores may continue running.
		We need to ensure that all harts are in a halted state.
	*/
	if (target->smp && (semihosting->op == ESP_SEMIHOSTING_SYS_BREAKPOINT_SET ||
		semihosting->op == ESP_SEMIHOSTING_SYS_WATCHPOINT_SET)) {
		/* Do not report internal halt, set flag for target with active GDB service (keep in mind for OCD-1132) */
		struct target *curr_target = target->gdb_service ? target->gdb_service->target : target;
		curr_target->pause_gdb_event_callbacks = true;
		/* Halt all harts in the SMP group. Resume-all will be handled in riscv_semihosting() return */
		res = riscv_halt(target);
		curr_target->pause_gdb_event_callbacks = false;
		if (res != ERROR_OK)
			return res;
	}

	switch (semihosting->op) {
	case ESP_SEMIHOSTING_SYS_APPTRACE_INIT:
		res = esp_riscv_apptrace_info_init(target, semihosting->param, NULL);
		if (res != ERROR_OK)
			return res;
		break;
	case ESP_SEMIHOSTING_SYS_DEBUG_STUBS_INIT:
		res = esp_riscv_debug_stubs_info_init(target, semihosting->param);
		if (res != ERROR_OK)
			return res;
		break;
	case ESP_SEMIHOSTING_SYS_BREAKPOINT_SET:
		res = esp_riscv_set_bp(target);
		if (res != ERROR_OK)
			return res;
		break;
	case ESP_SEMIHOSTING_SYS_WATCHPOINT_SET:
		res = esp_riscv_set_wp(target);
		if (res != ERROR_OK)
			return res;
		break;
	default:
		return ERROR_FAIL;
	}

	semihosting->result = res == ERROR_OK ? 0 : -1;
	semihosting->is_resumable = true;

	return res;
}

static int esp_riscv_debug_stubs_info_init(struct target *target,
	target_addr_t vec_addr)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);

	LOG_TARGET_INFO(target, "Detected debug stubs entry @ " TARGET_ADDR_FMT, vec_addr);

	memset(&esp_riscv->esp.dbg_stubs, 0, sizeof(esp_riscv->esp.dbg_stubs));

	esp_riscv->esp.dbg_stubs.base = vec_addr;
	int res = esp_dbgstubs_table_read(target, &esp_riscv->esp.dbg_stubs);
	if (res != ERROR_OK)
		return res;
	if (esp_riscv->esp.dbg_stubs.entries_count == 0)
		return ERROR_OK;

	/* read debug stubs descriptor */
	ESP_RISCV_DBGSTUBS_UPDATE_DATA_ENTRY(esp_riscv->esp.dbg_stubs.entries[ESP_DBG_STUB_CONTROL_DATA]);
	res = target_read_buffer(target, esp_riscv->esp.dbg_stubs.entries[ESP_DBG_STUB_CONTROL_DATA],
		sizeof(struct esp_dbg_stubs_ctl_data), (uint8_t *)&esp_riscv->esp.dbg_stubs.ctl_data);
	if (res != ERROR_OK) {
		LOG_TARGET_ERROR(target, "Failed to read debug stubs descriptor (%d)!", res);
		return res;
	}
	ESP_RISCV_DBGSTUBS_UPDATE_CODE_ENTRY(esp_riscv->esp.dbg_stubs.ctl_data.tramp_addr);
	ESP_RISCV_DBGSTUBS_UPDATE_DATA_ENTRY(esp_riscv->esp.dbg_stubs.ctl_data.min_stack_addr);
	ESP_RISCV_DBGSTUBS_UPDATE_CODE_ENTRY(esp_riscv->esp.dbg_stubs.ctl_data.data_alloc);
	ESP_RISCV_DBGSTUBS_UPDATE_CODE_ENTRY(esp_riscv->esp.dbg_stubs.ctl_data.data_free);

	return ERROR_OK;
}

int esp_riscv_breakpoint_add(struct target *target, struct breakpoint *breakpoint)
{
	struct esp_riscv_common *esp_riscv;

	int res = riscv_add_breakpoint(target, breakpoint);

	if (res == ERROR_TARGET_RESOURCE_NOT_AVAILABLE && breakpoint->type == BKPT_HARD) {
		/* For SMP target return OK if SW flash breakpoint is already set using another
		*core; GDB causes call to esp_algo_flash_breakpoint_add() for every core, since it
		*treats flash breakpoints as HW ones */
		esp_riscv = target_to_esp_riscv(target);
		if (target->smp && esp_common_flash_breakpoint_exists(&esp_riscv->esp, breakpoint->address))
			return ERROR_OK;
		return esp_common_flash_breakpoint_add(target, &esp_riscv->esp, breakpoint);
	}

	return res;
}

int esp_riscv_breakpoint_remove(struct target *target, struct breakpoint *breakpoint)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);

	int res = riscv_remove_breakpoint(target, breakpoint);
	if (res == ERROR_TARGET_RESOURCE_NOT_AVAILABLE && breakpoint->type == BKPT_HARD) {
		res = esp_common_flash_breakpoint_remove(target, &esp_riscv->esp, breakpoint);
		if (res == ERROR_TARGET_RESOURCE_NOT_AVAILABLE && target->smp) {
			/* For SMP target return OK always, because SW flash breakpoint are set only
			 *using one core, but GDB causes call to esp_algo_flash_breakpoint_remove() for
			 *every core, since it treats flash breakpoints as HW ones */
			res = ERROR_OK;
		}
	}

	return res;
}

int esp_riscv_hit_watchpoint(struct target *target, struct watchpoint **hit_watchpoint)
{
	/* Do not send watchpoint info if it is set by program.
	 * Otherwise GDB will ignore T05 msg and will not halt at the watchpoint.
	*/
	if (esp_riscv_is_wp_set_by_program(target))
		return ERROR_FAIL;

	return riscv_hit_watchpoint(target, hit_watchpoint);
}

static bool esp_riscv_is_bp_set_in_flash(struct target *target, struct esp_common *esp)
{
	/* State can be UNAVAILABLE in single core config */
	if (target->state != TARGET_HALTED)
		return false;

	riscv_reg_t pc;
	if (riscv_reg_get(target, &pc, GDB_REGNO_PC) != ERROR_OK) {
		LOG_TARGET_WARNING(target, "Failed to read pc register!");
		return false;
	}
	return esp_common_flash_breakpoint_exists(esp, pc);
}

static bool esp_riscv_is_bp_wp_set_by_program(struct target *target)
{
	if (target->smp) {
		struct target_list *head;
		foreach_smp_target(head, target->smp_targets) {
			if (esp_riscv_is_bp_set_by_program(head->target) || esp_riscv_is_wp_set_by_program(head->target))
				return true;
		}
		return false;
	}
	return esp_riscv_is_bp_set_by_program(target) || esp_riscv_is_wp_set_by_program(target);
}

int esp_riscv_resume(struct target *target, bool current, target_addr_t address,
		bool handle_breakpoints, bool debug_execution)
{
	/* On Riscv targets we change gdb service target only for gdb fileio requests
	 * After getting the fileio response it is ok to switch it to the default target which is core0
	 * Resume request is sent in the gdb_fileio_response_packet() after fileio command processed
	*/
	if (target->smp && target->gdb_service) {
		struct target_list *head;
		head = list_first_entry(target->smp_targets, struct target_list, lh);
		target->gdb_service->target = head->target;
	}

	/* If one of the target stopped due to breakpoint/watchpoint set by program,
	 * we need to handle_breakpoints to make single step
	 */
	if (!handle_breakpoints)
		handle_breakpoints = esp_riscv_is_bp_wp_set_by_program(target);

	struct esp_common *esp = target_to_esp_common(target);
	if (target->smp) {
		struct target_list *head;
		foreach_smp_target(head, target->smp_targets) {
			struct target *curr = head->target;
			if (esp_riscv_is_bp_set_in_flash(curr, esp)) {
				esp_riscv_step(curr, true, 0, handle_breakpoints);
				handle_breakpoints = false;
				break;
			}
		}
	} else  {
		if (esp_riscv_is_bp_set_in_flash(target, esp)) {
			esp_riscv_step(target, true, 0, handle_breakpoints);
			handle_breakpoints = false;
		}
	}
	if (esp->breakpoint_lazy_process && esp_common_process_lazy_flash_breakpoints(target) != ERROR_OK)
		LOG_TARGET_WARNING(target, "Failed to process pending breakpoints before resume!");
	return riscv_target_resume(target, current, address, handle_breakpoints, debug_execution);
}

int esp_riscv_step(struct target *target, bool current, target_addr_t address, bool handle_breakpoints)
{
	struct esp_common *esp = target_to_esp_common(target);
	struct esp_flash_breakpoint *flash_bps = esp->flash_brps.brps;

	/* If one of the target stopped due to breakpoint/watchpoint set by program,
	 * we need to handle_breakpoints to make single step
	 */
	if (!handle_breakpoints)
		handle_breakpoints = esp_riscv_is_bp_wp_set_by_program(target);

	riscv_reg_t pc = 0;
	if (riscv_reg_get(target, &pc, GDB_REGNO_PC) != ERROR_OK) {
		LOG_TARGET_WARNING(target, "Failed to read pc register, stepping may fail!");
		return riscv_openocd_step(target, current, address, handle_breakpoints);
	}

	for (unsigned int slot = 0; slot < ESP_FLASH_BREAKPOINTS_MAX_NUM; slot++) {
		if (flash_bps[slot].bp_address != pc
				|| (flash_bps[slot].action == ESP_BP_ACT_REM && flash_bps[slot].status == ESP_BP_STAT_DONE))
			continue;
		/* Check for pending breakpoint removal */
		if (flash_bps[slot].action == ESP_BP_ACT_REM && flash_bps[slot].status == ESP_BP_STAT_PEND) {
			if (esp_common_process_lazy_flash_breakpoints(target) != ERROR_OK)
				LOG_TARGET_WARNING(target, "Failed to process pending breakpoints before step!");
			break;
		}
		/* Check for pending breakpoint addition */
		if (flash_bps[slot].action == ESP_BP_ACT_ADD && flash_bps[slot].status == ESP_BP_STAT_PEND)
			break;
		/* Breakpoint is already set */
		struct breakpoint *bp = breakpoint_find(target, pc);
		if (esp_common_flash_breakpoint_remove(target, esp, bp) != ERROR_OK)
			LOG_TARGET_WARNING(target, "Failed to remove breakpoint before step!");
		if (esp->breakpoint_lazy_process && esp_common_process_lazy_flash_breakpoints(target) != ERROR_OK)
			LOG_TARGET_WARNING(target, "Failed to process pending breakpoints before step!");
		int ret = riscv_openocd_step(target, current, address, handle_breakpoints);
		if (esp_common_flash_breakpoint_add(target, esp, bp) != ERROR_OK)
			LOG_TARGET_WARNING(target, "Failed to re-add breakpoint after step!");
		return ret;
	}
	return riscv_openocd_step(target, current, address, handle_breakpoints);
}

static int esp_riscv_on_halt(struct target *target)
{
	riscv_reg_t reg_value;
	if (riscv_reg_get(target, &reg_value, GDB_REGNO_DPC) == ERROR_OK)
		LOG_TARGET_INFO(target, "Target halted, PC=0x%08" PRIX64 ", debug_reason=%08x",
			reg_value, target->debug_reason);
	esp_riscv_print_exception_reason(target);
	return ERROR_OK;
}

static int esp_riscv_single_hart_poll(struct target *target)
{
	bool smp = target->smp;
	target->smp = false;
	int res = riscv_openocd_poll(target);
	target->smp = smp;
	return res;
}

static bool esp_riscv_algo_should_save_reg(struct target *target, struct reg *r)
{
	static const uint32_t always_save_csrs[] = {
		CSR_MTVEC, CSR_MEPC, CSR_MCAUSE, CSR_MTVAL,
	};

	if (!r->exist)
		return false;

	for (size_t i = 0; i < ARRAY_SIZE(always_save_csrs); i++) {
		if (r->number == GDB_REGNO_CSR0 + always_save_csrs[i])
			return true;
	}

	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	if (esp_riscv->stub_pma_entry &&
			(r->number == GDB_REGNO_CSR0 + esp_riscv->stub_pma_entry->index + ESP_RISCV_CSR_PMACFG0
			|| r->number == GDB_REGNO_CSR0 + esp_riscv->stub_pma_entry->index + ESP_RISCV_CSR_PMAADDR0))
		return true;

	return r->number <= GDB_REGNO_PC;
}

/* Force the given PMA entry to NAPOT RWX. Used to work around the ROM's
 * riscv_pma_init_cfg() leaving the HP RAM entry without the X bit. The CSR
 * save/restore path of esp_riscv_start_algorithm() puts the original value
 * back after the algorithm completes.
 *
 * Skips the override if X is already set so a second call after the ROM has
 * advanced to riscv_pma_flash_boot_cfg() is a no-op.
 */
int esp_riscv_pma_force_napot_rwx(struct target *target,
	unsigned int entry,
	uint64_t napot_addr,
	uint64_t napot_cfg)
{
	enum gdb_regno cfg_regno = GDB_REGNO_CSR0 + ESP_RISCV_CSR_PMACFG0 + entry;
	enum gdb_regno addr_regno = GDB_REGNO_CSR0 + ESP_RISCV_CSR_PMAADDR0 + entry;

	riscv_reg_t cfg_val;
	int ret = riscv_reg_get(target, &cfg_val, cfg_regno);
	if (ret != ERROR_OK) {
		LOG_TARGET_ERROR(target, "Failed to read pma_cfg%u (%d)", entry, ret);
		return ret;
	}
	if (cfg_val & ESP_RISCV_PMA_CFG_X) {
		LOG_TARGET_DEBUG(target, "pma_cfg%u already grants X, skipping override", entry);
		return ERROR_OK;
	}

	ret = riscv_reg_set(target, addr_regno, napot_addr);
	if (ret != ERROR_OK) {
		LOG_TARGET_ERROR(target, "Failed to set pma_addr%u (%d)", entry, ret);
		return ret;
	}
	ret = riscv_reg_set(target, cfg_regno, napot_cfg);
	if (ret != ERROR_OK) {
		LOG_TARGET_ERROR(target, "Failed to set pma_cfg%u (%d)", entry, ret);
		return ret;
	}
	LOG_TARGET_DEBUG(target, "PMA entry %u forced to NAPOT RWX", entry);
	return ERROR_OK;
}

int esp_riscv_start_algorithm(struct target *target,
	int num_mem_params, struct mem_param *mem_params,
	int num_reg_params, struct reg_param *reg_params,
	target_addr_t entry_point, target_addr_t exit_point,
	void *arch_info)
{
	struct esp_riscv_algorithm *algorithm_info = arch_info;
	size_t max_saved_reg = algorithm_info->max_saved_reg;

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "Not halted. Can not start target algo!");
		return ERROR_TARGET_NOT_HALTED;
	}

	/* Save registers */
	for (uint32_t number = GDB_REGNO_ZERO + 1;
		number <= max_saved_reg && number < target->reg_cache->num_regs; number++) {
		struct reg *r = &target->reg_cache->reg_list[number];

		if (!esp_riscv_algo_should_save_reg(target, r))
			continue;

		LOG_TARGET_DEBUG(target, "save %s", r->name);

		if (r->size > 64) {
			LOG_TARGET_ERROR(target, "Register %s is %d bits! Max 64-bits are supported.",
				r->name,
				r->size);
			return ERROR_FAIL;
		}

		if (r->type->get(r) != ERROR_OK) {
			LOG_TARGET_ERROR(target, "get(%s) failed", r->name);
			r->exist = false;
			return ERROR_FAIL;
		}
		algorithm_info->saved_registers[r->number] = buf_get_u64(r->value, 0, r->size);
	}

	/* write mem params */
	for (int i = 0; i < num_mem_params; i++) {
		if (mem_params[i].direction != PARAM_IN) {
			int retval = target_write_buffer(target, mem_params[i].address, mem_params[i].size, mem_params[i].value);
			if (retval != ERROR_OK)
				return retval;
		}
	}

	for (int i = 0; i < num_reg_params; i++) {
		LOG_TARGET_DEBUG(target, "set %s", reg_params[i].reg_name);
		struct reg *r = register_get_by_name(target->reg_cache, reg_params[i].reg_name, false);
		if (!r) {
			LOG_TARGET_ERROR(target, "Couldn't find register named '%s'", reg_params[i].reg_name);
			return ERROR_FAIL;
		}

		if (r->size != reg_params[i].size) {
			LOG_TARGET_ERROR(target, "Register %s is %d bits instead of %d bits.",
				reg_params[i].reg_name, r->size, reg_params[i].size);
			return ERROR_FAIL;
		}

		if (r->number > GDB_REGNO_XPR31) {
			LOG_TARGET_ERROR(target, "Only GPRs can be use as argument registers.");
			return ERROR_FAIL;
		}

		if (reg_params[i].direction == PARAM_OUT || reg_params[i].direction == PARAM_IN_OUT) {
			if (r->type->set(r, reg_params[i].value) != ERROR_OK) {
				LOG_TARGET_ERROR(target, "set(%s) failed", reg_params[i].reg_name);
				return ERROR_FAIL;
			}
		}
	}

	/* Disable Interrupts before attempting to run the algorithm. */
	int retval = riscv_interrupts_disable(target, &algorithm_info->masked_mstatus);
	if (retval != ERROR_OK)
		return retval;

	if (algorithm_info->trap_entry_addr) {
		if (riscv_reg_set(target, GDB_REGNO_CSR0 + CSR_MTVEC, algorithm_info->trap_entry_addr) != ERROR_OK) {
			LOG_TARGET_ERROR(target, "Failed to set mtvec to 0x%" TARGET_PRIxADDR,
				algorithm_info->trap_entry_addr);
			return ERROR_FAIL;
		}
	}

	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	if (esp_riscv->stub_pma_entry) {
		retval = esp_riscv_pma_force_napot_rwx(target,
			esp_riscv->stub_pma_entry->index,
			esp_riscv->stub_pma_entry->napot_addr,
			esp_riscv->stub_pma_entry->napot_cfg);
		if (retval != ERROR_OK)
			return retval;
	}

	/* Run algorithm */
	LOG_TARGET_DEBUG(target, "resume at 0x%" TARGET_PRIxADDR, entry_point);
	return riscv_resume(target, 0, entry_point, 0, 1, true);
}

/* Algorithm must end with a software breakpoint instruction. */
int esp_riscv_wait_algorithm(struct target *target,
	int num_mem_params, struct mem_param *mem_params,
	int num_reg_params, struct reg_param *reg_params,
	target_addr_t exit_point, unsigned int timeout_ms,
	void *arch_info)
{
	RISCV_INFO(info);
	struct esp_riscv_algorithm *algorithm_info = arch_info;
	size_t max_saved_reg = algorithm_info->max_saved_reg;

	int64_t start = timeval_ms();
	while (target->state != TARGET_HALTED) {
		LOG_DEBUG_IO("poll()");
		int64_t now = timeval_ms();
		if (now - start > timeout_ms) {
			LOG_TARGET_ERROR(target, "Algorithm timed out after %" PRId64 " ms.", now - start);
			riscv_halt(target);
			esp_riscv_single_hart_poll(target);
			enum gdb_regno regnums[] = {
				GDB_REGNO_RA, GDB_REGNO_SP, GDB_REGNO_GP, GDB_REGNO_TP,
				GDB_REGNO_T0, GDB_REGNO_T1, GDB_REGNO_T2, GDB_REGNO_FP,
				GDB_REGNO_S1, GDB_REGNO_A0, GDB_REGNO_A1, GDB_REGNO_A2,
				GDB_REGNO_A3, GDB_REGNO_A4, GDB_REGNO_A5, GDB_REGNO_A6,
				GDB_REGNO_A7, GDB_REGNO_S2, GDB_REGNO_S3, GDB_REGNO_S4,
				GDB_REGNO_S5, GDB_REGNO_S6, GDB_REGNO_S7, GDB_REGNO_S8,
				GDB_REGNO_S9, GDB_REGNO_S10, GDB_REGNO_S11, GDB_REGNO_T3,
				GDB_REGNO_T4, GDB_REGNO_T5, GDB_REGNO_T6,
				GDB_REGNO_PC,
				GDB_REGNO_MSTATUS, GDB_REGNO_MEPC, GDB_REGNO_MCAUSE,
			};
			for (unsigned int i = 0; i < ARRAY_SIZE(regnums); i++) {
				enum gdb_regno regno = regnums[i];
				riscv_reg_t reg_value;
				if (riscv_reg_get(target, &reg_value, regno) != ERROR_OK)
					break;
				LOG_TARGET_ERROR(target, "%s = 0x%" PRIx64, riscv_reg_gdb_regno_name(target, regno), reg_value);
			}
			return ERROR_TARGET_TIMEOUT;
		}

		int result = esp_riscv_single_hart_poll(target);
		if (result != ERROR_OK)
			return result;
	}

	struct reg *reg_pc = register_get_by_name(target->reg_cache, "pc", true);
	if (reg_pc->type->get(reg_pc) != ERROR_OK)
		return ERROR_FAIL;
	uint64_t final_pc = buf_get_u64(reg_pc->value, 0, reg_pc->size);
	if (exit_point && final_pc != exit_point) {
		LOG_TARGET_ERROR(target, "PC ended up at 0x%" PRIx64 " instead of 0x%"
			TARGET_PRIxADDR, final_pc, exit_point);
		return ERROR_FAIL;
	}

	for (int i = 0; i < num_reg_params; i++) {
		if (reg_params[i].direction == PARAM_IN ||
			reg_params[i].direction == PARAM_IN_OUT) {
			struct reg *r = register_get_by_name(target->reg_cache,
				reg_params[i].reg_name,
				false);
			if (r->type->get(r) != ERROR_OK) {
				LOG_TARGET_ERROR(target, "get(%s) failed", r->name);
				return ERROR_FAIL;
			}
			buf_cpy(r->value, reg_params[i].value, reg_params[i].size);
		}
	}
	/* Read memory values to mem_params */
	LOG_TARGET_DEBUG(target, "Read mem params");
	for (int i = 0; i < num_mem_params; i++) {
		LOG_TARGET_DEBUG(target, "Check mem param @ " TARGET_ADDR_FMT, mem_params[i].address);
		if (mem_params[i].direction != PARAM_OUT) {
			LOG_TARGET_DEBUG(target, "Read mem param @ " TARGET_ADDR_FMT, mem_params[i].address);
			int retval = target_read_buffer(target, mem_params[i].address,
				mem_params[i].size,
				mem_params[i].value);
			if (retval != ERROR_OK)
				return retval;
		}
	}

	/* Restore registers */
	for (uint32_t number = GDB_REGNO_ZERO + 1;
		number <= max_saved_reg && number < target->reg_cache->num_regs; number++) {
		struct reg *r = &target->reg_cache->reg_list[number];

		if (!esp_riscv_algo_should_save_reg(target, r))
			continue;

		LOG_TARGET_DEBUG(target, "restore %s", r->name);
		uint8_t buf[8];
		buf_set_u64(buf, 0, info->xlen, algorithm_info->saved_registers[r->number]);
		if (r->type->set(r, buf) != ERROR_OK) {
			LOG_TARGET_ERROR(target, "set(%s) failed", r->name);
			return ERROR_FAIL;
		}
	}

	/* We restore mstatus above, but writing to other m registers can changes it's original value */
	if (riscv_interrupts_restore(target, algorithm_info->masked_mstatus) != ERROR_OK)
		return ERROR_FAIL;

	if (riscv_reg_flush_all(target) != ERROR_OK)
		return ERROR_FAIL;
	return ERROR_OK;
}

int esp_riscv_run_algorithm(struct target *target, int num_mem_params,
	struct mem_param *mem_params, int num_reg_params,
	struct reg_param *reg_params, target_addr_t entry_point,
	target_addr_t exit_point, unsigned int timeout_ms, void *arch_info)
{
	int retval;

	retval = esp_riscv_start_algorithm(target,
		num_mem_params, mem_params,
		num_reg_params, reg_params,
		entry_point, exit_point,
		arch_info);

	if (retval == ERROR_OK) {
		retval = esp_riscv_wait_algorithm(target,
			num_mem_params, mem_params,
			num_reg_params, reg_params,
			exit_point, timeout_ms,
			arch_info);
	}

	return retval;
}

int esp_riscv_smp_run_func_image(struct target *target, struct esp_algorithm_run_data *run, uint32_t num_args, ...)
{
	struct target *run_target = target;
	struct target_list *head;
	va_list ap;

	if (target->smp) {
		head = list_first_entry(target->smp_targets, struct target_list, lh);
		run_target = head->target;
	}

	if (run_target->coreid != 0 || !target_was_examined(run_target) || run_target->state != TARGET_HALTED) {
		LOG_ERROR("Algorithm only can be run on examined and halted Core0");
		return ERROR_FAIL;
	}

	va_start(ap, num_args);
	int res = esp_algorithm_run_func_image_va(run_target, run, num_args, ap);
	va_end(ap);
	return res;
}

bool esp_riscv_memory_ready(struct target *target)
{
	return true;
}

int esp_riscv_read_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, uint8_t *buffer)
{
	RISCV_INFO(r);
	int ret;
	uint32_t sba_access_size = r->data_bits(target) / 8;
	if (size < sba_access_size || !IS_ALIGNED(address, sba_access_size)) {
		LOG_DEBUG("Use %d-bit access: size: %d\tcount:%d\tstart address: 0x%08"
			TARGET_PRIxADDR, sba_access_size * 8, size, count, address);
		target_addr_t al_addr = ALIGN_DOWN(address, sba_access_size);
		uint32_t al_len = (size * count) + address - al_addr;
		uint32_t al_cnt = ALIGN_UP(al_len, sba_access_size);
		uint8_t al_buf[al_cnt];
		ret = riscv_target.read_memory(target, al_addr, sba_access_size, al_cnt / sba_access_size, al_buf);
		if (ret == ERROR_OK)
			memcpy(buffer, &al_buf[address & (sba_access_size - 1)], size * count);
	} else {
		ret = riscv_target.read_memory(target, address, size, count, buffer);
	}
	if (ret == ERROR_OK) {
		struct esp_common *esp = target_to_esp_common(target);
		struct esp_flash_breakpoint *flash_bps = esp->flash_brps.brps;
		static const uint8_t riscv_ebreak[] = { 0x02, 0x90 };
		target_addr_t address_end = address + size * count;
		for (unsigned int slot = 0; slot < ESP_FLASH_BREAKPOINTS_MAX_NUM; slot++) {
			target_addr_t bp_address = flash_bps[slot].bp_address;
			target_addr_t overlap_address = MAX(address, bp_address);
			target_addr_t overlap_address_end = MIN(address_end, bp_address + flash_bps[slot].insn_sz);
			size_t overlap_size = overlap_address_end - overlap_address;
			size_t insn_off = overlap_address - bp_address;

			if (flash_bps[slot].insn_sz > 0
					&& overlap_address < overlap_address_end
					&& !memcmp(buffer - address + overlap_address, &riscv_ebreak[insn_off], overlap_size)) {
				LOG_TARGET_DEBUG(target, "Hide %zu byte(s) of flash breakpoint at " TARGET_ADDR_FMT,
					overlap_size, bp_address);
				memcpy(buffer - address + overlap_address, &flash_bps[slot].insn[insn_off], overlap_size);
			}
		}
	}
	return ret;
}

int esp_riscv_write_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, const uint8_t *buffer)
{
	RISCV_INFO(r);
	uint32_t sba_access_size = r->data_bits(target) / 8;

	if (size < sba_access_size || !IS_ALIGNED(address, sba_access_size)) {
		LOG_DEBUG("Use %d-bit access: size: %d\tcount:%d\tstart address: 0x%08"
			TARGET_PRIxADDR, sba_access_size * 8, size, count, address);
		target_addr_t al_addr = ALIGN_DOWN(address, sba_access_size);
		uint32_t al_len = (size * count) + address - al_addr;
		uint32_t al_cnt = ALIGN_UP(al_len, sba_access_size);
		uint8_t al_buf[al_cnt];
		int ret = riscv_target.read_memory(target, al_addr, sba_access_size, al_cnt / sba_access_size, al_buf);
		if (ret == ERROR_OK) {
			memcpy(&al_buf[address & (sba_access_size - 1)], buffer, size * count);
			ret = riscv_target.write_memory(target, al_addr, sba_access_size, al_cnt / sba_access_size, al_buf);
		}
		return ret;
	}
	return riscv_target.write_memory(target, address, size, count, buffer);
}

void esp_riscv_deinit_target(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	if (esp_riscv->semi_ops && esp_riscv->semi_ops->post_reset)
		esp_riscv->semi_ops->post_reset(target);

	free(esp_riscv->target_bp_addr);
	free(esp_riscv->target_wp_addr);
	if (esp_riscv->esp.flash_brps.brps) {
		free(esp_riscv->esp.flash_brps.brps);
		if (target->smp) {
			struct target_list *head;
			foreach_smp_target(head, target->smp_targets) {
				target_to_esp_common(head->target)->flash_brps.brps = NULL;
			}
		}
	}

	riscv_target.deinit_target(target);
}

int esp_riscv_assert_reset(struct target *target)
{
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	/* clear previous apptrace ctrl_addr to avoid invalid tracing control block usage during/after reset */
	esp_riscv->apptrace.ctrl_addr = 0;
	/* deassert_reset() sets dmcontrol.ackhavereset, so riscv_info.on_reset() is not
	 * called for a reset requested by OpenOCD. */
	esp_riscv_boot_mode_invalidate(esp_riscv);
	return riscv_assert_reset(target);
}

int esp_riscv_get_gdb_reg_list(struct target *target,
		struct reg **reg_list[], int *reg_list_size,
		enum target_register_class reg_class)
{
	if (target->state == TARGET_HALTED) {
		return riscv_get_gdb_reg_list(target, reg_list, reg_list_size, reg_class);
	} else if (target->state == TARGET_RUNNING) {
		/* GDB can send 'g' packet when target is running. This is unexpected behavior explained in the OCD-749 */
		return riscv_get_gdb_reg_list_noread(target, reg_list, reg_list_size, reg_class);
	}

	LOG_TARGET_ERROR(target, "Unexpected target state %s!", target_state_name(target));
	return ERROR_FAIL;
}

COMMAND_HANDLER(esp_riscv_halted_command)
{
	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct target *target = get_current_target(CMD_CTX);
	if (!target) {
		LOG_ERROR("No target selected");
		return ERROR_FAIL;
	}

	if (!target_was_examined(target))
		return ERROR_OK;
	return esp_riscv_on_halt(target);
}

const struct command_registration esp_riscv_command_handlers[] = {
	{
		.name = "process_lazy_breakpoints",
		.handler = esp_common_process_flash_breakpoints_command,
		.mode = COMMAND_ANY,
		.help = "Set/clear all pending flash breakpoints",
		.usage = "",
	},
	{
		.name = "disable_lazy_breakpoints",
		.handler = esp_common_disable_lazy_breakpoints_command,
		.mode = COMMAND_ANY,
		.help = "Process flash breakpoints on time",
		.usage = "",
	},
	{
		.name = "halted_event_handler",
		.handler = esp_riscv_halted_command,
		.mode = COMMAND_ANY,
		.help = "Handles halted event and prints exception reason",
		.usage = "",
	},
	COMMAND_REGISTRATION_DONE
};
