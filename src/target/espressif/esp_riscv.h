/* SPDX-License-Identifier: GPL-2.0-or-later */

/***************************************************************************
 *   ESP RISCV common definitions for OpenOCD                              *
 *   Copyright (C) 2021 Espressif Systems Ltd.                             *
 ***************************************************************************/

#ifndef OPENOCD_TARGET_ESP_RISCV_H
#define OPENOCD_TARGET_ESP_RISCV_H

#include <target/target.h>
#include <target/riscv/riscv.h>
#include <target/riscv/riscv_reg.h>
#include <target/riscv/debug_defines.h>
#include "esp_riscv_apptrace.h"
#include "esp_riscv_algorithm.h"
#include "esp.h"

#define get_field(reg, mask) (((reg) & (mask)) / ((mask) & ~((mask) << 1)))
#define set_field(reg, mask, val) (((reg) & ~(mask)) | (((val) * ((mask) & ~((mask) << 1))) & (mask)))

#define ESP_RISCV_EXCEPTION_CAUSE(reg_val)  ((reg_val) & 0x1F)

/* Espressif PMA CSRs - shared across all Espressif RISC-V chips
 * with SUPPORT_CPU_PMA. pma_cfg<n> is at 0xBC0+n, pma_addr<n> is at 0xBD0+n.
 */
#define ESP_RISCV_CSR_PMACFG0       0xBC0
#define ESP_RISCV_CSR_PMAADDR0      0xBD0
#define ESP_RISCV_PMA_CFG_X         BIT(2)

const char *esp_riscv_get_exception_reason(uint32_t exception_code);

/* Description of a single PMA entry to install before launching an algorithm/stub.
 *
 * Some Espressif RISC-V ROMs (esp_rom rom/arch/riscv/pma.c) program the HP RAM
 * PMA entry as NAPOT R+W (no X) in riscv_pma_init_cfg() and only add the X bit
 * later in riscv_pma_flash_boot_cfg()/riscv_pma_ram_boot_cfg(). If the debugger
 * halts the CPU between these two phases, the flasher stub loaded into the
 * work area cannot be fetched, producing mcause=1 (PMP/PMA Instruction access
 * fault). Targets that need this override set esp_riscv_common::stub_pma_entry
 * to point at the entry index/address/cfg they want; esp_riscv_start_algorithm()
 * then writes those values before resuming, restoring the original CSRs via the
 * normal save/restore path once the algorithm finishes.
 *
 * NAPOT encoding (must match the ROM's cpu_ll_config_pma):
 *   napot_addr = (base | (size/2 - 1)) >> 2
 *   napot_cfg  = PMA_NAPOT | PMA_EN | PMA_R | PMA_W | PMA_X  (0xC000001D)
 */
struct esp_riscv_pma_entry {
	unsigned int index;
	uint64_t napot_addr;
	uint64_t napot_cfg;
};

struct esp_riscv_reg_class {
	const char **reg_array;
	size_t reg_array_size;
	unsigned int reg_width;
	struct reg_arch_type *reg_arch_type;
	struct reg_data_type *reg_data_type;
};

extern struct reg_arch_type esp_riscv_user_counter_type;

enum pie_version {PIE_V2P1, PIE_V2P2};

enum esp_riscv_boot_mode {
	ESP_RISCV_BOOT_MODE_UNKNOWN = 0,	/* GPIO_STRAP_REG not read since the last reset */
	ESP_RISCV_BOOT_MODE_SPI,
	ESP_RISCV_BOOT_MODE_DOWNLOAD,
	ESP_RISCV_BOOT_MODE_UNREADABLE,		/* GPIO_STRAP_REG read failed, handled like DOWNLOAD */
};

struct esp_riscv_boot_mode_info {
	target_addr_t gpio_strap_reg;
	/* Return true if the GPIO_STRAP_REG value selects joint download boot mode,
	 * i.e. the ROM UART/USB download mode used by esptool. */
	bool (*is_download_boot)(uint32_t strap_reg_val);
	/* Cached until the next reset, so an unresponsive debug module is not
	 * accessed on every poll. */
	enum esp_riscv_boot_mode cached;
	int64_t strap_read_fail_ms;	/* time of first failed strap read, 0 if none */
};

struct esp_riscv_common {
	/* should be first, will be accessed by riscv generic code */
	struct riscv_info riscv;
	struct esp_common esp;
	struct esp_riscv_apptrace_info apptrace;
	struct esp_semihost_data semihost;
	struct esp_semihost_ops *semi_ops;
	target_addr_t *target_bp_addr;
	target_addr_t *target_wp_addr;
	uint8_t max_bp_num;
	uint8_t max_wp_num;
	uint32_t assist_debug_cpu0_mon_reg; /* cpu 0 monitor register address */
	uint32_t assist_debug_cpu_offset;   /* address offset to register of next cpu id */
	target_addr_t rtccntl_reset_state_reg;	/* to read reset cause */
	void (*print_reset_reason)(struct target *target, uint32_t reset_reason_reg_val);
	bool was_reset;
	/* Resets the hart reported. A change across a sequence of target accesses means the target reset. */
	uint32_t reset_count;
	struct esp_riscv_boot_mode_info boot_mode;
	const struct esp_riscv_reg_class *chip_specific_registers;
	size_t chip_specific_registers_size;
	bool (*is_iram_address)(target_addr_t addr);
	bool (*is_dram_address)(target_addr_t addr);
	int (*examine_end)(struct target *target);
	/* Optional PMA entry forced before each algorithm/stub run; NULL when not needed.
	 * See esp_riscv_pma_force_napot_rwx(). */
	const struct esp_riscv_pma_entry *stub_pma_entry;
	enum pie_version pie_version;
};

static inline struct esp_riscv_common *target_to_esp_riscv(const struct target *target)
{
	return target->arch_info;
}

static inline void esp_riscv_boot_mode_invalidate(struct esp_riscv_common *esp_riscv)
{
	esp_riscv->boot_mode.cached = ESP_RISCV_BOOT_MODE_UNKNOWN;
	esp_riscv->boot_mode.strap_read_fail_ms = 0;
}

static inline int esp_riscv_on_reset(struct target *target)
{
	LOG_TARGET_DEBUG(target, "on reset!");
	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);
	esp_riscv->was_reset = true;
	esp_riscv->reset_count++;
	esp_riscv_boot_mode_invalidate(esp_riscv);
	/* clear previous apptrace ctrl_addr to avoid invalid tracing control block usage during/after reset */
	esp_riscv->apptrace.ctrl_addr = 0;
	return ERROR_OK;
}

bool esp_riscv_skip_halt_set_dcsr_config(struct target *target);

static inline int esp_riscv_init_arch_info(struct target *target,
	struct esp_riscv_common *esp_riscv,
	const struct esp_flash_breakpoint_ops *flash_brps_ops,
	const struct esp_semihost_ops *semi_ops)
{
	esp_riscv->riscv.on_reset = esp_riscv_on_reset;
	if (esp_riscv->boot_mode.gpio_strap_reg && esp_riscv->boot_mode.is_download_boot)
		esp_riscv->riscv.skip_halt_set_dcsr_config = esp_riscv_skip_halt_set_dcsr_config;

	INIT_LIST_HEAD(&esp_riscv->semihost.dir_map_list);

	int ret = esp_common_init(target, &esp_riscv->esp, flash_brps_ops, &riscv_algo_hw);
	if (ret != ERROR_OK)
		return ret;

	esp_riscv->apptrace.hw = &esp_riscv_apptrace_hw;
	esp_riscv->semi_ops = (struct esp_semihost_ops *)semi_ops;

	return ERROR_OK;
}

int esp_riscv_examine(struct target *target);
int esp_riscv_poll(struct target *target);
int esp_riscv_alloc_trigger_addr(struct target *target);
int esp_riscv_semihosting(struct target *target);
int esp_riscv_breakpoint_add(struct target *target, struct breakpoint *breakpoint);
int esp_riscv_breakpoint_remove(struct target *target, struct breakpoint *breakpoint);
int esp_riscv_hit_watchpoint(struct target *target, struct watchpoint **hit_watchpoint);
int esp_riscv_resume(struct target *target, bool current, target_addr_t address,
		bool handle_breakpoints, bool debug_execution);
int esp_riscv_step(struct target *target, bool current, target_addr_t address, bool handle_breakpoints);
int esp_riscv_start_algorithm(struct target *target,
	int num_mem_params, struct mem_param *mem_params,
	int num_reg_params, struct reg_param *reg_params,
	target_addr_t entry_point, target_addr_t exit_point,
	void *arch_info);
int esp_riscv_wait_algorithm(struct target *target,
	int num_mem_params, struct mem_param *mem_params,
	int num_reg_params, struct reg_param *reg_params,
	target_addr_t exit_point, unsigned int timeout_ms,
	void *arch_info);
int esp_riscv_run_algorithm(struct target *target, int num_mem_params,
	struct mem_param *mem_params, int num_reg_params,
	struct reg_param *reg_params, target_addr_t entry_point,
	target_addr_t exit_point, unsigned int timeout_ms, void *arch_info);
int esp_riscv_smp_run_func_image(struct target *target, struct esp_algorithm_run_data *run, uint32_t num_args, ...);
bool esp_riscv_memory_ready(struct target *target);
int esp_riscv_read_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, uint8_t *buffer);
int esp_riscv_write_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, const uint8_t *buffer);
int esp_riscv_csr_access_enable(struct reg *reg, uint8_t *buf, enum gdb_regno enable_reg,
	riscv_reg_t enable_field_mask, riscv_reg_t enable_field_off, riscv_reg_t enable_field_on);

int esp_riscv_core_ebreaks_enable(struct target *target);
int esp_riscv_pma_force_napot_rwx(struct target *target,
		unsigned int entry,
		uint64_t napot_addr,
		uint64_t napot_cfg);
void esp_riscv_deinit_target(struct target *target);
int esp_riscv_assert_reset(struct target *target);
int esp_riscv_get_gdb_reg_list(struct target *target,
		struct reg **reg_list[], int *reg_list_size,
		enum target_register_class reg_class);
int esp_riscv_insn_set(struct command_invocation *cmd, struct target *target, const char **insn_set);

extern const struct command_registration esp_riscv_command_handlers[];

#endif	/* OPENOCD_TARGET_ESP_RISCV_H */
