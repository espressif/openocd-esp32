// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   ESP32-H4 target for OpenOCD                                           *
 *   Copyright (C) 2025 Espressif Systems Ltd.                             *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <helper/command.h>
#include <helper/bits.h>
#include <helper/align.h>
#include <target/target.h>
#include <target/target_type.h>
#include <target/register.h>
#include <target/semihosting_common.h>
#include <target/riscv/debug_defines.h>
#include <target/riscv/riscv.h>

#include "esp_semihosting.h"
#include "esp_riscv_apptrace.h"
#include "esp_riscv_trace.h"
#include "esp_riscv.h"

/* reset cause */
#define ESP32H4_LP_CLKRST_BASE					(0x600B3000)
#define ESP32H4_LP_CLKRST_RESET_CORE0_CAUSE_REG	(ESP32H4_LP_CLKRST_BASE + 0x10)
#define ESP32H4_LP_CLKRST_RESET_CORE1_CAUSE_REG	(ESP32H4_LP_CLKRST_BASE + 0x14)
#define ESP32H4_RESET_CAUSE_MASK				(BIT(5) - 1) /* 0x1F */
#define ESP32H4_HP_CORE0_RESET_CAUSE_SHIFT		0
#define ESP32H4_HP_CORE1_RESET_CAUSE_SHIFT		0
#define ESP32H4_RESET_CAUSE(reg_val, shift)		(((reg_val) >> (shift)) & ESP32H4_RESET_CAUSE_MASK)

// TODO: when DCache/ICache1 is disabled, extra space will be available for SRAM (OCD-1195)
#define ESP32H4_DRAM_LOW                        0x40810000
#define ESP32H4_DRAM_HIGH                       0x40860000
#define ESP32H4_IROM_MASK_LOW                   0x40000000
#define ESP32H4_IROM_MASK_HIGH                  0x40050000

#define ESP32H4_ADDR_IS_DRAM(addr)	((addr) >= ESP32H4_DRAM_LOW && (addr) <  ESP32H4_DRAM_HIGH)

/* PMA entry 14 covers the HP RAM region (0x40800000..0x40880000, 512 KB).
 * See esp_riscv_pma_force_napot_rwx() in esp_riscv.c for the rationale.
 *   pmaaddr14 = (0x40800000 | 0x3FFFF) >> 2 = 0x1020FFFF
 *   pmacfg14  = PMA_NAPOT | PMA_EN | PMA_R | PMA_W | PMA_X = 0xC000001D
 */
#define ESP32H4_PMA_ENTRY_NUM                   16
#define ESP32H4_PMA_ENTRY_RAM                   (ESP32H4_PMA_ENTRY_NUM - 2)
#define ESP32H4_PMA_RAM_NAPOT_ADDR              0x1020FFFFUL
#define ESP32H4_PMA_RAM_NAPOT_CFG_RWX           0xC000001DUL

static const struct esp_riscv_pma_entry esp32h4_stub_pma_entry = {
	.index      = ESP32H4_PMA_ENTRY_RAM,
	.napot_addr = ESP32H4_PMA_RAM_NAPOT_ADDR,
	.napot_cfg  = ESP32H4_PMA_RAM_NAPOT_CFG_RWX,
};

/* max supported hw breakpoint and watchpoint count */
#define ESP32H4_BP_NUM                          3
#define ESP32H4_WP_NUM                          3

#define ESP32H4_ASSIST_DEBUG_CPU0_MON_REG       0x60002000
#define ESP32H4_ASSIST_DEBUG_CPU_OFFSET         0x88

#define ESP32H4_GPIO_BASE                       0x60093000
#define ESP32H4_GPIO_STRAP_REG                  (ESP32H4_GPIO_BASE + 0x0)

#define ESP32H4_EFUSE_HW_REV_ADDR               0x600B1850

/* components/soc/esp32H4/include/soc/reset_reasons.h */
enum esp32h4_reset_reason {
	RESET_REASON_CHIP_POWER_ON   = 0x01,// Power on reset
	RESET_REASON_CHIP_BROWN_OUT  = 0x01,// VDD voltage is not stable and resets the chip
	RESET_REASON_CORE_SW         = 0x03,// Software resets the digital core (hp system) by LP_AON_HPSYS_SW_RESET
	RESET_REASON_CORE_DEEP_SLEEP = 0x05,// Deep sleep reset the digital core (hp system)
	RESET_REASON_CORE_MWDT0      = 0x07,// Main watch dog 0 resets digital core (hp system)
	RESET_REASON_CORE_MWDT1      = 0x08,// Main watch dog 1 resets digital core (hp system)
	RESET_REASON_CORE_RTC_WDT    = 0x09,// RTC watch dog resets digital core (hp system)
	RESET_REASON_CPU0_MWDT0      = 0x0B,// Main watch dog 0 resets CPU 0
	RESET_REASON_CPU0_SW         = 0x0C,// Software resets CPU 0 by LP_AON_CPU_CORE0_SW_RESET
	RESET_REASON_CPU0_RTC_WDT    = 0x0D,// RTC watch dog resets CPU 0
	RESET_REASON_SYS_BROWN_OUT   = 0x0F,// VDD voltage is not stable and resets the digital core
	RESET_REASON_SYS_RTC_WDT     = 0x10,// RTC watch dog resets digital core and rtc module
	RESET_REASON_CPU0_MWDT1      = 0x11,// Main watch dog 1 resets CPU 0
	RESET_REASON_SYS_SUPER_WDT   = 0x12,// Super watch dog resets the digital core and rtc module
	RESET_REASON_CORE_EFUSE_CRC  = 0x14,// eFuse CRC error resets the digital core (hp system)
	RESET_REASON_CORE_USB_UART   = 0x15,// USB UART resets the digital core (hp system)
	RESET_REASON_CORE_USB_JTAG   = 0x16,// USB JTAG resets the digital core (hp system)
	RESET_REASON_CPU0_JTAG       = 0x18,// JTAG resets the CPU 0
	RESET_REASON_CPU_LOCKUP      = 0x1A,// Cpu lockup resets the chip
};

static const char *esp32h4_get_reset_reason(uint32_t reset_reason_reg_val, int shift_val)
{
	switch (ESP32H4_RESET_CAUSE(reset_reason_reg_val, shift_val)) {
	case RESET_REASON_CHIP_POWER_ON:
		return "Power on chip reset";
	case RESET_REASON_CORE_SW:
		return "Software core reset";
	case RESET_REASON_CORE_DEEP_SLEEP:
		return "Deep sleep core reset";
	case RESET_REASON_CORE_MWDT0:
		return "Main watch dog 0 core reset";
	case RESET_REASON_CORE_MWDT1:
		return "Main watch dog 1 core reset";
	case RESET_REASON_CORE_RTC_WDT:
		return "RTC watch dog core reset";
	case RESET_REASON_CPU0_MWDT0:
		return "Main watch dog cpu reset";
	case RESET_REASON_CPU0_SW:
		return "Software cpu reset";
	case RESET_REASON_CPU0_RTC_WDT:
		return "RTC watchdog cpu reset";
	case RESET_REASON_SYS_BROWN_OUT:
		return "Brown out system reset";
	case RESET_REASON_SYS_RTC_WDT:
		return "RTC watch dog system reset";
	case RESET_REASON_CPU0_MWDT1:
		return "Main watch dog cpu reset";
	case RESET_REASON_SYS_SUPER_WDT:
		return "Super watch dog system reset";
	case RESET_REASON_CORE_EFUSE_CRC:
		return "Efuse crc error core reset";
	case RESET_REASON_CORE_USB_UART:
		return "USB UART core reset";
	case RESET_REASON_CORE_USB_JTAG:
		return "USB JTAG core reset";
	case RESET_REASON_CPU0_JTAG:
		return "JTAG cpu reset";
	case RESET_REASON_CPU_LOCKUP:
		return "CPU lockup reset";
	}
	return "Unknown reset cause";
}

static void esp32h4_print_reset_reason(struct target *target, uint32_t reset_reason_reg_val)
{
	if (target->coreid == 0) {
		LOG_TARGET_INFO(target, "Reset cause (%ld) - (%s)",
			ESP32H4_RESET_CAUSE(reset_reason_reg_val, ESP32H4_HP_CORE0_RESET_CAUSE_SHIFT),
			esp32h4_get_reset_reason(reset_reason_reg_val, ESP32H4_HP_CORE0_RESET_CAUSE_SHIFT));
	} else {
		uint32_t reset_reason_core1 = 0;
		int res = target_read_u32(target, ESP32H4_LP_CLKRST_RESET_CORE1_CAUSE_REG, &reset_reason_core1);
		if (res != ERROR_OK)
			LOG_TARGET_WARNING(target, "Failed to read reset cause register (%d)!", res);
		else
			LOG_TARGET_INFO(target, "Reset cause (%ld) - (%s)",
				ESP32H4_RESET_CAUSE(reset_reason_core1, ESP32H4_HP_CORE1_RESET_CAUSE_SHIFT),
				esp32h4_get_reset_reason(reset_reason_core1, ESP32H4_HP_CORE1_RESET_CAUSE_SHIFT));
	}
}
static int esp32h4_read_hw_rev(struct target *target)
{
	static uint32_t hw_rev;
	static bool hw_rev_read;

	if (hw_rev_read) {
		target->hw_rev = hw_rev;
		return ERROR_OK;
	}

	int ret = target_read_u32(target, ESP32H4_EFUSE_HW_REV_ADDR, &hw_rev);
	if (ret != ERROR_OK) {
		LOG_TARGET_ERROR(target, "Failed to read HW rev (%d)", ret);
		return ret;
	}

	unsigned int major = (hw_rev >> 22) & 0x03;
	unsigned int minor = (hw_rev >> 18) & 0x0F;

	hw_rev = 100 * major + minor;
	target->hw_rev = hw_rev;
	hw_rev_read = true;
	LOG_TARGET_INFO(target, "Chip revision v%u.%u", major, minor);

	return ERROR_OK;
}

static int esp32h4_examine_end(struct target *target)
{
	esp32h4_read_hw_rev(target);
	return ERROR_OK;
}
static bool esp32h4_is_idram_address(target_addr_t addr)
{
	return ESP32H4_ADDR_IS_DRAM(addr);
}

/* GPIO_STRAPPING bit 3 is the boot mode strap: 1 = SPI boot, 0 = joint download boot. */
static bool esp32h4_is_download_boot(uint32_t strap_reg_val)
{
	return (strap_reg_val & BIT(3)) == 0;
}

static const struct esp_semihost_ops esp32h4_semihost_ops = {
	.prepare = NULL,
	.post_reset = esp_semihosting_post_reset
};

static const struct esp_flash_breakpoint_ops esp32h4_flash_brp_ops = {
	.breakpoint_prepare = esp_algo_flash_breakpoint_prepare,
	.breakpoint_add = esp_algo_flash_breakpoint_add,
	.breakpoint_remove = esp_algo_flash_breakpoint_remove,
};

static const char *esp32h4_csrs[] = {
	"mie", "mip", "jvt", "mtvt", "mcontext", "tdata3", "tinfo",
	"fflags", "frm", "fcsr",
	"mnxti", "mscratchcsw", "mscratchcswl", "utvt", "unxti",
	"mcycle", "mcycleh", "minstret", "minstreth",
	"mhpmevent8", "mhpmevent9", "mhpmevent13",
	"mhpmcounter8", "mhpmcounter9", "mhpmcounter13", "mhpmcounter8h", "mhpmcounter9h", "mhpmcounter13h",
	"mcounteren", "mcountinhibit",
	"cycle", "time", "instreth", "cycleh", "instret", "timeh",
	"hpmcounter8", "hpmcounter9", "hpmcounter13", "hpmcounter8h", "hpmcounter9h", "hpmcounter13h",
};

static const char *esp32h4_dsp_csrs[] = {
	"dsp_status", "xacc_l", "xacc_h", "sar",
};

#define CSR_DSP_STATE 0x7f3

static int esp32h4_dsp_get(struct reg *reg)
{
	return esp_riscv_csr_access_enable(reg, NULL, GDB_REGNO_CSR0 + CSR_DSP_STATE, 1, 0, 1);
}

static int esp32h4_dsp_set(struct reg *reg, uint8_t *buf)
{
	return esp_riscv_csr_access_enable(reg, buf, GDB_REGNO_CSR0 + CSR_DSP_STATE, 1, 0, 1);
}

static struct reg_arch_type esp32h4_dsp_type = {
	.get = esp32h4_dsp_get,
	.set = esp32h4_dsp_set
};

static struct esp_riscv_reg_class esp32h4_registers[] = {
	{
		.reg_array = esp32h4_csrs,
		.reg_array_size = ARRAY_SIZE(esp32h4_csrs),
	},
	{
		.reg_array = esp32h4_dsp_csrs,
		.reg_array_size = ARRAY_SIZE(esp32h4_dsp_csrs),
		.reg_arch_type = &esp32h4_dsp_type
	},
};

static int esp32h4_target_create(struct target *target)
{
	struct esp_riscv_common *esp_riscv = calloc(1, sizeof(*esp_riscv));
	if (!esp_riscv)
		return ERROR_FAIL;

	target->arch_info = esp_riscv;

	esp_riscv->assist_debug_cpu0_mon_reg = ESP32H4_ASSIST_DEBUG_CPU0_MON_REG;
	esp_riscv->assist_debug_cpu_offset = ESP32H4_ASSIST_DEBUG_CPU_OFFSET;

	esp_riscv->max_bp_num = ESP32H4_BP_NUM;
	esp_riscv->max_wp_num = ESP32H4_WP_NUM;

	// ESP32H4 records reset reasons in 2 different registers. We will handle core1 in esp32h4_print_reset_reason
	esp_riscv->rtccntl_reset_state_reg = ESP32H4_LP_CLKRST_RESET_CORE0_CAUSE_REG;
	esp_riscv->print_reset_reason = &esp32h4_print_reset_reason;
	esp_riscv->boot_mode.gpio_strap_reg = ESP32H4_GPIO_STRAP_REG;
	esp_riscv->boot_mode.is_download_boot = esp32h4_is_download_boot;
	esp_riscv->chip_specific_registers = esp32h4_registers;
	esp_riscv->chip_specific_registers_size = ARRAY_SIZE(esp32h4_registers);
	esp_riscv->is_dram_address = esp32h4_is_idram_address;
	esp_riscv->is_iram_address = esp32h4_is_idram_address;
	esp_riscv->examine_end = esp32h4_examine_end;
	esp_riscv->stub_pma_entry = &esp32h4_stub_pma_entry;

	if (esp_riscv_alloc_trigger_addr(target) != ERROR_OK)
		return ERROR_FAIL;

	riscv_info_init(target, &esp_riscv->riscv);
	struct riscv_private_config *config = target->private_config;
	if (!config) {
		config = alloc_default_riscv_private_config();
		if (!config)
			return ERROR_FAIL;
		target->private_config = config;
	}

	return ERROR_OK;
}

static int esp32h4_init_target(struct command_context *cmd_ctx,
	struct target *target)
{
	int ret = riscv_target.init_target(cmd_ctx, target);
	if (ret != ERROR_OK)
		return ret;

	target->semihosting->user_command_extension = esp_semihosting_common;

	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);

	ret = esp_riscv_init_arch_info(target,
		esp_riscv,
		&esp32h4_flash_brp_ops,
		&esp32h4_semihost_ops);
	if (ret != ERROR_OK)
		return ret;

	return ERROR_OK;
}

static int esp32h4_get_gdb_memory_map(struct target *target, struct target_memory_map *memory_map)
{
	struct target_memory_region region = { 0 };

	region.type = MEMORY_TYPE_ROM;
	region.start = ESP32H4_IROM_MASK_LOW;
	region.length = ESP32H4_IROM_MASK_HIGH - ESP32H4_IROM_MASK_LOW;
	return target_add_memory_region(memory_map, &region);
}

static const struct command_registration esp32h4_command_handlers[] = {
	{
		.usage = "",
		.chain = riscv_command_handlers,
	},
	{
		.name = "esp",
		.usage = "",
		.chain = esp_riscv_command_handlers,
	},
	{
		.name = "esp",
		.usage = "",
		.chain = esp32_apptrace_command_handlers,
	},
	{
		.name = "esp",
		.usage = "",
		.chain = esp_riscv_trace_command_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

struct target_type esp32h4_target = {
	.name = "esp32h4",

	.target_create = esp32h4_target_create,
	.target_jim_configure = riscv_jim_configure,
	.init_target = esp32h4_init_target,
	.deinit_target = esp_riscv_deinit_target,
	.examine = esp_riscv_examine,

	/* poll current target status */
	.poll = esp_riscv_poll,

	.halt = riscv_halt,
	.resume = esp_riscv_resume,
	.step = esp_riscv_step,

	.assert_reset = esp_riscv_assert_reset,
	.deassert_reset = riscv_deassert_reset,

	.memory_ready = esp_riscv_memory_ready,
	.read_memory = esp_riscv_read_memory,
	.write_memory = esp_riscv_write_memory,

	.checksum_memory = riscv_checksum_memory,

	.get_gdb_arch = riscv_get_gdb_arch,
	.get_gdb_reg_list = esp_riscv_get_gdb_reg_list,
	.get_gdb_reg_list_noread = riscv_get_gdb_reg_list_noread,
	.get_gdb_memory_map = esp32h4_get_gdb_memory_map,

	.add_breakpoint = esp_riscv_breakpoint_add,
	.remove_breakpoint = esp_riscv_breakpoint_remove,

	.add_watchpoint = riscv_add_watchpoint,
	.remove_watchpoint = riscv_remove_watchpoint,
	.hit_watchpoint = esp_riscv_hit_watchpoint,

	.arch_state = riscv_arch_state,

	.run_algorithm = esp_riscv_run_algorithm,
	.start_algorithm = esp_riscv_start_algorithm,
	.wait_algorithm = esp_riscv_wait_algorithm,

	.commands = esp32h4_command_handlers,

	.address_bits = riscv_xlen_nonconst,
	.insn_set = esp_riscv_insn_set,
};
