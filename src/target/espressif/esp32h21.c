// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   ESP32-H21 target for OpenOCD                                           *
 *   Copyright (C) 2026 Espressif Systems Ltd.                             *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <helper/command.h>
#include <helper/bits.h>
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

#define ESP32H21_LP_CLKRST_BASE                  0x600B0400
#define ESP32H21_LP_CLKRST_RESET_CAUSE_REG       (ESP32H21_LP_CLKRST_BASE + 0x10)
#define ESP32H21_RTCCNTL_RESET_STATE_REG         (ESP32H21_LP_CLKRST_RESET_CAUSE_REG)

#define ESP32H21_GPIO_BASE                       0x60091000
#define ESP32H21_GPIO_STRAP_REG                  (ESP32H21_GPIO_BASE + 0x0)

#define ESP32H21_RTCCNTL_RESET_CAUSE_MASK        (BIT(5) - 1)
#define ESP32H21_RESET_CAUSE(reg_val)            ((reg_val) & ESP32H21_RTCCNTL_RESET_CAUSE_MASK)

/* max supported hw breakpoint and watchpoint count */
#define ESP32H21_BP_NUM                          4
#define ESP32H21_WP_NUM                          4

/* ASSIST_DEBUG registers */
#define ESP32H21_ASSIST_DEBUG_CPU0_MON_REG       0x600C2000
#define ESP32H21_EFUSE_HW_REV_ADDR               0x600B4058

#define ESP32H21_IROM_MASK_LOW   0x40000000
#define ESP32H21_IROM_MASK_HIGH  0x40020000
#define ESP32H21_DRAM_LOW        0x40800000
#define ESP32H21_DRAM_HIGH       0x40850000

/* PMA entry 14 covers the HP RAM region (0x40800000..0x40880000, 512 KB).
 * See esp_riscv_pma_force_napot_rwx() in esp_riscv.c for the rationale.
 *   pmaaddr14 = (0x40800000 | 0x3FFFF) >> 2 = 0x1020FFFF
 *   pmacfg14  = PMA_NAPOT | PMA_EN | PMA_R | PMA_W | PMA_X = 0xC000001D
 */
#define ESP32H21_PMA_ENTRY_NUM        16
#define ESP32H21_PMA_ENTRY_RAM        (ESP32H21_PMA_ENTRY_NUM - 2)
#define ESP32H21_PMA_RAM_NAPOT_ADDR   0x1020FFFFUL
#define ESP32H21_PMA_RAM_NAPOT_CFG_RWX 0xC000001DUL

static const struct esp_riscv_pma_entry esp32h21_stub_pma_entry = {
	.index      = ESP32H21_PMA_ENTRY_RAM,
	.napot_addr = ESP32H21_PMA_RAM_NAPOT_ADDR,
	.napot_cfg  = ESP32H21_PMA_RAM_NAPOT_CFG_RWX,
};

enum esp32h21_reset_reason {
	ESP32H21_CHIP_POWER_ON_RESET     = 0x01,	/* Vbat power on reset */
	ESP32H21_RTC_SW_SYS_RESET        = 0x03,	/* Software reset digital core */
	ESP32H21_DEEPSLEEP_RESET         = 0x05,	/* Deep sleep reset digital core */
	ESP32H21_TG0WDT_SYS_RESET        = 0x07,	/* Timer Group0 Watch dog reset digital core */
	ESP32H21_TG1WDT_SYS_RESET        = 0x08,	/* Timer Group1 Watch dog reset digital core */
	ESP32H21_RTCWDT_SYS_RESET        = 0x09,	/* RTC Watch dog Reset digital core */
	ESP32H21_INTRUSION_RESET         = 0x0A,	/* Instrusion tested to reset CPU */
	ESP32H21_TG0WDT_CPU_RESET        = 0x0B,	/* Timer Group0 reset CPU */
	ESP32H21_RTC_SW_CPU_RESET        = 0x0C,	/* Software reset CPU */
	ESP32H21_RTCWDT_CPU_RESET        = 0x0D,	/* RTC Watch dog Reset CPU */
	ESP32H21_RTCWDT_BROWN_OUT_RESET  = 0x0F,	/* Reset when the vdd voltage is not stable */
	ESP32H21_RTCWDT_RTC_RESET        = 0x10,	/* RTC Watch dog reset digital core and rtc module */
	ESP32H21_TG1WDT_CPU_RESET        = 0x11,	/* Time Group1 reset CPU */
	ESP32H21_SUPER_WDT_RESET         = 0x12,	/* Super watchdog reset digital core and rtc module */
	ESP32H21_GLITCH_RTC_RESET        = 0x13,	/* Glitch reset digital core and rtc module */
	ESP32H21_EFUSE_RESET             = 0x14,	/* Efuse reset digital core */
	ESP32H21_USB_UART_CHIP_RESET     = 0x15,	/* USB UART resets the digital core */
	ESP32H21_USB_JTAG_CHIP_RESET     = 0x16,	/* USB JTAG resets the digital core */
	ESP32H21_POWER_GLITCH_RESET      = 0x17,	/* Power glitch reset digital core and rtc module */
	ESP32H21_JTAG_CPU_RESET          = 0x18,	/* Jtag reset CPU*/
};

static const char *esp32h21_get_reset_reason(uint32_t reset_reason_reg_val)
{
	switch (ESP32H21_RESET_CAUSE(reset_reason_reg_val)) {
	case ESP32H21_CHIP_POWER_ON_RESET:
		/* case ESP32H21_CHIP_BROWN_OUT_RESET: */
		return "Power on reset";
	case ESP32H21_RTC_SW_SYS_RESET:
		return "Software core reset";
	case ESP32H21_DEEPSLEEP_RESET:
		return "Deep-sleep core reset";
	case ESP32H21_TG0WDT_SYS_RESET:
		return "TG0WDT0 core reset";
	case ESP32H21_TG1WDT_SYS_RESET:
		return "TG0WDT1 core reset";
	case ESP32H21_RTCWDT_SYS_RESET:
		return "RTC WDT core reset";
	case ESP32H21_INTRUSION_RESET:
		return "Instrusion CPU reset";
	case ESP32H21_TG0WDT_CPU_RESET:
		return "TG0WDT CPU reset";
	case ESP32H21_RTC_SW_CPU_RESET:
		return "Software CPU reset";
	case ESP32H21_RTCWDT_CPU_RESET:
		return "RTC WDT CPU reset";
	case ESP32H21_RTCWDT_BROWN_OUT_RESET:
		return "Brown-out reset";
	case ESP32H21_RTCWDT_RTC_RESET:
		return "RTC WDT core and rtc module reset";
	case ESP32H21_TG1WDT_CPU_RESET:
		return "TG1WDT CPU reset";
	case ESP32H21_SUPER_WDT_RESET:
		return "Super watchdog reset digital core and rtc module";
	case ESP32H21_GLITCH_RTC_RESET:
		return "Glitch reset digital core and rtc module";
	case ESP32H21_EFUSE_RESET:
		return "Efuse core reset";
	case ESP32H21_USB_UART_CHIP_RESET:
		return "USB (UART) core reset";
	case ESP32H21_USB_JTAG_CHIP_RESET:
		return "USB (JTAG) core reset";
	case ESP32H21_POWER_GLITCH_RESET:
		return "Power glitch reset digital core and rtc module";
	case ESP32H21_JTAG_CPU_RESET:
		return "JTAG CPU reset";
	}
	return "Unknown reset cause";
}

static void esp32h21_print_reset_reason(struct target *target, uint32_t reset_reason_reg_val)
{
	LOG_TARGET_INFO(target, "Reset cause (%ld) - (%s)",
		ESP32H21_RESET_CAUSE(reset_reason_reg_val),
		esp32h21_get_reset_reason(reset_reason_reg_val));
}

static int esp32h21_read_hw_rev(struct target *target)
{
	static uint32_t hw_rev;
	static bool hw_rev_read;

	if (hw_rev_read) {
		target->hw_rev = hw_rev;
		return ERROR_OK;
	}

	int ret = target_read_u32(target, ESP32H21_EFUSE_HW_REV_ADDR, &hw_rev);
	if (ret != ERROR_OK) {
		LOG_TARGET_ERROR(target, "Failed to read HW rev (%d)", ret);
		return ret;
	}

	unsigned int major = (hw_rev >> 8) & 0x03;
	unsigned int minor = (hw_rev >> 4) & 0x0F;

	hw_rev = 100 * major + minor;
	target->hw_rev = hw_rev;
	hw_rev_read = true;
	LOG_TARGET_INFO(target, "Chip revision v%u.%u", major, minor);

	return ERROR_OK;
}

static int esp32h21_examine_end(struct target *target)
{
	esp32h21_read_hw_rev(target);
	return ERROR_OK;
}

static bool esp32h21_is_idram_address(target_addr_t addr)
{
	return addr >= ESP32H21_DRAM_LOW && addr < ESP32H21_DRAM_HIGH;
}

/* GPIO_STRAPPING bit 3 is the GPIO9 boot mode strap: 1 = SPI boot, 0 = joint download boot. */
static bool esp32h21_is_download_boot(uint32_t strap_reg_val)
{
	return (strap_reg_val & BIT(3)) == 0;
}

static const struct esp_semihost_ops esp32h21_semihost_ops = {
	.prepare = NULL,
	.post_reset = esp_semihosting_post_reset
};

static const struct esp_flash_breakpoint_ops esp32h21_flash_brp_ops = {
	.breakpoint_prepare = esp_algo_flash_breakpoint_prepare,
	.breakpoint_add = esp_algo_flash_breakpoint_add,
	.breakpoint_remove = esp_algo_flash_breakpoint_remove,
};

static const char *esp32h21_csrs[] = {
	"mideleg", "medeleg", "mie", "mip",
};

static struct esp_riscv_reg_class esp32h21_registers[] = {
	{
		.reg_array = esp32h21_csrs,
		.reg_array_size = ARRAY_SIZE(esp32h21_csrs),
	},
};

static int esp32h21_target_create(struct target *target)
{
	struct esp_riscv_common *esp_riscv = calloc(1, sizeof(*esp_riscv));
	if (!esp_riscv)
		return ERROR_FAIL;

	target->arch_info = esp_riscv;

	esp_riscv->assist_debug_cpu0_mon_reg = ESP32H21_ASSIST_DEBUG_CPU0_MON_REG;
	esp_riscv->assist_debug_cpu_offset = 0;

	esp_riscv->max_bp_num = ESP32H21_BP_NUM;
	esp_riscv->max_wp_num = ESP32H21_WP_NUM;

	esp_riscv->rtccntl_reset_state_reg = ESP32H21_RTCCNTL_RESET_STATE_REG;
	esp_riscv->print_reset_reason = &esp32h21_print_reset_reason;
	esp_riscv->boot_mode.gpio_strap_reg = ESP32H21_GPIO_STRAP_REG;
	esp_riscv->boot_mode.is_download_boot = esp32h21_is_download_boot;
	esp_riscv->chip_specific_registers = esp32h21_registers;
	esp_riscv->chip_specific_registers_size = ARRAY_SIZE(esp32h21_registers);
	esp_riscv->is_dram_address = esp32h21_is_idram_address;
	esp_riscv->is_iram_address = esp32h21_is_idram_address;
	esp_riscv->examine_end = esp32h21_examine_end;
	esp_riscv->stub_pma_entry = &esp32h21_stub_pma_entry;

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

static int esp32h21_init_target(struct command_context *cmd_ctx,
	struct target *target)
{
	int ret = riscv_target.init_target(cmd_ctx, target);
	if (ret != ERROR_OK)
		return ret;

	target->semihosting->user_command_extension = esp_semihosting_common;

	struct esp_riscv_common *esp_riscv = target_to_esp_riscv(target);

	ret = esp_riscv_init_arch_info(target,
		esp_riscv,
		&esp32h21_flash_brp_ops,
		&esp32h21_semihost_ops);
	if (ret != ERROR_OK)
		return ret;

	return ERROR_OK;
}

static int esp32h21_get_gdb_memory_map(struct target *target, struct target_memory_map *memory_map)
{
	struct target_memory_region region = { 0 };

	region.type = MEMORY_TYPE_ROM;
	region.start = ESP32H21_IROM_MASK_LOW;
	region.length = ESP32H21_IROM_MASK_HIGH - ESP32H21_IROM_MASK_LOW;
	return target_add_memory_region(memory_map, &region);
}

static const struct command_registration esp32h21_command_handlers[] = {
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

struct target_type esp32h21_target = {
	.name = "esp32h21",

	.target_create = esp32h21_target_create,
	.target_jim_configure = riscv_jim_configure,
	.init_target = esp32h21_init_target,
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
	.get_gdb_memory_map = esp32h21_get_gdb_memory_map,

	.add_breakpoint = esp_riscv_breakpoint_add,
	.remove_breakpoint = esp_riscv_breakpoint_remove,

	.add_watchpoint = riscv_add_watchpoint,
	.remove_watchpoint = riscv_remove_watchpoint,
	.hit_watchpoint = esp_riscv_hit_watchpoint,

	.arch_state = riscv_arch_state,

	.run_algorithm = esp_riscv_run_algorithm,
	.start_algorithm = esp_riscv_start_algorithm,
	.wait_algorithm = esp_riscv_wait_algorithm,

	.commands = esp32h21_command_handlers,

	.address_bits = riscv_xlen_nonconst,
	.insn_set = esp_riscv_insn_set,
};
