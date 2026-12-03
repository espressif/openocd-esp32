/* SPDX-License-Identifier: GPL-2.0-or-later */

/***************************************************************************
 *   RISC-V trace encoder control for Espressif chips                      *
 *   Copyright (C) 2026 Espressif Systems Ltd.                             *
 ***************************************************************************/

#ifndef OPENOCD_TARGET_ESP_RISCV_TRACE_FILE_H
#define OPENOCD_TARGET_ESP_RISCV_TRACE_FILE_H

#include <stdint.h>
#include <stdio.h>
#include <target/target.h>
#include "esp_riscv_trace_desc.h"

/* .esptrace END record status */
#define ESPTRACE_END_OK             0
#define ESPTRACE_END_FIFO_NOT_EMPTY 1

/* .esptrace v2 TERMINAL status */
#define ESPTRACE_TERM_STOP          0
#define ESPTRACE_TERM_PANIC         1
#define ESPTRACE_TERM_TARGET_ERROR  2
#define ESPTRACE_TERM_RESET         3
#define ESPTRACE_TERM_TAG_MISMATCH  4
#define ESPTRACE_TERM_PROTOCOL      5

/* TERMINAL core state or error the host has not read */
#define ESPTRACE_TERM_UNKNOWN       0xFF

/* One core of the .esptrace v2 TERMINAL record */
struct esptrace_terminal_core {
	uint8_t core_id;   /* Traced hart ID */
	uint8_t state;     /* RVOC state from the last read, or ESPTRACE_TERM_UNKNOWN */
	uint8_t error;     /* RVOC error from the last read, or ESPTRACE_TERM_UNKNOWN */
	uint32_t last_seq; /* seq of the last EPOCH written, 0 when none */
};

int esp_riscv_trace_file_write(struct target *target, const struct esp_riscv_trace_target_state *state,
	const char *path, uint32_t core_mask, uint32_t end_status, uint32_t *written_mask, uint32_t *wrapped_mask);

int esp_riscv_trace_stream_file_create(const char *path, FILE **file);
void esp_riscv_trace_stream_file_discard(FILE *file, const char *path);
int esp_riscv_trace_stream_write_header(struct target *target, const struct esp_riscv_trace_target_state *state,
	FILE *file, uint32_t core_mask);
int esp_riscv_trace_stream_write_epoch(FILE *file, uint8_t core_id, uint32_t seq, const uint8_t *data,
	uint32_t len);
int esp_riscv_trace_stream_write_terminal(FILE *file, uint32_t status, const struct esptrace_terminal_core *cores,
	unsigned int count);

#endif	/* OPENOCD_TARGET_ESP_RISCV_TRACE_FILE_H */
