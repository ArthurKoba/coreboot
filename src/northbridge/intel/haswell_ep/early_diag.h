/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_EARLY_DIAG_H
#define HSWEP_EARLY_DIAG_H

#include <stdbool.h>
#include <stdint.h>

enum hswep_early_diag_stage {
	HSWEP_DIAG_MEMORY,
	HSWEP_DIAG_ECC,
	HSWEP_DIAG_CBMEM,
	HSWEP_DIAG_HANDOFF,
	HSWEP_DIAG_FAILED,
};

enum hswep_early_diag_command {
	HSWEP_DIAG_INVALID,
	HSWEP_DIAG_HELP,
	HSWEP_DIAG_STATUS,
	HSWEP_DIAG_STEP,
	HSWEP_DIAG_CONTINUE,
	HSWEP_DIAG_TRACE,
	HSWEP_DIAG_TRACE_ON,
	HSWEP_DIAG_TRACE_OFF,
	HSWEP_DIAG_UDR,
	HSWEP_DIAG_MARK_ON,
	HSWEP_DIAG_MARK_OFF,
	HSWEP_DIAG_PCU,
	HSWEP_DIAG_IMC,
	HSWEP_DIAG_DDR_PLAN,
	HSWEP_DIAG_DDR_TRACE_ON,
	HSWEP_DIAG_DDR_TRACE_OFF,
	HSWEP_DIAG_SPPR_PLAN,
};

struct hswep_trace_plan;

bool mainboard_early_diag_requested(void);
void mainboard_early_diag(struct hswep_trace_plan *trace);
void mainboard_early_diag_sppr_preview(const char *args, unsigned int length);
enum hswep_early_diag_stage hswep_early_diag_current(void);
void hswep_early_diag_step(struct hswep_trace_plan *trace);
bool hswep_early_diag_boot(void);

#define HSWEP_DIAG_LINE_SIZE 24
#define HSWEP_DIAG_UDR_MASK 1u

struct hswep_early_diag_line {
	char data[HSWEP_DIAG_LINE_SIZE];
	unsigned int length;
	bool invalid;
};

bool hswep_early_diag_entry_suffix(const char *text, unsigned int length);
bool hswep_early_diag_line_byte(struct hswep_early_diag_line *line, unsigned char byte,
			      enum hswep_early_diag_command *command);
enum hswep_early_diag_stage hswep_early_diag_next(enum hswep_early_diag_stage stage,
						bool completed);
bool hswep_early_diag_can_handoff(enum hswep_early_diag_stage stage,
				 bool map_done, bool cbmem_ready);
bool hswep_early_diag_sppr_in_window(enum hswep_early_diag_stage stage,
				    bool map_done, bool cbmem_ready);
bool hswep_early_diag_sppr_window_open(void);
const char *hswep_early_diag_stage_name(enum hswep_early_diag_stage stage);
uint8_t hswep_early_diag_udr(uint8_t current, bool marked);

#endif
