/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_EARLY_DIAG_H
#define HSWEP_EARLY_DIAG_H

#include <stdbool.h>
#include <stdint.h>
#include "ecc.h"
#include "imc_snapshot.h"

enum hswep_early_diag_stage {
	HSWEP_DIAG_MEMORY,
	HSWEP_DIAG_ECC,
	HSWEP_DIAG_CBMEM,
	HSWEP_DIAG_HANDOFF,
	HSWEP_DIAG_FAILED,
	HSWEP_DIAG_ROWS,
};

enum hswep_early_diag_command {
	HSWEP_DIAG_INVALID,
	HSWEP_DIAG_TRAINING_PLAN,
	HSWEP_DIAG_HELP,
	HSWEP_DIAG_PING,
	HSWEP_DIAG_RESET,
	HSWEP_DIAG_IDENTITY,
	HSWEP_DIAG_STATUS,
	HSWEP_DIAG_STEP,
	HSWEP_DIAG_CONTINUE,
	HSWEP_DIAG_BOOT_ECC,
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
	HSWEP_DIAG_SPPR_DRY,
	HSWEP_DIAG_SPD_CACHED,
	HSWEP_DIAG_SPD_FRAME,
	HSWEP_DIAG_RAW,
	HSWEP_DIAG_RAW_STATUS,
	HSWEP_DIAG_MEMTEST,
	HSWEP_DIAG_MEMTEST_FULL,
	HSWEP_DIAG_MT,
	HSWEP_DIAG_DDR_LIMIT,
	HSWEP_DIAG_ECC_TEST,
	HSWEP_DIAG_ECC_PATTERN,
	HSWEP_DIAG_ECC_CPU,
	HSWEP_DIAG_ECC_REVERSE,
	HSWEP_DIAG_ECC_HOLD,
	HSWEP_DIAG_ECC_RANKS,
	HSWEP_DIAG_ROW_MODE,
	HSWEP_DIAG_ISOLATE,
	HSWEP_DIAG_DQS,
	HSWEP_DIAG_ROW_TEST,
	HSWEP_DIAG_ROW_SCAN,
	HSWEP_DIAG_DQ_LOOP,
	HSWEP_DIAG_DQ_SET,
	HSWEP_DIAG_DQ_KEEP,
	HSWEP_DIAG_DQ_STOP,
	HSWEP_DIAG_DQ_TRACE,
	HSWEP_DIAG_SPPR_A5,
	HSWEP_DIAG_SOFT_PPR,
	HSWEP_DIAG_CPU,
	HSWEP_DIAG_CPU_STOCK,
	HSWEP_DIAG_CPU_TURBO,
	HSWEP_DIAG_CPU_PLUS_ONE,
	HSWEP_DIAG_FAN,
	HSWEP_DIAG_FAN_AUTO,
	HSWEP_DIAG_FAN_FULL,
};

struct hswep_raw_diag_request;
bool hswep_early_diag_raw_request(const char *text, struct hswep_raw_diag_request *request);

struct hswep_trace_plan *mainboard_trace_prepare(void);
void hswep_debug_map(char command);
void mainboard_early_diag(struct hswep_trace_plan *trace, uintptr_t base);
void mainboard_early_diag_sppr_preview(const char *args, unsigned int length);
enum hswep_early_diag_stage hswep_early_diag_current(void);
void hswep_early_diag_memtest(bool full);
struct hswep_ddr_limit {
	uint16_t mts;
	uint8_t wtr_s, wtr_l;
};
struct ddr4_cycle_minima;
bool hswep_apply_wtr_floors(const struct hswep_ddr_limit *limit, struct ddr4_cycle_minima *t);
bool hswep_parse_ddr_limit(const char *text, struct hswep_ddr_limit *limit);
void hswep_early_diag_ecc_test(enum hswep_ecc_mode mode);
bool hswep_test_ecc_scrub(enum hswep_ecc_mode mode);
unsigned int hswep_diag_channel_mask(void);
void hswep_early_diag_isolate(struct hswep_trace_plan *trace, unsigned int ch);
void hswep_early_diag_rows(struct hswep_trace_plan *trace);
void hswep_early_diag_row_status(void);
bool hswep_dq_parse(const char *text, uint32_t *target);
struct hswep_dq_request {
	unsigned int channel, hz, duty;
	uint32_t masks[2];
};
bool hswep_dq_parse_set(const char *text, struct hswep_dq_request *request);
void hswep_early_diag_dq_keep(void);
void hswep_early_diag_dq_status(void);
bool hswep_early_diag_dq_poll(void);
bool hswep_early_diag_dq_command(enum hswep_early_diag_command command, const char *text);
void hswep_early_diag_row(const char *args, enum hswep_early_diag_command command);
void hswep_early_diag_step(struct hswep_trace_plan *trace, bool single_step);
bool hswep_early_diag_spd_cached(unsigned int ch, unsigned int slot);
bool hswep_early_diag_boot(void);

#define HSWEP_DIAG_PLAN_PREFIX "!DRS:"
#define HSWEP_DIAG_LINE_SIZE (sizeof(HSWEP_DIAG_PLAN_PREFIX "a") + HSWEP_TRACE_PLAN_MAX_LEN)
#define HSWEP_DIAG_SPD_PREFIX "spd "
#define HSWEP_DIAG_SPPR_DRY_PREFIX "sppr-dry "
#define HSWEP_DIAG_UDR_MASK 1u

struct hswep_early_diag_line {
	char data[HSWEP_DIAG_LINE_SIZE];
	unsigned int length;
	bool invalid;
};

bool hswep_early_diag_cached_spd_request(const char *text, unsigned int *ch, unsigned int *slot);
bool hswep_early_diag_dry_request(const char *text, unsigned int *scenario);
bool hswep_early_diag_line_byte(struct hswep_early_diag_line *line, unsigned char byte,
			      enum hswep_early_diag_command *command);
bool hswep_ecc_test_supported(const struct hswep_memory_map *map, enum hswep_ecc_mode mode);
enum hswep_early_diag_stage hswep_early_diag_next(enum hswep_early_diag_stage stage,
						bool completed);
bool hswep_early_diag_can_handoff(enum hswep_early_diag_stage stage,
				 bool map_done, bool cbmem_ready);
bool hswep_early_diag_sppr_in_window(enum hswep_early_diag_stage stage,
				    bool map_ready, bool cbmem_ready);
bool hswep_early_diag_sppr_window_open(void);
const char *hswep_early_diag_stage_name(enum hswep_early_diag_stage stage);
uint8_t hswep_early_diag_udr(uint8_t current, bool marked);

#endif
