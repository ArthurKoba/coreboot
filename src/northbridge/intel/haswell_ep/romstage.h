/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_ROMSTAGE_H
#define HSWEP_ROMSTAGE_H

#include "imc_smbus.h"
#include "memory_map.h"

/* IOSAV needs the programmed map before NORMAL. Only row diagnostics
 * need a fresh training session and the retained rank state. */
enum hswep_memory_target { HSWEP_NORMAL, HSWEP_ROWS, HSWEP_IOSAV };
enum hswep_map_phase { MAP_NONE, MAP_RESET_REQUIRED, MAP_READY, MAP_DONE, MAP_FAILED };

enum hswep_map_phase hswep_map_phase(void);
const struct hswep_memory_map *hswep_current_map(void);
const struct hswep_decoders *hswep_current_decoders(void);
void hswep_abort_memory(void);
void hswep_force_training(bool diagnostic);
void hswep_set_ddr_limit(const char *text);
bool hswep_start_memory(struct hswep_trace_plan *trace, enum hswep_memory_target target);
bool hswep_initialize_memory(struct hswep_trace_plan *trace, enum hswep_memory_target target);
bool hswep_resume_training(void);
bool hswep_begin_normal(void);
bool hswep_finish_normal(void);
bool hswep_finish_memory(void);
bool hswep_start_boot_memory(struct hswep_trace_plan *trace);
bool hswep_init_cbmem(void);
bool hswep_prepare_handoff(void);
void __noreturn hswep_run_postcar(void);
void __noreturn hswep_boot_from_dram(void);

#endif
