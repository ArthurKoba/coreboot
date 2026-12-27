/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_ROMSTAGE_H
#define HSWEP_ROMSTAGE_H

#include "imc_smbus.h"
#include "memory_map.h"

/* The IMC owns the live map. Only a completed NORMAL handoff permits ECC. */
enum hswep_map_phase { MAP_NONE, MAP_RESET_REQUIRED, MAP_READY, MAP_DONE, MAP_FAILED };

enum hswep_map_phase hswep_map_phase(void);
const struct hswep_memory_map *hswep_current_map(void);
const struct hswep_decoders *hswep_current_decoders(void);
void hswep_abort_memory(void);
bool hswep_start_memory(struct hswep_trace_plan *trace);
bool hswep_initialize_memory(struct hswep_trace_plan *trace);
bool hswep_finish_memory(void);
bool hswep_boot_ecc(bool checked);
bool hswep_init_cbmem(void);
bool hswep_prepare_handoff(void);
void __noreturn hswep_run_postcar(void);
void hswep_boot_from_dram(bool checked);

#endif
