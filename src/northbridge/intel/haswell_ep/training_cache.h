/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_TRAINING_CACHE_H
#define HSWEP_TRAINING_CACHE_H

#include "imc_smbus.h"

bool hswep_prepare_training_cache(
	const struct hswep_dimm_slot slots[][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_spd_inventory *inventory, const struct hswep_memory_caps *caps,
	uint32_t cpu, uint32_t capid4, uint32_t mask, const uint32_t mr[HSWEP_CHANNELS][7]);

enum hswep_cache_status { CACHE_MISS, CACHE_RESTORED, CACHE_FAILED };
enum hswep_cache_status hswep_restore_training(const struct hswep_rcven_config *cfg);
void hswep_capture_training(const struct hswep_rcven_config *cfg);
void hswep_stash_training(void);

#endif
