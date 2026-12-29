/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef HSWEP_DIAGNOSTIC_HOOKS_H
#define HSWEP_DIAGNOSTIC_HOOKS_H

#include "../romstage.h"

struct hswep_ecc_snapshot {
	uint32_t counts[HSWEP_CHANNELS], tags[HSWEP_CHANNELS];
};

void hswep_diag_ecc_snapshot(struct hswep_ecc_snapshot *snapshot);
struct hswep_ecc_delta {
	unsigned int count;
	bool changed, unavailable, overflow, prior_overflow;
};

struct hswep_ecc_delta hswep_diag_ecc_delta(const struct hswep_ecc_snapshot *before,
					    const struct hswep_ecc_snapshot *after, bool report);
bool hswep_diag_ecc_result(const struct hswep_ecc_snapshot *before);

bool hswep_diag_save_rows(const struct hswep_rcven_config *training, const uint32_t mrs[HSWEP_CHANNELS][7]);
const struct hswep_spd_endpoint *hswep_diag_slot(unsigned int ch, unsigned int slot,
						unsigned int *segment, unsigned int *address);

void hswep_diag_draft(const struct hswep_memory_caps *caps, const struct hswep_imc_geometry *plan);
void hswep_diag_ddr_plan(unsigned int bus, uint32_t capid4, uint32_t capid5,
			 const struct hswep_imc_geometry *plan, const uint32_t mr[7]);
void hswep_diag_ddr_trained(volatile void *pcu, const struct hswep_memory_caps *caps,
			    uint32_t uncore, bool rdimm);

#endif
