/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_FIELDS_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_FIELDS_H

#include "raminit.h"

/* DIMM coordinates already decoded by the caller, never a CPU address. */
struct hswep_sppr_dimm_row {
	unsigned int channel;
	unsigned int slot;
	unsigned int dimm_rank;
	unsigned int bank_group;
	unsigned int bank;
	uint32_t row;
};

/* Separate IOSAV software words. Not a mapping to physical DQ or ECC lanes. */
struct hswep_sppr_aux_words {
	uint32_t word_550;
	uint32_t word_554;
};

struct hswep_sppr_fields {
	struct hswep_sppr_dimm_row target;
	struct hswep_sppr_aux_words aux;
	uint16_t ras_start;
	uint16_t ras_end;
	uint16_t a13_a0;
	bool a14;
	bool a15;
	uint8_t dimm_rank_mask;
	bool rcd_mirroring_reported;
};

/* Build logical fields for the 16-bit row x4 DDR4 RDIMM profile only.
 * No controller access, CA transformation, capability check or repair.
 * dimm_rank_mask is local to the DIMM, not a controller CS mask.
 * Output is unchanged on failure.
 */
bool hswep_sppr_build_fields(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_sppr_dimm_row *target, const struct hswep_sppr_aux_words *aux,
	struct hswep_sppr_fields *out);

#endif
