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
	uint8_t xor_524;
};

/* Slot 0 repeats this beat eight times. The 0x524 value applies in ECC mode. */
bool hswep_sppr_encode_pattern(unsigned int width, uint32_t device_mask,
			       struct hswep_sppr_aux_words *out);

struct hswep_sppr_fields {
	struct hswep_sppr_dimm_row target;
	struct hswep_sppr_aux_words aux;
	/* RAS channel-relative words staged by the repair workload. */
	uint32_t ras_23c, ras_468, ras_24c, ras_478;
	uint16_t a13_a0;
	bool a14;
	bool a15;
	uint8_t dimm_rank_mask;
	bool rank_mirroring_reported;
};

/* Comparator status has one bit per nibble, even on x8 devices. */
uint32_t hswep_sppr_device_mask(uint32_t nibbles, unsigned int width, bool ecc);
bool hswep_sppr_supported_geometry(const struct dimm_attr_ddr4_st *dimm);
bool hswep_sppr_device_pattern(const struct dimm_attr_ddr4_st *dimm, unsigned int device,
			       struct hswep_sppr_aux_words *pattern);

/* Build logical fields for a trained DDR4 x4 or x8 rank.
 * No controller access, CA transformation, capability check or repair.
 * dimm_rank_mask is local to the DIMM, not a controller CS mask.
 * Output is unchanged on failure.
 */
bool hswep_sppr_build_fields(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_sppr_dimm_row *target, const struct hswep_sppr_aux_words *aux,
	struct hswep_sppr_fields *out);

#endif
