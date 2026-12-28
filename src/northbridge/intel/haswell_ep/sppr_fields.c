/* SPDX-License-Identifier: GPL-2.0-only */

#include "sppr_fields.h"

/* AAX99018 UncoreInitPeim FFE32825, FFE6A262. Data groups drive
 * selected bits low. AUX 524 folds group zero's byte with the ECC
 * groups by XOR, so equal selections in both bytes cancel.
 */
bool hswep_sppr_encode_pattern(unsigned int width, uint32_t device_mask,
			       struct hswep_sppr_aux_words *out)
{
	if (!out || (width != 4 && width != 8) || (device_mask >> (72 / width)))
		return false;

	uint32_t data[2] = { UINT32_MAX, UINT32_MAX };
	uint8_t aux = 0;

	for (unsigned int group = 0; device_mask; group++, device_mask >>= 1) {
		if (!(device_mask & 1))
			continue;

		unsigned int bit = group * width;
		uint32_t selected = ((1u << width) - 1) << (bit % 32);

		if (bit < 64)
			data[bit / 32] &= ~selected;
		if (bit < 8 || bit >= 64)
			aux ^= selected;
	}
	*out = (struct hswep_sppr_aux_words) {
		.word_550 = data[0], .word_554 = data[1], .xor_524 = aux,
	};
	return true;
}

uint32_t hswep_sppr_device_mask(uint32_t nibbles, unsigned int width, bool ecc)
{
	uint32_t devices = 0;

	if (width != 4 && width != 8)
		return 0;
	for (unsigned int i = 0; i < (ecc ? 18 : 16); i++)
		if (nibbles & (1u << i))
			devices |= 1u << (i * 4 / width);
	return devices;
}

bool hswep_sppr_device_pattern(const struct dimm_attr_ddr4_st *dimm, unsigned int device,
			       struct hswep_sppr_aux_words *pattern)
{
	if (!dimm || dimm->sdram_width > 1)
		return false;
	const unsigned int width = 4u << dimm->sdram_width;

	if (device >= (dimm->ecc_extension ? 72 : 64) / width ||
	    !hswep_sppr_encode_pattern(width, 1u << device, pattern))
		return false;
	if (!dimm->ecc_extension)
		pattern->xor_524 = 0;
	return true;
}

static bool supported_geometry(const struct hswep_dimm_slot *slot)
{
	if (slot->state != HSWEP_SLOT_POPULATED || !slot->dimm)
		return false;

	const struct dimm_attr_ddr4_st *dimm = slot->dimm;

	const bool registered = dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM && dimm->rcd.valid;
	const bool unbuffered = dimm->dimm_type == SPD_DDR4_DIMM_TYPE_UDIMM && !dimm->rcd.valid;

	return dimm->dram_type == SPD_MEMORY_TYPE_DDR4_SDRAM && (registered || unbuffered) &&
		dimm->monolithic && dimm->symmetric_ranks && dimm->sdram_width <= 1 &&
		dimm->ranks >= 1 && dimm->ranks <= 2 &&
		dimm->row_bits >= 14 && dimm->row_bits <= 16 &&
		dimm->column_bits == 10 && dimm->bank_group_bits == 2 &&
		dimm->bank_address_bits == 2;
}

static bool valid_target(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_sppr_dimm_row *target)
{
	if (target->channel >= HSWEP_CHANNELS || target->slot >= HSWEP_SLOTS_PER_CHANNEL)
		return false;

	const struct hswep_dimm_slot *slot = &slots[target->channel][target->slot];

	return supported_geometry(slot) && target->dimm_rank < slot->dimm->ranks &&
		target->bank_group < 4 && target->bank < 4 && target->row < (1u << slot->dimm->row_bits);
}

bool hswep_sppr_build_fields(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_sppr_dimm_row *target, const struct hswep_sppr_aux_words *aux,
	struct hswep_sppr_fields *out)
{
	if (!slots || !target || !aux || !out || !valid_target(slots, target))
		return false;

	/* FFE34F0D -> FFE34452 -> FFE31216. The decoded row goes to 468.
	 * 478 is a fixed sequence bound, even for rows with A15 set.
	 * Pack the logical DDR4 bank as BG[1:0], BA[1:0] before mirroring.
	 */
	*out = (struct hswep_sppr_fields) {
		.target = *target,
		.aux = *aux,
		.ras_23c = (target->bank_group << 26) | (target->bank << 24),
		.ras_468 = target->row,
		.ras_24c = 0x0f0003f8,
		.ras_478 = 0x7fff,
		.a13_a0 = target->row & 0x3fff,
		.a14 = (target->row >> 14) & 1,
		.a15 = (target->row >> 15) & 1,
		.dimm_rank_mask = 1u << target->dimm_rank,
		.rcd_mirroring_reported = slots[target->channel][target->slot].dimm->rcd.mirrored,
	};
	return true;
}
