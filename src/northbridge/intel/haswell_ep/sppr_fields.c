/* SPDX-License-Identifier: GPL-2.0-only */

#include "sppr_fields.h"

static bool supported_geometry(const struct hswep_dimm_slot *slot)
{
	if (slot->state != HSWEP_SLOT_POPULATED || !slot->dimm)
		return false;

	const struct dimm_attr_ddr4_st *dimm = slot->dimm;

	/* SPD SDRAM device width code 0 is x4; it is not the bus width. */
	return dimm->dram_type == SPD_MEMORY_TYPE_DDR4_SDRAM &&
		dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM && dimm->rcd.valid &&
		dimm->monolithic && dimm->symmetric_ranks && dimm->sdram_width == 0 &&
		dimm->ranks >= 1 && dimm->ranks <= 2 && dimm->row_bits == 16 &&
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
		target->bank_group < 4 && target->bank < 4 && target->row <= UINT16_MAX;
}

bool hswep_sppr_build_fields(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_sppr_dimm_row *target, const struct hswep_sppr_aux_words *aux,
	struct hswep_sppr_fields *out)
{
	if (!slots || !target || !aux || !out || !valid_target(slots, target))
		return false;

	/* Preserve the full logical row independently of MRS encoding.
	 * Equal bounds do not specify the count of ACTs issued by IOSAV. */
	*out = (struct hswep_sppr_fields) {
		.target = *target,
		.aux = *aux,
		.ras_start = target->row,
		.ras_end = target->row,
		.a13_a0 = target->row & 0x3fff,
		.a14 = (target->row >> 14) & 1,
		.a15 = (target->row >> 15) & 1,
		.dimm_rank_mask = 1u << target->dimm_rank,
		.rcd_mirroring_reported = slots[target->channel][target->slot].dimm->rcd.mirrored,
	};
	return true;
}
