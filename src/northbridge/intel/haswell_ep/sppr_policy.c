/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <string.h>
#include "sppr_policy.h"

#define X4_GROUPS_PER_ECC_RANK 18

static const struct hswep_spd_endpoint *find_endpoint(
	const struct hswep_spd_inventory *inv, const struct dimm_attr_ddr4_st *dimm)
{
	for (unsigned int seg = 0; seg < ARRAY_SIZE(inv->endpoint); seg++)
		for (unsigned int sa = 0; sa < ARRAY_SIZE(inv->endpoint[seg]); sa++)
			if (&inv->endpoint[seg][sa].dimm == dimm)
				return &inv->endpoint[seg][sa];
	return NULL;
}

static bool fits(unsigned int value, unsigned int bits)
{
	return bits < 32 && value < (1u << bits);
}

static bool target_fits(const struct hswep_sppr_dimm_row *target,
	const struct hswep_spd_endpoint *ep)
{
	const struct dimm_attr_ddr4_st *dimm = &ep->dimm;

	return target->dimm_rank < dimm->ranks && target->dimm_rank < 8 &&
		(ep->geometry.rank_mask & (1u << target->dimm_rank)) &&
		fits(target->bank_group, dimm->bank_group_bits) &&
		fits(target->bank, dimm->bank_address_bits) &&
		fits(target->row, dimm->row_bits);
}

static bool same_request(const struct hswep_sppr_request *a, const struct hswep_sppr_request *b)
{
	return a->device == b->device && a->address.channel == b->address.channel &&
		a->address.slot == b->address.slot && a->address.dimm_rank == b->address.dimm_rank &&
		a->address.bank_group == b->address.bank_group && a->address.bank == b->address.bank &&
		a->address.row == b->address.row;
}

static unsigned int evidence_blockers(const struct hswep_spd_inventory *inv,
	const struct hswep_spd_endpoint *ep, const struct hswep_sppr_request *request,
	const struct hswep_sppr_evidence *evidence)
{
	if (!evidence || evidence->inventory != inv || !evidence->spd ||
	    evidence->spd == ep->raw || evidence->spd_size != sizeof(ep->raw) ||
	    !same_request(request, &evidence->target) ||
	    memcmp(evidence->spd, ep->raw, sizeof(ep->raw)))
		return HSWEP_SPPR_PLAN_DIE_UNVERIFIED | HSWEP_SPPR_PLAN_ACT_UNVERIFIED |
			HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED;

	unsigned int blockers = 0;

	if (!evidence->die_profile_verified)
		blockers |= HSWEP_SPPR_PLAN_DIE_UNVERIFIED;
	if (!evidence->single_act_verified)
		blockers |= HSWEP_SPPR_PLAN_ACT_UNVERIFIED;
	if (!evidence->ecc_dq_verified)
		blockers |= HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED;
	return blockers;
}

static unsigned int check_dimm(const struct hswep_spd_endpoint *ep)
{
	if (!ep || ep->result != HSWEP_SMBUS_OK || !ep->valid ||
	    ep->decode_status != SPD_STATUS_OK)
		return HSWEP_SPPR_PLAN_SPD_UNKNOWN;

	switch (spd_ddr4_ppr_capability(ep->raw, sizeof(ep->raw))) {
	case SPD_DDR4_PPR_UNKNOWN:
	default:
		return HSWEP_SPPR_PLAN_SPD_UNKNOWN;
	case SPD_DDR4_PPR_NOT_ADVERTISED:
	case SPD_DDR4_PPR_ADVERTISED_HARD_ONLY:
		return HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED;
	case SPD_DDR4_PPR_ADVERTISED_SOFT:
		break;
	}

	if (!ep->geometry_valid || ep->dimm.bus_width != 11 || !ep->dimm.ecc_extension)
		return HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED;
	return 0;
}

unsigned int hswep_sppr_plan_blockers(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence)
{
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	struct hswep_sppr_fields unused_fields;
	const struct hswep_sppr_aux_words unused_pattern = { 0 };

	if (!request || request->address.channel >= HSWEP_CHANNELS ||
	    request->address.slot >= HSWEP_SLOTS_PER_CHANNEL ||
	    request->device >= X4_GROUPS_PER_ECC_RANK)
		return HSWEP_SPPR_PLAN_TARGET_INVALID;
	if (!inventory || !mainboard_get_dimm_slots(inventory, slots))
		return HSWEP_SPPR_PLAN_TOPOLOGY_UNKNOWN;

	const struct hswep_dimm_slot *slot = &slots[request->address.channel][request->address.slot];

	if (slot->state == HSWEP_SLOT_EMPTY || slot->state == HSWEP_SLOT_UNROUTED)
		return HSWEP_SPPR_PLAN_TARGET_INVALID;
	if (slot->state != HSWEP_SLOT_POPULATED || !slot->dimm)
		return HSWEP_SPPR_PLAN_TOPOLOGY_UNKNOWN;

	const struct hswep_spd_endpoint *ep = find_endpoint(inventory, slot->dimm);
	unsigned int blockers = check_dimm(ep);

	if (blockers)
		return blockers;
	if (!target_fits(&request->address, ep))
		return HSWEP_SPPR_PLAN_TARGET_INVALID;
	if (!hswep_sppr_build_fields(slots, &request->address, &unused_pattern, &unused_fields))
		return HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED;
	return evidence_blockers(inventory, ep, request, evidence);
}
