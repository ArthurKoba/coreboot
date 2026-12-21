/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_MRS_EVENT_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_MRS_EVENT_H

#include "sppr_iosav_fifo.h"
#include "sppr_lab.h"

/* A backend must obtain these fields from a qualified live controller route
 * under CLAIM; neither SPD nor a logical rank number provides physical CS.
 */
struct hswep_sppr_mrs_route {
	struct hswep_sppr_dimm_row rank;
	uint64_t training_epoch;
	uint8_t cs, cke6;
	bool dimm_mirrored, rdimm_side_b;
};

struct hswep_sppr_mrs_records {
	struct hswep_sppr_iosav_fifo side[2]; /* Side A first. */
	unsigned int count;
	enum hswep_sppr_dq_drive dq_drive;
	struct hswep_sppr_dq_beat dq_beat;
};

static inline bool hswep_sppr_mrs_event_valid(const struct hswep_sppr_event *e)
{
	if (!e->mrs_valid)
		return false;
	switch (e->step) {
	case SPPR_ENTER:
		return e->mrs.mr == 4 && (e->mrs.address & (1u << 5)) &&
			!(e->mrs.address & (1u << 13)) && e->dq_drive == SPPR_DQ_ALL_HIGH &&
			e->selection_beat.data == UINT64_MAX && e->selection_beat.ecc == UINT8_MAX;
	case SPPR_EXIT:
		return e->mrs.mr == 4 && !(e->mrs.address & ((1u << 5) | (1u << 13))) &&
			e->dq_drive == SPPR_DQ_NOT_SPECIFIED;
	case SPPR_GUARD_0: case SPPR_GUARD_1: case SPPR_GUARD_2: case SPPR_GUARD_3:
		return e->mrs.mr == 0 && e->dq_drive == SPPR_DQ_NOT_SPECIFIED;
	default:
		return false;
	}
}

static inline bool hswep_sppr_mrs_route_matches(const struct hswep_sppr_mrs_route *r,
	const struct hswep_sppr_dimm_row *target, uint64_t epoch)
{
	return epoch && r->training_epoch == epoch &&
		r->rank.channel == target->channel && r->rank.slot == target->slot &&
		r->rank.dimm_rank == target->dimm_rank;
}

static inline bool hswep_sppr_pack_mrs_event_side(const struct hswep_sppr_mrs_route *r,
	const struct hswep_sppr_event *e, bool side_b, struct hswep_sppr_iosav_fifo *out)
{
	const bool mirror = hswep_sppr_mrs_mirror_required(r->rank.dimm_rank, r->dimm_mirrored);

	return hswep_sppr_iosav_pack_mrs(r->cs, e->mrs.address, e->mrs.mr,
		mirror, side_b, r->cke6, out);
}

/* Only describe FIFO records. No MMIO or CA/DQ observation happens here.
 * Backend separately owns ordering/timing and realizes dq_drive on the wire.
 * A refused event never changes out.
 */
static inline bool hswep_sppr_pack_mrs_event(const struct hswep_sppr_mrs_route *r,
	const struct hswep_sppr_dimm_row *target, const struct hswep_sppr_event *e,
	struct hswep_sppr_mrs_records *out)
{
	struct hswep_sppr_mrs_records records = { 0 };

	if (!r || !target || !e || !out || !hswep_sppr_mrs_event_valid(e) ||
	    !hswep_sppr_mrs_route_matches(r, target, e->training_epoch) ||
	    !hswep_sppr_pack_mrs_event_side(r, e, false, &records.side[0]))
		return false;
	if (r->rdimm_side_b && !hswep_sppr_pack_mrs_event_side(r, e, true, &records.side[1]))
		return false;
	records.count = r->rdimm_side_b ? 2 : 1;
	records.dq_drive = e->dq_drive;
	records.dq_beat = e->selection_beat;
	*out = records;
	return true;
}

#endif
