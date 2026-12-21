/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_POLICY_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_POLICY_H

#include "imc_smbus.h"
#include "sppr_fields.h"

enum hswep_sppr_plan_blocker {
	HSWEP_SPPR_PLAN_TOPOLOGY_UNKNOWN = 1u << 0,
	HSWEP_SPPR_PLAN_SPD_UNKNOWN = 1u << 1,
	HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED = 1u << 2,
	HSWEP_SPPR_PLAN_TARGET_INVALID = 1u << 3,
	HSWEP_SPPR_PLAN_DIE_UNVERIFIED = 1u << 4,
	HSWEP_SPPR_PLAN_ACT_UNVERIFIED = 1u << 5,
	HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED = 1u << 6,
};

struct hswep_sppr_request {
	struct hswep_sppr_dimm_row address;
	unsigned int device; /* Logical x4 group, not a physical DQ number. */
};

/*
 * Evidence is scoped to one target and one immutable inventory snapshot.
 * spd is an independent, complete copy bound to that evidence, not a
 * pointer to the mutable inventory. Do not retain evidence across a scan.
 * A true flag represents prior proof, not capability derived from SPD.
 */
struct hswep_sppr_evidence {
	const struct hswep_spd_inventory *inventory;
	const uint8_t *spd;
	size_t spd_size;
	struct hswep_sppr_request target;
	bool die_profile_verified;
	bool single_act_verified;
	bool ecc_dq_verified;
};

/*
 * Zero means the software may describe a plan, not that any command may
 * be sent. This neither checks spare-row state nor claims controller
 * ownership. No hardware access; consumes the existing board SPD mapping.
 */
unsigned int hswep_sppr_plan_blockers(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence);

#endif
