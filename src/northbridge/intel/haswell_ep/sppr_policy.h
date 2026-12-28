/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_POLICY_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_POLICY_H

#include "imc_smbus.h"
#include "sppr_fields.h"

const struct hswep_spd_endpoint *hswep_sppr_endpoint(
	const struct hswep_spd_inventory *inv, const struct dimm_attr_ddr4_st *dimm);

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
	unsigned int device; /* Logical device group, not a physical DQ number. */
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
/* Valid targets also yield the IOSAV preview when physical evidence is missing. */
unsigned int hswep_sppr_plan_fields(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence,
	struct hswep_sppr_fields *fields);
unsigned int hswep_sppr_plan_blockers(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence);

#define HSWEP_SPPR_X4_GROUPS 18
#define HSWEP_SPPR_DQ_PER_GROUP 4

/* Verified transport pin order for one trained DIMM rank, not SPD order.
 * Pin indices 0..63 address the backend data bitmap; 64..71 its ECC byte.
 * The caller must pass the live training epoch and discard this map on
 * retraining, topology change, or reset. No current backend supplies it.
 */
struct hswep_sppr_dq_map {
	uint64_t training_epoch;
	struct hswep_sppr_dimm_row rank; /* Only channel, slot and dimm_rank are used. */
	uint8_t pin[HSWEP_SPPR_X4_GROUPS][HSWEP_SPPR_DQ_PER_GROUP];
};

struct hswep_sppr_dq_beat {
	uint64_t data;
	uint8_t ecc;
};

enum hswep_sppr_dq_status {
	HSWEP_SPPR_DQ_OK,
	HSWEP_SPPR_DQ_NO_PROOF,
	HSWEP_SPPR_DQ_BAD_MAP,
	HSWEP_SPPR_DQ_PARTIAL_BACKEND,
};

/* Pattern for each of the 8 sPPR WRITE beats: selected device low, all else high.
 * covered names independently controllable on-wire pins after controller data
 * transformations; ordinary ECC generation is not direct control.
 * This only composes a pattern; ACT and command execution are separate gates.
 * The output stays unchanged on any error.
 */
enum hswep_sppr_dq_status hswep_sppr_select_dq(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence,
	const struct hswep_sppr_dq_map *map, uint64_t live_training_epoch,
	struct hswep_sppr_dq_beat covered, struct hswep_sppr_dq_beat *out);

#endif
