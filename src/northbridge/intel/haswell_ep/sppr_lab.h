/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_LAB_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_LAB_H

#include "sppr_policy.h"

#define HSWEP_SPPR_LAB_ARG_LEN 11

enum hswep_sppr_step {
	SPPR_CLAIM, SPPR_SNAPSHOT, SPPR_PREPARE, SPPR_ENTER, SPPR_WAIT_ENTRY,
	SPPR_GUARD_0, SPPR_WAIT_GUARD_0, SPPR_GUARD_1, SPPR_WAIT_GUARD_1,
	SPPR_GUARD_2, SPPR_WAIT_GUARD_2, SPPR_GUARD_3, SPPR_WAIT_GUARD_3,
	SPPR_ACT_ONE, SPPR_WAIT_RCD, SPPR_SELECT_WR, SPPR_WAIT_WR, SPPR_PRE,
	SPPR_WAIT_PRE, SPPR_EXIT, SPPR_WAIT_EXIT, SPPR_RESTORE, SPPR_RELEASE,
	SPPR_RECOVER_IDLE, SPPR_STEP_COUNT,
};

enum hswep_sppr_step_result {
	SPPR_STEP_CONFIRMED, SPPR_STEP_REFUSED_UNCHANGED, SPPR_STEP_TIMEOUT,
};

enum hswep_sppr_lab_outcome {
	SPPR_LAB_BLOCKED, SPPR_LAB_REFUSED_UNCHANGED, SPPR_LAB_SEQUENCE_CONFIRMED,
	SPPR_LAB_FAILED_RESTORED, SPPR_LAB_HELD,
};

/* Commands can be confirmed without confirming physical row remapping. */
enum hswep_sppr_selection {
	SPPR_SELECT_NOT_ISSUED,
	SPPR_SELECT_POSSIBLY_ISSUED,
	SPPR_SELECT_CONFIRMED,
};

enum hswep_sppr_mr_profile {
	SPPR_MR_PROFILE_UNKNOWN,
	SPPR_MR_PROFILE_MICRON_8GB_REV_T,
};

struct hswep_sppr_mrs {
	uint8_t mr;
	uint32_t address; /* Logical DRAM address, not a controller FIFO word. */
};

struct hswep_sppr_mr_snapshot {
	enum hswep_sppr_mr_profile profile;
	struct hswep_sppr_dimm_row rank; /* Only channel, slot and dimm_rank are used. */
	uint64_t training_epoch;
	uint32_t normal_mr4;
};

struct hswep_sppr_lab_timing {
	uint32_t tck_ps;	/* Qualified operating clock, not the SPD minimum. */
	uint16_t trcd_ck, wl_ck, twr_ck;
	uint32_t deadline_us;	/* Qualified total transaction budget, including cleanup. */
};

enum hswep_sppr_dq_drive {
	SPPR_DQ_NOT_SPECIFIED,
	SPPR_DQ_ALL_HIGH,
	SPPR_DQ_SELECTED_LOW,
};

struct hswep_sppr_event {
	enum hswep_sppr_step step;
	uint32_t wait_ck;
	uint32_t deadline_us;
	uint64_t training_epoch;
	bool mrs_valid;
	struct hswep_sppr_mrs mrs;
	/* On SNAPSHOT only: fresh caller-owned output, valid during this call. */
	struct hswep_sppr_mr_snapshot *snapshot_out;
	enum hswep_sppr_dq_drive dq_drive;
	struct hswep_sppr_dq_beat selection_beat; /* Valid when dq_drive is not NOT_SPECIFIED. */
};

struct hswep_sppr_lab_report {
	struct hswep_sppr_fields fields; /* dimm_rank_mask is zero without a valid target. */
	uint32_t planned, attempted, confirmed;
	unsigned int admission_blockers;
	bool transport_unavailable, timing_unqualified, mr_snapshot_unqualified;
	enum hswep_sppr_dq_status dq_status;
	enum hswep_sppr_lab_outcome outcome;
	enum hswep_sppr_step failed_step, cleanup_failed_step;
	enum hswep_sppr_step_result failure, cleanup_failure;
};

/*
 * No native backend implements this contract. The lab UART never supplies one.
 * A qualified backend would need to track a single monotonic deadline from
 * CLAIM (reserve time for cleanup), an exclusive controller and an expendable
 * target rank. An untrustworthy/unknown outcome is TIMEOUT, not REFUSED.
 *
 * CLAIM/SNAPSHOT do not change DRAM state. PREPARE consumes the snapshot, qualifies the
 * selected rank, establishes idle/precharged banks, DBI/CRC disabled and bounded
 * refresh ownership. No REF while sPPR is entered. ENTER/EXIT preserve the
 * proven MR4 baseline; ENTER requires all-high DQ. GUARD owns the uninterrupted
 * ordered MR0 writes with legal wait gaps, not injected DRAM commands. ACT_ONE and
 * SELECT_WR must independently prove address and all ECC/DQ at the device.
 * RECOVER_IDLE must prove normal command state without blindly reissuing
 * a command. RESTORE returns the entire saved controller/refresh state.
 * RELEASE must not run after an unconfirmed restore.
 */
struct hswep_sppr_transport {
	void *ctx;
	/* Backend owns the real training epoch and direct on-wire coverage.
	 * Reconfirm both under ownership before issuing any DRAM command. */
	const struct hswep_sppr_dq_map *dq_map;
	uint64_t training_epoch;
	struct hswep_sppr_dq_beat covered;
	enum hswep_sppr_step_result (*perform)(void *ctx,
		const struct hswep_sppr_request *request, const struct hswep_sppr_event *event);
};

/* Only for a DRAM die independently qualified against the named profile.
 * The baseline is the current per-rank logical MR4, not a reconstructed
 * default. The result is not remapped for DIMM side, parity or controller. */
bool hswep_sppr_guard_key(enum hswep_sppr_step step, uint32_t *address);
bool hswep_sppr_lab_mrs(enum hswep_sppr_mr_profile profile, uint32_t normal_mr4,
	enum hswep_sppr_step step, struct hswep_sppr_mrs *out);
bool hswep_sppr_lab_parse(const char *args, size_t count, struct hswep_sppr_request *out);
const char *hswep_sppr_step_name(enum hswep_sppr_step step);
const char *hswep_sppr_lab_outcome_name(enum hswep_sppr_lab_outcome outcome);
enum hswep_sppr_selection hswep_sppr_lab_selection(const struct hswep_sppr_lab_report *report);
bool hswep_sppr_lab_allows_boot(const struct hswep_sppr_lab_report *report);
enum hswep_sppr_dry_case {
	SPPR_DRY_OK,
	SPPR_DRY_SELECT_TIMEOUT,
	SPPR_DRY_RESTORE_TIMEOUT,
};

/* No live inventory, MMIO or caller callback. out is software evidence only. */
bool hswep_sppr_lab_simulate(const char *args, size_t count, enum hswep_sppr_dry_case scenario,
	struct hswep_sppr_lab_report *out);

struct hswep_sppr_lab_report hswep_sppr_lab_run(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence,
	const struct hswep_sppr_lab_timing *timing, const struct hswep_sppr_transport *transport);

#endif
