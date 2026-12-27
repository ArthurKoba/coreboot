/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include "sppr_lab.h"

/* JESD79-4C 3.4.1 and 4.33.1: tMOD, four MR0 guards, ACT/tRCD,
 * WR qualification (WL + 4nCK + tWR), PRE and recognition, soft exit/tMOD.
 * Logical Micron Rev. T MRS values are not IOSAV MMIO encodings.
 */
#define SPPR_TMOD_PS 15000u
#define SPPR_TMOD_CK 24u
#define SPPR_RECOGNITION_PS 20000u
#define SPPR_SELECT_CK 4u
_Static_assert(SPPR_STEP_COUNT < 32, "sPPR report uses a 32 bit step bitmap");

#define SPPR_MR4_SOFT (1u << 5)
#define SPPR_MR4_HARD (1u << 13)
#define SPPR_LOGICAL_ADDRESS_MASK ((1u << 18) - 1)

/* Micron 8Gb DDR4 Rev. T, Table 44, includes A6:0 vendor-specific values. */
bool hswep_sppr_guard_key(enum hswep_sppr_step step, uint32_t *address)
{
	switch (step) {
	case SPPR_GUARD_0: *address = 0xcff; return true;
	case SPPR_GUARD_1: *address = 0x7ff; return true;
	case SPPR_GUARD_2: *address = 0xbff; return true;
	case SPPR_GUARD_3: *address = 0x3ff; return true;
	default: return false;
	}
}

bool hswep_sppr_lab_mrs(enum hswep_sppr_mr_profile profile, uint32_t normal_mr4,
	enum hswep_sppr_step step, struct hswep_sppr_mrs *out)
{
	struct hswep_sppr_mrs mrs = { 0 };

	if (!out || profile != SPPR_MR_PROFILE_MICRON_8GB_REV_T ||
	    (normal_mr4 & (~SPPR_LOGICAL_ADDRESS_MASK | SPPR_MR4_SOFT | SPPR_MR4_HARD)))
		return false;
	if (step == SPPR_ENTER || step == SPPR_EXIT) {
		mrs.mr = 4;
		mrs.address = normal_mr4 | (step == SPPR_ENTER ? SPPR_MR4_SOFT : 0);
	} else if (!hswep_sppr_guard_key(step, &mrs.address)) {
		return false;
	}
	*out = mrs;
	return true;
}

static int hex_nibble(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	return -1;
}

bool hswep_sppr_lab_parse(const char *args, size_t count, struct hswep_sppr_request *out)
{
	unsigned int v[HSWEP_SPPR_LAB_ARG_LEN];

	if (!args || !out || count != ARRAY_SIZE(v))
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(v); i++) {
		const int nibble = hex_nibble(args[i]);

		if (nibble < 0)
			return false;
		v[i] = nibble;
	}
	*out = (struct hswep_sppr_request) {
		.address = { .channel = v[0], .slot = v[1], .dimm_rank = v[2],
			     .bank_group = v[3], .bank = v[4],
			     .row = (v[5] << 12) | (v[6] << 8) | (v[7] << 4) | v[8] },
		.device = (v[9] << 4) | v[10],
	};
	return true;
}

const char *hswep_sppr_step_name(enum hswep_sppr_step step)
{
	static const char *const names[SPPR_STEP_COUNT] = {
		[SPPR_CLAIM] = "claim", [SPPR_SNAPSHOT] = "snapshot",
		[SPPR_PREPARE] = "prepare-rank", [SPPR_ENTER] = "enter-soft",
		[SPPR_WAIT_ENTRY] = "tMOD", [SPPR_GUARD_0] = "guard0",
		[SPPR_WAIT_GUARD_0] = "tMOD", [SPPR_GUARD_1] = "guard1",
		[SPPR_WAIT_GUARD_1] = "tMOD", [SPPR_GUARD_2] = "guard2",
		[SPPR_WAIT_GUARD_2] = "tMOD", [SPPR_GUARD_3] = "guard3",
		[SPPR_WAIT_GUARD_3] = "tMOD", [SPPR_ACT_ONE] = "qualified-act",
		[SPPR_WAIT_RCD] = "tRCD", [SPPR_SELECT_WR] = "qualified-wr-all-dq",
		[SPPR_WAIT_WR] = "WL+4+tWR", [SPPR_PRE] = "precharge",
		[SPPR_WAIT_PRE] = "recognition", [SPPR_EXIT] = "exit-soft",
		[SPPR_WAIT_EXIT] = "tMOD", [SPPR_RESTORE] = "restore",
		[SPPR_RELEASE] = "release", [SPPR_RECOVER_IDLE] = "recover-proven-idle",
	};

	return (unsigned int)step < ARRAY_SIZE(names) ? names[step] : "none";
}

const char *hswep_sppr_lab_outcome_name(enum hswep_sppr_lab_outcome outcome)
{
	switch (outcome) {
	case SPPR_LAB_BLOCKED:
		return "blocked";
	case SPPR_LAB_REFUSED_UNCHANGED:
		return "refused-no-state-change";
	case SPPR_LAB_SEQUENCE_CONFIRMED:
		return "sequence-confirmed-effect-unverified";
	case SPPR_LAB_FAILED_RESTORED:
		return "failed-controller-restored";
	case SPPR_LAB_HELD:
		return "held-state-unverified";
	}
	return "unknown";
}

static uint32_t ceil_clocks(uint32_t ps, uint32_t tck)
{
	return ps / tck + (ps % tck != 0);
}

static bool timing_valid(const struct hswep_sppr_lab_timing *timing)
{
	if (!timing || !timing->tck_ps || !timing->trcd_ck || !timing->wl_ck ||
	    !timing->twr_ck || !timing->deadline_us)
		return false;

	const uint32_t tmod = MAX(SPPR_TMOD_CK, ceil_clocks(SPPR_TMOD_PS, timing->tck_ps));
	const uint32_t recognition = ceil_clocks(SPPR_RECOGNITION_PS, timing->tck_ps);
	const uint32_t cycles = 6 * tmod + timing->trcd_ck + timing->wl_ck + SPPR_SELECT_CK +
		timing->twr_ck + recognition;

	/* Leave time beyond mandatory waits for command issue and cleanup. The
	 * transport, not this arithmetic bound, owns the deadline and refresh. */
	return (uint64_t)cycles * timing->tck_ps < (uint64_t)timing->deadline_us * 1000000;
}

static uint32_t wait_clocks(enum hswep_sppr_step step, const struct hswep_sppr_lab_timing *t)
{
	switch (step) {
	case SPPR_WAIT_ENTRY:
	case SPPR_WAIT_GUARD_0:
	case SPPR_WAIT_GUARD_1:
	case SPPR_WAIT_GUARD_2:
	case SPPR_WAIT_GUARD_3:
	case SPPR_WAIT_EXIT:
		return MAX(SPPR_TMOD_CK, ceil_clocks(SPPR_TMOD_PS, t->tck_ps));
	case SPPR_WAIT_RCD:
		return t->trcd_ck;
	case SPPR_WAIT_WR:
		return t->wl_ck + SPPR_SELECT_CK + t->twr_ck;
	case SPPR_WAIT_PRE:
		return ceil_clocks(SPPR_RECOGNITION_PS, t->tck_ps);
	default:
		return 0;
	}
}

struct lab_run {
	const struct hswep_sppr_request *request;
	const struct hswep_sppr_lab_timing *timing;
	const struct hswep_sppr_transport *transport;
	struct hswep_sppr_lab_report *report;
	struct hswep_sppr_dq_beat selection_beat;
	struct hswep_sppr_mr_snapshot snapshot;
};

static enum hswep_sppr_dq_drive step_dq_drive(enum hswep_sppr_step step)
{
	if (step == SPPR_ENTER)
		return SPPR_DQ_ALL_HIGH;
	if (step == SPPR_SELECT_WR)
		return SPPR_DQ_SELECTED_LOW;
	return SPPR_DQ_NOT_SPECIFIED;
}

static struct hswep_sppr_dq_beat step_beat(const struct lab_run *run, enum hswep_sppr_step step)
{
	if (step == SPPR_ENTER)
		return (struct hswep_sppr_dq_beat){ .data = UINT64_MAX, .ecc = UINT8_MAX };
	if (step == SPPR_SELECT_WR)
		return run->selection_beat;
	return (struct hswep_sppr_dq_beat){ 0 };
}

static bool qualify_mr_snapshot(const struct lab_run *run, const struct hswep_sppr_mr_snapshot *s)
{
	const struct hswep_sppr_dimm_row *target = &run->request->address;
	struct hswep_sppr_mrs enter;

	if (s->training_epoch != run->transport->training_epoch ||
	    s->rank.channel != target->channel || s->rank.slot != target->slot ||
	    s->rank.dimm_rank != target->dimm_rank ||
	    !hswep_sppr_lab_mrs(s->profile, s->normal_mr4, SPPR_ENTER, &enter))
		return false;
	return true;
}

static enum hswep_sppr_step_result perform(struct lab_run *run, enum hswep_sppr_step step)
{
	struct hswep_sppr_mr_snapshot snapshot = { 0 };
	struct hswep_sppr_event event = {
		.step = step,
		.wait_ck = wait_clocks(step, run->timing),
		.deadline_us = run->timing->deadline_us,
		.training_epoch = run->transport->training_epoch,
		.snapshot_out = step == SPPR_SNAPSHOT ? &snapshot : NULL,
		.dq_drive = step_dq_drive(step),
		.selection_beat = step_beat(run, step),
	};

	event.mrs_valid = hswep_sppr_lab_mrs(run->snapshot.profile, run->snapshot.normal_mr4,
		step, &event.mrs);
	run->report->attempted |= 1u << step;
	enum hswep_sppr_step_result rc =
		run->transport->perform(run->transport->ctx, run->request, &event);

	if (rc == SPPR_STEP_CONFIRMED && step == SPPR_SNAPSHOT) {
		if (!qualify_mr_snapshot(run, &snapshot)) {
			run->report->mr_snapshot_unqualified = true;
			return SPPR_STEP_REFUSED_UNCHANGED;
		}
		run->snapshot = snapshot;
	}
	if (rc == SPPR_STEP_CONFIRMED)
		run->report->confirmed |= 1u << step;
	else if (rc != SPPR_STEP_REFUSED_UNCHANGED)
		rc = SPPR_STEP_TIMEOUT;
	return rc;
}

static bool cleanup(struct lab_run *run, enum hswep_sppr_step step)
{
	const enum hswep_sppr_step_result rc = perform(run, step);

	if (rc == SPPR_STEP_CONFIRMED)
		return true;
	run->report->cleanup_failed_step = step;
	run->report->cleanup_failure = rc;
	return false;
}

static enum hswep_sppr_lab_outcome failed(struct lab_run *run)
{
	const struct hswep_sppr_lab_report *r = run->report;

	if (r->failed_step == SPPR_CLAIM)
		return r->failure == SPPR_STEP_REFUSED_UNCHANGED ?
			SPPR_LAB_REFUSED_UNCHANGED : SPPR_LAB_HELD;
	if (r->failed_step >= SPPR_RESTORE)
		return SPPR_LAB_HELD; /* No retry or release after unknown cleanup. */

	const bool may_be_entered = (r->confirmed & (1u << SPPR_ENTER)) ||
		(r->failed_step == SPPR_ENTER && r->failure == SPPR_STEP_TIMEOUT);

	if (may_be_entered && !(r->confirmed & (1u << SPPR_WAIT_EXIT)) &&
	    !cleanup(run, SPPR_RECOVER_IDLE))
		return SPPR_LAB_HELD;
	if ((r->attempted & (1u << SPPR_PREPARE)) &&
	    !cleanup(run, SPPR_RESTORE))
		return SPPR_LAB_HELD;
	return cleanup(run, SPPR_RELEASE) ?
		SPPR_LAB_FAILED_RESTORED : SPPR_LAB_HELD;
}

enum hswep_sppr_selection hswep_sppr_lab_selection(const struct hswep_sppr_lab_report *report)
{
	if (!report)
		return SPPR_SELECT_POSSIBLY_ISSUED;
	if (report->confirmed & (1u << SPPR_SELECT_WR))
		return SPPR_SELECT_CONFIRMED;
	if ((report->attempted & (1u << SPPR_SELECT_WR)) &&
	    !(report->failed_step == SPPR_SELECT_WR &&
	      report->failure == SPPR_STEP_REFUSED_UNCHANGED))
		return SPPR_SELECT_POSSIBLY_ISSUED;
	return SPPR_SELECT_NOT_ISSUED;
}

bool hswep_sppr_lab_allows_boot(const struct hswep_sppr_lab_report *report)
{
	if (!report)
		return false;
	switch (report->outcome) {
	case SPPR_LAB_BLOCKED:
	case SPPR_LAB_REFUSED_UNCHANGED:
	case SPPR_LAB_SEQUENCE_CONFIRMED:
	case SPPR_LAB_FAILED_RESTORED:
		return true;
	case SPPR_LAB_HELD:
		return false;
	}
	return false;
}

static struct hswep_sppr_lab_report default_report(void)
{
	return (struct hswep_sppr_lab_report) {
		.planned = (1u << (SPPR_RELEASE + 1)) - 1,
		.dq_status = HSWEP_SPPR_DQ_NO_PROOF,
		.outcome = SPPR_LAB_BLOCKED,
		.failed_step = SPPR_STEP_COUNT,
		.cleanup_failed_step = SPPR_STEP_COUNT,
	};
}

static void drive(struct lab_run *run)
{
	for (enum hswep_sppr_step step = SPPR_CLAIM; step <= SPPR_RELEASE; step++) {
		enum hswep_sppr_step_result rc = perform(run, step);

		if (rc == SPPR_STEP_CONFIRMED)
			continue;
		run->report->failed_step = step;
		run->report->failure = rc;
		run->report->outcome = failed(run);
		return;
	}
	run->report->outcome = SPPR_LAB_SEQUENCE_CONFIRMED;
}

struct hswep_sppr_lab_report hswep_sppr_lab_run(const struct hswep_spd_inventory *inventory,
	const struct hswep_sppr_request *request, const struct hswep_sppr_evidence *evidence,
	const struct hswep_sppr_lab_timing *timing, const struct hswep_sppr_transport *transport)
{
	struct hswep_sppr_lab_report report = default_report();

	report.admission_blockers = hswep_sppr_plan_fields(inventory, request, evidence,
							   &report.fields);
	report.transport_unavailable = !transport || !transport->perform;
	report.timing_unqualified = !timing_valid(timing);
	struct lab_run run = {
		.request = request, .timing = timing, .transport = transport, .report = &report,
	};

	if (report.admission_blockers || report.transport_unavailable || report.timing_unqualified)
		return report;
	report.dq_status = hswep_sppr_select_dq(inventory, request, evidence,
		transport->dq_map, transport->training_epoch, transport->covered,
		&run.selection_beat);
	if (report.dq_status != HSWEP_SPPR_DQ_OK)
		return report;
	drive(&run);
	return report;
}

static bool dry_target_valid(const struct hswep_sppr_request *request)
{
	const struct hswep_sppr_dimm_row *a = &request->address;

	return a->channel == 3 && a->slot == 0 && a->dimm_rank < 2 &&
		a->bank_group < 4 && a->bank < 4 && a->row <= 0xffff &&
		request->device < HSWEP_SPPR_X4_GROUPS;
}

static struct hswep_sppr_dq_beat dry_beat(unsigned int device)
{
	struct hswep_sppr_dq_beat b = { .data = UINT64_MAX, .ecc = UINT8_MAX };

	if (device < 16)
		b.data &= ~(0xfull << (device * 4));
	else
		b.ecc &= ~(0xfu << ((device - 16) * 4));
	return b;
}

static enum hswep_sppr_step_result dry_perform(void *ctx,
	const struct hswep_sppr_request *request, const struct hswep_sppr_event *event)
{
	const enum hswep_sppr_dry_case scenario = *(const enum hswep_sppr_dry_case *)ctx;

	if (event->step == SPPR_SNAPSHOT)
		*event->snapshot_out = (struct hswep_sppr_mr_snapshot) {
			.profile = SPPR_MR_PROFILE_MICRON_8GB_REV_T,
			.rank = request->address, .training_epoch = 1, .normal_mr4 = 0x882,
		};
	if ((scenario == SPPR_DRY_SELECT_TIMEOUT && event->step == SPPR_SELECT_WR) ||
	    (scenario == SPPR_DRY_RESTORE_TIMEOUT && event->step == SPPR_RESTORE))
		return SPPR_STEP_TIMEOUT;
	return SPPR_STEP_CONFIRMED;
}

bool hswep_sppr_lab_simulate(const char *args, size_t count, enum hswep_sppr_dry_case scenario,
	struct hswep_sppr_lab_report *out)
{
	struct hswep_sppr_request request;
	const struct hswep_sppr_lab_timing timing = {
		.tck_ps = 938, .trcd_ck = 14, .wl_ck = 12, .twr_ck = 16, .deadline_us = 5,
	};
	const struct hswep_sppr_transport transport = {
		.ctx = &scenario, .perform = dry_perform, .training_epoch = 1,
	};

	if (!out || (unsigned int)scenario > SPPR_DRY_RESTORE_TIMEOUT ||
	    !hswep_sppr_lab_parse(args, count, &request) || !dry_target_valid(&request))
		return false;
	*out = default_report();
	out->dq_status = HSWEP_SPPR_DQ_OK;
	struct lab_run run = {
		.request = &request, .timing = &timing, .transport = &transport, .report = out,
		.selection_beat = dry_beat(request.device),
	};
	drive(&run);
	return true;
}
