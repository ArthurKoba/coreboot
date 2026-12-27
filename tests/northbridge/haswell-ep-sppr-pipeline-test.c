/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <northbridge/intel/haswell_ep/sppr_iosav_mrs_event.h>
#include <northbridge/intel/haswell_ep/sppr_lab.h>
#include <string.h>
#include <tests/test.h>

#define UNVERIFIED_TRANSPORT (HSWEP_SPPR_PLAN_DIE_UNVERIFIED | HSWEP_SPPR_PLAN_ACT_UNVERIFIED | \
	HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED)

int hswep_sppr_load_archive(uint8_t *raw, size_t size);

static struct hswep_spd_inventory inventory;
static spd_ddr4_raw_data source[2];

static const struct hswep_sppr_request ch3_rank1 = {
	.address = { .channel = 3, .slot = 0, .dimm_rank = 1, .bank_group = 2,
		     .bank = 1, .row = 0xc123 },
	.device = 17,
};

static void set_crc(uint8_t *block)
{
	const uint16_t crc = ddr_crc16(block, 126);

	block[126] = crc & 0xff;
	block[127] = crc >> 8;
}

/* Synthetic 4 Gb x4 ECC RDIMM only. No private hardware dump is embedded. */
static void synthetic_spd(uint8_t *raw, uint8_t revision, uint8_t capability,
	unsigned int rank_count)
{
	const uint8_t fixture[46] = {
		[0] = 0x22, [2] = SPD_MEMORY_TYPE_DDR4_SDRAM, [3] = SPD_DDR4_DIMM_TYPE_RDIMM,
		[4] = 0x84, [5] = 0x21, [13] = 0x0b,
		[18] = 8, [19] = 13, [20] = 0x80,
		[24] = 110, [25] = 110, [26] = 110,
		[27] = 0x11, [28] = 0x20, [29] = 0x80,
		[30] = 0xe0, [31] = 0x0a, [32] = 0x20, [33] = 0x08,
		[34] = 0x40, [35] = 0x05, [37] = 160,
		[38] = 40, [39] = 48, [40] = 40, [42] = 120, [44] = 20, [45] = 60,
	};

	memset(raw, 0, SPD_SIZE_MAX_DDR4);
	memcpy(raw, fixture, sizeof(fixture));
	raw[1] = revision;
	raw[9] = capability;
	raw[12] = (rank_count - 1) << 3;
	raw[136] = 1;
	set_crc(raw);
	set_crc(raw + 128);
}

static void decode_endpoint(const uint8_t *raw, struct hswep_spd_endpoint *ep)
{
	memcpy(ep->raw, raw, sizeof(ep->raw));
	ep->result = HSWEP_SMBUS_OK;
	ep->decode_status = spd_decode_ddr4(&ep->dimm, ep->raw);
	assert_int_equal(ep->decode_status, SPD_STATUS_OK);
	ep->valid = true;
	ep->geometry_valid = hswep_plan_dimm_geometry(&ep->dimm, &ep->geometry);
	assert_true(ep->geometry_valid);
	ep->timing_status = spd_decode_ddr4_timings(&ep->timings, ep->raw);
	assert_int_equal(ep->timing_status, SPD_STATUS_OK);
}

/* Inject saved bytes instead of scanning SMBus, then build the native
 * inventory from actual decoded geometry and timings.
 */
static void build_inventory(const uint8_t *ch1, const uint8_t *ch3)
{
	const uint8_t *const sources[] = { ch1, ch3 };

	memset(&inventory, 0, sizeof(inventory));
	for (unsigned int seg = 0; seg < ARRAY_SIZE(sources); seg++) {
		struct hswep_spd_endpoint *ep = &inventory.endpoint[seg][4];

		if (!sources[seg]) {
			ep->result = HSWEP_SMBUS_NO_RESPONSE;
			continue;
		}
		decode_endpoint(sources[seg], ep);
		if (!inventory.count)
			inventory.common_timings = ep->timings;
		else
			assert_true(ddr4_merge_timings(&inventory.common_timings, &ep->timings));
		inventory.count++;
	}
	inventory.scan_complete = true;
	inventory.timing_constraints_valid = inventory.count != 0;
}

static void test_archived_ch3_is_not_advertised(void **state)
{
	/* No environment variable in ordinary runs: skip only this fixture. */
	const int load = hswep_sppr_load_archive(source[1], sizeof(source[1]));

	if (load == 1)
		skip();
	assert_int_equal(load, 0);
	build_inventory(NULL, source[1]);
	assert_int_equal(inventory.endpoint[1][4].geometry.rank_mask, 3);
	assert_int_equal(inventory.endpoint[1][4].dimm.row_bits, 16);
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, NULL),
			 HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED);
}

static void test_synthetic_unknown_vs_unsupported_spd(void **state)
{
	synthetic_spd(source[1], 0x10, 0x60, 2); /* Reserved in SPD 1.0. */
	build_inventory(NULL, source[1]);
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, NULL),
			 HSWEP_SPPR_PLAN_SPD_UNKNOWN);

	synthetic_spd(source[1], 0x11, 0x40, 2); /* Valid hard-only, not soft. */
	build_inventory(NULL, source[1]);
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, NULL),
			 HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED);
}

static void test_synthetic_geometry_and_slot_binding(void **state)
{
	synthetic_spd(source[0], 0x11, 0x60, 1);
	synthetic_spd(source[1], 0x11, 0x60, 2);
	build_inventory(source[0], source[1]);

	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];

	assert_true(mainboard_get_dimm_slots(&inventory, slots));
	assert_ptr_equal(slots[1][0].dimm, &inventory.endpoint[0][4].dimm);
	assert_ptr_equal(slots[3][0].dimm, &inventory.endpoint[1][4].dimm);
	assert_int_equal(inventory.endpoint[0][4].geometry.rank_mask, 1);
	assert_int_equal(inventory.endpoint[1][4].geometry.rank_mask, 3);

	struct hswep_sppr_request ch1 = ch3_rank1;

	ch1.address.channel = 1;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch1, NULL),
			 HSWEP_SPPR_PLAN_TARGET_INVALID);
	ch1.address.dimm_rank = 0;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch1, NULL),
			 UNVERIFIED_TRANSPORT);
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, NULL),
			 UNVERIFIED_TRANSPORT);
}

static void test_synthetic_act_and_ecc_dq_remain_independent(void **state)
{
	synthetic_spd(source[1], 0x11, 0x60, 2);
	build_inventory(NULL, source[1]);

	struct hswep_sppr_evidence evidence = {
		.inventory = &inventory,
		.spd = source[1],
		.spd_size = sizeof(source[1]),
		.target = ch3_rank1,
		.die_profile_verified = true,
		.single_act_verified = false,
		.ecc_dq_verified = true,
	};

	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, &evidence),
			 HSWEP_SPPR_PLAN_ACT_UNVERIFIED);
	evidence.single_act_verified = true;
	evidence.ecc_dq_verified = false;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, &evidence),
			 HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED);
	evidence.ecc_dq_verified = true; /* Synthetic evidence, not a hardware result. */
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &ch3_rank1, &evidence), 0);
}

struct lab_mock {
	struct hswep_sppr_event event[SPPR_STEP_COUNT];
	enum hswep_sppr_step_result result[SPPR_STEP_COUNT];
	unsigned int count;
	struct hswep_sppr_mr_snapshot snapshot;
};

static const struct hswep_sppr_lab_timing lab_timing = {
	.tck_ps = 938, .trcd_ck = 14, .wl_ck = 12, .twr_ck = 16, .deadline_us = 5,
};

static struct hswep_sppr_evidence lab_fixture(void)
{
	synthetic_spd(source[1], 0x11, 0x60, 2);
	build_inventory(NULL, source[1]);
	return (struct hswep_sppr_evidence) {
		.inventory = &inventory, .spd = source[1], .spd_size = sizeof(source[1]),
		.target = ch3_rank1, .die_profile_verified = true,
		.single_act_verified = true, .ecc_dq_verified = true,
	};
}

static enum hswep_sppr_step_result lab_mock_step(void *ctx,
	const struct hswep_sppr_request *request, const struct hswep_sppr_event *event)
{
	struct lab_mock *mock = ctx;

	assert_int_equal(request->address.row, 0xc123);
	assert_int_equal(request->address.dimm_rank, 1);
	assert_int_equal(request->device, 17);
	assert_true(mock->count < ARRAY_SIZE(mock->event));
	if (event->step == SPPR_SNAPSHOT && mock->result[event->step] == SPPR_STEP_CONFIRMED)
		*event->snapshot_out = mock->snapshot;
	mock->event[mock->count] = *event;
	mock->event[mock->count++].snapshot_out = NULL;
	return mock->result[event->step];
}

static struct hswep_sppr_dq_map lab_dq_map(void)
{
	struct hswep_sppr_dq_map map = { .training_epoch = 1, .rank = ch3_rank1.address };

	for (unsigned int die = 0; die < HSWEP_SPPR_X4_GROUPS; die++)
		for (unsigned int dq = 0; dq < HSWEP_SPPR_DQ_PER_GROUP; dq++)
			map.pin[die][dq] = die * HSWEP_SPPR_DQ_PER_GROUP + dq;
	return map;
}

static struct hswep_sppr_mr_snapshot lab_mr_snapshot(void)
{
	return (struct hswep_sppr_mr_snapshot) {
		.profile = SPPR_MR_PROFILE_MICRON_8GB_REV_T,
		.rank = ch3_rank1.address, .training_epoch = 1, .normal_mr4 = 0x882,
	};
}

static struct hswep_sppr_lab_report lab_run(struct lab_mock *mock,
	const struct hswep_sppr_evidence *evidence, const struct hswep_sppr_lab_timing *timing)
{
	const struct hswep_sppr_dq_map map = lab_dq_map();
	mock->snapshot = lab_mr_snapshot();
	const struct hswep_sppr_transport transport = {
		.ctx = mock, .perform = lab_mock_step,
		.dq_map = &map, .training_epoch = map.training_epoch,
		.covered = { .data = UINT64_MAX, .ecc = UINT8_MAX },
	};

	return hswep_sppr_lab_run(&inventory, &ch3_rank1, evidence, timing, &transport);
}

static void test_lab_logical_mrs_preserves_current_mr4(void **state)
{
	const uint32_t baseline = 0x882;
	const enum hswep_sppr_mr_profile profile = SPPR_MR_PROFILE_MICRON_8GB_REV_T;
	struct hswep_sppr_mrs mrs = { 0 };

	assert_true(hswep_sppr_lab_mrs(profile, baseline, SPPR_ENTER, &mrs));
	assert_int_equal(mrs.mr, 4);
	assert_int_equal(mrs.address, baseline | 0x20);
	assert_true(hswep_sppr_lab_mrs(profile, baseline, SPPR_EXIT, &mrs));
	assert_int_equal(mrs.address, baseline);
	assert_false(hswep_sppr_lab_mrs(profile, baseline | (1u << 13), SPPR_ENTER, &mrs));
	assert_false(hswep_sppr_lab_mrs(profile, baseline | 0x20, SPPR_ENTER, &mrs));
	assert_false(hswep_sppr_lab_mrs(SPPR_MR_PROFILE_UNKNOWN, baseline, SPPR_ENTER, &mrs));
	assert_int_equal(mrs.address, baseline);
}

static void test_lab_logical_mrs_guard_profile_is_explicit(void **state)
{
	const enum hswep_sppr_mr_profile profile = SPPR_MR_PROFILE_MICRON_8GB_REV_T;
	const uint32_t keys[] = { 0xcff, 0x7ff, 0xbff, 0x3ff };
	struct hswep_sppr_mrs mrs = { 0 };

	for (size_t i = 0; i < ARRAY_SIZE(keys); i++) {
		assert_true(hswep_sppr_lab_mrs(profile, 0, SPPR_GUARD_0 + 2 * i, &mrs));
		assert_int_equal(mrs.mr, 0);
		assert_int_equal(mrs.address, keys[i]);
	}
	assert_false(hswep_sppr_lab_mrs(profile, 0, SPPR_WAIT_GUARD_3, &mrs));
	assert_false(hswep_sppr_lab_mrs(profile, 1u << 20, SPPR_GUARD_0, &mrs));
	assert_int_equal(mrs.address, keys[3]);
}

static void test_dry_dispatch_models_outcomes_without_backend(void **state)
{
	const char target[] = "30121c12311";
	struct hswep_sppr_lab_report report;

	assert_true(hswep_sppr_lab_simulate(target, 11, SPPR_DRY_OK, &report));
	assert_int_equal(report.outcome, SPPR_LAB_SEQUENCE_CONFIRMED);
	assert_int_equal(report.attempted, report.confirmed);
	assert_true(hswep_sppr_lab_simulate(target, 11, SPPR_DRY_SELECT_TIMEOUT, &report));
	assert_int_equal(report.outcome, SPPR_LAB_FAILED_RESTORED);
	assert_int_equal(report.failed_step, SPPR_SELECT_WR);
	assert_true(report.confirmed & (1u << SPPR_RECOVER_IDLE));
	assert_true(hswep_sppr_lab_simulate(target, 11, SPPR_DRY_RESTORE_TIMEOUT, &report));
	assert_int_equal(report.outcome, SPPR_LAB_HELD);
	assert_int_equal(report.failed_step, SPPR_RESTORE);
	assert_false(report.attempted & (1u << SPPR_RELEASE));
	assert_false(hswep_sppr_lab_simulate("10121c12311", 11, SPPR_DRY_OK, &report));
	assert_false(hswep_sppr_lab_simulate(target, 11, (enum hswep_sppr_dry_case)3, &report));
	assert_int_equal(report.outcome, SPPR_LAB_HELD);
}

static void test_lab_parse_is_strict(void **state)
{
	struct hswep_sppr_request req;

	assert_true(hswep_sppr_lab_parse("30121c12311", HSWEP_SPPR_LAB_ARG_LEN, &req));
	assert_int_equal(req.address.channel, 3);
	assert_int_equal(req.address.slot, 0);
	assert_int_equal(req.address.dimm_rank, 1);
	assert_int_equal(req.address.bank_group, 2);
	assert_int_equal(req.address.bank, 1);
	assert_int_equal(req.address.row, 0xc123);
	assert_int_equal(req.device, 17);
	assert_false(hswep_sppr_lab_parse("30121c1231", HSWEP_SPPR_LAB_ARG_LEN - 1, &req));
	assert_false(hswep_sppr_lab_parse("30121x12311", HSWEP_SPPR_LAB_ARG_LEN, &req));
	assert_int_equal(req.address.row, 0xc123);
}

static void test_lab_no_transport_or_proof_means_zero_steps(void **state)
{
	struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	struct hswep_sppr_lab_report report =
		hswep_sppr_lab_run(&inventory, &ch3_rank1, &evidence, &lab_timing, NULL);

	assert_int_equal(report.outcome, SPPR_LAB_BLOCKED);
	assert_true(report.transport_unavailable);
	assert_int_equal(report.fields.ras_23c, 0x09000000);
	assert_int_equal(report.fields.ras_468, 0xc123);
	assert_int_equal(report.fields.ras_478, 0x7fff);
	assert_int_equal(report.fields.aux.word_550, UINT32_MAX);
	assert_int_equal(report.fields.aux.word_554, UINT32_MAX);
	assert_int_equal(report.fields.aux.xor_524, 0xf0);
	assert_int_equal(report.attempted, 0);
	assert_int_equal(report.confirmed, 0);
	assert_true(report.planned & (1u << SPPR_SELECT_WR));

	evidence.single_act_verified = false;
	evidence.ecc_dq_verified = false;
	report = lab_run(&mock, &evidence, &lab_timing);
	assert_int_equal(report.outcome, SPPR_LAB_BLOCKED);
	assert_int_equal(report.admission_blockers, HSWEP_SPPR_PLAN_ACT_UNVERIFIED |
			 HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED);
	assert_int_equal(mock.count, 0);
}

static void test_lab_no_ecc_coverage_means_no_claim(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	const struct hswep_sppr_dq_map map = lab_dq_map();
	const struct hswep_sppr_transport transport = {
		.ctx = &mock, .perform = lab_mock_step,
		.dq_map = &map, .training_epoch = map.training_epoch,
		.covered = { .data = UINT64_MAX, .ecc = 0 },
	};
	const struct hswep_sppr_lab_report report =
		hswep_sppr_lab_run(&inventory, &ch3_rank1, &evidence, &lab_timing, &transport);

	assert_int_equal(report.outcome, SPPR_LAB_BLOCKED);
	assert_int_equal(report.dq_status, HSWEP_SPPR_DQ_PARTIAL_BACKEND);
	assert_int_equal(mock.count, 0);
}

static void test_lab_bad_mr_snapshot_does_not_prepare(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	const struct hswep_sppr_dq_map map = lab_dq_map();
	mock.snapshot = lab_mr_snapshot();
	const struct hswep_sppr_transport transport = {
		.ctx = &mock, .perform = lab_mock_step,
		.dq_map = &map, .training_epoch = map.training_epoch,
		.covered = { .data = UINT64_MAX, .ecc = UINT8_MAX },
	};

	mock.snapshot.training_epoch++;
	const struct hswep_sppr_lab_report report =
		hswep_sppr_lab_run(&inventory, &ch3_rank1, &evidence, &lab_timing, &transport);

	assert_true(report.mr_snapshot_unqualified);
	assert_int_equal(report.failed_step, SPPR_SNAPSHOT);
	assert_int_equal(mock.count, 3);
	assert_int_equal(mock.event[2].step, SPPR_RELEASE);
	assert_true(hswep_sppr_lab_allows_boot(&report));
}

static void test_lab_guards_waits_and_exit_order(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	const struct hswep_sppr_lab_report report = lab_run(&mock, &evidence, &lab_timing);
	const struct {
		enum hswep_sppr_step step;
		unsigned int cycles;
	} expected[] = {
		{ SPPR_CLAIM, 0 }, { SPPR_SNAPSHOT, 0 }, { SPPR_PREPARE, 0 },
		{ SPPR_ENTER, 0 }, { SPPR_WAIT_ENTRY, 24 },
		{ SPPR_GUARD_0, 0 }, { SPPR_WAIT_GUARD_0, 24 },
		{ SPPR_GUARD_1, 0 }, { SPPR_WAIT_GUARD_1, 24 },
		{ SPPR_GUARD_2, 0 }, { SPPR_WAIT_GUARD_2, 24 },
		{ SPPR_GUARD_3, 0 }, { SPPR_WAIT_GUARD_3, 24 },
		{ SPPR_ACT_ONE, 0 }, { SPPR_WAIT_RCD, 14 },
		{ SPPR_SELECT_WR, 0 }, { SPPR_WAIT_WR, 32 },
		{ SPPR_PRE, 0 }, { SPPR_WAIT_PRE, 22 },
		{ SPPR_EXIT, 0 }, { SPPR_WAIT_EXIT, 24 },
		{ SPPR_RESTORE, 0 }, { SPPR_RELEASE, 0 },
	};

	assert_int_equal(mock.count, ARRAY_SIZE(expected));
	for (unsigned int i = 0; i < ARRAY_SIZE(expected); i++) {
		assert_int_equal(mock.event[i].step, expected[i].step);
		assert_int_equal(mock.event[i].wait_ck, expected[i].cycles);
		assert_int_equal(mock.event[i].deadline_us, lab_timing.deadline_us);
	}
	assert_int_equal(report.outcome, SPPR_LAB_SEQUENCE_CONFIRMED);
	assert_string_equal(hswep_sppr_lab_outcome_name(report.outcome),
			    "sequence-confirmed-effect-unverified");
	assert_int_equal(report.confirmed, report.planned);
	assert_int_equal(report.dq_status, HSWEP_SPPR_DQ_OK);
	assert_true(mock.event[SPPR_ENTER].mrs_valid);
	assert_int_equal(mock.event[SPPR_ENTER].mrs.mr, 4);
	assert_int_equal(mock.event[SPPR_ENTER].mrs.address, 0x8a2);
	assert_true(mock.event[SPPR_GUARD_3].mrs_valid);
	assert_int_equal(mock.event[SPPR_GUARD_3].mrs.mr, 0);
	assert_int_equal(mock.event[SPPR_GUARD_3].mrs.address, 0x3ff);
	assert_true(mock.event[SPPR_EXIT].mrs_valid);
	assert_int_equal(mock.event[SPPR_EXIT].mrs.address, 0x882);
	assert_false(mock.event[SPPR_SELECT_WR].mrs_valid);
	assert_int_equal(mock.event[SPPR_ENTER].dq_drive, SPPR_DQ_ALL_HIGH);
	assert_int_equal(mock.event[SPPR_ENTER].selection_beat.data, UINT64_MAX);
	assert_int_equal(mock.event[SPPR_ENTER].selection_beat.ecc, UINT8_MAX);
	assert_int_equal(mock.event[SPPR_SELECT_WR].dq_drive, SPPR_DQ_SELECTED_LOW);
	assert_int_equal(mock.event[SPPR_SELECT_WR].selection_beat.data, UINT64_MAX);
	assert_int_equal(mock.event[SPPR_SELECT_WR].selection_beat.ecc, 0x0f);
	assert_int_equal(mock.event[SPPR_SELECT_WR].training_epoch, 1);
	assert_int_equal(mock.event[SPPR_ACT_ONE].dq_drive, SPPR_DQ_NOT_SPECIFIED);
	assert_int_equal(report.failed_step, SPPR_STEP_COUNT);
}

static void test_lab_qualified_mrs_events_stage_for_the_same_rank(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	struct hswep_sppr_mrs_route route = {
		.rank = ch3_rank1.address, .training_epoch = 1, .cs = 6, .cke6 = 0x3f,
		.dimm_mirrored = true, .rdimm_side_b = true,
	};
	const struct hswep_sppr_lab_report report = lab_run(&mock, &evidence, &lab_timing);
	struct hswep_sppr_mrs_records records;
	const struct hswep_sppr_event *enter = &mock.event[SPPR_ENTER];

	assert_int_equal(report.outcome, SPPR_LAB_SEQUENCE_CONFIRMED);
	assert_true(hswep_sppr_pack_mrs_event(&route, &ch3_rank1.address, enter, &records));
	assert_int_equal(records.count, 2);
	assert_int_equal(records.side[0].word1 & 0x3ff, 0x3bf);
	assert_int_equal(records.side[1].word1 & 0x3ff, 0x3bf);
	assert_int_equal(records.dq_drive, SPPR_DQ_ALL_HIGH);
	assert_int_equal(records.dq_beat.ecc, UINT8_MAX);
	const uint32_t previous = records.side[0].word1;
	route.training_epoch++;
	assert_false(hswep_sppr_pack_mrs_event(&route, &ch3_rank1.address, enter, &records));
	assert_int_equal(records.side[0].word1, previous);
}

static void test_lab_mrs_event_packer_never_stages_act_or_wr(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	const struct hswep_sppr_mrs_route route = {
		.rank = ch3_rank1.address, .training_epoch = 1, .cs = 6, .cke6 = 0x3f,
	};
	(void)lab_run(&mock, &evidence, &lab_timing);
	struct hswep_sppr_mrs_records records = { 0 };
	struct hswep_sppr_event wrong = mock.event[SPPR_ENTER];

	wrong.step = SPPR_ACT_ONE; /* A logical MRS tuple is not a valid ACT. */
	assert_false(hswep_sppr_pack_mrs_event(&route, &ch3_rank1.address, &wrong, &records));
	assert_false(hswep_sppr_pack_mrs_event(&route, &ch3_rank1.address,
		&mock.event[SPPR_SELECT_WR], &records));
	wrong = mock.event[SPPR_ENTER];
	wrong.selection_beat.ecc = 0xf0;
	assert_false(hswep_sppr_pack_mrs_event(&route, &ch3_rank1.address, &wrong, &records));
	assert_int_equal(records.count, 0);
}

static void test_lab_selection_evidence_survives_cleanup(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { .result[SPPR_SELECT_WR] = SPPR_STEP_TIMEOUT };
	struct hswep_sppr_lab_report report = lab_run(&mock, &evidence, &lab_timing);

	assert_int_equal(report.outcome, SPPR_LAB_FAILED_RESTORED);
	assert_int_equal(hswep_sppr_lab_selection(&report), SPPR_SELECT_POSSIBLY_ISSUED);
	assert_true(hswep_sppr_lab_allows_boot(&report));

	mock = (struct lab_mock){ .result[SPPR_SELECT_WR] = SPPR_STEP_REFUSED_UNCHANGED };
	report = lab_run(&mock, &evidence, &lab_timing);
	assert_int_equal(hswep_sppr_lab_selection(&report), SPPR_SELECT_NOT_ISSUED);
	assert_true(hswep_sppr_lab_allows_boot(&report));

	mock = (struct lab_mock){ .result[SPPR_RESTORE] = SPPR_STEP_TIMEOUT };
	report = lab_run(&mock, &evidence, &lab_timing);
	assert_int_equal(hswep_sppr_lab_selection(&report), SPPR_SELECT_CONFIRMED);
	assert_false(hswep_sppr_lab_allows_boot(&report));
	assert_false(hswep_sppr_lab_allows_boot(NULL));
}

static void test_lab_unqualified_timing_refused_early(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { 0 };
	struct hswep_sppr_lab_timing timing = lab_timing;

	timing.wl_ck = 0;
	struct hswep_sppr_lab_report report = lab_run(&mock, &evidence, &timing);

	assert_true(report.timing_unqualified);
	assert_int_equal(mock.count, 0);
	timing = lab_timing;
	timing.deadline_us = 1;
	timing.trcd_ck = 2000;
	report = lab_run(&mock, &evidence, &timing);
	assert_true(report.timing_unqualified);
	assert_int_equal(mock.count, 0);
}

static void test_lab_claim_and_prepare_refusal(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	struct lab_mock mock = { .result[SPPR_CLAIM] = SPPR_STEP_REFUSED_UNCHANGED };
	struct hswep_sppr_lab_report r = lab_run(&mock, &evidence, &lab_timing);

	assert_int_equal(r.outcome, SPPR_LAB_REFUSED_UNCHANGED);
	assert_int_equal(mock.count, 1);
	assert_int_equal(r.confirmed, 0);

	mock = (struct lab_mock){ .result[SPPR_PREPARE] = SPPR_STEP_REFUSED_UNCHANGED };
	r = lab_run(&mock, &evidence, &lab_timing);
	assert_int_equal(r.failed_step, SPPR_PREPARE);
	assert_int_equal(r.outcome, SPPR_LAB_FAILED_RESTORED);
	assert_int_equal(mock.count, 5);
	assert_int_equal(mock.event[3].step, SPPR_RESTORE);
	assert_int_equal(mock.event[4].step, SPPR_RELEASE);
	assert_false(r.attempted & (1u << SPPR_ENTER));
}

static void test_lab_timeout_recovery_precedes_restore(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	const enum hswep_sppr_step timeouts[] = { SPPR_ENTER, SPPR_ACT_ONE, SPPR_WAIT_EXIT };

	for (unsigned int i = 0; i < ARRAY_SIZE(timeouts); i++) {
		struct lab_mock mock = { 0 };

		mock.result[timeouts[i]] = SPPR_STEP_TIMEOUT;
		const struct hswep_sppr_lab_report r = lab_run(&mock, &evidence, &lab_timing);

		assert_int_equal(r.outcome, SPPR_LAB_FAILED_RESTORED);
		assert_int_equal(r.failed_step, timeouts[i]);
		assert_int_equal(r.failure, SPPR_STEP_TIMEOUT);
		assert_false(r.confirmed & (1u << timeouts[i]));
		assert_int_equal(mock.event[mock.count - 3].step, SPPR_RECOVER_IDLE);
		assert_int_equal(mock.event[mock.count - 2].step, SPPR_RESTORE);
		assert_int_equal(mock.event[mock.count - 1].step, SPPR_RELEASE);
	}
}

static void test_lab_no_release_after_unknown_recovery_or_restore(void **state)
{
	const struct hswep_sppr_evidence evidence = lab_fixture();
	const enum hswep_sppr_step cleanup[] = { SPPR_RECOVER_IDLE, SPPR_RESTORE };

	for (unsigned int i = 0; i < ARRAY_SIZE(cleanup); i++) {
		struct lab_mock mock = { .result[SPPR_ACT_ONE] = SPPR_STEP_TIMEOUT };

		mock.result[cleanup[i]] = SPPR_STEP_TIMEOUT;
		const struct hswep_sppr_lab_report r = lab_run(&mock, &evidence, &lab_timing);

		assert_int_equal(r.outcome, SPPR_LAB_HELD);
		assert_int_equal(r.failed_step, SPPR_ACT_ONE);
		assert_int_equal(r.cleanup_failed_step, cleanup[i]);
		assert_int_equal(r.cleanup_failure, SPPR_STEP_TIMEOUT);
		assert_false(r.attempted & (1u << SPPR_SELECT_WR));
		assert_false(r.attempted & (1u << SPPR_RELEASE));
		assert_int_equal(mock.event[mock.count - 1].step, cleanup[i]);
	}
}

static void test_lab_scripted_transport_fault_sweep(void **state)
{
	(void)state;
	const struct hswep_sppr_evidence evidence = lab_fixture();
	const enum hswep_sppr_step additional[] = {
		SPPR_SNAPSHOT, SPPR_WAIT_ENTRY, SPPR_GUARD_0, SPPR_WAIT_GUARD_0,
		SPPR_GUARD_1, SPPR_WAIT_GUARD_1, SPPR_GUARD_2, SPPR_WAIT_GUARD_2,
		SPPR_GUARD_3, SPPR_WAIT_GUARD_3, SPPR_WAIT_RCD, SPPR_WAIT_WR,
		SPPR_PRE, SPPR_WAIT_PRE, SPPR_EXIT, SPPR_RELEASE,
	};
	const enum hswep_sppr_step_result fault[] = {
		SPPR_STEP_REFUSED_UNCHANGED, SPPR_STEP_TIMEOUT,
	};
	unsigned int vectors = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(additional); ++i) {
		for (unsigned int j = 0; j < ARRAY_SIZE(fault); ++j) {
			struct lab_mock mock = { 0 };
			const enum hswep_sppr_step step = additional[i];
			mock.result[step] = fault[j];
			const struct hswep_sppr_lab_report r = lab_run(&mock, &evidence, &lab_timing);
			assert_int_equal(r.failed_step, step);
			assert_int_equal(r.failure, fault[j]);
			assert_false(r.confirmed & (1u << step));
			assert_int_equal(r.outcome, step == SPPR_RELEASE ?
				SPPR_LAB_HELD : SPPR_LAB_FAILED_RESTORED);
			assert_int_equal(hswep_sppr_lab_allows_boot(&r), step != SPPR_RELEASE);
			assert_int_equal(hswep_sppr_lab_selection(&r), step > SPPR_SELECT_WR ?
				SPPR_SELECT_CONFIRMED : SPPR_SELECT_NOT_ISSUED);

			uint32_t seen = 0;
			for (unsigned int k = 0; k < mock.count; ++k) {
				const enum hswep_sppr_step actual = mock.event[k].step;
				assert_false(seen & (1u << actual));
				if (actual == SPPR_RELEASE && step != SPPR_SNAPSHOT)
					assert_true(seen & (1u << SPPR_RESTORE));
				if (k > (unsigned int)step)
					assert_true(actual == SPPR_RECOVER_IDLE || actual == SPPR_RESTORE ||
						actual == SPPR_RELEASE);
				seen |= 1u << actual;
			}
			assert_int_equal(seen, r.attempted);
			vectors++;
		}
	}

	const enum hswep_sppr_step primaries[] = { SPPR_WAIT_GUARD_3, SPPR_PRE };
	const enum hswep_sppr_step cleanup_steps[] = { SPPR_RECOVER_IDLE, SPPR_RESTORE, SPPR_RELEASE };
	for (unsigned int i = 0; i < ARRAY_SIZE(primaries); ++i) {
		for (unsigned int j = 0; j < ARRAY_SIZE(cleanup_steps); ++j) {
			for (unsigned int k = 0; k < ARRAY_SIZE(fault); ++k) {
				struct lab_mock mock = { 0 };
				mock.result[primaries[i]] = SPPR_STEP_TIMEOUT;
				mock.result[cleanup_steps[j]] = fault[k];
				const struct hswep_sppr_lab_report r = lab_run(&mock, &evidence, &lab_timing);
				assert_int_equal(r.failed_step, primaries[i]);
				assert_int_equal(r.cleanup_failed_step, cleanup_steps[j]);
				assert_int_equal(r.cleanup_failure, fault[k]);
				assert_int_equal(r.outcome, SPPR_LAB_HELD);
				assert_false(hswep_sppr_lab_allows_boot(&r));
				assert_false(r.confirmed & (1u << SPPR_RELEASE));
				if (cleanup_steps[j] != SPPR_RELEASE)
					assert_false(r.attempted & (1u << SPPR_RELEASE));
				assert_int_equal(hswep_sppr_lab_selection(&r),
					primaries[i] > SPPR_SELECT_WR ? SPPR_SELECT_CONFIRMED :
					SPPR_SELECT_NOT_ISSUED);
				vectors++;
			}
		}
	}
	print_message("Native scripted transport fault vectors: %u PASS\n", vectors);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_archived_ch3_is_not_advertised),
		cmocka_unit_test(test_synthetic_unknown_vs_unsupported_spd),
		cmocka_unit_test(test_synthetic_geometry_and_slot_binding),
		cmocka_unit_test(test_synthetic_act_and_ecc_dq_remain_independent),
		cmocka_unit_test(test_lab_logical_mrs_preserves_current_mr4),
		cmocka_unit_test(test_lab_logical_mrs_guard_profile_is_explicit),
		cmocka_unit_test(test_dry_dispatch_models_outcomes_without_backend),
		cmocka_unit_test(test_lab_parse_is_strict),
		cmocka_unit_test(test_lab_no_transport_or_proof_means_zero_steps),
		cmocka_unit_test(test_lab_no_ecc_coverage_means_no_claim),
		cmocka_unit_test(test_lab_bad_mr_snapshot_does_not_prepare),
		cmocka_unit_test(test_lab_guards_waits_and_exit_order),
		cmocka_unit_test(test_lab_qualified_mrs_events_stage_for_the_same_rank),
		cmocka_unit_test(test_lab_mrs_event_packer_never_stages_act_or_wr),
		cmocka_unit_test(test_lab_selection_evidence_survives_cleanup),
		cmocka_unit_test(test_lab_unqualified_timing_refused_early),
		cmocka_unit_test(test_lab_claim_and_prepare_refusal),
		cmocka_unit_test(test_lab_timeout_recovery_precedes_restore),
		cmocka_unit_test(test_lab_no_release_after_unknown_recovery_or_restore),
		cmocka_unit_test(test_lab_scripted_transport_fault_sweep),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
