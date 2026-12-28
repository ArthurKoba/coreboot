/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <northbridge/intel/haswell_ep/sppr_policy.h>
#include <string.h>
#include <tests/test.h>

#define ALL_EVIDENCE_BLOCKERS (HSWEP_SPPR_PLAN_DIE_UNVERIFIED | HSWEP_SPPR_PLAN_ACT_UNVERIFIED | \
	HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED)

static struct hswep_spd_inventory inventory;
static spd_ddr4_raw_data observed_spd;

static const struct hswep_sppr_request request = {
	.address = { .channel = 3, .slot = 0, .dimm_rank = 1, .bank_group = 3,
		     .bank = 2, .row = 0xc123 },
	.device = 17,
};

static void set_crc(uint8_t *block)
{
	uint16_t crc = ddr_crc16(block, 126);

	block[126] = crc & 0xff;
	block[127] = crc >> 8;
}

static struct hswep_spd_endpoint *fixture(uint8_t revision, uint8_t capability, bool ecc)
{
	memset(&inventory, 0, sizeof(inventory));
	inventory.scan_complete = true;
	inventory.timing_constraints_valid = true;
	inventory.count = 1;
	inventory.endpoint[0][4].result = HSWEP_SMBUS_NO_RESPONSE;

	struct hswep_spd_endpoint *ep = &inventory.endpoint[1][4];

	ep->result = HSWEP_SMBUS_OK;
	ep->raw[0] = 0x22; /* 256 bytes used, 512 EEPROM bytes. */
	ep->raw[1] = revision;
	ep->raw[2] = SPD_MEMORY_TYPE_DDR4_SDRAM;
	ep->raw[3] = SPD_DDR4_DIMM_TYPE_RDIMM;
	ep->raw[4] = 0x84;
	ep->raw[5] = 0x21;
	ep->raw[9] = capability;
	ep->raw[12] = 0x08; /* 2Rx4 */
	ep->raw[13] = ecc ? 0x0b : 0x03;
	ep->raw[136] = 1;
	set_crc(ep->raw);
	set_crc(ep->raw + 128);
	ep->decode_status = spd_decode_ddr4(&ep->dimm, ep->raw);
	assert_int_equal(ep->decode_status, SPD_STATUS_OK);
	assert_int_equal(ep->dimm.row_bits, 16);
	assert_int_equal(ep->dimm.ranks, 2);
	/* Synthesize the successful existing inventory metadata, not a bus transaction. */
	ep->valid = true;
	ep->geometry_valid = true;
	ep->geometry.rank_mask = 3;
	memcpy(observed_spd, ep->raw, sizeof(observed_spd));
	return ep;
}

static struct hswep_sppr_evidence complete_evidence(void)
{
	return (struct hswep_sppr_evidence) {
		.inventory = &inventory,
		.spd = observed_spd,
		.spd_size = sizeof(observed_spd),
		.target = request,
		.die_profile_verified = true,
		.single_act_verified = true,
		.ecc_dq_verified = true,
	};
}

static void test_declared_soft_does_not_prove_transport(void **state)
{
	fixture(0x11, 0x60, true);
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 ALL_EVIDENCE_BLOCKERS);
}

static void test_capability_distinguishes_unknown_and_unsupported(void **state)
{
	fixture(0x10, 0x60, true); /* Soft bit is reserved in this revision. */
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_SPD_UNKNOWN);

	struct hswep_spd_endpoint *ep = fixture(0x11, 0x60, true);

	ep->raw[126] ^= 1;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_SPD_UNKNOWN);

	fixture(0x10, 0, true); /* Valid SPD but PPR not advertised. */
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED);
	fixture(0x11, 0x40, true); /* Hard-only is not usable here. */
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED);
	fixture(0x11, 0x60, false); /* Valid, but outside the ECC-RDIMM profile. */
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_DIMM_UNSUPPORTED);
}

static void test_non_ecc_udimm(void **state)
{
	struct hswep_spd_endpoint *ep = fixture(0x11, 0x60, false);
	struct hswep_sppr_evidence evidence = complete_evidence();

	ep->raw[3] = SPD_DDR4_DIMM_TYPE_UDIMM;
	ep->raw[5] = 0x19;
	ep->raw[12] = 1;
	set_crc(ep->raw);
	memcpy(observed_spd, ep->raw, sizeof(observed_spd));
	assert_int_equal(spd_decode_ddr4(&ep->dimm, ep->raw), SPD_STATUS_OK);
	ep->geometry.rank_mask = 1;
	evidence.target.address.dimm_rank = 0;
	evidence.target.address.row = 0x4123;
	evidence.target.device = 7;
	evidence.ecc_dq_verified = false;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &evidence.target, NULL),
			 HSWEP_SPPR_PLAN_DIE_UNVERIFIED | HSWEP_SPPR_PLAN_ACT_UNVERIFIED);
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &evidence.target, &evidence), 0);
}

static void test_unresolved_board_mapping(void **state)
{
	fixture(0x11, 0x60, true);
	inventory.scan_complete = false;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_TOPOLOGY_UNKNOWN);
}

static void test_invalid_target(void **state)
{
	struct hswep_spd_endpoint *ep = fixture(0x11, 0x60, true);
	const struct hswep_sppr_request invalid[] = {
		{ .address = { .channel = 4 } },
		{ .address = { .channel = 1, .slot = 0 } },
		{ .address = { .channel = 3, .slot = 1 } },
		{ .address = { .channel = 3, .dimm_rank = 2 } },
		{ .address = { .channel = 3, .bank_group = 4 } },
		{ .address = { .channel = 3, .bank = 4 } },
		{ .address = { .channel = 3, .row = 0x10000 } },
		{ .address = { .channel = 3, .row = 0x14000 } },
		{ .address = { .channel = 3 }, .device = 18 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(invalid); i++)
		assert_int_equal(hswep_sppr_plan_blockers(&inventory, &invalid[i], NULL),
				 HSWEP_SPPR_PLAN_TARGET_INVALID);

	ep->geometry.rank_mask = 1;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, NULL),
			 HSWEP_SPPR_PLAN_TARGET_INVALID);
}

static void test_act_and_ecc_dq_are_independent(void **state)
{
	fixture(0x11, 0x60, true);
	struct hswep_sppr_evidence evidence = complete_evidence();

	evidence.single_act_verified = false;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 HSWEP_SPPR_PLAN_ACT_UNVERIFIED);

	evidence.single_act_verified = true;
	evidence.ecc_dq_verified = false;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 HSWEP_SPPR_PLAN_ECC_DQ_UNVERIFIED);

	evidence.ecc_dq_verified = true;
	evidence.die_profile_verified = false;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 HSWEP_SPPR_PLAN_DIE_UNVERIFIED);
}

static void test_evidence_is_tied_to_snapshot_and_exact_target(void **state)
{
	struct hswep_spd_endpoint *ep = fixture(0x11, 0x60, true);
	struct hswep_sppr_evidence evidence = complete_evidence();

	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence), 0);
	evidence.target.address.row++;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 ALL_EVIDENCE_BLOCKERS);
	evidence = complete_evidence();
	evidence.target.device--;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 ALL_EVIDENCE_BLOCKERS);
	evidence = complete_evidence();
	evidence.inventory = NULL;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 ALL_EVIDENCE_BLOCKERS);
	evidence = complete_evidence();
	evidence.spd = ep->raw;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 ALL_EVIDENCE_BLOCKERS);
	evidence = complete_evidence();
	evidence.spd_size--;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 ALL_EVIDENCE_BLOCKERS);
	evidence = complete_evidence();
	ep->raw[400] ^= 1;
	assert_int_equal(hswep_sppr_plan_blockers(&inventory, &request, &evidence),
			 ALL_EVIDENCE_BLOCKERS);
}

static struct hswep_sppr_dq_map synthetic_dq_map(void)
{
	struct hswep_sppr_dq_map map = { .training_epoch = 17, .rank = request.address };

	for (unsigned int group = 0; group < HSWEP_SPPR_X4_GROUPS; group++)
		for (unsigned int bit = 0; bit < HSWEP_SPPR_DQ_PER_GROUP; bit++)
			map.pin[group][bit] = group * HSWEP_SPPR_DQ_PER_GROUP + bit;
	return map;
}

static const struct hswep_sppr_dq_beat all_pins = { UINT64_MAX, UINT8_MAX };

static void test_dq_beat_uses_map_not_logical_group_index(void **state)
{
	fixture(0x11, 0x60, true);
	struct hswep_sppr_evidence evidence = complete_evidence();
	struct hswep_sppr_dq_map map = synthetic_dq_map();
	struct hswep_sppr_dq_beat out = { 0 };

	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		all_pins, &out), HSWEP_SPPR_DQ_OK);
	assert_true(out.data == UINT64_MAX);
	assert_int_equal(out.ecc, 0x0f);
	map.pin[15][3] = 71; /* Exercise a non-identity permutation. */
	map.pin[17][3] = 63;
	evidence.single_act_verified = false; /* Pattern construction is not ACT. */
	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		all_pins, &out), HSWEP_SPPR_DQ_OK);
	assert_true(out.data == UINT64_MAX >> 1);
	assert_int_equal(out.ecc, 0x8f);
}

static void test_dq_proof_bound_to_rank_epoch_and_spd(void **state)
{
	struct hswep_spd_endpoint *ep = fixture(0x11, 0x60, true);
	struct hswep_sppr_evidence evidence = complete_evidence();
	struct hswep_sppr_dq_map map = synthetic_dq_map();
	struct hswep_sppr_dq_beat out = { 1, 2 };

	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, NULL, 17,
		all_pins, &out), HSWEP_SPPR_DQ_NO_PROOF);
	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 18,
		all_pins, &out), HSWEP_SPPR_DQ_NO_PROOF);
	map.rank.slot++;
	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		all_pins, &out), HSWEP_SPPR_DQ_NO_PROOF);
	map.rank.slot--;
	ep->raw[400] ^= 1;
	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		all_pins, &out), HSWEP_SPPR_DQ_NO_PROOF);
	assert_int_equal(out.data, 1);
	assert_int_equal(out.ecc, 2);
}

static void test_dq_rejects_bad_map_and_partial_backend(void **state)
{
	fixture(0x11, 0x60, true);
	struct hswep_sppr_evidence evidence = complete_evidence();
	struct hswep_sppr_dq_map map = synthetic_dq_map();
	struct hswep_sppr_dq_beat out = { 1, 2 };
	struct hswep_sppr_dq_beat no_ecc = { UINT64_MAX, 0 };

	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		no_ecc, &out), HSWEP_SPPR_DQ_PARTIAL_BACKEND);
	map.pin[0][0] = 1; /* Reject duplicates among even the non-target devices. */
	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		all_pins, &out), HSWEP_SPPR_DQ_BAD_MAP);
	map.pin[0][0] = 72;
	assert_int_equal(hswep_sppr_select_dq(&inventory, &request, &evidence, &map, 17,
		all_pins, &out), HSWEP_SPPR_DQ_BAD_MAP);
	assert_int_equal(out.data, 1);
	assert_int_equal(out.ecc, 2);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_declared_soft_does_not_prove_transport),
		cmocka_unit_test(test_capability_distinguishes_unknown_and_unsupported),
		cmocka_unit_test(test_unresolved_board_mapping),
		cmocka_unit_test(test_non_ecc_udimm),
		cmocka_unit_test(test_invalid_target),
		cmocka_unit_test(test_act_and_ecc_dq_are_independent),
		cmocka_unit_test(test_evidence_is_tied_to_snapshot_and_exact_target),
		cmocka_unit_test(test_dq_beat_uses_map_not_logical_group_index),
		cmocka_unit_test(test_dq_proof_bound_to_rank_epoch_and_spd),
		cmocka_unit_test(test_dq_rejects_bad_map_and_partial_backend),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
