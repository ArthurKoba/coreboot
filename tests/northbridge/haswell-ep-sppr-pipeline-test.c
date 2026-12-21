/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <northbridge/intel/haswell_ep/sppr_policy.h>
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

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_archived_ch3_is_not_advertised),
		cmocka_unit_test(test_synthetic_unknown_vs_unsupported_spd),
		cmocka_unit_test(test_synthetic_geometry_and_slot_binding),
		cmocka_unit_test(test_synthetic_act_and_ecc_dq_remain_independent),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
