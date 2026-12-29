/* SPDX-License-Identifier: GPL-2.0-only */

#include <device/dram/ddr4.h>
#include <tests/test.h>
#include <string.h>

static void ddr4_speed_mhz_to_mts_test(void **state)
{
	assert_int_equal(0, ddr4_speed_mhz_to_reported_mts(0));
	assert_int_equal(0, ddr4_speed_mhz_to_reported_mts(667));

	assert_int_equal(1600, ddr4_speed_mhz_to_reported_mts(668));
	assert_int_equal(1600, ddr4_speed_mhz_to_reported_mts(800));

	assert_int_equal(1866, ddr4_speed_mhz_to_reported_mts(801));
	assert_int_equal(1866, ddr4_speed_mhz_to_reported_mts(933));
	assert_int_equal(1866, ddr4_speed_mhz_to_reported_mts(934));

	assert_int_equal(2133, ddr4_speed_mhz_to_reported_mts(1066));
	assert_int_equal(2133, ddr4_speed_mhz_to_reported_mts(1067));

	assert_int_equal(2400, ddr4_speed_mhz_to_reported_mts(1200));

	assert_int_equal(2666, ddr4_speed_mhz_to_reported_mts(1333));

	assert_int_equal(2933, ddr4_speed_mhz_to_reported_mts(1466));

	assert_int_equal(3200, ddr4_speed_mhz_to_reported_mts(1467));
	assert_int_equal(3200, ddr4_speed_mhz_to_reported_mts(1600));

	assert_int_equal(0, ddr4_speed_mhz_to_reported_mts(1601));
	assert_int_equal(0, ddr4_speed_mhz_to_reported_mts(INT16_MAX));
}

static void set_base_crc(spd_ddr4_raw_data spd)
{
	uint16_t crc = ddr_crc16(spd, 126);

	spd[126] = crc;
	spd[127] = crc >> 8;
}

static void init_timing_spd(spd_ddr4_raw_data spd)
{
	/* A synthetic DDR4 SPD with negative fine offsets and a non-contiguous
	   CAS mask, representing a conventional 2400 MT/s speed bin. */
	memset(spd, 0, SPD_SIZE_MAX_DDR4);
	spd[0] = 0x23;
	spd[1] = 0x11;
	spd[2] = SPD_MEMORY_TYPE_DDR4_SDRAM;
	spd[3] = SPD_DDR4_DIMM_TYPE_UDIMM;
	spd[18] = 7; spd[19] = 13;
	spd[20] = 0xf4; spd[21] = 3;
	spd[24] = 100; spd[25] = 100; spd[26] = 100;
	spd[27] = 0x10; spd[28] = 233; spd[29] = 110;
	spd[30] = 0xf0; spd[31] = 0x0a;
	spd[32] = 0x20; spd[33] = 0x08;
	spd[34] = 0; spd[35] = 5;
	spd[37] = 168; spd[38] = 27; spd[39] = 40; spd[40] = 40;
	spd[42] = 120; spd[44] = 20; spd[45] = 60;
	spd[118] = (uint8_t)-100; spd[119] = (uint8_t)-75;
	spd[121] = (uint8_t)-5; spd[122] = (uint8_t)-5;
	spd[123] = (uint8_t)-5; spd[124] = (uint8_t)-25;
	spd[125] = (uint8_t)-42;
	set_base_crc(spd);
}

static void ddr4_spd_timings_test(void **state)
{
	spd_ddr4_raw_data spd;
	struct ddr4_spd_timings t;
	struct ddr4_cycle_minima cycles;
	const uint32_t expected[] = {
		12495, 12495, 12495, 29125, 45750,
		350000, 260000, 160000, 21000,
		3300, 4900, 5000, 15000, 2500, 7500,
	};

	init_timing_spd(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_OK);
	assert_int_equal(t.tck_min_ps, 833);
	assert_int_equal(t.tck_max_ps, 1600);
	assert_memory_equal(t.minimum_ps, expected, sizeof(expected));
	assert_int_equal(t.cas_supported, 0x3f4ull << 7);

	/* CL10 is missing; the next supported CL is 11 at 1600 MT/s. */
	assert_true(ddr4_timing_minima(&t, 1250, UINT64_MAX, 18000, &cycles));
	assert_int_equal(cycles.cas, 11);
	assert_int_equal(cycles.minimum[DDR4_TRCD], 10);
	assert_int_equal(cycles.minimum[DDR4_TRFC1], 280);
	assert_true(ddr4_timing_minima(&t, 937, UINT64_MAX, 18000, &cycles));
	assert_int_equal(cycles.cas, 14);
	assert_int_equal(cycles.minimum[DDR4_TRCD], 14);
	assert_int_equal(cycles.minimum[DDR4_TRFC1], 374);
	assert_true(ddr4_timing_minima(&t, 937, 1ull << 15, 18000, &cycles));
	assert_int_equal(cycles.cas, 15);
}

static void ddr4_timing_failures_test(void **state)
{
	spd_ddr4_raw_data spd;
	struct ddr4_spd_timings t, before;
	struct ddr4_cycle_minima cycles = { .tck_ps = 123 };
	struct ddr4_cycle_minima saved = cycles;

	init_timing_spd(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_OK);
	before = t;
	spd[24] ^= 1;
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_CRC_ERROR);
	assert_memory_equal(&t, &before, sizeof(t));
	init_timing_spd(spd);
	spd[17] = 1;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_INVALID_FIELD);
	init_timing_spd(spd);
	spd[18] = 0;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_INVALID_FIELD);
	init_timing_spd(spd);
	spd[42] = 0;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_INVALID_FIELD);
	assert_memory_equal(&t, &before, sizeof(t));

	assert_false(ddr4_timing_minima(&t, 0, UINT64_MAX, 18000, &cycles));
	assert_false(ddr4_timing_minima(&t, 832, UINT64_MAX, 18000, &cycles));
	assert_false(ddr4_timing_minima(&t, 1601, UINT64_MAX, 18000, &cycles));
	assert_false(ddr4_timing_minima(&t, 1250, 1ull << 10, 18000, &cycles));
	assert_false(ddr4_timing_minima(&t, 1250, UINT64_MAX, 13000, &cycles));
	assert_memory_equal(&cycles, &saved, sizeof(cycles));
}

static void ddr4_common_timings_test(void **state)
{
	spd_ddr4_raw_data spd;
	struct ddr4_spd_timings a, b, saved;
	struct ddr4_cycle_minima cycles;

	init_timing_spd(spd);
	assert_int_equal(spd_decode_ddr4_timings(&a, spd), SPD_STATUS_OK);
	b = a;
	b.tck_min_ps = 1000;
	b.tck_max_ps = 1400;
	b.minimum_ps[DDR4_TRFC1] = 550000;
	b.cas_supported = (1ull << 13) | (1ull << 14);
	assert_true(ddr4_merge_timings(&a, &b));
	assert_int_equal(a.tck_min_ps, 1000);
	assert_int_equal(a.tck_max_ps, 1400);
	assert_int_equal(a.minimum_ps[DDR4_TRFC1], 550000);
	assert_int_equal(a.cas_supported, b.cas_supported);
	assert_true(ddr4_timing_minima(&a, 1250, UINT64_MAX, 18000, &cycles));
	assert_int_equal(cycles.cas, 13);
	assert_int_equal(cycles.minimum[DDR4_TRFC1], 440);
	saved = a;
	b.cas_supported = 1ull << 15;
	assert_false(ddr4_merge_timings(&a, &b));
	assert_memory_equal(&a, &saved, sizeof(a));
	b = saved;
	b.tck_min_ps = 1500;
	b.tck_max_ps = 1600;
	assert_false(ddr4_merge_timings(&a, &b));
	assert_memory_equal(&a, &saved, sizeof(a));
}

static void ddr4_high_cas_range_test(void **state)
{
	spd_ddr4_raw_data spd;
	struct ddr4_spd_timings t;

	init_timing_spd(spd);
	spd[20] = 1;
	spd[21] = 0;
	spd[23] = 0xa0;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_OK);
	assert_int_equal(t.cas_supported, (1ull << 23) | (1ull << 52));
	spd[23] |= 0x40;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_INVALID_FIELD);
}

static void ddr4_rev10_rdimm_test(void **state)
{
	/* Two-rank x4 DDR4-2133 RDIMM. Only the CRC-protected blocks matter. */
	spd_ddr4_raw_data spd = {
		[0] = 0x23, 0x10, 0x0c, 0x01, 0x84, 0x21, 0x00, 0x08,
			0x00, 0x00, 0x00, 0x03, 0x08, 0x0b, 0x80, 0x00,
		[16] = 0x00, 0x00, 0x08, 0x0c, 0xf4, 0x03, 0x00, 0x00,
			0x6c, 0x6c, 0x6c, 0x11, 0x08, 0x74, 0x20, 0x08,
		[32] = 0x00, 0x05, 0x70, 0x03, 0x00, 0x78, 0x1e, 0x2b,
			0x2e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		[48] = 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x0b, 0x0b, 0x0b, 0x0b,
		[64] = 0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b,
			0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x00, 0x00,
		[112] = 0x00, 0x00, 0x00, 0x00, 0x00, 0x86, 0xb5, 0xce,
			0x00, 0x00, 0x00, 0x00, 0x00, 0xc2, 0x00, 0xa2,
		[128] = 0x11, 0x11, 0x00, 0x09, 0x00, 0x80, 0xb3, 0x30,
			0x01, 0x65, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
		[240] = 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x54, 0xed,
		[320] = 0x80, 0xce,
		[350] = 0x80, 0xad,
	};
	struct dimm_attr_ddr4_st d = { 0 };
	struct ddr4_spd_timings t;

	assert_int_equal(spd_decode_ddr4(&d, spd), SPD_STATUS_OK);
	assert_int_equal(d.dimm_type, SPD_DDR4_DIMM_TYPE_RDIMM);
	assert_int_equal(d.ranks, 2);
	assert_int_equal(d.size_mb, 16384);
	assert_int_equal(d.manufacturer_id, 0xce80);
	assert_int_equal(d.max_speed_mts, 2133);
	assert_int_equal(d.sdram_width, 0);
	assert_true(d.ecc_extension);
	assert_true(d.rcd.valid && d.rank1_mirrored);
	assert_int_equal(d.rcd.ca_drive, 0x65);
	assert_int_equal(d.rcd.clock_drive, 5);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_OK);
	assert_int_equal(t.tck_min_ps, 938);
	assert_int_equal(t.minimum_ps[DDR4_TWR], 15000);
	assert_int_equal(t.minimum_ps[DDR4_TWTR_S], 2500);
	assert_int_equal(t.minimum_ps[DDR4_TWTR_L], 7500);
	struct ddr4_cycle_minima cycles;
	assert_true(ddr4_timing_minima_ratio(&t, 15000, 16, UINT64_MAX, 18000, &cycles));
	assert_int_equal(cycles.tck_ps, 938);
	assert_int_equal(cycles.minimum[DDR4_TWR], 16);
	assert_int_equal(cycles.minimum[DDR4_TWTR_L], 8);
	assert_int_equal(cycles.minimum[DDR4_TWTR_S], 3);
	assert_int_equal(t.tck_min_ps, 938);
	t.tck_min_ps = 939;
	assert_false(ddr4_timing_minima_ratio(&t, 15000, 16, UINT64_MAX, 18000, &cycles));
	t.tck_min_ps = 938;
	t.minimum_ps[DDR4_TWR]++;
	assert_true(ddr4_timing_minima_ratio(&t, 15000, 16, UINT64_MAX, 18000, &cycles));
	assert_int_equal(cycles.minimum[DDR4_TWR], 17);
	t.minimum_ps[DDR4_TWR] = UINT32_MAX;
	assert_false(ddr4_timing_minima_ratio(&t, 15000, 16, UINT64_MAX, 18000, &cycles));
	assert_false(ddr4_timing_minima_ratio(&t, 15000, 0, UINT64_MAX, 18000, &cycles));
	assert_int_equal(cycles.minimum[DDR4_TWR], 17);

	spd[137] ^= 1;
	assert_int_equal(spd_decode_ddr4(&d, spd), SPD_STATUS_CRC_ERROR);
	spd[137] ^= 1;
	spd[3] = SPD_DDR4_DIMM_TYPE_UDIMM;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4(&d, spd), SPD_STATUS_OK);
	assert_false(d.rcd.valid);
	assert_true(d.rank1_mirrored); /* UDIMM byte 131 is 0x09. */
	spd[131] = 0;
	assert_int_equal(spd_decode_ddr4(&d, spd), SPD_STATUS_CRC_ERROR);
	uint16_t crc = ddr_crc16(spd + 128, 126);
	spd[254] = crc;
	spd[255] = crc >> 8;
	assert_int_equal(spd_decode_ddr4(&d, spd), SPD_STATUS_OK);
	assert_false(d.rank1_mirrored);
	assert_int_equal(d.rcd.ca_drive, 0);
	assert_int_equal(d.rcd.clock_drive, 0);
	spd[42] = 120;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_INVALID_FIELD);
	spd[42] = 0;
	spd[1] = 0x11;
	set_base_crc(spd);
	assert_int_equal(spd_decode_ddr4_timings(&t, spd), SPD_STATUS_INVALID_FIELD);
}

static void ddr4_spd_ppr_capability_test(void **state)
{
	(void)state;
	spd_ddr4_raw_data spd = { 0x23, 0x11, SPD_MEMORY_TYPE_DDR4_SDRAM };
	static const struct {
		uint8_t raw;
		enum ddr4_spd_ppr_capability expected;
	} cases[] = {
		{ 0x00, SPD_DDR4_PPR_NOT_ADVERTISED },
		{ 0x40, SPD_DDR4_PPR_ADVERTISED_HARD_ONLY },
		{ 0x60, SPD_DDR4_PPR_ADVERTISED_SOFT },
		{ 0x20, SPD_DDR4_PPR_UNKNOWN },
		{ 0x61, SPD_DDR4_PPR_UNKNOWN },
		{ 0x80, SPD_DDR4_PPR_UNKNOWN },
		{ 0xc0, SPD_DDR4_PPR_UNKNOWN },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		spd[9] = cases[i].raw;
		set_base_crc(spd);
		assert_int_equal(spd_ddr4_ppr_capability(spd, 128), cases[i].expected);
	}

	spd[9] = 0x60;
	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 127), SPD_DDR4_PPR_UNKNOWN);
	assert_int_equal(spd_ddr4_ppr_capability(NULL, 128), SPD_DDR4_PPR_UNKNOWN);
	spd[126] ^= 1;
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128), SPD_DDR4_PPR_UNKNOWN);
	spd[2] = SPD_MEMORY_TYPE_SDRAM_DDR3;
	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128), SPD_DDR4_PPR_UNKNOWN);
	spd[2] = SPD_MEMORY_TYPE_DDR4_SDRAM;
	spd[1] = 0x21;
	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128), SPD_DDR4_PPR_UNKNOWN);
}

static void ddr4_spd_ppr_revision_test(void **state)
{
	(void)state;
	spd_ddr4_raw_data spd = { 0x23, 0x10, SPD_MEMORY_TYPE_DDR4_SDRAM, 0x01 };

	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128),
			 SPD_DDR4_PPR_NOT_ADVERTISED);

	spd[9] = 0x40;
	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128),
			 SPD_DDR4_PPR_ADVERTISED_HARD_ONLY);

	spd[9] = 0x60;
	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128), SPD_DDR4_PPR_UNKNOWN);

	spd[1] = 0x11;
	/* A different revision without matching base CRC is still invalid. */
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128), SPD_DDR4_PPR_UNKNOWN);
	set_base_crc(spd);
	assert_int_equal(spd_ddr4_ppr_capability(spd, 128), SPD_DDR4_PPR_ADVERTISED_SOFT);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(ddr4_speed_mhz_to_mts_test),
		cmocka_unit_test(ddr4_spd_timings_test),
		cmocka_unit_test(ddr4_rev10_rdimm_test),
		cmocka_unit_test(ddr4_timing_failures_test),
		cmocka_unit_test(ddr4_common_timings_test),
		cmocka_unit_test(ddr4_high_cas_range_test),
		cmocka_unit_test(ddr4_spd_ppr_capability_test),
		cmocka_unit_test(ddr4_spd_ppr_revision_test),
	};

	return cb_run_group_tests(tests, NULL, NULL);
}
