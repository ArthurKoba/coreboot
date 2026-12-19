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

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(ddr4_speed_mhz_to_mts_test),
		cmocka_unit_test(ddr4_spd_timings_test),
		cmocka_unit_test(ddr4_timing_failures_test),
		cmocka_unit_test(ddr4_common_timings_test),
		cmocka_unit_test(ddr4_high_cas_range_test),
	};

	return cb_run_group_tests(tests, NULL, NULL);
}
