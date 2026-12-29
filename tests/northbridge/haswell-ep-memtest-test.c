/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/diagnostics/memtest.h>
#include <tests/test.h>
#include <string.h>

#define SIZE (128U << 10)
#define HIGH (1ULL << 32)
static uint8_t ram[3 * SIZE] __attribute__((aligned(64)));
static bool alias, opened, unavailable, inject_upper;
static const struct hswep_dram_range ranges[] = { { 0, SIZE * 2 }, { HIGH, HIGH + SIZE } };

bool hswep_open_window(struct hswep_dram_window *ctx)
{
	assert_false(opened);
	opened = !unavailable;
	return opened;
}

void *hswep_map_window(const struct hswep_dram_window *ctx, uint64_t address)
{
	assert_true(opened);
	if (inject_upper && address == 64) {
		ram[4] ^= 1;
		inject_upper = false;
	}
	if (address >= HIGH) {
		assert_true(address < HIGH + SIZE);
		return ram + (alias ? 0 : SIZE * 2) + (address - HIGH);
	}
	assert_true(address < SIZE * 2);
	return ram + address;
}

void hswep_close_window(const struct hswep_dram_window *ctx)
{
	assert_true(opened);
	opened = false;
}

static void test_suite(void **state)
{
	struct mt_run r;

	assert_true(mt_valid_request("mt-run 1 1 0 0 0"));
	assert_false(mt_valid_request("mt-pause"));
	assert_false(mt_valid_request("mt-run 0 1 0 0 0"));
	assert_false(mt_valid_request("mt-run 1 1 0 8 8"));
	assert_false(mt_valid_request("mt-run 1 1 0 0 0 extra"));
	unsigned int seen = 0;

	assert_true(mt_start(&r, "127 2 0 0 0", ranges, 2, NULL));
	for (int i = 0; i < 500 && r.state == MT_RUNNING; i++) {
		seen |= 1U << r.test;
		mt_tick(&r, 10000);
		assert_false(opened);
	}
	assert_int_equal(r.state, MT_PASSED);
	assert_int_equal(seen, 127);
	assert_int_equal(r.pass, 2);
	assert_int_equal(r.done, 3);
}

static void test_bounds(void **state)
{
	struct mt_run r;
	const char *bad[] = {
		"0 1 1 0 0", "128 0 1 0 0", "1 0 1441 0 0", "1 1 1 1 4096",
		"1 0 0 4096 1", "1 0 0 0", "1 1 0 0 0x", "1 -1 0 0 0",
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad); i++)
		assert_false(mt_start(&r, bad[i], ranges, 2, NULL));
	assert_true(mt_start(&r, "2 0 1 4096 4097", ranges, 2, NULL));
	assert_int_equal(r.first_mib, 4096);
	assert_int_equal(r.end_mib, 4097);
	assert_int_equal(r.chunks, 1);
	assert_true(mt_tick(&r, 10));
	r.state = MT_PAUSED;
	assert_false(mt_tick(&r, 70000));
	assert_int_equal(r.elapsed, 10);
	r.state = MT_RUNNING;
	assert_false(mt_tick(&r, 60000));
	assert_int_equal(r.state, MT_LIMIT);
}

static void test_fault(void **state)
{
	struct mt_run r;

	assert_true(mt_start(&r, "4 1 0 0 0", ranges, 2, NULL));
	for (int i = 0; i < 6; i++)
		assert_true(mt_tick(&r, 1));
	assert_int_equal(r.cursor, HIGH);
	ram[2 * SIZE + 4] ^= 8;
	ram[2 * SIZE] ^= 1;
	mt_tick(&r, 1);
	assert_int_equal(r.errors, 2);
	assert_int_equal(r.state, MT_RUNNING);
	ram[SIZE] ^= 2;
	mt_tick(&r, 1);
	mt_tick(&r, 1);
	assert_int_equal(r.errors, 3);
	assert_int_equal(r.dq_high, 0);
	assert_int_equal(r.dq_low, (8ULL << 32) | 3);
	assert_int_equal(r.state, MT_FAILED);
	assert_int_equal(r.fault, HIGH + 4);
	assert_int_equal(r.expected ^ r.actual, 8);
	assert_false(opened);
}

static void test_alias(void **state)
{
	struct mt_run r;

	alias = true;
	assert_true(mt_start(&r, "1 1 0 0 0", ranges, 2, NULL));
	mt_tick(&r, 0);
	alias = false;
	mt_tick(&r, 0);
	assert_true(r.errors > 0);
	assert_int_equal(r.state, MT_FAILED);
	assert_int_equal(r.fault, 0);
	assert_false(opened);

	inject_upper = true;
	assert_true(mt_start(&r, "1 1 0 0 0", ranges, 2, NULL));
	mt_tick(&r, 0);
	assert_int_equal(r.errors, 1);
	assert_int_equal(r.fault, 4);
	assert_int_equal(r.dq_low | r.dq_high, 1ULL << 32);

	unavailable = true;
	assert_true(mt_start(&r, "2 1 0 0 0", ranges, 2, NULL));
	mt_tick(&r, 0);
	unavailable = false;
	assert_true(r.window_failed);
	assert_int_equal(r.errors, 0);
	assert_int_equal(r.state, MT_FAILED);
}

static void test_scope(void **state)
{
	struct mt_run r;
	struct hswep_memory_map map = {
		.rank_mask = { [1] = 1, [3] = 3 },
		.spans = 1, .tad = { (1U << 8) | 1 | (3 << 2) },
	};
	struct mt_topology t = { .map = &map, .width = { [1] = 8, [3] = 4 } };
	const char *bad[] = {
		"1 1 0 0 0 2**", "1 1 0 0 0 11*", "1 1 0 0 0 108", "1 1 0 0 0 3*0",
		"1 1 0 0 0 3", "1 1 0 0 0 30g", "1 1 0 0 0 32*", "1 1 0 0 0 30f ",
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad); i++)
		assert_false(mt_start(&r, bad[i], ranges, 1, &t));
	assert_false(mt_start(&r, "1 1 0 0 0 3**", ranges, 1, NULL));
	assert_true(mt_valid_request("mt-run 127 1 0 0 0 318"));
	memset(ram, 0x5a, sizeof(ram));
	assert_true(mt_start(&r, "127 1 0 0 0 318", ranges, 1, &t));
	for (int i = 0; i < 300 && r.state == MT_RUNNING; i++)
		mt_tick(&r, 10000);
	assert_int_equal(r.state, MT_PASSED);
	for (unsigned int i = 0; i < 2 * SIZE; i++)
		assert_int_equal(ram[i], (i & 64) && (i & 16384) ? 0xff : 0x5a);

	assert_true(mt_start(&r, "2 1 0 0 0 318", ranges, 1, &t));
	mt_tick(&r, 0);
	mt_tick(&r, 0);
	ram[16448] ^= 1; /* D0, outside the compare mask */
	ram[16452] ^= 1; /* D8 */
	mt_tick(&r, 0);
	assert_int_equal(r.errors, 1);
	mt_tick(&r, 0);
	assert_int_equal(r.state, MT_FAILED);
	assert_int_equal(r.fault, 16452);
	assert_int_equal(r.dq_high, 1ULL << 32);
	assert_int_equal(r.dq_low, 0);
}

static void test_hash_and_tail(void **state)
{
	struct mt_run r;
	struct hswep_memory_map map = {
		.rank_mask = { [1] = 1, [3] = 3 },
		.spans = 2, .tad = { (1U << 8) | 1 | (3 << 2), 3 },
	};
	struct mt_topology t = { .map = &map, .ha_features = 1 << 21, .close_page = true };

	assert_true(mt_start(&r, "4 1 0 0 0 1**", ranges, 2, &t));
	assert_int_equal(r.chunks, 2);
	memset(ram, 0x5a, sizeof(ram));
	assert_true(mt_start(&r, "4 1 0 0 0 31*", ranges, 2, &t));
	assert_int_equal(r.chunks, 3);
	mt_tick(&r, 0);
	assert_int_equal(ram[192], 0);
	assert_int_equal(ram[128], 0x5a);
	assert_int_equal(ram[4096 + 192], 0x5a);
	assert_int_equal(ram[4096 + 128], 0);
	mt_tick(&r, 0);
	mt_tick(&r, 0);
	assert_int_equal(ram[SIZE * 2], 0x5a);
	assert_int_equal(ram[SIZE * 2 + 64], 0);
}

static void test_exact_line(void **state)
{
	struct mt_run r;
	struct hswep_memory_map map = {
		.rank_mask = { [3] = 3 }, .spans = 1, .tad = { 3 },
	};
	struct mt_topology t = { .map = &map, .width = { [3] = 4 } };
	const char *bad[] = {
		"128 1 1 0 0 318", "128 1 1 @ * 318", "128 1 1 @100002000 64 318",
		"128 1 1 @2000 * 3**", "128 1 1 @2000 * 318 extra", "128 1 1 @2000 31 318",
		"128 1 1 @2000 36 318", "128 1 1 @2000 * 308", "128 1 1 @2000 * 118",
		"128 1 1 @40000 * 30*", "128 1 1 @1000000002000 * 318",
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad); i++)
		assert_false(mt_start(&r, bad[i], ranges, 2, &t));
	assert_true(mt_valid_request("mt-run 128 2 1 @100002005 * 318"));
	memset(ram, 0x5a, sizeof(ram));
	assert_true(mt_start(&r, "128 2 1 @100002005 * 318", ranges, 2, &t));
	assert_int_equal(r.line_addr, HIGH + 0x2000);
	assert_int_equal(r.chunks, 16);
	for (int i = 0; i < 32; i++) {
		assert_true(mt_tick(&r, 1));
		assert_false(opened);
		if (i == 8) {
			assert_int_equal(r.stimulus, 64);
			assert_int_equal(ram[2 * SIZE + 0x2004], 1);
		}
	}
	assert_int_equal(r.state, MT_PASSED);
	assert_int_equal(r.stimulus, 71);
	for (unsigned int i = 0; i < sizeof(ram); i++)
		if (i < 2 * SIZE + 0x2000 || i >= 2 * SIZE + 0x2040)
			assert_int_equal(ram[i], 0x5a);
	assert_true(mt_start(&r, "128 1 0 @2000 63 31*", ranges, 2, &t));
	assert_int_equal(r.chunks, 10);
	for (int i = 0; i < 10; i++)
		mt_tick(&r, 1);
	assert_int_equal(r.stimulus, 127);
	assert_int_equal(ram[0x2007], 0x7f);
	assert_true(mt_start(&r, "128 1 1 @0 * 30*", ranges, 2, &t));
	assert_int_equal(r.chunks, 136);
}

static void test_exact_pair(void **state)
{
	struct mt_run r;
	struct hswep_memory_map map = {
		.rank_mask = { [3] = 3 }, .spans = 1, .tad = { 3 },
	};
	struct mt_topology t = { .map = &map, .width = { [3] = 4 } };
	const char *bad[] = {
		"128 1 1 @2000^5 * 318", "128 1 1 @2000^48 * 318",
		"128 1 1 @2000^13 * 318", "128 1 1 @2000^28 * 318",
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad); i++)
		assert_false(mt_start(&r, bad[i], ranges, 2, &t));
	assert_true(mt_start(&r, "128 1 1 @2000^32 33 318", ranges, 2, &t));
	assert_true(mt_tick(&r, 1));
	assert_int_equal(r.errors, 0);
	for (unsigned int i = 0; i < 64; i++)
		assert_int_equal(ram[0x2000 + i] ^ ram[2 * SIZE + 0x2000 + i],
				 i % 8 == 4 ? 2 : 0);
	alias = true;
	while (r.state == MT_RUNNING)
		mt_tick(&r, 1);
	alias = false;
	assert_int_equal(r.state, MT_FAILED);
	assert_int_equal(r.fault, 0x2004);
	assert_int_equal(r.dq_high, 1ULL << 33);
	assert_int_equal(r.dq_low, 1ULL << 33);
}

static void test_exact_interleave(void **state)
{
	struct mt_run r;
	struct hswep_memory_map map = {
		.rank_mask = { [1] = 1, [3] = 3 },
		.spans = 1, .tad = { (1U << 8) | 1 | (3 << 2) },
	};
	struct mt_topology t = { .map = &map, .ha_features = 1 << 21, .close_page = true };

	assert_true(mt_start(&r, "128 1 1 @1080 * 31*", ranges, 1, &t));
	assert_false(mt_start(&r, "128 1 1 @10c0 * 31*", ranges, 1, &t));
	assert_false(mt_start(&r, "128 1 1 @1080 * 30*", ranges, 1, &t));
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_suite),
		cmocka_unit_test(test_exact_line),
		cmocka_unit_test(test_exact_pair),
		cmocka_unit_test(test_exact_interleave),
		cmocka_unit_test(test_bounds),
		cmocka_unit_test(test_fault),
		cmocka_unit_test(test_alias),
		cmocka_unit_test(test_scope),
		cmocka_unit_test(test_hash_and_tail),
	};
	return cmocka_run_group_tests(tests, NULL, NULL);
}
