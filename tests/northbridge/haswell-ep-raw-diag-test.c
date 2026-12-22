/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/raw_diag.h>
#include <tests/test.h>

static void test_zqcl(void **state)
{
	struct hswep_raw_diag_request r = { .op = HSWEP_RAW_DIAG_ZQCL, .ch = 3 };
	struct hswep_sppr_iosav_fifo fifo;
	(void)state;

	assert_true(hswep_raw_diag_pack(&r, &fifo));
	assert_int_equal(fifo.word0, 0x400);
	assert_int_equal(fifo.word1, 0x3f00e3fe);
	r.rank = 1;
	assert_true(hswep_raw_diag_pack(&r, &fifo));
	assert_int_equal(fifo.word1, 0x3f00e3fd);
}

static void test_reject_coordinates(void **state)
{
	struct hswep_raw_diag_request r = { .op = HSWEP_RAW_DIAG_ZQCL };
	struct hswep_sppr_iosav_fifo fifo = { 0x1234, 0x5678 };
	(void)state;

	r.row = 0x4000;
	assert_false(hswep_raw_diag_pack(&r, &fifo));
	r.row = 0x3fff;
	assert_false(hswep_raw_diag_pack(&r, &fifo)); /* ZQCL has no row. */
	r.row = 0;
	r.bg = 1;
	assert_false(hswep_raw_diag_pack(&r, &fifo));
	r.bg = 0;
	r.ba = 1;
	assert_false(hswep_raw_diag_pack(&r, &fifo));
	r.ba = 0;
	r.rank = 2;
	assert_false(hswep_raw_diag_pack(&r, &fifo));
	r.rank = 0;
	r.ch = 4;
	assert_false(hswep_raw_diag_pack(&r, &fifo));
	assert_int_equal(fifo.word0, 0x1234);
	assert_int_equal(fifo.word1, 0x5678);
}

static void test_unproven_opcodes(void **state)
{
	struct hswep_raw_diag_request r = { 0 };
	struct hswep_sppr_iosav_fifo fifo;
	(void)state;

	for (r.op = HSWEP_RAW_DIAG_ACT; r.op <= HSWEP_RAW_DIAG_WR; r.op++)
		assert_false(hswep_raw_diag_pack(&r, &fifo));
	assert_int_equal(HSWEP_RAW_DIAG_CAPS, 1);
	assert_false(hswep_raw_diag_pack(NULL, &fifo));
	assert_false(hswep_raw_diag_pack(&r, NULL));
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_zqcl),
		cmocka_unit_test(test_reject_coordinates),
		cmocka_unit_test(test_unproven_opcodes),
	};
	return cmocka_run_group_tests(tests, NULL, NULL);
}
