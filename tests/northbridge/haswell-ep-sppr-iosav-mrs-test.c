/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/sppr_iosav_fifo.h>
#include <northbridge/intel/haswell_ep/sppr_lab.h>
#include <tests/test.h>

/* Artificial topology: one unmirrored CS0, no side-B translation.
 * These are logical payload-to-FIFO tests, not a way to send PPR commands.
 */
static bool encode_test_mrs(uint32_t normal_mr4, enum hswep_sppr_step step,
			    struct hswep_sppr_iosav_fifo *fifo)
{
	struct hswep_sppr_mrs mrs;

	return hswep_sppr_lab_mrs(SPPR_MR_PROFILE_MICRON_8GB_REV_T, normal_mr4,
				  step, &mrs) &&
		hswep_sppr_iosav_pack_fifo(0, mrs.address, mrs.mr, 8, 63, fifo);
}

static void test_soft_entry_exit(void **state)
{
	struct hswep_sppr_iosav_fifo fifo;

	assert_true(encode_test_mrs(0x400, SPPR_ENTER, &fifo));
	assert_int_equal(fifo.word0, 0x04000420);
	assert_int_equal(fifo.word1, 0x3f0083fe);
	assert_true(encode_test_mrs(0x400, SPPR_EXIT, &fifo));
	assert_int_equal(fifo.word0, 0x04000400);
	assert_int_equal(fifo.word1, 0xbf0083fe);
	assert_false(encode_test_mrs(0x2000, SPPR_ENTER, &fifo));
	assert_false(encode_test_mrs(0x20, SPPR_ENTER, &fifo));
	assert_false(encode_test_mrs(0x20000, SPPR_ENTER, &fifo));
}

static void test_guard_payloads(void **state)
{
	static const enum hswep_sppr_step steps[] = {
		SPPR_GUARD_0, SPPR_GUARD_1, SPPR_GUARD_2, SPPR_GUARD_3,
	};
	static const uint32_t values[] = { 0xcff, 0x7ff, 0xbff, 0x3ff };
	static const uint32_t controls[] = { 0xbf0083fe, 0x3f0083fe, 0x3f0083fe, 0xbf0083fe };
	struct hswep_sppr_iosav_fifo fifo;

	for (unsigned int i = 0; i < 4; i++) {
		assert_true(encode_test_mrs(0, steps[i], &fifo));
		assert_int_equal(fifo.word0, values[i]);
		assert_int_equal(fifo.word1, controls[i]);
	}
	assert_false(encode_test_mrs(0, SPPR_ACT_ONE, &fifo));
	assert_false(encode_test_mrs(0, SPPR_SELECT_WR, &fifo));
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_soft_entry_exit),
		cmocka_unit_test(test_guard_payloads),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
