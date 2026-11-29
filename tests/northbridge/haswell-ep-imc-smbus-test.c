/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/imc_smbus.h>
#include <string.h>
#include <tests/test.h>

static uint32_t config[1024] __aligned(4096);

static void init_config(void)
{
	memset(config, 0, sizeof(config));
	config[0] = 0x2fa88086;
	config[0x1a0 / 4] = 0x445c0fa0;
	config[0x180 / 4] = 0xa00000ff;
	config[0x184 / 4] = 0x04020000;
	config[0x188 / 4] = 0xac000000;
	config[0x190 / 4] = 0x8000000c;
	config[0x194 / 4] = 0x04020000;
	config[0x198 / 4] = 0xac000000;
}

static void test_snapshot(void **unused)
{
	struct hswep_smbus_state state;
	uint32_t before[1024];

	init_config();
	memcpy(before, config, sizeof(config));
	assert_true(hswep_smbus_snapshot(config, &state));
	assert_int_equal(state.period, 0x445c0fa0);
	assert_int_equal(state.segment[0].status, 0xa00000ff);
	assert_int_equal(state.segment[1].status, 0x8000000c);
	assert_int_equal(state.segment[1].command, 0x04020000);
	assert_int_equal(state.segment[1].control, 0xac000000);
	assert_memory_equal(config, before, sizeof(config));
	config[0] = 0x2f688086;
	assert_true(hswep_smbus_snapshot(config, &state));
}

static void test_snapshot_rejects_bad_config(void **unused)
{
	struct hswep_smbus_state state;
	struct hswep_smbus_state before;

	init_config();
	memset(&state, 0xa5, sizeof(state));
	before = state;
	assert_false(hswep_smbus_snapshot(NULL, &state));
	assert_false(hswep_smbus_snapshot(config + 1, &state));
	assert_false(hswep_smbus_snapshot(config, NULL));
	config[0] = 0xffffffff;
	assert_false(hswep_smbus_snapshot(config, &state));
	init_config();
	config[0x198 / 4] = 0xffffffff;
	assert_false(hswep_smbus_snapshot(config, &state));
	assert_memory_equal(&state, &before, sizeof(state));
}

static void test_completion(void **unused)
{
	struct hswep_smbus_segment seg = {
		.status = 0x8000000c,
		.command = 0x04020000,
		.control = 0xac000000,
	};
	uint8_t data = 0xa5;

	assert_int_equal(hswep_smbus_address(&seg), 0x54);
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_OK);
	assert_int_equal(data, 0x0c);
	data = 0xa5;
	seg.status |= 1u << 29;
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_ERROR);
	seg.status |= 1u << 28;
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_PENDING);
	seg.status = 0x8000000c;
	seg.command |= 1u << 31;
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_PENDING);
	seg.command = 0x04020000 | (1u << 29);
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_UNAVAILABLE);
	seg.command = 0x04020000 | (1u << 27);
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_UNAVAILABLE);
	seg.command = 0x04020000;
	seg.status = 0;
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_PENDING);
	seg.control = 0xffffffff;
	assert_int_equal(hswep_smbus_read_result(&seg, &data), HSWEP_SMBUS_UNAVAILABLE);
	assert_int_equal(data, 0xa5);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_snapshot),
		cmocka_unit_test(test_snapshot_rejects_bad_config),
		cmocka_unit_test(test_completion),
	};

	return cb_run_group_tests(tests, NULL, NULL);
}
