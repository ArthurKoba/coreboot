/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/early_diag.h>
#include <northbridge/intel/haswell_ep/memory_map.h>
#include <northbridge/intel/haswell_ep/raw_diag.h>
#include <device/dram/ddr4.h>
#include <tests/test.h>

static unsigned int feed(struct hswep_early_diag_line *line, const char *input,
			 enum hswep_early_diag_command *command)
{
	unsigned int commands = 0;
	for (; *input; input++)
		commands += hswep_early_diag_line_byte(line, *input, command);
	return commands;
}

static void test_commands(void **state)
{
	(void)state;
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command = HSWEP_DIAG_INVALID;
	assert_int_equal(feed(&line, "cpu\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_CPU);
	assert_int_equal(feed(&line, "cpu turbo\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_CPU_TURBO);
	assert_int_equal(feed(&line, "cpu +1\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_CPU_PLUS_ONE);
	assert_int_equal(feed(&line, "cpu +2\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "cpu stock\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_CPU_STOCK);
	assert_int_equal(feed(&line, "fan\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_FAN);
	assert_int_equal(feed(&line, "fan auto\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_FAN_AUTO);
	assert_int_equal(feed(&line, "fan full\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_FAN_FULL);
	assert_int_equal(feed(&line, "fan fullx\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "step", &command), 0);
	assert_int_equal(feed(&line, "\r\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_STEP);
	assert_int_equal(feed(&line, "memtest\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_MEMTEST);
	assert_int_equal(feed(&line, "ecc-test\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ECC_TEST);
	assert_int_equal(feed(&line, "ecc-cpu\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ECC_CPU);
	assert_int_equal(feed(&line, "ecc-reverse\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ECC_REVERSE);
	assert_int_equal(feed(&line, "ecc-hold\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ECC_HOLD);
	assert_int_equal(feed(&line, "ecc-ranks\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ECC_RANKS);
	assert_int_equal(feed(&line, "ecc-test 1\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "row-mode\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ROW_MODE);
	assert_int_equal(feed(&line, "row-mode 1\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ISOLATE);
	assert_int_equal(feed(&line, "dqs 31\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_DQS);
	assert_int_equal(feed(&line, "dqs 32\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "row-test 30121c123\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ROW_TEST);
	assert_int_equal(feed(&line, "row-scan 300007fc0\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_ROW_SCAN);
	assert_int_equal(feed(&line, "dq-trace 30100000008\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_DQ_TRACE);
	uint32_t target;
	assert_true(hswep_dq_parse("dq-loop 30100101", &target));
	assert_int_equal(target, 0x30100101);
	assert_false(hswep_dq_parse("dq-loop 31100101", &target));
	assert_false(hswep_dq_parse("dq-loop 30200101", &target));
	assert_false(hswep_dq_parse("dq-loop 30140000", &target));
	assert_false(hswep_dq_parse("dq-loop 30100000", &target));
	assert_false(hswep_dq_parse("dq-loop 3010000g", &target));
	assert_int_equal(feed(&line, "dq-loop 3013ffff\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_DQ_LOOP);
	struct hswep_dq_request req;

	assert_true(hswep_dq_parse_set("dq-set 3 00100 20000 1000 050", &req));
	assert_int_equal(req.channel, 3);
	assert_int_equal(req.masks[0], 0x100);
	assert_int_equal(req.masks[1], 0x20000);
	assert_int_equal(req.hz, 1000);
	assert_int_equal(req.duty, 50);
	assert_true(hswep_dq_parse_set("dq-set 1 000ff 00000 0000 100", &req));
	assert_false(hswep_dq_parse_set("dq-set 2 00001 00000 0000 100", &req));
	assert_false(hswep_dq_parse_set("dq-set 3 00000 00000 0000 100", &req));
	assert_false(hswep_dq_parse_set("dq-set 3 00001 40000 0000 100", &req));
	assert_false(hswep_dq_parse_set("dq-set 3 0000x 00001 0000 100", &req));
	assert_true(hswep_dq_parse_set("dq-set 3 00001 00000 9999 050", &req));
	assert_int_equal(req.hz, 9999);
	assert_false(hswep_dq_parse_set("dq-set 3 00001 00000 10000 050", &req));
	assert_false(hswep_dq_parse_set("dq-set 3 00001 00000 0000 050", &req));
	assert_false(hswep_dq_parse_set("dq-set 3 00001 00000 0001 009", &req));
	assert_int_equal(feed(&line, "dq-stop\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_DQ_STOP);
	assert_int_equal(feed(&line, "sppr-a5 30100000008\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_SPPR_A5);
	assert_int_equal(feed(&line, "sppr-a5 301000000\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "sppr 30121c12311\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_SOFT_PPR);
	assert_int_equal(feed(&line, "sppr 30121c123\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "hppr 30121c12311\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(hswep_early_diag_next(HSWEP_DIAG_ROWS, true), HSWEP_DIAG_ECC);
	assert_false(hswep_early_diag_can_handoff(HSWEP_DIAG_ROWS, true, true));
	assert_int_equal(feed(&line, "memtest-full\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_MEMTEST_FULL);
	struct hswep_ddr_limit limit;
	assert_int_equal(feed(&line, "ddr-max 2400\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_DDR_LIMIT);
	assert_true(hswep_parse_ddr_limit("ddr-max 2666 05 10", &limit));
	assert_int_equal(limit.mts, 2666);
	assert_int_equal(limit.wtr_s, 5);
	assert_int_equal(limit.wtr_l, 10);
	assert_false(hswep_parse_ddr_limit("ddr-max 2933", &limit));
	assert_false(hswep_parse_ddr_limit("ddr-max 2400 06 16", &limit));
	assert_false(hswep_parse_ddr_limit("ddr-max 2400 09 04", &limit));
	assert_false(hswep_parse_ddr_limit("ddr-max 2400 A5 11", &limit));
	struct ddr4_cycle_minima t = {
		.tck_ps = 938, .minimum = { [DDR4_TWTR_S] = 3, [DDR4_TWTR_L] = 11 },
	};
	assert_true(hswep_parse_ddr_limit("ddr-max 2133 05 10", &limit));
	assert_true(hswep_apply_wtr_floors(&limit, &t));
	assert_int_equal(t.minimum[DDR4_TWTR_S], 5);
	assert_int_equal(t.minimum[DDR4_TWTR_L], 11);
	assert_true(hswep_parse_ddr_limit("ddr-max 2666 05 12", &limit));
	assert_true(hswep_apply_wtr_floors(&limit, &t));
	assert_int_equal(t.minimum[DDR4_TWTR_L], 12);
	assert_true(hswep_parse_ddr_limit("ddr-max 2133", &limit));
	assert_false(hswep_apply_wtr_floors(&limit, &t));
	assert_int_equal(limit.wtr_l, 0);
	assert_int_equal(feed(&line, "memtest 1\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "boot-ecc\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_BOOT_ECC);
	assert_int_equal(feed(&line, "boot-ecc 1\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "continue\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_CONTINUE);
	assert_int_equal(feed(&line, "exit\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_CONTINUE);
	assert_int_equal(feed(&line, "ping\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_PING);
	assert_int_equal(feed(&line, "resetx\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "reset\r\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_RESET);
	assert_int_equal(feed(&line, "identity\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_IDENTITY);
	assert_int_equal(feed(&line, "next\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_STEP);
}

static void test_invalid_commands(void **state)
{
	(void)state;
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command;
	assert_int_equal(feed(&line, "udr 0x3ff\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "xmark-on\x1b\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "0123456789012345678901234continue\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "mark-on\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_MARK_ON);
}

static void test_ecc_population(void **state)
{
	struct hswep_memory_map map = { .rank_mask = { [3] = 3 } };

	assert_false(hswep_ecc_test_supported(&map, HSWEP_ECC_CPU));
	assert_false(hswep_ecc_test_supported(&map, HSWEP_ECC_RANKS));
	map.ecc = true;
	assert_true(hswep_ecc_test_supported(&map, HSWEP_ECC_RANKS));
	map.rank_mask[1] = 1;
	assert_false(hswep_ecc_test_supported(&map, HSWEP_ECC_RANKS));
	map.rank_mask[3] = 0;
	assert_true(hswep_ecc_test_supported(&map, HSWEP_ECC_ZERO));
	assert_false(hswep_ecc_test_supported(&map, HSWEP_ECC_RANKS));
}

static void test_required_stages(void **state)
{
	(void)state;
	enum hswep_early_diag_stage next = HSWEP_DIAG_MEMORY;
	next = hswep_early_diag_next(next, true);
	assert_int_equal(next, HSWEP_DIAG_ECC);
	next = hswep_early_diag_next(next, true);
	assert_int_equal(next, HSWEP_DIAG_CBMEM);
	next = hswep_early_diag_next(next, true);
	assert_int_equal(next, HSWEP_DIAG_HANDOFF);
	assert_int_equal(hswep_early_diag_next(next, true), HSWEP_DIAG_HANDOFF);
}

static void test_handoff_requires_all_stages(void **state)
{
	(void)state;
	for (enum hswep_early_diag_stage s = HSWEP_DIAG_MEMORY; s <= HSWEP_DIAG_ROWS; s++) {
		for (unsigned int map = 0; map < 2; map++)
			for (unsigned int cbmem = 0; cbmem < 2; cbmem++)
				assert_int_equal(hswep_early_diag_can_handoff(s, map, cbmem),
						 s == HSWEP_DIAG_HANDOFF && map && cbmem);
	}
}

static void test_sppr_window_before_normal(void **state)
{
	(void)state;
	for (enum hswep_early_diag_stage s = HSWEP_DIAG_MEMORY; s <= HSWEP_DIAG_ROWS; s++) {
		for (unsigned int map = 0; map < 2; map++)
			for (unsigned int cbmem = 0; cbmem < 2; cbmem++)
				assert_int_equal(hswep_early_diag_sppr_in_window(s, map, cbmem),
						 s == HSWEP_DIAG_ROWS && map && !cbmem);
	}
}

static void test_failure_latches(void **state)
{
	(void)state;
	for (enum hswep_early_diag_stage s = HSWEP_DIAG_MEMORY; s < HSWEP_DIAG_HANDOFF; s++)
		assert_int_equal(hswep_early_diag_next(s, false), HSWEP_DIAG_FAILED);
	assert_int_equal(hswep_early_diag_next(HSWEP_DIAG_FAILED, true), HSWEP_DIAG_FAILED);
}

static void test_udr_mask(void **state)
{
	(void)state;
	for (unsigned int raw = 0; raw < 256; raw++) {
		uint8_t marked = hswep_early_diag_udr(raw, true);
		uint8_t plain = hswep_early_diag_udr(raw, false);
		assert_int_equal(marked, raw | 1);
		assert_int_equal(plain, raw & ~1u);
		assert_int_equal(hswep_early_diag_udr(marked, raw & 1), raw);
		assert_int_equal(hswep_early_diag_udr(plain, raw & 1), raw);
	}
}

static void test_training_frame(void **state)
{
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command;

	assert_int_equal(feed(&line, "!DRS:x0100697a\r\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_TRAINING_PLAN);
	assert_int_equal(feed(&line, "!DRS:a31234142e804\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_TRAINING_PLAN);
	assert_int_equal(feed(&line, "!DRS:x0100697a\x1b\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	for (unsigned int i = 0; i < sizeof(line.data); i++)
		assert_false(hswep_early_diag_line_byte(&line, 'x', &command));
	assert_int_equal(feed(&line, "continue\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
}

static void test_spd_frame(void **state)
{
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command;

	assert_int_equal(feed(&line, "spd ", &command), 0);
	for (unsigned int i = 0; i < 2 * (7 + 64 + 2); i++)
		assert_false(hswep_early_diag_line_byte(&line, 'a', &command));
	assert_int_equal(feed(&line, "\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_SPD_FRAME);
	assert_int_equal(feed(&line, "spd\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "spd 01\x1b\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
}

static void test_cached_spd_uses_one_channel_and_slot(void **state)
{
	(void)state;
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command;
	unsigned int ch = 9, slot = 9;

	assert_int_equal(feed(&line, "spd-cached 30\r\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_SPD_CACHED);
	assert_true(hswep_early_diag_cached_spd_request(line.data, &ch, &slot));
	assert_int_equal(ch, 3);
	assert_int_equal(slot, 0);
	assert_int_equal(feed(&line, "spd-cached 301\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_false(hswep_early_diag_cached_spd_request("spd-cached 40", &ch, &slot));
	assert_false(hswep_early_diag_cached_spd_request("spd-cached 33", &ch, &slot));
	assert_int_equal(ch, 3);
	assert_int_equal(slot, 0);
}

static void test_sppr_preview_syntax(void **state)
{
	(void)state;
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command;
	assert_int_equal(feed(&line, "P\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_SPPR_PLAN);
	assert_int_equal(feed(&line, "P300030150Af\r\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_SPPR_PLAN);
	assert_string_equal(line.data + 1, "300030150Af");
	assert_int_equal(feed(&line, "P3000\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "P300030150Afx\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "P300030150Ag\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
	assert_int_equal(feed(&line, "sppr-run 300030150af\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
}

static void test_raw_request(void **state)
{
	(void)state;
	struct hswep_raw_diag_request req;
	struct hswep_sppr_iosav_fifo fifo;
	assert_true(hswep_early_diag_raw_request("raw A 31333fff", &req));
	assert_int_equal(req.op, HSWEP_RAW_DIAG_ACT);
	assert_int_equal(req.ch, 3);
	assert_int_equal(req.rank, 1);
	assert_int_equal(req.bg, 3);
	assert_int_equal(req.ba, 3);
	assert_int_equal(req.row, 0x3fff);
	assert_false(hswep_raw_diag_pack(&req, &fifo));
	assert_false(hswep_early_diag_raw_request("raw A 31334000", &req));
	assert_false(hswep_early_diag_raw_request("raw Z 32000000", &req));
	assert_false(hswep_early_diag_raw_request("raw Z 3000000", &req));
	assert_false(hswep_early_diag_raw_request("raw Z 30000000x", &req));
	assert_false(hswep_early_diag_raw_request("raw 9 30000000", &req));
	assert_true(hswep_early_diag_raw_request("raw Z 30000000", &req));
	assert_true(hswep_raw_diag_pack(&req, &fifo));
	assert_true(hswep_early_diag_raw_request("raw Z 30000001", &req));
	assert_false(hswep_raw_diag_pack(&req, &fifo));
}

static void test_raw_command_line(void **state)
{
	(void)state;
	struct hswep_early_diag_line line = { 0 };
	enum hswep_early_diag_command command;
	assert_int_equal(feed(&line, "raw Z 30000000\r\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_RAW);
	assert_string_equal(line.data, "raw Z 30000000");
	assert_int_equal(feed(&line, "raw-status\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_RAW_STATUS);
	assert_int_equal(feed(&line, "raw Z 30000000\x1b\n", &command), 1);
	assert_int_equal(command, HSWEP_DIAG_INVALID);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_training_frame),
		cmocka_unit_test(test_raw_request),
		cmocka_unit_test(test_raw_command_line),
		cmocka_unit_test(test_spd_frame),
		cmocka_unit_test(test_cached_spd_uses_one_channel_and_slot),
		cmocka_unit_test(test_sppr_preview_syntax),
		cmocka_unit_test(test_sppr_window_before_normal),
		cmocka_unit_test(test_commands),
		cmocka_unit_test(test_invalid_commands),
		cmocka_unit_test(test_ecc_population),
		cmocka_unit_test(test_required_stages),
		cmocka_unit_test(test_handoff_requires_all_stages),
		cmocka_unit_test(test_failure_latches),
		cmocka_unit_test(test_udr_mask),
	};
	return cmocka_run_group_tests(tests, NULL, NULL);
}
