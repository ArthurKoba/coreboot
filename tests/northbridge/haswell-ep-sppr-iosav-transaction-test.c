/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/sppr_iosav_transaction.h>
#include <tests/test.h>

#define READY (1u << 19)

struct sim {
	uint64_t now;
	uint32_t control;
	unsigned int stage, arm, start, disarm, restore, samples;
	bool stage_ok, arm_ok, start_ok, restore_ok, disarm_ok, stale, broken_status, stuck_busy;
};

static bool stage(void *ctx, const struct hswep_sppr_iosav_fifo *fifo)
{
	struct sim *s = ctx;
	s->stage++;
	assert_int_equal(fifo->word0, 0x4000420);
	return s->stage_ok;
}

static bool status(void *ctx, uint32_t *global, uint32_t *channels)
{
	struct sim *s = ctx;
	*global = 0;
	*channels = READY;
	if (!s->start || s->stale)
		return true;
	if (s->broken_status)
		return false;
	if (s->samples++ == 0 || s->stuck_busy) {
		*global = 5;
		*channels = 0;
	}
	return true;
}

static bool read_control(void *ctx, uint32_t *control)
{
	struct sim *s = ctx;
	*control = s->control;
	return true;
}

static bool write_control(void *ctx, uint32_t control)
{
	struct sim *s = ctx;
	s->control = control;
	switch (control) {
	case 0x200: s->arm++; return s->arm_ok;
	case 0x205: s->start++; return s->start_ok;
	case 0x204: s->disarm++; return s->disarm_ok;
	default: fail(); return false;
	}
}

static bool restore(void *ctx)
{
	struct sim *s = ctx;
	s->restore++;
	return s->restore_ok;
}

static uint64_t now_us(void *ctx)
{
	return ((struct sim *)ctx)->now;
}

static void delay(void *ctx)
{
	((struct sim *)ctx)->now++;
}

static struct hswep_sppr_iosav_result run(struct sim *s)
{
	const struct hswep_sppr_iosav_fifo fifo = { 0x4000420, 0x3f0083fe };
	const struct hswep_sppr_iosav_io io = {
		.ctx = s, .stage = stage, .status = status, .read_control = read_control,
		.write_control = write_control, .restore = restore, .now_us = now_us, .delay = delay,
	};
	return hswep_sppr_iosav_run_one(&io, 3, &fifo, 3, 5);
}

static struct sim good(void)
{
	return (struct sim){
		.stage_ok = true, .arm_ok = true, .start_ok = true, .restore_ok = true,
		.disarm_ok = true,
	};
}

static void test_fresh_done_and_restore(void **state)
{
	struct sim s = good();
	struct hswep_sppr_iosav_result r = run(&s);
	assert_true(r.arm_ack && r.start_attempted && r.start_written && r.engine_accepted);
	assert_true(r.engine_completed);
	assert_true(r.restored && !r.held);
	assert_int_equal(s.stage + s.arm + s.start + s.disarm + s.restore, 5);
}

static void test_prelaunch_failure(void **state)
{
	struct sim s = good();
	s.stage_ok = false;
	struct hswep_sppr_iosav_result r = run(&s);
	assert_false(r.start_attempted);
	assert_true(r.restored && !r.held);
	assert_int_equal(s.arm + s.start + s.disarm, 0);
	s = good();
	s.arm_ok = false;
	r = run(&s);
	assert_false(r.arm_ack || r.start_attempted);
	assert_true(r.restored && !r.held);
}

static void test_unknown_submit_or_status(void **state)
{
	struct sim s = good();
	s.start_ok = false;
	struct hswep_sppr_iosav_result r = run(&s);
	assert_true(r.start_attempted && !r.start_written && r.held);
	assert_int_equal(s.start, 1);
	assert_int_equal(s.disarm + s.restore, 0);
	s = good();
	s.broken_status = true;
	r = run(&s);
	assert_true(r.start_written && !r.engine_accepted && !r.engine_completed && r.held);
	assert_int_equal(s.disarm + s.restore, 0);
}

static void test_stale_ready_deadline(void **state)
{
	struct sim s = good();
	s.stale = true;
	struct hswep_sppr_iosav_result r = run(&s);
	assert_true(r.start_written && !r.engine_accepted && !r.engine_completed && r.held);
	assert_int_equal(s.now, 3);
	assert_int_equal(s.disarm + s.restore, 0);
}

static void test_target_acceptance_is_not_completion(void **state)
{
	struct sim s = good();
	s.stuck_busy = true;
	struct hswep_sppr_iosav_result r = run(&s);
	assert_true(r.start_written && r.engine_accepted && !r.engine_completed && r.held);
	assert_int_equal(s.disarm + s.restore, 0);
}

static void test_failed_disarm_or_restore(void **state)
{
	struct sim s = good();
	s.disarm_ok = false;
	struct hswep_sppr_iosav_result r = run(&s);
	assert_true(r.engine_completed && !r.restored && r.held);
	assert_int_equal(s.restore, 0);
	s = good();
	s.restore_ok = false;
	r = run(&s);
	assert_true(r.engine_completed && !r.restored && r.held);
	assert_int_equal(s.restore, 1);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_fresh_done_and_restore),
		cmocka_unit_test(test_prelaunch_failure),
		cmocka_unit_test(test_unknown_submit_or_status),
		cmocka_unit_test(test_stale_ready_deadline),
		cmocka_unit_test(test_target_acceptance_is_not_completion),
		cmocka_unit_test(test_failed_disarm_or_restore),
	};
	return cmocka_run_group_tests(tests, NULL, NULL);
}
