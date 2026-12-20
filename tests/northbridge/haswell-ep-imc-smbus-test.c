/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/imc_smbus.h>
#include <mainboard/x99z/v500/spd_service.h>
#include <string.h>
#include <tests/test.h>

static uint32_t config[1024] __aligned(4096);
static unsigned int rcomp_polls;
static bool rcomp_stalled;
static uint32_t seq_ras[1024] __aligned(4096);
static uint32_t seq_csr[HSWEP_CHANNELS][1024] __aligned(4096);
static uint32_t seq_expected[8][2];
static bool jedec_testing, mpr_testing, seq_stalled;
static unsigned int seq_commands, seq_polls, seq_reset_stage;
static uint32_t feedback_regs[2][1024] __aligned(4096);
static unsigned int captures;
static bool capture_fault;
static bool rcven_testing, rcven_has_window, rcven_center_lost, rcven_stalled;
static bool rcven_counter_fault;
static unsigned int rcven_runs;
static uint32_t seq_aux[1024] __aligned(4096);
static uint32_t clock_pcu[1024] __aligned(4096);
static bool clock_testing, clock_stalled;
static uint32_t clock_command, clock_reply;
static unsigned int clock_polls;

static void check_capture(void)
{
	if (!(feedback_regs[0][0x2e8 / 4] & 8))
		return;
	for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		assert_int_equal(base[0x2e8 / 4], 0x12000008);
		assert_int_equal(base[0x2f0 / 4], 0x160);
	}
	captures++;
	if (capture_fault)
		feedback_regs[1][0x3a8 / 4] = UINT32_MAX;
}

static void mpr_delay(unsigned int usecs)
{
	assert_int_equal(usecs, 1);
	if (seq_ras[0x20c / 4] != 0x205) {
		check_capture();
		return;
	}
	assert_true(seq_commands < 4);
	assert_int_equal(seq_csr[1][0x530 / 4], seq_expected[seq_commands][0]);
	assert_int_equal(seq_csr[1][0x534 / 4], seq_expected[seq_commands][1]);
	const bool reading = seq_commands == 1 || seq_commands == 2;
	assert_int_equal(seq_csr[1][0x504 / 4], reading ? 15 : 6);
	for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		assert_int_equal(base[0x2e8 / 4], reading ? 0x12000004 : 0x10000000);
		assert_int_equal(base[0x2f0 / 4], reading ? 0x140 : 0x100);
	}
	if (++seq_polls == 1 || seq_stalled) {
		seq_ras[0x200 / 4] = 1;
		seq_ras[0x204 / 4] = 0;
		return;
	}
	seq_ras[0x200 / 4] = 0;
	seq_ras[0x204 / 4] = 1u << 17;
	seq_polls = 0;
	seq_commands++;
}

static void jedec_delay(unsigned int usecs)
{
	if (usecs == 200) {
		assert_int_equal(config[0xb4 / 4], 0x1e04);
		assert_int_equal(seq_csr[1][0x544 / 4] & 0x007f80ff, 0);
		assert_int_equal(seq_csr[3][0x544 / 4] & 0x007f80ff, 0);
		assert_int_equal(seq_reset_stage++, 0);
		return;
	}
	if (usecs == 500) {
		assert_int_equal(config[0xb4 / 4], 0x1e06);
		assert_int_equal(seq_reset_stage++, 1);
		return;
	}
	if (usecs == 3) {
		assert_int_equal(seq_reset_stage++, 2);
		assert_int_equal(seq_csr[1][0x544 / 4] & 0x007f80ff, 0x8001);
		assert_int_equal(seq_csr[3][0x544 / 4] & 0x007f80ff, 0x8001);
		return;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (seq_ras[(0x208 + ch * 4) / 4] != 0x205)
			continue;
		assert_int_equal(usecs, 1);
		assert_int_equal(seq_reset_stage, 3);
		assert_int_equal(ch, seq_commands < 8 ? 1 : 3);
		assert_int_equal(seq_csr[ch][0x530 / 4], seq_expected[seq_commands % 8][0]);
		assert_int_equal(seq_csr[ch][0x534 / 4], seq_expected[seq_commands % 8][1]);
		switch (seq_commands % 8) {
		case 2: assert_int_equal(seq_csr[ch][0x230 / 4], 0x400); break;
		case 4: assert_int_equal(seq_csr[ch][0x21c / 4], 0x80000010); break;
		case 6: assert_int_equal(seq_csr[ch][0x22c / 4], 0x824); break;
		default: break;
		}
		if (++seq_polls == 1 || seq_stalled) {
			seq_ras[0x200 / 4] = 1;
			seq_ras[0x204 / 4] &= ~(1u << (16 + ch));
		} else {
			seq_ras[0x200 / 4] = 0;
			seq_ras[0x204 / 4] |= 1u << (16 + ch);
			seq_polls = 0;
			seq_commands++;
		}
		return;
	}
	assert_true(usecs == 1 || usecs == 2);
}

static void rcven_delay(unsigned int usecs)
{
	if (usecs == 20) {
		assert_true(config[0xb4 / 4] == 0x1e06 || config[0xb4 / 4] == 0x1e26);
		return;
	}
	assert_int_equal(usecs, 1);
	if (seq_ras[0x20c / 4] == 0x205) {
		assert_true(seq_commands < 5);
		assert_int_equal(config[0xb4 / 4], 0x1e06);
		assert_int_equal(seq_csr[1][0x530 / 4], seq_expected[seq_commands][0]);
		assert_int_equal(seq_csr[1][0x534 / 4], seq_expected[seq_commands][1]);
		if (++seq_polls == 1) {
			seq_ras[0x200 / 4] = 1;
			seq_ras[0x204 / 4] = 0;
		} else {
			seq_ras[0x200 / 4] = 0;
			seq_ras[0x204 / 4] = 1u << 17;
			seq_polls = 0;
			seq_commands++;
		}
		return;
	}
	if (seq_ras[0x200 / 4] & 2) {
		assert_true(rcven_stalled);
		seq_ras[0x200 / 4] = 0;
		seq_ras[0x204 / 4] = 1u << 17;
		return;
	}
	if (!(seq_ras[0x200 / 4] & 5))
		return;
	assert_int_equal(seq_commands, 3);
	assert_int_equal(seq_ras[0x20c / 4], 0x01089d84);
	assert_int_equal(seq_ras[0x360 / 4], 0x04100488);
	assert_int_equal(seq_ras[0x368 / 4], 0x04000488);
	assert_int_equal(seq_aux[0x534 / 4], 0x8092);
	assert_int_equal(seq_aux[0x90 / 4], 0x67891210);
	assert_int_equal(seq_aux[0x50c / 4], 0x81a10ca1);
	assert_int_equal(seq_aux[0x510 / 4], 0x00ad0a1e);
	assert_int_equal(seq_aux[0x514 / 4], 0x00ef0d08);
	assert_int_equal(seq_csr[1][0x540 / 4], 0x80000000);
	assert_int_equal(seq_csr[1][0x554 / 4], 0xff);
	assert_int_equal(config[0xb4 / 4], 0x1e06);
	assert_int_equal(config[0x7c / 4], 0x4400);
	assert_int_equal(seq_ras[0x284 / 4], 0x2001);
	assert_int_equal(seq_ras[0x288 / 4], 4);
	if (rcven_stalled) {
		seq_ras[0x204 / 4] = 0;
		return;
	}
	for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		assert_int_equal(base[0x2e8 / 4], 0x02001004);
		assert_int_equal(base[0x2f0 / 4], 0x08000440);
		uint32_t result = 0;
		for (unsigned int n = 0; n < 2; n++) {
			uint32_t encoded = base[(0x200 + n * 0x100) / 4];
			unsigned int phase = encoded & 0x1ff;
			assert_int_equal((encoded >> 9) & 1, (phase >> 5) & 1);
			unsigned int start = 20 + lane + n * 32;
			if (rcven_has_window && !(rcven_center_lost && rcven_runs >= 128) &&
			    (seq_aux[0x80 / 4] & 0xff) == 0x49 &&
			    phase >= start && phase <= start + 40)
				result |= 128u << (9 * n);
		}
		/* Both counters must come from 0x2a8, not 0x3a8. */
		base[0x2a8 / 4] = rcven_counter_fault ? UINT32_MAX : result;
		base[0x3a8 / 4] = UINT32_MAX;
	}
	seq_ras[0x200 / 4] = 0;
	seq_ras[0x204 / 4] = 1u << 17;
	rcven_runs++;
}

static bool rdimm_testing, rdimm_missing_ecc, rdimm_exit_fault;
static unsigned int rdimm_ch, rdimm_rank, rdimm_commands[4];
static uint32_t rdimm_fifo[4][64][2];

static void rdimm_delay(void)
{
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		if (seq_ras[(0x208 + ch * 4) / 4] != 0x205)
			continue;
		if (rdimm_exit_fault && rdimm_commands[ch] == 12)
			return;
		unsigned int i = rdimm_commands[ch]++;
		assert_true(i < 64);
		rdimm_fifo[ch][i][0] = seq_csr[ch][0x530 / 4];
		rdimm_fifo[ch][i][1] = seq_csr[ch][0x534 / 4];
		if (rdimm_exit_fault && i == 11) {
			/* The final MR3 did not complete. Do not start another rank. */
			seq_ras[0x200 / 4] = 1;
			return;
		}
		seq_ras[0x204 / 4] = 1u << (16 + ch);
		return;
	}
	if (!(seq_ras[0x200 / 4] & 5))
		return;

	assert_int_equal(seq_ras[(0x2ac + 4 * rdimm_ch) / 4], rdimm_rank);
	assert_int_equal(seq_csr[rdimm_ch][0x554 / 4], 0);
	unsigned int rt = (seq_aux[0x80 / 4] >> (8 * rdimm_rank)) & 0xff;
	for (unsigned int lane = 0; lane < HSWEP_MAX_LANES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		uint32_t count = 0;
		for (unsigned int n = 0; n < 2; n++) {
			unsigned int pi = base[(0x200 + 0x100 * n) / 4 + rdimm_rank] & 511;
			if (rt == 0x49 && pi >= 20 && pi <= 60 &&
			    !(rdimm_missing_ecc && lane == 8))
				count |= 64u << (9 * n);
		}
		base[0x2a8 / 4] = count;
	}
	seq_ras[0x200 / 4] = 0;
	seq_ras[0x204 / 4] = 1u << (16 + rdimm_ch);
}

void udelay(unsigned int usecs)
{
	if (rdimm_testing) {
		rdimm_delay();
		return;
	}
	if (clock_testing) {
		assert_int_equal(usecs, 10);
		assert_int_equal(clock_pcu[0x90 / 4], clock_command);
		clock_polls++;
		if (!clock_stalled)
			clock_pcu[0x90 / 4] = clock_reply;
		return;
	}
	if (rcven_testing) {
		rcven_delay(usecs);
		return;
	}
	if (mpr_testing) {
		mpr_delay(usecs);
		return;
	}
	if (jedec_testing) {
		jedec_delay(usecs);
		return;
	}
	if (usecs == 20) {
		assert_int_equal(config[0xb4 / 4], 0x4);
		return;
	}
	assert_int_equal(usecs, 10);
	assert_int_equal(config[0xc0 / 4] & 0x4000ffff, 0x40000ed0);
	if (++rcomp_polls == 1 || rcomp_stalled)
		config[0xc0 / 4] |= 0x80000000;
	else
		config[0xc0 / 4] = 0x40010ed0;
}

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

static void test_ddrio_snapshot(void **unused)
{
	struct hswep_ddrio_state state, saved;
	uint32_t before[1024];

	init_config();
	config[0] = HSWEP_DDRIO_PAIR0_ID;
	for (unsigned int i = 0; i < HSWEP_DDRIO_RAW_COUNT; i++)
		config[(HSWEP_DDRIO_RAW_FIRST + 4 * i) / 4] = 0x12340000 + i;
	memcpy(before, config, sizeof(config));
	assert_true(hswep_ddrio_snapshot(config, HSWEP_DDRIO_PAIR0_ID, &state));
	for (unsigned int i = 0; i < HSWEP_DDRIO_RAW_COUNT; i++)
		assert_int_equal(state.raw[i], 0x12340000 + i);
	assert_memory_equal(config, before, sizeof(config));
	saved = state;

	assert_false(hswep_ddrio_snapshot(config, HSWEP_DDRIO_PAIR1_ID, &state));
	assert_false(hswep_ddrio_snapshot(config + 1, HSWEP_DDRIO_PAIR0_ID, &state));
	assert_false(hswep_ddrio_snapshot(config, IMC0_ID, &state));
	config[0] = HSWEP_DDRIO_PAIR1_ID;
	config[0x138 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_snapshot(config, HSWEP_DDRIO_PAIR1_ID, &state));
	assert_memory_equal(&state, &saved, sizeof(state));
}

static void test_trace_read(void **unused)
{
	struct hswep_trace_request req = { 0 };
	uint32_t values[HSWEP_TRACE_MAX_DWORDS], before[1024];
	const struct hswep_training_windows w = {
		.group = { feedback_regs[0], feedback_regs[1] },
	};
	memset(feedback_regs, 0, sizeof(feedback_regs));
	feedback_regs[0][0] = 0x2fbe8086;
	feedback_regs[1][0] = 0x2fbf8086;
	feedback_regs[0][0x2e8 / 4] = 0x82001004;
	feedback_regs[0][0x2ec / 4] = 0x07efd000;
	feedback_regs[0][0x2f0 / 4] = 0x08000440;
	feedback_regs[0][0x2f4 / 4] = UINT32_MAX;
	memcpy(before, feedback_regs[0], sizeof(before));
	assert_true(hswep_trace_parse("1234142e804", &req));
	assert_int_equal(req.tag, 0x1234);
	assert_int_equal(req.channel, 1);
	assert_int_equal(req.window, HSWEP_TRACE_DDRIO0);
	assert_int_equal(req.offset, 0x2e8);
	assert_int_equal(req.count, 4);
	assert_true(hswep_trace_read(&w, &req, values));
	assert_int_equal(values[0], 0x82001004);
	assert_int_equal(values[1], 0x07efd000);
	assert_int_equal(values[2], 0x08000440);
	assert_int_equal(values[3], UINT32_MAX);
	assert_memory_equal(before, feedback_regs[0], sizeof(before));

	assert_false(hswep_trace_parse("1234442e804", &req));
	assert_false(hswep_trace_parse("1234162e804", &req));
	assert_false(hswep_trace_parse("1234142e900", &req));
	assert_false(hswep_trace_parse("123414ffc02", &req));
	assert_false(hswep_trace_parse("1234142e811", &req));
	assert_false(hswep_trace_parse("1234142x804", &req));
	assert_int_equal(req.offset, 0x2e8);
	assert_int_equal(req.count, 4);
	req.channel = 3;
	assert_false(hswep_trace_read(&w, &req, values));
	assert_int_equal(values[0], 0x82001004);
	req.channel = 1;
	req.count = 0;
	assert_false(hswep_trace_read(&w, &req, values));
	req.count = 2;
	req.offset = 0xffc;
	assert_false(hswep_trace_read(&w, &req, values));
}

static void test_trace_plan(void **unused)
{
	struct hswep_trace_plan plan = { 0 };
	const char args[] = "31234142e804" "41235142a801";
	const struct hswep_training_windows w = {
		.group = { feedback_regs[0], feedback_regs[1] },
	};
	memset(feedback_regs, 0, sizeof(feedback_regs));
	feedback_regs[0][0] = 0x2fbe8086;
	feedback_regs[1][0] = 0x2fbf8086;
	feedback_regs[0][0x2e8 / 4] = 0x12345678;
	feedback_regs[0][0x2a8 / 4] = 0xabcdef;
	assert_true(hswep_trace_plan_parse(args, sizeof(args) - 1, &plan));
	assert_int_equal(plan.count, 2);
	assert_false(hswep_trace_plan_parse(args, sizeof(args), &plan));
	assert_false(hswep_trace_plan_parse("61234142e804", 12, &plan));
	assert_false(hswep_trace_plan_parse("31234142e804" "41234142a801", 24, &plan));
	assert_int_equal(plan.count, 2);
	hswep_trace_capture(&plan, HSWEP_TRACE_PHY_BEFORE, &w, 1);
	hswep_trace_capture(&plan, HSWEP_TRACE_RCVEN_BEFORE, &w, 3);
	assert_int_equal(plan.items[0].status, HSWEP_TRACE_PENDING);
	hswep_trace_capture(&plan, HSWEP_TRACE_RCVEN_BEFORE, &w, 1);
	assert_int_equal(plan.items[0].status, HSWEP_TRACE_OK);
	assert_int_equal(plan.items[0].values[0], 0x12345678);
	assert_int_equal(plan.items[1].status, HSWEP_TRACE_PENDING);
	feedback_regs[0][0x2e8 / 4] = 0xfedcba98;
	hswep_trace_capture(&plan, HSWEP_TRACE_RCVEN_BEFORE, &w, 1);
	assert_int_equal(plan.items[0].values[0], 0x12345678);
	assert_int_equal(feedback_regs[0][0x2e8 / 4], 0xfedcba98);
	hswep_trace_capture(&plan, HSWEP_TRACE_RCVEN_FIRST, &w, 1);
	assert_int_equal(plan.items[1].status, HSWEP_TRACE_OK);
	assert_int_equal(plan.items[1].values[0], 0xabcdef);
	assert_true(hswep_trace_plan_parse(args, sizeof(args) - 1, &plan));
	feedback_regs[0][0] = UINT32_MAX;
	hswep_trace_capture(&plan, HSWEP_TRACE_RCVEN_BEFORE, &w, 1);
	assert_int_equal(plan.items[0].status, HSWEP_TRACE_UNAVAILABLE);
	assert_int_equal(plan.items[1].status, HSWEP_TRACE_PENDING);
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

struct mock_smbus {
	unsigned int writes;
	unsigned int reads;
	uint32_t command;
	uint32_t control;
	uint32_t status;
	uint32_t period;
	uint32_t completion;
	bool stalled;
};

static uint32_t mock_read32(void *ctx, unsigned int reg)
{
	struct mock_smbus *m = ctx;

	switch (reg) {
	case 0:
		return 0x2fa88086;
	case 0x7c:
	case 0xb4:
		return 0;
	case HSWEP_IMC_SMB_PERIOD:
		return m->period;
	case HSWEP_IMC_SMB_CNTL(1):
		return m->control;
	case HSWEP_IMC_SMB_CMD(1):
		if (m->writes && !m->stalled && ++m->reads >= 3)
			return m->command & ~(1u << 31);
		return m->command;
	case HSWEP_IMC_SMB_STAT(1):
		if (m->writes && !m->stalled && m->reads >= 3)
			return m->completion;
		return m->status;
	default:
		fail_msg("Unexpected register %x", reg);
		return UINT32_MAX;
	}
}

static void mock_write32(void *ctx, unsigned int reg, uint32_t value)
{
	struct mock_smbus *m = ctx;

	assert_int_equal(reg, HSWEP_IMC_SMB_CMD(1));
	assert_int_equal(value, 0x84020000);
	assert_int_equal(m->writes, 0);
	m->writes++;
	m->command = value;
}

static struct mock_smbus initial_bus(void)
{
	return (struct mock_smbus) {
		.control = 0xac000000,
		.period = 0x445c0fa0,
		.completion = 0x8000000c,
	};
}

static void test_spd_byte(void **unused)
{
	struct mock_smbus m = initial_bus();
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = mock_read32, .write32 = mock_write32,
	};
	uint8_t data = 0xa5;

	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_OK);
	assert_int_equal(data, 0x0c);
	assert_int_equal(m.writes, 1);
	assert_int_equal(m.reads, 3);

	m = initial_bus();
	m.completion = 0xa00000ff;
	data = 0xa5;
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_ERROR);
	assert_int_equal(data, 0xa5);

	m = initial_bus();
	m.stalled = true;
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_TIMEOUT);
	assert_int_equal(m.writes, 1);
	assert_int_equal(data, 0xa5);
}

static void test_spd_byte_rejects_bad_state(void **unused)
{
	struct mock_smbus m = initial_bus();
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = mock_read32, .write32 = mock_write32,
	};
	uint8_t data = 0xa5;

	assert_int_equal(hswep_smbus_read_spd_byte(&io, 2, 4, 2, &data),
			 HSWEP_SMBUS_UNAVAILABLE);
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 8, 2, &data),
			 HSWEP_SMBUS_UNAVAILABLE);
	m.control = 0xffffffff;
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_UNAVAILABLE);
	m = initial_bus();
	m.status = 1u << 28;
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_UNAVAILABLE);
	m = initial_bus();
	m.command = 1u << 31;
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_UNAVAILABLE);
	m = initial_bus();
	m.period = 0;
	assert_int_equal(hswep_smbus_read_spd_byte(&io, 1, 4, 2, &data),
			 HSWEP_SMBUS_UNAVAILABLE);
	assert_int_equal(m.writes, 0);
	assert_int_equal(data, 0xa5);
}

struct period_mock {
	unsigned int writes;
	bool ignore_write;
};

static uint32_t period_read32(void *ctx, unsigned int reg)
{
	assert_true(reg < sizeof(config) && !(reg & 3));
	return config[reg / 4];
}

static void period_write32(void *ctx, unsigned int reg, uint32_t value)
{
	struct period_mock *m = ctx;

	assert_int_equal(reg, HSWEP_IMC_SMB_PERIOD);
	assert_int_equal(value >> 16, config[reg / 4] >> 16);
	m->writes++;
	if (!m->ignore_write)
		config[reg / 4] = value;
}

static void test_set_period(void **unused)
{
	struct period_mock m = {};
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = period_read32, .write32 = period_write32,
	};

	init_config();
	assert_true(hswep_smbus_set_period(&io, 0x0fa0));
	assert_int_equal(m.writes, 0);
	assert_true(hswep_smbus_set_period(&io, 0x1f2c));
	assert_int_equal(config[HSWEP_IMC_SMB_PERIOD / 4], 0x445c1f2c);
	assert_true(hswep_smbus_set_period(&io, 0x2ec2));
	assert_int_equal(config[HSWEP_IMC_SMB_PERIOD / 4], 0x445c2ec2);
	assert_true(hswep_smbus_set_period(&io, 0x0fa0));
	assert_int_equal(config[HSWEP_IMC_SMB_PERIOD / 4], 0x445c0fa0);
	assert_int_equal(m.writes, 3);

	m.ignore_write = true;
	assert_false(hswep_smbus_set_period(&io, 0x1f2c));
	assert_int_equal(m.writes, 4);
	assert_int_equal(config[HSWEP_IMC_SMB_PERIOD / 4], 0x445c0fa0);
}

static void test_set_period_guards(void **unused)
{
	struct period_mock m = {};
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = period_read32, .write32 = period_write32,
	};
	const unsigned int regs[] = {
		0, 0x7c, 0xb4, HSWEP_IMC_SMB_PERIOD,
		HSWEP_IMC_SMB_STAT(0), HSWEP_IMC_SMB_STAT(1),
		HSWEP_IMC_SMB_CMD(0), HSWEP_IMC_SMB_CMD(1),
		HSWEP_IMC_SMB_CNTL(0), HSWEP_IMC_SMB_CNTL(1),
	};
	const uint32_t bad[] = {
		UINT32_MAX, 0x100, 0x80, 0,
		1u << 28, 1u << 28, 1u << 31, 1u << 31,
		0xa8000000, 0xac000100,
	};

	init_config();
	assert_false(hswep_smbus_set_period(NULL, 0x1f2c));
	assert_false(hswep_smbus_set_period(&io, 0));
	assert_false(hswep_smbus_set_period(&io, 0x1f2d));
	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
		init_config();
		config[regs[i] / 4] = bad[i];
		assert_false(hswep_smbus_set_period(&io, 0x1f2c));
		assert_int_equal(m.writes, 0);
	}
}

static void reset_state_write32(void *ctx, unsigned int reg, uint32_t value)
{
	struct period_mock *m = ctx;

	assert_int_equal(reg, 0xb4);
	assert_int_equal(value, 0x20);
	assert_true(config[reg / 4] == 0x122 || config[reg / 4] == 0x1e22);
	m->writes++;
	if (!m->ignore_write)
		config[reg / 4] = value;
}

static void test_prepare_spd(void **unused)
{
	struct period_mock m = {};
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = period_read32, .write32 = reset_state_write32,
	};
	const uint32_t rejected[] = { 0x0, 0x12a, 0x126, 0x1a2, 0x102, UINT32_MAX };

	init_config();
	config[0xb4 / 4] = 0x122;
	assert_true(hswep_imc_prepare_spd(&io));
	assert_int_equal(m.writes, 1);
	assert_int_equal(config[0xb4 / 4], 0x20);
	assert_true(hswep_imc_prepare_spd(&io));
	assert_int_equal(m.writes, 1);

	for (unsigned int i = 0; i < ARRAY_SIZE(rejected); i++) {
		init_config();
		config[0xb4 / 4] = rejected[i];
		assert_false(hswep_imc_prepare_spd(&io));
		assert_int_equal(m.writes, 1);
	}
	init_config();
	config[0xb4 / 4] = 0x122;
	config[HSWEP_IMC_SMB_STAT(0) / 4] |= 1u << 28;
	assert_false(hswep_imc_prepare_spd(&io));
	assert_int_equal(m.writes, 1);

	/* A reset after JEDEC may retain CS_OE_EN with RESET_IO set. */
	init_config();
	config[0xb4 / 4] = 0x1e22;
	assert_true(hswep_imc_prepare_spd(&io));
	assert_int_equal(config[0xb4 / 4], 0x20);
	assert_int_equal(m.writes, 2);
	m.writes = 1;

	init_config();
	config[0xb4 / 4] = 0x122;
	m.ignore_write = true;
	assert_false(hswep_imc_prepare_spd(&io));
	assert_int_equal(m.writes, 2);
}

/* Model the qualified EE1004 page control and normal byte reads, including
 * failure after a page change. Do not model a NACK as proof of page 1:
 * restoration is verified by reading the original page zero bytes.
 */
struct paged_spd_mock {
	spd_ddr4_raw_data bytes;
	uint32_t control, command, status;
	unsigned int page, control_writes, page_writes;
	bool fail_upper, fail_restore, alias_upper, stall_select;
	bool fail_first, fail_later;
	bool nack_select, ignore_select;
	bool locked, ignore_write;
	unsigned int programmed;
};

static uint32_t paged_read32(void *ctx, unsigned int reg)
{
	struct paged_spd_mock *m = ctx;

	switch (reg) {
	case 0: return 0x2fa88086;
	case 0x7c:
	case 0xb4: return 0;
	case HSWEP_IMC_SMB_PERIOD: return 0x445c0fa0;
	case HSWEP_IMC_SMB_CNTL(1): return m->control;
	case HSWEP_IMC_SMB_CMD(1): return m->command;
	case HSWEP_IMC_SMB_STAT(1): return m->status;
	default: fail_msg("Unexpected register %x", reg);
	}
	return UINT32_MAX;
}

static void paged_write32(void *ctx, unsigned int reg, uint32_t value)
{
	struct paged_spd_mock *m = ctx;

	if (reg == HSWEP_IMC_SMB_CNTL(1)) {
		assert_true(value == 0x6c000000 || value == 0xac000000 || value == 0xa8000000);
		if (value == 0xa8000000 && m->locked)
			return;
		assert_true(!(m->command & (1u << 31)));
		m->control = value;
		m->control_writes++;
		return;
	}
	assert_int_equal(reg, HSWEP_IMC_SMB_CMD(1));
	m->command = value & ~(1u << 31);
	if (m->control == 0x6c000000) {
		switch (value) {
		case 0xc6000000:
			m->status = m->page ? (1u << 29) : (1u << 31);
			return;
		case 0x9f000000:
			m->page_writes++;
			if (m->stall_select) {
				m->command = value;
				m->status = 1u << 28;
				return;
			}
			if (!m->ignore_select)
				m->page = 1;
			m->status = m->nack_select ? SMB_SBE : SMB_WOD;
			return;
		case 0x9e000000:
			m->page_writes++;
			if (!m->fail_restore)
				m->page = 0;
			m->status = 1u << 30;
			return;
		default:
			fail_msg("Unexpected page operation %x", value);
		}
	}
	if (m->control == 0xa8000000) {
		assert_int_equal(value & 0xff00ff00, 0x8c000000);
		if (!m->ignore_write)
			m->bytes[m->page * 256 + ((value >> 16) & 255)] = value;
		m->programmed++;
		m->status = SMB_WOD;
		return;
	}
	assert_int_equal(m->control, 0xac000000);
	assert_int_equal(value & 0xff00ffff, 0x84000000);
	unsigned int off = (value >> 16) & 0xff;
	if ((m->page && m->fail_upper && off == 42) ||
	    (!m->page && ((m->fail_first && off == 0) ||
			  (m->fail_later && off == 42)))) {
		m->status = 1u << 29;
		return;
	}
	m->status = (1u << 31) | m->bytes[(m->alias_upper ? 0 : m->page) * 256 + off];
}

static void init_paged_spd(struct paged_spd_mock *m)
{
	memset(m, 0, sizeof(*m));
	m->control = 0xac000000;
	m->bytes[0] = 0x23;
	m->bytes[2] = SPD_MEMORY_TYPE_DDR4_SDRAM;
	m->bytes[3] = SPD_DDR4_DIMM_TYPE_UDIMM;
	m->bytes[4] = 0x85;
	m->bytes[5] = 0x21;
	m->bytes[12] = 1;
	m->bytes[13] = 3;
	uint16_t crc = ddr_crc16(m->bytes, 126);
	m->bytes[126] = crc;
	m->bytes[127] = crc >> 8;
	crc = ddr_crc16(m->bytes + 128, 126);
	m->bytes[254] = crc;
	m->bytes[255] = crc >> 8;
	memcpy(m->bytes + SPD_DDR4_PART_OFF, "TEST DDR4", 9);
}

static void write_delay(unsigned int us)
{
	assert_int_equal(us, 10000);
}

static void service_frame(const struct hswep_smbus_io *io, char op, uint8_t block,
	const uint8_t *data, unsigned int length, uint8_t status)
{
	static const char digits[] = "0123456789abcdef";
	uint8_t frame[SPD_FRAME_MAX / 2] = { 1, 2, 3, 4, 3, op, block };
	unsigned int n = 7 + length;
	char hex[SPD_FRAME_MAX], reply[SPD_REPLY_SIZE];

	if (length)
		memcpy(frame + 7, data, length);
	uint16_t crc = ddr_crc16(frame, n);

	frame[n++] = crc >> 8;
	frame[n++] = crc;
	for (unsigned int i = 0; i < n; i++) {
		hex[2 * i] = digits[frame[i] >> 4];
		hex[2 * i + 1] = digits[frame[i] & 15];
	}
	assert_true(spd_service(io, hex, n * 2, reply, write_delay));
	assert_int_equal(strlen(reply), op == 'R' && !status ? 148 : 20);
	assert_memory_equal(hex, reply, 14);
	assert_int_equal(reply[14], '0');
	assert_int_equal(reply[15], digits[status]);
}

static void test_spd_service(void **unused)
{
	struct paged_spd_mock m;
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = paged_read32, .write32 = paged_write32,
	};
	char reply[SPD_REPLY_SIZE];
	spd_ddr4_raw_data target;

	init_paged_spd(&m);
	memcpy(target, m.bytes, 512);
	target[511] ^= 1;
	uint16_t old = ddr_crc16(m.bytes, 512), new = ddr_crc16(target, 512);
	uint8_t tag[] = { old >> 8, old, new >> 8, new };

	assert_true(spd_service(&io, "010203040352000000", 18, reply, write_delay));
	assert_int_equal(reply[0], 0);
	service_frame(&io, 'R', 0, NULL, 0, 0);
	service_frame(&io, 'R', 7, NULL, 0, 0);
	service_frame(&io, 'W', 1, target + 64, 64, HSWEP_SMBUS_CHANGED);
	service_frame(&io, 'C', 0, tag, 4, HSWEP_SMBUS_CHANGED);
	for (unsigned int i = 0; i < 8; i++)
		service_frame(&io, 'W', i, target + i * 64, 64, 0);
	assert_int_equal(m.programmed, 0);
	service_frame(&io, 'C', 0, tag, 4, 0);
	service_frame(&io, 'C', 0, tag, 4, HSWEP_SMBUS_CHANGED);
	assert_int_equal(m.programmed, 1);
	assert_memory_equal(m.bytes, target, 512);
}

static void test_spd_program(void **unused)
{
	struct paged_spd_mock m;
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = paged_read32, .write32 = paged_write32,
	};
	spd_ddr4_raw_data old, target;

	init_paged_spd(&m);
	uint16_t crc = ddr_crc16(m.bytes + 128, 126);

	m.bytes[254] = crc;
	m.bytes[255] = crc >> 8;
	memcpy(target, m.bytes, 512);
	m.bytes[126] ^= 1;
	assert_int_equal(hswep_spd_dump(&io, 1, 4, old), HSWEP_SMBUS_OK);
	target[511] ^= 1;
	target[254] ^= 1;
	assert_int_equal(hswep_spd_program(&io, 1, 4, old, target, 512, write_delay),
			 HSWEP_SMBUS_BAD_SPD);
	target[254] ^= 1;
	m.bytes[300] ^= 1;
	assert_int_equal(hswep_spd_program(&io, 1, 4, old, target, 512, write_delay),
			 HSWEP_SMBUS_CHANGED);
	m.bytes[300] ^= 1;
	m.locked = true;
	assert_int_equal(hswep_spd_program(&io, 1, 4, old, target, 512, write_delay),
			 HSWEP_SMBUS_LOCKED);
	assert_int_equal(m.programmed, 0);
	m.locked = false;
	assert_int_equal(hswep_spd_program(&io, 1, 4, old, target, 512, write_delay),
			 HSWEP_SMBUS_OK);
	assert_int_equal(m.programmed, 2);
	assert_memory_equal(m.bytes, target, 512);
	assert_int_equal(m.page, 0);
	assert_int_equal(m.control, 0xac000000);
	memcpy(old, target, 512);
	target[256] ^= 1;
	m.ignore_write = true;
	assert_int_equal(hswep_spd_program(&io, 1, 4, old, target, 512, write_delay),
			 HSWEP_SMBUS_VERIFY);
	assert_int_equal(m.page, 0);
	assert_int_equal(m.control, 0xac000000);

	init_paged_spd(&m);
	m.bytes[0] = 0x92;
	m.bytes[2] = 0x0b;
	crc = ddr_crc16(m.bytes, 117);
	m.bytes[126] = crc;
	m.bytes[127] = crc >> 8;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, old), HSWEP_SMBUS_BAD_SPD);
	assert_int_equal(m.control_writes, 0);
	assert_int_equal(hswep_spd_dump(&io, 1, 4, old), HSWEP_SMBUS_OK);
	memcpy(target, old, 256);
	target[255] ^= 1;
	assert_int_equal(hswep_spd_program(&io, 1, 4, old, target, 256, write_delay),
			 HSWEP_SMBUS_OK);
	assert_int_equal(m.programmed, 1);
	assert_int_equal(m.page_writes, 0);
	assert_memory_equal(m.bytes, target, 256);
}

static void test_full_spd(void **unused)
{
	struct paged_spd_mock m;
	spd_ddr4_raw_data data;
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = paged_read32, .write32 = paged_write32,
	};

	init_paged_spd(&m);
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data), HSWEP_SMBUS_OK);
	assert_memory_equal(data, m.bytes, sizeof(data));
	assert_int_equal(m.page, 0);
	assert_int_equal(m.control, 0xac000000);
	assert_int_equal(m.page_writes, 2);
	assert_int_equal(m.control_writes, 10);

	struct dimm_attr_ddr4_st dimm = { 0 };
	assert_int_equal(spd_decode_ddr4(&dimm, data), SPD_STATUS_OK);
	assert_int_equal(dimm.dimm_type, SPD_DDR4_DIMM_TYPE_UDIMM);
	assert_int_equal(dimm.size_mb, 8192);
	assert_int_equal(dimm.ranks, 1);
	assert_false(dimm.ecc_extension);
	assert_int_equal(dimm.row_bits, 16);
	assert_int_equal(dimm.column_bits, 10);
	assert_int_equal(dimm.bank_address_bits, 2);
	assert_int_equal(dimm.bank_group_bits, 2);
	assert_memory_equal(dimm.part_number, "TEST DDR4", 9);
	data[130] ^= 1;
	assert_int_equal(spd_decode_ddr4(&dimm, data), SPD_STATUS_CRC_ERROR);
}

static void test_spd_page_select_nack(void **unused)
{
	struct paged_spd_mock m;
	spd_ddr4_raw_data data, before;
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = paged_read32, .write32 = paged_write32,
	};

	/* Both the boot inventory and the service must read all 512 bytes. */
	init_paged_spd(&m);
	m.nack_select = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data), HSWEP_SMBUS_OK);
	assert_memory_equal(data, m.bytes, sizeof(data));
	memset(data, 0, sizeof(data));
	assert_int_equal(hswep_spd_dump(&io, 1, 4, data), HSWEP_SMBUS_OK);
	assert_memory_equal(data, m.bytes, sizeof(data));
	assert_int_equal(m.page, 0);
	assert_int_equal(m.programmed, 0);

	/* An ignored selector, duplicate page or failed read must never
	 * publish a partial image, even on an otherwise responsive bus.
	 */
	memset(before, 0xa5, sizeof(before));
	memcpy(data, before, sizeof(data));
	m.ignore_select = true;
	assert_int_equal(hswep_spd_dump(&io, 1, 4, data), HSWEP_SMBUS_ERROR);
	assert_memory_equal(data, before, sizeof(data));
	m.ignore_select = false;
	m.alias_upper = true;
	assert_int_equal(hswep_spd_dump(&io, 1, 4, data), HSWEP_SMBUS_BAD_SPD);
	assert_memory_equal(data, before, sizeof(data));
	m.alias_upper = false;
	m.fail_upper = true;
	assert_int_equal(hswep_spd_dump(&io, 1, 4, data), HSWEP_SMBUS_ERROR);
	assert_memory_equal(data, before, sizeof(data));
	assert_int_equal(m.page, 0);
	assert_int_equal(m.programmed, 0);
	m.fail_upper = false;
	m.fail_restore = true;
	assert_int_equal(hswep_spd_dump(&io, 1, 4, data), HSWEP_SMBUS_UNAVAILABLE);
	assert_memory_equal(data, before, sizeof(data));
}

static void test_full_spd_stale_page(void **unused)
{
	struct paged_spd_mock m;
	spd_ddr4_raw_data data, before;
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = paged_read32, .write32 = paged_write32,
	};

	init_paged_spd(&m);
	m.page = 1;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data), HSWEP_SMBUS_OK);
	assert_memory_equal(data, m.bytes, sizeof(data));
	assert_int_equal(m.page, 0);
	assert_int_equal(m.page_writes, 3);
	assert_int_equal(m.control, 0xac000000);

	memset(data, 0xa5, sizeof(data));
	memcpy(before, data, sizeof(data));
	init_paged_spd(&m);
	m.page = 1;
	m.fail_restore = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_UNAVAILABLE);
	assert_memory_equal(data, before, sizeof(data));
}

static void test_full_spd_errors(void **unused)
{
	struct paged_spd_mock m;
	spd_ddr4_raw_data data, before;
	const struct hswep_smbus_io io = {
		.ctx = &m, .read32 = paged_read32, .write32 = paged_write32,
	};

	memset(before, 0xa5, sizeof(before));
	memcpy(data, before, sizeof(data));
	init_paged_spd(&m);
	m.fail_first = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_NO_RESPONSE);
	assert_int_equal(m.page_writes, 0);
	assert_memory_equal(data, before, sizeof(data));

	init_paged_spd(&m);
	m.fail_later = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_ERROR);
	assert_int_equal(m.page_writes, 0);
	assert_memory_equal(data, before, sizeof(data));

	init_paged_spd(&m);
	m.bytes[20] ^= 1;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_BAD_SPD);
	assert_int_equal(m.page_writes, 0);
	assert_int_equal(m.control_writes, 2);
	assert_memory_equal(data, before, sizeof(data));

	init_paged_spd(&m);
	m.fail_upper = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_ERROR);
	assert_int_equal(m.page, 0);
	assert_int_equal(m.control, 0xac000000);
	assert_memory_equal(data, before, sizeof(data));

	init_paged_spd(&m);
	m.alias_upper = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_BAD_SPD);
	assert_int_equal(m.page, 0);
	assert_memory_equal(data, before, sizeof(data));

	init_paged_spd(&m);
	m.fail_restore = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_UNAVAILABLE);
	assert_memory_equal(data, before, sizeof(data));

	init_paged_spd(&m);
	m.stall_select = true;
	assert_int_equal(hswep_smbus_read_ddr4_spd(&io, 1, 4, data),
			 HSWEP_SMBUS_TIMEOUT);
	assert_int_equal(m.page_writes, 1);
	assert_int_equal(m.control_writes, 3);
	assert_memory_equal(data, before, sizeof(data));
}

static void test_dimm_geometry(void **unused)
{
	struct paged_spd_mock m;
	struct dimm_attr_ddr4_st dimm = { 0 };
	struct hswep_dimm_geometry g, saved;

	init_paged_spd(&m);
	assert_int_equal(spd_decode_ddr4(&dimm, m.bytes), SPD_STATUS_OK);
	assert_true(hswep_plan_dimm_geometry(&dimm, &g));
	assert_int_equal(g.mtr, 0x001040f0);
	assert_int_equal(g.mtr & ~HSWEP_DIMMMTR_GEOMETRY_MASK, 0);
	assert_int_equal(g.size_mib, 8192);
	assert_int_equal(g.rank_mask, 1);

	/* A conventional ECC dual-rank RDIMM with 8Gb x8 chips. */
	dimm.dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM;
	dimm.bus_width = 11;
	dimm.bus_extension_code = 1;
	dimm.ecc_extension = true;
	dimm.ranks = 2;
	dimm.size_mb = 16384;
	dimm.rcd = (struct ddr4_rcd) { .valid = true, .mirrored = true };
	assert_true(hswep_plan_dimm_geometry(&dimm, &g));
	assert_int_equal(g.mtr, 0x001050f0);
	assert_true(g.rcd.valid && g.rcd.mirrored);
	assert_int_equal(g.rank_mask, 3);
	saved = g;

	/* Geometry cannot describe a different capacity than the SPD. */
	dimm.row_bits++;
	assert_false(hswep_plan_dimm_geometry(&dimm, &g));
	assert_memory_equal(&g, &saved, sizeof(g));
	dimm.row_bits--;
	dimm.size_mb--;
	assert_false(hswep_plan_dimm_geometry(&dimm, &g));
	dimm.size_mb++;
	dimm.monolithic = false;
	assert_false(hswep_plan_dimm_geometry(&dimm, &g));
	dimm.monolithic = true;
	dimm.symmetric_ranks = false;
	assert_false(hswep_plan_dimm_geometry(&dimm, &g));
	dimm.symmetric_ranks = true;
	dimm.bus_extension_code = 2;
	assert_false(hswep_plan_dimm_geometry(&dimm, &g));
	dimm.bus_extension_code = 1;
	dimm.ranks = 3;
	assert_false(hswep_plan_dimm_geometry(&dimm, &g));
	assert_memory_equal(&g, &saved, sizeof(g));

	/* x16 has two bank groups; 8Gb x16, single rank, 4GiB. */
	dimm.dimm_type = SPD_DDR4_DIMM_TYPE_UDIMM;
	dimm.bus_width = 3;
	dimm.bus_extension_code = 0;
	dimm.ecc_extension = false;
	dimm.sdram_width = 2;
	dimm.bank_group_bits = 1;
	dimm.ranks = 1;
	dimm.size_mb = 4096;
	assert_true(hswep_plan_dimm_geometry(&dimm, &g));
	assert_int_equal(g.mtr, 0x00104170);
	assert_false(g.rcd.valid);
	assert_false(g.rcd.mirrored);
	assert_int_equal(g.size_mib, 4096);
}

static void test_imc_geometry(void **unused)
{
	struct paged_spd_mock m;
	struct dimm_attr_ddr4_st dimm = { 0 }, ecc;
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL] = { 0 };
	struct hswep_imc_geometry plan, saved;

	init_paged_spd(&m);
	assert_int_equal(spd_decode_ddr4(&dimm, m.bytes), SPD_STATUS_OK);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++)
			slots[ch][slot].state = HSWEP_SLOT_EMPTY;

	slots[1][0] = (struct hswep_dimm_slot) { HSWEP_SLOT_POPULATED, &dimm };
	slots[3][0] = (struct hswep_dimm_slot) { HSWEP_SLOT_POPULATED, &dimm };
	assert_true(hswep_plan_imc_geometry(slots, &plan));
	assert_int_equal(plan.channel_mask, 0xa);
	assert_int_equal(plan.total_mib, 16384);
	assert_false(plan.ecc);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			bool populated = (ch & 1) && slot == 0;

			assert_int_equal(plan.slot[ch][slot].mtr,
					 populated ? 0x001040f0 : 0x00100000);
			assert_int_equal(plan.slot[ch][slot].rank_mask, populated ? 1 : 0);
		}
	}
	saved = plan;
	slots[1][0].state = HSWEP_SLOT_UNKNOWN;
	assert_false(hswep_plan_imc_geometry(slots, &plan));
	assert_memory_equal(&plan, &saved, sizeof(plan));
	slots[1][0].state = HSWEP_SLOT_POPULATED;
	ecc = dimm;
	ecc.ecc_extension = true;
	ecc.bus_extension_code = 1;
	ecc.bus_width = 11;
	slots[1][0].dimm = &ecc;
	assert_false(hswep_plan_imc_geometry(slots, &plan));
	assert_memory_equal(&plan, &saved, sizeof(plan));
	slots[3][0].dimm = &ecc;
	assert_true(hswep_plan_imc_geometry(slots, &plan));
	assert_true(plan.ecc);
}

static uint32_t tad[HSWEP_CHANNELS][1024] __aligned(4096);

static void test_program_imc_geometry(void **unused)
{
	struct paged_spd_mock m;
	struct dimm_attr_ddr4_st dimm = { 0 };
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL] = { 0 };
	struct hswep_imc_geometry plan;
	struct hswep_imc_config cfg = { .global = config };

	init_paged_spd(&m);
	assert_int_equal(spd_decode_ddr4(&dimm, m.bytes), SPD_STATUS_OK);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		cfg.channel[ch] = tad[ch];
		memset(tad[ch], 0, sizeof(tad[ch]));
		tad[ch][0] = 0x2faa8086u + (ch << 16);
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			slots[ch][slot].state = slot ? HSWEP_SLOT_UNROUTED : HSWEP_SLOT_EMPTY;
			tad[ch][0x80 / 4 + slot] = 0x0c;
		}
	}
	slots[1][0] = (struct hswep_dimm_slot) { HSWEP_SLOT_POPULATED, &dimm };
	slots[3][0] = (struct hswep_dimm_slot) { HSWEP_SLOT_POPULATED, &dimm };
	assert_true(hswep_plan_imc_geometry(slots, &plan));
	init_config();
	config[0xb4 / 4] = 0x20;
	tad[3][0] = UINT32_MAX;
	assert_false(hswep_configure_imc_geometry(&cfg, &plan));
	assert_int_equal(tad[1][0x80 / 4], 0x0c);
	assert_int_equal(config[0x7c / 4], 0);
	tad[3][0] = 0x2fad8086;
	plan.total_mib++;
	assert_false(hswep_configure_imc_geometry(&cfg, &plan));
	assert_int_equal(tad[1][0x80 / 4], 0x0c);
	plan.total_mib--;
	assert_true(hswep_configure_imc_geometry(&cfg, &plan));
	assert_int_equal(config[0x7c / 4], 0x4000);
	assert_int_equal(config[0xb4 / 4], 0x20);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++)
			assert_int_equal(tad[ch][0x80 / 4 + slot],
					 slot ? 0x0c : (ch & 1) ? 0x001040f0 : 0x0010000c);
	assert_false(hswep_configure_imc_geometry(&cfg, &plan));
}

static void test_mem_clock_request(void **unused)
{
	static uint32_t pcu[1024] __aligned(4096);
	init_config();
	memset(pcu, 0, sizeof(pcu));
	pcu[0] = 0x2f998086;
	pcu[0x98 / 4] = 0x80000000;
	config[0xb4 / 4] = 0x20;
	config[0x7c / 4] = 0x4000;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 1866),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x80000000);
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_RESET_REQUIRED);
	assert_int_equal(pcu[0x98 / 4], 0x80000010);
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_MATCH);
	assert_int_equal(hswep_request_mem_clock(pcu, config, 1600, 2133),
			 HSWEP_CLOCK_RESET_REQUIRED);
	assert_int_equal(pcu[0x98 / 4], 0x8000000c);
	pcu[0x98 / 4] = 8;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_RESET_REQUIRED);
	assert_int_equal(pcu[0x98 / 4], 0x10);
	pcu[0x98 / 4] = 0x10a;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x10a);
	pcu[0x98 / 4] = 0x12;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_RESET_REQUIRED);
	assert_int_equal(pcu[0x98 / 4], 0x10);
	pcu[0x98 / 4] = 0x13;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x13);
	config[0xb4 / 4] = 0x128;
	pcu[0x98 / 4] = 5;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 5);
}

static void test_uncore_ratio(void **unused)
{
	static const struct {
		unsigned int mts, ratio, required;
	} cases[] = {
		{ 1333, 10, 7 }, { 1600, 12, 8 },
		{ 1866, 14, 10 }, { 2133, 16, 11 },
	};

	init_config();
	config[0xb4 / 4] = 0x20;
	config[0x7c / 4] = 0x4000;
	memset(clock_pcu, 0, sizeof(clock_pcu));
	clock_pcu[0] = 0x2f998086;
	clock_testing = true;
	clock_stalled = false;
	clock_reply = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		uint32_t target = UINT32_MAX;
		clock_pcu[0x98 / 4] = cases[i].ratio;
		clock_pcu[0x90 / 4] = 0;
		clock_pcu[0x8c / 4] = 0x1234;
		clock_polls = 0;
		clock_command = 0x800000a4 | cases[i].required << 16 |
			cases[i].required << 8;
		assert_true(hswep_prepare_uncore_ratio(clock_pcu, config,
				cases[i].mts, 0x8000061e, &target));
		assert_int_equal(target, 0x8000001e | cases[i].required << 8);
		assert_int_equal(clock_polls, 1);
		assert_int_equal(clock_pcu[0x8c / 4], 0);

		/* Do not lower a valid existing minimum or touch the mailbox. */
		clock_pcu[0x8c / 4] = 0x4567;
		assert_true(hswep_prepare_uncore_ratio(clock_pcu, config,
				cases[i].mts, 0x0c1e, &target));
		assert_int_equal(target, 0x0c1e);
		assert_int_equal(clock_polls, 1);
		assert_int_equal(clock_pcu[0x8c / 4], 0x4567);
	}

	uint32_t target = 0xfeedface;
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2133, 0x060a, &target));
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2133, 0x201e, &target));
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2400, 0x061e, &target));
	assert_int_equal(target, 0xfeedface);
	assert_int_equal(clock_pcu[0x8c / 4], 0x4567);

	clock_pcu[0x98 / 4] = 0x12;
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2133, 0x061e, &target));
	assert_int_equal(clock_pcu[0x8c / 4], 0x4567);
	clock_pcu[0x98 / 4] = 0x10;

	clock_command = 0x800b0ba4;
	clock_reply = 2;
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2133, 0x061e, &target));
	assert_int_equal(target, 0xfeedface);
	clock_pcu[0x90 / 4] = 0;
	clock_stalled = true;
	clock_polls = 0;
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2133, 0x061e, &target));
	assert_int_equal(target, 0xfeedface);
	assert_int_equal(clock_polls, 100);

	/* An already busy mailbox must not be overwritten. */
	clock_pcu[0x90 / 4] = clock_command = 0x80000001;
	clock_pcu[0x8c / 4] = 0x1234;
	clock_polls = 0;
	assert_false(hswep_prepare_uncore_ratio(clock_pcu, config, 2133, 0x061e, &target));
	assert_int_equal(clock_polls, 100);
	assert_int_equal(clock_pcu[0x8c / 4], 0x1234);
	assert_int_equal(clock_pcu[0x90 / 4], clock_command);
	assert_int_equal(target, 0xfeedface);
	clock_testing = clock_stalled = false;
}

static void test_timing_candidate(void **unused)
{
	struct ddr4_spd_timings spd = {
		.tck_min_ps = 938, .tck_max_ps = 1500, .cas_supported = 1ull << 15,
	};
	struct ddr4_cycle_minima cycles;
	for (unsigned int i = 0; i < DDR4_TIMING_COUNT; i++)
		spd.minimum_ps[i] = 15000;
	spd.minimum_ps[DDR4_TAA] = 14060;

	assert_true(hswep_timing_candidate(&spd, 2133, UINT64_MAX, &cycles));
	assert_int_equal(cycles.tck_ps, 938);
	assert_int_equal(cycles.cas, 15);
	assert_int_equal(cycles.minimum[DDR4_TWR], 16);
	assert_int_equal(spd.tck_min_ps, 938);
	spd.tck_min_ps++;
	assert_false(hswep_timing_candidate(&spd, 2133, UINT64_MAX, &cycles));
	assert_true(hswep_timing_candidate(&spd, 1866, UINT64_MAX, &cycles));
	assert_int_equal(cycles.tck_ps, 1071);
	assert_int_equal(cycles.minimum[DDR4_TWR], 14);
	assert_false(hswep_timing_candidate(&spd, 2400, UINT64_MAX, &cycles));
}

static void test_primary_timings(void **unused)
{
	static uint32_t csr_regs[HSWEP_CHANNELS][1024] __aligned(4096);
	volatile void *csr[HSWEP_CHANNELS] = { NULL, csr_regs[1], NULL, csr_regs[3] };
	struct hswep_imc_config cfg = { .global = config };
	struct ddr4_cycle_minima timings = {
		.tck_ps = 938, .cas = 14,
		.minimum = { [DDR4_TAA] = 14, [DDR4_TRCD] = 14, [DDR4_TRP] = 14,
			     [DDR4_TRAS] = 32, [DDR4_TRC] = 49,
			     [DDR4_TWR] = 16, [DDR4_TFAW] = 26,
			     [DDR4_TRRD_S] = 4, [DDR4_TRRD_L] = 6,
			     [DDR4_TWTR_S] = 3, [DDR4_TWTR_L] = 9,
			     [DDR4_TCCD_L] = 6, [DDR4_TRFC1] = 374 },
	};
	uint32_t value = 0;
	const uint32_t expected = 14u | (14u << 9) | (11u << 14) |
		(35u << 19) | (14u << 27);
	const uint32_t preserved = 0x060001e0;

	assert_true(hswep_primary_timing_value(&timings, 2133, &value));
	assert_int_equal(value, expected);
	assert_false(hswep_primary_timing_value(&timings, 1600, &value));
	assert_int_equal(value, expected);
	timings.minimum[DDR4_TRC] = 100;
	assert_false(hswep_primary_timing_value(&timings, 2133, &value));
	timings.minimum[DDR4_TRC] = 49;
	uint32_t secondary, bg, refresh;
	assert_true(hswep_extended_timing_values(&timings, 2133, &secondary, &bg, &refresh));
	assert_int_equal(secondary, 0x101c3084);
	assert_int_equal(bg, 0x02020906);
	assert_int_equal(refresh, (73u << 25) | (374u << 15) | 8318u);
	timings.minimum[DDR4_TRFC1] = 1024;
	assert_false(hswep_extended_timing_values(&timings, 2133, &secondary, &bg, &refresh));
	assert_int_equal(secondary, 0x101c3084);
	timings.minimum[DDR4_TRFC1] = 374;
	init_config();
	config[0x7c / 4] = 0x4000;
	config[0xb4 / 4] = 0x20;
	memset(csr_regs, 0, sizeof(csr_regs));
	csr_regs[1][0] = 0x2fb18086;
	csr_regs[3][0] = UINT32_MAX;
	csr_regs[1][0x200 / 4] = preserved;
	csr_regs[3][0x200 / 4] = preserved;
	assert_false(hswep_program_timings(&cfg, csr, 0xa, &timings, 2133));
	assert_int_equal(csr_regs[1][0x200 / 4], preserved);
	csr_regs[3][0] = 0x2fb58086;
	assert_true(hswep_program_timings(&cfg, csr, 0xa, &timings, 2133));
	assert_int_equal(csr_regs[1][0x200 / 4], preserved | expected);
	assert_int_equal(csr_regs[3][0x200 / 4], preserved | expected);
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		assert_int_equal(csr_regs[ch][0x204 / 4], secondary);
		assert_int_equal(csr_regs[ch][0x2a0 / 4], bg);
		assert_int_equal(csr_regs[ch][0x214 / 4], refresh);
	}
	assert_int_equal(csr_regs[0][0x200 / 4], 0);
	assert_int_equal(csr_regs[2][0x200 / 4], 0);
	assert_int_equal(config[0xb4 / 4], 0x20);
}

static void test_ddrio_common_init(void **unused)
{
	static uint32_t pair_regs[2][1024] __aligned(4096);
	volatile void *pair[] = { pair_regs[0], pair_regs[1] };
	static const struct { unsigned int mts; uint32_t ctl; } cases[] = {
		{ 1333, 0x08006ada }, { 1600, 0x080062b8 },
		{ 1866, 0x08005e97 }, { 2133, 0x08005a96 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		init_config();
		config[0x7c / 4] = 0x4400;
		config[0xb4 / 4] = 0x4;
		memset(pair_regs, 0, sizeof(pair_regs));
		pair_regs[0][0] = HSWEP_DDRIO_PAIR0_ID;
		pair_regs[1][0] = HSWEP_DDRIO_PAIR1_ID;
		for (unsigned int p = 0; p < 2; p++) {
			pair_regs[p][0x114 / 4] = 0x02000000;
			pair_regs[p][0x130 / 4] = 0xe0000000;
			pair_regs[p][0x134 / 4] = 0x400e4500;
		}
		pair_regs[0][0x13c / 4] = 0x4000;
		pair_regs[1][0x138 / 4] = UINT32_MAX;
		assert_false(hswep_ddrio_common_init(config, pair, cases[i].mts));
		assert_int_equal(pair_regs[0][0x118 / 4], 0);
		assert_int_equal(pair_regs[0][0x124 / 4], 0);
		assert_int_equal(pair_regs[0][0x130 / 4], 0xe0000000);
		pair_regs[1][0x138 / 4] = 0;
		assert_false(hswep_ddrio_common_init(config, pair, 2400));
		assert_int_equal(pair_regs[0][0x118 / 4], 0);
		assert_true(hswep_ddrio_common_init(config, pair, cases[i].mts));
		for (unsigned int p = 0; p < 2; p++) {
			assert_int_equal(pair_regs[p][0x114 / 4], 0x02000000);
			assert_int_equal(pair_regs[p][0x118 / 4], 0x4c816007);
			assert_int_equal(pair_regs[p][0x11c / 4], cases[i].ctl);
			assert_int_equal(pair_regs[p][0x120 / 4], 0x0205883f);
			assert_int_equal(pair_regs[p][0x124 / 4], 0x04000820);
			assert_int_equal(pair_regs[p][0x128 / 4], 0x11b00);
			assert_int_equal(pair_regs[p][0x12c / 4], 0x0057001e);
			assert_int_equal(pair_regs[p][0x138 / 4], 0x064083f8);
			assert_int_equal(pair_regs[p][0x130 / 4], 0x02302040);
			assert_int_equal(pair_regs[p][0x134 / 4], 0x400e4700);
			assert_int_equal(pair_regs[p][0x13c / 4], p ? 0x3fff84f0 : 0x3fffc4f0);
			assert_int_equal(pair_regs[p][0x140 / 4], 0x240b0000);
		}
		assert_int_equal(config[0xb4 / 4], 0x4);
	}
}

static void test_ddrio_calibration(void **unused)
{
	init_config();
	config[0x7c / 4] = 0x4000;
	config[0xb4 / 4] = 0x20;
	config[0xc0 / 4] = 0xc00;
	rcomp_polls = 0;
	rcomp_stalled = false;
	assert_false(hswep_prepare_ddrio(config));
	assert_true(hswep_start_ddrio_clock(config));
	assert_int_equal(config[0x7c / 4], 0x4400);
	assert_int_equal(config[0xb4 / 4], 0x4);
	assert_int_equal(config[0xc0 / 4], 0xc00);
	assert_false(hswep_start_ddrio_clock(config));
	assert_true(hswep_prepare_ddrio(config));
	assert_int_equal(config[0xb4 / 4], 0x4);
	assert_int_equal(config[0xc0 / 4], 0x10ed0);
	assert_int_equal(rcomp_polls, 2);
	assert_false(hswep_prepare_ddrio(config));

	config[0x7c / 4] = 0x4000;
	config[0xb4 / 4] = 0x20;
	config[0xc0 / 4] = 0x200c00;
	assert_false(hswep_start_ddrio_clock(config));
	assert_int_equal(config[0xb4 / 4], 0x20);
	assert_int_equal(config[0xc0 / 4], 0x200c00);
	assert_int_equal(config[0x7c / 4], 0x4000);

	config[0xc0 / 4] = 0xc00;
	assert_true(hswep_start_ddrio_clock(config));
	rcomp_polls = 0;
	rcomp_stalled = true;
	assert_false(hswep_prepare_ddrio(config));
	assert_int_equal(rcomp_polls, 200000);
	assert_int_equal(config[0xb4 / 4], 0x4);
	assert_int_equal(config[0xc0 / 4], 0xc0000ed0);
	rcomp_stalled = false;
}

static void test_ddrio_channel_stage(void **unused)
{
	init_config();
	config[0x7c / 4] = 0x4000;
	config[0xb4 / 4] = 0x20;
	config[0xc0 / 4] = 0xc00;
	memset(seq_csr, 0, sizeof(seq_csr));
	seq_csr[1][0] = 0x2fb18086;
	seq_csr[3][0] = 0x2fb58086;
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	seq_csr[1][0x704 / 4] = 0x100;
	seq_csr[3][0x704 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, false));
	assert_true(hswep_start_ddrio_clock(config));
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, false));
	assert_int_equal(seq_csr[1][0x704 / 4], 0x100);
	seq_csr[3][0x704 / 4] = 0x200;
	assert_true(hswep_ddrio_channel_stage(config, csr, 0xa, false));
	assert_int_equal(seq_csr[1][0x704 / 4], 0x8921);
	assert_int_equal(seq_csr[3][0x704 / 4], 0x8a21);
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, true));
	config[0xc0 / 4] = 0x10ed0;
	seq_csr[3][0x4a4 / 4] = 0x1234;
	assert_true(hswep_ddrio_channel_stage(config, csr, 0xa, true));
	assert_int_equal(seq_csr[1][0x4a4 / 4], 0x80000000);
	assert_int_equal(seq_csr[3][0x4a4 / 4], 0x80001234);
	assert_int_equal(seq_csr[0][0x704 / 4], 0);
	assert_int_equal(seq_csr[2][0x4a4 / 4], 0);
}

static void init_jedec_fixture(void)
{
	init_config();
	config[0x7c / 4] = 0x4400;
	config[0xb4 / 4] = 4;
	config[0xc0 / 4] = 0x10ed0;
	memset(seq_ras, 0, sizeof(seq_ras));
	memset(seq_csr, 0, sizeof(seq_csr));
	seq_ras[0] = 0x2f718086;
	seq_csr[1][0] = 0x2fb18086;
	seq_csr[3][0] = 0x2fb58086;
	seq_commands = seq_polls = seq_reset_stage = 0;
	seq_stalled = false;
}

static void test_jedec_sequence(void **unused)
{
	const struct ddr4_cycle_minima timings = {
		.tck_ps = 938, .cas = 14,
		.minimum = { [DDR4_TAA] = 14, [DDR4_TRCD] = 14, [DDR4_TRP] = 14,
			     [DDR4_TRAS] = 32, [DDR4_TRC] = 49,
			     [DDR4_TWR] = 18, [DDR4_TFAW] = 26,
			     [DDR4_TRRD_S] = 4, [DDR4_TRRD_L] = 6,
			     [DDR4_TWTR_S] = 3, [DDR4_TWTR_L] = 9,
			     [DDR4_TCCD_L] = 6, [DDR4_TRFC1] = 374 },
	};
	struct hswep_ddr4_policy policy = {
		.rtt_nom = DDR4_MR1_RTT_NOM_RZQ_4, .drive = DDR4_MR1_ODIMP_RZQ_7,
		.rtt_wr = DDR4_MR2_RTT_WR_OFF, .rtt_park = DDR4_MR5_RTT_PARK_OFF,
		.vref = 23,
	};
	/* Exercise the 18-cycle WR encoding independently of the 16-cycle floor. */
	const uint32_t expected_mr[] = {
		0x924, 0x100101, 0x2000d0, 0x300000, 0x400000, 0x500400, 0x600817,
	};
	const uint8_t order[] = { 3, 6, 5, 4, 2, 1, 0 };
	struct hswep_imc_geometry plan = { .channel_mask = 0xa };
	const struct hswep_imc_config cfg = { .global = config };
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	uint32_t mr[7], words[2];

	assert_true(hswep_plan_mrs(&timings, 2133, &policy, mr));
	assert_memory_equal(mr, expected_mr, sizeof(mr));
	policy.vref = 51;
	assert_false(hswep_plan_mrs(&timings, 2133, &policy, mr));
	assert_memory_equal(mr, expected_mr, sizeof(mr));
	assert_false(hswep_encode_ddr4_command(8, mr[0], words));
	assert_false(hswep_encode_ddr4_command(0, 0x700000, words));
	for (unsigned int i = 0; i < 7; i++)
		assert_true(hswep_encode_ddr4_command(0, mr[order[i]], seq_expected[i]));
	assert_true(hswep_encode_ddr4_command(0, ddr4_get_zqcal_cmd(DDR4_ZQCAL_LONG),
					     seq_expected[7]));
	assert_int_equal(seq_expected[0][0], 0x03000000);
	/* Independent active-CKE FIFO expectations for the complete
	 * JEDEC sequence: CS#, opcode, CKE-dependent field and parity.
	 */
	assert_int_equal(seq_expected[0][1], 0xbf0083fe);
	assert_int_equal(seq_expected[1][0], 0x06000817);
	assert_int_equal(seq_expected[1][1], 0x3f0083fe);
	assert_int_equal(seq_expected[2][0], 0x05000400);
	assert_int_equal(seq_expected[2][1], 0x3f0083fe);
	assert_int_equal(seq_expected[3][0], 0x04000000);
	assert_int_equal(seq_expected[3][1], 0x3f0083fe);
	assert_int_equal(seq_expected[4][0], 0x020000d0);
	assert_int_equal(seq_expected[4][1], 0xbf0083fe);
	assert_int_equal(seq_expected[5][0], 0x01000101);
	assert_int_equal(seq_expected[5][1], 0x3f0083fe);
	assert_int_equal(seq_expected[6][0], 0x00000924);
	assert_int_equal(seq_expected[6][1], 0xbf0083fe);
	assert_int_equal(seq_expected[7][0], 0x400);
	assert_int_equal(seq_expected[7][1], 0x3f00e3fe);

	init_jedec_fixture();
	plan.slot[1][0].rank_mask = 1;
	plan.slot[3][0].rank_mask = 3;
	seq_csr[1][0x21c / 4] = seq_csr[3][0x21c / 4] = 0x8030003f;
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mr));
	assert_int_equal(config[0xb4 / 4], 4);
	assert_int_equal(seq_csr[1][0x21c / 4], 0x8030003f);
	assert_int_equal(seq_csr[1][0x22c / 4], 0);
	plan.slot[3][0].rank_mask = 1;
	seq_csr[3][0x230 / 4] = UINT32_MAX;
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mr));
	assert_int_equal(config[0xb4 / 4], 4);
	assert_int_equal(seq_csr[1][0x21c / 4], 0x8030003f);
	seq_csr[3][0x230 / 4] = 0;
	jedec_testing = true;
	assert_true(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mr));
	jedec_testing = false;
	assert_int_equal(seq_commands, 16);
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		assert_int_equal(seq_csr[ch][0x22c / 4], 0x824);
		assert_int_equal(seq_csr[ch][0x21c / 4], 0x80000010);
		assert_int_equal(seq_csr[ch][0x230 / 4], 0x400);
	}
	assert_int_equal(config[0xb4 / 4], 0x1e0e);
	assert_int_equal(seq_ras[(0x208 + 4) / 4], 0);
	assert_int_equal(seq_ras[(0x208 + 12) / 4], 0);

	init_jedec_fixture();
	seq_stalled = true;
	jedec_testing = true;
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mr));
	jedec_testing = false;
	assert_int_equal(seq_commands, 0);
	assert_int_equal(seq_polls, 1000);
	assert_int_equal(config[0xb4 / 4], 0x1e06);
}

static void test_mpr_probe(void **unused)
{
	uint16_t observed[HSWEP_MAX_LANES][2], expected[HSWEP_MAX_LANES][2] = { 0 };
	const struct hswep_imc_config cfg = { .global = config };
	const struct hswep_ddrio_feedback_config ddrio = {
		.group = { feedback_regs[0], feedback_regs[1] },
	};
	uint32_t words[2];

	init_jedec_fixture();
	config[0xb4 / 4] = 0x1e0e;
	seq_csr[1][0x544 / 4] = 0x8001;
	seq_csr[1][0x500 / 4] = 0x10b;
	memset(feedback_regs, 0, sizeof(feedback_regs));
	feedback_regs[0][0] = 0x2fbe8086;
	feedback_regs[1][0] = 0x2fbf8086;
	captures = 0;
	for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		base[0x2e8 / 4] = 0x10000000;
		base[0x2f0 / 4] = 0x100;
		for (unsigned int nibble = 0; nibble < 2; nibble++) {
			expected[lane][nibble] = lane * 16 + nibble;
			feedback_regs[lane >= 7][(0x2a8 + 0x200 * (lane % 7) + nibble * 0x100) / 4] =
				0x10000000 | expected[lane][nibble];
		}
	}
	assert_true(hswep_ddrio_feedback(&ddrio, 1, observed));
	assert_memory_equal(observed, expected, sizeof(expected));
	assert_false(hswep_ddrio_feedback(&ddrio, 3, observed));
	feedback_regs[1][0x3a8 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_feedback(&ddrio, 1, observed));
	assert_memory_equal(observed, expected, sizeof(expected));
	feedback_regs[1][0x3a8 / 4] = expected[7][1];
	assert_true(hswep_encode_mpr_read(0, 0, words));
	assert_int_equal(words[0], 0);
	assert_int_equal(words[1], 0xbf00d3fe);
	assert_true(hswep_encode_mpr_read(0, 3, words));
	assert_int_equal(words[0], 0x03000000);
	assert_int_equal(words[1], 0xbf00d3fe);
	assert_false(hswep_encode_mpr_read(0, 4, words));
	assert_false(hswep_encode_mpr_read(8, 0, words));
	assert_true(hswep_encode_ddr4_command(0, 0x00300004, seq_expected[0]));
	assert_true(hswep_encode_mpr_read(0, 0, seq_expected[1]));
	assert_true(hswep_encode_mpr_read(0, 3, seq_expected[2]));
	assert_true(hswep_encode_ddr4_command(0, 0x00300000, seq_expected[3]));
	mpr_testing = true;
	assert_true(hswep_probe_mpr(&cfg, seq_ras, seq_csr[1], &ddrio, 1, 0x00300000));
	mpr_testing = false;
	assert_int_equal(seq_commands, 4);
	assert_int_equal(captures, 3);
	for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		assert_int_equal(base[0x2e8 / 4], 0x10000000);
		assert_int_equal(base[0x2f0 / 4], 0x100);
	}
	assert_int_equal(seq_csr[1][0x500 / 4], 0x10b);
	assert_int_equal(config[0xb4 / 4], 0x1e0e);
	assert_int_equal(seq_ras[0x20c / 4], 0);

	/* Capture failure must restore every lane, without issuing MR3. */
	seq_commands = 0;
	capture_fault = true;
	mpr_testing = true;
	assert_false(hswep_probe_mpr(&cfg, seq_ras, seq_csr[1], &ddrio, 1, 0x00300000));
	mpr_testing = capture_fault = false;
	assert_int_equal(seq_commands, 0);
	for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
		uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
		assert_int_equal(base[0x2e8 / 4], 0x10000000);
		assert_int_equal(base[0x2f0 / 4], 0x100);
	}
}

static void test_rcven_window(void **unused)
{
	uint32_t pass[4] = { 0 };
	uint16_t center = 999, width = 999;
	assert_false(hswep_rcven_window(pass, &center, &width));
	assert_int_equal(center, 999);
	assert_int_equal(width, 999);
	memset(pass, 0xff, sizeof(pass));
	assert_false(hswep_rcven_window(pass, &center, &width));
	memset(pass, 0, sizeof(pass));
	for (unsigned int p = 124; p < 136; p++) {
		unsigned int phase = p % 128;
		pass[phase / 32] |= 1u << (phase % 32);
	}
	assert_true(hswep_rcven_window(pass, &center, &width));
	assert_int_equal(center, 1);
	assert_int_equal(width, 11);
	memset(pass, 0, sizeof(pass));
	pass[0] = 7;
	assert_false(hswep_rcven_window(pass, &center, &width));
}

static void test_dual_rank_rdimm(void **unused)
{
	const struct hswep_imc_config cfg = { .global = config };
	struct hswep_imc_geometry plan = { .channel_mask = 0xa, .ecc = true };
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	const struct ddr4_rcd rcd = {
		.valid = true, .mirrored = true, .ca_drive = 0x65, .clock_drive = 5,
	};
	const uint32_t mr[] = {
		0x924, 0x100101, 0x2000d0, 0x300000, 0x400000, 0x500000, 0x600817,
	};
	static const uint16_t rcw[] = {
		0, 0x10, 0x20, 0x36, 0x45, 0x55, 0x40f, 0x8b,
		0xa2, 0xb0, 0xc0, 0xe0, 0xf0, 0x32c, 0x9c, 0xdc,
	};
	init_jedec_fixture();
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		plan.slot[ch][0].rank_mask = 3;
		plan.slot[ch][0].mtr = 0x105050;
		plan.slot[ch][0].rcd = rcd;
	}
	rdimm_testing = true;
	assert_true(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mr));
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		assert_int_equal(seq_csr[ch][0x544 / 4], 0x18003);
		assert_int_equal(rdimm_commands[ch], 58);
		for (unsigned int i = 0; i < ARRAY_SIZE(rcw); i++) {
			assert_int_equal(rdimm_fifo[ch][i][0], 0x07000000 | rcw[i]);
			assert_int_equal(rdimm_fifo[ch][i][1] & 0x7fffffff, 0x3f0083fe);
		}
		/* MR3 A/B, Vref latch sequence, mirrored MR6 on rank one. */
		assert_int_equal(rdimm_fifo[ch][16][0], 0x03000000);
		assert_int_equal(rdimm_fifo[ch][17][0], 0x0c002bf8);
		assert_int_equal(rdimm_fifo[ch][20][0], 0x06000897);
		assert_int_equal(rdimm_fifo[ch][38][0], 0x0900200f);
		assert_int_equal(rdimm_fifo[ch][38][1] & 0x3ff, 0x3fd);
		/* ZQCL must be the last two commands, one per chip select. */
		assert_int_equal(rdimm_fifo[ch][56][0], 0x400);
		assert_int_equal(rdimm_fifo[ch][56][1] & 0x3ff, 0x3fe);
		assert_int_equal(rdimm_fifo[ch][57][0], 0x400);
		assert_int_equal(rdimm_fifo[ch][57][1] & 0x3ff, 0x3fd);
	}

	struct hswep_ddrio_feedback_config ddrio = {
		.group = { feedback_regs[0], feedback_regs[1] }, .rcd = &rcd,
	};
	/* Repeat with the broken ECC lane on either channel. Check rollback
	 * and ensure the previous rank's trained delay is never overwritten.
	 */
	for (unsigned int run = 0; run < 4; run++) {
		rdimm_ch = (run & 1) ? 3 : 1;
		unsigned int expected_rt = 0, expected_io = 0;
		memset(seq_aux, 0, sizeof(seq_aux));
		memset(feedback_regs, 0, sizeof(feedback_regs));
		seq_aux[0] = rdimm_ch == 1 ? 0x2fb38086 : 0x2fb78086;
		feedback_regs[0][0] = rdimm_ch == 1 ? 0x2fbe8086 : 0x2fba8086;
		feedback_regs[1][0] = feedback_regs[0][0] + 0x10000;
		for (rdimm_rank = 0; rdimm_rank < 2; rdimm_rank++) {
			ddrio.rank = rdimm_rank;
			rdimm_missing_ecc = (run == 0 && !rdimm_rank) || (run == 3 && rdimm_rank);
			rdimm_commands[rdimm_ch] = 0;
			seq_csr[rdimm_ch][0x554 / 4] = 0xff;
			enum hswep_rcven_result result = hswep_train_receive_enable(
				&cfg, seq_ras, csr[rdimm_ch], seq_aux, &ddrio, rdimm_ch, 2133, mr, NULL);
			assert_int_equal(result, rdimm_missing_ecc ?
					 HSWEP_RCVEN_MISSED : HSWEP_RCVEN_ALIGNED);
			if (!rdimm_missing_ecc) {
				expected_rt |= 0x47 << (8 * rdimm_rank);
				expected_io |= 4 << (4 * rdimm_rank);
			}
			assert_int_equal(rdimm_commands[rdimm_ch], 12);
			assert_int_equal(seq_csr[rdimm_ch][0x554 / 4], 0xff);
			assert_int_equal(config[0xb4 / 4], 0x1e0e);
		}
		assert_int_equal(seq_aux[0x80 / 4], expected_rt);
		assert_int_equal(seq_aux[0x8c / 4], expected_io);
		for (unsigned int rank = 0; rank < 2; rank++) {
			bool trained = expected_io & (4u << (4 * rank));
			for (unsigned int n = 0; n < 2; n++) {
				unsigned int offset = 0x400 + 0x100 * n + 4 * rank;
				assert_int_equal(feedback_regs[1][offset / 4], trained ? 72 : 0);
			}
		}
	}

	/* Both halves of the check byte participate in the raw MPR sample. */
	uint16_t feedback[HSWEP_MAX_LANES][2];
	feedback_regs[1][0x4a8 / 4] = 0x101;
	feedback_regs[1][0x5a8 / 4] = 0x1aa;
	assert_true(hswep_ddrio_feedback(&ddrio, rdimm_ch, feedback));
	assert_int_equal(feedback[8][0], 0x101);
	assert_int_equal(feedback[8][1], 0x1aa);
	feedback_regs[1][0x5a8 / 4] = UINT32_MAX;
	assert_false(hswep_probe_mpr(&cfg, seq_ras, csr[rdimm_ch], &ddrio, rdimm_ch, mr[3]));
	feedback_regs[1][0x5a8 / 4] = 0;
	rdimm_commands[rdimm_ch] = 0;
	assert_true(hswep_probe_mpr(&cfg, seq_ras, csr[rdimm_ch], &ddrio, rdimm_ch, mr[3]));
	assert_int_equal(rdimm_commands[rdimm_ch], 6);
	for (unsigned int i = 0; i < 6; i++)
		assert_int_equal(rdimm_fifo[rdimm_ch][i][1] & 0x3ff, 0x3fd);

	rdimm_rank = ddrio.rank;
	rdimm_commands[rdimm_ch] = 0;
	rdimm_exit_fault = true;
	assert_int_equal(hswep_train_receive_enable(&cfg, seq_ras, csr[rdimm_ch],
			seq_aux, &ddrio, rdimm_ch, 2133, mr, NULL), HSWEP_RCVEN_ERROR);
	rdimm_exit_fault = false;
	rdimm_testing = false;
	init_jedec_fixture();
}

static void test_rcven_train(void **unused)
{
	const struct hswep_imc_config cfg = { .global = config };
	const struct hswep_ddrio_feedback_config ddrio = {
		.group = { feedback_regs[0], feedback_regs[1] },
	};
	const uint32_t mr[7] = { [3] = 0x00300000, [4] = 0x00400000 };

	enum { NO_WINDOW, ALIGNED, CENTER_LOST, TIMEOUT, COUNTER_FAULT };
	static const struct {
		enum hswep_rcven_result result;
		unsigned int runs;
	} cases[] = {
		[NO_WINDOW] = { HSWEP_RCVEN_MISSED, 128 },
		[ALIGNED] = { HSWEP_RCVEN_ALIGNED, 130 },
		[CENTER_LOST] = { HSWEP_RCVEN_MISSED, 129 },
		[TIMEOUT] = { HSWEP_RCVEN_ERROR, 0 },
		[COUNTER_FAULT] = { HSWEP_RCVEN_ERROR, 1 },
	};

	for (unsigned int scenario = 0; scenario < ARRAY_SIZE(cases); scenario++) {
		bool good = scenario == ALIGNED;
		bool complete = cases[scenario].runs >= 128;
		init_jedec_fixture();
		config[0xb4 / 4] = 0x1e0e;
		seq_csr[1][0x544 / 4] = 0x8001;
		seq_csr[1][0x500 / 4] = 0x10b;
		seq_csr[1][0x204 / 4] = 0x125c3394;
		seq_ras[0x284 / 4] = 0x1234;
		seq_ras[0x288 / 4] = 0x5678;
		memset(seq_aux, 0, sizeof(seq_aux));
		seq_aux[0] = 0x2fb38086;
		seq_aux[0x80 / 4] = 0x12345600;
		seq_aux[0x8c / 4] = 0x65432100;
		seq_aux[0x90 / 4] = 0x67891200;
		seq_aux[0x534 / 4] = 0x1200;
		seq_aux[0x50c / 4] = 0x81000000;
		memset(feedback_regs, 0, sizeof(feedback_regs));
		feedback_regs[0][0] = 0x2fbe8086;
		feedback_regs[1][0] = 0x2fbf8086;
		for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
			uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
			base[0x2e8 / 4] = 0x1000;
			base[0x2f0 / 4] = 0x08000400;
			base[0x200 / 4] = 0x00140003;
			base[0x300 / 4] = 0x00140007;
		}
		assert_true(hswep_encode_ddr4_command(0, mr[3] | 4, seq_expected[0]));
		seq_expected[1][0] = 0xa5;
		seq_expected[1][1] = 0x3f00c3fe;
		assert_true(hswep_encode_ddr4_command(0, mr[4] | (1u << 10), seq_expected[2]));
		assert_true(hswep_encode_ddr4_command(0, mr[4], seq_expected[3]));
		assert_true(hswep_encode_ddr4_command(0, mr[3], seq_expected[4]));
		rcven_runs = 0;
		rcven_has_window = scenario != NO_WINDOW;
		rcven_center_lost = scenario == CENTER_LOST;
		rcven_stalled = scenario == TIMEOUT;
		rcven_counter_fault = scenario == COUNTER_FAULT;
		struct hswep_trace_plan trace;
		const char requests[] = "3a001142e801" "4a002142a801" "5a0031420001";
		assert_true(hswep_trace_plan_parse(requests, sizeof(requests) - 1, &trace));
		rcven_testing = true;
		enum hswep_rcven_result result = hswep_train_receive_enable(
			&cfg, seq_ras, seq_csr[1], seq_aux, &ddrio, 1, 2133, mr, &trace);
		rcven_testing = false;
		assert_int_equal(result, cases[scenario].result);
		assert_int_equal(trace.items[0].status, HSWEP_TRACE_OK);
		assert_int_equal(trace.items[0].values[0], 0x02001004);
		assert_int_equal(trace.items[1].status, complete ? HSWEP_TRACE_OK : HSWEP_TRACE_PENDING);
		assert_int_equal(trace.items[2].status, complete ? HSWEP_TRACE_OK : HSWEP_TRACE_PENDING);
		if (complete)
			assert_int_equal(trace.items[2].values[0], 0x0014027f);
		assert_int_equal(seq_commands, 5);
		assert_int_equal(rcven_runs, cases[scenario].runs);
		assert_int_equal(seq_ras[0x20c / 4], 0);
		assert_int_equal(seq_ras[0x284 / 4], 0x1234);
		assert_int_equal(seq_ras[0x288 / 4], 0x5678);
		assert_int_equal(seq_csr[1][0x500 / 4], 0x10b);
		assert_int_equal(seq_csr[1][0x540 / 4], 0);
		assert_int_equal(seq_csr[1][0x204 / 4], 0x125c3394);
		assert_int_equal(seq_aux[0x534 / 4], 0x1200);
		assert_int_equal(seq_aux[0x50c / 4], 0x81000000);
		assert_int_equal(seq_aux[0x80 / 4], good ? 0x12345647 : 0x12345600);
		assert_int_equal(seq_aux[0x8c / 4], good ? 0x65432104 : 0x65432100);
		assert_int_equal(seq_aux[0x90 / 4], good ? 0x67891210 : 0x67891200);
		for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
			uint32_t *base = feedback_regs[lane >= 7] + (lane % 7) * 0x200 / 4;
			assert_int_equal(base[0x2e8 / 4], 0x1000);
			assert_int_equal(base[0x2f0 / 4], 0x08000400);
			assert_int_equal(base[0x200 / 4], good ? 0x00140000 | (72 + lane) : 0x00140003);
			assert_int_equal(base[0x300 / 4], good ? 0x00140200 | (104 + lane) : 0x00140007);
		}
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
	}
}

static void test_ddrio_lane_init(void **unused)
{
	static uint32_t regs[HSWEP_CHANNELS][2][1024] __aligned(4096);
	struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS] = {
		[1] = { .group = { regs[1][0], regs[1][1] } },
		[3] = { .group = { regs[3][0], regs[3][1] } },
	};
	init_config();
	config[0x7c / 4] = 0x4400;
	config[0xb4 / 4] = 0x4;
	memset(regs, 0, sizeof(regs));
	regs[1][0][0] = 0x2fbe8086;
	regs[1][1][0] = 0x2fbf8086;
	regs[3][0][0] = 0x2fba8086;
	regs[3][1][0] = 0x2fbb8086;
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2)
		for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
			uint32_t *base = regs[ch][lane >= 7] + (lane % 7) * 0x200 / 4;
			base[0x2ac / 4] = 0x10000;
			base[0x280 / 4] = base[0x380 / 4] = 0x80000000;
			base[0x200 / 4] = 0x12345678;
		}
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		regs[ch][1][0x60c / 4] = 0x100e63ff;
		regs[ch][1][0x820 / 4] = 0x41234567;
		regs[ch][1][0x830 / 4] = 0x000007ff;
	}
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 60));
	assert_int_equal(regs[1][0][0x2e8 / 4], 0);
	regs[3][1][0x2f8 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 50));
	assert_int_equal(regs[1][0][0x2e8 / 4], 0);
	regs[3][1][0x2f8 / 4] = 0;
	regs[3][1][0xe30 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 50));
	assert_int_equal(regs[1][1][0x600 / 4], 0);
	assert_int_equal(regs[1][0][0x200 / 4], 0x12345678);
	regs[3][1][0xe30 / 4] = 0;
	/* An inactive rank and the check byte must be untouched on UDIMM. */
	regs[1][0][0x204 / 4] = 0x55;
	regs[1][1][0x4a8 / 4] = 0x1234;
	regs[1][1][0x584 / 4] = UINT32_MAX;
	for (unsigned int ohms = 50; ohms <= 100; ohms += 50) {
		assert_true(hswep_ddrio_lane_init(config, ddrio, 0xa, ohms));
		for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2)
			for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
				uint32_t *base = regs[ch][lane >= 7] + (lane % 7) * 0x200 / 4;
				assert_int_equal(base[0x2f8 / 4], 0x0057001e);
				assert_int_equal(base[0x2e8 / 4], 0x1000);
				assert_int_equal(base[0x2ec / 4], 0x07efd000);
				assert_int_equal(base[0x2f0 / 4], 0x08000400);
				assert_int_equal(base[0x2f4 / 4], ohms == 50 ? 0x42009ecf : 0x42009e4f);
				assert_int_equal(base[0x2ac / 4], 0x67f84);
				assert_int_equal(base[0x2d4 / 4], 0x4802a613);
				assert_int_equal(base[0x2d8 / 4], 0x10412010);
				for (unsigned int n = 0; n < 2; n++) {
					uint32_t *rank = base + n * 0x100 / 4;
					assert_int_equal(rank[0x200 / 4], 0);
					assert_int_equal(rank[0x220 / 4], 0);
					assert_int_equal(rank[0x240 / 4], 0);
					assert_int_equal(rank[0x260 / 4], 0x00208208);
					assert_int_equal(rank[0x280 / 4], n ? 0x0017bdef : 0x0007bdef);
					assert_int_equal(rank[0x2a0 / 4], 0);
					assert_int_equal(rank[0x2a4 / 4], 0);
				}
			}
	}
	assert_int_equal(regs[1][0][0x204 / 4], 0x55);
	assert_int_equal(regs[1][1][0x584 / 4], UINT32_MAX);
	const struct ddr4_rcd rcd = { .valid = true };
	ddrio[1].rcd = ddrio[3].rcd = &rcd;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 50));
	assert_int_equal(regs[1][0][0x204 / 4], 0x55);
	regs[1][1][0x584 / 4] = 0;
	assert_true(hswep_ddrio_lane_init(config, ddrio, 0xa, 50));
	assert_int_equal(regs[1][0][0x204 / 4], 0);
	assert_int_equal(regs[1][1][0x4a8 / 4], 0x1234);
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		uint32_t *ca = regs[ch][1];
		assert_int_equal(ca[0x564 / 4], 0x00208208);
		assert_int_equal(ca[0x580 / 4], 0x0007bdef);
		assert_int_equal(ca[0x584 / 4], 0x0007bdef);
		assert_int_equal(ca[0x600 / 4], 0x00618000);
		assert_int_equal(ca[0xc00 / 4], ca[0x600 / 4]);
		assert_int_equal(ca[0x60c / 4], 0x31ee627c);
		assert_int_equal(ca[0xc0c / 4], ca[0x60c / 4]);
		assert_int_equal(ca[0x630 / 4], 0x03c00000);
		assert_int_equal(ca[0xc30 / 4], ca[0x630 / 4]);
		assert_int_equal(ca[0x810 / 4], 0x014d3000);
		assert_int_equal(ca[0xe10 / 4], ca[0x810 / 4]);
		assert_int_equal(ca[0x81c / 4], 0x21e00108);
		assert_int_equal(ca[0xe1c / 4], ca[0x81c / 4]);
		assert_int_equal(ca[0x820 / 4], 0x01234567);
		assert_int_equal(ca[0xe20 / 4], ca[0x820 / 4]);
		assert_int_equal(ca[0x830 / 4], 0x03c0001f);
		assert_int_equal(ca[0xe30 / 4], ca[0x830 / 4]);
		assert_int_equal(ca[0xa04 / 4], 0x014d3009);
		assert_int_equal(ca[0xa10 / 4], 0x01e60808);
	}
	assert_int_equal(regs[0][0][0x2e8 / 4], 0);
	assert_int_equal(regs[2][0][0x2e8 / 4], 0);
	assert_int_equal(config[0xb4 / 4], 0x4);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_snapshot),
		cmocka_unit_test(test_snapshot_rejects_bad_config),
		cmocka_unit_test(test_completion),
		cmocka_unit_test(test_ddrio_snapshot),
		cmocka_unit_test(test_trace_read),
		cmocka_unit_test(test_trace_plan),
		cmocka_unit_test(test_spd_byte),
		cmocka_unit_test(test_spd_byte_rejects_bad_state),
		cmocka_unit_test(test_set_period),
		cmocka_unit_test(test_set_period_guards),
		cmocka_unit_test(test_prepare_spd),
		cmocka_unit_test(test_full_spd),
		cmocka_unit_test(test_spd_service),
		cmocka_unit_test(test_spd_program),
		cmocka_unit_test(test_spd_page_select_nack),
		cmocka_unit_test(test_full_spd_stale_page),
		cmocka_unit_test(test_full_spd_errors),
		cmocka_unit_test(test_dimm_geometry),
		cmocka_unit_test(test_imc_geometry),
		cmocka_unit_test(test_program_imc_geometry),
		cmocka_unit_test(test_mem_clock_request),
		cmocka_unit_test(test_uncore_ratio),
		cmocka_unit_test(test_timing_candidate),
		cmocka_unit_test(test_primary_timings),
		cmocka_unit_test(test_ddrio_common_init),
		cmocka_unit_test(test_ddrio_lane_init),
		cmocka_unit_test(test_ddrio_calibration),
		cmocka_unit_test(test_ddrio_channel_stage),
		cmocka_unit_test(test_jedec_sequence),
		cmocka_unit_test(test_mpr_probe),
		cmocka_unit_test(test_rcven_window),
		cmocka_unit_test(test_rcven_train),
		cmocka_unit_test(test_dual_rank_rdimm),
	};

	return cb_run_group_tests(tests, NULL, NULL);
}
