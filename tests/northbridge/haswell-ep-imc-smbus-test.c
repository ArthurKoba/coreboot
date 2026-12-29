/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/ddr4_profile.h>
#include <northbridge/intel/haswell_ep/ddr_diag_menu.h>
#include <northbridge/intel/haswell_ep/imc_smbus.h>
#include <northbridge/intel/haswell_ep/training_debug.h>
#include <northbridge/intel/haswell_ep/memory_map.h>
#include <mainboard/x99z/v500/spd_service.h>
#include <string.h>
#include <tests/test.h>
#include <timer.h>

#include "haswell-ep-spd-manufacturer-data.h"

static uint32_t config[1024] __aligned(4096);
static unsigned int rcomp_polls;
static bool rcomp_stalled;
static uint32_t seq_ras[1024] __aligned(4096);
static uint32_t seq_csr[HSWEP_CHANNELS][1024] __aligned(4096);
static uint32_t seq_expected[11][2];
static bool jedec_testing, mpr_testing, seq_stalled;
static unsigned int seq_commands, seq_polls, seq_reset_stage;
static uint32_t feedback_regs[2][1024] __aligned(4096);
static unsigned int captures;
static bool capture_fault;
static bool rcven_testing, rcven_has_window, rcven_center_lost, rcven_stalled;
static bool rcven_counter_fault;
static unsigned int rcven_expected_rt;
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
		assert_int_equal(seq_csr[1][0x544 / 4] & 0x007f80ff, 1);
		assert_int_equal(seq_csr[3][0x544 / 4] & 0x007f80ff, 1);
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
		assert_int_equal(ch, seq_commands < ARRAY_SIZE(seq_expected) ? 1 : 3);
		assert_int_equal(seq_csr[ch][0x530 / 4], seq_expected[seq_commands % ARRAY_SIZE(seq_expected)][0]);
		assert_int_equal(seq_csr[ch][0x534 / 4], seq_expected[seq_commands % ARRAY_SIZE(seq_expected)][1]);
		switch (seq_commands % ARRAY_SIZE(seq_expected)) {
		case 5: assert_int_equal(seq_csr[ch][0x230 / 4], 0x440); break;
		case 7: assert_int_equal(seq_csr[ch][0x21c / 4], 0x10); break;
		case 9: assert_int_equal(seq_csr[ch][0x22c / 4], 0x824); break;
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
			    (seq_aux[0x80 / 4] & 0xff) == rcven_expected_rt &&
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

static bool rdimm_testing, rdimm_exit_fault, rdimm_split, rdimm_one_done;
static unsigned int rdimm_commands[4], rdimm_missing[4], rdimm_runs[2];
static bool dqs_testing;
static unsigned int rdimm_mask = 0xa;
static unsigned int single_channel;
static bool wl_testing, wl_flat, udimm_testing;
static unsigned int udimm_ranks;
static enum { WL_PHASE_EDGES, WL_CONSTANT_LOW, WL_CONSTANT_HIGH } wl_feedback;
static unsigned int wl_samples, wl_fail, wl_rank;
static bool tx_testing, tx_extended, tx_training, tx_eye_testing, tx_eye_stalled;
static unsigned int tx_phase, tx_eye_case, probe_step;
static bool probe_testing, probe_alias;
enum tx_case { TX_NO_HITS, TX_MISSING, TX_SPREAD, TX_ECC, TX_PASS };
static enum tx_case tx_case;
static unsigned int tx_options;
static bool eye_testing;
static unsigned int eye_phase, eye_fault;
static bool eye_asymmetric, eye_constant_pass;
static int eye_offset;
static uint32_t eye_flat, eye_verify_error;
static uint32_t rdimm_fifo[4][64][2];
static uint32_t other_aux[1024] __aligned(4096);
static uint32_t other_regs[2][1024] __aligned(4096);

static void rdimm_delay(void)
{
	if (rdimm_exit_fault && rdimm_commands[1] == 24)
		return;
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		if (seq_ras[(0x208 + ch * 4) / 4] != 0x205)
			continue;
		unsigned int i = rdimm_commands[ch]++;
		assert_true(i < 64);
		rdimm_fifo[ch][i][0] = seq_csr[ch][0x530 / 4];
		rdimm_fifo[ch][i][1] = seq_csr[ch][0x534 / 4];
		/* A mirrored rank-1 MR4 also encodes 7. Only RCWs use this mask. */
		if (!dqs_testing && (rdimm_fifo[ch][i][0] >> 24) == 7) {
			assert_int_equal(seq_csr[ch][0x544 / 4] & 0x007f80ff,
					 ch == single_channel ? (i < 14 ? 1 : 0x8001) :
					 (i < 14 ? 3 : 0x18003));
			assert_int_equal(config[0x7c / 4], 0x4404);
		}
		if (rdimm_exit_fault && ch == 1 && i == 23) {
			/* The final MR3 did not complete and ignores cancellation. */
			seq_ras[0x200 / 4] = 1;
			return;
		}
		seq_ras[0x204 / 4] = 1u << (16 + ch);
		return;
	}
	if (!(seq_ras[0x200 / 4] & 5))
		return;

	unsigned int r = seq_ras[0x2b8 / 4];
	assert_true(r < 2);
	if (probe_testing) {
		unsigned int ranks = udimm_testing ? udimm_ranks : 2;
		unsigned int pass = probe_step / ranks;
		assert_int_equal(r, probe_step % ranks);
		assert_int_equal(seq_ras[0x400 / 4], pass ? 0x04000084 : 0x04100084);
		assert_int_equal(seq_ras[0x408 / 4], 0x04000084);
		assert_int_equal(seq_aux[0x550 / 4], r ^ (pass == 2) ? UINT32_MAX : 0);
		bool fail = (pass == 2) ^ (probe_alias && pass && !r);
		seq_csr[3][0x558 / 4] = seq_csr[3][0x55c / 4] = fail ? UINT32_MAX : 0;
		seq_csr[3][0x610 / 4] = fail ? 0xff : 0;
		seq_ras[0x200 / 4] = 0;
		seq_ras[0x204 / 4] = 1u << 19;
		probe_step++;
		return;
	}
	if (tx_eye_testing) {
		assert_int_equal(r, 1);
		assert_int_equal(seq_ras[0x484 / 4], 0);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		if (tx_eye_stalled) {
			/* CH3 never signals completion and ignores stop. */
			seq_ras[0x200 / 4] = 1;
			seq_ras[0x204 / 4] = 0x70000;
			return;
		}
		assert_int_equal(seq_ras[0x400 / 4], 0x041000e4);
		assert_int_equal(seq_ras[0x408 / 4], 0x040000e4);
		assert_int_equal(seq_ras[0x258 / 4], 0x0f0000f8);
		assert_int_equal(seq_aux[0x550 / 4], 0xaaaaaaaa);
		uint32_t errors = 0;
		for (unsigned int b = 0; b < 18; b++) {
			unsigned int l = b / 2;
			unsigned int off = (0x244 + (l % 7) * 0x200 + 0x100 * (b % 2)) / 4;
			uint32_t word = feedback_regs[l >= 7][off];
			unsigned int p = tx_phase == 128 ? 54 + b : tx_phase;
			unsigned int strobe = b == 0 ? 192 : 64;
			assert_int_equal((word >> 9) & 511, strobe);
			assert_int_equal(word & 0x1c0, MAX(0, (int)strobe - 96 + (int)p) & 0x1c0);
			if (p < 34 + b || p > 75 + b)
				errors |= 1u << b;
		}
		if (tx_eye_case == 0 || (tx_eye_case == 1 && tx_phase == 128))
			errors |= 1u << 17;
		seq_csr[3][0x56c / 4] = errors;
		seq_csr[3][0x558 / 4] = seq_csr[3][0x55c / 4] = 0;
		seq_csr[3][0x610 / 4] = 0;
		seq_ras[0x200 / 4] = 0;
		seq_ras[0x204 / 4] = 1u << 19;
		tx_phase++;
		return;
	}
	if (tx_training) {
		if (udimm_testing) {
			assert_true(r < udimm_ranks);
			assert_int_equal(seq_csr[3][0x554 / 4], 0xff);
		}
		/* Byte 0 lower needs one more cycle. The other 17 devices
		 * share a clock unless the test simulates impossible skew. */
		bool final = seq_aux[0x550 / 4] == UINT32_MAX;
		bool extended = CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4) && !final;
		unsigned int code = (seq_csr[3][0x20c / 4] >> 8) & 7;
		assert_int_equal(seq_ras[0x214 / 4], extended ? 0x01100584 : 0x01080584);
		assert_int_equal(seq_ras[0x400 / 4], extended ? 0x84 : 0x04100084);
		assert_int_equal(seq_ras[0x408 / 4], extended ? 0x02100084 : 0x04000084);
		assert_int_equal(seq_ras[0x258 / 4], extended ? 0x040000f8 : 0x070000f8);
		assert_int_equal(seq_ras[0x474 / 4], 0xffff);
		assert_int_equal(seq_csr[3][0x548 / 4], extended ? 0xf0ff0001 : 0xffff0001);
		if (extended) {
			assert_int_equal(seq_ras[0x410 / 4], 0x04000084);
			if (!udimm_testing)
				assert_int_not_equal(code, 4);
		}
		unsigned int group = tx_case == TX_SPREAD ? 4 : 2; /* 4 encodes -1 */
		uint32_t lo = (feedback_regs[0][0x240 / 4 + r] >> 9) & 511;
		if (final) {
			assert_int_equal(code, 2);
			assert_int_equal(lo, 192);
			assert_int_equal(feedback_regs[0][0x2a0 / 4] & 0xff, 0);
		}
		uint32_t common = final || code == group ? 0 : UINT32_MAX;
		uint32_t lo_error = final || code == 3 ? 0 : 15;
		if (tx_case == TX_NO_HITS) {
			common = UINT32_MAX;
			lo_error = 15;
		}
		seq_csr[3][0x558 / 4] = (common & ~15u) | lo_error;
		seq_csr[3][0x55c / 4] = common;
		seq_csr[3][0x560 / 4] = seq_csr[3][0x564 / 4] = 0;
		uint32_t ecc = common & 0xff;
		if (r && tx_case == TX_MISSING)
			ecc |= 0x10;
		if (r && final && tx_case == TX_ECC)
			ecc |= 0x8000;
		seq_csr[3][0x610 / 4] = udimm_testing ? 0xffff : ecc;
		seq_ras[0x200 / 4] = 0;
		seq_ras[0x204 / 4] = 1u << 19;
		return;
	}
	if (tx_testing) {
		assert_int_equal(r, 1);
		assert_int_equal(seq_ras[0x20c / 4], 0);
		assert_int_equal(seq_ras[0x214 / 4], tx_extended ? 0x01100584 : 0x01080584);
		assert_int_equal(seq_ras[0x400 / 4], tx_extended ? 0x84 : 0x04100084);
		assert_int_equal(seq_ras[0x408 / 4], tx_extended ? 0x02100084 : 0x04000084);
		if (tx_extended)
			assert_int_equal(seq_ras[0x410 / 4], 0x04000084);
		assert_int_equal(seq_aux[0x534 / 4], 0x8049);
		assert_int_equal(seq_csr[3][0x540 / 4], 0);
		assert_int_equal(seq_csr[3][0x554 / 4], 0);
		assert_int_equal(config[0xb4 / 4], 0x1e06);
		assert_int_equal(feedback_regs[0][0x240 / 4], 0);
		assert_int_equal(seq_aux[0x550 / 4], tx_options & HSWEP_TX_INVERT ? UINT32_MAX : 0);
		uint32_t lo = (feedback_regs[0][0x244 / 4] >> 9) & 511;
		uint32_t hi = (feedback_regs[1][0x544 / 4] >> 9) & 511;
		assert_int_equal(hi - lo, 64 + (int8_t)(tx_options & 0xf0) / 2);
		assert_int_equal(feedback_regs[0][0x2e8 / 4],
				 tx_options & HSWEP_TX_LATCH ? 0x600000 : 0);
		seq_csr[3][0x558 / 4] = 2;
		seq_csr[3][0x55c / 4] = 1;
		seq_csr[3][0x560 / 4] = 0x10;
		seq_csr[3][0x564 / 4] = 0x80000000;
		seq_csr[3][0x610 / 4] = 0x1002;
		seq_ras[0x200 / 4] = 0;
		seq_ras[0x204 / 4] = 1u << 19;
		return;
	}
	if (eye_testing) {
		assert_int_equal(seq_ras[0x20c / 4], 0);
		assert_int_equal(seq_ras[0x214 / 4], 0x01088584);
		assert_int_equal(seq_ras[0x400 / 4], 0x04100082);
		assert_int_equal(seq_ras[0x408 / 4], 0x04000082);
		assert_int_equal(seq_aux[0x534 / 4], 0x8049);
		assert_int_equal(seq_aux[0x518 / 4], 0xaaaaaa);
		assert_int_equal(seq_aux[0x51c / 4], 0xcccccc);
		assert_int_equal(seq_aux[0x520 / 4], 0xf0f0f0);
		assert_int_equal(seq_aux[0x550 / 4], UINT32_MAX);
		assert_int_equal(seq_aux[0x554 / 4], UINT32_MAX);
		assert_int_equal(config[0xb4 / 4], 0x1e06);
		uint32_t errors = 0;
		for (unsigned int l = 0; l < HSWEP_MAX_LANES; l++)
			for (unsigned int n = 0; n < 2; n++) {
				unsigned int off = (0x200 + (l % 7) * 0x200 + 0x100 * n) / 4 + r;
				unsigned int bit = 2 * l + n;
				unsigned int phase = eye_phase < 72 ? eye_phase : (68 + eye_offset + bit) % 72;
				assert_int_equal(feedback_regs[l >= 7][off],
					72 | (phase << 10) | (phase << 17));
				/* 16 samples crossing phase zero. Even widths round down. */
				if (eye_asymmetric ? (phase + 144 - 61 - bit) % 72 >= 16 :
				    phase < 16 || phase > 48)
					errors |= 1u << bit;
			}
		if (eye_phase == 72)
			errors |= eye_verify_error;
		uint32_t measured = eye_constant_pass ? 0 : errors | eye_flat;
		seq_csr[3][0x56c / 4] = eye_phase == eye_fault ? UINT32_MAX : measured;
		eye_phase++;
		seq_ras[0x200 / 4] = 0;
		seq_ras[0x204 / 4] = 1u << 19;
		return;
	}
	if ((rdimm_mask & 2) && !(r && single_channel == 1))
		assert_int_equal(seq_ras[0x2b0 / 4], r);
	unsigned int run = rdimm_runs[r]++;
	uint32_t ready = 0;
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		unsigned int ctl = seq_ras[(0x208 + ch * 4) / 4];
		if (!(rdimm_mask & (1u << ch)) || (r && ch == single_channel)) {
			assert_int_equal(ctl, 0);
			continue;
		}
		if (run < 128) {
			assert_int_equal(ctl, 0x01089d84);
			assert_int_equal(rdimm_commands[ch], dqs_testing || ch == single_channel ? 8 : 14 + r * 4);
		}
		if (!ctl)
			continue;
		assert_int_equal(seq_csr[ch][0x554 / 4], 0);
		uint32_t *aux = ch == 1 ? other_aux : seq_aux;
		uint32_t (*regs)[1024] = ch == 1 ? other_regs : feedback_regs;
		unsigned int rt = (aux[0x80 / 4] >> (8 * r)) & 0xff;
		assert_int_equal(aux[0x90 / 4], ch == 1 ? 0x10 : 0x11);
		for (unsigned int lane = 0; lane < HSWEP_MAX_LANES; lane++) {
			uint32_t *base = regs[lane >= 7] + (lane % 7) * 0x200 / 4;
			uint32_t count = 0;
			for (unsigned int n = 0; n < 2; n++) {
				unsigned int pi = base[(0x200 + 0x100 * n) / 4 + r] & 511;
				if (run < 128)
					assert_int_equal(pi, run);
				if (rt == 0x49 && pi >= 20 && pi <= 60 &&
				    !((rdimm_missing[ch] & (1u << r)) && lane == 8))
					count |= 64u << (9 * n);
				/* One additional iteration with only byte 0 low. */
				if (rdimm_split && ch == 3 && run == 129 && lane)
					count |= 64u << (9 * n);
			}
			base[0x2a8 / 4] = count;
		}
		ready |= 1u << (16 + ch);
	}
	seq_ras[0x200 / 4] = 0;
	seq_ras[0x204 / 4] = rdimm_one_done ? 1u << 17 : ready;
}

static bool phase_testing;
static unsigned int sampling_pulses, clock_latches;

static uint32_t phy[HSWEP_CHANNELS][2][1024] __aligned(4096);
static unsigned int phases[4], rx_pulses, rx_runs, mr5_commands[4];
static bool phase_retry, phase_missing, rx_testing;
enum rx_fault {
	RX_OK, RX_FLAT, RX_NEGATIVE, RX_DEAD, RX_BAD_READ, RX_STUCK, RX_NO_EDGES,
	RX_STALE, RX_STALL, RX_STALL_EXIT,
};
static enum rx_fault rx_fault;
static unsigned int rx_mask = 10;
static unsigned int rx_sides, rx_mode;

static uint32_t *phy_lane(unsigned int ch, unsigned int lane)
{
	return phy[ch][lane >= 7] + (lane % 7) * 0x200 / 4;
}

static void phase_feedback(void)
{
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		uint32_t *a = phy[ch][1];
		if (!(a[0xa10 / 4] & 0x80000000))
			continue;
		unsigned int sample = phases[ch]++;
		unsigned int step = sample / 50 % 64;
		bool retry = sample >= 3200;
		assert_int_equal(a[0x62c / 4] & 63, step);
		assert_int_equal((a[0x62c / 4] >> 22) & 63, (step + 32) & 63);
		/* Exactly 25 highs before the edge and 24 afterwards. */
		bool high = sample % 50 < (step < 5 ? 25 : 24);
		a[0x62c / 4] = (a[0x62c / 4] & ~0x2100u) |
			(high ? 0x100 : 0) | (step < 7 ? 0x2000 : 0);
		a[0xc2c / 4] = (a[0xc2c / 4] & ~0x2100u) |
			(step < 9 ? 0x100 : 0) | (step < 11 ? 0x2000 : 0);
		a[0xe2c / 4] = (a[0xe2c / 4] & ~0xfff00u) | (step < 6 ? 0x200 : 0);
		a[0x82c / 4] = (a[0x82c / 4] & ~0xfff00u) | (step < 17 ? 0x400 : 0);
		a[0xa1c / 4] = (a[0xa1c / 4] & ~0xf00u) | (step < 12 ? 0x100 : 0);
		for (unsigned int l = 0; l < 9; l++) {
			uint32_t *b = phy_lane(ch, l);
			assert_int_equal(b[0x2dc / 4] & 63, (step + (l & 1) * 32) & 63);
			assert_int_equal(b[0x2e8 / 4], 0x40200000);
			b[0x2a8 / 4] = step < 3 ? 0x33c : 0;
			b[0x3a8 / 4] = step < 8 + ch + l ? 0x33c : 0;
			if (l == 8 && ch == 1) {
				if (phase_missing)
					b[0x3a8 / 4] &= ~0xcu;
				if (phase_retry && !retry)
					b[0x2a8 / 4] &= ~0x300u;
			}
		}
	}
}

static void rx_delay(unsigned int usecs)
{
	assert_int_equal(config[0xb4 / 4], usecs == 20 && (config[0xb4 / 4] & 0x20) ?
			 0x1e26 : 0x1e06);
	if (usecs == 10) {
		assert_int_equal(config[0xc0 / 4] & 0x4001ffff, 0x40010ed0);
		if (rx_fault == RX_STALE)
			return;
		if (rx_fault == RX_STALL || (rx_fault == RX_STALL_EXIT && rx_runs == 1)) {
			config[0xc0 / 4] |= 0x80000000;
			return;
		}
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			if (!(rx_mask & (1u << ch))) {
				assert_int_equal(mr5_commands[ch], 0);
				assert_int_equal(phy[ch][1][0x128 / 4], rx_mode);
				continue;
			}
			assert_int_equal(phy[ch][1][0x128 / 4], rx_runs ? rx_mode : rx_mode | 4);
			assert_int_equal(phy[ch][1][0x108 / 4], rx_runs ? 0x800 + ch : 0x800);
			assert_int_equal(mr5_commands[ch], rx_runs ? 4 * rx_sides : 0);
		}
		if (++rcomp_polls & 1)
			config[0xc0 / 4] |= 0x80000000;
		else {
			config[0xc0 / 4] &= ~0x80000000u;
			rx_runs++;
		}
		return;
	}
	if (usecs == 1) {
		for (unsigned int ch = 1; ch < 4; ch += 2)
			if (seq_ras[(0x208 + ch * 4) / 4] == 0x205) {
				unsigned int i = mr5_commands[ch]++;
				uint32_t word = seq_csr[ch][0x530 / 4];
				unsigned int cmd = i / rx_sides;
				assert_int_equal(seq_csr[ch][0x230 / 4], cmd < 2 ? 0 : 0x40);
				assert_int_equal(word, (cmd < 2 ? 0x05000000 : 0x05000040) ^
						 (i % rx_sides ? 0x0f002bf8 : 0));
				assert_int_equal(seq_csr[ch][0x534 / 4] & 0x3ff,
						 cmd & 1 ? 0x3fd : 0x3fe);
				seq_ras[0x204 / 4] = 1u << (16 + ch);
			}
		return;
	}
	assert_int_equal(usecs, 20);
	if (config[0xb4 / 4] == 0x1e26)
		return;
	if (rx_runs == 2)
		return;
	unsigned int pulse = rx_pulses++;
	/* Represent a single bank on the same timeline as the paired scan. */
	if (rx_mask != 10) {
		unsigned int first = rx_mask == 8;
		if (pulse < 130)
			pulse = pulse / 2 * 3 + (pulse & 1 ? 2 : first);
		else
			pulse = 195 + (pulse - 130) * 2 + first;
	}
	unsigned int armed = 0;
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		if (!(phy_lane(ch, 0)[0x2e8 / 4] & 8))
			continue;
		armed |= 1u << ch;
		assert_int_equal(mr5_commands[ch], 2 * rx_sides);
		assert_int_equal(seq_csr[ch][0x230 / 4], 0);
		for (unsigned int l = 0; l < 9; l++) {
			uint32_t *b = phy_lane(ch, l);
			unsigned int v = b[0x2a4 / 4] & 127;
			unsigned int code = b[0x280 / 4] & 31;
			assert_int_equal(b[0x2e8 / 4], 0x02101008);
			assert_int_equal(b[0x2f0 / 4], 0x08000460);
			assert_int_equal(b[0x2f4 / 4] & 0x1c0, 0x1c0);
			assert_int_equal(b[0x3a4 / 4], 0x80808080u | v * 0x01010101);
			assert_int_equal(b[0x380 / 4] & 0xfffff, code * 0x8421);
			assert_int_equal(b[0x284 / 4], 0x2007bdef);
			if (pulse < 195) {
				assert_int_equal(v, 31 + pulse / 3);
				assert_int_equal(code, pulse % 3 == 2 ? 11 : 19);
				b[0x2a8 / 4] = code == 11 && v >= 40 + l && v <= 50 + l ?
						 0x3ffff : 0;
				/* A flat or negative score still has a center. Keep
				 * the subsequent input-offset response independent.
				 */
				if (rx_fault == RX_FLAT || rx_fault == RX_NO_EDGES ||
				    (rx_fault == RX_DEAD && ch == 3 && l == 8))
					b[0x2a8 / 4] = 0;
				if (rx_fault == RX_NEGATIVE)
					b[0x2a8 / 4] = code == 11 ? 0 :
						(v >= 56 && v <= 61 ? 1 : 7);
				continue;
			}
			if (rx_fault == RX_FLAT || rx_fault == RX_NO_EDGES ||
			    (rx_fault == RX_DEAD && ch == 3 && l == 8))
				assert_int_equal(v, 64);
			else if (rx_fault == RX_NEGATIVE)
				assert_int_equal(v, 59);
			else
				assert_int_equal(v, 46 + l);
			assert_int_equal(code, (pulse - 195) / 2);
			unsigned int bits = 0;
			for (unsigned int bit = 0; bit < 8; bit++)
				if (code <= bit + ch + l)
					bits |= 1u << bit;
			if (!l)
				bits = (bits & ~1u) | 0x80;
			if ((rx_fault == RX_STUCK && ch == 1 && l == 6) ||
			    (rx_fault == RX_DEAD && ch == 3 && l == 8) ||
			    rx_fault == RX_NO_EDGES)
				bits = 0;
			b[0x2a8 / 4] = (bits & 15) | 0xf0;
			b[0x3a8 / 4] = (bits & 0xf0) | 15;
			if (rx_fault == RX_BAD_READ && ch == 3 && l == 7)
				b[0x3a8 / 4] = UINT32_MAX;
		}
	}
	unsigned int expected = pulse < 195 ? (pulse % 3 == 2 ? 10 : pulse % 3 ? 8 : 2) :
				((pulse - 195) % 2 ? 8 : 2);
	assert_int_equal(armed, expected & rx_mask);
}

void timer_monotonic_get(struct mono_time *now)
{
	/* No raw transaction has been queued by the training tests. */
	fail_msg("Unexpected raw IOSAV transaction during training");
}

void udelay(unsigned int usecs)
{
	if (rx_testing) {
		rx_delay(usecs);
		return;
	}
	if (phase_testing) {
		if (usecs == 1) {
			phase_feedback();
			return;
		}
		uint32_t init = config[0xb4 / 4];
		if (usecs == 2000) {
			assert_int_equal(init, 0x1e04);
			clock_latches++;
		} else {
			assert_int_equal(usecs, 20);
			assert_int_equal(init, sampling_pulses & 1 ? 0x1e04 : 0x1e24);
			sampling_pulses++;
		}
		return;
	}
	if (rdimm_testing) {
		if (wl_testing && usecs == 20 && config[0xb4 / 4] == 0x1e06 &&
		    (feedback_regs[0][0x2e8 / 4] & 0x200000)) {
			assert_int_equal(seq_csr[3][0x540 / 4], 0x8001 << wl_rank);
			for (unsigned int l = 0; l < (udimm_testing ? 8 : 9); l++) {
				uint32_t *reg = &feedback_regs[l >= 7][(l % 7) * 0x200 / 4];
				uint32_t phase = 128 + wl_samples;
				assert_int_equal(reg[0x2e8 / 4], 0x200082 | (wl_rank << 22));
				assert_int_equal(reg[0x2f0 / 4], 0x20);
				for (unsigned int n = 0; n < 2; n++)
					assert_int_equal(reg[(0x240 + n * 0x100) / 4 + wl_rank],
						(phase << 9) | ((phase & 32) << 17));
				uint32_t counts = (wl_samples < 64 ? 6 : 5) |
					((wl_samples < 64 && !(wl_flat && l == 8) ? 5 : 7) << 9);
				if (udimm_testing)
					counts = wl_samples < 32 ? 6 : wl_samples < 64 ? 6 << 9 : 0;
				if (wl_feedback != WL_PHASE_EDGES) {
					const uint32_t level = wl_feedback == WL_CONSTANT_LOW ? 5 : 6;
					counts = level | (level << 9);
				}
				reg[0x2a8 / 4] = l == 8 && wl_samples == wl_fail ? UINT32_MAX : counts;
			}
			wl_samples++;
		}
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
	if (usecs == 20 || usecs == 1) {
		assert_int_equal(config[0xb4 / 4], 0x1e04);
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

static void test_training_debug(void **unused)
{
	uint32_t regs[1024] = { [0x204 / 4] = 0xd09c3684 };
	const char valid[] = "1234280bc000000040000000f4e7";
	assert_false(training_debug_armed());
	assert_true(training_debug_parse(valid, sizeof(valid) - 1));
	assert_true(training_debug_armed());
	assert_false(training_debug_parse(valid, sizeof(valid) - 2));
	assert_false(training_debug_parse("0234280bc000000040000000f4e7", 28));
	/* Valid checksums, invalid field, mask, target and checkpoint. */
	assert_false(training_debug_parse("123428ffc000000040000000beeb", 28));
	assert_false(training_debug_parse("1234280bffffff00400000004aeb", 28));
	assert_false(training_debug_parse("1234240bc0000000400000002cc6", 28));
	assert_false(training_debug_parse("1234680bc000000040000000222b", 28));
	assert_true(training_debug_requested(DBG_JEDEC, 3));
	training_debug_apply(DBG_JEDEC, 1, NULL, regs, NULL);
	training_debug_apply(DBG_RX, 3, NULL, regs, NULL);
	assert_int_equal(regs[0x204 / 4], 0xd09c3684);
	training_debug_apply(DBG_JEDEC, 3, NULL, regs, NULL);
	assert_int_equal(regs[0x204 / 4], 0x509c3684);
	uint32_t aux[256] = { [0x268 / 4] = 0x80 };
	assert_true(training_debug_parse("12342817000000010000000182b9", 28));
	assert_false(training_debug_parse("123438170000000100000001b70a", 28));
	training_debug_apply(DBG_JEDEC, 3, NULL, regs, aux);
	assert_int_equal(aux[0x268 / 4], 0x81);
	assert_int_equal(regs[0x268 / 4], 0);
	assert_true(training_debug_parse("0100697a", 8));
	assert_false(training_debug_requested(DBG_JEDEC, 3));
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
	dimm.rcd = (struct ddr4_rcd) { .valid = true };
	dimm.rank1_mirrored = true;
	assert_true(hswep_plan_dimm_geometry(&dimm, &g));
	assert_int_equal(g.mtr, 0x001050f0);
	assert_true(g.rcd.valid && g.rank1_mirrored);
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
	assert_false(g.rank1_mirrored);
	assert_int_equal(g.size_mib, 4096);
}

static void test_x99z_population(void **unused)
{
	struct paged_spd_mock m;
	struct hswep_spd_inventory inv = { .scan_complete = true, .timing_constraints_valid = true };
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	struct hswep_imc_geometry plan;
	struct hswep_ddr4_policy policy[HSWEP_CHANNELS];
	init_paged_spd(&m);
	assert_false(mainboard_get_dimm_slots(&inv, slots));
	for (unsigned int mask = 1; mask <= 3; mask++) {
		inv.count = 0;
		for (unsigned int seg = 0; seg < 2; seg++) {
			struct hswep_spd_endpoint *ep = &inv.endpoint[seg][4];
			ep->valid = ep->geometry_valid = mask & (1u << seg);
			ep->result = ep->valid ? HSWEP_SMBUS_OK : HSWEP_SMBUS_NO_RESPONSE;
			if (!ep->valid)
				continue;
			assert_int_equal(spd_decode_ddr4(&ep->dimm, m.bytes), SPD_STATUS_OK);
			inv.count++;
		}
		assert_true(mainboard_get_dimm_slots(&inv, slots));
		assert_true(mainboard_ddr4_policy(slots, 2666, policy));
		const unsigned int ch = mask & 1 ? 1 : 3;
		assert_int_equal(policy[ch].vref, 23);
		assert_int_equal(policy[ch].read_dqs_offset, -4);
		assert_true(mainboard_ddr4_policy(slots, 2133, policy));
		assert_int_equal(policy[ch].read_dqs_offset, 0);
		assert_true(hswep_plan_imc_geometry(slots, &plan));
		assert_int_equal(plan.channel_mask, (mask & 1 ? 2 : 0) | (mask & 2 ? 8 : 0));
		assert_int_equal(plan.total_mib, 8192 * inv.count);
		inv.count++;
		assert_false(mainboard_get_dimm_slots(&inv, slots));
	}
	inv.count = 1;
	inv.endpoint[0][4].result = HSWEP_SMBUS_ERROR;
	assert_false(mainboard_get_dimm_slots(&inv, slots));
	/* A malformed CH1 is still visible, but cannot veto an isolated CH3. */
	assert_true(mainboard_spd_selected(2, 0, 4));
	assert_false(mainboard_spd_selected(2, 1, 4));
	assert_false(mainboard_spd_selected(8, 1, 0));
	inv.endpoint[0][4].excluded = !mainboard_spd_selected(8, 0, 4);
	inv.endpoint[1][4].excluded = !mainboard_spd_selected(8, 1, 4);
	assert_true(mainboard_get_dimm_slots(&inv, slots));
	assert_int_equal(slots[1][0].state, HSWEP_SLOT_EMPTY);
	assert_int_equal(slots[3][0].state, HSWEP_SLOT_POPULATED);
	inv.endpoint[0][4].excluded = false;
	inv.endpoint[0][4].result = HSWEP_SMBUS_NO_RESPONSE;
	struct dimm_attr_ddr4_st *d = &inv.endpoint[1][4].dimm;
	d->dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM;
	d->rcd.valid = d->ecc_extension = true;
	d->sdram_width = 0;
	d->ranks = 2;
	assert_true(mainboard_get_dimm_slots(&inv, slots));
	assert_true(mainboard_ddr4_policy(slots, 2133, policy));
	assert_int_equal(policy[3].vref, 21);
	assert_true(policy[3].x4);
}

static void test_dram_ranges(void **unused)
{
	struct hswep_dram_range ranges[HSWEP_DRAM_RANGES];
	struct hswep_memory_map map = { .spans = 2, .low_mib = 2048, .top_mib = 18432 };

	assert_int_equal(hswep_dram_ranges(&map, ranges), 3);
	assert_int_equal(ranges[0].start, 0);
	assert_int_equal(ranges[0].end, 0xa0000);
	assert_int_equal(ranges[1].start, 0x100000);
	assert_int_equal(ranges[1].end, 0x80000000);
	assert_int_equal(ranges[2].start, 0x100000000ull);
	assert_int_equal(ranges[2].end, 0x480000000ull);
	map.low_mib = 1024;
	assert_int_equal(hswep_dram_ranges(&map, ranges), 0);
	map.top_mib = 4096;
	assert_int_equal(hswep_dram_ranges(&map, ranges), 2);
	map.low_mib = 3072;
	assert_int_equal(hswep_dram_ranges(&map, ranges), 0);
}

static void test_memory_map(void **unused)
{
	struct hswep_memory_map map;
	struct hswep_imc_geometry g = { .channel_mask = 8, .total_mib = 16384, .ecc = true };
	g.slot[3][0].size_mib = g.total_mib;
	g.slot[3][0].rank_mask = 3;
	assert_true(hswep_plan_memory_map(&g, 2048, &map));
	assert_int_equal(map.spans, 2);
	assert_int_equal(map.sad[0], 0x7c1);
	assert_int_equal(map.sad[1], 0xfc0);
	assert_int_equal(map.sad[2], 0x47c1);
	assert_int_equal(map.tad[0], 0x1f0ff);
	assert_int_equal(map.tad[1], 0x11f0ff);
	assert_int_equal(map.offset[1], 2048);
	assert_int_equal(map.rir[3], 0x9000003e);
	for (unsigned int i = 0; i < 8; i++)
		assert_int_equal(map.target[3][i], (i % 2) << 16);
	uint32_t sad[64] = { 0x2ffc8086 }, ha[64] = { 0x2fa08086 };
	uint32_t iio[64] = { 0x2f288086 }, imc[256] = { 0x2fa88086 };
	uint32_t ubox[64] = { 0x2f1f8086 };
	uint32_t ch3[128] = { 0x2fad8086 };
	struct hswep_decoders dev = {
		.sad = (void *)sad, .ha = (void *)ha,
		.iio = (void *)iio, .imc = (void *)imc, .channel[3] = (void *)ch3,
	};
	assert_false(hswep_program_memory_map(&dev, &map));
	imc[0xb4 / 4] = 0x1e0e;
	sad[0xf8 / 4] = 1;
	assert_false(hswep_program_memory_map(&dev, &map));
	assert_int_equal(ch3[0x108 / 4], 0);
	sad[0xf8 / 4] = 0;
	assert_true(hswep_program_memory_map(&dev, &map));
	assert_int_equal(imc[0xb4 / 4], 0x1e0e);
	assert_int_equal(iio[0xd0 / 4], 0x7c000000);
	assert_int_equal(iio[0xd4 / 4], 0x7c000000);
	assert_int_equal(iio[0xd8 / 4], 4);
	assert_int_equal(sad[0x70 / 4], map.sad[2]);
	assert_int_equal(ch3[0x124 / 4], 0x10000);
	for (unsigned int i = 1; i < 5; i++)
		assert_int_equal(ch3[0x108 / 4 + i], 0x3e);
	assert_int_equal(ch3[0x94 / 4], 0x800);
	for (unsigned int i = 0; i < 12; i++)
		assert_int_equal(ha[0x40 / 4 + i], imc[0x80 / 4 + i]);
	assert_false(hswep_program_memory_map(&dev, &map));

	/* NORMAL follows map activation and releases temporary CKE overrides. */
	assert_false(hswep_complete_handoff(&dev, &map));
	assert_false(hswep_enter_normal(&dev, &map));
	uint32_t phy[2][1024] = { 0 }, csr[512] = { 0 };
	dev.csr[3] = (void *)csr;
	dev.phy[3][0] = (void *)phy[0];
	dev.phy[3][1] = (void *)phy[1];
	imc[0x7c / 4] = 0x4404;
	csr[0x4a4 / 4] = 0xa0001234;
	csr[0x544 / 4] = 0x18003;
	csr[0x704 / 4] = 0x8821;
	phy[1][0xe1c / 4] = 0xa1e2018e;
	ch3[0x80 / 4] = 0x105050;
	assert_true(hswep_enter_normal(&dev, &map));
	assert_int_equal(ch3[0x80 / 4], 0x1c5050);
	assert_int_equal(csr[0x4a4 / 4], 0x20001234);
	assert_int_equal(csr[0x544 / 4], 0);
	assert_int_equal(csr[0x704 / 4], 0x8020);
	assert_int_equal(phy[1][0xe1c / 4], 0x21e2018e);
	assert_int_equal(phy[1][0x4f4 / 4], 0x10);
	assert_int_equal(phy[1][0x4f0 / 4], 0x20);
	assert_int_equal(imc[0x7c / 4], 0x4d04);
	assert_int_equal(imc[0xb4 / 4], 0xe);
	assert_false(hswep_complete_handoff(&dev, &map));
	dev.ubox = (void *)ubox;
	ubox[0x44 / 4] = 0x1234abcd;
	imc[0x300 / 4] = 0x200;
	ha[0x84 / 4] = 0x7780;
	imc[0x7c / 4] &= ~4u;
	assert_false(hswep_complete_handoff(&dev, &map));
	assert_int_equal(ha[0x70 / 4], 0);
	assert_int_equal(imc[0xb4 / 4], 0xe);
	imc[0x7c / 4] |= 4;
	assert_true(hswep_complete_handoff(&dev, &map));
	assert_int_equal(ha[0x84 / 4], 0x7480);
	assert_int_equal(ha[0x70 / 4], 0x20000);
	assert_int_equal(ubox[0x44 / 4], 0x1234ab8d);
	assert_int_equal(imc[0x300 / 4], 0x80000200);
	assert_int_equal(imc[0xb4 / 4], 0x8e);
	assert_false(hswep_complete_handoff(&dev, &map));
	/* Single-rank x8 has no check byte or ECC enable bit. */
	struct hswep_imc_geometry udimm = { .channel_mask = 8, .total_mib = 4096 };
	udimm.slot[3][0].size_mib = 4096;
	udimm.slot[3][0].rank_mask = 1;
	assert_true(hswep_plan_memory_map(&udimm, 2048, &map));
	assert_false(map.ecc);
	assert_int_equal(map.rir[3], 0x8000000e);
	assert_int_equal(map.top_mib, 6144);
	sad[0x60 / 4] = map.sad[0];
	ch3[0x108 / 4] = map.rir[3];
	csr[0x544 / 4] = 0x8001;
	phy[1][0x4f4 / 4] = 0;
	imc[0xb4 / 4] = 0x1e0e;
	imc[0x7c / 4] = 0x4404;
	assert_false(hswep_enter_normal(&dev, &map));
	imc[0x7c / 4] = 0x4400;
	assert_true(hswep_enter_normal(&dev, &map));
	assert_int_equal(phy[1][0x4f4 / 4], 0);
	assert_int_equal(imc[0x7c / 4], 0x4d00);
	assert_true(hswep_complete_handoff(&dev, &map));
	assert_int_equal(imc[0xb4 / 4], 0x8e);

	g.channel_mask |= 2;
	g.slot[1][0] = g.slot[3][0];
	g.total_mib *= 2;
	assert_true(hswep_plan_memory_map(&g, 3072, &map));
	assert_int_equal(map.tad[0] & 0xfff, 0x1dd);
	assert_int_equal(map.offset[1], 1024);
	assert_int_equal(map.top_mib, 33792);
	g.slot[1][0].size_mib = 8192;
	g.total_mib = 24576;
	assert_true(hswep_plan_memory_map(&g, 2048, &map));
	assert_int_equal(map.spans, 3);
	assert_int_equal(map.offset[2], 10240);
	assert_int_equal(map.tad[2] & 0xfff, 0xff);
	g.slot[1][0].size_mib = 1024;
	g.total_mib = 17408;
	assert_true(hswep_plan_memory_map(&g, 3072, &map));
	assert_int_equal(map.spans, 3);
	assert_int_equal(map.offset[1], 1024);
	assert_int_equal(map.offset[2], 2048);
	g.total_mib++;
	assert_false(hswep_plan_memory_map(&g, 2048, &map));
	assert_false(hswep_plan_memory_map(&g, 0, &map));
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

static void test_x4_slots(void **unused)
{
	struct hswep_imc_geometry plan = { .channel_mask = 0xa };
	struct hswep_rcven_config cfg = { .channel_mask = 0xa };
	uint32_t aux[2][256] = { 0 };
	cfg.channel[1].aux = aux[0];
	cfg.channel[3].aux = aux[1];
	plan.slot[1][0].rank_mask = 3;
	plan.slot[1][0].mtr = 1u << 7;
	plan.slot[3][0].rank_mask = 3;
	plan.slot[3][2].rank_mask = 1;
	assert_true(hswep_configure_x4_slots(&cfg, &plan));
	assert_int_equal(aux[0][0x268 / 4], 0);
	assert_int_equal(aux[1][0x268 / 4], 5);
	cfg.channel[3].aux = NULL;
	assert_false(hswep_configure_x4_slots(&cfg, &plan));
}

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

static void profile_test_set_crc(uint8_t raw[SPD_SIZE_MAX_DDR4], unsigned int start)
{
	const uint16_t crc = ddr_crc16(raw + start, 126);
	raw[start + 126] = crc;
	raw[start + 127] = crc >> 8;
}

static void test_profile_timing_pack(void **unused)
{
	assert_int_equal(hswep_pack_timing_20c(16, 5), 0xb0);
	assert_int_equal(hswep_pack_timing_20c(20, 5), 0xb4);
	assert_int_equal(hswep_pack_timing_20c(23, 6), 0xd7);
	assert_int_equal(hswep_pack_timing_20c(26, 7), 0xfa);
	assert_int_equal(hswep_pack_timing_20c(29, 8), 0xfd);
	assert_int_equal(hswep_pack_timing_20c(32, 8), 0xff);
	for (uint32_t prev = 0; prev < 512; prev++)
		assert_int_equal(((prev & ~0xffu) | hswep_pack_timing_20c(29, 8)) & 0x100u,
				 prev & 0x100u);
}

static void test_2400_draft(void **unused)
{
	const struct dimm_attr_ddr4_st dimm = {
		.rcd.valid = true, .dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM,
		.part_number = "MTA36ASF2G72PZ-2G3B1",
		.ranks = 2, .size_mb = 16384, .ecc_extension = true,
		.monolithic = true, .symmetric_ranks = true,
	};
	/* Synthetic evidence for the planner, not an SPD dump from a board. */
	uint8_t raw[SPD_SIZE_MAX_DDR4] = { [131] = 0x19, [133] = 4, [134] = 0xb3, [135] = 0x10 };
	struct ddr4_spd_timings spd = {
		.tck_min_ps = 833, .tck_max_ps = 1500, .cas_supported = 1u << 17,
	};
	for (unsigned int i = 0; i < DDR4_TIMING_COUNT; i++)
		spd.minimum_ps[i] = 14000;
	profile_test_set_crc(raw, 0);
	profile_test_set_crc(raw, 128);
	struct hswep_ddr4_2400_draft plan = { .ratio = 0x55 };
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0b20, &plan), HSWEP_DDR4_DRAFT_PLATFORM);
	assert_int_equal(plan.ratio, 0x55);
	struct dimm_attr_ddr4_st different = dimm;
	different.ranks = 1;
	assert_int_equal(hswep_ddr4_2400_calculate(&different, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_DIMM);
	assert_int_equal(plan.ratio, 0x55);
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x406f1, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_PLATFORM);
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.ratio, 18);
	assert_int_equal(plan.reference, 0);
	assert_int_equal(plan.timing_20c, 0xfd);
	assert_int_equal(plan.timings.tck_ps, 833);
	assert_int_equal(plan.timings.cas, 17);
	assert_int_equal(plan.stock_cwl, 16);
	assert_int_equal(plan.stock_mr2_cwl, 0x28);
	assert_int_equal(plan.rcd_adder, 0);

	spd.tck_min_ps = 938;
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_TIMING);
	raw[131] = 9;
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_SPD_CRC);
	profile_test_set_crc(raw, 128);
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_RCD);

	spd.tck_min_ps = 833;
	raw[131] = 0x19;
	raw[135] = 0;
	profile_test_set_crc(raw, 128);
	plan.ratio = 0x55;
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_RCD_REV_ZERO);
	assert_int_equal(plan.ratio, 0x55);
	raw[135] = 0x11;
	profile_test_set_crc(raw, 128);
	assert_int_equal(hswep_ddr4_2400_calculate(&dimm, raw, &spd, 0x306f2, 0x20000283,
						0, 0x0c20, &plan), HSWEP_DDR4_DRAFT_RCD);
	assert_int_equal(plan.ratio, 0x55);
}

static unsigned int ddr_menu_inspections;
static enum hswep_ddr_menu_action ddr_menu_last_action;
static bool ddr_menu_detail;

static bool inspect_ddr_menu(enum hswep_ddr_menu_action action, bool detail)
{
	ddr_menu_inspections++;
	ddr_menu_last_action = action;
	ddr_menu_detail = detail;
	return true;
}

static void test_ddr_menu_actions(void **unused)
{
	bool detail = false;
	ddr_menu_inspections = 0;
	assert_false(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_PCU, false, &detail, inspect_ddr_menu));
	assert_false(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_IMC, true, &detail, NULL));
	assert_false(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_TRACE_ON, false, &detail,
					     inspect_ddr_menu));
	assert_false(hswep_ddr_menu_dispatch((enum hswep_ddr_menu_action)99, true, &detail,
					    inspect_ddr_menu));
	assert_int_equal(ddr_menu_inspections, 0);
	assert_false(detail);

	assert_true(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_TRACE_ON, true, &detail,
					    inspect_ddr_menu));
	assert_true(detail);
	assert_int_equal(ddr_menu_inspections, 0);
	assert_true(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_PCU, true, &detail, inspect_ddr_menu));
	assert_int_equal(ddr_menu_last_action, HSWEP_DDR_MENU_PCU);
	assert_true(ddr_menu_detail);
	assert_true(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_IMC, true, &detail, inspect_ddr_menu));
	assert_int_equal(ddr_menu_last_action, HSWEP_DDR_MENU_IMC);
	assert_true(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_TRACE_OFF, true, &detail,
					    inspect_ddr_menu));
	assert_int_equal(ddr_menu_inspections, 2);
	assert_true(hswep_ddr_menu_dispatch(HSWEP_DDR_MENU_PLAN, true, &detail, inspect_ddr_menu));
	assert_int_equal(ddr_menu_last_action, HSWEP_DDR_MENU_PLAN);
	assert_false(ddr_menu_detail);
	assert_int_equal(ddr_menu_inspections, 3);
}

static void test_ddr_menu_pcu_readback(void **unused)
{
	struct hswep_ddr_menu_pcu fields = { .ratio = 16, .reference = 0 };
	assert_false(hswep_ddr_menu_decode_pcu(UINT32_MAX, &fields));
	assert_false(hswep_ddr_menu_decode_pcu(0x10, NULL));
	assert_int_equal(fields.ratio, 16);
	assert_int_equal(fields.reference, 0);
	assert_true(hswep_ddr_menu_decode_pcu(0x80000112, &fields));
	assert_int_equal(fields.ratio, 18);
	assert_int_equal(fields.reference, 1);
	assert_true(hswep_ddr_menu_decode_pcu(0x80000012, &fields));
	assert_int_equal(fields.ratio, 18);
	assert_int_equal(fields.reference, 0);
}

struct draft_fixture {
	uint8_t raw[SPD_SIZE_MAX_DDR4];
	struct dimm_attr_ddr4_st dimm;
	struct ddr4_spd_timings timing;
};

static struct hswep_ddr4_draft_module decode_draft_fixture(struct draft_fixture *fixture,
							  const uint8_t *raw)
{
	memcpy(fixture->raw, raw, sizeof(fixture->raw));
	assert_int_equal(spd_decode_ddr4(&fixture->dimm, fixture->raw), SPD_STATUS_OK);
	assert_int_equal(spd_decode_ddr4_timings(&fixture->timing, fixture->raw), SPD_STATUS_OK);
	return (struct hswep_ddr4_draft_module) { &fixture->dimm, fixture->raw, &fixture->timing };
}

/* Samsung M378A5143TB2-CTD, base and module-specific SPD blocks. */
static const uint8_t samsung_ctd[SPD_SIZE_MAX_DDR4] = {
	0x23, 0x11, 0x0c, 0x02, 0x84, 0x19, 0x00, 0x08,
	0x00, 0x00, 0x00, 0x03, 0x01, 0x03, 0x00, 0x00,
	0x00, 0x00, 0x06, 0x0d, 0xf8, 0x3f, 0x00, 0x00,
	0x6e, 0x6e, 0x6e, 0x11, 0x00, 0x6e, 0x20, 0x08,
	0x00, 0x05, 0x70, 0x03, 0x00, 0xa8, 0x18, 0x28,
	0x28, 0x00, 0x78, 0x00, 0x14, 0x3c, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x16, 0x36, 0x16, 0x36,
	0x16, 0x36, 0x16, 0x36, 0x00, 0x00, 0x16, 0x36,
	0x16, 0x36, 0x16, 0x36, 0x16, 0x36, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x9c, 0x00,
	0x00, 0x00, 0x00, 0x00, 0xe7, 0x00, 0xda, 0xe1,
	0x11, 0x11, 0x40, [254] = 0xc3, 0xb9,
};

static void test_udimm_oc(void **unused)
{
	struct draft_fixture f;
	decode_draft_fixture(&f, samsung_ctd);
	const uint32_t unlocked = 8u << 26;
	struct hswep_imc_geometry plan = { .channel_mask = 8 };
	assert_true(hswep_plan_dimm_geometry(&f.dimm, &plan.slot[3][0]));
	struct ddr4_cycle_minima timings = { .tck_ps = 938 };
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, 3u << 26, 0, 0xc1e, 2666, &timings));
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 8, 0xc1e, 2666, &timings));
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 1u << 19, 0xc1e, 2666, &timings));
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0x60b, 2666, &timings));
	plan.ecc = true;
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e, 2666, &timings));
	plan.ecc = false;
	plan.slot[3][0].rank_mask = 3;
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e, 2666, &timings));
	plan.slot[3][0].rank_mask = 1;
	assert_int_equal(timings.tck_ps, 938);

	const struct hswep_ddr4_policy policy = {
		.rtt_nom = DDR4_MR1_RTT_NOM_RZQ_4, .drive = DDR4_MR1_ODIMP_RZQ_7,
		.rtt_wr = DDR4_MR2_RTT_WR_OFF, .rtt_park = DDR4_MR5_RTT_PARK_RZQ_4,
		.vref = 23,
	};
	const struct hswep_imc_config cfg = { .global = config };
	volatile void *csr[HSWEP_CHANNELS] = { [3] = seq_csr[3] };
	static const struct {
		unsigned int limit, mts, cas, cwl, mr2, mr6, interval, tc20c, exit_delay;
	} cases[] = {
		{ 0xc0d, 2400, 17, 16, 0x2000e8, 0x600817, 600, 0xfd, 13 },
		{ 0xc1e, 2666, 19, 14, 0x2000e0, 0x600c17, 667, 0xff, 14 },
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		uint32_t mr[7];
		unsigned int mts = hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0,
							cases[i].limit, 2666, &timings);
		assert_int_equal(mts, cases[i].mts);
		assert_int_equal(timings.cas, cases[i].cas);
		assert_true(hswep_plan_mrs(&timings, mts, &policy, mr));
		assert_int_equal(mr[2], cases[i].mr2);
		assert_int_equal(mr[6], cases[i].mr6);
		init_config();
		config[0x7c / 4] = 0x4000;
		config[0xb4 / 4] = 0x20;
		memset(seq_csr[3], 0, sizeof(seq_csr[3]));
		seq_csr[3][0] = 0x2fb58086;
		seq_csr[3][0x224 / 4] = 0x1234ffff;
		plan.slot[3][0].rcd.valid = true;
		assert_false(hswep_program_timings(&cfg, csr, &plan, &timings, mts));
		plan.slot[3][0].rcd.valid = false;
		assert_true(hswep_program_timings(&cfg, csr, &plan, &timings, mts));
		assert_int_equal((seq_csr[3][0x200 / 4] >> 14) & 31, cases[i].cwl);
		assert_int_equal(seq_csr[3][0x1dc / 4], cases[i].interval);
		assert_int_equal(seq_csr[3][0x20c / 4], cases[i].tc20c);
		assert_int_equal(seq_csr[3][0x224 / 4], 0x1234fc03);
		assert_int_equal(seq_csr[3][0x238 / 4], 0xc1903f);
		assert_int_equal(seq_csr[3][0x240 / 4], (cases[i].exit_delay << 8) | 0x60);
	}
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e, 0, &timings));
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e, 2133, &timings));
	assert_int_equal(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e,
					      2400, &timings), 2400);
	f.timing.tck_min_ps = 800;
	assert_int_equal(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e,
					      2666, &timings), 2400);
	f.timing.tck_min_ps = 938;
	assert_false(hswep_select_udimm_oc(&plan, &f.timing, unlocked, 0, 0xc1e, 2666, &timings));
}

static void test_udimm_oc_fallback(void **unused)
{
	struct draft_fixture f;
	struct hswep_ddr4_draft_module module = decode_draft_fixture(&f, samsung_ctd);
	const struct hswep_ddr4_draft_limits limits = {
		.ceiling_mts = 2666, .max_cl = 24, .rank_mask = 2, .device_width_mask = 2,
	};
	struct hswep_ddr4_draft draft;
	struct hswep_imc_geometry geometry = { .channel_mask = 8 };
	struct ddr4_cycle_minima live;
	assert_true(hswep_plan_dimm_geometry(&f.dimm, &geometry.slot[3][0]));

	/* tRRD_L needs eight cycles at 2666, beyond the IMC's three-bit field. */
	f.timing.minimum_ps[DDR4_TRRD_L] = 5750;
	assert_int_equal(hswep_select_udimm_oc(&geometry, &f.timing, 8u << 26, 0,
					      0xc1e, 2666, &live), 2400);
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, &module, 1, &draft),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(draft.mts, 2400);
	assert_int_equal(draft.timings.minimum[DDR4_TRRD_L], 7);
	assert_int_equal(draft.timings.cas, live.cas);

	/* The remaining bin needs CL >= CWL even when SPD allows a lower CL. */
	f.timing.minimum_ps[DDR4_TAA] = 11000;
	f.timing.cas_supported = (1ull << 14) | (1ull << 16);
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, &module, 1, &draft),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(draft.timings.cas, 16);
}

static void test_ddr4_udimm_draft(void **unused)
{
	struct draft_fixture f[2];
	struct hswep_ddr4_draft_module modules[] = {
		decode_draft_fixture(&f[0], samsung_ctd),
		decode_draft_fixture(&f[1], mta36asf2g72pz_2g6f1),
	};
	struct hswep_ddr4_draft_limits limits = {
		.ceiling_mts = 2666, .max_cl = 24, .rank_mask = 2, .device_width_mask = 2,
	};
	struct hswep_ddr4_draft plan;
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.mts, 2666);
	assert_int_equal(plan.ratio, 20);
	assert_int_equal(plan.reference, 0);
	assert_int_equal(plan.uncore_min, 14);
	assert_int_equal(plan.stock_cwl, 14);
	assert_int_equal(plan.stock_mr2_cwl, 0x20);
	assert_int_equal(plan.timings.tck_ps, 750);
	assert_int_equal(plan.timings.cas, 19);
	assert_int_equal(plan.timings.minimum[DDR4_TRCD], 19);
	assert_int_equal(plan.timings.minimum[DDR4_TRP], 19);
	assert_int_equal(plan.timings.minimum[DDR4_TRAS], 43);
	assert_int_equal(plan.timings.minimum[DDR4_TRFC1], 347);
	assert_int_equal(plan.rcven_rt, 83);
	assert_int_equal(plan.rcven_io, 6);
	assert_int_equal(plan.rcd_policy_required | plan.rcd_coarse |
			 plan.rcd_fine | plan.rcd_adder, 0);

	limits.ceiling_mts = 2400;
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.uncore_min, 12);
	assert_int_equal(plan.mts, 2400);
	assert_int_equal(plan.timings.cas, 17);
	limits.rank_mask |= 4;
	limits.device_width_mask |= 1;
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 2, &plan),
			 HSWEP_DDR4_DRAFT_DIMM);
	f[0].raw[130] ^= 1;
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_SPD_CRC);
}

static void test_ddr4_common_draft(void **unused)
{
	struct draft_fixture f[3];
	struct hswep_ddr4_draft_module modules[] = {
		decode_draft_fixture(&f[0], mta36asf2g72pz_2g6f1),
		decode_draft_fixture(&f[1], m393a4k40bb1_crc40),
		decode_draft_fixture(&f[2], mta36asf2g72pz_2g3a3),
	};
	struct hswep_ddr4_draft_limits limits = {
		.ceiling_mts = 2666, .max_cl = 24, .rank_mask = 1u << 2, .device_width_mask = 1,
	};
	struct hswep_ddr4_draft plan;
	assert_int_equal(f[0].dimm.size_mb, 16384);
	assert_int_equal(f[1].dimm.size_mb, 32768);
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.mts, 2666);
	assert_int_equal(plan.ratio, 20);
	assert_int_equal(plan.reference, 0);
	assert_int_equal(plan.timings.tck_ps, 750);
	assert_int_equal(plan.timings.cas, 19);
	assert_int_equal(plan.timing_20c, 0xff);
	assert_int_equal(plan.rcd_adder, 1);
	assert_int_equal(plan.rcd_policy_required, HSWEP_DDR4_RCD_B304_NEEDS_VENDOR_PRE);

	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 3, &plan),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.mts, 2400);
	assert_int_equal(plan.ratio, 18);
	assert_int_equal(plan.timings.tck_ps, 833);
	assert_int_equal(plan.timings.cas, 17);
	assert_int_equal(plan.timing_20c, 0xfd);
	assert_int_equal(plan.stock_cwl, 16);
	assert_int_equal(plan.stock_mr2_cwl, 0x28);
	assert_int_equal(plan.rcd_adder, 0);
	assert_int_equal(plan.rcd_policy_required,
			 HSWEP_DDR4_RCD_B304_NEEDS_VENDOR_PRE | HSWEP_DDR4_RCD_OTHER_NEEDS_POLICY);

	/* Lower controller ceiling applies even with the faster DIMM alone. */
	limits.ceiling_mts = 2400;
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.mts, 2400);
	limits.ceiling_mts = 2133;
	assert_int_equal(hswep_ddr4_calculate_draft(&limits, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_PLATFORM);
	assert_int_equal(plan.mts, 2400);
}

static void test_ddr4_3200_manufacturer_jedec(void **unused)
{
	static const uint8_t *const raw[] = {
		mta36asf4g72pz_3g2j3, mta36asf4g72pz_3g2j1,
		mta36asf4g72pbz_3g2e1, mta18asf2g72pdz_3g2j3,
	};
	const struct {
		unsigned int mts, ratio, tck_ps, cas;
	} bins[] = {
		{ 2133, 16, 938, 15 }, { 2400, 18, 833, 17 }, { 2666, 20, 750, 19 },
		{ 2933, 22, 682, 21 }, { 3200, 24, 625, 22 },
	};

	for (size_t i = 0; i < ARRAY_SIZE(raw); i++) {
		struct draft_fixture f;
		decode_draft_fixture(&f, raw[i]);
		assert_int_equal(ddr_crc16(f.raw, 126), f.raw[126] | (f.raw[127] << 8));
		assert_int_equal(ddr_crc16(f.raw + 128, 126), f.raw[254] | (f.raw[255] << 8));
		assert_int_equal(f.timing.tck_min_ps, 625);
		assert_int_equal(f.dimm.ranks, 2);
		assert_int_equal(f.dimm.sdram_width, i == ARRAY_SIZE(raw) - 1 ? 1 : 0);
		for (size_t j = 0; j < ARRAY_SIZE(bins); j++) {
			struct hswep_ddr4_jedec_timing timing;
			assert_true(hswep_ddr4_jedec_timing(&f.timing, bins[j].mts, 24, &timing));
			assert_int_equal(timing.mts, bins[j].mts);
			assert_int_equal(timing.ratio_133, bins[j].ratio);
			assert_int_equal(timing.timings.tck_ps, bins[j].tck_ps);
			assert_int_equal(timing.timings.cas, bins[j].cas);
		}
	}
}

static void test_ddr4_jedec_policy_not_hardware_rate(void **unused)
{
	struct draft_fixture f[2];
	const struct hswep_ddr4_draft_module a = decode_draft_fixture(&f[0], mta36asf4g72pz_3g2j3);
	const struct hswep_ddr4_draft_module b = decode_draft_fixture(&f[1], mta36asf2g72pz_2g6f1);
	struct ddr4_spd_timings common = *a.timings;
	struct hswep_ddr4_jedec_timing timing = { .mts = 2133 };

	assert_true(ddr4_merge_timings(&common, b.timings));
	assert_false(hswep_ddr4_jedec_timing(&common, 3200, 24, &timing));
	assert_false(hswep_ddr4_jedec_timing(&common, 2933, 24, &timing));
	assert_false(hswep_ddr4_jedec_timing(a.timings, 3200, 21, &timing));
	assert_false(hswep_ddr4_jedec_timing(a.timings, 2800, 24, &timing));
	assert_false(hswep_ddr4_jedec_timing(a.timings, 3000, 24, &timing));
	assert_false(hswep_ddr4_jedec_timing(a.timings, 3066, 24, &timing));
	assert_int_equal(timing.mts, 2133);
	assert_true(hswep_ddr4_jedec_timing(&common, 2666, 24, &timing));
	assert_int_equal(timing.timings.cas, 19);
}

static const uint32_t dry_evidence_2400 = HSWEP_DDR4_PROOF_PLATFORM |
	HSWEP_DDR4_PROOF_TOPOLOGY | HSWEP_DDR4_PROOF_PCU_TRANSITION |
	HSWEP_DDR4_PROOF_TIMING_AND_MRS | HSWEP_DDR4_PROOF_DDRIO_TABLES |
	HSWEP_DDR4_PROOF_RCD_SEQUENCE | HSWEP_DDR4_PROOF_TRAINING_PROFILE |
	HSWEP_DDR4_PROOF_COLD_RECOVERY;

static void test_ddr4_application_order(void **unused)
{
	static const enum hswep_ddr4_apply_phase order[] = {
		HSWEP_DDR4_PHASE_CHECK_WINDOWS_AND_TOPOLOGY,
		HSWEP_DDR4_PHASE_PREPARE_TIMING_IMAGES,
		HSWEP_DDR4_PHASE_ARM_SINGLE_RESTART_RECOVERY,
		HSWEP_DDR4_PHASE_PROGRAM_IMC_GEOMETRY,
		HSWEP_DDR4_PHASE_PCU_MATCH_OR_REQUEST_AND_RESET,
		HSWEP_DDR4_PHASE_REVALIDATE_CLOCK_AND_POPULATION,
		HSWEP_DDR4_PHASE_PROGRAM_IMC_TIMINGS,
		HSWEP_DDR4_PHASE_CHECK_UNCORE_CLOCK_FLOOR,
		HSWEP_DDR4_PHASE_DDRIO_CLOCK_RCOMP_AND_PHASES,
		HSWEP_DDR4_PHASE_IMC_RANK_WIDTH_AND_IOSAV,
		HSWEP_DDR4_PHASE_DIMM_RESET_WITH_CKE_LOW,
		HSWEP_DDR4_PHASE_RCD_BEFORE_CKE,
		HSWEP_DDR4_PHASE_CKE,
		HSWEP_DDR4_PHASE_DRAM_MRS_AND_ZQ,
		HSWEP_DDR4_PHASE_RX_CALIBRATION_AND_POST_PHY,
		HSWEP_DDR4_PHASE_RCVEN_START,
	};
	struct hswep_ddr4_apply_plan out;

	assert_int_equal(hswep_ddr4_build_dry_plan(2400, SPD_DDR4_DIMM_TYPE_RDIMM,
					       dry_evidence_2400, &out),
			 HSWEP_DDR4_APPLY_DRY_ONLY);
	assert_int_equal(out.missing, 0);
	assert_int_equal(out.step_count, ARRAY_SIZE(order));
	assert_int_equal(out.first_mutation, 3);
	assert_memory_equal(out.steps, order, sizeof(order));

	assert_int_equal(hswep_ddr4_build_dry_plan(2666, SPD_DDR4_DIMM_TYPE_UDIMM,
					       dry_evidence_2400 & ~HSWEP_DDR4_PROOF_RCD_SEQUENCE, &out),
			 HSWEP_DDR4_APPLY_DRY_ONLY);
	assert_int_equal(out.step_count, ARRAY_SIZE(order) - 1);
	for (size_t i = 0; i < out.step_count; i++)
		assert_int_not_equal(out.steps[i], HSWEP_DDR4_PHASE_RCD_BEFORE_CKE);
}

static void test_ddr4_application_missing_preconditions(void **unused)
{
	struct hswep_ddr4_apply_plan out;
	for (uint32_t flag = 1; flag <= HSWEP_DDR4_PROOF_COLD_RECOVERY; flag <<= 1) {
		assert_int_equal(hswep_ddr4_build_dry_plan(2400, SPD_DDR4_DIMM_TYPE_RDIMM,
					       dry_evidence_2400, &out),
				 HSWEP_DDR4_APPLY_DRY_ONLY);
		assert_int_equal(hswep_ddr4_build_dry_plan(2400, SPD_DDR4_DIMM_TYPE_RDIMM,
					       dry_evidence_2400 & ~flag, &out),
				 HSWEP_DDR4_APPLY_INCOMPLETE);
		assert_int_equal(out.missing, flag);
		assert_int_equal(out.step_count, 0);
	}
	assert_int_equal(hswep_ddr4_build_dry_plan(2666, SPD_DDR4_DIMM_TYPE_RDIMM,
					       dry_evidence_2400, &out),
			 HSWEP_DDR4_APPLY_INCOMPLETE);
	assert_int_equal(out.missing, HSWEP_DDR4_PROOF_RCD_CA_LATENCY);
	assert_int_equal(out.step_count, 0);
	assert_int_equal(hswep_ddr4_build_dry_plan(2666, SPD_DDR4_DIMM_TYPE_RDIMM,
					       UINT32_MAX, &out),
			 HSWEP_DDR4_APPLY_DRY_ONLY);
	assert_int_equal(hswep_ddr4_build_dry_plan(2933, SPD_DDR4_DIMM_TYPE_RDIMM,
					       UINT32_MAX, &out),
			 HSWEP_DDR4_APPLY_INCOMPLETE);
	assert_int_equal(out.missing, HSWEP_DDR4_MISSING_STOCK_RATE_PROFILE);
	assert_int_equal(out.step_count, 0);
	assert_int_equal(hswep_ddr4_build_dry_plan(3200, SPD_DDR4_DIMM_TYPE_RDIMM,
					       UINT32_MAX, &out),
			 HSWEP_DDR4_APPLY_INCOMPLETE);
	assert_int_equal(out.missing, HSWEP_DDR4_MISSING_STOCK_RATE_PROFILE);
	assert_int_equal(out.step_count, 0);
	const unsigned int stock_only[] = { 2800, 3000 };
	for (size_t i = 0; i < ARRAY_SIZE(stock_only); i++) {
		assert_int_equal(hswep_ddr4_build_dry_plan(stock_only[i], SPD_DDR4_DIMM_TYPE_RDIMM,
					       UINT32_MAX, &out),
				 HSWEP_DDR4_APPLY_INCOMPLETE);
		assert_int_equal(out.missing, HSWEP_DDR4_MISSING_STOCK_RATE_PROFILE |
				 HSWEP_DDR4_NON_JEDEC_STOCK_CANDIDATE);
		assert_int_equal(out.step_count, 0);
	}
	assert_int_equal(hswep_ddr4_build_dry_plan(2133, SPD_DDR4_DIMM_TYPE_RDIMM,
					       UINT32_MAX, &out),
			 HSWEP_DDR4_APPLY_INVALID);
	assert_int_equal(out.step_count, 0);
}

static void test_ddr4_draft_rejections(void **unused)
{
	const struct hswep_ddr4_draft_limits two_rank = {
		.ceiling_mts = 2666, .max_cl = 24, .rank_mask = 1u << 2, .device_width_mask = 1,
	};
	struct draft_fixture f[2];
	struct hswep_ddr4_draft_module modules[] = {
		decode_draft_fixture(&f[0], mta36asf2g72pz_2g3b1),
		decode_draft_fixture(&f[1], m393a2k40bb1_crc40),
	};
	struct hswep_ddr4_draft plan = { .mts = 2133 };
	assert_int_equal(hswep_ddr4_calculate_draft(&two_rank, modules, 2, &plan),
			 HSWEP_DDR4_DRAFT_DIMM);
	assert_int_equal(plan.mts, 2133);
	struct hswep_ddr4_draft_limits generic = two_rank;
	generic.rank_mask |= 1u << 1;
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 2, &plan),
			 HSWEP_DDR4_DRAFT_ONLY);
	assert_int_equal(plan.mts, 2400);
	assert_int_equal(f[1].dimm.ranks, 1);
	/* An artificial disjoint mask must not select either DIMM's CAS. */
	const uint64_t cas0 = f[0].timing.cas_supported;
	const uint64_t cas1 = f[1].timing.cas_supported;
	f[0].timing.cas_supported = 1ull << 17;
	f[1].timing.cas_supported = 1ull << 18;
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 2, &plan),
			 HSWEP_DDR4_DRAFT_TIMING);
	assert_int_equal(plan.mts, 2400);
	f[0].timing.cas_supported = cas0;
	f[1].timing.cas_supported = cas1;

	f[0].raw[135] = 0;
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_SPD_CRC);
	profile_test_set_crc(f[0].raw, 128);
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_RCD_REV_ZERO);
	f[0].raw[135] = 0xff;
	profile_test_set_crc(f[0].raw, 128);
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_RCD);
	assert_int_equal(plan.mts, 2400);

	modules[0] = decode_draft_fixture(&f[0], mta36asf2g72pz_2g3b1);
	f[0].timing.tck_min_ps = 938;
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_TIMING);
	modules[0] = decode_draft_fixture(&f[0], mta36asf2g72pz_2g3b1);
	generic.max_cl = 14;
	assert_int_equal(hswep_ddr4_calculate_draft(&generic, modules, 1, &plan),
			 HSWEP_DDR4_DRAFT_TIMING);
	assert_int_equal(plan.mts, 2400);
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
	assert_int_equal(hswep_request_mem_clock(pcu, config, 3200, 3200),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x80000000);
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2933, 2933),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x80000000);
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2666, 2400),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x80000000);
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2400, 2133),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 0x80000000);
	for (unsigned int i = 0; i < 2; i++) {
		const unsigned int rate = i ? 2666 : 2400;
		assert_int_equal(hswep_request_mem_clock(pcu, config, rate, rate),
				 HSWEP_CLOCK_RESET_REQUIRED);
		assert_int_equal(pcu[0x98 / 4], i ? 0x80000014 : 0x80000012);
		assert_int_equal(hswep_request_mem_clock(pcu, config, rate, rate),
				 HSWEP_CLOCK_MATCH);
	}
	pcu[0x98 / 4] = 0x80000000;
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
	for (unsigned int ratio = 18; ratio <= 24; ratio += 2) {
		pcu[0x98 / 4] = 0x80000000 | ratio;
		assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
				 HSWEP_CLOCK_RESET_REQUIRED);
		assert_int_equal(pcu[0x98 / 4], 0x80000010);
	}
	pcu[0x98 / 4] = 26;
	assert_int_equal(hswep_request_mem_clock(pcu, config, 2133, 2133),
			 HSWEP_CLOCK_UNAVAILABLE);
	assert_int_equal(pcu[0x98 / 4], 26);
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
		{ 2400, 18, 12 }, { 2666, 20, 14 },
	};

	init_config();
	config[0xb4 / 4] = 0x1e20;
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
				cases[i].mts, 0x0e1e, &target));
		assert_int_equal(target, 0x0e1e);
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
	csr_regs[1][0x23c / 4] = 0x12c00008;
	csr_regs[3][0x23c / 4] = 0xa0000005;
	csr_regs[3][0x240 / 4] = 0x8000052a;
	csr_regs[3][0x244 / 4] = 0x1234;
	struct hswep_imc_geometry plan = { .channel_mask = 0xa, .ecc = true };
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		plan.slot[ch][0].rank_mask = 3;
		plan.slot[ch][0].rcd.valid = true;
		plan.slot[ch][0].mtr = ch == 1 ? 0x105050 : 0x105074;
	}
	assert_false(hswep_program_timings(&cfg, csr, &plan, &timings, 2133));
	assert_int_equal(csr_regs[1][0x200 / 4], preserved);
	csr_regs[3][0] = 0x2fb58086;
	assert_true(hswep_program_timings(&cfg, csr, &plan, &timings, 2133));
	const bool experimental = CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4);
	assert_int_equal(csr_regs[1][0x224 / 4], experimental ? 119 : 0);
	assert_int_equal(csr_regs[3][0x224 / 4], experimental ? 124 : 0);
	assert_int_equal(csr_regs[1][0x200 / 4], preserved | expected);
	assert_int_equal(csr_regs[3][0x200 / 4], preserved | expected);
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		assert_int_equal(csr_regs[ch][0x204 / 4], secondary | 0xc0800600);
		assert_int_equal(csr_regs[ch][0x208 / 4], 0x100b63);
		assert_int_equal(csr_regs[ch][0x290 / 4], 0x21ab);
		assert_int_equal(csr_regs[ch][0x294 / 4], 0x2b);
		assert_int_equal(csr_regs[ch][0x298 / 4], 0x218c6);
		assert_int_equal(csr_regs[ch][0x218 / 4], 0xc200b300);
		assert_int_equal(csr_regs[ch][0x220 / 4], 0x8080);
		assert_int_equal(csr_regs[ch][0x20c / 4], 0xfa);
		assert_int_equal(csr_regs[ch][0x700 / 4], 0x80000);
		assert_int_equal(csr_regs[ch][0x2a0 / 4], bg);
		assert_int_equal(csr_regs[ch][0x214 / 4], refresh);
	}
	assert_int_equal(csr_regs[1][0x23c / 4], 0x000b0008);
	assert_int_equal(csr_regs[1][0x240 / 4], experimental ? 0x1f40 : 0x1f60);
	assert_int_equal(csr_regs[1][0x244 / 4], 8);
	assert_int_equal(csr_regs[3][0x23c / 4], 0xa00b0005);
	assert_int_equal(csr_regs[3][0x240 / 4], experimental ? 0x80001f4a : 0x80001f6a);
	assert_int_equal(csr_regs[3][0x244 / 4], 0x1235);
	assert_int_equal(config[0xb4 / 4], 0x1e20);
	assert_int_equal(csr_regs[1][0x1d4 / 4], 0x02000003);
	assert_int_equal(csr_regs[3][0x1d4 / 4], 0x02000003);
	config[0xb4 / 4] = 0x20;
	plan.channel_mask = 8;
	plan.slot[3][0].rcd.valid = false;
	plan.slot[3][0].mtr = 0x1050a8;
	csr_regs[3][0x224 / 4] = 0x80000042;
	assert_true(hswep_program_timings(&cfg, csr, &plan, &timings, 2133));
	assert_int_equal(csr_regs[3][0x1d4 / 4], 0x02000003);
	assert_int_equal(csr_regs[3][0x224 / 4], experimental ? 0x80000059 : 0x80000042);
	config[0xb4 / 4] = 0x20;
	plan.slot[3][0].rank_mask = 1;
	assert_true(hswep_program_timings(&cfg, csr, &plan, &timings, 2133));
	assert_int_equal(csr_regs[3][0x224 / 4], 0x80000003);
	assert_int_equal(csr_regs[1][0x1d4 / 4], 0x02000003);
	assert_int_equal(csr_regs[3][0x1d4 / 4], 0x02000001);
	assert_int_equal(csr_regs[1][0x240 / 4], experimental ? 0x1f40 : 0x1f60);
	assert_int_equal(csr_regs[3][0x240 / 4], experimental ? 0x80000b4a : 0x80000b6a);
	assert_int_equal(csr_regs[0][0x200 / 4], 0);
	assert_int_equal(csr_regs[2][0x200 / 4], 0);
	assert_int_equal(config[0xb4 / 4], 0x1e20);
}

static void test_ddrio_common_init(void **unused)
{
	static uint32_t pair_regs[2][1024] __aligned(4096);
	volatile void *pair[] = { pair_regs[0], pair_regs[1] };
	static const struct { unsigned int mts; uint32_t ctl; bool rdimm, ecc; } cases[] = {
		{ 1333, 0x08006ada, false }, { 1600, 0x080062b8, true },
		{ 1866, 0x08005e97, false }, { 2133, 0x08005a96, true },
		{ 2133, 0x08005a96, false, true },
		{ 2400, 0x88005675, false }, { 2666, 0x88005675, false },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(cases); i++) {
		init_config();
		config[0x7c / 4] = 0x4400 | ((cases[i].rdimm || cases[i].ecc) << 2);
		config[0xb4 / 4] = 0x1e04;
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
		assert_false(hswep_ddrio_common_init(config, pair, cases[i].mts, cases[i].rdimm));
		assert_int_equal(pair_regs[0][0x118 / 4], 0);
		assert_int_equal(pair_regs[0][0x124 / 4], 0);
		assert_int_equal(pair_regs[0][0x130 / 4], 0xe0000000);
		pair_regs[1][0x138 / 4] = 0;
		if (cases[i].mts > 2133)
			pair_regs[0][0x11c / 4] = 0x80000000;
		assert_false(hswep_ddrio_common_init(config, pair, 2933, false));
		assert_int_equal(pair_regs[0][0x118 / 4], 0);
		assert_true(hswep_ddrio_common_init(config, pair, cases[i].mts, cases[i].rdimm));
		for (unsigned int p = 0; p < 2; p++) {
			assert_int_equal(pair_regs[p][0x114 / 4], 0x02000000);
			assert_int_equal(pair_regs[p][0x118 / 4], 0x4c816007);
			assert_int_equal(pair_regs[p][0x11c / 4], cases[i].ctl);
			assert_int_equal(pair_regs[p][0x120 / 4], 0x0205883f);
			assert_int_equal(pair_regs[p][0x124 / 4], 0x04000820);
			assert_int_equal(pair_regs[p][0x128 / 4], cases[i].rdimm ? 0x11800 : 0x11b00);
			assert_int_equal(pair_regs[p][0x12c / 4], 0x0057001e);
			assert_int_equal(pair_regs[p][0x138 / 4], 0x064083f8);
			assert_int_equal(pair_regs[p][0x130 / 4], 0x02302040);
			assert_int_equal(pair_regs[p][0x134 / 4], 0x400e4700);
			assert_int_equal(pair_regs[p][0x13c / 4], p ? 0x3fff84f0 : 0x3fffc4f0);
			assert_int_equal(pair_regs[p][0x140 / 4], cases[i].rdimm ? 0x240b101f : 0x240b1031);
		}
		assert_int_equal(config[0xb4 / 4], 0x1e04);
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
	assert_false(hswep_start_ddrio_clock(config, false));
	config[0xb4 / 4] = 0x1e20;
	assert_true(hswep_start_ddrio_clock(config, false));
	assert_int_equal(config[0x7c / 4], 0x4400);
	assert_int_equal(config[0xb4 / 4], 0x1e04);
	assert_int_equal(config[0xc0 / 4], 0xc00);
	assert_false(hswep_start_ddrio_clock(config, false));
	assert_true(hswep_prepare_ddrio(config));
	assert_int_equal(config[0xb4 / 4], 0x1e04);
	assert_int_equal(config[0xc0 / 4], 0x10ed0);
	assert_int_equal(rcomp_polls, 2);
	assert_false(hswep_prepare_ddrio(config));

	config[0x7c / 4] = 0x4000;
	config[0xb4 / 4] = 0x1e20;
	config[0xc0 / 4] = 0x200c00;
	assert_false(hswep_start_ddrio_clock(config, false));
	assert_int_equal(config[0xb4 / 4], 0x1e20);
	assert_int_equal(config[0xc0 / 4], 0x200c00);
	assert_int_equal(config[0x7c / 4], 0x4000);

	config[0xc0 / 4] = 0xc00;
	assert_true(hswep_start_ddrio_clock(config, false));
	rcomp_polls = 0;
	rcomp_stalled = true;
	assert_false(hswep_prepare_ddrio(config));
	assert_int_equal(rcomp_polls, 200000);
	assert_int_equal(config[0xb4 / 4], 0x1e04);
	assert_int_equal(config[0xc0 / 4], 0x80000ed0);
	rcomp_stalled = false;
}

static void test_ddrio_channel_stage(void **unused)
{
	init_config();
	config[0x7c / 4] = 0x4000;
	config[0xb4 / 4] = 0x1e20;
	config[0xc0 / 4] = 0xc00;
	memset(seq_csr, 0, sizeof(seq_csr));
	seq_csr[1][0] = 0x2fb18086;
	seq_csr[3][0] = 0x2fb58086;
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	seq_csr[1][0x704 / 4] = 0x100;
	seq_csr[3][0x704 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, false));
	assert_true(hswep_start_ddrio_clock(config, true));
	assert_int_equal(config[0x7c / 4], 0x4404);
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, false));
	assert_int_equal(seq_csr[1][0x704 / 4], 0x100);
	seq_csr[3][0x704 / 4] = 0x200;
	assert_true(hswep_ddrio_channel_stage(config, csr, 0xa, false));
	assert_int_equal(seq_csr[1][0x704 / 4], 0x8921);
	assert_int_equal(seq_csr[3][0x704 / 4], 0x8a21);
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, true));
	config[0xc0 / 4] = 0x10ed0;
	seq_csr[3][0x4a4 / 4] = 0x1234;
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, true));
	config[0xb4 / 4] = 0x1e06;
	assert_false(hswep_ddrio_channel_stage(config, csr, 0xa, true));
	assert_int_equal(seq_csr[3][0x4a4 / 4], 0x1234);
	config[0xb4 / 4] = 0x1e0e;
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
	config[0xb4 / 4] = 0x1e04;
	config[0xc0 / 4] = 0x10ed0;
	memset(seq_ras, 0, sizeof(seq_ras));
	memset(seq_csr, 0, sizeof(seq_csr));
	seq_ras[0] = 0x2f718086;
	seq_csr[1][0] = 0x2fb18086;
	seq_csr[3][0] = 0x2fb58086;
	seq_commands = seq_polls = seq_reset_stage = 0;
	seq_stalled = false;
}

static const struct ddr4_cycle_minima jedec_timings = {
	.tck_ps = 938, .cas = 14,
	.minimum = { [DDR4_TAA] = 14, [DDR4_TRCD] = 14, [DDR4_TRP] = 14,
		     [DDR4_TRAS] = 32, [DDR4_TRC] = 49,
		     [DDR4_TWR] = 18, [DDR4_TFAW] = 26,
		     [DDR4_TRRD_S] = 4, [DDR4_TRRD_L] = 6,
		     [DDR4_TWTR_S] = 3, [DDR4_TWTR_L] = 9,
		     [DDR4_TCCD_L] = 6, [DDR4_TRFC1] = 374 },
};

static void check_udimm(unsigned int width, unsigned int ranks, bool ecc, bool mirror)
{
	struct paged_spd_mock m;
	struct hswep_spd_inventory inv = {
		.scan_complete = true, .timing_constraints_valid = true, .count = 1,
	};
	struct hswep_spd_endpoint *ep = &inv.endpoint[1][4];
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	struct hswep_imc_geometry plan;
	struct hswep_ddr4_policy policy[HSWEP_CHANNELS];
	struct hswep_memory_map map;
	const struct hswep_imc_config cfg = { .global = config };
	volatile void *csr[HSWEP_CHANNELS] = { [3] = seq_csr[3] };

	init_paged_spd(&m);
	m.bytes[4] = width == 16 ? 0x45 : 0x85;
	m.bytes[12] = ((ranks - 1) << 3) | (width == 16 ? 2 : 1);
	m.bytes[13] = ecc ? 11 : 3;
	m.bytes[131] = mirror;
	m.bytes[136] = !mirror;
	for (unsigned int i = 0; i < 256; i += 128) {
		uint16_t crc = ddr_crc16(m.bytes + i, 126);
		m.bytes[i + 126] = crc;
		m.bytes[i + 127] = crc >> 8;
	}
	assert_int_equal(spd_decode_ddr4(&ep->dimm, m.bytes), SPD_STATUS_OK);
	assert_true(ep->dimm.rank1_mapping_valid);
	assert_int_equal(ep->dimm.rank1_mirrored, mirror);
	ep->valid = ep->geometry_valid = true;
	ep->result = HSWEP_SMBUS_OK;
	inv.endpoint[0][4].result = HSWEP_SMBUS_NO_RESPONSE;
	assert_true(mainboard_get_dimm_slots(&inv, slots));
	const bool standard = ranks == 1 && width == 8 && !ecc;
	if ((width == 16 && ecc) || (!standard && !CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4))) {
		assert_false(mainboard_ddr4_policy(slots, 2133, policy));
		return;
	}
	assert_true(mainboard_ddr4_policy(slots, 2133, policy));
	assert_int_equal(policy[3].vref, ranks == 2 ? 21 : (width == 8 && !ecc ? 23 : 16));
	struct dimm_attr_ddr4_st second = ep->dimm;
	slots[1][0] = (struct hswep_dimm_slot) { HSWEP_SLOT_POPULATED, &second };
	second.ranks = 3 - ranks;
	assert_false(mainboard_ddr4_policy(slots, 2133, policy));
	second = ep->dimm;
	second.ecc_extension = !ecc;
	assert_false(mainboard_ddr4_policy(slots, 2133, policy));
	second = ep->dimm;
	second.sdram_width = width == 8 ? 2 : 1;
	assert_false(mainboard_ddr4_policy(slots, 2133, policy));
	slots[1][0] = (struct hswep_dimm_slot) { .state = HSWEP_SLOT_EMPTY };
	assert_true(mainboard_ddr4_policy(slots, 2133, policy));
	assert_true(hswep_plan_imc_geometry(slots, &plan));
	assert_int_equal(plan.total_mib, 65536 * ranks / width);
	assert_int_equal(plan.slot[3][0].mtr,
			 (width == 16 ? 0x104170 : 0x1040f0) | ((ranks - 1) << 12));
	assert_false(plan.slot[3][0].rcd.valid);
	assert_true(hswep_plan_memory_map(&plan, 2048, &map));
	assert_int_equal(map.ecc, ecc);
	assert_int_equal(map.rank_mask[3], ranks == 2 ? 3 : 1);
	for (unsigned int i = 0; i < ARRAY_SIZE(map.target[3]); i++)
		assert_int_equal(map.target[3][i], (i % ranks) << 16);

	uint32_t mrs[HSWEP_CHANNELS][7] = { 0 };
	assert_true(hswep_plan_mrs(&jedec_timings, 2133, &policy[3], mrs[3]));
	init_jedec_fixture();
	config[0x7c / 4] = ecc ? 0x4404 : 0x4400;
	rdimm_commands[3] = 0;
	rdimm_testing = true;
	assert_true(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
	rdimm_testing = false;
	assert_int_equal(rdimm_commands[3], 11 * ranks);
	assert_int_equal(seq_csr[3][0x544 / 4], ranks == 2 ? 0x18003 : 0x8001);
	assert_int_equal(seq_csr[3][0x260 / 4], ranks == 2 ? 0x0102 : 0);
	assert_int_equal(seq_csr[3][0x270 / 4], ranks == 2 ? 0x0201 : 1);
	assert_int_equal(seq_csr[3][0x21c / 4] & 0x81000000,
			 ranks == 2 && mirror ? 0x01000000 : 0);
	assert_int_equal(rdimm_fifo[3][8][0], ranks == 2 ? 0x01000401 : 0x01000101);
	if (ranks == 2) {
		/* No RCWs or side B commands, even on a 72-bit bus. */
		assert_int_equal(rdimm_fifo[3][11][0], mirror ? 0x0900200d : 0x06000815);
		assert_int_equal(rdimm_fifo[3][18][0], mirror ? 0x02000401 : 0x01000401);
		assert_int_equal(rdimm_fifo[3][18][1] & 0x3ff, 0x3fd);
	}
	rdimm_commands[3] = 0;
}

static void test_udimm_organization(void **unused)
{
	struct paged_spd_mock m;
	struct dimm_attr_ddr4_st dimm;
	init_paged_spd(&m);
	m.bytes[12] = 9;
	for (unsigned int i = 0; i < 2; i++) {
		/* A missing or hybrid block cannot imply a straight rank 1. */
		m.bytes[0] = i ? 0x23 : 0x21;
		m.bytes[3] = SPD_DDR4_DIMM_TYPE_UDIMM | (i ? 0x80 : 0);
		uint16_t crc = ddr_crc16(m.bytes, 126);
		m.bytes[126] = crc;
		m.bytes[127] = crc >> 8;
		assert_int_equal(spd_decode_ddr4(&dimm, m.bytes), SPD_STATUS_OK);
		assert_false(dimm.rank1_mapping_valid);
		assert_false(hswep_training_profile_supported(&dimm));
	}

	for (unsigned int width = 8; width <= 16; width *= 2)
		for (unsigned int ranks = 1; ranks <= 2; ranks++)
			for (unsigned int flags = 0; flags < 4; flags++)
				check_udimm(width, ranks, flags & 1, flags & 2);
}

static void test_jedec_sequence(void **unused)
{
	struct hswep_ddr4_policy policy = {
		.rtt_nom = DDR4_MR1_RTT_NOM_RZQ_4, .drive = DDR4_MR1_ODIMP_RZQ_7,
		.rtt_wr = DDR4_MR2_RTT_WR_OFF, .rtt_park = DDR4_MR5_RTT_PARK_RZQ_4,
		.vref = 23,
	};
	/* Exercise the 18-cycle WR encoding independently of the 16-cycle floor. */
	const uint32_t expected_mr[] = {
		0x924, 0x100101, 0x2000d0, 0x300000, 0x400000, 0x500440, 0x600817,
	};
	const uint8_t order[] = { 3, 6, 6, 6, 6, 5, 4, 2, 1, 0 };
	struct hswep_imc_geometry plan = { .channel_mask = 0xa };
	const struct hswep_imc_config cfg = { .global = config };
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	uint32_t mr[7], words[2];

	assert_true(hswep_plan_mrs(&jedec_timings, 2133, &policy, mr));
	assert_memory_equal(mr, expected_mr, sizeof(mr));
	policy.vref = 51;
	assert_false(hswep_plan_mrs(&jedec_timings, 2133, &policy, mr));
	assert_memory_equal(mr, expected_mr, sizeof(mr));
	assert_false(hswep_encode_ddr4_command(8, mr[0], words));
	assert_false(hswep_encode_ddr4_command(0, 0x700000, words));
	for (unsigned int i = 0; i < ARRAY_SIZE(order); i++)
		assert_true(hswep_encode_ddr4_command(0, mr[order[i]] |
			((i == 2 || i == 3) ? 0x80 : 0), seq_expected[i]));
	assert_true(hswep_encode_ddr4_command(0, ddr4_get_zqcal_cmd(DDR4_ZQCAL_LONG),
					     seq_expected[10]));
	assert_int_equal(seq_expected[0][0], 0x03000000);
	/* Independent active-CKE FIFO expectations for the complete
	 * JEDEC sequence: CS#, opcode, CKE-dependent field and parity.
	 */
	assert_int_equal(seq_expected[0][1], 0xbf0083fe);
	assert_int_equal(seq_expected[1][0], 0x06000817);
	assert_int_equal(seq_expected[1][1], 0x3f0083fe);
	for (unsigned int i = 2; i <= 3; i++) {
		assert_int_equal(seq_expected[i][0], 0x06000897);
		assert_int_equal(seq_expected[i][1], 0xbf0083fe);
	}
	assert_memory_equal(seq_expected[4], seq_expected[1], sizeof(seq_expected[1]));
	assert_int_equal(seq_expected[5][0], 0x05000440);
	assert_int_equal(seq_expected[5][1], 0xbf0083fe);
	assert_int_equal(seq_expected[6][0], 0x04000000);
	assert_int_equal(seq_expected[6][1], 0x3f0083fe);
	assert_int_equal(seq_expected[7][0], 0x020000d0);
	assert_int_equal(seq_expected[7][1], 0xbf0083fe);
	assert_int_equal(seq_expected[8][0], 0x01000101);
	assert_int_equal(seq_expected[8][1], 0x3f0083fe);
	assert_int_equal(seq_expected[9][0], 0x00000924);
	assert_int_equal(seq_expected[9][1], 0xbf0083fe);
	assert_int_equal(seq_expected[10][0], 0x400);
	assert_int_equal(seq_expected[10][1], 0x3f00e3fe);

	uint32_t mrs[HSWEP_CHANNELS][7] = { 0 };
	memcpy(mrs[1], mr, sizeof(mr));
	memcpy(mrs[3], mr, sizeof(mr));
	init_jedec_fixture();
	plan.slot[1][0].rank_mask = 1;
	plan.slot[3][0].rank_mask = 3;
	seq_csr[1][0x21c / 4] = seq_csr[3][0x21c / 4] = 0x8030003f;
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
	assert_int_equal(config[0xb4 / 4], 0x1e04);
	assert_int_equal(seq_csr[1][0x21c / 4], 0x8030003f);
	assert_int_equal(seq_csr[1][0x22c / 4], 0);
	plan.slot[3][0].rank_mask = 1;
	seq_csr[3][0x230 / 4] = UINT32_MAX;
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
	assert_int_equal(config[0xb4 / 4], 0x1e04);
	assert_int_equal(seq_csr[1][0x21c / 4], 0x8030003f);
	seq_csr[3][0x230 / 4] = 0;
	seq_csr[1][0x260 / 4] = 0x0102;
	seq_csr[1][0x270 / 4] = 0x0201;
	for (unsigned int reg = 0x260; reg <= 0x270; reg += 0x10) {
		seq_csr[3][reg / 4] = UINT32_MAX;
		assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
		assert_int_equal(config[0xb4 / 4], 0x1e04);
		assert_int_equal(seq_csr[1][0x260 / 4], 0x0102);
		assert_int_equal(seq_csr[1][0x270 / 4], 0x0201);
		seq_csr[3][reg / 4] = 0;
	}
	jedec_testing = true;
	assert_true(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
	jedec_testing = false;
	assert_int_equal(seq_commands, 2 * ARRAY_SIZE(seq_expected));
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		assert_int_equal(seq_csr[ch][0x260 / 4], 0);
		assert_int_equal(seq_csr[ch][0x270 / 4], 1);
		assert_int_equal(seq_csr[ch][0x22c / 4], 0x824);
		assert_int_equal(seq_csr[ch][0x21c / 4], 0x10);
		assert_int_equal(seq_csr[ch][0x230 / 4], 0x440);
	}
	assert_int_equal(config[0xb4 / 4], 0x1e06);
	assert_int_equal(seq_ras[(0x208 + 4) / 4], 0);
	assert_int_equal(seq_ras[(0x208 + 12) / 4], 0);

	init_jedec_fixture();
	seq_stalled = true;
	jedec_testing = true;
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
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
		.ranks = 1, .device_width = 8,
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
	struct hswep_ddrio_feedback_config invalid = ddrio;
	invalid.ranks = 32;
	assert_false(hswep_probe_mpr(&cfg, seq_ras, seq_csr[1], &invalid, 1, 0x00300000));
	assert_int_equal(seq_commands, 0);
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
	assert_int_equal(center, 2);
	assert_int_equal(width, 12);
	memset(pass, 0, sizeof(pass));
	pass[0] = 0xf << 10;
	assert_true(hswep_rcven_window(pass, &center, &width));
	assert_int_equal(center, 12);
	assert_int_equal(width, 4);
	pass[0] = 0x3ff << 10;
	assert_true(hswep_rcven_window(pass, &center, &width));
	assert_int_equal(center, 15);
	assert_int_equal(width, 10);
	pass[0] = 7;
	assert_false(hswep_rcven_window(pass, &center, &width));
}

static void test_mpr_read_window_width(void **unused)
{
	const struct ddr4_rcd rcd = { .valid = true };
	struct hswep_rcven_config training = {
		.global = config, .ras = seq_ras, .channel_mask = 8, .mts = 2133,
		.channel[3] = { .csr = seq_csr[3], .aux = seq_aux,
			.ddrio = { .group = { feedback_regs[0], feedback_regs[1] },
				.rcd = &rcd, .rank1_mirrored = true,
				.ranks = 2, .device_width = 4, .ecc = true } },
	};
	const unsigned int all = 0x3ffff;
	const unsigned int flat[] = { all, 0, 1u << 17, 0, 0, 0 };
	const unsigned int valid[] = { 0, 0, 0x1ffff, all, all, 0 };
	const int offsets[] = { 0, 0, 0, 0, -4, -8 };
	for (unsigned int i = 0; i < ARRAY_SIZE(flat); i++) {
		init_jedec_fixture();
		config[0x7c / 4] = 0x4404;
		config[0xb4 / 4] = 0x1e0e;
		seq_csr[3][0x544 / 4] = 0x18003;
		seq_csr[3][0x554 / 4] = 0xff;
		memset(seq_aux, 0, sizeof(seq_aux));
		seq_aux[0] = 0x2fb78086;
		memset(feedback_regs, 0, sizeof(feedback_regs));
		feedback_regs[0][0] = 0x2fba8086;
		feedback_regs[1][0] = 0x2fbb8086;
		for (unsigned int bit = 0; bit < 18; bit++) {
			unsigned int l = bit / 2, n = bit % 2;
			unsigned int off = (0x200 + (l % 7) * 0x200 + 0x100 * n) / 4;
			feedback_regs[l >= 7][off] = feedback_regs[l >= 7][off + 1] = 72;
		}
		eye_phase = eye_verify_error = rdimm_commands[3] = 0;
		eye_fault = UINT32_MAX;
		eye_flat = flat[i];
		training.read_dqs_offset = eye_offset = offsets[i];
		eye_constant_pass = i == 1;
		eye_asymmetric = eye_testing = rdimm_testing = true;
		struct hswep_mpr_result read;
		const bool complete = valid[i] == all;
		assert_int_equal(hswep_train_read_mpr(&training, 3, 1, 0x300000, &read),
				 complete ? MPR_COMPLETE : MPR_MISSED);
		eye_constant_pass = eye_asymmetric = eye_testing = rdimm_testing = false;
		assert_int_equal(eye_phase, HSWEP_MPR_STEPS + complete);
		assert_int_equal(read.valid, valid[i]);
		assert_int_equal(read.min_width, valid[i] ? 16 : 0);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		assert_int_equal(rdimm_commands[3], 8);
		assert_int_equal(seq_ras[0x214 / 4], 0);
		for (unsigned int bit = 0; bit < 18; bit++) {
			unsigned int l = bit / 2, n = bit % 2;
			unsigned int off = (0x200 + (l % 7) * 0x200 + 0x100 * n) / 4;
			unsigned int center = complete ? (68 + eye_offset + bit) % 72 : 0;
			assert_int_equal(feedback_regs[l >= 7][off], 72);
			assert_int_equal(feedback_regs[l >= 7][off + 1],
					 72 | (center << 10) | (center << 17));
		}
		eye_offset = 0;
	}
}

static void exercise_udimm_write_training(unsigned int mts, uint32_t mr2,
					   unsigned int ranks, unsigned int width)
{
	const struct hswep_rcven_config training = {
		.global = config, .ras = seq_ras, .channel_mask = 8, .mts = mts,
		.channel[3] = { .csr = seq_csr[3], .aux = seq_aux,
			.ddrio = { .group = { feedback_regs[0], feedback_regs[1] },
				.ranks = ranks, .device_width = width, .rank1_mirrored = ranks == 2 } },
	};
	const uint32_t mr[7] = {
		[1] = ranks == 2 ? 0x100401 : 0x100101, [2] = mr2, [5] = 0x500440,
	};
	struct hswep_wl_result wl;
	struct hswep_tx_result tx;

	init_jedec_fixture();
	config[0xb4 / 4] = 0x1e0e;
	udimm_ranks = ranks;
	seq_csr[3][0x544 / 4] = ranks == 2 ? 0x18003 : 0x8001;
	memset(seq_aux, 0, sizeof(seq_aux));
	seq_aux[0] = 0x2fb78086;
	memset(feedback_regs, 0, sizeof(feedback_regs));
	feedback_regs[0][0] = 0x2fba8086;
	feedback_regs[1][0] = 0x2fbb8086;
	feedback_regs[1][0x440 / 4] = UINT32_MAX;
	rdimm_commands[3] = wl_samples = wl_rank = 0;
	wl_feedback = WL_PHASE_EDGES;
	udimm_testing = rdimm_testing = wl_testing = true;
	assert_int_equal(hswep_train_write_level(&training, 3, ranks, mr, &wl), WL_ERROR);
	for (wl_rank = 0; wl_rank < ranks; wl_rank++) {
		wl_samples = 0;
		assert_int_equal(hswep_train_write_level(&training, 3, wl_rank, mr, &wl),
				 WL_COMPLETE);
		assert_int_equal(wl.valid, 0xffff);
		assert_int_equal(wl.min_width, 64);
		for (unsigned int i = 0; i < 16; i++)
			assert_int_equal(wl.delay[i], 64);
	}
	wl_testing = false;
	tx_training = true;
	tx_case = TX_PASS;
	assert_int_equal(hswep_train_write_read(&training, 3, &tx), WL_COMPLETE);
	assert_int_equal(tx.valid[0], 0xffff);
	/* UDIMMs retain the negative trial in both modes. */
	assert_int_equal(tx.samples[0], 45);
	assert_int_equal(tx.samples[1], ranks == 2 ? 45 : 0);
	assert_int_equal(tx.valid[1], ranks == 2 ? 0xffff : 0);
	assert_int_equal(tx.errors[0], 0);
	assert_int_equal((feedback_regs[0][0x240 / 4] >> 9) & 511, 192);
	assert_int_equal((feedback_regs[0][0x340 / 4] >> 9) & 511, 192);
	assert_int_equal(feedback_regs[1][0x440 / 4], UINT32_MAX);
	assert_int_equal(config[0xb4 / 4], 0x1e0e);
	tx_training = false;
	probe_testing = true;
	probe_step = 0;
	probe_alias = false;
	struct hswep_rank_probe probe;
	assert_int_equal(hswep_probe_ranks(&training, 3, false, &probe), WL_COMPLETE);
	assert_int_equal(probe_step, 3 * ranks);
	assert_int_equal(probe.inverse[0], 0xffff);
	assert_int_equal(probe.inverse[1], ranks == 2 ? 0xffff : 0);
	udimm_testing = rdimm_testing = probe_testing = false;
}

static void test_udimm_write_training(void **unused)
{
	for (unsigned int width = 8; width <= 16; width *= 2) {
		exercise_udimm_write_training(2133, 0x2000d0, 1, width);
		exercise_udimm_write_training(2133, 0x2004d0, 2, width);
	}
	exercise_udimm_write_training(2400, 0x2000e8, 1, 8);
	exercise_udimm_write_training(2666, 0x2000e0, 1, 8);
}

static void test_write_read_cycle_selection(void **unused)
{
	const struct ddr4_rcd rcd = { .valid = true };
	const struct hswep_rcven_config training = {
		.global = config, .ras = seq_ras, .channel_mask = 8, .mts = 2133,
		.channel[3] = { .csr = seq_csr[3], .aux = seq_aux,
			.ddrio = { .group = { feedback_regs[0], feedback_regs[1] },
				.rcd = &rcd, .rank1_mirrored = true,
				.ranks = 2, .device_width = 4, .ecc = true } },
	};
	for (tx_case = TX_NO_HITS; tx_case <= TX_PASS; tx_case++) {
		init_jedec_fixture();
		config[0x7c / 4] = 0x4404;
		config[0xb4 / 4] = 0x1e0e;
		seq_csr[3][0x544 / 4] = 0x18003;
		seq_csr[3][0x20c / 4] = 0x1134;
		seq_ras[0x410 / 4] = 0x5678;
		seq_csr[3][0x548 / 4] = 0x1234;
		memset(seq_aux, 0, sizeof(seq_aux));
		seq_aux[0] = 0x2fb78086;
		memset(feedback_regs, 0, sizeof(feedback_regs));
		feedback_regs[0][0] = 0x2fba8086;
		feedback_regs[1][0] = 0x2fbb8086;
		for (unsigned int bit = 0; bit < 18; bit++) {
			unsigned int l = bit / 2;
			unsigned int off = (0x240 + (l % 7) * 0x200 + 0x100 * (bit % 2)) / 4;
			feedback_regs[l >= 7][off] = feedback_regs[l >= 7][off + 1] = 64 << 9;
		}
		tx_training = rdimm_testing = true;
		struct hswep_tx_result result;
		assert_int_equal(hswep_train_write_read(&training, 3, &result),
				 tx_case == TX_PASS ? WL_COMPLETE : WL_MISSED);
		tx_training = rdimm_testing = false;
		assert_int_equal(seq_ras[0x410 / 4], 0x5678);
		assert_int_equal(seq_csr[3][0x548 / 4], 0x1234);
		/* TX_SPREAD has only device 0 outside the negative trial. */
		uint32_t valid = tx_case == TX_NO_HITS ? 0 : 0x3ffff;
		if (tx_case == TX_SPREAD && CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4))
			valid = 1;
		assert_int_equal(result.valid[0], valid);
		assert_int_equal(result.valid[1], tx_case == TX_MISSING ? 0x1ffff : valid);
		assert_int_equal(result.cycle_selected, tx_case == TX_ECC || tx_case == TX_PASS);
		if (result.cycle_selected)
			assert_int_equal(result.cycle, 2);
		assert_int_equal(result.errors[1], tx_case == TX_ECC ? 0x20000 : 0);
		assert_int_equal(seq_csr[3][0x20c / 4], tx_case == TX_PASS ? 0x1234 : 0x1134);
		if (tx_case == TX_PASS)
			assert_int_equal((feedback_regs[0][0x240 / 4] >> 9) & 511, 192);
		else
			assert_int_equal(feedback_regs[0][0x240 / 4], 64 << 9);
		assert_int_equal(seq_ras[0x214 / 4], 0);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
	}
}

static void test_txdq_first_launch_stalled(void **unused)
{
	const struct ddr4_rcd rcd = { .valid = true };
	const struct hswep_rcven_config training = {
		.global = config, .ras = seq_ras, .channel_mask = 8, .mts = 2133,
		.channel[3] = { .csr = seq_csr[3], .aux = seq_aux,
			.ddrio = { .group = { feedback_regs[0], feedback_regs[1] },
				.rcd = &rcd, .rank1_mirrored = true,
				.ranks = 2, .device_width = 4, .ecc = true } },
	};

	init_jedec_fixture();
	config[0x7c / 4] = 0x4404;
	config[0xb4 / 4] = 0x1e0e;
	seq_csr[3][0x544 / 4] = 0x18003;
	seq_ras[0x484 / 4] = 0x01007fff;
	memset(seq_aux, 0, sizeof(seq_aux));
	seq_aux[0] = 0x2fb78086;
	memset(feedback_regs, 0, sizeof(feedback_regs));
	feedback_regs[0][0] = 0x2fba8086;
	feedback_regs[1][0] = 0x2fbb8086;
	rdimm_testing = tx_eye_testing = true;
	struct hswep_tx_eye stalled;
	tx_phase = 0;
	tx_eye_stalled = true;
	assert_int_equal(hswep_train_tx_eye(&training, 3, 1, &stalled), WL_UNSAFE);
	assert_int_equal(stalled.samples, 0);
	assert_int_equal(seq_ras[0x200 / 4], 1);
	assert_int_equal(seq_ras[0x2b8 / 4], 1);
	assert_int_equal(config[0xb4 / 4], 0x1e0e);
	tx_eye_stalled = tx_eye_testing = rdimm_testing = false;
	init_jedec_fixture();
}

static void test_mixed_rank_rdimm(void **unused)
{
	const struct hswep_imc_config cfg = { .global = config };
	struct hswep_imc_geometry plan = { .channel_mask = 0xa, .ecc = true };
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	struct hswep_ddr4_policy policy[HSWEP_CHANNELS];
	struct dimm_attr_ddr4_st dimms[HSWEP_CHANNELS] = { 0 };
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL] = { 0 };
	uint32_t mrs[HSWEP_CHANNELS][7] = { 0 };

	for (single_channel = 1; single_channel <= 3; single_channel += 2) {
		init_jedec_fixture();
		config[0x7c / 4] = 0x4404;
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			bool dual = ch != single_channel;
			dimms[ch] = (struct dimm_attr_ddr4_st) {
				.dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM, .rcd.valid = true,
				.ecc_extension = true, .ranks = dual ? 2 : 1, .row_bits = 16,
			};
			slots[ch][0] = (struct hswep_dimm_slot) { HSWEP_SLOT_POPULATED, &dimms[ch] };
			plan.slot[ch][0].rank_mask = dual ? 3 : 1;
			plan.slot[ch][0].mtr = dual ? 0x105050 : 0x104050;
			plan.slot[ch][0].rcd.valid = true;
			rdimm_commands[ch] = 0;
		}
		assert_true(mainboard_ddr4_policy(slots, 2133, policy));
		for (unsigned int ch = 1; ch < 4; ch += 2)
			assert_true(hswep_plan_mrs(&jedec_timings, 2133, &policy[ch], mrs[ch]));
		rdimm_testing = true;
		assert_true(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
		rdimm_testing = false;
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			bool dual = ch != single_channel;
			assert_int_equal(seq_csr[ch][0x544 / 4], dual ? 0x18003 : 0x8001);
			assert_int_equal(seq_csr[ch][0x21c / 4], dual ? 0x80040010 : 0x80000010);
			assert_int_equal(rdimm_fifo[ch][30][0], dual ? 0x020004d0 : 0x020000d0);
			assert_int_equal(rdimm_commands[ch], dual ? 58 : 37);
			rdimm_commands[ch] = 0;
		}
	}
	single_channel = 0;
}

static void test_dual_rank_rdimm(void **unused)
{
	const struct hswep_imc_config cfg = { .global = config };
	struct hswep_imc_geometry plan = { .channel_mask = 0xa, .ecc = true };
	volatile void *csr[HSWEP_CHANNELS] = { NULL, seq_csr[1], NULL, seq_csr[3] };
	const struct ddr4_rcd rcd = {
		.valid = true, .ca_drive = 0x65, .clock_drive = 5,
	};
	const struct hswep_ddr4_policy policy = {
		.x4 = true, .rtt_nom = DDR4_MR1_RTT_NOM_RZQ_1, .drive = DDR4_MR1_ODIMP_RZQ_7,
		.rtt_wr = DDR4_MR2_RTT_WR_RZQ_1, .rtt_park = DDR4_MR5_RTT_PARK_RZQ_4,
		.vref = 21,
	};
	uint32_t mr[7];
	assert_true(hswep_plan_mrs(&jedec_timings, 2133, &policy, mr));
	uint32_t mrs[HSWEP_CHANNELS][7] = { 0 };
	memcpy(mrs[1], mr, sizeof(mr));
	memcpy(mrs[3], mr, sizeof(mr));
	static const uint16_t rcw[] = {
		0, 0x10, 0x20, 0x36, 0x45, 0x55, 0x40f, 0x8b,
		0xa2, 0xb0, 0xc0, 0xe0, 0xf0, 0x32c, 0x9c, 0xdc,
	};
	init_jedec_fixture();
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		plan.slot[ch][0].rank_mask = 3;
		plan.slot[ch][0].mtr = 0x105050;
		plan.slot[ch][0].rcd = rcd;
		plan.slot[ch][0].rank1_mirrored = true;
	}
	assert_false(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
	config[0x7c / 4] = 0x4404;
	rdimm_testing = true;
	assert_true(hswep_jedec_init(&cfg, seq_ras, csr, &plan, 2133, mrs));
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		assert_int_equal(seq_csr[ch][0x260 / 4], 0x0102);
		assert_int_equal(seq_csr[ch][0x270 / 4], 0x0201);
		assert_int_equal(seq_csr[ch][0x21c / 4], 0x81040010);
		assert_int_equal(seq_csr[ch][0x230 / 4], 0x40);
		assert_int_equal(rdimm_fifo[ch][26][0], 0x05000040);
		assert_int_equal(rdimm_fifo[ch][30][0], 0x020004d0);
		assert_int_equal(rdimm_fifo[ch][32][0], 0x01000401);
		assert_int_equal(seq_csr[ch][0x544 / 4], 0x18003);
		assert_int_equal(rdimm_commands[ch], 58);
		for (unsigned int i = 0; i < ARRAY_SIZE(rcw); i++) {
			assert_int_equal(rdimm_fifo[ch][i][0], 0x07000000 | rcw[i]);
			assert_int_equal(rdimm_fifo[ch][i][1] & 0x7fffffff,
					 i < 14 ? 0x000083fe : 0x3f0083fe);
		}
		assert_int_equal(rdimm_fifo[ch][0][1], 0x000083fe);
		assert_int_equal(rdimm_fifo[ch][1][1], 0x800083fe);
		assert_int_equal(rdimm_fifo[ch][14][1], 0x3f0083fe);
		/* MR3 A/B, Vref latch sequence, mirrored MR6 on rank one. */
		assert_int_equal(rdimm_fifo[ch][16][0], 0x03000000);
		assert_int_equal(rdimm_fifo[ch][17][0], 0x0c002bf8);
		assert_int_equal(rdimm_fifo[ch][20][0], 0x06000895);
		assert_int_equal(rdimm_fifo[ch][38][0], 0x0900200d);
		assert_int_equal(rdimm_fifo[ch][38][1] & 0x3ff, 0x3fd);
		/* ZQCL must be the last two commands, one per chip select. */
		assert_int_equal(rdimm_fifo[ch][56][0], 0x400);
		assert_int_equal(rdimm_fifo[ch][56][1] & 0x3ff, 0x3fe);
		assert_int_equal(rdimm_fifo[ch][57][0], 0x400);
		assert_int_equal(rdimm_fifo[ch][57][1] & 0x3ff, 0x3fd);
	}

	struct hswep_rcven_config training = {
		.global = config, .ras = seq_ras, .channel_mask = 0xa, .mts = 2133,
		.channel = {
			[1] = { .csr = seq_csr[1], .aux = other_aux,
				.ddrio = { .group = { other_regs[0], other_regs[1] },
				.rcd = &rcd, .rank1_mirrored = true,
				.ranks = 2, .device_width = 4, .ecc = true } },
			[3] = { .csr = seq_csr[3], .aux = seq_aux,
				.ddrio = { .group = { feedback_regs[0], feedback_regs[1] },
				.rcd = &rcd, .rank1_mirrored = true,
				.ranks = 2, .device_width = 4, .ecc = true } },
		},
	};
	uint8_t aligned[HSWEP_CHANNELS];
	/* The RX fixture separately verifies the refresh handoff. */
	assert_int_equal(config[0xb4 / 4], 0x1e06);
	config[0xb4 / 4] = 0x1e0e;
	/* Independent masks, including a missing check byte on either rank. */
	for (unsigned int run = 0; run < 6; run++) {
		single_channel = run == 4 ? 1 : 0;
		training.channel[1].ddrio.ranks = single_channel ? 1 : 2;
		seq_csr[1][0x544 / 4] = single_channel ? 0x8001 : 0x18003;
		/* If RX rejects CH1, both ranks of CH3 can still train. */
		rdimm_mask = training.channel_mask = run == 5 ? 8 : 10;
		rdimm_missing[1] = run == 0 ? 1 : 0;
		rdimm_missing[3] = run == 1 ? 2 : 0;
		rdimm_split = run == 3;
		memset(rdimm_runs, 0, sizeof(rdimm_runs));
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			uint32_t *aux = ch == 1 ? other_aux : seq_aux;
			uint32_t (*regs)[1024] = ch == 1 ? other_regs : feedback_regs;
			memset(aux, 0, sizeof(seq_aux));
			memset(regs, 0, sizeof(feedback_regs));
			aux[0] = ch == 1 ? 0x2fb38086 : 0x2fb78086;
			regs[0][0] = ch == 1 ? 0x2fbe8086 : 0x2fba8086;
			regs[1][0] = regs[0][0] + 0x10000;
			rdimm_commands[ch] = 0;
			seq_csr[ch][0x554 / 4] = 0xff;
		}
		assert_int_equal(hswep_train_receive_enable(&training, mr, NULL, aligned),
				 run < 2 ? HSWEP_RCVEN_MISSED : HSWEP_RCVEN_ALIGNED);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			if (!(rdimm_mask & (1u << ch))) {
				assert_int_equal(aligned[ch], 0);
				assert_int_equal(rdimm_commands[ch], 0);
				assert_int_equal(seq_csr[ch][0x554 / 4], 0xff);
				continue;
			}
			assert_int_equal(aligned[ch], ch == single_channel ? 1 : (3 ^ rdimm_missing[ch]));
			assert_int_equal(rdimm_commands[ch], ch == single_channel ? 12 : 24);
			assert_int_equal(seq_csr[ch][0x554 / 4], 0xff);
			uint32_t *aux = ch == 1 ? other_aux : seq_aux;
			uint32_t (*regs)[1024] = ch == 1 ? other_regs : feedback_regs;
			for (unsigned int r = 0; r < 2; r++) {
				bool good = aligned[ch] & (1u << r);
				assert_int_equal(rdimm_runs[r], rdimm_split ? 131 : 130);
				assert_int_equal((aux[0x80 / 4] >> (8 * r)) & 255,
						 good ? 0x47 : 0);
				assert_int_equal((aux[0x8c / 4] >> (4 * r)) & 15,
						 good ? (rdimm_split && ch == 3 ? 6 : 4) : 0);
				for (unsigned int n = 0; n < 2; n++) {
					unsigned int off = (0x400 + 0x100 * n) / 4 + r;
					assert_int_equal(regs[1][off], good ? 72 : 0);
					if (rdimm_split && ch == 3)
						assert_int_equal(regs[0][off - 0x80], 200);
				}
			}
		}
	}
	struct hswep_dqs_sweep sweep;
	uint32_t rt = seq_aux[0x80 / 4];
	rdimm_commands[3] = 0;
	rdimm_runs[0] = rdimm_runs[1] = 0;
	rdimm_missing[3] = 2;
	dqs_testing = true;
	assert_int_equal(hswep_measure_dqs(&training, 3, 1, mr, &sweep), MPR_MISSED);
	assert_int_equal(rdimm_runs[0], 0);
	assert_int_equal(rdimm_runs[1], 128);
	assert_int_equal(sweep.peak[8][0], 0);
	assert_int_equal(sweep.width[0][0], 41);
	assert_int_equal(config[0xb4 / 4], 0x1e0e);
	assert_int_equal(seq_aux[0x80 / 4], rt);
	assert_int_equal(hswep_measure_dqs(&training, 3, 2, mr, &sweep), MPR_INCOMPLETE);
	assert_int_equal(hswep_measure_dqs(&training, 1, 0, mr, &sweep), MPR_INCOMPLETE);
	rdimm_missing[3] = 0;
	dqs_testing = false;

	/* Exercise both ranks and an interrupted read. No trained RCVEN
	 * value or transient MPR setting may leak out of a debug replay. */
	eye_testing = true;
	training_debug_bind(&training, mrs, aligned);
	rdimm_commands[3] = 0;
	assert_true(training_debug_eye("123430a50000", 12));
	assert_true(training_debug_eye("123410a5acce", 12));
	assert_int_equal(rdimm_commands[3], 0);
	for (unsigned int run = 0; run < 3; run++) {
		struct mpr_measurement scan = { 0 };
		unsigned int rank = run & 1;
		eye_phase = 0;
		eye_fault = run == 2 ? 17 : UINT32_MAX;
		rdimm_commands[3] = 0;
		assert_int_equal(hswep_mpr_measure(&training, 3, rank, mr[3], 0xa5, &scan),
				 run == 2 ? MPR_INCOMPLETE : MPR_COMPLETE);
		assert_int_equal(scan.samples, run == 2 ? 17 : HSWEP_MPR_STEPS);
		assert_int_equal(scan.errors[15], 0x3ffff);
		assert_int_equal(scan.errors[16], 0);
		assert_int_equal(rdimm_commands[3], 8);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		assert_int_equal(seq_ras[0x214 / 4], 0);
		assert_int_equal(seq_csr[3][0x554 / 4], 0xff);
		assert_int_equal(feedback_regs[0][0x200 / 4 + rank], 72);
		assert_int_equal(feedback_regs[1][0x500 / 4 + rank], 72);
	}
	/* A flat ECC nibble and a failed final read must each roll back
	 * the whole rank. The successful run keeps both per-nibble edges. */
	eye_asymmetric = true;
	for (unsigned int run = 0; run < 4; run++) {
		struct hswep_mpr_result read;
		rdimm_commands[3] = eye_phase = 0;
		eye_flat = run == 0 ? 1u << 17 : 0;
		eye_verify_error = run == 1 ? 1u << 8 : 0;
		eye_fault = run == 2 ? 72 : UINT32_MAX;
		assert_int_equal(hswep_train_read_mpr(&training, 3, 1, mr[3], &read),
				 run < 2 ? MPR_MISSED : run == 2 ? MPR_INCOMPLETE : MPR_COMPLETE);
		assert_int_equal(eye_phase, run == 0 ? 72 : 73);
		assert_int_equal(read.valid, 0x3ffff ^ eye_flat);
		assert_int_equal(read.errors, eye_verify_error);
		assert_int_equal(read.min_width, 16);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		assert_int_equal(rdimm_commands[3], 8);
		for (unsigned int bit = 0; bit < 18; bit++) {
			unsigned int l = bit / 2, n = bit % 2;
			unsigned int off = (0x200 + (l % 7) * 0x200 + 0x100 * n) / 4;
			unsigned int center = run == 3 ? (68 + eye_offset + bit) % 72 : 0;
			assert_int_equal(feedback_regs[l >= 7][off], 72);
			assert_int_equal(feedback_regs[l >= 7][off + 1],
					 72 | (center << 10) | (center << 17));
		}
	}
	eye_asymmetric = false;
	eye_testing = false;
	wl_testing = true;
	for (unsigned int run = 0; run < 3; run++) {
		struct hswep_wl_scan scan;
		wl_rank = run & 1;
		wl_fail = run == 2 ? 19 : UINT32_MAX;
		rdimm_commands[3] = wl_samples = 0;
		assert_int_equal(hswep_measure_write_level(&training, 3, wl_rank, mr, true, &scan),
				 run == 2 ? WL_ERROR : WL_COMPLETE);
		assert_int_equal(scan.samples, run == 2 ? 19 : 128);
		assert_int_equal(rdimm_commands[3], 10);
		if (!wl_rank) {
			assert_int_equal(rdimm_fifo[3][0][0], 0x05000100);
			assert_int_equal(rdimm_fifo[3][2][0], 0x01000481);
			assert_int_equal(rdimm_fifo[3][6][0], 0x01000401);
			assert_int_equal(rdimm_fifo[3][8][0], 0x05000040);
		}
		if (run != 2) {
			assert_int_equal(scan.pass[0][0], UINT32_MAX);
			assert_int_equal(scan.pass[0][2], 0);
			assert_int_equal(scan.pass[17][0], 0);
			assert_int_equal(scan.pass[17][3], UINT32_MAX);
		}
		assert_int_equal(feedback_regs[0][0x2e8 / 4], 0);
		assert_int_equal(feedback_regs[1][0x4f0 / 4], 0);
		assert_int_equal(feedback_regs[1][0x540 / 4 + wl_rank], 0);
		assert_int_equal(seq_csr[3][0x540 / 4], 0);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
	}
	wl_rank = 1;
	wl_fail = UINT32_MAX;
	for (unsigned int run = 0; run < 2; run++) {
		struct hswep_wl_result wl;
		wl_flat = run == 0;
		rdimm_commands[3] = wl_samples = 0;
		assert_int_equal(hswep_train_write_level(&training, 3, 1, mr, &wl),
				 wl_flat ? WL_MISSED : WL_COMPLETE);
		assert_int_equal(wl.valid, wl_flat ? 0x1ffff : 0x3ffff);
		assert_int_equal(wl.min_width, 64);
		assert_int_equal(feedback_regs[0][0x240 / 4], 0);
		assert_int_equal(feedback_regs[0][0x244 / 4], wl_flat ? 0 : 64 << 9);
		assert_int_equal(feedback_regs[1][0x544 / 4], wl_flat ? 0 : 128 << 9);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		assert_int_equal(seq_csr[3][0x540 / 4], 0);
	}
	/* Constant low and high feedback both lack a qualified phase window.
	 * They are completed sweeps (not transport errors) with width zero. */
	for (unsigned int i = WL_CONSTANT_LOW; i <= WL_CONSTANT_HIGH; i++) {
		struct hswep_wl_result wl;
		wl_feedback = i;
		rdimm_commands[3] = wl_samples = 0;
		assert_int_equal(hswep_train_write_level(&training, 3, 1, mr, &wl), WL_MISSED);
		assert_int_equal(wl_samples, 128);
		assert_int_equal(wl.valid, 0);
		assert_int_equal(wl.min_width, 0);
		assert_int_equal(feedback_regs[0][0x244 / 4], 64 << 9);
		assert_int_equal(feedback_regs[1][0x544 / 4], 128 << 9);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		assert_int_equal(seq_csr[3][0x540 / 4], 0);
	}
	wl_feedback = WL_PHASE_EDGES;
	wl_testing = false;
	tx_testing = true;
	const unsigned int probes[] = { 0, 1, 2, 3, 0x86, 0x7e };
	for (unsigned int i = 0; i < ARRAY_SIZE(probes); i++) {
		unsigned int flags = probes[i];
		tx_options = flags;
		struct hswep_tx_scan scan;
		tx_extended = flags & 1;
		uint32_t timing = seq_csr[3][0x20c / 4];
		assert_int_equal(hswep_measure_write_read(&training, 3, 1, flags, &scan),
				 WL_COMPLETE);
		assert_int_equal(scan.samples, 66);
		assert_int_equal(scan.active, scan.samples);
		assert_int_equal(scan.errors[0][0], 0x38103);
		assert_int_equal(scan.dq0[5][10], 0x20102);
		assert_int_equal(feedback_regs[0][0x2e8 / 4], 0);
		assert_int_equal(seq_csr[3][0x20c / 4], timing);
		assert_int_equal(seq_ras[0x214 / 4], 0);
		assert_int_equal(feedback_regs[0][0x244 / 4], 64 << 9);
		assert_int_equal(feedback_regs[1][0x544 / 4], 128 << 9);
		assert_int_equal(feedback_regs[1][0x564 / 4], 0);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
	}
	tx_testing = false;
	tx_training = true;
	for (unsigned int bit = 0; bit < 18; bit++) {
		unsigned int l = bit / 2;
		unsigned int off = (0x240 + (l % 7) * 0x200 + 0x100 * (bit % 2)) / 4;
		for (unsigned int r = 0; r < 2; r++)
			feedback_regs[l >= 7][off + r] = 64 << 9;
	}
	feedback_regs[0][0x2a0 / 4] = 0x4321;
	uint32_t original = seq_csr[3][0x20c / 4];
	for (tx_case = TX_MISSING; tx_case <= TX_PASS; tx_case++) {
		struct hswep_tx_result result;
		bool pass = tx_case == TX_PASS;
		assert_int_equal(hswep_train_write_read(&training, 3, &result),
				 pass ? WL_COMPLETE : WL_MISSED);
		unsigned int skipped = CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4) ? 11 : 0;
		uint32_t valid = tx_case == TX_SPREAD && skipped ? 1 : 0x3ffff;
		assert_int_equal(result.valid[0], valid);
		assert_int_equal(result.valid[1], tx_case == TX_MISSING ? 0x1ffff : valid);
		unsigned int samples = valid == 1 ? 66 : 45;
		assert_int_equal(result.samples[0], samples - skipped);
		assert_int_equal(result.samples[1], (tx_case == TX_MISSING ? 66 : samples) - skipped);
		assert_int_equal(result.errors[1], tx_case == TX_ECC ? 0x20000 : 0);
		assert_int_equal(seq_csr[3][0x20c / 4],
				 pass ? (original & ~0x700u) | 0x200 : original);
		assert_int_equal(feedback_regs[0][0x2a0 / 4], pass ? 0x4300 : 0x4321);
		for (unsigned int r = 0; r < 2; r++) {
			uint32_t dqs = (feedback_regs[0][0x240 / 4 + r] >> 9) & 511;
			assert_int_equal(dqs, pass ? 192 : 64);
			assert_int_equal(feedback_regs[0][0x340 / 4 + r] & 0x3fe00, 64 << 9);
		}
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
		assert_int_equal(seq_ras[0x214 / 4], 0);
	}
	tx_training = false;
	/* A prior two-rank workload left an end index and row bound. */
	seq_ras[0x484 / 4] = 0x01007fff;
	tx_eye_testing = true;
	for (tx_eye_case = 0; tx_eye_case < 3; tx_eye_case++) {
		struct hswep_tx_eye eye;
		tx_phase = 0;
		uint32_t old = feedback_regs[1][0x564 / 4];
		assert_int_equal(hswep_measure_tx_eye(&training, 3, 1, false, &eye),
				 tx_eye_case == 2 ? WL_COMPLETE : WL_MISSED);
		assert_int_equal(eye.samples, 128);
		assert_int_equal(tx_phase, tx_eye_case ? 129 : 128);
		assert_int_equal(eye.valid, tx_eye_case ? 0x3ffff : 0x1ffff);
		assert_int_equal(eye.center[0], 54);
		assert_int_equal(eye.width[0], 42);
		assert_int_equal(eye.errors, tx_eye_case == 1 ? 0x20000 : 0);
		assert_int_equal(feedback_regs[1][0x564 / 4], old);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
	}
	for (tx_eye_case = 1; tx_eye_case < 3; tx_eye_case++) {
		struct hswep_tx_eye eye;
		tx_phase = 0;
		uint32_t old = feedback_regs[1][0x564 / 4];
		assert_int_equal(hswep_train_tx_eye(&training, 3, 1, &eye),
				 tx_eye_case == 2 ? WL_COMPLETE : WL_MISSED);
		assert_int_equal(old == feedback_regs[1][0x564 / 4], tx_eye_case == 1);
		assert_int_equal(eye.center[17], 71);
	}
	assert_int_equal(seq_ras[0x484 / 4], 0x01007fff);
	seq_ras[0x484 / 4] = 0;
	tx_eye_testing = false;
	probe_testing = true;
	for (unsigned int i = 0; i < 2; i++) {
		struct hswep_rank_probe probe;
		probe_alias = i;
		probe_step = 0;
		assert_int_equal(hswep_probe_ranks(&training, 3, false, &probe),
				 i ? WL_MISSED : WL_COMPLETE);
		assert_int_equal(probe_step, 6);
		assert_int_equal(probe.read[0], i ? 0x3ffff : 0);
		assert_int_equal(probe.inverse[1], 0x3ffff);
		assert_int_equal(seq_ras[0x214 / 4], 0);
		assert_int_equal(config[0xb4 / 4], 0x1e0e);
	}
	probe_testing = false;
	rdimm_split = false;
	rdimm_mask = training.channel_mask = 0xa;
	struct hswep_ddrio_feedback_config ddrio = training.channel[3].ddrio;
	ddrio.rank = 1;
	const unsigned int rdimm_ch = 3;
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

	for (unsigned int fault = 0; fault < 2; fault++) {
		memset(rdimm_commands, 0, sizeof(rdimm_commands));
		memset(rdimm_runs, 0, sizeof(rdimm_runs));
		rdimm_one_done = fault == 0;
		rdimm_exit_fault = fault == 1;
		memset(aligned, 0xaa, sizeof(aligned));
		assert_int_equal(hswep_train_receive_enable(&training, mr, NULL, aligned),
				 fault ? HSWEP_RCVEN_UNSAFE : HSWEP_RCVEN_ERROR);
		assert_int_equal(aligned[1], 0xaa);
		assert_int_equal(aligned[3], 0xaa);
		assert_int_equal(config[0xb4 / 4], fault ? 0x1e06 : 0x1e0e);
		if (!fault)
			assert_int_equal(rdimm_runs[1], 0);
	}
	rdimm_exit_fault = false;
	rdimm_testing = false;
	init_jedec_fixture();
}

static void test_rcven_train(void **unused)
{
	const struct hswep_imc_config cfg = { .global = config };
	const struct hswep_ddrio_feedback_config ddrio = {
		.ranks = 1, .device_width = 8,
		.group = { feedback_regs[0], feedback_regs[1] },
	};
	const uint32_t mr[7] = { [3] = 0x00300000, [4] = 0x00400000 };

	enum { NO_WINDOW, ALIGNED, CENTER_LOST, TIMEOUT, COUNTER_FAULT, OC_ALIGNED };
	static const struct {
		enum hswep_rcven_result result;
		unsigned int runs;
	} cases[] = {
		[NO_WINDOW] = { HSWEP_RCVEN_MISSED, 128 },
		[ALIGNED] = { HSWEP_RCVEN_ALIGNED, 130 },
		[OC_ALIGNED] = { HSWEP_RCVEN_ALIGNED, 130 },
		[CENTER_LOST] = { HSWEP_RCVEN_MISSED, 129 },
		[TIMEOUT] = { HSWEP_RCVEN_ERROR, 0 },
		[COUNTER_FAULT] = { HSWEP_RCVEN_ERROR, 1 },
	};

	for (unsigned int scenario = 0; scenario < ARRAY_SIZE(cases); scenario++) {
		bool oc = scenario == OC_ALIGNED;
		bool good = scenario == ALIGNED || oc;
		rcven_expected_rt = oc ? 83 : 73;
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
			base[0x2e8 / 4] = 0x101000;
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
		struct hswep_rcven_config training = {
			.global = cfg.global, .ras = seq_ras, .channel_mask = 2,
			.mts = oc ? 2666 : 2133, .ubox_b0 = 1,
			.channel[1] = { .csr = seq_csr[1], .aux = seq_aux, .ddrio = ddrio },
		};
		uint8_t aligned[HSWEP_CHANNELS];
		enum hswep_rcven_result result = hswep_train_receive_enable(
			&training, mr, &trace, aligned);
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
		assert_int_equal(seq_aux[0x80 / 4], oc ? 0x12345651 : good ? 0x12345647 : 0x12345600);
		assert_int_equal(seq_aux[0x8c / 4], oc ? 0x65432106 : good ? 0x65432104 : 0x65432100);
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

static void test_ddrio_phases(void **unused)
{
	const struct ddr4_rcd rcd = { .valid = true };
	struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS] = {
		[1] = { .group = { phy[1][0], phy[1][1] },
				.rcd = &rcd, .ranks = 2, .device_width = 4, .ecc = true },
		[3] = { .group = { phy[3][0], phy[3][1] },
				.rcd = &rcd, .ranks = 2, .device_width = 4, .ecc = true },
	};
	init_config();
	config[0x7c / 4] = 0x4404;
	config[0xb4 / 4] = 0x1e04;
	config[0xc0 / 4] = 0x10ed0;
	uint32_t *a = phy[1][1], *b = phy[3][1];
	for (unsigned int sku = 0; sku < 4; sku++) {
		memset(phy, 0, sizeof(phy));
		phy[1][0][0] = 0x2fbe8086;
		a[0] = 0x2fbf8086;
		phy[3][0][0] = 0x2fba8086;
		b[0] = 0x2fbb8086;
		a[0x128 / 4] = 0x11800;
		assert_false(hswep_ddrio_set_phases(config, ddrio, 10, 2133, 0));
		assert_int_equal(a[0x128 / 4], 0x11800);
		b[0x128 / 4] = 0x11800;
		b[0xa00 / 4] = 0x70f;
		b[0xa10 / 4] = 0x1e70808;
		b[0x82c / 4] = 63;
		assert_false(hswep_ddrio_set_phases(config, ddrio, 10, 2133, UINT32_MAX));
		memset(phases, 0, sizeof(phases));
		phase_retry = sku == 1;
		phase_missing = false;
		sampling_pulses = clock_latches = 0;
		phase_testing = true;
		assert_true(hswep_ddrio_set_phases(config, ddrio, 10, 2133, (sku << 6) | 0x100));
		phase_testing = false;
		assert_int_equal(phases[1], (phase_retry ? 68 : 18) * 50);
		assert_int_equal(phases[3], 20 * 50);
		assert_int_equal(sampling_pulses, 148 + 4 + 2 * (phases[1] + phases[3]));
		assert_int_equal(a[0x62c / 4] & 0xfc0003f, 53 | (23u << 22));
		assert_int_equal(b[0xc2c / 4] & 0xfc0003f, 25 | (27u << 22));
		assert_int_equal(phy_lane(1, 8)[0x2ac / 4], phase_retry ? 0x63 : 3);
		assert_int_equal(phy_lane(3, 1)[0x2dc / 4], 14 | (44 << 13) | (20 << 19));
		assert_int_equal(clock_latches, 8);
		assert_int_equal(a[0x128 / 4], 0x11830);
		assert_int_equal(b[0x128 / 4], 0x11830);
		assert_int_equal(a[0x818 / 4], sku == 0 ? 0x898a8a8a :
				 sku == 1 ? 0x89898a8a : 0x85848582);
		assert_int_equal(b[0x818 / 4], sku < 2 ? 0x84808383 : 0x84828282);
		assert_int_equal(b[0x608 / 4], sku < 2 ? 0x02291087 : 0x02211288);
		assert_int_equal(b[0xc18 / 4], sku == 0 ? 0x02210c88 :
				 sku == 1 ? 0x02210c87 : 0x02210a87);
		assert_int_equal(b[0xa0c / 4], sku < 2 ? 0x02010105 : 0x01020205);
		assert_int_equal(b[0x82c / 4] & 63, 1);
		assert_int_equal(b[0xa10 / 4], 0x1e7080e);
		assert_true(hswep_ddrio_select_clocks(ddrio, 10));
		/* CK0 advances from 60 to 65, toggling only bit 4. */
		assert_int_equal(b[0xa00 / 4], 0x7e1);
	}
	a[0x128 / 4] = b[0x128 / 4] = 0x11800;
	for (unsigned int ch = 1; ch < 4; ch += 2) {
		phases[ch] = 0;
		for (unsigned int l = 0; l < 9; l++)
			phy_lane(ch, l)[0x2e8 / 4] = 0;
	}
	phase_missing = phase_testing = true;
	assert_false(hswep_ddrio_set_phases(config, ddrio, 10, 2133, 0));
	phase_missing = phase_testing = false;
	assert_int_equal(phases[1], 6400);
	assert_int_equal(phases[3], 1000);
	assert_int_equal(phy_lane(1, 8)[0x2e8 / 4], 0);
	assert_int_equal(a[0xa10 / 4] & 0x80000000, 0);
}

static void test_ddrio_rx_offsets(void **unused)
{
	const struct ddr4_rcd rcd = { .valid = true };
	struct hswep_rcven_config cfg = {
		.global = config, .ras = seq_ras, .mts = 2133, .channel_mask = 10,
	};
	for (unsigned int run = 0; run <= RX_STALL_EXIT + 3; run++) {
		const bool udimm = run == RX_STALL_EXIT + 3;
		rx_sides = udimm ? 1 : 2;
		rx_mode = udimm ? 0x11b30 : 0x11830;
		rx_fault = run > RX_STALL_EXIT ? RX_OK : run;
		rx_mask = cfg.channel_mask = run <= RX_STALL_EXIT ? 10 :
					     run == RX_STALL_EXIT + 1 ? 2 : 8;
		init_jedec_fixture();
		config[0xb4 / 4] = 0x1e0e;
		config[0x7c / 4] = 0x4404;
		memset(phy, 0, sizeof(phy));
		phy[1][0][0] = 0x2fbe8086;
		phy[1][1][0] = 0x2fbf8086;
		phy[3][0][0] = 0x2fba8086;
		phy[3][1][0] = 0x2fbb8086;
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			cfg.channel[ch].csr = rx_mask & (1u << ch) ? seq_csr[ch] : NULL;
			cfg.channel[ch].ddrio = (struct hswep_ddrio_feedback_config) {
				.group = { phy[ch][0], phy[ch][1] }, .rcd = udimm ? NULL : &rcd,
				.ranks = 2, .device_width = udimm ? 8 : 4, .ecc = true,
			};
			seq_csr[ch][0x544 / 4] = 0x18003;
			seq_csr[ch][0x500 / 4] = 0x10b;
			seq_csr[ch][0x230 / 4] = 0x40;
			phy[ch][1][0x108 / 4] = 0x800 + ch;
			phy[ch][1][0x128 / 4] = rx_mode;
			mr5_commands[ch] = 0;
			for (unsigned int l = 0; l < 9; l++) {
				uint32_t *b = phy_lane(ch, l);
				b[0x2e8 / 4] = 0x40201000;
				b[0x2f0 / 4] = 0x08000400;
				b[0x2f4 / 4] = 0x42009ecf;
				b[0x2a4 / 4] = 0x44444444;
				b[0x3a4 / 4] = 0xc3c2c1c0;
				b[0x280 / 4] = b[0x380 / 4] = 0x7bdef;
				b[0x284 / 4] = b[0x384 / 4] = 0x2007bdef;
			}
		}
		rx_pulses = rx_runs = rcomp_polls = 0;
		const bool entry_failed = rx_fault == RX_STALL || rx_fault == RX_STALE;
		const bool failed = entry_failed || rx_fault == RX_BAD_READ ||
				    rx_fault == RX_STALL_EXIT;
		unsigned int channels = 0xff;
		rx_testing = true;
		assert_false(hswep_ddrio_calibrate_rx(&cfg, 0x500040, &channels));
		config[0xb4 / 4] = 0x1e06;
		assert_false(hswep_ddrio_calibrate_rx(&cfg, 0x500000, &channels));
		assert_false(hswep_ddrio_calibrate_rx(&cfg, 0x500040, NULL));
		assert_int_equal(rx_runs, 0);
		assert_int_equal(hswep_ddrio_calibrate_rx(&cfg, 0x500040, &channels), !failed);
		rx_testing = false;
		const unsigned int expected_mask = rx_fault == RX_NO_EDGES ? 0 :
			rx_fault == RX_STUCK ? 8 : rx_fault == RX_DEAD ? 2 : 10;
		assert_int_equal(channels, failed ? 0xff : (expected_mask & rx_mask));
		assert_int_equal(config[0xb4 / 4],
				 entry_failed || rx_fault == RX_STALL_EXIT ? 0x1e06 : 0x1e0e);
		assert_int_equal(config[0xc0 / 4] & 0x40000000, 0);
		assert_int_equal(rx_runs, entry_failed ? 0 :
				 rx_fault == RX_STALL_EXIT ? 1 : 2);
		assert_int_equal(rx_pulses, entry_failed ? 0 : rx_fault == RX_BAD_READ ? 197 :
				 rx_mask == 10 ? 259 : 162);
		for (unsigned int ch = 1; ch < 4; ch += 2) {
			assert_int_equal(phy[ch][1][0x108 / 4], 0x800 + ch);
			assert_int_equal(phy[ch][1][0x128 / 4], rx_mode);
			assert_int_equal(seq_csr[ch][0x500 / 4], 0x10b);
			if (!(rx_mask & (1u << ch))) {
				assert_int_equal(mr5_commands[ch], 0);
				assert_int_equal(phy_lane(ch, 0)[0x2e8 / 4], 0x40201000);
				continue;
			}
			assert_int_equal(mr5_commands[ch], entry_failed ? 0 : 4 * rx_sides);
			assert_int_equal(seq_csr[ch][0x230 / 4], 0x40);
			for (unsigned int l = 0; l < 9; l++) {
				uint32_t *b = phy_lane(ch, l);
				assert_int_equal(b[0x2a4 / 4], 0x44444444);
				assert_int_equal(b[0x3a4 / 4], 0xc3c2c1c0);
				assert_int_equal(b[0x2f0 / 4], 0x08000400);
				assert_int_equal(b[0x2f4 / 4], 0x42009ecf);
				assert_int_equal(b[0x2e8 / 4], entry_failed ?
						 0x40201000 : 0x101000);
				for (unsigned int bit = 0; bit < 8; bit++) {
					unsigned int expected = bit + ch + l;
					if (!l && (bit == 0 || bit == 7))
						expected = bit ? 31 : 0;
					if (rx_fault == RX_NO_EDGES ||
					    (rx_fault == RX_STUCK && ch == 1 && l == 6) ||
					    (rx_fault == RX_DEAD && ch == 3 && l == 8))
						expected = 0;
					if (entry_failed || rx_fault == RX_BAD_READ)
						expected = 15;
					uint32_t *trim = b + (bit < 4 ? 0x280 : 0x380) / 4;
					assert_int_equal((trim[0] >> (5 * (bit % 4))) & 31, expected);
					assert_int_equal(trim[1], trim[0] | 0x20000000);
				}
			}
		}
	}
}

static void test_ddrio_lane_init(void **unused)
{
	static uint32_t regs[HSWEP_CHANNELS][2][1024] __aligned(4096);
	struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS] = {
		[0] = { .group = { regs[0][0], regs[0][1] } },
		[2] = { .group = { regs[2][0], regs[2][1] } },
		[1] = { .group = { regs[1][0], regs[1][1] }, .ranks = 1, .device_width = 8 },
		[3] = { .group = { regs[3][0], regs[3][1] }, .ranks = 1, .device_width = 8 },
	};
	init_config();
	config[0x7c / 4] = 0x4400;
	config[0xb4 / 4] = 0x1e04;
	memset(regs, 0, sizeof(regs));
	regs[1][0][0] = 0x2fbe8086;
	regs[1][1][0] = 0x2fbf8086;
	regs[3][0][0] = 0x2fba8086;
	regs[3][1][0] = 0x2fbb8086;
	regs[0][0][0] = 0x2fbc8086;
	regs[0][1][0] = 0x2fbd8086;
	regs[2][0][0] = 0x2fb88086;
	regs[2][1][0] = 0x2fb98086;
	regs[0][0][0x4f8 / 4] = 0x4c4d8238;
	regs[1][1][0x12c / 4] = 0x3257001e;
	regs[3][1][0x12c / 4] = 0x2f57001e;
	/* Neither a missing partner nor an invalid last physical byte can
	 * leave an earlier channel partially programmed. */
	regs[2][1][0] = 0;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	regs[2][1][0] = 0x2fb98086;
	regs[2][1][0x4f8 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	regs[2][1][0x4f8 / 4] = 0;
	regs[3][1][0x12c / 4] ^= 1;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	regs[3][1][0x12c / 4] ^= 1;
	assert_int_equal(regs[0][0][0x2f8 / 4], 0);
	assert_int_equal(regs[1][0][0x2e8 / 4], 0);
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
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 60));
	assert_int_equal(regs[1][0][0x2e8 / 4], 0);
	regs[3][1][0x2f8 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	assert_int_equal(regs[1][0][0x2e8 / 4], 0);
	regs[3][1][0x2f8 / 4] = 0;
	regs[3][1][0xe30 / 4] = UINT32_MAX;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	assert_int_equal(regs[1][1][0x600 / 4], 0);
	assert_int_equal(regs[1][0][0x200 / 4], 0x12345678);
	regs[3][1][0xe30 / 4] = 0;
	/* An inactive rank and ECC training state stay untouched on UDIMM. */
	regs[1][0][0x204 / 4] = 0x55;
	regs[1][1][0x4a8 / 4] = 0x1234;
	regs[1][1][0x584 / 4] = UINT32_MAX;
	for (unsigned int ohms = 50; ohms <= 100; ohms += 50) {
		assert_true(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, ohms));
		assert_int_equal(regs[0][0][0x4f8 / 4], 0x4c57001e);
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			for (unsigned int lane = 0; lane < HSWEP_MAX_LANES; lane++) {
				uint32_t *base = regs[ch][lane >= 7] + (lane % 7) * 0x200 / 4;
				assert_int_equal(base[0x2f8 / 4] & 0x00ffffff, 0x0057001e);
				if (!(ch & 1) || lane == HSWEP_DATA_BYTES) {
					assert_int_equal(base[0x2e8 / 4], 0);
					assert_int_equal(base[0x200 / 4], 0);
					assert_int_equal(base[0x280 / 4], 0);
				}
			}
		}
		for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2)
			for (unsigned int lane = 0; lane < HSWEP_DATA_BYTES; lane++) {
				uint32_t *base = regs[ch][lane >= 7] + (lane % 7) * 0x200 / 4;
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
					assert_int_equal(rank[0x260 / 4], 0x00208224 + n);
					assert_int_equal(rank[0x280 / 4], n ? 0x0017bdef : 0x0007bdef);
					assert_int_equal(rank[0x2a0 / 4], 0);
					assert_int_equal(rank[0x2a4 / 4], 0x3f3f3f3f);
				}
			}
	}
	assert_int_equal(regs[1][0][0x204 / 4], 0x55);
	assert_int_equal(regs[1][1][0x584 / 4], UINT32_MAX);
	assert_true(hswep_ddrio_lane_init(config, ddrio, 0xa, 2666, 50));
	assert_int_equal(regs[3][0][0x2ac / 4], 0x67f84);
	assert_int_equal(regs[3][1][0xa10 / 4], 0x1e60808);
	const struct ddr4_rcd rcd = { .valid = true };
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		ddrio[ch].rcd = &rcd;
		ddrio[ch].ranks = 2;
		ddrio[ch].device_width = 4;
		ddrio[ch].ecc = true;
	}
	config[0x7c / 4] = 0x4404;
	assert_false(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	assert_int_equal(regs[1][0][0x204 / 4], 0x55);
	regs[1][1][0x584 / 4] = 0;
	assert_true(hswep_ddrio_lane_init(config, ddrio, 0xa, 2133, 50));
	assert_int_equal(regs[1][0][0x204 / 4], 0);
	assert_int_equal(regs[1][1][0x4a8 / 4], 0x1234);
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		uint32_t *ca = regs[ch][1];
		assert_int_equal(ca[0x4a4 / 4], 0x44444444);
		assert_int_equal(ca[0x5a4 / 4], 0x44444444);
		for (unsigned int l = 0; l < HSWEP_MAX_LANES; l++) {
			uint32_t *lane = regs[ch][l >= 7] + (l % 7) * 0x200 / 4;
			for (unsigned int r = 0; r < 2; r++) {
				assert_int_equal(lane[0x260 / 4 + r], 0x00208224);
				assert_int_equal(lane[0x360 / 4 + r], 0x00208224);
			}
		}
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
		assert_int_equal(ca[0xa10 / 4], 0x01e70808);
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch += 2)
		for (unsigned int lane = 0; lane < HSWEP_MAX_LANES; lane++) {
			uint32_t *base = regs[ch][lane >= 7] + (lane % 7) * 0x200 / 4;
			assert_int_equal(base[0x2f8 / 4] & 0x00ffffff, 0x0057001e);
			assert_int_equal(base[0x2e8 / 4], 0);
			assert_int_equal(base[0x284 / 4], 0);
		}
	assert_true(hswep_ddrio_lane_init(config, ddrio, 0xa, 1866, 50));
	assert_int_equal(regs[3][0][0x2ac / 4], 4);
	assert_int_equal(regs[3][0][0x260 / 4], 0x00208201);
	assert_int_equal(regs[3][0][0x364 / 4], 0x00208201);
	assert_int_equal(regs[3][1][0xa10 / 4], 0x1e70008);
	assert_int_equal(config[0xb4 / 4], 0x1e04);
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
		cmocka_unit_test(test_training_debug),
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
		cmocka_unit_test(test_x99z_population),
		cmocka_unit_test(test_dram_ranges),
		cmocka_unit_test(test_memory_map),
		cmocka_unit_test(test_imc_geometry),
		cmocka_unit_test(test_x4_slots),
		cmocka_unit_test(test_program_imc_geometry),
		cmocka_unit_test(test_profile_timing_pack),
		cmocka_unit_test(test_2400_draft),
		cmocka_unit_test(test_ddr4_common_draft),
		cmocka_unit_test(test_udimm_oc),
		cmocka_unit_test(test_udimm_oc_fallback),
		cmocka_unit_test(test_ddr4_udimm_draft),
		cmocka_unit_test(test_ddr4_draft_rejections),
		cmocka_unit_test(test_ddr4_3200_manufacturer_jedec),
		cmocka_unit_test(test_ddr4_jedec_policy_not_hardware_rate),
		cmocka_unit_test(test_ddr4_application_order),
		cmocka_unit_test(test_ddr4_application_missing_preconditions),
		cmocka_unit_test(test_mem_clock_request),
		cmocka_unit_test(test_ddr_menu_actions),
		cmocka_unit_test(test_ddr_menu_pcu_readback),
		cmocka_unit_test(test_uncore_ratio),
		cmocka_unit_test(test_timing_candidate),
		cmocka_unit_test(test_primary_timings),
		cmocka_unit_test(test_ddrio_common_init),
		cmocka_unit_test(test_ddrio_phases),
		cmocka_unit_test(test_ddrio_rx_offsets),
		cmocka_unit_test(test_ddrio_lane_init),
		cmocka_unit_test(test_ddrio_calibration),
		cmocka_unit_test(test_ddrio_channel_stage),
		cmocka_unit_test(test_udimm_organization),
		cmocka_unit_test(test_jedec_sequence),
		cmocka_unit_test(test_mpr_probe),
		cmocka_unit_test(test_rcven_window),
		cmocka_unit_test(test_rcven_train),
		cmocka_unit_test(test_txdq_first_launch_stalled),
		cmocka_unit_test(test_mixed_rank_rdimm),
		cmocka_unit_test(test_dual_rank_rdimm),
		cmocka_unit_test(test_mpr_read_window_width),
		cmocka_unit_test(test_udimm_write_training),
		cmocka_unit_test(test_write_read_cycle_selection),
	};

	return cb_run_group_tests(tests, NULL, NULL);
}
