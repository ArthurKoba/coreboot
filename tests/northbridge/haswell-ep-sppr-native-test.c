/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <northbridge/intel/haswell_ep/raminit_internal.h>
#include <northbridge/intel/haswell_ep/sppr_native.h>
#include <string.h>
#include <tests/test.h>

#define REG(base, offset) ((base)[(offset) / 4])
#define REFRESH (IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE)

static uint32_t ras[1024], csr[1024], aux[1024], global[1024];
static struct hswep_spd_inventory inventory;
static struct hswep_row_session session;
static struct hswep_row_result result;
static struct hswep_sppr_request req = {
	.address = { .channel = 3, .dimm_rank = 1, .bank_group = 2, .bank = 1, .row = 0xc123 },
	.device = 17,
};
static uint32_t fail, neighbor, post, stored, errors, commands[12];
static uint32_t fault_row, peer_mask;
static unsigned int count, launches, selections, precharges;
static bool broken, timeout, fail_exit, intermittent;
static bool trial_mode, ignored, tracing;
static bool loop_test;
static unsigned int missed_mrs;

enum mpr_status hswep_read_ppr_caps(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, const uint32_t mr[7], struct hswep_ppr_caps *caps)
{
	assert_int_equal(ch, 3);
	assert_int_equal(rank, 1);
	assert_true(cfg->channel[ch].ddrio.rcd);
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
	assert_true(count == 1 || count == 2);
	assert_int_equal(mr[2], commands[count - 1]);
	assert_int_equal(mr[3], session.mr3);
	assert_int_equal(mr[2], count == 1 ? 0x2002d0 : 0x2004d0);
	caps->valid = missed_mrs == count ? 0x3feff : 0x3ffff;
	return MPR_COMPLETE;
}

void udelay(unsigned int usecs)
{
}

bool rcven_quiesce(volatile uint8_t *base)
{
	return true;
}

bool iosav_mrs(volatile void *r, volatile void *c, unsigned int ch,
	       const struct hswep_ddrio_feedback_config *target, uint32_t command)
{
	assert_int_equal(ch, 3);
	assert_int_equal(target->rank, req.address.dimm_rank);
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH & ~IMC_REFRESH_ENABLE);
	const struct dimm_attr_ddr4_st *dimm = &inventory.endpoint[1][4].dimm;
	assert_int_equal(!!target->rcd, dimm->rcd.valid);
	assert_int_equal(target->rank1_mirrored, dimm->rank1_mirrored);
	assert_int_equal(REG(csr, IOSAV_CH_RANK),
			 iosav_rank_bits(inventory.endpoint[1][4].geometry.rank_mask));
	assert_true(count < ARRAY_SIZE(commands));
	if (command >> 20 == 4)
		assert_false(command & (1u << 13));
	commands[count++] = command;
	return !(fail_exit && command == session.mr4);
}

void tx_errors(volatile uint8_t *base, uint32_t *mask, uint32_t *dq0)
{
	*mask = broken ? 0 : errors;
	*dq0 = 0;
}

bool hswep_iosav_launch(volatile uint8_t *r, unsigned int ch)
{
	assert_int_equal(ch, 3);
	assert_int_equal(REG(ras, 0x208), 0);
	assert_int_equal(REG(ras, 0x20c), 0);
	assert_int_equal(REG(ras, 0x210), 0);
	const bool single = !REG(ras, 0x27c + 24);
	const bool write = REG(ras, 0x310 + 0xf0) & BIT(20);
	const bool data = REG(ras, 0x27c + 24) == 1 || (single && !write);

	assert_int_equal(REG(global, IMC_INIT_STATE),
			 data ? REFRESH : REFRESH & ~IMC_REFRESH_ENABLE);
	assert_int_equal(REG(csr, 0x538), data ? 0x100 : 0x1ff);
	assert_int_equal(REG(csr, 0x53c), data ? 0x200 : 0x2ff);
	launches++;
	if (REG(csr, 0x500) & 8) {
		assert_int_equal(REG(ras, 0x27c + 24), 0x80030000);
		precharges++;
		return true;
	}
	if (!loop_test)
		assert_int_equal(REG(ras, 0x2ac + 12), req.address.dimm_rank);
	assert_int_equal(REG(ras, 0x23c + 12), loop_test ? 0 : 0x09000000);
	assert_int_equal(REG(ras, 0x478 + 12), 0x7fff);
	if (tracing) {
		assert_true(data);
		if (timeout)
			return false;
		if (write) {
			stored = REG(aux, 0x524) ? BIT(17) : 0;
			if (REG(aux, 0x554) == 0xffffff00)
				stored |= BIT(8) | BIT(9);
		}
		else
			errors = stored;
		return true;
	}
	if (trial_mode && single) {
		assert_int_equal(REG(aux, 0x524), 0xf0);
		if (write) {
			assert_true(count == 3 || count == 5);
			if (timeout)
				return false;
			if (count == 3 || ignored)
				stored = UINT32_MAX;
			selections++;
		} else {
			errors = stored == UINT32_MAX ? 0 : 0x3ffff;
		}
		return true;
	}
	if (!REG(ras, 0x27c + 24)) {
		assert_int_equal(count, 5);
		assert_int_equal(REG(ras, 0x468 + 12), req.address.row);
		assert_int_equal(REG(aux, 0x524), req.device == 17 ? 0xf0 : 0);
		assert_int_equal(REG(aux, 0x550), UINT32_MAX);
		assert_int_equal(REG(aux, 0x554), req.device == 17 ? UINT32_MAX : 0x00ffffff);
		selections++;
		return !timeout;
	}
	if (REG(ras, 0x310 + 0xf0) & (1u << 20))
		stored = REG(aux, 0x550);
	errors = selections ? post : fail;
	if (REG(ras, 0x468 + 12) == (req.address.row ^ 1))
		errors = neighbor;
	if (fault_row) {
		uint32_t row = REG(ras, 0x468 + 12);

		errors = row != fault_row ? 0 : row == req.address.row ? fail : peer_mask;
	}
	if (intermittent && launches > 10)
		errors = 0;
	if (stored != REG(aux, 0x550))
		errors = 0x3ffff;
	return true;
}

static void setup_dimm(uint8_t capability)
{
	struct hswep_spd_endpoint *ep = &inventory.endpoint[1][4];

	memset(&inventory, 0, sizeof(inventory));
	inventory.scan_complete = inventory.timing_constraints_valid = true;
	inventory.count = 1;
	inventory.endpoint[0][4].result = HSWEP_SMBUS_NO_RESPONSE;
	ep->valid = ep->geometry_valid = true;
	ep->result = HSWEP_SMBUS_OK;
	ep->decode_status = ep->timing_status = SPD_STATUS_OK;
	ep->geometry.rank_mask = 3;
	ep->dimm = (struct dimm_attr_ddr4_st) {
		.dram_type = SPD_MEMORY_TYPE_DDR4_SDRAM, .dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM,
		.rcd = { .valid = true }, .rank1_mirrored = true, .monolithic = true,
		.symmetric_ranks = true, .ranks = 2, .row_bits = 16, .column_bits = 10,
		.bank_group_bits = 2, .bank_address_bits = 2, .bus_width = 11, .ecc_extension = 1,
	};
	ep->raw[0] = 0x23;
	ep->raw[1] = 0x12;
	ep->raw[2] = 12;
	ep->raw[9] = capability;
	uint16_t crc = ddr_crc16(ep->raw, 126);

	ep->raw[126] = crc;
	ep->raw[127] = crc >> 8;
}

static void init(void)
{
	setup_dimm(0x60);
	session = (struct hswep_row_session) {
		.training = { .global = global, .ras = ras, .channel_mask = 8,
			.channel[3] = { .csr = csr, .aux = aux,
				.ddrio = { .device_width = 4, .ecc = true, .ranks = 2 } } },
		.caps[3][1] = { .valid = 0x3ffff, .soft = 0x3ffff },
		.mr0 = 0x315, .mr2 = { [3] = 0x2004d0 }, .mr3 = 0x300000, .mr4 = 0x400800,
	};
	memset(csr, 0, sizeof(csr));
	memset(aux, 0, sizeof(aux));
	memset(ras, 0, sizeof(ras));
	REG(global, IMC_INIT_STATE) = REFRESH;
	REG(global, IMC_MCMTR) = IMC_DDR4_TRAINING_MODE | IMC_ECC_ENABLE;
	REG(csr, IOSAV_CH_RANK) = iosav_rank_bits(3);
	REG(csr, 0x704) = 0x100;
	REG(csr, 0x538) = 0x155;
	REG(csr, 0x53c) = 0x2aa;
	REG(ras, 0x208) = 0x200;
	REG(aux, 0x524) = 0x66;
	count = launches = selections = precharges = neighbor = post = 0;
	broken = timeout = fail_exit = intermittent = false;
	loop_test = trial_mode = ignored = tracing = false;
	missed_mrs = fault_row = peer_mask = 0;
	fail = 1u << 17;
}

static void check(bool repair, enum hswep_row_status expected)
{
	assert_int_equal(hswep_row_run(&session, &inventory, &req,
				 repair ? ROW_REPAIR : ROW_TEST, &result), expected);
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
	assert_int_equal(REG(ras, 0x208), 0x200);
	assert_int_equal(REG(csr, 0x704), 0x100);
	assert_int_equal(REG(csr, 0x538), 0x155);
	assert_int_equal(REG(csr, 0x53c), 0x2aa);
	assert_int_equal(REG(csr, IOSAV_CH_RANK),
			 iosav_rank_bits(inventory.endpoint[1][4].geometry.rank_mask));
	assert_int_equal(REG(aux, 0x524), 0x66);
}

static void test_a5_trial(void **state)
{
	for (int normal = 0; normal < 2; normal++) {
		init();
		fail = 0;
		trial_mode = true;
		ignored = normal;
		session.caps[3][1].soft = 0;
		check(true, ROW_UNSUPPORTED);
		assert_int_equal(hswep_row_run(&session, &inventory, &req, ROW_SPPR_A5, &result),
				 normal ? ROW_NORMAL_WRITE : ROW_INCONCLUSIVE);
		assert_int_equal(count, 6);
		assert_int_equal(result.mr2_changed, 0x3ffff);
		assert_int_equal(result.mr2_restored, 0x3ffff);
		assert_int_equal(commands[2], session.mr4);
		assert_int_equal(commands[3], session.mr4);
		assert_int_equal(commands[4], session.mr4 | BIT(5));
		assert_int_equal(commands[5], session.mr4);
		assert_int_equal(precharges, 6);
		assert_int_equal(result.issued, ROW_ISSUED);
		assert_int_equal(result.control, 0x3ffff);
		assert_int_equal(result.changed, normal ? 0x3ffff : 0);
		assert_int_equal(session.candidate, 0);
		assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
		assert_int_equal(hswep_row_run(&session, &inventory, &req, ROW_SPPR_A5, &result),
				 ROW_OCCUPIED);
		assert_int_equal(count, 6);
	}
}

static void test_control_timeout(void **state)
{
	init();
	fail = 0;
	timeout = trial_mode = true;
	assert_int_equal(hswep_row_run(&session, &inventory, &req, ROW_SPPR_A5, &result),
			 ROW_IO_ERROR);
	assert_int_equal(count, 3);
	assert_int_equal(commands[2], session.mr4);
	assert_int_equal(result.issued, ROW_NOT_ISSUED);
	assert_int_equal(session.occupied[3][1][2], 0);
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
}

static void test_mrs_readback(void **state)
{
	for (unsigned int pass = 1; pass <= 2; pass++) {
		init();
		fail = 0;
		trial_mode = true;
		missed_mrs = pass;
		assert_int_equal(hswep_row_run(&session, &inventory, &req, ROW_SPPR_A5, &result),
				 pass == 1 ? ROW_CONTROL_FAILED : ROW_UNSAFE);
		assert_int_equal(count, 2);
		assert_int_equal(commands[1], session.mr2[3]);
		assert_int_equal(result.issued, ROW_NOT_ISSUED);
		assert_int_equal(selections, 0);
		assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
	}
}

static void test_dq_trace(void **state)
{
	init();
	tracing = true;
	assert_int_equal(hswep_row_run(&session, &inventory, &req, ROW_DQ_TRACE, &result),
			 ROW_TRACED);
	assert_int_equal(result.changed, BIT(17));
	assert_int_equal(count, 0);
	assert_int_equal(result.issued, ROW_NOT_ISSUED);
	assert_int_equal(REG(aux, 0x524), 0x66);
	broken = true;
	assert_int_equal(hswep_row_run(&session, &inventory, &req, ROW_DQ_TRACE, &result),
			 ROW_CONTROL_FAILED);
}

static void test_dq_loop(void **state)
{
	init();
	tracing = loop_test = true;
	const uint32_t mask = BIT(8) | BIT(9);
	assert_int_equal(hswep_dq_start(&session, &inventory, 3, 1, 0), ROW_INVALID);
	assert_int_equal(hswep_dq_start(&session, &inventory, 3, 1, BIT(18)), ROW_INVALID);
	assert_int_equal(hswep_dq_start(&session, &inventory, 3, 1, mask), ROW_TRACED);
	assert_int_equal(hswep_dq_state().mask, mask);
	for (int i = 0; i < 10; i++)
		assert_int_equal(hswep_dq_poll(), ROW_TRACED);
	assert_int_equal(hswep_dq_state().cycles, 10);
	assert_int_equal(hswep_dq_stop(), ROW_CLEAN);
	assert_int_equal(hswep_dq_poll(), ROW_CLEAN);
	assert_int_equal(REG(aux, 0x524), 0x66);
	assert_int_equal(hswep_dq_start(&session, &inventory, 3, 1, mask | BIT(17)), ROW_TRACED);
	assert_int_equal(hswep_dq_poll(), ROW_TRACED);
	timeout = true;
	assert_int_equal(hswep_dq_poll(), ROW_IO_ERROR);
	assert_int_equal(hswep_dq_state().mask, 0);
	assert_int_equal(REG(aux, 0x524), 0x66);
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
	assert_int_equal(count, 0);
}

static void test_both_ranks(void **state)
{
	const uint32_t masks[] = { BIT(8) | BIT(9), BIT(17) };

	init();
	tracing = loop_test = true;
	session.training.channel[3].ddrio.ranks = 1;
	assert_int_equal(hswep_dq_select(&session, &inventory, 3, masks), ROW_INVALID);
	assert_int_equal(launches, 0);
	session.training.channel[3].ddrio.ranks = 2;
	assert_int_equal(hswep_dq_select(&session, &inventory, 3, masks), ROW_TRACED);
	for (int i = 0; i < 10; i++) {
		assert_int_equal(hswep_dq_poll(), ROW_TRACED);
		assert_int_equal(REG(ras, 0x2ac + 12), i % 2);
	}
	assert_int_equal(hswep_dq_state().transfers[0], 5);
	assert_int_equal(hswep_dq_state().transfers[1], 5);
	assert_int_equal(hswep_dq_stop(), ROW_CLEAN);
	assert_int_equal(REG(aux, 0x524), 0x66);
	assert_int_equal(count, 0);
}

static void test_soft(void **state)
{
	const uint32_t want[] = { 0x400820, 0xcff, 0x7ff, 0xbff, 0x3ff, 0x400800, 0x215 };

	init();
	check(false, ROW_CANDIDATE);
	assert_int_equal(count, 0);
	check(true, ROW_VERIFIED);
	assert_true(result.issued);
	assert_int_equal(result.after, 0);
	assert_int_equal(precharges, 2);
	assert_int_equal(selections, 1);
	assert_int_equal(count, ARRAY_SIZE(want));
	assert_memory_equal(commands, want, sizeof(want));
	check(true, ROW_MISMATCH);
	req.address.row += 2;
	post = fail;
	check(false, ROW_OCCUPIED);
	assert_true(result.checked);
	assert_int_equal(session.candidate, 0);
	assert_int_equal(selections, 1);
	req.address.row -= 2;
}

static void test_comparator(void **state)
{
	init();
	broken = true;
	check(false, ROW_IO_ERROR);
	broken = false;
	neighbor = fail;
	check(false, ROW_SHARED);
	neighbor = 0;
	intermittent = true;
	launches = 0;
	check(false, ROW_UNSTABLE);
	intermittent = false;
	fail = 3;
	check(false, ROW_MULTIPLE);
	fail = 0;
	check(false, ROW_CLEAN);
	assert_int_equal(count, 0);
}

static void test_target(void **state)
{
	init();
	check(true, ROW_MISMATCH);
	assert_false(result.checked);
	check(false, ROW_CANDIDATE);
	req.address.row++;
	check(true, ROW_MISMATCH);
	req.address.row--;
	check(false, ROW_CANDIDATE);
	fail = 4;
	check(true, ROW_MISMATCH);
	assert_true(result.checked);
	setup_dimm(0x40);
	session.caps[3][1].soft = 0;
	check(false, ROW_CANDIDATE);
	check(true, ROW_UNSUPPORTED);
	session.mr4 |= 1u << 13;
	check(false, ROW_INVALID);
	assert_int_equal(count, 0);
}

static void test_failed_retest(void **state)
{
	init();
	check(false, ROW_CANDIDATE);
	post = fail;
	check(true, ROW_FAILED);
	assert_int_equal(result.after, fail);
}

static void test_recovery(void **state)
{
	init();
	check(false, ROW_CANDIDATE);
	timeout = true;
	check(true, ROW_UNSAFE);
	assert_int_equal(result.issued, ROW_ISSUE_UNKNOWN);
	assert_true(result.checked);
	assert_int_equal(commands[count - 1], session.mr4);
	init();
	check(false, ROW_CANDIDATE);
	fail_exit = true;
	check(true, ROW_UNSAFE);
	assert_true(result.issued);
}

static void test_non_ecc_x8(void **state)
{
	init();
	setup_dimm(0);
	struct dimm_attr_ddr4_st *dimm = &inventory.endpoint[1][4].dimm;
	struct hswep_sppr_request saved = req;

	dimm->dimm_type = SPD_DDR4_DIMM_TYPE_UDIMM;
	dimm->rcd = (struct ddr4_rcd){ 0 };
	dimm->bus_width = 3;
	dimm->ecc_extension = 0;
	dimm->sdram_width = 1;
	dimm->row_bits = 15;
	dimm->ranks = 1;
	inventory.endpoint[1][4].geometry.rank_mask = 1;
	session.training.channel[3].ddrio.ranks = 1;
	REG(csr, IOSAV_CH_RANK) = iosav_rank_bits(1);
	req.address.dimm_rank = 0;
	session.training.channel[3].ddrio.ecc = false;
	session.training.channel[3].ddrio.device_width = 8;
	REG(global, IMC_MCMTR) = training_mode(false);
	req.address.row = 0x4123;
	req.device = 8;
	check(false, ROW_INVALID);
	req.device = 7;
	fail = 0x30000;
	check(false, ROW_CLEAN);
	fail = 0x3c000;
	session.caps[3][0].valid = 0;
	check(false, ROW_CANDIDATE);
	assert_false(result.supported);
	check(true, ROW_UNSUPPORTED);
	assert_int_equal(count, 0);
	session.caps[3][0].valid = 0xff;
	session.caps[3][0].soft = 0x80;
	req.device = 0;
	check(false, ROW_CANDIDATE);
	assert_true(result.supported);
	assert_int_equal(result.before, 0x80);
	req.device = 7;
	fail = 0x4000;
	check(true, ROW_MISMATCH);
	assert_int_equal(count, 0);
	check(false, ROW_CANDIDATE);
	check(true, ROW_VERIFIED);
	assert_int_equal(selections, 1);
	req = saved;
}

static void test_dual_udimm(void **state)
{
	struct hswep_sppr_request saved = req;

	init();
	struct dimm_attr_ddr4_st *dimm = &inventory.endpoint[1][4].dimm;
	dimm->dimm_type = SPD_DDR4_DIMM_TYPE_UDIMM;
	dimm->rcd = (struct ddr4_rcd){ 0 };
	dimm->sdram_width = 1;
	session.training.channel[3].ddrio.device_width = 8;
	req.address.dimm_rank = 1;
	req.device = 7;
	fail = 0xc000;
	check(false, ROW_CANDIDATE);
	assert_int_equal(result.before, 0x80);
	check(true, ROW_VERIFIED);
	assert_int_equal(selections, 1);

	/* No x16 repair mapping is defined for this controller. */
	dimm->sdram_width = 2;
	dimm->bank_group_bits = 1;
	dimm->bus_width = 3;
	dimm->ecc_extension = false;
	session.training.channel[3].ddrio.device_width = 16;
	session.training.channel[3].ddrio.ecc = false;
	REG(global, IMC_MCMTR) = training_mode(false);
	req.device = 0;
	req.address.bank_group = 0;
	unsigned int before = launches;
	check(false, ROW_INVALID);
	assert_int_equal(launches, before);
	req = saved;
}

static void test_scan(void **state)
{
	struct hswep_sppr_request saved = req;
	unsigned int checked;

	init();
	assert_int_equal(hswep_row_scan(&session, &inventory, &req, &result, &checked),
			 ROW_INVALID);
	assert_int_equal(checked, 0);
	assert_int_equal(launches, 0);
	req.address.row = 0xc100;
	fault_row = saved.address.row;
	peer_mask = fail;
	assert_int_equal(hswep_row_scan(&session, &inventory, &req, &result, &checked),
			 ROW_CANDIDATE);
	assert_int_equal(req.address.row, fault_row);
	assert_int_equal(checked, 36);
	assert_int_equal(session.candidate, fail);
	req.address.row = 0xc100;
	peer_mask = 1;
	assert_int_equal(hswep_row_scan(&session, &inventory, &req, &result, &checked),
			 ROW_UNSTABLE);
	assert_int_equal(session.candidate, 0);
	check(true, ROW_MISMATCH);
	req.address.row = 0xc100;
	peer_mask = fail = 0;
	assert_int_equal(hswep_row_scan(&session, &inventory, &req, &result, &checked),
			 ROW_CLEAN);
	assert_int_equal(checked, HSWEP_ROW_BLOCK_SIZE);
	assert_int_equal(req.address.row, 0xc13f);
	assert_int_equal(count, 0);
	req = saved;
}

static void test_mpr_devices(void **state)
{
	uint32_t errors[16];
	struct hswep_ppr_caps caps;

	memset(errors, 0xff, sizeof(errors));
	hswep_decode_mpr0(errors, 16, 8, &caps);
	assert_int_equal(caps.valid, 0);
	/* Soft on D0, ambiguous D1, split D2 and hard-only D7.
	 * Check-byte nibbles do not belong to an x64 rank.
	 */
	errors[2] &= ~0x3001f;
	errors[6] &= ~0xc;
	errors[1] &= ~0xc020;
	hswep_decode_mpr0(errors, 16, 8, &caps);
	assert_int_equal(caps.valid, 0x81);
	assert_int_equal(caps.soft, 1);
	assert_int_equal(caps.hard, 0x80);
	hswep_decode_mpr0(errors, 18, 4, &caps);
	assert_int_equal(caps.valid, 0x3c033);
	assert_int_equal(caps.soft, 0x30013);
	assert_int_equal(caps.hard, 0xc020);
	/* Four nibbles per device, with no partial check-byte device. */
	memset(errors, 0xff, sizeof(errors));
	errors[2] &= ~0x3f007;
	errors[1] &= ~0x8;
	hswep_decode_mpr0(errors, 16, 16, &caps);
	assert_int_equal(caps.valid, 8);
	assert_int_equal(caps.soft, 8);
	assert_int_equal(caps.hard, 0);
}

static void test_rdimm_mpr_sides(void **state)
{
	uint32_t errors[16];
	struct hswep_ppr_caps caps;
	const uint32_t a = 0x300ff, b = 0x0ff00;

	/* Unselected MPR3 happens to match a different capability. */
	for (unsigned int i = 0; i < ARRAY_SIZE(errors); i++) {
		uint32_t ba0 = i == 1 ? b : i == 3 ? a : a | b;
		uint32_t ba3 = i == 2 ? a : i == 3 ? b : a | b;

		errors[i] = hswep_mpr_side_errors(b, a, ba0, ba3);
	}
	hswep_decode_mpr0(errors, 18, 4, &caps);
	assert_int_equal(caps.valid, 0x3ffff);
	assert_int_equal(caps.hard, a);
	assert_int_equal(caps.soft, b);
	/* Both or neither side matched the training data. */
	assert_int_equal(hswep_mpr_side_errors(0, 0, 0, 0), UINT32_MAX);
	assert_int_equal(hswep_mpr_side_errors(a, a, 0, 0), UINT32_MAX);
}

static void test_ecc_rank_fields(void **state)
{
	struct hswep_rank_ecc first = hswep_rank_ecc(0x80010002, 0x3f3f083f, 0);
	struct hswep_rank_ecc second = hswep_rank_ecc(0x80010002, 0x3f3f083f, 1);

	assert_int_equal(first.counter, 2);
	assert_int_equal(first.tag, 63);
	assert_int_equal(second.counter, 0x8001);
	assert_int_equal(second.tag, 8);
	assert_int_equal(hswep_rank_ecc(0, 0x3f3f883f, 1).tag, 0x88);
}

static void test_mpr_bit_order(void **state)
{
	assert_int_equal(hswep_mpr0_pattern(0, 1), 1);
	assert_int_equal(hswep_mpr0_pattern(0, 2), 2);
	assert_int_equal(hswep_mpr0_pattern(0, 12), 0x18);
	assert_int_equal(hswep_mpr0_pattern(0x200, 0), 0x80);
	assert_int_equal(hswep_mpr0_pattern(0x1e00, 15), 0xff);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_non_ecc_x8),
		cmocka_unit_test(test_mpr_bit_order),
		cmocka_unit_test(test_mpr_devices),
		cmocka_unit_test(test_rdimm_mpr_sides),
		cmocka_unit_test(test_ecc_rank_fields),
		cmocka_unit_test(test_dual_udimm),
		cmocka_unit_test(test_scan),
		cmocka_unit_test(test_a5_trial),
		cmocka_unit_test(test_mrs_readback),
		cmocka_unit_test(test_control_timeout),
		cmocka_unit_test(test_dq_trace),
		cmocka_unit_test(test_dq_loop),
		cmocka_unit_test(test_both_ranks),
		cmocka_unit_test(test_soft),
		cmocka_unit_test(test_comparator),
		cmocka_unit_test(test_target),
		cmocka_unit_test(test_failed_retest),
		cmocka_unit_test(test_recovery),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
