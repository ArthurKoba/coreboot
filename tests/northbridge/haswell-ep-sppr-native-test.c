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
static unsigned int count, launches, selections, precharges;
static bool broken, timeout, fail_exit, intermittent;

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
	assert_int_equal(target->rank, 1);
	assert_true(target->rcd->mirrored);
	assert_int_equal(REG(csr, IOSAV_CH_RANK), iosav_rank_bits(3));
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
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH & ~IMC_REFRESH_ENABLE);
	assert_int_equal(REG(ras, 0x208), 0);
	assert_int_equal(REG(ras, 0x20c), 0);
	assert_int_equal(REG(ras, 0x210), 0);
	launches++;
	if (REG(csr, 0x500) & 8) {
		assert_int_equal(REG(ras, 0x27c + 24), 0x80030000);
		precharges++;
		return true;
	}
	assert_int_equal(REG(ras, 0x2ac + 12), 1);
	assert_int_equal(REG(ras, 0x23c + 12), 0x09000000);
	assert_int_equal(REG(ras, 0x478 + 12), 0x7fff);
	if (!REG(ras, 0x27c + 24)) {
		assert_int_equal(count, 5);
		assert_int_equal(REG(ras, 0x468 + 12), 0xc123);
		assert_int_equal(REG(aux, 0x524), 0xf0);
		assert_int_equal(REG(aux, 0x550), UINT32_MAX);
		assert_int_equal(REG(aux, 0x554), UINT32_MAX);
		selections++;
		return !timeout;
	}
	if (REG(ras, 0x310 + 0xf0) & (1u << 20))
		stored = REG(aux, 0x550);
	errors = selections ? post : fail;
	if (REG(ras, 0x468 + 12) == 0xc122)
		errors = neighbor;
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
		.rcd = { .valid = true, .mirrored = true }, .monolithic = true,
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
			.channel[3] = { .csr = csr, .aux = aux } },
		.mr0 = 0x315, .mr4 = 0x400800,
	};
	memset(csr, 0, sizeof(csr));
	memset(aux, 0, sizeof(aux));
	memset(ras, 0, sizeof(ras));
	REG(global, IMC_INIT_STATE) = REFRESH;
	REG(global, IMC_MCMTR) = IMC_DDR4_TRAINING_MODE | IMC_ECC_ENABLE;
	REG(csr, IOSAV_CH_RANK) = iosav_rank_bits(3);
	REG(csr, 0x704) = 0x100;
	REG(ras, 0x208) = 0x200;
	REG(aux, 0x524) = 0x66;
	count = launches = selections = precharges = neighbor = post = 0;
	broken = timeout = fail_exit = intermittent = false;
	fail = 1u << 17;
}

static void check(bool repair, enum hswep_row_status expected)
{
	assert_int_equal(hswep_row_run(&session, &inventory, &req, repair, &result), expected);
	assert_int_equal(REG(global, IMC_INIT_STATE), REFRESH);
	assert_int_equal(REG(ras, 0x208), 0x200);
	assert_int_equal(REG(csr, 0x704), 0x100);
	assert_int_equal(REG(csr, IOSAV_CH_RANK), iosav_rank_bits(3));
	assert_int_equal(REG(aux, 0x524), 0x66);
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
	check(false, ROW_CANDIDATE);
	req.address.row++;
	check(true, ROW_MISMATCH);
	req.address.row--;
	check(false, ROW_CANDIDATE);
	fail = 4;
	check(true, ROW_MISMATCH);
	setup_dimm(0x40);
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
	assert_int_equal(commands[count - 1], session.mr4);
	init();
	check(false, ROW_CANDIDATE);
	fail_exit = true;
	check(true, ROW_UNSAFE);
	assert_true(result.issued);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_soft),
		cmocka_unit_test(test_comparator),
		cmocka_unit_test(test_target),
		cmocka_unit_test(test_failed_retest),
		cmocka_unit_test(test_recovery),
	};

	return cmocka_run_group_tests(tests, NULL, NULL);
}
