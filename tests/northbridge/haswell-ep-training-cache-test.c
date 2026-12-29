/* SPDX-License-Identifier: GPL-2.0-only */

#include <mrc_cache.h>
#include <northbridge/intel/haswell_ep/raminit_internal.h>
#include <northbridge/intel/haswell_ep/training_cache.h>
#include <southbridge/intel/wellsburg/pm.h>
#include <string.h>
#include <tests/test.h>

static struct hswep_spd_inventory inventory;
static struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
static struct hswep_memory_caps caps;
static struct hswep_rcven_config cfg;
static const struct ddr4_rcd rcd = { .valid = true };
static uint32_t global[1024], csr[1024], aux[1024], phy[2][1024], mr[HSWEP_CHANNELS][7];
static uint32_t storage[2048], version;
static size_t bytes;
static bool marker;
static unsigned int saves, probes;
static enum hswep_wl_status probe_result;

void udelay(unsigned int usecs)
{
}

bool wellsburg_arm_dram_reset(bool requested)
{
	marker = requested && !marker;
	return marker;
}

void *mrc_cache_current_mmap_leak(int type, uint32_t rev, size_t *size)
{
	assert_int_equal(type, MRC_TRAINING_DATA);
	*size = bytes;
	return bytes && rev == version ? storage : NULL;
}

int mrc_cache_stash_data(int type, uint32_t rev, const void *data, size_t size)
{
	assert_int_equal(type, MRC_TRAINING_DATA);
	assert_true(size <= sizeof(storage));
	if (saves)
		assert_memory_equal(storage, data, size);
	memcpy(storage, data, size);
	bytes = size;
	version = rev;
	saves++;
	return 0;
}

enum hswep_wl_status hswep_probe_ranks(const struct hswep_rcven_config *c,
	unsigned int ch, bool invert, struct hswep_rank_probe *probe)
{
	assert_int_equal(ch, 3);
	assert_ptr_equal(c, &cfg);
	memset(probe, 0, sizeof(*probe));
	probes++;
	return probe_result;
}

static bool prepare(void)
{
	return hswep_prepare_training_cache(slots, &inventory, &caps, 0x306f2, 1, 8, mr);
}

static void init(void)
{
	memset(&inventory, 0, sizeof(inventory));
	memset(phy, 0, sizeof(phy));
	memset(mr, 0, sizeof(mr));
	bytes = saves = probes = 0;
	probe_result = WL_COMPLETE;
	marker = false;
	inventory.scan_complete = inventory.timing_constraints_valid = true;
	inventory.count = 1;
	inventory.candidate_mts = 2133;
	struct hswep_spd_endpoint *ep = &inventory.endpoint[1][4];
	ep->valid = ep->geometry_valid = true;
	ep->timing_status = SPD_STATUS_OK;
	ep->result = HSWEP_SMBUS_OK;
	ep->dimm.dimm_type = SPD_DDR4_DIMM_TYPE_RDIMM;
	ep->dimm.rcd.valid = true;
	ep->dimm.ranks = 2;
	ep->dimm.ecc_extension = true;
	slots[3][0].dimm = &ep->dimm;
	slots[3][0].state = HSWEP_SLOT_POPULATED;
	cfg.channel_mask = 8;
	cfg.global = global;
	cfg.channel[3].csr = csr;
	cfg.channel[3].aux = aux;
	cfg.channel[3].ddrio.rcd = &rcd;
	cfg.channel[3].ddrio.ranks = 2;
	cfg.channel[3].ddrio.ecc = true;
	cfg.channel[3].ddrio.device_width = 4;
	cfg.channel[3].ddrio.group[0] = phy[0];
	cfg.channel[3].ddrio.group[1] = phy[1];
	global[IMC_INIT_STATE / 4] = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE;
	assert_true(prepare());
}

static void seed(void)
{
	phy[1][0x544 / 4] = 0x123400;
	phy[0][0x200 / 4] = 0x284912;
	phy[0][0x2dc / 4] = 62 << 13;
	phy[0][0x260 / 4] = 63 * 0x41041;
	csr[0x20c / 4] = 0x2a5;
	hswep_capture_training(&cfg);
	assert_int_equal(saves, 0);
	hswep_stash_training();
	hswep_stash_training();
	assert_int_equal(saves, 1);
}

static void test_restore(void **state)
{
	init();
	assert_int_equal(hswep_restore_training(&cfg), CACHE_MISS);
	seed();
	assert_true(prepare());
	phy[0][0x200 / 4] = 0x81000000;
	phy[0][0x2dc / 4] = 1 << 13;
	phy[0][0x260 / 4] = 0xab000000;
	phy[1][0x544 / 4] = 0x80000001;
	csr[0x20c / 4] = 0xb7;
	assert_int_equal(hswep_restore_training(&cfg), CACHE_RESTORED);
	assert_int_equal(probes, 1);
	assert_int_equal(phy[0][0x200 / 4], 0x81284912);
	assert_int_equal(phy[0][0x260 / 4], 0xab000000 | (2 * 0x41041));
	assert_int_equal(phy[0][0x2dc / 4], 1 << 13);
	assert_int_equal(global[IMC_INIT_STATE / 4],
			 IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE);
	assert_int_equal(phy[1][0x544 / 4], 0x80123401);
	assert_int_equal(csr[0x20c / 4], 0x2b7);
	hswep_stash_training();
	assert_int_equal(saves, 2);
}

static void test_udimm_restore(void **state)
{
	init();
	struct hswep_spd_endpoint *ep = &inventory.endpoint[1][4];
	ep->dimm.dimm_type = SPD_DDR4_DIMM_TYPE_UDIMM;
	ep->dimm.rcd.valid = false;
	ep->dimm.ranks = 1;
	ep->dimm.sdram_width = 1;
	ep->dimm.ecc_extension = false;
	cfg.channel[3].ddrio.rcd = NULL;
	cfg.channel[3].ddrio.ranks = 1;
	cfg.channel[3].ddrio.ecc = false;
	cfg.channel[3].ddrio.device_width = 8;
	assert_true(prepare());
	aux[RCVEN_RANK_RT / 4] = 0x1234;
	aux[RCVEN_RANK_IO / 4] = 0x56;
	phy[1][0x4dc / 4] = UINT32_MAX;
	seed();
	assert_true(prepare());
	aux[RCVEN_RANK_RT / 4] = 0xab00;
	aux[RCVEN_RANK_IO / 4] = 0xc0;
	phy[0][0x200 / 4] = 0;
	phy[0][0x204 / 4] = 0x123456;
	phy[1][0x440 / 4] = 0x876543;
	assert_int_equal(hswep_restore_training(&cfg), CACHE_RESTORED);
	assert_int_equal(probes, 1);
	assert_int_equal(aux[RCVEN_RANK_RT / 4], 0xab34);
	assert_int_equal(aux[RCVEN_RANK_IO / 4], 0xc6);
	assert_int_equal(phy[0][0x200 / 4], 0x284912);
	assert_int_equal(phy[0][0x204 / 4], 0x123456);
	assert_int_equal(phy[1][0x440 / 4], 0x876543);
}

static void test_dual_udimm_restore(void **state)
{
	init();
	struct hswep_spd_endpoint *ep = &inventory.endpoint[1][4];
	ep->dimm.dimm_type = SPD_DDR4_DIMM_TYPE_UDIMM;
	ep->dimm.rcd.valid = false;
	ep->dimm.sdram_width = 1;
	ep->dimm.rank1_mapping_valid = true;
	if (!CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4)) {
		assert_false(prepare());
		return;
	}
	cfg.channel[3].ddrio.rcd = NULL;
	cfg.channel[3].ddrio.device_width = 8;
	assert_true(prepare());
	phy[0][0x204 / 4] = 0x456789;
	seed();
	assert_true(prepare());
	phy[0][0x204 / 4] = 0;
	phy[1][0x544 / 4] = 0;
	assert_int_equal(hswep_restore_training(&cfg), CACHE_RESTORED);
	assert_int_equal(phy[0][0x204 / 4], 0x456789);
	assert_int_equal(phy[1][0x544 / 4], 0x123400);
	ep->raw[131] ^= 1;
	assert_true(prepare());
	assert_int_equal(hswep_restore_training(&cfg), CACHE_MISS);
}

static void test_invalidate(void **state)
{
	init();
	seed();
	inventory.endpoint[1][4].raw[325] ^= 1;
	assert_true(prepare());
	assert_int_equal(hswep_restore_training(&cfg), CACHE_MISS);
	inventory.endpoint[1][4].raw[325] ^= 1;
	mr[3][3] = 1;
	assert_true(prepare());
	assert_int_equal(hswep_restore_training(&cfg), CACHE_MISS);
	mr[3][3] = 0;
	assert_true(prepare());
	bytes--;
	assert_int_equal(hswep_restore_training(&cfg), CACHE_MISS);
	assert_false(marker);
	assert_int_equal(probes, 0);
	inventory.candidate_mts = 2400;
	assert_false(prepare());
	inventory.candidate_mts = 2133;
	inventory.endpoint[1][4].dimm.ecc_extension = false;
	assert_false(prepare());
}

static void test_retry_once(void **state)
{
	init();
	seed();
	probe_result = WL_MISSED;
	assert_int_equal(hswep_restore_training(&cfg), CACHE_FAILED);
	assert_true(marker);
	hswep_stash_training();
	assert_int_equal(saves, 1);
	assert_true(prepare());
	assert_int_equal(hswep_restore_training(&cfg), CACHE_MISS);
	assert_false(marker);
	assert_int_equal(probes, 1);
}

int main(void)
{
	const struct CMUnitTest tests[] = {
		cmocka_unit_test(test_restore),
		cmocka_unit_test(test_udimm_restore),
		cmocka_unit_test(test_dual_udimm_restore),
		cmocka_unit_test(test_invalidate),
		cmocka_unit_test(test_retry_once),
	};
	return cmocka_run_group_tests(tests, NULL, NULL);
}
