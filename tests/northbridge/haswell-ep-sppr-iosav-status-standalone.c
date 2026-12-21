/* SPDX-License-Identifier: GPL-2.0-only */

#include <assert.h>
#include <northbridge/intel/haswell_ep/sppr_iosav_fifo.h>
#include <northbridge/intel/haswell_ep/sppr_iosav_status.h>

static void test_fifo(void)
{
	struct hswep_sppr_iosav_fifo fifo;

	/* Previously recorded ordinary MR4 training entry. */
	assert(hswep_sppr_iosav_pack_fifo(0, 0x400, 4, 8, 63, &fifo));
	assert(fifo.word0 == 0x04000400 && fifo.word1 == 0xbf0083fe);
	/* Distinguish the three high address bits without inferring an ACT opcode. */
	assert(hswep_sppr_iosav_pack_fifo(0, 0xc000, 6, 8, 63, &fifo));
	assert(fifo.word0 == 0x0600c000 && fifo.word1 == 0xbf0083fe);
	assert(hswep_sppr_iosav_pack_fifo(9, 0x10000, 0, 15, 63, &fifo));
	assert(fifo.word0 == 0x00010000 && fifo.word1 == 0xbf00f1ff);
	assert(!hswep_sppr_iosav_pack_fifo(0, 0x20000, 0, 8, 63, &fifo));
	assert(!hswep_sppr_iosav_pack_fifo(10, 0, 0, 8, 63, &fifo));
	assert(!hswep_sppr_iosav_pack_fifo(0, 0, 16, 8, 63, &fifo));
	assert(!hswep_sppr_iosav_pack_fifo(0, 0, 0, 7, 63, &fifo));
	assert(!hswep_sppr_iosav_pack_fifo(0, 0, 0, 8, 64, &fifo));
	assert(!hswep_sppr_iosav_pack_fifo(0, 0, 0, 8, 63, 0));
}

int main(void)
{
	struct hswep_sppr_iosav_observer obs;
	const uint32_t target = 1u << 19;
	const uint32_t other = 1u << 18;

	assert(!hswep_sppr_iosav_begin(&obs, 4, 0, target));
	assert(!hswep_sppr_iosav_begin(&obs, 3, 5, target));
	assert(!hswep_sppr_iosav_begin(&obs, 3, 0, UINT32_MAX));
	assert(hswep_sppr_iosav_sample(&obs, 0, target) == HSWEP_SPPR_IOSAV_UNKNOWN);

	assert(hswep_sppr_iosav_begin(&obs, 3, 0, target | other));
	assert(hswep_sppr_iosav_sample(&obs, 5, target) == HSWEP_SPPR_IOSAV_PENDING);
	assert(hswep_sppr_iosav_sample(&obs, 0, target) == HSWEP_SPPR_IOSAV_STALE_READY);
	assert(hswep_sppr_iosav_sample(&obs, 0, other) == HSWEP_SPPR_IOSAV_PENDING);
	assert(hswep_sppr_iosav_sample(&obs, 4, target) == HSWEP_SPPR_IOSAV_PENDING);
	assert(hswep_sppr_iosav_sample(&obs, 0, target) == HSWEP_SPPR_IOSAV_ENGINE_COMPLETE);

	assert(hswep_sppr_iosav_begin(&obs, 3, 0, other));
	assert(hswep_sppr_iosav_sample(&obs, 0, target) == HSWEP_SPPR_IOSAV_ENGINE_COMPLETE);
	assert(hswep_sppr_iosav_sample(&obs, UINT32_MAX, target) == HSWEP_SPPR_IOSAV_UNKNOWN);
	assert(hswep_sppr_iosav_sample(&obs, 0, target) == HSWEP_SPPR_IOSAV_UNKNOWN);
	test_fifo();
	return 0;
}
