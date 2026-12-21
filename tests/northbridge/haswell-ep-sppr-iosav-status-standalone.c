/* SPDX-License-Identifier: GPL-2.0-only */

#include <assert.h>
#include <northbridge/intel/haswell_ep/sppr_iosav_status.h>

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
	return 0;
}
