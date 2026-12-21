/* SPDX-License-Identifier: GPL-2.0-only */

#include <string.h>
#include "ddr4_profile.h"

static bool matches_dimm(const struct dimm_attr_ddr4_st *dimm)
{
	static const char part[] = "MTA36ASF2G72PZ-2G3B1";

	return dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM && dimm->rcd.valid &&
		dimm->ecc_extension && dimm->monolithic && dimm->symmetric_ranks &&
		!dimm->sdram_width && dimm->ranks == 2 && dimm->size_mb == 16384 &&
		!memcmp(dimm->part_number, part, sizeof(part) - 1);
}

static bool valid_spd_crc(const uint8_t *raw)
{
	for (unsigned int i = 0; i < 256; i += 128)
		if (ddr_crc16(raw + i, 126) != (raw[i + 126] | (raw[i + 127] << 8)))
			return false;
	return true;
}

static bool matches_platform(uint32_t cpuid, uint32_t capid1, uint32_t capid3,
			     uint32_t uncore_limit)
{
	const unsigned int min = (uncore_limit >> 8) & 0x7f;
	const unsigned int max = uncore_limit & 0x7f;

	/* Eligibility for this prediction, never permission to exceed the SKU limit. */
	return cpuid == 0x306f2 && capid1 != UINT32_MAX && capid3 != UINT32_MAX &&
		((capid1 >> 26) & 0xf) == 8 && !(capid3 & ((1u << 13) | (1u << 3))) &&
		min >= 12 && max >= min && uncore_limit != UINT32_MAX;
}

enum hswep_ddr4_draft_status hswep_ddr4_2400_calculate(
	const struct dimm_attr_ddr4_st *dimm, const uint8_t raw[SPD_SIZE_MAX_DDR4],
	const struct ddr4_spd_timings *timings, uint32_t cpuid, uint32_t capid1,
	uint32_t capid3, uint32_t uncore_limit, struct hswep_ddr4_2400_draft *out)
{
	if (!dimm || !raw || !timings || !out)
		return HSWEP_DDR4_DRAFT_INPUT;
	if (!matches_platform(cpuid, capid1, capid3, uncore_limit))
		return HSWEP_DDR4_DRAFT_PLATFORM;
	if (!matches_dimm(dimm))
		return HSWEP_DDR4_DRAFT_DIMM;
	if (!valid_spd_crc(raw))
		return HSWEP_DDR4_DRAFT_SPD_CRC;
	const uint16_t rcd_id = (raw[134] << 8) | (raw[133] & 0x7f);
	/* AAX99018 FFE582CE: ordinary RDIMM inventory excludes B304
	 * revision zero before initial RCWs. Passing this exclusion does
	 * not prove the separate runtime DIMM gate or vendor RCWs.
	 */
	if (rcd_id == 0xb304 && raw[135] == 0)
		return HSWEP_DDR4_DRAFT_RCD_REV_ZERO;
	if ((raw[131] >> 4) != 1 || raw[133] != 4 || rcd_id != 0xb304 || raw[135] != 0x10)
		return HSWEP_DDR4_DRAFT_RCD;

	struct hswep_ddr4_2400_draft result = {
		/* AAX99018 selected index 0Ch, ordinary DDR4. See FFDF5A1C,
		 * FFDFC9B4, FFDF58DC, FFDF5940, FFDF5968 and FFDF5AC0. */
		.ratio = 18, .reference = 0, .interval = 600, .pi_step = 7,
		.spacing = 6, .exit_delay = 13, .rank_interval = { 100, 134, 140 },
		.timing_218 = 0x300, .timing_238 = 0x3f, .timing_240 = 0x60,
		.ddrio_11c = 0x08005675,
		/* Individual fields, not complete MR words or RCD vendor policy. */
		.stock_cwl = 16, .stock_mr2_cwl = 0x28,
		.rcd_coarse = 3, .rcd_fine = 57, .rcd_adder = 0, .rcven_rt = 0x53, .rcven_io = 4,
	};
	result.timing_20c = hswep_pack_timing_20c(29, 8);
	const unsigned int max_cl = capid3 & (1u << 19) ? 14 : 24;
	const uint64_t allowed_cas = ((1ull << (max_cl + 1)) - 1) & ~((1ull << 9) - 1);
	if (!ddr4_timing_minima_ratio(timings, HSWEP_DDR_PERIOD_PS, result.ratio,
				      allowed_cas, 18000, &result.timings))
		return HSWEP_DDR4_DRAFT_TIMING;
	*out = result;
	return HSWEP_DDR4_DRAFT_ONLY;
}
