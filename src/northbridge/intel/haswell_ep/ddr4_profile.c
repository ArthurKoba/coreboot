/* SPDX-License-Identifier: GPL-2.0-only */

#include "ddr4_profile.h"

static bool matches_dimm(const struct hswep_ddr4_draft_limits *limits,
			 const struct dimm_attr_ddr4_st *dimm)
{
	return dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM && dimm->rcd.valid &&
		dimm->ecc_extension && dimm->monolithic && dimm->symmetric_ranks &&
		dimm->sdram_width < 8 && dimm->ranks > 0 && dimm->ranks < 8 &&
		(limits->device_width_mask & (1u << dimm->sdram_width)) &&
		(limits->rank_mask & (1u << dimm->ranks));
}

static bool valid_spd_crc(const uint8_t *raw)
{
	for (unsigned int i = 0; i < 256; i += 128)
		if (ddr_crc16(raw + i, 126) != (raw[i + 126] | (raw[i + 127] << 8)))
			return false;
	return true;
}

static enum hswep_ddr4_draft_status collect_rcd(const uint8_t *raw,
					       unsigned int *ceiling, uint32_t *policy)
{
	const uint16_t id = (raw[134] << 8) | (raw[133] & 0x7f);
	const unsigned int generation = raw[131] >> 4;

	/* AAX99018 FFE582CE excludes B304 revision zero for ordinary RDIMM.
	 * Passing the exclusion never proves a vendor's command sequence.
	 */
	if (id == 0xb304 && raw[135] == 0)
		return HSWEP_DDR4_DRAFT_RCD_REV_ZERO;
	if (!(raw[134] & 0x7f) || (raw[134] & 0x7f) == 0x7f ||
	    raw[135] == 0xff || generation > 1)
		return HSWEP_DDR4_DRAFT_RCD;

	*policy |= id == 0xb304 ? HSWEP_DDR4_RCD_B304_NEEDS_VENDOR_PRE :
		HSWEP_DDR4_RCD_OTHER_NEEDS_POLICY;
	/* Conservative draft ceiling, not a claim about a chip's supported rates. */
	if (generation == 0 && *ceiling > 2400)
		*ceiling = 2400;
	return HSWEP_DDR4_DRAFT_ONLY;
}

static const struct hswep_ddr4_draft bins[] = {
	/* AAX99018 ordinary DDR4 indices 0Eh and 0Ch. These are isolated
	 * field values, not complete IMC, PHY, MRS or RCD profiles.
	 */
	{
		.mts = 2666, .ratio = 20, .interval = 667, .pi_step = 6, .spacing = 7,
		.exit_delay = 14, .rank_interval = { 112, 149, 155 },
		.timing_218 = 0x300, .timing_238 = 0x3f, .timing_240 = 0x60,
		.ddrio_11c = 0x08005675, .stock_cwl = 18, .stock_mr2_cwl = 0x30,
		.rcd_coarse = 4, .rcd_fine = 71, .rcd_adder = 1, .rcven_rt = 0x53, .rcven_io = 6,
	},
	{
		.mts = 2400, .ratio = 18, .interval = 600, .pi_step = 7, .spacing = 6,
		.exit_delay = 13, .rank_interval = { 100, 134, 140 },
		.timing_218 = 0x300, .timing_238 = 0x3f, .timing_240 = 0x60,
		.ddrio_11c = 0x08005675, .stock_cwl = 16, .stock_mr2_cwl = 0x28,
		.rcd_coarse = 3, .rcd_fine = 57, .rcd_adder = 0, .rcven_rt = 0x53, .rcven_io = 4,
	},
};

static enum hswep_ddr4_draft_status collect_modules(
	const struct hswep_ddr4_draft_limits *limits,
	const struct hswep_ddr4_draft_module *modules, size_t count,
	struct ddr4_spd_timings *common, unsigned int *ceiling, uint32_t *rcd_policy)
{
	for (size_t i = 0; i < count; i++) {
		const struct hswep_ddr4_draft_module *m = &modules[i];
		if (!m->dimm || !m->raw || !m->timings)
			return HSWEP_DDR4_DRAFT_INPUT;
		if (!matches_dimm(limits, m->dimm))
			return HSWEP_DDR4_DRAFT_DIMM;
		if (!valid_spd_crc(m->raw))
			return HSWEP_DDR4_DRAFT_SPD_CRC;
		enum hswep_ddr4_draft_status status = collect_rcd(m->raw, ceiling, rcd_policy);
		if (status != HSWEP_DDR4_DRAFT_ONLY)
			return status;
		if (!i)
			*common = *m->timings;
		else if (!ddr4_merge_timings(common, m->timings))
			return HSWEP_DDR4_DRAFT_TIMING;
	}
	return HSWEP_DDR4_DRAFT_ONLY;
}

enum hswep_ddr4_draft_status hswep_ddr4_calculate_draft(
	const struct hswep_ddr4_draft_limits *limits,
	const struct hswep_ddr4_draft_module *modules, size_t count,
	struct hswep_ddr4_draft *out)
{
	if (!limits || !modules || !out || !count || count > 4)
		return HSWEP_DDR4_DRAFT_INPUT;
	if (limits->ceiling_mts < 2400 || limits->max_cl < 9 || limits->max_cl > 24)
		return HSWEP_DDR4_DRAFT_PLATFORM;

	struct ddr4_spd_timings common;
	unsigned int ceiling = limits->ceiling_mts;
	uint32_t rcd_policy = 0;
	enum hswep_ddr4_draft_status status = collect_modules(limits, modules, count,
							     &common, &ceiling, &rcd_policy);
	if (status != HSWEP_DDR4_DRAFT_ONLY)
		return status;

	const uint64_t allowed_cas = ((1ull << (limits->max_cl + 1)) - 1) & ~((1ull << 9) - 1);
	for (size_t i = 0; i < sizeof(bins) / sizeof(bins[0]); i++) {
		struct hswep_ddr4_draft candidate = bins[i];
		if (candidate.mts > ceiling ||
		    !ddr4_timing_minima_ratio(&common, HSWEP_DDR_PERIOD_PS, candidate.ratio,
					       allowed_cas, 18000, &candidate.timings))
			continue;
		candidate.timing_20c = hswep_pack_timing_20c(candidate.mts == 2666 ? 32 : 29, 8);
		candidate.rcd_policy_required = rcd_policy;
		*out = candidate;
		return HSWEP_DDR4_DRAFT_ONLY;
	}
	return HSWEP_DDR4_DRAFT_TIMING;
}
