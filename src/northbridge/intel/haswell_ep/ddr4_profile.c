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

static bool matches_dimm_generic(const struct hswep_ddr4_draft_limits *limits,
			 const struct dimm_attr_ddr4_st *dimm)
{
	const bool registered = dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM &&
		dimm->rcd.valid && dimm->ecc_extension;
	const bool unbuffered = dimm->dimm_type == SPD_DDR4_DIMM_TYPE_UDIMM &&
		!dimm->rcd.valid && !dimm->ecc_extension;
	return (registered || unbuffered) && dimm->monolithic && dimm->symmetric_ranks &&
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
		.spacing = 6, .exit_delay = 13,
		.timing_218 = 0x300, .timing_238 = 0x3f, .timing_240 = 0x60,
		.ddrio_11c = 0x08005675,
		/* Individual fields, not complete MR words or RCD vendor policy. */
		.stock_cwl = 16, .stock_mr2_cwl = 0x28,
		.rcd_coarse = 3, .rcd_fine = 57, .rcd_adder = 0, .rcven_rt = 0x53, .rcven_io = 4,
	};
	const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(2400);
	memcpy(result.rank_interval, bin->rank_interval, sizeof(result.rank_interval));
	result.timing_20c = hswep_pack_timing_20c(29, 8);
	const unsigned int max_cl = capid3 & (1u << 19) ? 14 : 24;
	const uint64_t allowed_cas = ((1ull << (max_cl + 1)) - 1) & ~((1ull << 9) - 1);
	if (!ddr4_timing_minima_ratio(timings, HSWEP_DDR_PERIOD_PS, result.ratio,
				      allowed_cas, 18000, &result.timings))
		return HSWEP_DDR4_DRAFT_TIMING;
	*out = result;
	return HSWEP_DDR4_DRAFT_ONLY;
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

/* Additional fields for the read-only RCD prediction. */
static const struct hswep_ddr4_draft bins[] = {
	{
		.mts = 2666,
		.rcd_coarse = 4, .rcd_fine = 71, .rcd_adder = 1,
	}, {
		.mts = 2400,
		.rcd_coarse = 3, .rcd_fine = 57,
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
		if (!matches_dimm_generic(limits, m->dimm) ||
		    m->dimm->dimm_type != modules[0].dimm->dimm_type)
			return HSWEP_DDR4_DRAFT_DIMM;
		if (!valid_spd_crc(m->raw))
			return HSWEP_DDR4_DRAFT_SPD_CRC;
		if (m->dimm->rcd.valid) {
			enum hswep_ddr4_draft_status status =
				collect_rcd(m->raw, ceiling, rcd_policy);
			if (status != HSWEP_DDR4_DRAFT_ONLY)
				return status;
		}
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

	for (size_t i = 0; i < sizeof(bins) / sizeof(bins[0]); i++) {
		struct hswep_ddr4_draft candidate = bins[i];
		const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(candidate.mts);
		if (!bin || bin->mts > ceiling)
			continue;
		if (modules[0].dimm->rcd.valid) {
			struct hswep_ddr4_jedec_timing nominal;
			if (!hswep_ddr4_jedec_timing(&common, bin->mts, limits->max_cl,
						     &nominal) || bin->ratio != nominal.ratio_133)
				continue;
			candidate.timings = nominal.timings;
		} else if (!hswep_udimm_oc_timings(&common, bin, limits->max_cl,
						   &candidate.timings)) {
			continue;
		}
		candidate.ratio = bin->ratio;
		candidate.interval = bin->interval;
		memcpy(candidate.rank_interval, bin->rank_interval, sizeof(candidate.rank_interval));
		candidate.pi_step = bin->pi_step;
		candidate.spacing = bin->spacing;
		candidate.exit_delay = bin->exit_delay;
		candidate.ddrio_11c = bin->ddrio_11c;
		/* Registered DIMMs retain the reference's alternate CWL
		 * in the read-only prediction. OC applies only to UDIMMs. */
		candidate.stock_cwl = modules[0].dimm->rcd.valid && bin->mts == 2666 ?
			18 : bin->cwl;
		candidate.stock_mr2_cwl = ddr4_get_mr2(DDR4_MR2_WR_CRC_DISABLE,
			DDR4_MR2_RTT_WR_OFF, DDR4_MR2_ASR_AUTO, candidate.stock_cwl) & 0x38;
		candidate.rcven_rt = bin->rcven_rt;
		candidate.rcven_io = bin->rcven_io;
		candidate.timing_20c = hswep_pack_timing_20c(bin->recovery, bin->command_gap);
		candidate.timing_218 = 0x300;
		candidate.timing_238 = 0x3f;
		candidate.timing_240 = 0x60;
		candidate.uncore_min = hswep_uncore_floor(candidate.mts);
		candidate.rcd_policy_required = rcd_policy;
		if (!modules[0].dimm->rcd.valid) {
			candidate.rcd_coarse = 0;
			candidate.rcd_fine = 0;
			candidate.rcd_adder = 0;
		}
		*out = candidate;
		return HSWEP_DDR4_DRAFT_ONLY;
	}
	return HSWEP_DDR4_DRAFT_TIMING;
}

static unsigned int ratio_133_for_jedec_rate(unsigned int mts)
{
	switch (mts) {
	case 2133: return 16;
	case 2400: return 18;
	case 2666: return 20;
	case 2933: return 22;
	case 3200: return 24;
	default: return 0;
	}
}

bool hswep_ddr4_jedec_timing(const struct ddr4_spd_timings *common, unsigned int mts,
			    unsigned int max_cl, struct hswep_ddr4_jedec_timing *out)
{
	const unsigned int ratio = ratio_133_for_jedec_rate(mts);
	if (!out || !common || !ratio || max_cl < 9 || max_cl > 24)
		return false;

	const uint64_t allowed_cas = ((1ull << (max_cl + 1)) - 1) & ~((1ull << 9) - 1);
	struct hswep_ddr4_jedec_timing candidate = { .mts = mts, .ratio_133 = ratio };
	if (!ddr4_timing_minima_ratio(common, HSWEP_DDR_PERIOD_PS, ratio, allowed_cas,
				       18000, &candidate.timings))
		return false;
	*out = candidate;
	return true;
}

static const enum hswep_ddr4_apply_phase cold_sequence[] = {
	HSWEP_DDR4_PHASE_CHECK_WINDOWS_AND_TOPOLOGY,
	HSWEP_DDR4_PHASE_PREPARE_TIMING_IMAGES,
	HSWEP_DDR4_PHASE_ARM_SINGLE_RESTART_RECOVERY,
	/* Existing PCU preconditions depend on the written IMC mode/state. */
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

static uint32_t required_evidence(unsigned int mts, bool rdimm)
{
	uint32_t required = HSWEP_DDR4_PROOF_PLATFORM | HSWEP_DDR4_PROOF_TOPOLOGY |
		HSWEP_DDR4_PROOF_PCU_TRANSITION | HSWEP_DDR4_PROOF_TIMING_AND_MRS |
		HSWEP_DDR4_PROOF_DDRIO_TABLES |
		HSWEP_DDR4_PROOF_TRAINING_PROFILE | HSWEP_DDR4_PROOF_COLD_RECOVERY;
	if (rdimm) {
		required |= HSWEP_DDR4_PROOF_RCD_SEQUENCE;
		if (mts > 2400)
			required |= HSWEP_DDR4_PROOF_RCD_CA_LATENCY;
	}
	return required;
}

static void fill_cold_steps(struct hswep_ddr4_apply_plan *out, bool rdimm)
{
	for (size_t i = 0; i < sizeof(cold_sequence) / sizeof(cold_sequence[0]); i++) {
		if (!rdimm && cold_sequence[i] == HSWEP_DDR4_PHASE_RCD_BEFORE_CKE)
			continue;
		if (cold_sequence[i] == HSWEP_DDR4_PHASE_PROGRAM_IMC_GEOMETRY)
			out->first_mutation = out->step_count;
		out->steps[out->step_count++] = cold_sequence[i];
	}
}

enum hswep_ddr4_apply_status hswep_ddr4_build_dry_plan(
	unsigned int mts, enum spd_dimm_type_ddr4 type, uint32_t evidence,
	struct hswep_ddr4_apply_plan *out)
{
	if (!out)
		return HSWEP_DDR4_APPLY_INVALID;
	*out = (struct hswep_ddr4_apply_plan) { 0 };
	const bool stock_only = mts == 2800 || mts == 3000;
	if ((!ratio_133_for_jedec_rate(mts) && !stock_only) || mts <= 2133)
		return HSWEP_DDR4_APPLY_INVALID;

	const bool rdimm = type == SPD_DDR4_DIMM_TYPE_RDIMM;
	if (!rdimm && type != SPD_DDR4_DIMM_TYPE_UDIMM)
		return HSWEP_DDR4_APPLY_INVALID;
	out->missing = required_evidence(mts, rdimm) & ~evidence;
	/* Nominal stock rate labels do not establish an IMC/PHY profile. */
	if (mts > 2666)
		out->missing |= HSWEP_DDR4_MISSING_STOCK_RATE_PROFILE;
	if (stock_only)
		out->missing |= HSWEP_DDR4_NON_JEDEC_STOCK_CANDIDATE;
	if (out->missing)
		return HSWEP_DDR4_APPLY_INCOMPLETE;

	fill_cold_steps(out, rdimm);
	return HSWEP_DDR4_APPLY_DRY_ONLY;
}
