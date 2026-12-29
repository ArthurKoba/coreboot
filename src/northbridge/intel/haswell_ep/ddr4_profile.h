/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_DDR4_PROFILE_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_DDR4_PROFILE_H

#include <device/dram/ddr4.h>

/* Two transfers per clock at the 133 1/3 MHz reference. */
#define HSWEP_DDR_PERIOD_PS 15000u

/* AAX99018 FFE11700 rounds DRAM CK up to a 100 MHz uncore ratio. */
static inline unsigned int hswep_uncore_floor(unsigned int mts)
{
	return (mts + 199) / 200;
}

static inline uint8_t hswep_pack_timing_20c(unsigned int recovery, unsigned int command_gap)
{
	/* AAX99018 FFE5EDDB and FFE5E02B (mode 1): saturate both fields. */
	return (recovery > 31 ? 31 : recovery) | ((command_gap > 7 ? 7 : command_gap) << 5);
}

/* Family 0, DDR4. The PCU, scheduler, PHY and training use the same bin. */
struct hswep_ddr4_bin {
	uint16_t mts, interval;
	uint8_t ratio, cwl, pi_step, spacing, exit_delay, recovery, command_gap;
	uint8_t rcven_rt, rcven_io;
	uint32_t ddrio_11c;
	uint8_t rank_interval[3]; /* FFDF5AC0, 2/4/8 Gbit devices */
};

const struct hswep_ddr4_bin *hswep_ddr4_bin_for_rate(unsigned int mts);
bool hswep_udimm_oc_timings(const struct ddr4_spd_timings *common,
	const struct hswep_ddr4_bin *bin, unsigned int max_cl, struct ddr4_cycle_minima *out);

/* AAX99018 FFE11589: only DMFC code 8 has no frequency ceiling. */
static inline unsigned int hswep_ddr4_oc_ceiling(uint32_t capid1, uint32_t limit)
{
	const unsigned int min = (limit >> 8) & 0x7f;
	const unsigned int max = limit & 0x7f;

	if (((capid1 >> 26) & 0xf) != 8 || limit == UINT32_MAX ||
	    min > max || max < hswep_uncore_floor(2400))
		return 0;
	return max >= hswep_uncore_floor(2666) ? 2666 : 2400;
}

struct hswep_ddr4_2400_draft {
	struct ddr4_cycle_minima timings;
	uint32_t ddrio_11c;
	uint16_t interval, timing_218;
	uint8_t ratio, reference, pi_step, spacing, exit_delay, timing_20c;
	uint8_t timing_238, timing_240, rank_interval[3];
	uint8_t stock_cwl, stock_mr2_cwl, rcd_coarse, rcd_fine, rcd_adder, rcven_rt, rcven_io;
};

/* Caller supplies a controller/topology policy, not a DIMM part-number lookup. */
struct hswep_ddr4_draft_limits {
	uint16_t ceiling_mts;
	uint8_t max_cl;
	uint8_t rank_mask; /* bit number is the actual rank count */
	uint8_t device_width_mask; /* bit number is the decoded SPD width code */
};

struct hswep_ddr4_draft_module {
	const struct dimm_attr_ddr4_st *dimm;
	const uint8_t *raw; /* both SPD CRC blocks must be available */
	const struct ddr4_spd_timings *timings;
};

enum hswep_ddr4_draft_rcd {
	HSWEP_DDR4_RCD_B304_NEEDS_VENDOR_PRE = 1u << 0,
	HSWEP_DDR4_RCD_OTHER_NEEDS_POLICY = 1u << 1,
};

struct hswep_ddr4_draft {
	struct ddr4_cycle_minima timings;
	uint32_t ddrio_11c, rcd_policy_required;
	uint16_t mts, interval, timing_218;
	uint8_t uncore_min;
	uint8_t ratio, reference, pi_step, spacing, exit_delay, timing_20c;
	uint8_t timing_238, timing_240, rank_interval[3];
	uint8_t stock_cwl, stock_mr2_cwl, rcd_coarse, rcd_fine, rcd_adder, rcven_rt, rcven_io;
};

/* A successful calculation is not an applied or programmable profile. */
enum hswep_ddr4_draft_status {
	HSWEP_DDR4_DRAFT_INPUT,
	HSWEP_DDR4_DRAFT_PLATFORM,
	HSWEP_DDR4_DRAFT_DIMM,
	HSWEP_DDR4_DRAFT_SPD_CRC,
	HSWEP_DDR4_DRAFT_RCD,
	HSWEP_DDR4_DRAFT_RCD_REV_ZERO,
	HSWEP_DDR4_DRAFT_TIMING,
	HSWEP_DDR4_DRAFT_ONLY,
};

enum hswep_ddr4_draft_status hswep_ddr4_2400_calculate(
	const struct dimm_attr_ddr4_st *dimm, const uint8_t raw[SPD_SIZE_MAX_DDR4],
	const struct ddr4_spd_timings *timings, uint32_t cpuid, uint32_t capid1,
	uint32_t capid3, uint32_t uncore_limit, struct hswep_ddr4_2400_draft *out);
enum hswep_ddr4_draft_status hswep_ddr4_calculate_draft(
	const struct hswep_ddr4_draft_limits *limits,
	const struct hswep_ddr4_draft_module *modules, size_t count,
	struct hswep_ddr4_draft *out);

/* Nominal JEDEC timing only. ratio_133 is arithmetic, not a PCU request. */
struct hswep_ddr4_jedec_timing {
	struct ddr4_cycle_minima timings;
	uint16_t mts;
	uint8_t ratio_133;
};

bool hswep_ddr4_jedec_timing(const struct ddr4_spd_timings *common, unsigned int mts,
			    unsigned int max_cl, struct hswep_ddr4_jedec_timing *out);

/* Evidence refers to the same CPU, DIMM population and requested rate.
 * These are inputs to a dry plan, not an activation API.
 */
enum hswep_ddr4_apply_evidence {
	HSWEP_DDR4_PROOF_PLATFORM = 1u << 0,
	HSWEP_DDR4_PROOF_TOPOLOGY = 1u << 1,
	HSWEP_DDR4_PROOF_PCU_TRANSITION = 1u << 2,
	HSWEP_DDR4_PROOF_TIMING_AND_MRS = 1u << 3,
	HSWEP_DDR4_PROOF_DDRIO_TABLES = 1u << 4,
	HSWEP_DDR4_PROOF_RCD_SEQUENCE = 1u << 5,
	HSWEP_DDR4_PROOF_TRAINING_PROFILE = 1u << 6,
	HSWEP_DDR4_PROOF_COLD_RECOVERY = 1u << 7,
	HSWEP_DDR4_PROOF_RCD_CA_LATENCY = 1u << 8,
	HSWEP_DDR4_MISSING_STOCK_RATE_PROFILE = 1u << 9,
	HSWEP_DDR4_NON_JEDEC_STOCK_CANDIDATE = 1u << 10,
};

enum hswep_ddr4_apply_phase {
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
	HSWEP_DDR4_PHASE_CKE, /* Also finish RCD programming on registered DIMMs. */
	HSWEP_DDR4_PHASE_DRAM_MRS_AND_ZQ,
	HSWEP_DDR4_PHASE_RX_CALIBRATION_AND_POST_PHY,
	HSWEP_DDR4_PHASE_RCVEN_START,
	HSWEP_DDR4_APPLY_PHASE_COUNT,
};

struct hswep_ddr4_apply_plan {
	uint32_t missing;
	enum hswep_ddr4_apply_phase steps[HSWEP_DDR4_APPLY_PHASE_COUNT];
	size_t step_count;
	size_t first_mutation; /* Steps before this permit same-boot fallback. */
};

enum hswep_ddr4_apply_status {
	HSWEP_DDR4_APPLY_INVALID,
	HSWEP_DDR4_APPLY_INCOMPLETE,
	HSWEP_DDR4_APPLY_DRY_ONLY,
};

enum hswep_ddr4_apply_status hswep_ddr4_build_dry_plan(
	unsigned int mts, enum spd_dimm_type_ddr4 type, uint32_t evidence,
	struct hswep_ddr4_apply_plan *out);

#endif
