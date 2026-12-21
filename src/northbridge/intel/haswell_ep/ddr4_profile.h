/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_DDR4_PROFILE_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_DDR4_PROFILE_H

#include <device/dram/ddr4.h>

/* Two transfers per clock at the 133 1/3 MHz reference. */
#define HSWEP_DDR_PERIOD_PS 15000u

static inline uint8_t hswep_pack_timing_20c(unsigned int recovery, unsigned int command_gap)
{
	/* AAX99018 FFE5EDDB and FFE5E02B (mode 1): saturate both fields. */
	return (recovery > 31 ? 31 : recovery) | ((command_gap > 7 ? 7 : command_gap) << 5);
}

struct hswep_ddr4_2400_draft {
	struct ddr4_cycle_minima timings;
	uint32_t ddrio_11c;
	uint16_t interval, timing_218;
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

#endif
