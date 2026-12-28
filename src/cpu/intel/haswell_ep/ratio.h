/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef CPU_INTEL_HASWELL_EP_RATIO_H
#define CPU_INTEL_HASWELL_EP_RATIO_H

#include <cpu/intel/msr.h>
#include <cpu/x86/msr.h>

/* Intel SDM Vol. 4, Xeon E5 v3 (06_3F). */
#define MSR_FLEX_RATIO			0x194
#define MSR_TURBO_RATIO_LIMIT		0x1ad
#define MSR_TURBO_RATIO_LIMIT2		0x1af
#define TURBO_RATIO_PROGRAMMABLE	(1u << 28)
#define TURBO_RATIO_OVERRIDE		(1ull << 63)

enum hswep_ratio_mode {
	HSWEP_RATIO_STOCK = 0,
	HSWEP_RATIO_TURBO = 1,
	HSWEP_RATIO_PLUS_ONE = 2,
	HSWEP_RATIO_DEFAULT, /* No console override. */
};

static inline unsigned int hswep_base_ratio(void)
{
	return (rdmsr(MSR_PLATFORM_INFO).lo >> 8) & 0xff;
}

static inline unsigned int hswep_oc_bins(void)
{
	return (rdmsr(MSR_FLEX_RATIO).lo >> 17) & 7;
}

static inline void hswep_request_ratio(unsigned int ratio)
{
	msr_unset_and_set(IA32_PERF_CTL, 0xff00, ratio << 8);
}

struct hswep_ratio_info {
	unsigned int base, turbo, bins;
	bool programmable, override_active;
};

static inline struct hswep_ratio_info hswep_ratio_info(void)
{
	return (struct hswep_ratio_info) {
		.base = hswep_base_ratio(),
		.turbo = rdmsr(MSR_TURBO_RATIO_LIMIT).lo & 0xff,
		.bins = hswep_oc_bins(),
		.programmable = rdmsr(MSR_PLATFORM_INFO).lo & TURBO_RATIO_PROGRAMMABLE,
		.override_active = msr_read(MSR_TURBO_RATIO_LIMIT2) & TURBO_RATIO_OVERRIDE,
	};
}

void hswep_configure_ratio(void);

#endif
