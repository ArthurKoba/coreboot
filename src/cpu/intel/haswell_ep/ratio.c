/* SPDX-License-Identifier: GPL-2.0-only */

#include <cbmem.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <cpu/cpu.h>
#include <cpu/intel/turbo.h>
#include <cpu/x86/tsc.h>
#include <delay.h>
#include <option.h>
#include "ratio.h"

#define MSR_CORE_THREAD_COUNT	0x35
#define IA32_THERM_STATUS	0x19c
#define THERM_READING_VALID	(1u << 31)
#define THERM_ACTIVE		(1u << 0)
#define BIN_MHZ			100
#define HALF_BIN_MHZ		(BIN_MHZ / 2)

/* Count delivered clocks on the BSP, including any PCU throttling.
 * Discard the transition and scale both deltas equally for IA32 division.
 */
static unsigned int measure_ratio(unsigned int target)
{
	if (((rdmsr(IA32_PERF_CTL).lo >> 8) & 0xff) != target) {
		printk(BIOS_WARNING, "CPU ratio request %u not accepted\n", target);
		return 0;
	}
	mdelay(5);
	const uint32_t m0 = rdmsr(IA32_MPERF).lo;
	const uint32_t a0 = rdmsr(IA32_APERF).lo;
	mdelay(20);
	const uint32_t a = rdmsr(IA32_APERF).lo - a0;
	const uint32_t m = rdmsr(IA32_MPERF).lo - m0;
	const unsigned int ref = tsc_freq_mhz();
	const uint32_t status = rdmsr(IA32_THERM_STATUS).lo;

	if (!(m >> 8) || !(a >> 8) || !ref || ref > (UINT32_MAX - (m >> 9)) / (a >> 8)) {
		printk(BIOS_ERR, "CPU ratio counters unavailable\n");
		return 0;
	}
	const unsigned int mhz = DIV_ROUND_CLOSEST((a >> 8) * ref, m >> 8);
	printk(BIOS_INFO, "CPU ratio target=%u status=%u APERF=%u MPERF=%u "
	       "measured=%u MHz therm=%08x\n", target,
	       (rdmsr(IA32_PERF_STATUS).lo >> 8) & 0xff, a, m, mhz, status);
	if (!(status & THERM_READING_VALID) || (status & THERM_ACTIVE) ||
	    ((status >> 16) & 0x7f) < 15) {
		printk(BIOS_WARNING, "CPU thermal margin unavailable or low\n");
		return 0;
	}
	return mhz;
}

/* AAX99018 PpmInitialize 2310h indexes the table by enabled physical
 * cores, not the number of logical processors brought up by firmware.
 * Keep the factory curve and unused fields. Larger packages require
 * coordinating additional ratio MSRs and are outside this trial.
 */
static bool raise_one_bin(uint64_t limits, uint64_t *raised, unsigned int *floor)
{
	const unsigned int cores = (rdmsr(MSR_CORE_THREAD_COUNT).lo >> 16) & 0xff;
	if (!cores || cores > 8)
		return false;

	*raised = limits;
	unsigned int previous = 0xfe;
	for (unsigned int i = 0; i < cores; i++) {
		const unsigned int ratio = (limits >> (8 * i)) & 0xff;
		if (!ratio || ratio > previous)
			return false;
		*raised += 1ull << (8 * i);
		previous = ratio;
	}
	*floor = previous;
	printk(BIOS_INFO, "CPU turbo cores=%u 1C=%u->%u %uC=%u->%u\n",
	       cores, (unsigned int)limits & 0xff, (unsigned int)*raised & 0xff,
	       cores, previous, previous + 1);
	return true;
}

static bool program_limits(uint64_t raised, uint64_t control)
{
	/* On 06_3F the commit bit is in 1AFh (AAX99018 PpmInitialize 2bc4h). */
	msr_write(MSR_TURBO_RATIO_LIMIT, raised);
	if (msr_read(MSR_TURBO_RATIO_LIMIT) != raised)
		return false;
	msr_write(MSR_TURBO_RATIO_LIMIT2, control | TURBO_RATIO_OVERRIDE);
	return msr_read(MSR_TURBO_RATIO_LIMIT2) == (control | TURBO_RATIO_OVERRIDE);
}

static bool in_ratio_range(unsigned int mhz, unsigned int low, unsigned int high)
{
	return mhz + HALF_BIN_MHZ > low * BIN_MHZ && mhz < high * BIN_MHZ + HALF_BIN_MHZ;
}

static void apply_ratio(enum hswep_ratio_mode mode)
{
	const unsigned int base = hswep_base_ratio();
	const uint64_t limits = msr_read(MSR_TURBO_RATIO_LIMIT);
	const uint64_t control = msr_read(MSR_TURBO_RATIO_LIMIT2);
	const unsigned int turbo = limits & 0xff;
	const unsigned int bins = hswep_oc_bins();
	if (!(cpuid_ecx(1) & (1 << 7)) || !(cpuid_ecx(CPUID_LEAF_PM) & 1) ||
	    !(cpuid_eax(CPUID_LEAF_PM) & 1) || !base || turbo <= base || turbo == 0xff ||
	    (control & TURBO_RATIO_OVERRIDE)) {
		printk(BIOS_WARNING, "CPU ratio control unavailable, base=%u turbo=%u override=%u\n",
		       base, turbo, !!(control & TURBO_RATIO_OVERRIDE));
		return;
	}

	/* AAX99018 PpmInitialize 2310h checks both programmability and OC bins.
	 * Seven denotes an unlocked part. Do not write FLEX_RATIO or voltage.
	 */
	uint64_t raised = limits;
	unsigned int floor = base;
	if (mode == HSWEP_RATIO_PLUS_ONE &&
	    (!(rdmsr(MSR_PLATFORM_INFO).lo & TURBO_RATIO_PROGRAMMABLE) ||
	     !bins || (bins < 7 && turbo + 1 > base + bins) ||
	     !raise_one_bin(limits, &raised, &floor))) {
		printk(BIOS_WARNING, "CPU ratio override unavailable (bins=%u)\n", bins);
		return;
	}

	const unsigned int original = (rdmsr(IA32_PERF_CTL).lo >> 8) & 0xff;
	if (!in_ratio_range(measure_ratio(base), base, base)) {
		printk(BIOS_WARNING, "CPU base frequency not confirmed\n");
		return;
	}

	const int initial_turbo = get_turbo_state();
	bool touched_limits = false;
	enable_turbo();
	if (get_turbo_state() != TURBO_ENABLED)
		goto restore;

	hswep_request_ratio(turbo);
	const unsigned int stock = measure_ratio(turbo);
	if (!in_ratio_range(stock, floor, turbo))
		goto restore;
	if (mode == HSWEP_RATIO_TURBO)
		return;

	touched_limits = true;
	if (!program_limits(raised, control))
		goto restore;

	hswep_request_ratio(turbo + 1);
	const unsigned int measured = measure_ratio(turbo + 1);
	if (in_ratio_range(measured, floor + 1, turbo + 1) &&
	    measured > stock + HALF_BIN_MHZ && measured < stock + BIN_MHZ + HALF_BIN_MHZ) {
		printk(BIOS_INFO, "CPU +1 active: %u -> %u MHz\n", stock, measured);
		return;
	}

restore:
	hswep_request_ratio(original);
	if (touched_limits) {
		msr_write(MSR_TURBO_RATIO_LIMIT2, control);
		msr_write(MSR_TURBO_RATIO_LIMIT, limits);
	}
	if (initial_turbo == TURBO_DISABLED)
		disable_turbo();
	if (msr_read(MSR_TURBO_RATIO_LIMIT2) != control ||
	    msr_read(MSR_TURBO_RATIO_LIMIT) != limits ||
	    ((rdmsr(IA32_PERF_CTL).lo >> 8) & 0xff) != original ||
	    get_turbo_state() != initial_turbo)
		printk(BIOS_ERR, "CPU ratio rollback failed\n");
	else
		printk(BIOS_WARNING, "CPU ratio not confirmed, restored initial state\n");
}

void hswep_configure_ratio(void)
{
	/* An explicit console selection, including stock, wins for this boot. */
	const enum hswep_ratio_mode *request = CONFIG(HASWELL_EP_DIAGNOSTICS) ?
		cbmem_find(CBMEM_ID_HSWEP_RATIO) : NULL;
	const enum hswep_ratio_mode mode = request ? *request :
		get_uint_option_checked("cpu_ratio_mode", HSWEP_RATIO_STOCK,
			OPTION_ENUM(HSWEP_RATIO_STOCK, HSWEP_RATIO_TURBO, HSWEP_RATIO_PLUS_ONE));

	if (mode == HSWEP_RATIO_TURBO || mode == HSWEP_RATIO_PLUS_ONE)
		apply_ratio(mode);
}
