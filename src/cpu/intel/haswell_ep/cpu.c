/* SPDX-License-Identifier: GPL-2.0-only */

#include <cpu/cpu.h>
#include <cpu/intel/microcode.h>
#include <cpu/intel/msr.h>
#include <cpu/intel/smm_reloc.h>
#include <cpu/x86/mp.h>
#include <cpu/x86/mtrr.h>
#include <cpu/x86/smm.h>
#include <device/device.h>
#include <halt.h>
#include <northbridge/intel/haswell_ep/pcu.h>

#define MSR_LT_LOCK_MEMORY	0x2e7

static void pre_mp_init(void)
{
	x86_setup_mtrrs_with_detect();
	x86_mtrr_check();
	if (!(rdmsr(MTRR_CAP_MSR).lo & MTRR_CAP_SMRR))
		die("Haswell-EP: SMRR unavailable\n");
}

static void set_boot_ratio(void)
{
	if (!(cpuid_ecx(1) & (1 << 7)))
		return;

	/* Use the fused maximum non-turbo P-state before the PCU leaves
	 * reset. Keep the remaining performance-control fields intact. */
	const uint32_t mask = 0xff00;
	msr_t misc = rdmsr(IA32_MISC_ENABLE);
	misc.lo |= SPEED_STEP_ENABLE_BIT;
	wrmsr(IA32_MISC_ENABLE, misc);
	msr_t perf = rdmsr(IA32_PERF_CTL);
	perf.lo = (perf.lo & ~mask) | (rdmsr(MSR_PLATFORM_INFO).lo & mask);
	wrmsr(IA32_PERF_CTL, perf);
}

static void cpu_init(struct device *dev)
{
	/* A self-SMI must have completed before enabling external SMIs. */
	if (msr_read(IA32_SMRR_PHYS_BASE) != smm_reloc_params.smrr_base.lo ||
	    msr_read(IA32_SMRR_PHYS_MASK) != smm_reloc_params.smrr_mask.lo)
		die("Haswell-EP: SMM relocation failed\n");

	intel_microcode_load_unlocked(intel_microcode_find());
	set_boot_ratio();
}

static void post_mp_init(void)
{
	/* pre_mp_init replaced the post-CAR ROM mapping. Cache payload reads
	 * before the PCU enables runtime frequency transitions.
	 * Restore the OS memory types at handoff. */
	if (CONFIG(BOOT_DEVICE_MEMORY_MAPPED))
		mtrr_use_temp_range(CACHE_ROM_BASE, CACHE_ROM_SIZE, MTRR_TYPE_WRPROT);

	if (!hswep_pcu_notify(PCU_PHASE_POWER) || !hswep_pcu_notify(PCU_PHASE_COMPLETE))
		printk(BIOS_ERR, "PCU power initialization incomplete\n");

	/* Lock the IIO memory map after installing the permanent handler. */
	msr_write(MSR_LT_LOCK_MEMORY, 1);
	global_smi_enable();
}

static int get_cpu_count(void)
{
	/* Only the BSP is exposed by the current single-socket port. */
	return 1;
}

static const struct mp_ops mp_ops = {
	.pre_mp_init = pre_mp_init,
	.get_cpu_count = get_cpu_count,
	.get_smm_info = smm_info,
	.pre_mp_smm_init = smm_southbridge_clear_state,
	.relocation_handler = smm_relocation_handler,
	.post_mp_init = post_mp_init,
};

void mp_init_cpus(struct bus *cpu_bus)
{
	if (mp_init_with_smm(cpu_bus, &mp_ops) != CB_SUCCESS)
		die("Haswell-EP: CPU initialization failed\n");
}

struct device_operations haswell_ep_cpu_bus_ops = {
	.read_resources = noop_read_resources,
	.set_resources = noop_set_resources,
	.init = mp_cpu_bus_init,
};

static struct device_operations cpu_ops = {
	.init = cpu_init,
};

static const struct cpu_device_id cpu_table[] = {
	{ X86_VENDOR_INTEL, 0x306f0, CPUID_ALL_STEPPINGS_MASK },
	CPU_TABLE_END
};

static const struct cpu_driver driver __cpu_driver = {
	.ops = &cpu_ops,
	.id_table = cpu_table,
};
