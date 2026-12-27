/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/io.h>
#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <console/console.h>
#include <northbridge/intel/haswell_ep/early_fabric.h>
#include <northbridge/intel/haswell_ep/imc_smbus.h>

/*
 * Initial board-specific DDRIO qualification before SPD access.
 * The semantics of 0x13c are not documented. Test only the observed
 * single-HA reset profile; do not assume this setting applies to other
 * boards or substitute it for DDRIO training.
 */
bool mainboard_pre_spd(void)
{
	struct hswep_memory_caps caps;
	struct hswep_ddrio_state pair[2];
	int bus = hswep_uncore_bus();
	const unsigned int dev[] = { 20, 23 };
	const uint32_t ids[] = { HSWEP_DDRIO_PAIR0_ID, HSWEP_DDRIO_PAIR1_ID };

	if (bus < 0 || !hswep_read_memory_caps(&caps) ||
	    caps.capid6 == UINT32_MAX || (caps.capid6 & (1u << 29)))
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(dev); i++) {
		uintptr_t cfg = HSWEP_ECAM_FN(bus, dev[i], 7);
		uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
		uint32_t id = pci_io_read_config32(PCI_DEV(bus, dev[i], 7), 0);
		outl(saved, PCI_IO_CONFIG_INDEX);
		if (id != ids[i] || !hswep_ddrio_snapshot((void *)cfg, ids[i], &pair[i]))
			return false;
		if (pair[i].raw[0] != 0xe0000000 || pair[i].raw[1] != 0x400e4500 ||
		    pair[i].raw[2] || (pair[i].raw[3] & ~(i ? 0u : (1u << 14))))
			return false;
	}
	void *reg = (void *)(HSWEP_ECAM_FN(bus, dev[0], 7) + 0x13c);
	uint32_t target = pair[0].raw[3] | (1u << 14);
	if (target != pair[0].raw[3])
		write32(reg, target);
	uint32_t actual = read32(reg);
	printk(BIOS_INFO, "Pre-SPD DDRIO D20:F7 13c %08x -> %08x\n", pair[0].raw[3], actual);
	return actual == target;
}
