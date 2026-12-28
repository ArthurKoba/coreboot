/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_PCU_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_PCU_H

#include <arch/mmio.h>
#include <console/console.h>
#include <timer.h>
#include "early_fabric.h"

#define PCU_BIOS_RESET_CPL	0x94

/* PCU D30:F1. Each BIOS notification has its own acknowledgement eight
 * bits higher in the same register. Do not combine notifications. */
enum hswep_pcu_phase {
	PCU_PHASE_UNCORE	= 1 << 1,
	PCU_PHASE_MEMORY	= 1 << 2,
	PCU_PHASE_POWER		= 1 << 3,
	PCU_PHASE_COMPLETE	= 1 << 4,
};

static inline bool hswep_pcu_notify(enum hswep_pcu_phase phase)
{
	const uintptr_t iio = HSWEP_ECAM_FN(HSWEP_IIO_BUS, 5, 0);
	const uint32_t buses = read32((void *)(iio + IIO_CPUBUSNO));
	if (buses == UINT32_MAX || !(buses & IIO_CPUBUSNO_VALID))
		return false;

	const unsigned int bus = (buses >> 8) & 0xff;
	volatile uint8_t *pcu = (void *)HSWEP_ECAM_FN(bus, 30, 1);
	volatile void *reg = pcu + PCU_BIOS_RESET_CPL;
	if (read32(pcu) != HSWEP_PCU1_ID)
		return false;

	const uint32_t value = read32(reg);
	if (value == UINT32_MAX)
		return false;
	if (!(value & phase))
		write32(reg, value | phase);
	const uint32_t mask = phase | (phase << 8);
	uint32_t status = value;
	if (!wait_us(10000, ((status = read32(reg)) & mask) == mask) || status == UINT32_MAX) {
		printk(BIOS_ERR, "PCU phase %x not acknowledged: %08x\n", phase, status);
		return false;
	}
	return true;
}

#endif
