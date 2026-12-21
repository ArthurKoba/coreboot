/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef SOUTHBRIDGE_INTEL_WELLSBURG_SATA_H
#define SOUTHBRIDGE_INTEL_WELLSBURG_SATA_H

#include <device/resource.h>
#include <stdbool.h>
#include <stdint.h>

#define AHCI_PI	0x0c

/* BAR5 is a 32-bit MMIO window. Do not truncate a host resource address. */
static inline bool wellsburg_abar_valid(const struct resource *abar, uint32_t bar5)
{
	const unsigned long required = IORESOURCE_ASSIGNED | IORESOURCE_MEM;

	return abar && (abar->flags & required) == required && abar->base &&
		abar->base == bar5 && abar->base <= UINT32_MAX - AHCI_PI - 3 &&
		abar->size >= AHCI_PI + sizeof(uint32_t);
}

static inline bool wellsburg_ports_valid(uint16_t ports, uint32_t implemented)
{
	return ports && implemented == ports;
}

#endif
