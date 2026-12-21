/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_PCI_ROOT_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_PCI_ROOT_H

#include <stdint.h>

/* Universal Payload PCI Root Bridges, revision 1. One IIO domain on socket 0. */
struct upl_aperture {
	uint64_t base;
	uint64_t limit;
	uint64_t translation;
} __packed;

struct upl_pci_root_info {
	uint8_t revision;
	uint8_t reserved;
	uint16_t length;
	uint8_t resource_assigned;
	uint8_t count;
	uint32_t segment;
	uint64_t supports;
	uint64_t attributes;
	uint8_t dma_above_4g;
	uint8_t no_extended_config;
	uint64_t allocation_attributes;
	struct upl_aperture bus;
	struct upl_aperture io;
	struct upl_aperture mem;
	struct upl_aperture mem64;
	struct upl_aperture pmem;
	struct upl_aperture pmem64;
	uint32_t hid;
	uint32_t uid;
} __packed;

struct device;
void hsw_ep_publish_pci_root(struct device *domain);

#endif
