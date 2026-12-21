/* SPDX-License-Identifier: GPL-2.0-only */

#include <cbmem.h>
#include <console/console.h>
#include <device/device.h>
#include <device/pci.h>
#include <halt.h>
#include <stdint.h>
#include "pci_root.h"

_Static_assert(sizeof(struct upl_pci_root_info) == 188, "UPL PCI root ABI");

#define EFI_PCI_ISA_ATTRIBUTES	(BIT(0) | BIT(1) | BIT(16))
#define EFI_PCI_VGA_ATTRIBUTES	(BIT(2) | BIT(3) | BIT(4))
#define EFI_PCI_COMBINE_MEM_PMEM BIT(0)
#define EFI_PCI_MEM64_DECODE	BIT(1)

static void include_resource(struct upl_aperture *window, const struct resource *res)
{
	if (res->base < window->base)
		window->base = res->base;
	if (resource_end(res) > window->limit)
		window->limit = resource_end(res);
}

static void include_bar(void *arg, struct device *dev, struct resource *res)
{
	struct upl_pci_root_info *info = arg;

	if (dev->path.type != DEVICE_PATH_PCI || !res->size ||
	    !(res->flags & (IORESOURCE_MEM | IORESOURCE_IO)))
		return;
	if (!(res->flags & IORESOURCE_ASSIGNED)) {
		printk(BIOS_ERR, "%s: unassigned PCI resource %#lx\n", dev_path(dev), res->index);
		info->resource_assigned = 0;
		return;
	}

	/* A child BAR is already covered by its upstream bridge window. */
	if (dev->upstream->dev->path.type != DEVICE_PATH_DOMAIN)
		return;

	if (res->flags & IORESOURCE_IO) {
		include_resource(&info->io, res);
	} else if (res->flags & IORESOURCE_MEM) {
		if (res->base > UINT32_MAX) {
			include_resource(&info->mem64, res);
			info->allocation_attributes |= EFI_PCI_MEM64_DECODE;
		} else {
			include_resource(&info->mem, res);
		}
	}
}

static struct upl_aperture domain_window(const struct device *domain, unsigned int index)
{
	const struct resource *res = find_resource(domain, IOINDEX_SUBTRACTIVE(index, 0));

	return (struct upl_aperture) { .base = res->base, .limit = res->limit };
}

static void exclude_fixed_io(void *arg, struct device *dev, struct resource *res)
{
	struct upl_aperture *io = arg;

	/* UPL has a single I/O window. Start above the LPC decoders. */
	if (res->size && resource_end(res) >= io->base)
		io->base = resource_end(res) + 1;
}

static void use_domain_windows(struct device *domain, struct upl_pci_root_info *info)
{
	/* A fresh enumeration needs space for missing BARs too. The domain
	   already excludes ECAM, the chipset hole and remapped memory. */
	info->io = domain_window(domain, 0);
	info->mem = domain_window(domain, 1);
	info->mem64 = domain_window(domain, 2);
	info->allocation_attributes |= EFI_PCI_MEM64_DECODE;
	const unsigned long mask = IORESOURCE_IO | IORESOURCE_FIXED;
	search_bus_resources(domain->downstream, mask, mask, exclude_fixed_io, &info->io);
}

void hsw_ep_publish_pci_root(struct device *domain)
{
	const struct bus *bus = domain->downstream;
	struct upl_pci_root_info *info = cbmem_add(CBMEM_ID_RB_INFO, sizeof(*info));

	if (!info)
		die("Cannot allocate PCI root info\n");

	/* Base > limit marks an unused window. Only publish assigned BARs and
	   bridge windows, not the private uncore bus or fixed DRAM/ECAM ranges. */
	*info = (struct upl_pci_root_info) {
		.revision = 1,
		.length = sizeof(*info),
		.resource_assigned = 1,
		.count = 1,
		.segment = bus->segment_group,
		.attributes = EFI_PCI_ISA_ATTRIBUTES,
		.allocation_attributes = EFI_PCI_COMBINE_MEM_PMEM,
		.bus = { .base = bus->secondary, .limit = bus->subordinate },
		.io.base = UINT64_MAX,
		.mem.base = UINT64_MAX,
		.mem64.base = UINT64_MAX,
		.pmem.base = UINT64_MAX,
		.pmem64.base = UINT64_MAX,
		.hid = 0x0a0841d0, /* PNP0A08, matching PCI0 in DSDT */
	};

	if (bus->bridge_ctrl & PCI_BRIDGE_CTL_VGA)
		info->attributes |= EFI_PCI_VGA_ATTRIBUTES;
	info->supports = info->attributes;

	/* Include bridge windows once, but check assignments on every PCI bus.
	   A missing BAR must not suppress resource allocation in the payload. */
	const unsigned long mask = IORESOURCE_FIXED | IORESOURCE_RESERVE;
	search_bus_resources(domain->downstream, mask, 0, include_bar, info);
	for (struct device *dev = dev_find_next_pci_device(NULL); dev;
	     dev = dev_find_next_pci_device(dev)) {
		if (dev->enabled && dev->downstream && dev_get_domain(dev) == domain)
			search_bus_resources(dev->downstream, mask, 0, include_bar, info);
	}

	if (!info->resource_assigned)
		use_domain_windows(domain, info);
}
