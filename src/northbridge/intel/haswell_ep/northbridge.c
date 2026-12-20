/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <cbmem.h>
#include <console/console.h>
#include <cpu/x86/mtrr.h>
#include <device/device.h>
#include <device/pci.h>
#include <device/pci_ids.h>
#include <halt.h>
#include "early_fabric.h"

/* IIO TOLM/TOHM hold inclusive limits with 64 MiB granularity. */
static void iio_read_resources(struct device *dev)
{
	uint32_t low = pci_read_config32(dev, 0xd0) & 0xfc000000;
	uint64_t high = (uint64_t)pci_read_config32(dev, 0xd8) << 32 |
			(pci_read_config32(dev, 0xd4) & 0xfc000000);
	uintptr_t top = low + 64 * MiB;
	high += 64 * MiB;
	if (top != cbmem_top() || top > HSWEP_ECAM_BASE || high < 4ULL * GiB)
		die("Inconsistent IIO memory limits\n");

	pci_dev_read_resources(dev);
	unsigned int index = 0x100;
	ram_range(dev, index++, 0, 0xa0000);
	mmio_from_to(dev, index++, 0xa0000, 1 * MiB);
	ram_from_to(dev, index++, 1 * MiB, top);
	if (high > 4ULL * GiB)
		upper_ram_end(dev, index++, high);
	mmio_from_to(dev, index++, HSWEP_ECAM_BASE, HSWEP_ECAM_LIMIT + 64 * MiB);
	printk(BIOS_INFO, "Haswell-EP ramstage: TOLM %08lx TOHM %llx\n",
	       (unsigned long)top, (unsigned long long)high);
}

static void iio_init(struct device *dev)
{
	x86_setup_mtrrs_with_detect();
	x86_mtrr_check();
}

static struct device_operations iio_ops = {
	.read_resources = iio_read_resources,
	.set_resources = pci_dev_set_resources,
	.enable_resources = pci_dev_enable_resources,
	.init = iio_init,
	.ops_pci = &pci_dev_ops_pci,
};

static const struct pci_driver iio_driver __pci_driver = {
	.ops = &iio_ops,
	.vendor = PCI_VID_INTEL,
	.device = HSWEP_IIO_ID >> 16,
};

static struct device_operations domain_ops = {
	.read_resources = pci_domain_read_resources,
	.set_resources = pci_domain_set_resources,
	.scan_bus = pci_host_bridge_scan_bus,
};

static void enable_dev(struct device *dev)
{
	if (dev->path.type == DEVICE_PATH_DOMAIN)
		dev->ops = &domain_ops;
}

struct chip_operations northbridge_intel_haswell_ep_ops = {
	.name = "Intel Haswell-EP integrated northbridge",
	.enable_dev = enable_dev,
};
