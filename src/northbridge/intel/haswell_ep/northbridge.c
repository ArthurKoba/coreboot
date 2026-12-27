/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
#include <acpi/acpigen_pci.h>
#include <cbmem.h>
#include <console/console.h>
#include <cpu/x86/lapic.h>
#include <cpu/x86/mtrr.h>
#include <device/device.h>
#include <device/pci.h>
#include <device/pci_ids.h>
#include <halt.h>
#include "early_fabric.h"
#include "pci_root.h"

/* IIO TOLM/TOHM hold inclusive limits with 64 MiB granularity. */
static void domain_read_resources(struct device *domain)
{
	const struct device *dev = pcidev_path_behind(domain->downstream, PCI_DEVFN(5, 0));
	if (!dev || !dev->enabled || dev->vendor != PCI_VID_INTEL ||
	    dev->device != (HSWEP_IIO_ID >> 16))
		die("Missing Haswell-EP IIO\n");

	const uint32_t mask = ~(IIO_BLOCK_SIZE - 1);
	const uintptr_t top = (pci_read_config32(dev, IIO_TOLM) & mask) + IIO_BLOCK_SIZE;
	uint64_t high = (uint64_t)pci_read_config32(dev, IIO_TOHM_HI) << 32 |
			(pci_read_config32(dev, IIO_TOHM) & mask);
	high += IIO_BLOCK_SIZE;
	if (top != cbmem_top() || top > HSWEP_ECAM_BASE || high < 4ULL * GiB)
		die("Inconsistent IIO memory limits\n");

	/* Keep PCI producer windows above ECAM and remapped DRAM in _CRS. */
	pci_domain_read_resources(domain);
	find_resource(domain, IOINDEX_SUBTRACTIVE(1, 0))->base = HSWEP_ECAM_END;
	find_resource(domain, IOINDEX_SUBTRACTIVE(2, 0))->base = high;

	unsigned int index = 0x100;
	ram_range(domain, index++, 0, 0xa0000);
	mmio_from_to(domain, index++, 0xa0000, 1 * MiB);
	ram_from_to(domain, index++, 1 * MiB, top);
	if (high > 4ULL * GiB)
		upper_ram_end(domain, index++, high);
	mmio_from_to(domain, index++, HSWEP_ECAM_BASE, HSWEP_ECAM_END);
	printk(BIOS_INFO, "Haswell-EP ramstage: TOLM %08lx TOHM %llx\n",
	       (unsigned long)top, (unsigned long long)high);
}

static void iio_init(struct device *dev)
{
	x86_setup_mtrrs_with_detect();
	x86_mtrr_check();

	/* Reset blocks PCH bus-master requests but still permits CPU access
	 * to PCH registers. Release the DMI port once DRAM is ready. */
	const struct device *dmi = pcidev_path_behind(dev->upstream, PCI_DEVFN(0, 0));
	if (dmi && dmi->enabled && dmi->vendor == PCI_VID_INTEL &&
	    dmi->device == (HSWEP_DMI_ID >> 16)) {
		pci_and_config32(dmi, DMICTRL, ~DMICTRL_ABORT_INBOUND);
		if (pci_read_config32(dmi, DMICTRL) & DMICTRL_ABORT_INBOUND)
			printk(BIOS_ERR, "DMI still blocks inbound PCH requests\n");
	} else {
		printk(BIOS_ERR, "Haswell-EP DMI function unavailable at 00:00.0\n");
	}

	/* This BSP-only port does not run the common MP initialization path. */
	setup_lapic_interrupts();
}

static struct device_operations iio_ops = {
	.read_resources = pci_dev_read_resources,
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

#if CONFIG(HAVE_ACPI_TABLES)
unsigned long acpi_fill_madt(unsigned long current)
{
	/* Only the BSP is initialized until this port brings up APs. */
	current = acpi_create_madt_one_lapic(current, 0, initial_lapicid());
	return acpi_create_madt_lapic_nmis(current);
}

static const char *domain_acpi_name(const struct device *dev)
{
	return "PCI0";
}
#endif

static void domain_scan_bus(struct device *dev)
{
	/* Bus 3f is reserved for the uncore, outside the PCI0 hierarchy. */
	dev->downstream->max_subordinate = HSWEP_UNCORE_BUS - 1;
	pci_host_bridge_scan_bus(dev);
	dev->downstream->max_subordinate = dev->downstream->subordinate;
}

static struct device_operations domain_ops = {
	.read_resources = domain_read_resources,
	.set_resources = pci_domain_set_resources,
	.scan_bus = domain_scan_bus,
	.final = hsw_ep_publish_pci_root,
#if CONFIG(HAVE_ACPI_TABLES)
	.acpi_name = domain_acpi_name,
	.acpi_fill_ssdt = pci_domain_fill_ssdt,
#endif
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
