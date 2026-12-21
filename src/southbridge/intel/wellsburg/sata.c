/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <bootstate.h>
#include <console/console.h>
#include <device/device.h>
#include <device/pci.h>
#include <device/pci_ids.h>
#include <southbridge/intel/common/rcba.h>

#include "sata.h"

#define FD		0x3418
#define  FD_SAD2	(1 << 25)

#define SATA_IDE	0x8d00
#define SATA_AHCI	0x8d02
#define SSATA_IDE	0x8d60
#define SSATA_AHCI	0x8d62

#define SATA_MAP	0x90
#define  MAP_SMS	(3 << 6)
#define  MAP_AHCI	(1 << 6)
#define  MAP_SC		(1 << 5)
#define SATA_PCS	0x92

static void select_ahci(pci_devfn_t bdf, uint16_t ide_id, uint16_t required)
{
	if (pci_s_read_config32(bdf, PCI_VENDOR_ID) !=
	    ((uint32_t)ide_id << 16 | PCI_VID_INTEL))
		return;

	uint16_t map = pci_s_read_config16(bdf, SATA_MAP);
	pci_s_write_config16(bdf, SATA_MAP, (map & ~MAP_SMS) | MAP_AHCI | MAP_SC | required);
}

static void sata_pre_enum(void *unused)
{
	const pci_devfn_t sata = PCI_DEV(0, 0x1f, 2);
	const pci_devfn_t ide = PCI_DEV(0, 0x1f, 5);

	/* MAP changes the device ID, class and BARs. Switch before PCI enumeration. */
	select_ahci(sata, SATA_IDE, 0);
	/* Ports 4 and 5 now belong to AHCI. Wellsburg can still expose
	   the empty IDE function. Quiesce its decoders before hiding it. */
	if (pci_s_read_config16(sata, PCI_DEVICE_ID) == SATA_AHCI &&
	    (pci_s_read_config16(sata, SATA_MAP) & MAP_SC) &&
	    pci_s_read_config32(ide, PCI_VENDOR_ID) == 0x8d088086) {
		uint16_t cmd = pci_s_read_config16(ide, PCI_COMMAND);
		cmd &= ~(PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
		pci_s_write_config16(ide, PCI_COMMAND, cmd);
		RCBA32_OR(FD, FD_SAD2);
	}

	/* C610/X99 datasheet 15.1.34 requires sSATA MAP[13:12] = 11b. */
	select_ahci(PCI_DEV(0, 0x11, 4), SSATA_IDE, 3 << 12);
}

BOOT_STATE_INIT_ENTRY(BS_DEV_ENUMERATE, BS_ON_ENTRY, sata_pre_enum, NULL);

static void sata_init(struct device *dev)
{
	const struct resource *abar = probe_resource(dev, PCI_BASE_ADDRESS_5);
	const uint16_t mask = dev->device == SATA_AHCI ? 0x3f : 0x0f;

	if (!wellsburg_abar_valid(abar, pci_read_config32(dev, PCI_BASE_ADDRESS_5))) {
		printk(BIOS_ERR, "%s: AHCI unavailable, invalid BAR5\n", dev_path(dev));
		goto unavailable;
	}
	pci_or_config16(dev, PCI_COMMAND, PCI_COMMAND_MEMORY);
	if (!(pci_read_config16(dev, PCI_COMMAND) & PCI_COMMAND_MEMORY)) {
		printk(BIOS_ERR, "%s: AHCI memory decode failed\n", dev_path(dev));
		goto unavailable;
	}

	/* Disabled or fused ports read back as zero. Publish the enabled
	   ports through the write-once PI register before any port access. */
	pci_or_config16(dev, SATA_PCS, mask);
	const uint16_t ports = pci_read_config16(dev, SATA_PCS) & mask;
	const uintptr_t pi = abar->base + AHCI_PI;

	write32p(pi, ports);
	(void)read32p(pi);
	const uint32_t implemented = read32p(pi);
	if (!wellsburg_ports_valid(ports, implemented)) {
		printk(BIOS_ERR, "%s: AHCI unavailable, PCS=%#x PI=%#x\n",
		       dev_path(dev), ports, implemented);
		goto unavailable;
	}
	printk(BIOS_INFO, "%s AHCI: enabled %#x implemented %#x\n",
	       dev_path(dev), ports, implemented);
	return;

unavailable:
	/* A later BAR assignment cannot replay the write-once PI programming.
	   Quiesce only this function and allow other boot devices to proceed. */
	pci_and_config16(dev, PCI_COMMAND,
			 ~(PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER));
}

static struct device_operations sata_ops = {
	.read_resources = pci_dev_read_resources,
	.set_resources = pci_dev_set_resources,
	.enable_resources = pci_dev_enable_resources,
	.init = sata_init,
	.ops_pci = &pci_dev_ops_pci,
};

static const unsigned short sata_ids[] = { SATA_AHCI, SSATA_AHCI, 0 };

static const struct pci_driver sata_driver __pci_driver = {
	.ops = &sata_ops,
	.vendor = PCI_VID_INTEL,
	.devices = sata_ids,
};
