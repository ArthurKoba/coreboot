/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <arch/romstage.h>
#include <console/console.h>
#include <halt.h>
#include <romstage_common.h>

#include "early_fabric.h"

#define IIO_DEV		PCI_DEV(HSWEP_IIO_BUS, 5, 0)
#define UBOX_DEV	PCI_DEV(HSWEP_UNCORE_BUS, 16, 7)
#define NODE_DEV	PCI_DEV(HSWEP_UNCORE_BUS, 16, 5)
#define SAD_DEV		PCI_DEV(HSWEP_UNCORE_BUS, 15, 5)
#define IMC0_DEV	PCI_DEV(HSWEP_UNCORE_BUS, 19, 0)
#define IIO_CONFIG	HSWEP_ECAM_FN(HSWEP_IIO_BUS, 5, 0)
#define UBOX_CONFIG	HSWEP_ECAM_FN(HSWEP_UNCORE_BUS, 16, 7)
#define IMC0_CONFIG	HSWEP_ECAM_FN(HSWEP_UNCORE_BUS, 19, 0)

static uint32_t read_config(pci_devfn_t dev, uint16_t reg)
{
	uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	uint32_t value = pci_io_read_config32(dev, reg);

	outl(saved, PCI_IO_CONFIG_INDEX);
	return value;
}

/*
 * Requalify the same single-socket profile established by the stackless
 * bootblock. Never infer ECAM decoding from the address bounds alone.
 */
void *hswep_imc0_config(void)
{
	uint32_t busno, decode, node;

	if (read_config(IIO_DEV, 0) != HSWEP_IIO_ID ||
	    read_config(UBOX_DEV, 0) != HSWEP_UBOX_BUS_ID ||
	    read_config(NODE_DEV, 0) != HSWEP_UBOX_NODE_ID ||
	    read_config(SAD_DEV, 0) != HSWEP_SAD_ID ||
	    read_config(IMC0_DEV, 0) != HSWEP_IMC0_ID)
		return NULL;

	busno = read_config(UBOX_DEV, UBOX_CPUBUSNO);
	decode = read_config(UBOX_DEV, UBOX_ECAM_CTRL_RAW);
	node = read_config(NODE_DEV, UBOX_CPUNODEID);
	if (busno != HSWEP_UBOX_BUSNO || decode == UINT32_MAX || (decode & 7) != 1 ||
	    node == UINT32_MAX || (node & UBOX_CPUNODEID_MASK) ||
	    (read_config(IIO_DEV, IIO_MMCFG_BASE) & IIO_MMCFG_ADDR_MASK) != HSWEP_ECAM_BASE ||
	    (read_config(IIO_DEV, IIO_MMCFG_LIMIT) & IIO_MMCFG_ADDR_MASK) != HSWEP_ECAM_LIMIT ||
	    read_config(SAD_DEV, SAD_ECAM_CTRL_RAW) != SAD_ECAM_PROFILE)
		return NULL;

	if (read32((void *)IIO_CONFIG) != HSWEP_IIO_ID ||
	    read32((void *)UBOX_CONFIG) != HSWEP_UBOX_BUS_ID ||
	    read32((void *)(UBOX_CONFIG + UBOX_CPUBUSNO)) != busno ||
	    (read32((void *)(IIO_CONFIG + IIO_CPUBUSNO)) & IIO_CPUBUSNO_MASK) != HSWEP_IIO_BUSNO ||
	    read32((void *)IMC0_CONFIG) != HSWEP_IMC0_ID)
		return NULL;

	return (void *)IMC0_CONFIG;
}

void __noreturn romstage_main(void)
{
	uint32_t id;

	printk(BIOS_INFO, "Haswell-EP romstage: IIO identity\n");
	id = pci_io_read_config32(IIO_DEV, 0);
	printk(BIOS_INFO, "IIO 00:05.0 ID: %08x\n", id);
	if (id != HSWEP_IIO_ID)
		die("Haswell-EP IIO unavailable\n");

	printk(BIOS_INFO, "IIO MMCFG base: %08x\n",
	       pci_io_read_config32(IIO_DEV, IIO_MMCFG_BASE));
	printk(BIOS_INFO, "IIO MMCFG limit: %08x\n",
	       pci_io_read_config32(IIO_DEV, IIO_MMCFG_LIMIT));

	mainboard_romstage_entry();
	/* Do not enter postcar or access CBMEM before DRAM is initialized. */
	die("DRAM initialization is not implemented\n");
}
