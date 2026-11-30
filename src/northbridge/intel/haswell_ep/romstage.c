/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/pci_io_cfg.h>
#include <arch/romstage.h>
#include <console/console.h>
#include <halt.h>
#include <romstage_common.h>

#define IIO_DEV		PCI_DEV(0, 5, 0)
#define IIO_ID		0x2f288086
#define IIO_MMCFG_BASE	0x90
#define IIO_MMCFG_LIMIT	0x98

/*
 * Intel Xeon E5 v3 datasheet, volume 2 (330784-003).
 * Observe the boot-time IIO configuration before enabling ECAM. The
 * bus mapping and memory controller initialization are still missing.
 */
void __noreturn romstage_main(void)
{
	uint32_t id;

	printk(BIOS_INFO, "Haswell-EP romstage: IIO identity\n");
	id = pci_io_read_config32(IIO_DEV, 0);
	printk(BIOS_INFO, "IIO 00:05.0 ID: %08x\n", id);
	if (id != IIO_ID)
		die("Haswell-EP IIO unavailable\n");

	printk(BIOS_INFO, "IIO MMCFG base: %08x\n",
	       pci_io_read_config32(IIO_DEV, IIO_MMCFG_BASE));
	printk(BIOS_INFO, "IIO MMCFG limit: %08x\n",
	       pci_io_read_config32(IIO_DEV, IIO_MMCFG_LIMIT));

	mainboard_romstage_entry();
	/* Do not enter postcar or access CBMEM before DRAM is initialized. */
	die("DRAM initialization is not implemented\n");
}
