/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/bootblock.h>
#include <arch/pci_io_cfg.h>
#include <device/mmio.h>
#include <console/console.h>
#include <halt.h>
#include <stdint.h>
#include <southbridge/intel/common/lpc_def.h>
#include <southbridge/intel/common/rcba.h>

#include "pm.h"

#define LPC_DEV		PCI_DEV(0, 0x1f, 0)
#define LPC_ID		0x8d448086
#define LPC_COMA_MASK	7
#define RCBA_GCS	0x3410
#define GCS_RPR		(1 << 2)

/* Intel C610 series PCH datasheet, volume 2 (330788-003).
   Use legacy PCI configuration until the uncore ECAM routing is initialized. */
void bootblock_early_southbridge_init(void)
{
	const uint32_t rcba = CONFIG_FIXED_RCBA_MMIO_BASE;
	uint32_t lpc_id = pci_io_read_config32(LPC_DEV, 0);
	uint16_t dec, en;
	uint32_t gcs;

	if (lpc_id != LPC_ID)
		halt();

	if (pci_io_read_config32(LPC_DEV, RCBA) != (rcba | 1)) {
		pci_io_write_config32(LPC_DEV, RCBA, rcba | 1);
		if (pci_io_read_config32(LPC_DEV, RCBA) != (rcba | 1))
			halt();
	}

	/* Revalidate the LPC POST route after CAR initialization. */
	gcs = read32((void *)(uintptr_t)(rcba + RCBA_GCS));
	if (gcs == UINT32_MAX)
		halt();
	if (gcs & GCS_RPR) {
		write32((void *)(uintptr_t)(rcba + RCBA_GCS), gcs & ~GCS_RPR);
		if (read32((void *)(uintptr_t)(rcba + RCBA_GCS)) & GCS_RPR)
			halt();
	}

	/* COMA at 3f8h and Super I/O configuration at 2eh/2fh. */
	dec = pci_io_read_config16(LPC_DEV, LPC_IO_DEC);
	en = pci_io_read_config16(LPC_DEV, LPC_EN);
	if (dec == UINT16_MAX || en == UINT16_MAX)
		halt();
	pci_io_write_config16(LPC_DEV, LPC_IO_DEC, dec & ~LPC_COMA_MASK);
	pci_io_write_config16(LPC_DEV, LPC_EN, en | COMA_LPC_EN | CNF1_LPC_EN);
	if ((pci_io_read_config16(LPC_DEV, LPC_IO_DEC) & LPC_COMA_MASK) ||
	    (pci_io_read_config16(LPC_DEV, LPC_EN) & (COMA_LPC_EN | CNF1_LPC_EN)) !=
	    (COMA_LPC_EN | CNF1_LPC_EN))
		halt();
}

void bootblock_southbridge_init(void)
{
	if (wellsburg_init_pm())
		printk(BIOS_INFO, "Wellsburg: PM I/O ready at %04x\n", WELLSBURG_PMBASE);
	else
		printk(BIOS_ERR, "Wellsburg: PM initialization incomplete\n");
}
