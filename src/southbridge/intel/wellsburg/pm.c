/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/io.h>
#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <stdint.h>
#include <southbridge/intel/common/lpc_def.h>
#include <southbridge/intel/common/pmbase.h>
#include <southbridge/intel/common/pmutil.h>
#include <southbridge/intel/common/rcba.h>

#include "pm.h"

#define LPC_DEV		PCI_DEV(0, 31, 0)
#define LPC_ID		0x8d448086
#define ACPI_CNTL	0x44
#define PMCON1_FIELD1	(1 << 11)
#define ACPI_EN		(1 << 7)
#define PMBASE_MASK	0xff80
#define PMBASE_RTE	1
#define RCBA_PM_CFG	0x3318
#define PM_CFG_FIELD1_MASK	(7u << 24)
#define PM_CFG_FIELD1_VALUE	(5u << 24)
#define PM_TMR_MASK	0xffffff

_Static_assert(WELLSBURG_PMBASE >= 0x100 && WELLSBURG_PMBASE <= 0xff80 &&
	       !(WELLSBURG_PMBASE & 0x7f), "Invalid Wellsburg PMBASE");

/*
 * C610/X99 PCH datasheet 330788-003, sections 12.1.13-14, 12.9.1.1
 * and 10.1.50. Only initialize the ACPI I/O aperture and the two
 * required PM fields. Leave reset evidence, SMI enables, wake sources,
 * power-failure policy and sleep signal timing untouched.
 */
bool wellsburg_init_pm(void)
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	const uint32_t base = WELLSBURG_PMBASE | PMBASE_RTE;
	void *const pm_cfg = (void *)(uintptr_t)(CONFIG_FIXED_RCBA_MMIO_BASE + RCBA_PM_CFG);
	uint32_t pmbase, gpiobase, cfg, start, now;
	uint16_t pmcon1;
	uint8_t acpi;
	bool ready = false;

	if (pci_io_read_config32(LPC_DEV, 0) != LPC_ID ||
	    pci_io_read_config32(LPC_DEV, RCBA) != (CONFIG_FIXED_RCBA_MMIO_BASE | 1))
		goto out;

	pmbase = pci_io_read_config32(LPC_DEV, D31F0_PMBASE);
	acpi = pci_io_read_config8(LPC_DEV, ACPI_CNTL);
	gpiobase = pci_io_read_config32(LPC_DEV, GPIOBASE);
	/* Accept only the reset or board-qualified allocation. Never move an
	   enabled decoder or overwrite an unrelated SCI routing selection. */
	if ((pmbase != PMBASE_RTE && pmbase != base) ||
	    (acpi != 0 && acpi != ACPI_EN) ||
	    ((acpi & ACPI_EN) && pmbase != base) ||
	    gpiobase == UINT32_MAX || (gpiobase & PMBASE_MASK) == WELLSBURG_PMBASE)
		goto out;

	cfg = read32(pm_cfg);
	pmcon1 = pci_io_read_config16(LPC_DEV, D31F0_GEN_PMCON_1);
	if (cfg == UINT32_MAX || pmcon1 == UINT16_MAX)
		goto out;

	if (pmbase != base) {
		pci_io_write_config32(LPC_DEV, D31F0_PMBASE, base);
		if (pci_io_read_config32(LPC_DEV, D31F0_PMBASE) != base)
			goto out;
	}
	if (!(acpi & ACPI_EN)) {
		pci_io_write_config8(LPC_DEV, ACPI_CNTL, acpi | ACPI_EN);
		if (pci_io_read_config8(LPC_DEV, ACPI_CNTL) != ACPI_EN)
			goto out;
	}
	if ((cfg & PM_CFG_FIELD1_MASK) != PM_CFG_FIELD1_VALUE) {
		write32(pm_cfg, (cfg & ~PM_CFG_FIELD1_MASK) | PM_CFG_FIELD1_VALUE);
		cfg = read32(pm_cfg);
		if (cfg == UINT32_MAX ||
		    (cfg & PM_CFG_FIELD1_MASK) != PM_CFG_FIELD1_VALUE)
			goto out;
	}
	if (!(pmcon1 & PMCON1_FIELD1)) {
		pci_io_write_config16(LPC_DEV, D31F0_GEN_PMCON_1, pmcon1 | PMCON1_FIELD1);
		pmcon1 = pci_io_read_config16(LPC_DEV, D31F0_GEN_PMCON_1);
		if (pmcon1 == UINT16_MAX || !(pmcon1 & PMCON1_FIELD1))
			goto out;
	}

	/* A changing PM timer qualifies the I/O decode. Bound the polling
	   independently of any clock that this initialization enables. */
	if (lpc_get_pmbase() != WELLSBURG_PMBASE)
		goto out;
	start = read_pmbase32(PM1_TMR);
	if (start == UINT32_MAX)
		goto out;
	for (unsigned int i = 0; i < 1024; i++) {
		now = read_pmbase32(PM1_TMR);
		if (now == UINT32_MAX)
			goto out;
		if ((now ^ start) & PM_TMR_MASK) {
			ready = true;
			break;
		}
	}
out:
	outl(saved, PCI_IO_CONFIG_INDEX);
	return ready;
}
