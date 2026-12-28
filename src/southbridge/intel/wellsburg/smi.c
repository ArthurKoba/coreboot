/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
#include <console/console.h>
#include <cpu/intel/smm_reloc.h>
#include <cpu/x86/smm.h>
#include <device/pci.h>
#include <halt.h>
#include <southbridge/intel/common/pmbase.h>
#include <southbridge/intel/common/pmutil.h>

#include "lpc.h"
#include "pm.h"

void smm_southbridge_clear_state(void)
{
	if (!wellsburg_pm_timer_ready())
		die("Wellsburg: missing PM decode before SMM relocation\n");

	write_pmbase32(SMI_EN, 0);
	write_pmbase16(PM1_EN, read_pmbase16(PM1_EN) & PCIEXPWAK_DIS);
	write_pmbase32(PM1_CNT, read_pmbase32(PM1_CNT) & BM_RLD);
	/* A forced power-off also latches PRBTNOR_STS. Acknowledge the
	 * sampled wake events before clearing the aggregate PM1 SMI.
	 */
	reset_pm1_status();
	reset_smi_status();
}

void global_smi_enable(void)
{
	/* Until OSPM issues ACPI_ENABLE, route the fixed button to SMM.
	 * Leave sleep requests on the native hardware path. No TCO or
	 * sleep trap is needed to service the fixed event and APM port.
	 */
	const uint32_t smi = APMC_EN | GBL_SMI_EN;

	write_pmbase16(PM1_EN, read_pmbase16(PM1_EN) | PWRBTN_EN);
	/* EOS can clear on delivery of an SMI. Verify only persistent enables. */
	write_pmbase32(SMI_EN, smi | EOS);
	const uint32_t enabled = read_pmbase32(SMI_EN);
	const uint16_t events = read_pmbase16(PM1_EN);
	if ((enabled & smi) != smi || !(events & PWRBTN_EN)) {
		printk(BIOS_ERR, "Wellsburg: SMI_EN=%08x STS=%08x PM1_EN=%04x STS=%04x\n",
		       enabled, read_pmbase32(SMI_STS), events, read_pmbase16(PM1_STS));
		die("Wellsburg: SMI setup failed\n");
	}

	struct device *lpc = pcidev_on_root(0x1f, 0);
	pci_or_config8(lpc, D31F0_GEN_PMCON_LOCK, ACPI_BASE_LOCK);
	pci_or_config16(lpc, D31F0_GEN_PMCON_1, SMI_LOCK);
}
