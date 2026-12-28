/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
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
	write_pmbase16(PM1_STS, PWRBTN_STS);
	write_pmbase32(SMI_STS, read_pmbase32(SMI_STS));
}

void global_smi_enable(void)
{
	/* Until OSPM issues ACPI_ENABLE, route the fixed button to SMM.
	 * Leave sleep requests on the native hardware path. No TCO or
	 * sleep trap is needed to service the fixed event and APM port.
	 */
	const uint32_t smi = APMC_EN | EOS | GBL_SMI_EN;

	write_pmbase16(PM1_EN, read_pmbase16(PM1_EN) | PWRBTN_EN);
	write_pmbase32(SMI_EN, smi);
	if ((read_pmbase32(SMI_EN) & smi) != smi || !(read_pmbase16(PM1_EN) & PWRBTN_EN))
		die("Wellsburg: SMI setup failed\n");

	struct device *lpc = pcidev_on_root(0x1f, 0);
	pci_or_config8(lpc, D31F0_GEN_PMCON_LOCK, ACPI_BASE_LOCK);
	pci_or_config16(lpc, D31F0_GEN_PMCON_1, SMI_LOCK);
}
