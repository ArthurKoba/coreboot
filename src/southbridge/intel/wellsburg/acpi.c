/* SPDX-License-Identifier: GPL-2.0-only */

#include <acpi/acpi.h>
#include <cpu/x86/smm.h>
#include <halt.h>
#include <southbridge/intel/common/pmbase.h>
#include <southbridge/intel/common/pmutil.h>

#include "pm.h"

void acpi_fill_fadt(acpi_fadt_t *fadt)
{
	/* Never advertise an unusable timer to a client polling it for delays. */
	if (!wellsburg_pm_timer_ready())
		die("Wellsburg: ACPI PM timer unavailable before FADT\n");
	if (!permanent_smi_handler()) {
		if (!wellsburg_enable_sci())
			die("Wellsburg: ACPI SCI enable failed\n");
	}

	const uint16_t base = lpc_get_pmbase();

	fadt->pm1a_evt_blk = base + PM1_STS;
	fadt->pm1a_cnt_blk = base + PM1_CNT;
	fadt->pm_tmr_blk = base + PM1_TMR;
	fadt->gpe0_blk = base + GPE0_STS;
	/* Event blocks contain equally sized status and enable registers. */
	fadt->pm1_evt_len = 2 * (PM1_EN - PM1_STS);
	fadt->pm1_cnt_len = 2;
	fadt->pm_tmr_len = 4;
	fadt->gpe0_blk_len = 2 * (GPE0_EN - GPE0_STS);
	fill_fadt_extended_pm_io(fadt);

	fadt->iapc_boot_arch = ACPI_FADT_LEGACY_DEVICES;
	/* Wellsburg has no fixed sleep-button event. */
	fadt->flags |= ACPI_FADT_WBINVD | ACPI_FADT_C1_SUPPORTED | ACPI_FADT_SLEEP_BUTTON;
}
