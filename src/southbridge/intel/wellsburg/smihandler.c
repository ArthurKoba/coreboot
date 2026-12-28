/* SPDX-License-Identifier: GPL-2.0-only */

#include <southbridge/intel/common/pmutil.h>

void southbridge_smi_monitor(void)
{
	/* No I/O traps are configured. */
}

void southbridge_finalize_all(void)
{
	mainboard_smi_finalize();
}
