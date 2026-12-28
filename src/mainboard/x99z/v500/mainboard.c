/* SPDX-License-Identifier: GPL-2.0-only */

#include <bootstate.h>

#include "hwm.h"

/* Sample after the fans have spun up. */
static void report_fans(void *unused)
{
	mainboard_hwm_report();
}

BOOT_STATE_INIT_ENTRY(BS_PAYLOAD_LOAD, BS_ON_ENTRY, report_fans, NULL);
