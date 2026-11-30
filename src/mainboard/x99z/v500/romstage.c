/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/romstage.h>
#include <console/console.h>

void mainboard_romstage_entry(void)
{
	printk(BIOS_INFO, "X99Z-V500 pre-memory initialization\n");
}
