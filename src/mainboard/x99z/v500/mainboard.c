/* SPDX-License-Identifier: GPL-2.0-only */

#include <bootstate.h>
#include <console/console.h>
#include <superio/nuvoton/common/hwm.h>

#include "hwm.h"

/* Sample after the fans have spun up. NCT6779D bank 4 reports the
 * tachometers directly in RPM, with the most significant byte first.
 */
static void report_fans(void *unused)
{
	const uint8_t bank = pnp_read_hwm5_index(HWM_BASE, HWM_BANK_SELECT);
	uint16_t rpm[5];

	/* Bit 7 of the bank selector selects the vendor ID byte at 0x4f. */
	nuvoton_hwm_select_bank(HWM_BASE, 0x80);
	uint16_t vendor = pnp_read_hwm5_index(HWM_BASE, 0x4f) << 8;
	nuvoton_hwm_select_bank(HWM_BASE, 0);
	vendor |= pnp_read_hwm5_index(HWM_BASE, 0x4f);
	if (vendor != 0x5ca3) {
		nuvoton_hwm_select_bank(HWM_BASE, bank);
		printk(BIOS_WARNING, "Nuvoton: hardware monitor unavailable\n");
		return;
	}

	nuvoton_hwm_select_bank(HWM_BASE, 4);
	for (size_t i = 0; i < ARRAY_SIZE(rpm); i++) {
		rpm[i] = pnp_read_hwm5_index(HWM_BASE, 0xc0 + 2 * i) << 8;
		rpm[i] |= pnp_read_hwm5_index(HWM_BASE, 0xc1 + 2 * i);
	}
	nuvoton_hwm_select_bank(HWM_BASE, bank);

	printk(BIOS_INFO, "Nuvoton: fan RPM [1-5] %u %u %u %u %u\n",
	       rpm[0], rpm[1], rpm[2], rpm[3], rpm[4]);
}

BOOT_STATE_INIT_ENTRY(BS_PAYLOAD_LOAD, BS_ON_ENTRY, report_fans, NULL);
