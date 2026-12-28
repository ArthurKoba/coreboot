/* SPDX-License-Identifier: GPL-2.0-only */

#include <console/console.h>
#include <superio/nuvoton/common/hwm.h>

#include "hwm.h"

#define CPU_FAN_BANK	2
#define PECI_TBASE	64
/* AAX99018 starts at half duty. Smart Fan steps down from this value. */
#define CPU_FAN_START	0x7f

/* Use the AAX99018 Setup form defaults, which differ from the saved NVRAM
 * variable. Temperatures use the PECI reference. Duty is in 1/255 units.
 */
static const struct nuvoton_fan_curve cpu_curve = {
	.name = "CPU_FAN",
	.bank = CPU_FAN_BANK,
	.step_enable_only = true,
	.source = NUVOTON_FAN_SOURCE_PECI0,
	.temp = { 25, 35, 45, 55 },
	.duty = { 40, 70, 100, 230 },
	.step_up_time = 10,
	.step_down_time = 10,
	.crit_temp = 60,
	.crit_duty = 255,
};

static bool hwm_present(void)
{
	/* Bit 7 of the bank selector selects the vendor ID byte at 0x4f. */
	nuvoton_hwm_select_bank(HWM_BASE, 0x80);
	uint16_t vendor = pnp_read_hwm5_index(HWM_BASE, 0x4f) << 8;
	nuvoton_hwm_select_bank(HWM_BASE, 0);
	vendor |= pnp_read_hwm5_index(HWM_BASE, 0x4f);
	return vendor == 0x5ca3;
}

static void cpu_fan_manual(uint8_t duty)
{
	nuvoton_hwm_select_bank(HWM_BASE, CPU_FAN_BANK);
	pnp_write_hwm5_index(HWM_BASE, NUVOTON_FAN_MANUAL_DUTY, duty);
	pnp_write_hwm5_index(HWM_BASE, NUVOTON_FAN_MODE_TEMP_TOLERANCE, 0);
}

void mainboard_hwm_init(void)
{
	const uint8_t bank = pnp_read_hwm5_index(HWM_BASE, HWM_BANK_SELECT);

	if (hwm_present()) {
		cpu_fan_manual(CPU_FAN_START);
		/* Keep full speed on a PECI error (NCT6779D, bank 2 CR 3f). */
		pnp_unset_and_set_hwm5_index(HWM_BASE, 0x3f, 3, 2);
		nuvoton_hwm_enable_peci(HWM_BASE, PECI_TBASE);
		nuvoton_hwm_configure_fan(HWM_BASE, &cpu_curve);
	} else {
		printk(BIOS_WARNING, "Nuvoton: hardware monitor unavailable\n");
	}
	nuvoton_hwm_select_bank(HWM_BASE, bank);
}

void mainboard_hwm_set_full(bool full)
{
	const uint8_t bank = pnp_read_hwm5_index(HWM_BASE, HWM_BANK_SELECT);

	if (hwm_present()) {
		cpu_fan_manual(full ? 0xff : CPU_FAN_START);
		if (!full) {
			/* The Smart Fan table survives manual mode. */
			pnp_write_hwm5_index(HWM_BASE, NUVOTON_FAN_MODE_TEMP_TOLERANCE,
					     NUVOTON_FAN_MODE_SMARTFAN_IV << 4);
		}
	}
	nuvoton_hwm_select_bank(HWM_BASE, bank);
}

void mainboard_hwm_report(void)
{
	const uint8_t bank = pnp_read_hwm5_index(HWM_BASE, HWM_BANK_SELECT);
	uint16_t rpm[5];

	if (!hwm_present()) {
		nuvoton_hwm_select_bank(HWM_BASE, bank);
		printk(BIOS_WARNING, "Nuvoton: hardware monitor unavailable\n");
		return;
	}

	nuvoton_hwm_select_bank(HWM_BASE, CPU_FAN_BANK);
	const uint8_t mode = pnp_read_hwm5_index(HWM_BASE, NUVOTON_FAN_MODE_TEMP_TOLERANCE) >> 4;
	const uint8_t duty = pnp_read_hwm5_index(HWM_BASE, NUVOTON_FAN_MANUAL_DUTY);
	nuvoton_hwm_select_bank(HWM_BASE, 0);
	const uint8_t pwm = pnp_read_hwm5_index(HWM_BASE, 0x03);
	/* Monitor 2 is the temperature actually selected by CPUFANOUT. */
	const int8_t temp = pnp_read_hwm5_index(HWM_BASE, 0x75);
	nuvoton_hwm_select_bank(HWM_BASE, 7);
	const bool alive = pnp_read_hwm5_index(HWM_BASE, 0x1f) & 1;
	const bool error = pnp_read_hwm5_index(HWM_BASE, 0x24) & 1;

	/* Bank 4 provides RPM directly, high byte first. */
	nuvoton_hwm_select_bank(HWM_BASE, 4);
	for (size_t i = 0; i < ARRAY_SIZE(rpm); i++) {
		rpm[i] = pnp_read_hwm5_index(HWM_BASE, 0xc0 + 2 * i) << 8;
		rpm[i] |= pnp_read_hwm5_index(HWM_BASE, 0xc1 + 2 * i);
	}
	nuvoton_hwm_select_bank(HWM_BASE, bank);

	const char *control = mode == NUVOTON_FAN_MODE_SMARTFAN_IV ? "auto" :
			      mode == 0 && duty == 255 ? "full" : "other";

	printk(BIOS_INFO, "Nuvoton: CPU fan %s PWM=%u/255 PECI=%s\n", control, pwm,
	       !alive ? "offline" : error ? "FCS error" : "ok");
	if (alive && !error)
		printk(BIOS_INFO, "Nuvoton: PECI control=%d (Tbase=%u)\n", temp, PECI_TBASE);
	printk(BIOS_INFO, "Nuvoton: fan RPM [1-5] %u %u %u %u %u\n",
	       rpm[0], rpm[1], rpm[2], rpm[3], rpm[4]);
}
