/* SPDX-License-Identifier: GPL-2.0-only */

#include <bootblock_common.h>
#include <console/console.h>
#include <device/pnp_ops.h>
#include <halt.h>
#include <stdint.h>
#include <superio/nuvoton/common/nuvoton.h>
#include <superio/nuvoton/nct6779d/nct6779d.h>

#define SIO_GLOBAL	PNP_DEV(0x2e, 0)
#define SIO_COMA	PNP_DEV(0x2e, NCT6779D_SP1)

void bootblock_mainboard_early_init(void)
{
	uint16_t id;

	nuvoton_pnp_enter_conf_state(SIO_GLOBAL);
	id = pnp_read_config(SIO_GLOBAL, 0x20) << 8;
	id |= pnp_read_config(SIO_GLOBAL, 0x21);
	nuvoton_pnp_exit_conf_state(SIO_GLOBAL);
	if (id != 0xc562)
		halt();

	nuvoton_enable_serial(SIO_COMA, CONFIG_TTYS0_BASE);
}

void bootblock_mainboard_init(void)
{
	printk(BIOS_INFO, "Haswell-EP bootblock reached\n");
	die("DRAM initialization is not implemented\n");
}
