/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/pci_io_cfg.h>
#include <bootblock_common.h>
#include <console/console.h>
#include <device/pnp_ops.h>
#include <halt.h>
#include <stdint.h>
#include <southbridge/intel/common/lpc_def.h>
#include <southbridge/intel/wellsburg/gpio.h>
#include <southbridge/intel/wellsburg/lpc.h>
#include <superio/nuvoton/common/nuvoton.h>
#include <superio/nuvoton/nct6779d/nct6779d.h>

#include "hwm.h"

#define SIO_HWM		PNP_DEV(0x2e, NCT6779D_HWM_FPLED)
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

/* Board GPIO policy observed in the original SBPEI configuration.
 * GPIO inputs: 0, 2-5, 13, 14, 44, 46, 72, 73.
 * Outputs: 11, 19, 36, 51 high; 53 low.
 * The other owned mux bits were observed switching to native mode
 * before memory initialization. Unrelated mux/direction bits are retained.
 */
static const struct pch_gpio_masked_bank gpio_map[PCH_GPIO_BANKS] = {
	{ .mux_mask = 0x067f69ff, .gpio = 0x0008683d,
	  .input = 0x0000603d, .high = 0x00080800 },
	{ .mux_mask = 0x212bf0f6, .gpio = 0x00285010,
	  .input = 0x00005000, .high = 0x00080010 },
	{ .mux_mask = 0x00000330, .gpio = 0x00000300,
	  .input = 0x00000300 },
};

/* Enable the monitor before entering the pre-memory menu. */
static void enable_hwm(void)
{
	pci_io_write_config32(LPC_DEV, LPC_GEN1_DEC, LPC_IO(HWM_BASE, 8));
	nuvoton_pnp_enter_conf_state(SIO_HWM);
	/* Select PECI on pin 120 and LED functions on pins 39/40 when LPT is off. */
	pnp_unset_and_set_config(SIO_GLOBAL, 0x2c, 1, 0);
	pnp_unset_and_set_config(SIO_GLOBAL, 0x1b, 0, 1 << 6);
	pnp_set_logical_device(SIO_HWM);
	pnp_set_iobase(SIO_HWM, PNP_IDX_IO0, HWM_BASE);
	pnp_unset_and_set_config(SIO_HWM, PNP_IDX_EN, 0, 1);
	/* AAX99018 SioDxeInit: automatic S0 green / S3 yellow. */
	pnp_unset_and_set_config(SIO_HWM, 0xf7, 0xef, 0x87);
	pnp_unset_and_set_config(SIO_HWM, 0xf8, 0xef, 0x47);
	nuvoton_pnp_exit_conf_state(SIO_HWM);
	mainboard_hwm_init();
}

void bootblock_mainboard_init(void)
{
	enable_hwm();
	if (wellsburg_configure_gpio(gpio_map))
		printk(BIOS_INFO, "X99Z-V500: PCH GPIO ready at %04x\n", WELLSBURG_GPIOBASE);
	else
		printk(BIOS_ERR, "X99Z-V500: PCH GPIO initialization incomplete\n");
	printk(BIOS_INFO, "Haswell-EP bootblock reached\n");
}
