/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/io.h>
#include <arch/pci_io_cfg.h>
#include <stdint.h>
#include <southbridge/intel/common/lpc_def.h>
#include <southbridge/intel/common/pmutil.h>
#include <southbridge/intel/common/rcba.h>

#include "gpio.h"
#include "pm.h"

#define LPC_DEV		PCI_DEV(0, 31, 0)
#define LPC_ID		0x8d448086
#define ACPI_CNTL	0x44
#define GPIO_CNTL	0x4c
#define GPIO_EN		(1 << 4)
#define GPIO_LOCK	1

_Static_assert(WELLSBURG_GPIOBASE >= 0x100 && WELLSBURG_GPIOBASE <= 0xff80 &&
	       !(WELLSBURG_GPIOBASE & 0x7f) &&
	       WELLSBURG_GPIOBASE != WELLSBURG_PMBASE, "Invalid Wellsburg GPIOBASE");

static bool qualified(void)
{
	return pci_io_read_config32(LPC_DEV, 0) == LPC_ID &&
		pci_io_read_config32(LPC_DEV, RCBA) == (CONFIG_FIXED_RCBA_MMIO_BASE | 1) &&
		pci_io_read_config32(LPC_DEV, D31F0_PMBASE) == (WELLSBURG_PMBASE | 1) &&
		pci_io_read_config8(LPC_DEV, ACPI_CNTL) == 0x80;
}

bool wellsburg_gpio_snapshot(struct pch_gpio_bank_state state[PCH_GPIO_BANKS])
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	bool ready = qualified() &&
		pci_io_read_config32(LPC_DEV, GPIOBASE) == (WELLSBURG_GPIOBASE | 1) &&
		(pci_io_read_config8(LPC_DEV, GPIO_CNTL) & ~GPIO_LOCK) == GPIO_EN &&
		pch_gpio_read_banks(WELLSBURG_GPIOBASE, state);

	outl(saved, PCI_IO_CONFIG_INDEX);
	return ready;
}

/* Intel 330788-003 sections 12.1.15-16 and 12.11. Never clear GPIO lockdown.
 * GPIO level reads report the pin, not the output latch. Preload declared
 * outputs before switching mux/direction; verify driven pins afterwards.
 * For other pins retain the sampled level, without claiming their hidden
 * output latches can be read. Leave inversion, blink and reset policy alone.
 */
bool wellsburg_configure_gpio(const struct pch_gpio_masked_bank map[PCH_GPIO_BANKS])
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	const uint32_t base = WELLSBURG_GPIOBASE | 1;
	bool ready = false;
	uint32_t gpiobase;
	uint8_t gc;

	if (!pch_gpio_masked_map_valid(map) || !qualified())
		goto out;

	gpiobase = pci_io_read_config32(LPC_DEV, GPIOBASE);
	gc = pci_io_read_config8(LPC_DEV, GPIO_CNTL);
	if ((gpiobase != 1 && gpiobase != base) ||
	    (gc != 0 && gc != GPIO_EN) || ((gc & GPIO_EN) && gpiobase != base))
		goto out;
	if (gpiobase != base) {
		pci_io_write_config32(LPC_DEV, GPIOBASE, base);
		if (pci_io_read_config32(LPC_DEV, GPIOBASE) != base)
			goto out;
	}
	if (!(gc & GPIO_EN)) {
		pci_io_write_config8(LPC_DEV, GPIO_CNTL, GPIO_EN);
		if (pci_io_read_config8(LPC_DEV, GPIO_CNTL) != GPIO_EN)
			goto out;
	}
	ready = pch_gpio_configure_masked(WELLSBURG_GPIOBASE, map);
out:
	outl(saved, PCI_IO_CONFIG_INDEX);
	return ready;
}
