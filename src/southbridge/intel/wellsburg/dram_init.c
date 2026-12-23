/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/io.h>
#include <arch/pci_io_cfg.h>
#include <device/pci_ops.h>
#include <stddef.h>
#include <stdint.h>
#include <southbridge/intel/common/pmutil.h>

#include "lpc.h"
#include "pm.h"

#define PMCON2_DISB (1u << 7)
#define PMCON2_LOW_W1C 0x1fu

/* C610/X99 PCH 330788-003 section 12.9.1.2: preserve PHY policy in the
 * upper byte and never acknowledge the neighboring status bits. */
static bool update_dram_init(bool busy, bool *was_busy)
{
	const uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	bool ok = false;

	if (pci_io_read_config32(LPC_DEV, 0) != LPC_ID)
		goto out;
	const uint8_t before = pci_io_read_config8(LPC_DEV, D31F0_GEN_PMCON_2);
	if (before == UINT8_MAX)
		goto out;
	const bool was_set = (before & PMCON2_DISB) != 0;
	if (was_busy)
		*was_busy = was_set;
	if (was_set != busy) {
		const uint8_t value = (before & ~(PMCON2_DISB | PMCON2_LOW_W1C))
				      | (busy ? PMCON2_DISB : 0);
		pci_io_write_config8(LPC_DEV, D31F0_GEN_PMCON_2, value);
		const uint8_t after = pci_io_read_config8(LPC_DEV, D31F0_GEN_PMCON_2);
		if (after == UINT8_MAX || (after & PMCON2_DISB) != (value & PMCON2_DISB))
			goto out;
	}
	ok = true;
out:
	outl(saved, PCI_IO_CONFIG_INDEX);
	return ok;
}

enum wellsburg_dram_init wellsburg_begin_dram_init(void)
{
	bool was_busy;

	if (!update_dram_init(true, &was_busy))
		return WELLSBURG_DRAM_INIT_UNAVAILABLE;
	return was_busy ? WELLSBURG_DRAM_INIT_INTERRUPTED : WELLSBURG_DRAM_INIT_FRESH;
}

bool wellsburg_finish_dram_init(void)
{
	return update_dram_init(false, NULL);
}
