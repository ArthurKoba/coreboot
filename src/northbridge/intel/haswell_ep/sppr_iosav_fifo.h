/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_FIFO_H
#define NORTHBRIDGE_INTEL_HASWELL_EP_SPPR_IOSAV_FIFO_H

#include <stdbool.h>
#include <stdint.h>

struct hswep_sppr_iosav_fifo {
	uint32_t word0, word1;
};

static inline unsigned int hswep_sppr_fifo_parity(uint32_t pins)
{
	unsigned int parity = 0;

	for (; pins; pins >>= 1)
		parity ^= pins & 1;
	return parity;
}

/*
 * AAX99018 FFE32E59 -> FFE31B4B for monolithic DDR4, no auxiliary CA
 * fields. Arguments are already-resolved physical pin fields, not logical
 * DIMM/rank/row coordinates and not JEDEC command enums. This packs a
 * record only: it neither validates an ACT encoding nor launches the FIFO.
 */
static inline bool hswep_sppr_iosav_pack_fifo(unsigned int cs, uint32_t address17,
					      unsigned int bank4, unsigned int encoded_op,
					      unsigned int cke6,
					      struct hswep_sppr_iosav_fifo *out)
{
	if (!out || cs >= 10 || address17 > 0x1ffff || bank4 > 0xf ||
	    encoded_op < 8 || encoded_op > 0xf || cke6 > 0x3f)
		return false;

	uint32_t ca = address17 | (bank4 << 17) | (encoded_op << 21);
	uint32_t parity = hswep_sppr_fifo_parity(ca);

	out->word0 = address17 | (bank4 << 24);
	out->word1 = (0x3ffu & ~(1u << cs)) | (encoded_op << 12) | (cke6 << 24) |
		(parity << 31);
	return true;
}

#endif
