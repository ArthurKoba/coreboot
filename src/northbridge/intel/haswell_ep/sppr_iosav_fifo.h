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

/* AAX99018 FFE2BC5F tests the DIMM-local rank index, not its mapped CS. */
static inline bool hswep_sppr_mrs_mirror_required(unsigned int dimm_rank, bool dimm_mirrored)
{
	return dimm_mirrored && (dimm_rank & 1);
}

/* Map an externally qualified odd-rank mirror to pins. Source: AAX99018
 * FFE2AC6F and FFE2ACC0. Rank number is intentionally not an argument:
 * the caller must first resolve both the mirror condition and physical CS.
 */
static inline uint32_t hswep_sppr_mirror_mrs_address(uint32_t address)
{
	const uint32_t pairs = 0xa8u;

	return (address & 0xd607u) | ((address >> 1) & pairs) |
		((address & pairs) << 1) | ((address >> 2) & 0x800u) |
		((address & 0x800u) << 2);
}

/* Model the ordinary MR0/MR4 records from FFE2BC5F. This does not select
 * RDIMM side policy, write an MR shadow, launch IOSAV, or validate PPR mode.
 */
static inline bool hswep_sppr_iosav_pack_mrs(unsigned int cs, uint32_t address,
					     unsigned int mr, bool mirror, bool side_b,
					     unsigned int cke6,
					     struct hswep_sppr_iosav_fifo *out)
{
	if ((mr != 0 && mr != 4) || address > 0xffff)
		return false;
	if (mirror) {
		address = hswep_sppr_mirror_mrs_address(address);
		mr = ((mr & 5u) << 1) | ((mr >> 1) & 5u);
	}
	if (side_b) {
		address ^= 0x2bf8u;
		mr ^= 0xfu;
	}
	return hswep_sppr_iosav_pack_fifo(cs, address, mr, 8, cke6, out);
}

#endif
