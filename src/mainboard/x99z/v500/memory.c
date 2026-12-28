/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/imc_smbus.h>

/* The two DDR4 connectors are wired to address 54h on separate
 * segments. Preserve the physical channel number with either one empty. */
bool mainboard_get_dimm_slots(const struct hswep_spd_inventory *inv,
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL])
{
	if (!inv || !slots || !inv->scan_complete || !inv->timing_constraints_valid ||
	    !inv->count)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			slots[ch][slot].state = slot ? HSWEP_SLOT_UNROUTED : HSWEP_SLOT_EMPTY;
			slots[ch][slot].dimm = NULL;
		}
	}
	unsigned int populated = 0;
	for (unsigned int seg = 0; seg < 2; seg++) {
		const struct hswep_spd_endpoint *ep = &inv->endpoint[seg][4];
		if (ep->result == HSWEP_SMBUS_NO_RESPONSE)
			continue;
		if (ep->result != HSWEP_SMBUS_OK || !ep->valid || !ep->geometry_valid)
			return false;
		slots[2 * seg + 1][0] = (struct hswep_dimm_slot) {
			.state = HSWEP_SLOT_POPULATED, .dimm = &ep->dimm,
		};
		populated++;
	}
	return populated == inv->count;
}

/* Initial 1DPC settings. Final ODT and Vref require training. */
bool mainboard_ddr4_policy(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	unsigned int mts, struct hswep_ddr4_policy *policy)
{
	const struct dimm_attr_ddr4_st *first = NULL;
	if (!slots || !policy)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			const struct hswep_dimm_slot *s = &slots[ch][slot];
			if (s->state != HSWEP_SLOT_POPULATED)
				continue;
			const struct dimm_attr_ddr4_st *d = s->dimm;
			if (!(ch & 1) || slot || !d || (first && d->dimm_type != first->dimm_type))
				return false;
			if (!first)
				first = d;
			if (d->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM) {
				if (!d->rcd.valid || d->ranks != 2 || d->sdram_width != 0 ||
				    !d->ecc_extension || d->row_bits > 17)
					return false;
			} else if (d->dimm_type != SPD_DDR4_DIMM_TYPE_UDIMM ||
				   d->ranks != 1 || d->sdram_width != 1 || d->ecc_extension) {
				return false;
			}
		}
	}
	if (!first)
		return false;

	/* AAX99018, FFDEB090: 1DPC slot 0 uses 0x09 (1R) or 0x8c (2R)
	 * for each populated rank across all supported speed bins.
	 */
	const bool dual = first->ranks == 2;
	*policy = (struct hswep_ddr4_policy) {
		.x4 = first->sdram_width == 0,
		.rtt_nom = dual ? DDR4_MR1_RTT_NOM_RZQ_1 : DDR4_MR1_RTT_NOM_RZQ_4,
		.drive = DDR4_MR1_ODIMP_RZQ_7,
		.rtt_wr = dual ? DDR4_MR2_RTT_WR_RZQ_1 : DDR4_MR2_RTT_WR_OFF,
		.rtt_park = DDR4_MR5_RTT_PARK_RZQ_4,
		/* Range 1, 0.65% steps from 60%. With 1Rx8 the 75% seed
		 * gives a wider write eye than 71% under burst traffic. */
		.vref = ((dual ? 74 : 75) - 60) * 100 / 65,
		/* At 2666 the MPR midpoint is late under cached reads.
		 * The measured stable region spans -6 to -2 PI steps. */
		.read_dqs_offset = !dual && mts == 2666 ? -4 : 0,
	};
	return true;
}
