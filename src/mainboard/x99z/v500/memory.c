/* SPDX-License-Identifier: GPL-2.0-only */

#include <northbridge/intel/haswell_ep/imc_smbus.h>

/* The two DDR4 connectors are wired to address 54h on separate
 * segments. Preserve the physical channel number with either one empty. */
static unsigned int ddr4_channel(unsigned int segment)
{
	return 2 * segment + 1;
}

bool mainboard_spd_selected(unsigned int mask, unsigned int segment, unsigned int slave)
{
	return segment < 2 && slave == 4 && (mask & (1u << ddr4_channel(segment)));
}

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
		if (ep->excluded || ep->result == HSWEP_SMBUS_NO_RESPONSE)
			continue;
		if (ep->result != HSWEP_SMBUS_OK || !ep->valid || !ep->geometry_valid)
			return false;
		slots[ddr4_channel(seg)][0] = (struct hswep_dimm_slot) {
			.state = HSWEP_SLOT_POPULATED, .dimm = &ep->dimm,
		};
		populated++;
	}
	return populated == inv->count;
}

/* Initial 1DPC settings. Final ODT and Vref require training. */
static struct hswep_ddr4_policy dimm_policy(const struct dimm_attr_ddr4_st *d,
					     unsigned int mts)
{
	/* AAX99018, FFDEB090: 1DPC slot 0 uses 0x09 (1R) or 0x8c (2R)
	 * for each populated rank across all supported speed bins.
	 */
	const bool dual = d->ranks == 2;
	const bool tuned_1rx8 = !dual && d->sdram_width == 1 && !d->ecc_extension;
	const unsigned int vref = dual ? 74 : (tuned_1rx8 ? 75 : 71);
	return (struct hswep_ddr4_policy) {
		.x4 = d->sdram_width == 0,
		.rtt_nom = dual ? DDR4_MR1_RTT_NOM_RZQ_1 : DDR4_MR1_RTT_NOM_RZQ_4,
		.drive = DDR4_MR1_ODIMP_RZQ_7,
		.rtt_wr = dual ? DDR4_MR2_RTT_WR_RZQ_1 : DDR4_MR2_RTT_WR_OFF,
		.rtt_park = DDR4_MR5_RTT_PARK_RZQ_4,
		/* Range 1, 0.65% steps from 60%. With 1Rx8 the 75% seed
		 * gives a wider write eye than 71% under burst traffic. */
		.vref = (vref - 60) * 100 / 65,
		/* At 2666 the MPR midpoint is late under cached reads.
		 * The measured stable region spans -6 to -2 PI steps. */
		.read_dqs_offset = tuned_1rx8 && mts == 2666 ? -4 : 0,
	};
}

bool mainboard_ddr4_policy(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	unsigned int mts, struct hswep_ddr4_policy policy[HSWEP_CHANNELS])
{
	const struct dimm_attr_ddr4_st *first = NULL;

	if (!slots || !policy)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			const struct hswep_dimm_slot *s = &slots[ch][slot];
			const struct dimm_attr_ddr4_st *d = s->dimm;

			if (s->state != HSWEP_SLOT_POPULATED)
				continue;
			if (!(ch & 1) || slot || !d || !hswep_training_profile_supported(d))
				return false;
			/* RDIMM termination, chip selects and Vref are per channel. */
			if (first && (d->dimm_type != first->dimm_type ||
				      (!d->rcd.valid && d->ranks != first->ranks) ||
				      d->sdram_width != first->sdram_width ||
				      d->ecc_extension != first->ecc_extension))
				return false;
			first = d;
			policy[ch] = dimm_policy(d, mts);
		}
	}
	return first != NULL;
}
