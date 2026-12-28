/* SPDX-License-Identifier: GPL-2.0-only */

#include <console/console.h>
#include <mrc_cache.h>
#include <southbridge/intel/wellsburg/pm.h>
#include <string.h>
#include "raminit_internal.h"
#include "training_cache.h"

/* Invalidate on any change to the register layout or training policy. */
#define TRAINING_VERSION 3

struct hswep_training_key {
	uint32_t cpu, capid1, capid3, capid4, capid6;
	uint32_t mts, channels, mr[7];
	spd_ddr4_raw_data spd[HSWEP_CHANNELS];
};

struct nibble_state {
	uint32_t rx, strobe, phase_offset;
};

struct channel_state {
	uint32_t rt, io, comp, cycle;
	struct nibble_state lane[HSWEP_TX_RANKS][2 * HSWEP_MAX_LANES];
};

static struct training_frame {
	struct hswep_training_key key;
	struct channel_state channel[HSWEP_CHANNELS];
} frame;

static bool pending;

bool hswep_prepare_training_cache(
	const struct hswep_dimm_slot slots[][HSWEP_SLOTS_PER_CHANNEL],
	const struct hswep_spd_inventory *inventory, const struct hswep_memory_caps *caps,
	uint32_t cpu, uint32_t capid4, uint32_t mask, const uint32_t mr[7])
{
	pending = false;
	if (!inventory->scan_complete || !inventory->timing_constraints_valid ||
	    inventory->candidate_mts != 2133 || !mask || mask >= (1u << HSWEP_CHANNELS))
		return false;

	struct hswep_training_key *key = &frame.key;
	memset(&frame, 0, sizeof(frame));
	key->cpu = cpu;
	key->capid1 = caps->capid1;
	key->capid3 = caps->capid3;
	key->capid4 = capid4;
	key->capid6 = caps->capid6;
	key->mts = inventory->candidate_mts;
	key->channels = mask;
	memcpy(key->mr, mr, sizeof(key->mr));

	unsigned int seen = 0, count = 0;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(mask & (1u << ch)))
			continue;

		/* Match the complete SPD by physical channel, including serial number. */
		const struct dimm_attr_ddr4_st *dimm = slots[ch][0].dimm;
		if (!dimm || slots[ch][0].state != HSWEP_SLOT_POPULATED)
			return false;
		const bool rdimm = dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM;
		if ((!rdimm && dimm->dimm_type != SPD_DDR4_DIMM_TYPE_UDIMM) ||
		    dimm->ecc_extension != rdimm || dimm->ranks != (rdimm ? 2 : 1) ||
		    dimm->sdram_width != (rdimm ? 0 : 1))
			return false;
		for (unsigned int seg = 0; seg < ARRAY_SIZE(inventory->endpoint); seg++) {
			for (unsigned int sa = 0; sa < ARRAY_SIZE(inventory->endpoint[seg]); sa++) {
				const struct hswep_spd_endpoint *ep = &inventory->endpoint[seg][sa];
				if (&ep->dimm != dimm || !ep->valid || !ep->geometry_valid ||
				    ep->result != HSWEP_SMBUS_OK || ep->timing_status != SPD_STATUS_OK)
					continue;
				memcpy(key->spd[ch], ep->raw, sizeof(ep->raw));
				seen |= 1u << ch;
				count++;
			}
		}
	}
	return seen == mask && count == inventory->count;
}

/* Never replay register addresses, reserved fields or live analog calibration.
 * Only the per-rank fields changed by RCVEN, MPR, WL and TxDQ are retained.
 */
static bool field(volatile uint8_t *reg, uint32_t mask, uint32_t *value, bool restore)
{
	uint32_t current = read32(reg);
	if (current == UINT32_MAX)
		return false;
	if (!restore) {
		*value = current & mask;
		return true;
	}
	return imc_write_checked(reg, (current & ~mask) | (*value & mask));
}

static bool transfer_channel(const struct hswep_rcven_config *cfg, unsigned int ch,
			     struct channel_state *s, bool restore)
{
	volatile uint8_t *aux = cfg->channel[ch].aux;
	volatile uint8_t *csr = cfg->channel[ch].csr;
	const struct hswep_ddrio_feedback_config *d = &cfg->channel[ch].ddrio;

	const unsigned int ranks = d->ranks;
	if (!ranks || ranks > HSWEP_TX_RANKS)
		return false;
	if (!field(aux + RCVEN_RANK_RT, (1u << (8 * ranks)) - 1, &s->rt, restore) ||
	    !field(aux + RCVEN_RANK_IO, (1u << (4 * ranks)) - 1, &s->io, restore) ||
	    !field(aux + RCVEN_IO_COMP, 0xff, &s->comp, restore) ||
	    !field(csr + 0x20c, 0x700, &s->cycle, restore))
		return false;

	for (unsigned int n = 0; n < ddrio_nibbles(d); n++) {
		volatile uint8_t *byte = ddrio_byte(d, n / 2);
		volatile uint8_t *base = byte + (n % 2) * 0x100;
		const uint32_t reference = read32(byte + 0x2dc);
		if (reference == UINT32_MAX)
			return false;
		for (unsigned int r = 0; r < ranks; r++) {
			struct nibble_state *lane = &s->lane[r][n];
			volatile uint8_t *rank = base + 4 * r;
			uint32_t data = tx_phase_word(reference, lane->phase_offset);
			if (!field(rank + 0x200, 0xffffff, &lane->rx, restore) ||
			    !field(rank + 0x260, 0xffffff, &data, restore) ||
			    !field(rank + 0x240, 0x7fffc0, &lane->strobe, restore))
				return false;
			if (!restore) {
				lane->phase_offset = (data - (reference >> 13)) & 63;
				if (tx_phase_word(reference, lane->phase_offset) != data)
					return false;
			}
		}
	}
	return true;
}

enum hswep_cache_status hswep_restore_training(const struct hswep_rcven_config *cfg)
{
	size_t size;
	const struct training_frame *saved =
		mrc_cache_current_mmap_leak(MRC_TRAINING_DATA, TRAINING_VERSION, &size);
	if (!saved || size != sizeof(frame) || memcmp(&saved->key, &frame.key, sizeof(frame.key)))
		return CACHE_MISS;

	/* Reuse the one-shot PCU reset marker. A reset during replay forces
	 * the next boot down the cold path, even if the cache remains valid. */
	if (!wellsburg_arm_dram_reset(true))
		return CACHE_MISS;
	memcpy(frame.channel, saved->channel, sizeof(frame.channel));
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		if ((cfg->channel_mask & (1u << ch)) &&
		    !transfer_channel(cfg, ch, &frame.channel[ch], true))
			return CACHE_FAILED;

	const uint32_t normal = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE;
	volatile uint8_t *init = cfg->global + IMC_INIT_STATE;
	if (read32(init) != normal || !imc_write_checked(init, normal & ~IMC_REFRESH_ENABLE))
		return CACHE_FAILED;
	const bool sampled = reset_sampling(cfg->global, normal & ~IMC_REFRESH_ENABLE);
	if (!imc_write_checked(init, normal) || !sampled)
		return CACHE_FAILED;

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(cfg->channel_mask & (1u << ch)))
			continue;
		struct hswep_rank_probe probe;
		enum hswep_wl_status status = hswep_probe_ranks(cfg, ch, false, &probe);
		if (status != WL_COMPLETE) {
			printk(BIOS_WARNING, "IMC cache CH%u probe failed (%u) %x/%x %x/%x %x/%x\n",
			       ch, status, probe.initial[0], probe.initial[1], probe.read[0], probe.read[1],
			       probe.inverse[0], probe.inverse[1]);
			return CACHE_FAILED;
		}
	}
	/* Publish the same training record to ramstage on both paths. The
	 * MRC driver skips the flash update when its hash is unchanged.
	 */
	pending = true;
	return CACHE_RESTORED;
}

void hswep_capture_training(const struct hswep_rcven_config *cfg)
{
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		if ((cfg->channel_mask & (1u << ch)) &&
		    !transfer_channel(cfg, ch, &frame.channel[ch], false))
			return;
	pending = true;
}

void hswep_stash_training(void)
{
	if (!pending)
		return;
	pending = false;
	if (mrc_cache_stash_data(MRC_TRAINING_DATA, TRAINING_VERSION, &frame, sizeof(frame)))
		printk(BIOS_WARNING, "IMC training cache unavailable\n");
}
