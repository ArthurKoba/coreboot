/* SPDX-License-Identifier: GPL-2.0-only */

#include <commonlib/helpers.h>
#include <console/console.h>
#include <timer.h>
#include "../early_diag.h"
#include "../early_fabric.h"
#include "../raminit_internal.h"
#include "hooks.h"

/* This IMC profile populates at most ranks 0 and 1 on each channel.
 * Read the rank function without clearing counters or enabling SDDC.
 */
void hswep_diag_ecc_snapshot(struct hswep_ecc_snapshot *snapshot)
{
	const struct hswep_memory_map *map = hswep_current_map();
	int bus = hswep_uncore_bus();

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->ecc || !map->rank_mask[ch])
			continue;
		snapshot->counts[ch] = snapshot->tags[ch] = UINT32_MAX;
		if (bus < 0)
			continue;
		volatile uint8_t *aux = (void *)HSWEP_ECAM_FN(bus, 20 + ch / 2, 2 + ch % 2);

		if (read32(aux) != read32(hswep_current_decoders()->csr[ch]) + 0x20000)
			continue;
		snapshot->counts[ch] = read32(aux + 0x104);
		snapshot->tags[ch] = read32(aux + 0x140);
	}
}

bool hswep_diag_ecc_result(const struct hswep_ecc_snapshot *before)
{
	struct hswep_ecc_snapshot after;

	hswep_diag_ecc_snapshot(&after);
	struct hswep_ecc_delta delta = hswep_diag_ecc_delta(before, &after, true);

	return !delta.changed && !delta.prior_overflow;
}

struct hswep_ecc_delta hswep_diag_ecc_delta(const struct hswep_ecc_snapshot *before,
					    const struct hswep_ecc_snapshot *after, bool report)
{
	const struct hswep_memory_map *map = hswep_current_map();
	struct hswep_ecc_delta delta = { 0 };

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->ecc || !map->rank_mask[ch])
			continue;
		if (before->tags[ch] == UINT32_MAX || after->tags[ch] == UINT32_MAX) {
			if (report)
				printk(BIOS_ERR, "ECC CH%u rank counters unavailable\n", ch);
			delta.unavailable = delta.changed = true;
			continue;
		}
		for (unsigned int r = 0; r < 2; r++) {
			if (!(map->rank_mask[ch] & BIT(r)))
				continue;
			struct hswep_rank_ecc a = hswep_rank_ecc(before->counts[ch],
								before->tags[ch], r);
			struct hswep_rank_ecc b = hswep_rank_ecc(after->counts[ch],
								after->tags[ch], r);

			/* A warm reset can leave the overflow bit and device tag set. */
			if (a.counter & BIT(15))
				delta.prior_overflow = true;
			if (a.counter != b.counter || a.tag != b.tag)
				delta.changed = true;
			if (b.counter < a.counter ||
			    (a.counter != b.counter && (b.counter & BIT(15))))
				delta.overflow = true;
			else
				delta.count += b.counter - a.counter;
			if (!report)
				continue;
			printk(BIOS_INFO, "ECC CH%u R%u count=%u->%u overflow=%u->%u "
			       "device=%u->%u en=%u->%u\n", ch, r, a.counter & 0x7fff,
			       b.counter & 0x7fff, a.counter >> 15, b.counter >> 15,
			       a.tag & 63, b.tag & 63, a.tag >> 7, b.tag >> 7);
		}
	}
	return delta;
}

bool hswep_test_ecc_scrub(enum hswep_ecc_mode mode)
{
	const struct hswep_memory_map *map = hswep_current_map();
	const struct hswep_decoders *dev = hswep_current_decoders();
	const uint32_t required = IMC_DDR4_TRAINING_MODE | IMC_ECC_ENABLE;
	struct stopwatch sw;

	printk(BIOS_INFO, "ECC test mode=%u MCMTR=%08x INIT=%08x\n", mode,
	       read32(dev->imc + IMC_MCMTR), read32(dev->imc + IMC_INIT_STATE));
	if (read32(dev->imc + IMC_MCMTR) != required || !hswep_check_mca(HSWEP_MCA_STRICT))
		return false;

	/* IOSAV owns DRAM before NORMAL. A CPU control run must wait until
	 * MRC_DONE and use the exact same map and reader as the sequencer. */
	if (mode != HSWEP_ECC_CPU && !hswep_iosav_scrub(map, dev, mode))
		return false;
	if (!hswep_begin_normal() || !hswep_complete_handoff(dev, map))
		return false;
	if (mode == HSWEP_ECC_CPU) {
		stopwatch_init(&sw);
		if (!hswep_walk_dram(map, DRAM_FILL_PATTERN))
			return false;
		printk(BIOS_INFO, "ECC CPU fill ms=%u\n",
		       (unsigned int)stopwatch_duration_msecs(&sw));
	}

	printk(BIOS_INFO, "ECC before read\n");
	if (!hswep_check_mca(HSWEP_MCA_STRICT))
		return false;
	stopwatch_init(&sw);
	bool verified = hswep_walk_dram(map, mode == HSWEP_ECC_CPU ?
					DRAM_CHECK_PATTERN : DRAM_CHECK_ZERO);
	printk(BIOS_INFO, "ECC after read ms=%u verified=%u\n",
	       (unsigned int)stopwatch_duration_msecs(&sw), verified);
	return hswep_check_mca(HSWEP_MCA_STRICT) && verified && hswep_finish_normal() &&
	       hswep_check_mca(HSWEP_MCA_STRICT);
}
