/* SPDX-License-Identifier: GPL-2.0-only */

#include <console/console.h>
#include <commonlib/helpers.h>
#include "early_fabric.h"
#include "raminit_internal.h"
#include "memory_map.h"

#define SAD_DRAM(i) (0x60 + 8 * (i))
#define SAD_TARGET(i) (0x64 + 8 * (i))
#define HA_TAD(i) (0x40 + 4 * (i))
#define IMC_TAD(i) (0x80 + 4 * (i))
#define TAD_OFFSET(i) (0x90 + 4 * (i))
#define RIR_LIMIT(i) (0x108 + 4 * (i))
#define RIR_TARGET(i) (0x120 + 4 * (i))

/* FFE4842F and FFE483BE. Every TAD limit is inclusive in 64 MiB
 * units. Subtract the origin before removing the interleave bit. */
static void add_span(struct hswep_memory_map *map, uint32_t end, uint32_t origin,
		     unsigned int a, unsigned int b)
{
	unsigned int i = map->spans++;
	uint32_t targets = a | (b << 2) | (a << 4) | (b << 6);
	map->tad[i] = ((end / 64 - 1) << 12) | ((a != b) << 8) | targets;
	map->offset[i] = origin;
}

bool hswep_plan_memory_map(const struct hswep_imc_geometry *geometry, uint32_t mmio_mib,
			   struct hswep_memory_map *out)
{
	struct hswep_memory_map map = { 0 };
	unsigned int channels[2], count = 0, mask = 0;
	uint32_t total = 0;
	if (!geometry || !out || !mmio_mib || mmio_mib >= 4096 || mmio_mib % 256)
		return false;

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		const struct hswep_dimm_geometry *g = geometry->slot[ch];
		for (unsigned int j = 1; j < HSWEP_SLOTS_PER_CHANNEL; j++)
			if (g[j].rank_mask || g[j].size_mib)
				return false;
		if (!g->rank_mask && !g->size_mib)
			continue;
		if (count == ARRAY_SIZE(channels) || !g->size_mib || g->size_mib % 512 ||
		    g->size_mib > 2048 * 512 || (g->rank_mask != 1 && g->rank_mask != 3))
			return false;
		channels[count++] = ch;
		mask |= 1u << ch;
		total += g->size_mib;
		/* FFE4860F. One contiguous region per symmetric DIMM.
		 * Haswell-EP uses rank target bits 19:16, not Broadwell's 23:20. */
		map.rank_mask[ch] = g->rank_mask;
		bool dual = g->rank_mask == 3;
		map.rir[ch] = (1u << 31) | ((uint32_t)dual << 28) |
			      ((g->size_mib / 512 - 1) << 1);
		for (unsigned int i = 0; i < ARRAY_SIZE(map.target[ch]); i++)
			map.target[ch][i] = (dual ? (i & 1u) : 0) << 16;
	}
	if (!count || mask != geometry->channel_mask || total != geometry->total_mib)
		return false;

	/* FFE48239 and FFE48786. Keep ECAM and the flash aperture outside
	 * DRAM. Node zero and HA zero have an all-zero SAD target list. */
	map.ecc = geometry->ecc;
	map.low_mib = MIN(total, mmio_mib);
	uint32_t hole = 4096 - map.low_mib;
	map.top_mib = total > map.low_mib ? total + hole : 4096;
	map.sad[0] = (map.low_mib - 64) | 1;
	map.sad[1] = 4096 - 64;
	map.sad[2] = (map.top_mib - 64) | (total > map.low_mib);

	unsigned int a = channels[0], b = channels[count - 1];
	uint32_t sa = geometry->slot[a][0].size_mib, sb = geometry->slot[b][0].size_mib;
	uint32_t common = count * MIN(sa, sb);
	unsigned int tail = sa > sb ? a : b;
	add_span(&map, MIN(common, map.low_mib), 0, a, b);
	if (common > map.low_mib)
		add_span(&map, common + hole, hole, a, b);
	if (common < total) {
		/* Both channels have consumed common / 2 MiB. The larger one
		 * continues there without interleaving. */
		if (common < map.low_mib)
			add_span(&map, map.low_mib, common / 2, tail, tail);
		if (total > map.low_mib)
			add_span(&map, map.top_mib, common / 2 + hole, tail, tail);
	}
	*out = map;
	return true;
}

/* Exclude the legacy VGA/PAM window and the entire PCI aperture. */
unsigned int hswep_dram_ranges(const struct hswep_memory_map *map,
			       struct hswep_dram_range ranges[HSWEP_DRAM_RANGES])
{
	if (!map || !ranges || !map->spans || map->low_mib < 2 || map->low_mib > 2048 ||
	    map->top_mib < 4096 || (map->top_mib > 4096 && map->low_mib != 2048) ||
	    (map->low_mib | map->top_mib) & 63)
		return 0;
	ranges[0] = (struct hswep_dram_range) { 0, 0xa0000 };
	ranges[1] = (struct hswep_dram_range) { 1u << 20, (uint64_t)map->low_mib << 20 };
	if (map->top_mib == 4096)
		return 2;
	ranges[2] = (struct hswep_dram_range) { 1ull << 32, (uint64_t)map->top_mib << 20 };
	return 3;
}

static bool decoder_ids(const struct hswep_decoders *d, const struct hswep_memory_map *map)
{
	if (!d || !map || !d->imc || !d->sad || !d->ha || !d->iio ||
	    read32(d->imc) != HSWEP_IMC0_ID || read32(d->iio) != HSWEP_IIO_ID ||
	    read32(d->sad) != 0x2ffc8086 || read32(d->ha) != 0x2fa08086)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		if (map->rir[ch] && (!d->channel[ch] ||
		    read32(d->channel[ch]) != 0x2faa8086u + (ch << 16)))
			return false;
	return true;
}

static bool program_channel(volatile uint8_t *tad, const struct hswep_memory_map *map,
			    unsigned int ch)
{
	for (unsigned int i = 0; i < map->spans; i++)
		if (!imc_write_checked(tad + TAD_OFFSET(i), map->offset[i]))
			return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(map->target[ch]); i++)
		if (!imc_write_checked(tad + RIR_TARGET(i), map->target[ch][i]))
			return false;
	/* FFE47DDA and FFE48685: unused RIR entries have zero ways,
	 * targets and enable, but retain the last inclusive limit. A reset
	 * limit breaks two-way decoding from 512 MiB onwards. */
	for (unsigned int i = 1; i < 5; i++)
		if (!imc_write_checked(tad + RIR_LIMIT(i), map->rir[ch] & 0x3ffe))
			return false;
	return imc_write_checked(tad + RIR_LIMIT(0), map->rir[ch]);
}

bool hswep_program_memory_map(const struct hswep_decoders *d,
			      const struct hswep_memory_map *map)
{
	const uint32_t trained = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE;
	if (!decoder_ids(d, map) || !map->spans || map->spans > HSWEP_TAD_SPANS ||
	    read32(d->imc + IMC_INIT_STATE) != trained)
		return false;
	/* Start with an unclaimed decoder. Program downstream tables before
	 * exposing the two DRAM spans to the caching agents. */
	for (unsigned int i = 0; i < 20; i++)
		if (read32(d->sad + SAD_DRAM(i)) & 1)
			return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rir[ch])
			continue;
		for (unsigned int i = 0; i < 5; i++)
			if (read32(d->channel[ch] + RIR_LIMIT(i)) & (1u << 31))
				return false;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		if (map->rir[ch] && !program_channel(d->channel[ch], map, ch))
			return false;
	for (unsigned int i = 0; i < 12; i++) {
		uint32_t rule = i < map->spans ? map->tad[i] :
				map->tad[map->spans - 1] & ~0xfffu;
		if (!imc_write_checked(d->ha + HA_TAD(i), rule) ||
		    !imc_write_checked(d->imc + IMC_TAD(i), rule))
			return false;
	}
	uint32_t high = map->top_mib - 64;
	if (!imc_write_checked(d->iio + IIO_TOLM, (map->low_mib - 64) << 20) ||
	    !imc_write_checked(d->iio + IIO_TOHM, high << 20) ||
	    !imc_write_checked(d->iio + IIO_TOHM_HI, high >> 12))
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(map->sad); i++)
		if (!imc_write_checked(d->sad + SAD_TARGET(i), 0) ||
		    !imc_write_checked(d->sad + SAD_DRAM(i), map->sad[i]))
			return false;
	return true;
}

static bool update_field(volatile uint8_t *reg, uint32_t clear, uint32_t set)
{
	uint32_t old = read32(reg);
	if (old == UINT32_MAX)
		return false;
	uint32_t value = (old & ~clear) | set;
	write32(reg, value);
	uint32_t actual = read32(reg);
	if (actual != UINT32_MAX && !((actual ^ value) & (clear | set)))
		return true;
	printk(BIOS_ERR, "IMC handoff %p %08x -> %08x expected %08x\n", reg, old, actual, value);
	return false;
}

/* A CAR-only diagnostic session can alternate between IOSAV and CPU traffic.
 * Keep just the fields changed by finish_channel(), never a stale CSR image. */
struct phy_field {
	volatile uint8_t *reg;
	uint32_t mask, bits;
};

#define FIELDS_PER_CHANNEL (1 + 3 * (HSWEP_DATA_BYTES + 1) + 4 + 1)
static struct phy_field saved_phy[HSWEP_CHANNELS * FIELDS_PER_CHANNEL];
static unsigned int field_count;

static bool retire_field(volatile uint8_t *reg, uint32_t clear, uint32_t set)
{
	if (CONFIG(HASWELL_EP_MEMORY_SERVICE)) {
		uint32_t value = read32(reg);

		if (value == UINT32_MAX || field_count >= ARRAY_SIZE(saved_phy))
			return false;
		saved_phy[field_count++] = (struct phy_field){
			reg, clear | set, value & (clear | set),
		};
	}
	return update_field(reg, clear, set);
}

/* FFE137B2: retire the temporary DDRIO and chip-select overrides on
 * family 06_3F stepping 2. The caller has trained every populated rank. */
static bool finish_channel(const struct hswep_decoders *d, unsigned int ch, unsigned int lanes)
{
	static const uint16_t ca[] = { 0x60c, 0xc0c, 0x81c, 0xe1c };
	volatile uint8_t *csr = d->csr[ch];
	struct hswep_ddrio_feedback_config phy = {
		.group = { d->phy[ch][0], d->phy[ch][1] },
	};

	/* FFE145C9 precedes FFE137B2. Leaving the training override set
	 * can stall the write queue during streaming ECC initialization. */
	if (!retire_field(csr + HSWEP_CH_CSR_4A4, HSWEP_CH_TRAINING_OVERRIDE, 0))
		return false;

	for (unsigned int l = 0; l < lanes; l++) {
		volatile uint8_t *lane = ddrio_byte(&phy, l);
		if (!retire_field(lane + 0x2e8, 0x1c0, 0) ||
		    !retire_field(lane + 0x2f0, 0, 0x20))
			return false;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++)
		if (!retire_field(d->phy[ch][1] + ca[i], 1u << 31, 0))
			return false;
	for (unsigned int l = 0; l < lanes; l++)
		if (!retire_field(ddrio_byte(&phy, l) + 0x2f4, 0, 0x10))
			return false;
	return retire_field(csr + 0x704, 0x801, 0);
}

#define IMC_RUNNING (IMC_DCLK_ENABLE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE)

bool hswep_enter_normal(const struct hswep_decoders *d, const struct hswep_memory_map *map)
{
	if (CONFIG(HASWELL_EP_MEMORY_SERVICE))
		field_count = 0;
	if (!decoder_ids(d, map) || !map->spans ||
	    read32(d->imc + IMC_INIT_STATE) != (IMC_RUNNING | IMC_CS_OE_ENABLE) ||
	    read32(d->imc + IMC_MCMTR) != training_mode(map->ecc) ||
	    read32(d->sad + SAD_DRAM(0)) != map->sad[0])
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rir[ch])
			continue;
		if (map->rank_mask[ch] != ((map->rir[ch] & (1u << 28)) ? 3 : 1) ||
		    !d->csr[ch] || !d->phy[ch][0] || !d->phy[ch][1] ||
		    read32(d->channel[ch] + RIR_LIMIT(0)) != map->rir[ch] ||
		    (read32(d->csr[ch] + IOSAV_CH_RANK) & IOSAV_CKE_MASK) !=
		    iosav_rank_bits(map->rank_mask[ch]))
			return false;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rir[ch])
			continue;
		/* FFE1139C disables the unpopulated rank positions. */
		uint32_t disabled = (uint32_t)(~map->rank_mask[ch] & 15) << 16;
		if (!update_field(d->channel[ch] + 0x80, 0xf0000, disabled) ||
		    !finish_channel(d, ch, HSWEP_DATA_BYTES + map->ecc))
			return false;
	}
	if (!update_field(d->imc + IMC_INIT_STATE, IMC_CS_OE_ENABLE, 0) ||
	    !update_field(d->imc + IMC_MCMTR, 0, IMC_NORMAL | 0xc00))
		return false;
	/* FFE137B2 clears the IOSAV overrides after NORMAL. At this
	 * point the rank fields can still read as the live CKE bitmap.
	 * Completion is indicated by the controller mode, not a zero CKE. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rir[ch])
			continue;
		volatile uint8_t *rank = d->csr[ch] + IOSAV_CH_RANK;
		write32(rank, read32(rank) & ~IOSAV_CKE_MASK);
	}
	return read32(d->imc + IMC_INIT_STATE) == IMC_RUNNING;
}

/* Only while executing in CAR with CPU tests stopped and all PAE windows
 * closed. Keep refresh and DIMM_RESET_N asserted throughout the exchange. */
bool hswep_leave_normal(const struct hswep_decoders *d, const struct hswep_memory_map *map)
{
	if (!CONFIG(HASWELL_EP_MEMORY_SERVICE) || !field_count || !decoder_ids(d, map))
		return false;
	volatile uint8_t *init = d->imc + IMC_INIT_STATE;
	volatile uint8_t *mode = d->imc + IMC_MCMTR;
	const uint32_t expected = training_mode(map->ecc);

	printk(BIOS_INFO, "IMC return MCMTR=%08x INIT=%08x fields=%u\n",
	       read32(mode), read32(init), field_count);
	if (read32(mode) != (expected | IMC_NORMAL | 0xc00) ||
	    read32(init) != (IMC_RUNNING | IMC_MRC_DONE))
		return false;
	asm volatile("mfence" ::: "memory");
	if (!update_field(init, IMC_MRC_DONE, 0) ||
	    !update_field(mode, IMC_NORMAL | 0xc00, expected & 0xc00))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rank_mask[ch])
			continue;
		if (!update_field(d->csr[ch] + IOSAV_CH_RANK, IOSAV_CKE_MASK,
				  iosav_rank_bits(map->rank_mask[ch])))
			return false;
	}
	if (!update_field(init, 0, IMC_CS_OE_ENABLE))
		return false;
	while (field_count) {
		const struct phy_field *saved = &saved_phy[--field_count];
		if (!update_field(saved->reg, saved->mask, saved->bits))
			return false;
	}
	printk(BIOS_INFO, "IMC training MCMTR=%08x INIT=%08x\n", read32(mode), read32(init));
	return read32(mode) == expected &&
	       read32(init) == (IMC_RUNNING | IMC_CS_OE_ENABLE);
}

/* AAX99018 FFE405FC, single HA without patrol scrub. The index and
 * payload share one command port. Don't read back intermediate commands. */
static void program_home_agent(volatile uint8_t *ha)
{
	volatile uint8_t *port = ha + 0x70;
	write32(port, 0x30000);
	write32(port, 0x10000);
	for (unsigned int i = 0; i < 8; i++)
		write32(port, 0x52000 | (i << 8) | (i < 4 ? 0x30 : 0x28));
	write32(port, 0x20000);
}

/* Single-socket, non-mirrored memory. Complete the HA setup and
 * the FFE10F03 handoff before publishing MRC_DONE (FFE11183). */
bool hswep_complete_handoff(const struct hswep_decoders *d, const struct hswep_memory_map *map)
{
	if (!map || !d || !d->imc || !d->ubox || !d->ha || read32(d->imc) != HSWEP_IMC0_ID ||
	    read32(d->ubox) != HSWEP_UBOX_BUS_ID || read32(d->ha) != 0x2fa08086 ||
	    read32(d->imc + IMC_INIT_STATE) != IMC_RUNNING ||
	    read32(d->imc + IMC_MCMTR) != (training_mode(map->ecc) | IMC_NORMAL | 0xc00))
		return false;

	if (!update_field(d->ha + 0x84, 0x300, 0) || !imc_write_checked(d->ha + 0x88, 0))
		return false;
	program_home_agent(d->ha);
	/* Selector 08024044 resolves to UBOX D16:F7 on 06_3F. */
	return update_field(d->ubox + 0x44, 1u << 6, 0) &&
	       update_field(d->imc + 0x300, 0, 1u << 31) &&
	       update_field(d->imc + IMC_INIT_STATE, 0, IMC_MRC_DONE);
}

void hswep_report_decoders(const struct hswep_decoders *d, const struct hswep_memory_map *map)
{
	printk(BIOS_INFO, "MAP IDs %08x %08x %08x %08x\n",
	       read32(d->sad), read32(d->ha), read32(d->imc), read32(d->iio));
	if (!decoder_ids(d, map))
		return;
	if (d->ubox)
		printk(BIOS_INFO, "MAP UBOX44=%08x IMC300=%08x HA70/84/88/9c=%08x/%08x/%08x/%08x\n",
		       read32(d->ubox + 0x44), read32(d->imc + 0x300), read32(d->ha + 0x70),
		       read32(d->ha + 0x84), read32(d->ha + 0x88), read32(d->ha + 0x9c));
	printk(BIOS_INFO, "MAP bounds %u/%u MiB IIO %08x %08x %08x state=%08x\n",
	       map->low_mib, map->top_mib, read32(d->iio + IIO_TOLM),
	       read32(d->iio + IIO_TOHM), read32(d->iio + IIO_TOHM_HI),
	       read32(d->imc + IMC_INIT_STATE));
	for (unsigned int i = 0; i < ARRAY_SIZE(map->sad); i++)
		printk(BIOS_INFO, "MAP SAD%u %08x/%08x target=%08x\n", i,
		       read32(d->sad + SAD_DRAM(i)), map->sad[i], read32(d->sad + SAD_TARGET(i)));
	for (unsigned int i = 0; i < map->spans; i++)
		printk(BIOS_INFO, "MAP TAD%u %08x/%08x plan=%08x\n", i,
		       read32(d->ha + HA_TAD(i)), read32(d->imc + IMC_TAD(i)), map->tad[i]);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!map->rir[ch])
			continue;
		volatile uint8_t *tad = d->channel[ch];
		printk(BIOS_INFO, "MAP CH%u MTR=%08x/%08x offsets=%08x/%08x/%08x "
		       "RIR=%08x/%08x targets=%08x/%08x\n", ch, read32(tad + 0x80),
		       read32(tad + 0x8c), read32(tad + 0x90), read32(tad + 0x94),
		       read32(tad + 0x98), read32(tad + 0x108), map->rir[ch],
		       read32(tad + 0x120), read32(tad + 0x124));
	}
}
