/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <console/console.h>
#include <delay.h>
#include <northbridge/intel/haswell/native_raminit/ranges.h>
#include <string.h>
#include "early_fabric.h"
#include "imc_snapshot.h"
#include "ddr4_profile.h"
#include "raminit_internal.h"
#include "raw_diag.h"
#include "training_debug.h"

/* Inverse of the documented Haswell-EP DIMMMTR geometry decoding.
 * Reuse the common DDR4 SPD decoder; do not infer channel assignment from
 * EEPROM addresses or treat DIMMMTR alone as a configured controller.
 */
bool hswep_plan_dimm_geometry(const struct dimm_attr_ddr4_st *dimm,
			     struct hswep_dimm_geometry *out)
{
	struct hswep_dimm_geometry g = { 0 };
	uint32_t rank_code, density_code, device_width, density_mbit, size_mib;
	unsigned int address_bits;

	if (!dimm || !out || dimm->dram_type != SPD_MEMORY_TYPE_DDR4_SDRAM ||
	    (dimm->dimm_type != SPD_DDR4_DIMM_TYPE_UDIMM &&
	     dimm->dimm_type != SPD_DDR4_DIMM_TYPE_RDIMM) ||
	    !dimm->monolithic || !dimm->symmetric_ranks ||
	    (dimm->bus_width != 3 && dimm->bus_width != 11) ||
	    dimm->bus_extension_code > 1 ||
	    dimm->bus_extension_code != dimm->ecc_extension ||
	    dimm->sdram_width > 2 || dimm->cap_per_die_mbit < 3 ||
	    dimm->cap_per_die_mbit > 5 ||
	    dimm->row_bits < 13 || dimm->row_bits > 18 ||
	    dimm->column_bits < 10 || dimm->column_bits > 12 ||
	    dimm->bank_address_bits != 2 ||
	    dimm->bank_group_bits != (dimm->sdram_width == 2 ? 1 : 2))
		return false;

	switch (dimm->ranks) {
	case 1: rank_code = 0; break;
	case 2: rank_code = 1; break;
	case 4: rank_code = 2; break;
	default: return false;
	}

	/* The common decoder retains the JEDEC density/width codes in
	   cap_per_die_mbit and sdram_width, not their physical values. */
	density_code = dimm->cap_per_die_mbit - 2;
	density_mbit = 256u << dimm->cap_per_die_mbit;
	device_width = 4u << dimm->sdram_width;
	address_bits = dimm->row_bits + dimm->column_bits +
		dimm->bank_address_bits + dimm->bank_group_bits;
	if (((1ull << address_bits) * device_width >> 20) != density_mbit)
		return false;
	size_mib = density_mbit / 8 * (64 / device_width) * dimm->ranks;
	if (size_mib != dimm->size_mb)
		return false;

	g.mtr = (1u << 20) | (1u << 14) | (rank_code << 12) |
		((uint32_t)dimm->sdram_width << 7) | (density_code << 5) |
		((uint32_t)(dimm->row_bits - 12) << 2) |
		(dimm->column_bits - 10);
	g.size_mib = size_mib;
	g.rank_mask = (1u << dimm->ranks) - 1;
	g.rank1_mirrored = dimm->ranks > 1 && dimm->rank1_mirrored;
	if (dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM)
		g.rcd = dimm->rcd;
	*out = g;
	return true;
}

bool hswep_plan_imc_geometry(
	const struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL],
	struct hswep_imc_geometry *out)
{
	struct hswep_imc_geometry plan = { 0 };
	enum spd_dimm_type_ddr4 type = SPD_DDR4_DIMM_TYPE_EXTENDED;

	if (!slots || !out)
		return false;

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			const struct hswep_dimm_slot *s = &slots[ch][slot];
			struct hswep_dimm_geometry *g = &plan.slot[ch][slot];

			if (s->state == HSWEP_SLOT_UNROUTED && !s->dimm && slot)
				continue;
			if (s->state == HSWEP_SLOT_EMPTY && !s->dimm) {
				/* DIMMMTR.DDR4_MODE must agree across paired channels,
				 * including unpopulated channels (330784-003 section 2.3.2).
				 */
				g->mtr = 1u << 20;
				continue;
			}
			if (s->state != HSWEP_SLOT_POPULATED ||
			    !hswep_plan_dimm_geometry(s->dimm, g))
				return false;

			if (type == SPD_DDR4_DIMM_TYPE_EXTENDED) {
				type = s->dimm->dimm_type;
				plan.ecc = s->dimm->ecc_extension;
			} else if (type != s->dimm->dimm_type ||
				   plan.ecc != s->dimm->ecc_extension) {
				return false;
			}
			plan.channel_mask |= 1u << ch;
			plan.total_mib += g->size_mib;
		}
	}
	if (!plan.channel_mask)
		return false;
	*out = plan;
	return true;
}

#define IMC_CH_RANK_CANDIDATES 0x1d4

static bool training_mode_valid(volatile uint8_t *global)
{
	return (read32(global + IMC_MCMTR) & ~IMC_ECC_ENABLE) == IMC_DDR4_TRAINING_MODE;
}

#define DIMMMTR_DDR4_MODE (1u << 20)
#define DIMMMTR_POP (1u << 14)
#define DIMMMTR_WIDTH (3u << 7)
#define IMC_X4_SLOTS 0x268
#define DIMMMTR(slot) (0x80 + 4 * (slot))

/* FFE11FE7..FFE1203D. A bit selects both strobes for a populated x4
 * DIMM, regardless of how many ranks the slot contributes. */
bool hswep_configure_x4_slots(const struct hswep_rcven_config *cfg,
			      const struct hswep_imc_geometry *plan)
{
	if (!cfg || !plan || cfg->channel_mask != plan->channel_mask)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		uint32_t mask = 0;
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			const struct hswep_dimm_geometry *g = &plan->slot[ch][slot];
			if (g->rank_mask && !(g->mtr & DIMMMTR_WIDTH))
				mask |= 1u << slot;
		}
		volatile uint8_t *aux = cfg->channel[ch].aux;
		if (mask && (!aux || !imc_write_checked(aux + IMC_X4_SLOTS, mask)))
			return false;
	}
	return true;
}

bool hswep_configure_imc_geometry(const struct hswep_imc_config *config,
				  const struct hswep_imc_geometry *plan)
{
	uint32_t target[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	uint32_t total = 0;
	unsigned int populated = 0;

	if (!config || !plan || !config->global ||
	    ((uintptr_t)config->global & 0xfff) ||
	    read32(config->global) != HSWEP_IMC0_ID ||
	    read32((volatile uint8_t *)config->global + IMC_INIT_STATE) != 0x20 ||
	    read32((volatile uint8_t *)config->global + IMC_MCMTR) != 0)
		return false;

	/* Preflight the complete population before changing any register. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		volatile uint8_t *base = config->channel[ch];
		if (!base || ((uintptr_t)base & 0xfff) ||
		    read32(base) != 0x2faa8086u + (ch << 16))
			return false;
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			const struct hswep_dimm_geometry *g = &plan->slot[ch][slot];
			uint32_t old = read32(base + DIMMMTR(slot));
			uint32_t mask = DIMMMTR_DDR4_MODE | DIMMMTR_POP;
			if (old == UINT32_MAX || (old & DIMMMTR_POP))
				return false;
			if (slot && !g->mtr && !g->rank_mask && !g->size_mib) {
				/* Unrouted slots need no geometry or mode writes. */
				target[ch][slot] = old;
				continue;
			}
			if ((g->mtr & ~HSWEP_DIMMMTR_GEOMETRY_MASK) ||
			    !(g->mtr & DIMMMTR_DDR4_MODE))
				return false;
			if (g->mtr & DIMMMTR_POP) {
				if (!g->rank_mask || !g->size_mib || (g->rank_mask & ~0xf))
					return false;
				mask = HSWEP_DIMMMTR_GEOMETRY_MASK | ((uint32_t)g->rank_mask << 16);
				populated |= 1u << ch;
				total += g->size_mib;
			} else if (g->mtr != DIMMMTR_DDR4_MODE || g->rank_mask || g->size_mib) {
				return false;
			}
			target[ch][slot] = (old & ~mask) | g->mtr;
		}
	}
	if (!populated || populated != plan->channel_mask || total != plan->total_mib)
		return false;

	/* Keep all channels in DDR4 mode, including empty slots. Do not start
	 * DDR clocks, enable refresh or mark MRC done at this stage.
	 */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		volatile uint8_t *base = config->channel[ch];
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			if (slot && !plan->slot[ch][slot].mtr)
				continue;
			write32(base + DIMMMTR(slot), target[ch][slot]);
			uint32_t actual = read32(base + DIMMMTR(slot));
			uint32_t mask = plan->slot[ch][slot].rank_mask ?
				HSWEP_DIMMMTR_GEOMETRY_MASK | ((uint32_t)plan->slot[ch][slot].rank_mask << 16) :
				DIMMMTR_DDR4_MODE | DIMMMTR_POP;
			for (unsigned int retry = 0; retry < 64 && ((actual ^ target[ch][slot]) & mask); retry++)
				actual = read32(base + DIMMMTR(slot));
			printk(BIOS_INFO, "IMC CH%u slot%u MTR %08x -> %08x\n", ch, slot, target[ch][slot], actual);
			if (actual == UINT32_MAX || ((actual ^ target[ch][slot]) & mask))
				return false;
		}
	}
	volatile uint8_t *global = config->global;
	write32(global + IMC_MCMTR, IMC_DDR4_MODE);
	return read32(global + IMC_MCMTR) == IMC_DDR4_MODE &&
		read32(global + IMC_INIT_STATE) == 0x20;
}

/* AAX99018 frequency selection uses D30:F1:98[5:0] and [11:8].
 * The latter selects the reference frequency. Keep the existing 133 MHz
 * reference; do not use the vendor's alternate reference/strap sequence.
 * This register is not publicly documented in 330784-003.
 */
#define PCU_CLOCK_RATIO_MASK 0x3fu
#define PCU_CLOCK_REFERENCE_MASK 0xf00u


const struct hswep_ddr4_bin *hswep_ddr4_bin_for_rate(unsigned int mts)
{
	/* AAX99018 indices 04h..0Eh. Use DDR4-2666 CWL set A (14).
	 * The alternate CWL of 18 fails under write-back traffic even
	 * when IOSAV passes. Keep MR2 and TC_PRIMARY on the same bin.
	 */
	static const struct hswep_ddr4_bin bins[] = {
		/* MT/s  int  ratio CWL PI gap exit rec cmd  RT IO  DDRIO 11c */
		{ 1333, 334, 10,  9, 12, 4,  7, 16, 5, 73, 4, 0x08006ada, { 56, 75, 78 } },
		{ 1600, 400, 12,  9, 10, 4,  8, 20, 5, 73, 4, 0x080062b8, { 67, 89, 89 } },
		{ 1866, 468, 14, 10,  9, 5, 10, 23, 6, 73, 4, 0x08005e97, { 78, 104, 109 } },
		{ 2133, 534, 16, 11,  8, 6, 11, 26, 7, 73, 4, 0x08005a96, { 89, 119, 124 } },
		{ 2400, 600, 18, 16,  7, 6, 13, 29, 8, 83, 4, 0x08005675, { 100, 134, 140 } },
		{ 2666, 667, 20, 14,  6, 7, 14, 32, 8, 83, 6, 0x08005675, { 112, 149, 155 } },
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(bins); i++)
		if (bins[i].mts == mts)
			return &bins[i];
	return NULL;
}

static unsigned int mem_clock_ratio(unsigned int mts)
{
	const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(mts);
	return bin ? bin->ratio : 0;
}

enum hswep_clock_request_result hswep_request_mem_clock(
	volatile void *pcu, volatile void *imc, unsigned int mts, unsigned int max_mts)
{
	volatile uint8_t *base = pcu;
	volatile uint8_t *global = imc;
	uint32_t ratio, old, target, actual;

	if (!pcu || !imc || ((uintptr_t)pcu & 0xfff) || ((uintptr_t)imc & 0xfff) ||
	    mts > max_mts || read32(base) != HSWEP_PCU1_ID ||
	    read32(global) != HSWEP_IMC0_ID ||
	    read32(global + IMC_INIT_STATE) != 0x20 ||
	    read32(global + IMC_MCMTR) != IMC_DDR4_MODE)
		return HSWEP_CLOCK_UNAVAILABLE;
	ratio = mem_clock_ratio(mts);
	if (!ratio)
		return HSWEP_CLOCK_UNAVAILABLE;
	old = read32(base + PCU_CLOCK_RAW);
	printk(BIOS_INFO, "PCU D30:F1:98=%08x selected ratio=%u (133 MHz reference)\n",
	       old, ratio);
	if (old == UINT32_MAX || (old & PCU_CLOCK_REFERENCE_MASK))
		return HSWEP_CLOCK_UNAVAILABLE;
	uint32_t previous = old & PCU_CLOCK_RATIO_MASK;
	/* AAX99018 FFDF55EC uses even ratios 6..24 with reference 0.
	 * A retained overclock must not block a return to a standard rate.
	 * mem_clock_ratio() separately restricts new requests.
	 */
	if (previous && (previous < 6 || previous > 24 || (previous & 1)))
		return HSWEP_CLOCK_UNAVAILABLE;
	target = (old & ~PCU_CLOCK_RATIO_MASK) | ratio;
	if (target == old)
		return HSWEP_CLOCK_MATCH;
	write32(base + PCU_CLOCK_RAW, target);
	actual = read32(base + PCU_CLOCK_RAW);
	printk(BIOS_INFO, "PCU clock request %08x -> %08x (readback %08x)\n", old, target, actual);
	if (actual != target)
		return HSWEP_CLOCK_UNAVAILABLE;
	return HSWEP_CLOCK_RESET_REQUIRED;
}

#define PCU_MAILBOX_DATA	0x8c
#define PCU_MAILBOX_INTERFACE	0x90
#define PCU_MAILBOX_RUN_BUSY	(1u << 31)
#define UNCORE_MIN_RATIO_MASK	(0x7fu << 8)

/* The EP PCU mailbox resides in PCI configuration space, unlike the
 * client Haswell MCHBAR mailbox. Keep the same bounded wait convention.
 */
static bool pcu_wait_ready(volatile uint8_t *base, uint32_t *status)
{
	for (unsigned int waited = 0; waited < 1000; waited += 10) {
		uint32_t value = read32(base + PCU_MAILBOX_INTERFACE);
		if (value == UINT32_MAX)
			return false;
		if (!(value & PCU_MAILBOX_RUN_BUSY)) {
			*status = value;
			return true;
		}
		udelay(10);
	}
	return false;
}

bool hswep_prepare_uncore_ratio(volatile void *pcu, volatile void *imc,
	unsigned int mts, uint32_t current, uint32_t *target)
{
	volatile uint8_t *base = pcu;
	volatile uint8_t *global = imc;
	const unsigned int ratio = mem_clock_ratio(mts);
	if (!pcu || !imc || !target || !ratio ||
	    ((uintptr_t)pcu & 0xfff) || ((uintptr_t)imc & 0xfff) ||
	    read32(base) != HSWEP_PCU1_ID || read32(global) != HSWEP_IMC0_ID ||
	    read32(global + IMC_INIT_STATE) != IMC_CS_RESET ||
	    read32(global + IMC_MCMTR) != IMC_DDR4_MODE)
		return false;

	uint32_t request = read32(base + PCU_CLOCK_RAW);
	if (request == UINT32_MAX ||
	    (request & (PCU_CLOCK_REFERENCE_MASK | PCU_CLOCK_RATIO_MASK)) != ratio)
		return false;

	/* MSR 0x620 limits the LLC/ring ratio in units of 100 MHz.
	 * The minimum required here is the selected DRAM CK frequency,
	 * not the DDR transfer rate. Never lower the existing limit or
	 * extend the package maximum.
	 */
	const unsigned int minimum = (current >> 8) & 0x7f;
	const unsigned int maximum = current & 0x7f;
	const unsigned int required = hswep_uncore_floor(mts);
	if (!maximum || minimum > maximum || required > maximum)
		return false;
	if (minimum >= required) {
		*target = current;
		return true;
	}

	uint32_t status;
	if (!pcu_wait_ready(base, &status)) {
		printk(BIOS_ERR, "PCU uncore ratio mailbox not ready\n");
		return false;
	}
	/* The single-socket EP initialization contract uses command A4
	 * with the requested minimum in both parameter bytes. Apply the
	 * architectural MSR limit only after successful mailbox completion.
	 */
	write32(base + PCU_MAILBOX_DATA, 0);
	write32(base + PCU_MAILBOX_INTERFACE,
		PCU_MAILBOX_RUN_BUSY | (required << 16) | (required << 8) | 0xa4);
	if (!pcu_wait_ready(base, &status)) {
		printk(BIOS_ERR, "PCU uncore ratio mailbox timed out\n");
		return false;
	}
	if (status & 0xff) {
		printk(BIOS_ERR, "PCU uncore ratio mailbox rejected: %08x\n", status);
		return false;
	}
	*target = (current & ~UNCORE_MIN_RATIO_MASK) | (required << 8);
	return true;
}

bool hswep_timing_candidate(const struct ddr4_spd_timings *spd, unsigned int mts,
			    uint64_t allowed_cas, struct ddr4_cycle_minima *out)
{
	return ddr4_timing_minima_ratio(spd, HSWEP_DDR_PERIOD_PS, mem_clock_ratio(mts),
					allowed_cas, 18000, out);
}

#define HSWEP_TC_PRIMARY_MASK 0xf9fffe1fu

bool hswep_primary_timing_value(const struct ddr4_cycle_minima *timings,
				unsigned int mts, uint32_t *value)
{
	const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(mts);

	if (!bin || !timings || !value ||
	    timings->tck_ps != DIV_ROUND_CLOSEST(HSWEP_DDR_PERIOD_PS, bin->ratio) ||
	    timings->cas < 9 || timings->cas > 24 ||
	    timings->minimum[DDR4_TAA] != timings->cas)
		return false;
	const uint32_t rcd = timings->minimum[DDR4_TRCD];
	const uint32_t rp = timings->minimum[DDR4_TRP];
	/* Respect the SPD row-cycle minimum as well as tRAS and tRP. */
	uint32_t ras = timings->minimum[DDR4_TRAS];
	const uint32_t rc = timings->minimum[DDR4_TRC];
	if (!rc || !ras || !rcd || rcd > 31 || !rp || rp > 31)
		return false;
	if (rc > rp && ras < rc - rp)
		ras = rc - rp;
	if (ras > 63)
		return false;
	*value = rcd | ((uint32_t)timings->cas << 9) | (bin->cwl << 14) |
		(ras << 19) | (rp << 27);
	return true;
}

/* Additional DDR4 timing fields recovered from the same controller
 * configuration path. Keep unrelated scheduler/power-policy fields intact.
 * Refresh remains disabled until JEDEC initialization has completed.
 */
#define HSWEP_TC_SECONDARY_MASK 0x1f3ff0f7u
#define HSWEP_TC_BANK_GROUP_MASK 0x07070f07u

bool hswep_extended_timing_values(const struct ddr4_cycle_minima *t,
	unsigned int mts, uint32_t *secondary, uint32_t *bank_group, uint32_t *refresh)
{
	uint32_t primary;
	if (!secondary || !bank_group || !refresh ||
	    !hswep_primary_timing_value(t, mts, &primary))
		return false;
	const uint32_t *m = t->minimum;
	if (!m[DDR4_TWR] || !m[DDR4_TFAW] || !m[DDR4_TRRD_S] ||
	    !m[DDR4_TRRD_L] || !m[DDR4_TWTR_S] || !m[DDR4_TWTR_L] ||
	    !m[DDR4_TCCD_L] || !m[DDR4_TRFC1] || m[DDR4_TWR] > 26)
		return false;
	/* MR0 encodes WR and RTP together. Use a matching pair satisfying
	 * both SPD write recovery and the JEDEC 7.5 ns read-precharge minimum.
	 */
	uint32_t rtp = MAX(5u, DIV_ROUND_UP(7500u * mem_clock_ratio(mts), HSWEP_DDR_PERIOD_PS));
	rtp = MAX(rtp, DIV_ROUND_UP(m[DDR4_TWR], 2));
	const uint32_t wr = 2 * rtp;
	const uint32_t rrd_s = MAX(4u, m[DDR4_TRRD_S]);
	const uint32_t rrd_l = MAX(4u, m[DDR4_TRRD_L]);
	const uint32_t wtr_s = MAX(2u, m[DDR4_TWTR_S]);
	const uint32_t wtr_l = MAX(4u, m[DDR4_TWTR_L]);
	const uint32_t faw = MAX(28u, m[DDR4_TFAW]);
	const uint32_t ccd_l = MAX(5u, m[DDR4_TCCD_L]);
	const uint32_t rfc = m[DDR4_TRFC1];
	/* Standard 7.8 us refresh interval; MT/s labels are rounded down.
	 * The reference's high field is floor(9 * tREFI / 1024).
	 */
	const uint32_t refi = mts * 39 / 10;
	const uint32_t refi9 = refi * 9 / 1024;
	if (rtp > 12 || wr > 24 || rrd_s > 7 || rrd_l > 7 || wtr_s > 15 ||
	    wtr_l > 15 || faw > 63 || ccd_l > 8 || rfc > 1023 ||
	    refi > 0x7fff || refi9 > 127)
		return false;
	*secondary = rrd_s | (rtp << 4) | (wtr_s << 12) | (faw << 16) | (wr << 24);
	*bank_group = rrd_l | (wtr_l << 8) | ((ccd_l - 4) << 16) | ((ccd_l - 4) << 24);
	*refresh = refi | (rfc << 15) | (refi9 << 25);
	return true;
}

/* Use the same CAS range and IMC field limits for the draft and the live plan. */
bool hswep_udimm_oc_timings(const struct ddr4_spd_timings *common,
	const struct hswep_ddr4_bin *bin, unsigned int max_cl, struct ddr4_cycle_minima *out)
{
	struct ddr4_cycle_minima timings;
	uint32_t secondary, bg, refresh;

	if (!bin || !out || bin->cwl > max_cl || max_cl > 24)
		return false;
	const uint64_t cas = (1ull << (max_cl + 1)) - (1ull << bin->cwl);
	if (!hswep_timing_candidate(common, bin->mts, cas, &timings) ||
	    !hswep_extended_timing_values(&timings, bin->mts, &secondary, &bg, &refresh))
		return false;
	*out = timings;
	return true;
}

unsigned int hswep_select_udimm_oc(const struct hswep_imc_geometry *plan,
	const struct ddr4_spd_timings *common, uint32_t capid1, uint32_t capid3,
	uint32_t uncore, unsigned int max_mts, struct ddr4_cycle_minima *out)
{
	static const unsigned int rates[] = { 2666, 2400 };
	const unsigned int ceiling = MIN(max_mts, hswep_ddr4_oc_ceiling(capid1, uncore));
	const unsigned int max_cl = capid3 & (1u << 19) ? 14 : 24;

	if (!plan || !common || !out || !ceiling || !plan->channel_mask ||
	    plan->channel_mask >= (1u << HSWEP_CHANNELS) || plan->ecc ||
	    (capid3 & ((1u << 14) | plan->channel_mask)))
		return 0;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		const struct hswep_dimm_geometry *slot = plan->slot[ch];
		if (slot[0].rcd.valid || slot[0].rank_mask != 1 ||
		    (slot[0].mtr & DIMMMTR_WIDTH) != (1u << 7) ||
		    slot[1].rank_mask || slot[2].rank_mask)
			return 0;
	}

	/* Complete all field-width checks before changing geometry or the PCU. */
	for (unsigned int i = 0; i < ARRAY_SIZE(rates); i++) {
		const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(rates[i]);
		if (rates[i] <= ceiling && hswep_udimm_oc_timings(common, bin, max_cl, out))
			return rates[i];
	}
	return 0;
}

bool hswep_program_timings(const struct hswep_imc_config *config,
	volatile void *const csr[HSWEP_CHANNELS], const struct hswep_imc_geometry *plan,
	const struct ddr4_cycle_minima *timings, unsigned int mts)
{
	static const uint32_t ids[HSWEP_CHANNELS] = {
		0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086,
	};
	const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(mts);
	uint32_t primary, secondary, bg, refresh;
	const unsigned int channel_mask = plan ? plan->channel_mask : 0;
	if (!channel_mask || (channel_mask & ~0xfu))
		return false;
	const struct hswep_dimm_geometry *first = &plan->slot[__builtin_ctz(channel_mask)][0];
	const bool rdimm = first->rcd.valid;
	if (!config || !config->global || ((uintptr_t)config->global & 0xfff) ||
	    !csr || !bin || (first->rank_mask != 1 && first->rank_mask != 3) ||
	    (rdimm && mts > 2133) ||
	    !hswep_primary_timing_value(timings, mts, &primary) ||
	    !hswep_extended_timing_values(timings, mts, &secondary, &bg, &refresh) ||
	    read32(config->global) != HSWEP_IMC0_ID ||
	    read32((volatile uint8_t *)config->global + IMC_INIT_STATE) != 0x20 ||
	    read32((volatile uint8_t *)config->global + IMC_MCMTR) != IMC_DDR4_MODE)
		return false;

	/* Cold, monolithic DDR4, no load-reduced DIMMs. Turnaround values
	 * are composed from the same fields as the paired scheduler CSRs.
	 * Preserve the SPD-derived minimum when it exceeds the bin floor.
	 */
	const uint32_t t208 = 0x00100b63, t298 = 0x000218c6;
	const uint32_t pair = (t208 & 7) | ((t208 >> 3) & 0x38);
	const uint32_t t290 = pair | ((t298 & 31) << 6) | ((t208 >> 7) & 0x3800);
	const uint32_t profile = mts >= 2133 ? 0x00800000 : 0;
	/* AAX99018 FFE5E7CB, DDR4 without the optional extended interval.
	 * FFDF5968 uses the same nCK values as the exit delay at 0x218.
	 * FFE5E6A1 copies the preserved low nibble to the companion CSR.
	 */
	const uint32_t exit_code = rdimm ? 31 : bin->exit_delay;
	/* FFE5E7CB switches at index 0x0b, between 2133 and 2400.
	 * Keep the board-tested 2133 setting until validated on hardware. */
	const bool experimental = CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4);
	const uint32_t exit_mode = (mts > 2133 || (!experimental && mts == 2133)) ?
		0x60 : 0x40;
	const struct { unsigned int reg; uint32_t mask, value; } fields[] = {
		{ HSWEP_TC_REFRESH, UINT32_MAX, refresh },
		{ 0x224, 0x3ff, 3 },
		{ 0x700, 0x80000, 0x80000 },
		{ 0x290, 0xffff, t290 },
		{ 0x294, 0x3f, pair },
		{ 0x208, ~0xf8f38b63u | t208, t208 },
		{ 0x298, ~0xfff218c6u | t298, t298 },
		{ HSWEP_TC_PRIMARY, HSWEP_TC_PRIMARY_MASK, primary },
		{ HSWEP_TC_BANK_GROUP, HSWEP_TC_BANK_GROUP_MASK, bg },
		{ HSWEP_TC_SECONDARY, HSWEP_TC_SECONDARY_MASK | 0xc0000f00 |
			(mts >= 2133 ? 0xc00000 : 0),
			secondary | 0xc0000000 | profile | (bin->spacing << 8) },
		{ 0x20c, 0xff, hswep_pack_timing_20c(bin->recovery, bin->command_gap) },
		{ 0x210, ~0xffc00000u, 0x4883f },
		{ 0x218, ~0x04000000u, 0xc2000000 | (bin->exit_delay << 12) |
			(mts >= 2133 ? 0x300 : 0x255) },
		{ 0x220, 0xffff, 0x8080 },
		{ 0x238, ~0xe0000000u, 0xc19000 | (mts >= 2400 ? 0x3f : 8) },
		{ 0x240, 0x1ff0, (exit_code << 8) | exit_mode },
		{ 0x23c, 0x1fff0000, bin->exit_delay << 16 },
		{ 0x244, 0xf, 0 },
		{ 0x1dc, 0xfff, bin->interval },
	};
	uint32_t target[HSWEP_CHANNELS][ARRAY_SIZE(fields)];
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		if (!base || ((uintptr_t)base & 0xfff) || read32(base) != ids[ch] ||
		    (plan->slot[ch][0].rank_mask != 1 && plan->slot[ch][0].rank_mask != 3) ||
		    (!rdimm && plan->slot[ch][0].rank_mask != first->rank_mask) ||
		    plan->slot[ch][0].rcd.valid != rdimm ||
		    read32(base + IMC_CH_RANK_CANDIDATES) == UINT32_MAX)
			return false;
		/* FFE5E7CB merges the interval for each multi-rank DIMM.
		 * One slot per channel, DIMMMTR[6:5] encodes 2/4/8 Gbit as 1/2/3. */
		const unsigned int density = (plan->slot[ch][0].mtr >> 5) & 3;
		if (experimental && plan->slot[ch][0].rank_mask == 3 && !density)
			return false;
		uint32_t exit_low = 0;
		for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
			if (fields[i].reg == 0x224 && !experimental && plan->slot[ch][0].rank_mask == 3)
				continue;
			uint32_t old = read32(base + fields[i].reg);
			if (old == UINT32_MAX)
				return false;
			uint32_t value = fields[i].value;
			if (fields[i].reg == 0x224 && plan->slot[ch][0].rank_mask == 3)
				value = bin->rank_interval[density - 1];
			target[ch][i] = (old & ~fields[i].mask) | value;
			if (fields[i].reg == 0x23c)
				exit_low = old & 0xf;
			if (fields[i].reg == 0x244)
				target[ch][i] |= exit_low;
		}
	}
	/* AAX99018 FFE2376C, then FFE11A9E. For the qualified slot-0
	 * profiles two ranks terminate each other (FFDE87BE/C4).
	 * A single rank uses itself as fallback.
	 */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		const uint32_t candidates = (1u << 25) | plan->slot[ch][0].rank_mask;
		write32(base + IMC_CH_RANK_CANDIDATES, candidates);
		uint32_t actual = read32(base + IMC_CH_RANK_CANDIDATES);
		if (actual != candidates) {
			printk(BIOS_ERR, "IMC CH%u rank candidates %08x -> %08x\n",
			       ch, candidates, actual);
			return false;
		}
	}
	volatile uint8_t *global = config->global;
	if (!imc_write_checked(global + IMC_INIT_STATE, IMC_CS_RESET)) {
		printk(BIOS_ERR, "IMC CS enable failed: %08x\n", read32(global + IMC_INIT_STATE));
		return false;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
			if (fields[i].reg == 0x224 && !experimental && plan->slot[ch][0].rank_mask == 3)
				continue;
			write32(base + fields[i].reg, target[ch][i]);
			uint32_t actual = read32(base + fields[i].reg);
			printk(BIOS_INFO, "IMC CH%u timing %03x %08x -> %08x\n", ch, fields[i].reg, target[ch][i], actual);
			if (actual == UINT32_MAX || ((actual ^ target[ch][i]) & fields[i].mask))
				return false;
		}
	}
	return true;
}

/* FFE1A451..1A4A1: family 0, DDR4, 1.2 V (voltage selector 3).
 * The common and byte-local copies come from the same MRC word. */
#define DDRIO_COMP_PROFILE_MASK 0x00ffffffu
#define DDRIO_COMP_DDR4_1200 (0x400000u | 0x140000u | 0x30000u | 0x1eu)
#define DDRIO_PAIR_COMP 0x12c
#define DDRIO_BYTE_COMP 0x2f8

/* Initial common DDRIO profile of the observed Haswell-EP stepping.
 * 0x118: observed 1.2 V DDR4 setting (AAX99018 FFE1A7FD..FFE1A93A).
 * 0x11C: frequency-dependent fields (FFE1A942..FFE1AA36), calculated
 * from the CK frequency index, not from the reference ROM's 2400 MT/s.
 * 0x120: later family-0 DDR4 branch at FFE1AABD..FFE1AAF1.
 * 0x124/130/134: fixed DDR4 settings. These do not comprise a complete
 * electrical profile or establish PLL lock. Other fields remain intact.
 */
bool hswep_ddrio_common_init(volatile void *imc,
	volatile void *const pair[2], unsigned int mts, bool rdimm)
{
	static const uint32_t ids[] = { HSWEP_DDRIO_PAIR0_ID, HSWEP_DDRIO_PAIR1_ID };
	static const uint16_t regs[] = { 0x114, 0x118, 0x11c, 0x120, 0x124, 0x128,
					0x130, 0x134, 0x138, 0x13c, 0x140, 0x12c };
	uint32_t before[2][ARRAY_SIZE(regs)];
	const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(mts);
	if (!bin || (rdimm && mts > 2133))
		return false;

	if (!imc || !pair || ((uintptr_t)imc & 0xfff) ||
	    read32(imc) != HSWEP_IMC0_ID ||
	    read32((volatile uint8_t *)imc + IMC_INIT_STATE) != IMC_PHY_ACTIVE ||
	    !training_mode_valid(imc))
		return false;
	for (unsigned int p = 0; p < 2; p++) {
		volatile uint8_t *base = pair[p];
		if (!base || ((uintptr_t)base & 0xfff) || read32(base) != ids[p])
			return false;
		for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
			before[p][i] = read32(base + regs[i]);
			if (before[p][i] == UINT32_MAX)
				return false;
		}
		if (before[p][1] || before[p][3] ||
		    before[p][6] != 0xe0000000 || before[p][7] != 0x400e4500 ||
		    before[p][8] || before[p][9] != (p ? 0u : 0x4000u))
			return false;
	}
	for (unsigned int p = 0; p < 2; p++) {
		printk(BIOS_INFO, "DDRIO pair%u initial", p);
		for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++)
			printk(BIOS_INFO, " %03x=%08x", regs[i], before[p][i]);
		printk(BIOS_INFO, "\n");
	}

	/* FFE1AA29/36: both routes inherit the preserved fields of route 0. */
	const uint32_t freq_ctl = (before[0][2] & 0xf81f8000) | bin->ddrio_11c;

	/* Both common windows are updated in lockstep. The reference pulses
	 * bit 0 twice after selecting the common 0x118 setting.
	 */
	for (unsigned int phase = 0; phase < 4; phase++)
		for (unsigned int p = 0; p < 2; p++)
			write32((volatile uint8_t *)pair[p] + 0x118, 0x4c816006 | (phase & 1));

	static const struct { unsigned int reg; uint32_t value, mask; } fixed[] = {
		{ 0x120, 0x0205883f, UINT32_MAX },
		{ 0x124, 0x04000820, UINT32_MAX },
		{ 0x130, 0x02302040, 0x1fffffffu },
		/* The upper byte is hardware-dependent: validate the programmed
		 * low 24 bits, not the changing upper byte.
		 */
		{ DDRIO_PAIR_COMP, DDRIO_COMP_DDR4_1200, DDRIO_COMP_PROFILE_MASK },
		{ 0x138, 0x064083f8, UINT32_MAX },
	};
	for (unsigned int p = 0; p < 2; p++)
		write32((volatile uint8_t *)pair[p] + 0x11c, freq_ctl);
	for (unsigned int i = 0; i < ARRAY_SIZE(fixed); i++)
		for (unsigned int p = 0; p < 2; p++)
			write32((volatile uint8_t *)pair[p] + fixed[i].reg, fixed[i].value);
	for (unsigned int p = 0; p < 2; p++)
		write32((volatile uint8_t *)pair[p] + 0x134, before[p][7] | 0x200);

	/* Initial command mode depends on module type, including the low
	 * selector at 0x140. The second 0x128 write follows first RCOMP.
	 */
	const struct { unsigned int reg, index; uint32_t mask, value; } common[] = {
		{ 0x128, 5, UINT32_MAX, rdimm ? 0x11800 : 0x11b00 },
		{ 0x13c, 9, ~0x4000u, 0x3fff84f0 },
		{ 0x140, 10, ~0xe4000000u | 0x24000000u, rdimm ? 0x240b101f : 0x240b1031 },
	};
	for (unsigned int p = 0; p < 2; p++)
		for (unsigned int i = 0; i < ARRAY_SIZE(common); i++)
			write32((volatile uint8_t *)pair[p] + common[i].reg,
				(before[p][common[i].index] & ~common[i].mask) | common[i].value);

	bool ok = true;
	for (unsigned int p = 0; p < 2; p++) {
		volatile uint8_t *base = pair[p];
		uint32_t a = read32(base + 0x118), b = read32(base + 0x11c);
		printk(BIOS_INFO, "DDRIO pair%u 118=%08x 11c=%08x\n", p, a, b);
		if (a == UINT32_MAX || (a & ~1u) != 0x4c816006 || b != freq_ctl)
			ok = false;
		for (unsigned int i = 0; i < ARRAY_SIZE(fixed); i++) {
			uint32_t actual = read32(base + fixed[i].reg);
			printk(BIOS_INFO, "DDRIO pair%u common %03x=%08x\n", p, fixed[i].reg, actual);
			if (actual == UINT32_MAX || ((actual ^ fixed[i].value) & fixed[i].mask))
				ok = false;
		}
		for (unsigned int i = 0; i < ARRAY_SIZE(common); i++) {
			uint32_t actual = read32(base + common[i].reg);
			printk(BIOS_INFO, "DDRIO pair%u common %03x=%08x\n",
			       p, common[i].reg, actual);
			if (actual == UINT32_MAX || actual !=
			    ((before[p][common[i].index] & ~common[i].mask) | common[i].value))
				ok = false;
		}
		uint32_t actual = read32(base + 0x134);
		printk(BIOS_INFO, "DDRIO pair%u common 134=%08x\n", p, actual);
		/* The hardware readback of rev.91 retained 0xE0000000 at
		 * 0x130 and changed bit 29 at 0x134. Only these observed
		 * differences are ignored; their semantics are unknown.
		 */
		if (actual == UINT32_MAX || ((actual ^ (before[p][7] | 0x200)) & ~0x20000000u))
			ok = false;
	}
	return ok;
}

/* Intel 330784-003, sections 2.1.4 and 2.1.5. */
#define IMC_RCOMP_TIMER 0xc0
#define RCOMP_BUSY (1u << 31)
#define RCOMP_START (1u << 30)
#define RCOMP_MDLL_BYPASS ((1u << 21) | (1u << 20))
#define RCOMP_FIRST_DONE (1u << 16)
#define RCOMP_COUNT_MASK 0xffffu

/* The reference B3 stage releases RESET_IO and starts DCLK before B6
 * programs the common and byte-local PHY controls. Keep DIMM reset active.
 */
bool hswep_start_ddrio_clock(volatile void *imc, bool ecc)
{
	volatile uint8_t *base = imc;
	if (!imc || ((uintptr_t)imc & 0xfff) || read32(base) != HSWEP_IMC0_ID ||
	    read32(base + IMC_MCMTR) != IMC_DDR4_MODE ||
	    read32(base + IMC_INIT_STATE) != IMC_CS_RESET)
		return false;
	uint32_t rcomp = read32(base + IMC_RCOMP_TIMER);
	if (rcomp == UINT32_MAX ||
	    (rcomp & (RCOMP_BUSY | RCOMP_START | RCOMP_MDLL_BYPASS)))
		return false;
	if (!imc_write_checked(base + IMC_MCMTR, training_mode(ecc))) {
		printk(BIOS_ERR, "IMC training mode %08x -> %08x\n",
		       training_mode(ecc), read32(base + IMC_MCMTR));
		return false;
	}
	write32(base + IMC_INIT_STATE, IMC_PHY_ACTIVE);
	udelay(20);
	uint32_t init = read32(base + IMC_INIT_STATE);
	printk(BIOS_INFO, "DDRIO reset/clock state: %08x\n", init);
	return init == IMC_PHY_ACTIVE;
}

/* AAX99018 B3 (FFE11D0A..FFE11D47) and the post-B6 stage
 * (FFE108DD..FFE10902) perform these masked channel CSR updates on
 * populated channels. The caller qualifies family 306F stepping 2.
 * Exact internal field semantics remain undocumented.
 */
bool hswep_ddrio_channel_stage(volatile void *imc,
	volatile void *const csr[HSWEP_CHANNELS], unsigned int mask, bool calibrated)
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	const uint32_t init = calibrated ?
		IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE : IMC_PHY_ACTIVE;
	const unsigned int reg = calibrated ? HSWEP_CH_CSR_4A4 : 0x704;
	const uint32_t bits = calibrated ? HSWEP_CH_TRAINING_OVERRIDE : 0x8821u;
	uint32_t old[HSWEP_CHANNELS];
	volatile uint8_t *global = imc;
	if (!imc || !csr || !mask || (mask & ~0xfu) ||
	    ((uintptr_t)imc & 0xfff) || read32(imc) != HSWEP_IMC0_ID ||
	    !training_mode_valid(global) ||
	    read32(global + IMC_INIT_STATE) != init)
		return false;
	uint32_t rcomp = read32(global + IMC_RCOMP_TIMER);
	if (rcomp == UINT32_MAX ||
	    (rcomp & (RCOMP_BUSY | RCOMP_START | RCOMP_MDLL_BYPASS)) ||
	    (calibrated && !(rcomp & RCOMP_FIRST_DONE)))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(mask & (1u << ch)))
			continue;
		if (!csr[ch] || ((uintptr_t)csr[ch] & 0xfff) || read32(csr[ch]) != ids[ch])
			return false;
		old[ch] = read32((volatile uint8_t *)csr[ch] + reg);
		if (old[ch] == UINT32_MAX)
			return false;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		write32(base + reg, old[ch] | bits);
		uint32_t actual = read32(base + reg);
		printk(BIOS_INFO, "DDRIO stage CH%u %03x: %08x -> %08x\n",
		       ch, reg, old[ch], actual);
		if (actual == UINT32_MAX || (actual & bits) != bits)
			return false;
	}
	return true;
}

/* AAX99018 FFE15E8B. FIRST_DONE is sticky. A compensation after JEDEC
 * needs a fresh START edge even when the previous result is still valid.
 */
static bool run_rcomp(volatile uint8_t *base, bool first)
{
	volatile uint8_t *reg = base + IMC_RCOMP_TIMER;
	uint32_t status = read32(reg);
	if ((status & (RCOMP_BUSY | RCOMP_START | RCOMP_MDLL_BYPASS)) ||
	    (status & RCOMP_FIRST_DONE) != (first ? 0u : RCOMP_FIRST_DONE))
		return false;

	const uint32_t target = (status & ~RCOMP_COUNT_MASK) | 0xed0;
	if (!imc_write_checked(reg, target))
		return false;
	write32(reg, target | RCOMP_START);
	status = read32(reg);
	/* Poll immediately. A short BUSY pulse may end before the first
	 * delay. A static START | FIRST_DONE alone cannot prove a rerun.
	 */
	for (unsigned int i = 0; !first && i < 32 &&
	     (status & (RCOMP_BUSY | RCOMP_FIRST_DONE)) == RCOMP_FIRST_DONE; i++)
		status = read32(reg);
	bool progress = first;
	bool complete = false;
	for (unsigned int i = 0; i <= 200000; i++) {
		if (status == UINT32_MAX || (status & RCOMP_MDLL_BYPASS))
			break;
		if ((status & RCOMP_BUSY) || !(status & RCOMP_FIRST_DONE))
			progress = true;
		else if (progress) {
			complete = true;
			break;
		}
		if (i == 200000)
			break;
		udelay(10);
		status = read32(reg);
	}
	/* Deassert the request even on timeout. Never synthesize DONE. */
	if (status != UINT32_MAX)
		write32(reg, status & ~RCOMP_START);
	const uint32_t final = read32(reg);
	const uint32_t mask = RCOMP_START | RCOMP_BUSY | RCOMP_FIRST_DONE |
			      RCOMP_MDLL_BYPASS | RCOMP_COUNT_MASK;
	bool ok = complete && (final & mask) == (RCOMP_FIRST_DONE | 0xed0);
	printk(ok ? BIOS_INFO : BIOS_ERR, "DDRIO RCOMP first=%u status=%08x final=%08x ok=%u\n",
	       first, status, final, ok);
	return ok;
}

bool hswep_prepare_ddrio(volatile void *imc)
{
	volatile uint8_t *base = imc;
	if (!imc || ((uintptr_t)imc & 0xfff) || read32(base) != HSWEP_IMC0_ID ||
	    !training_mode_valid(base) ||
	    read32(base + IMC_INIT_STATE) != IMC_PHY_ACTIVE)
		return false;

	return run_rcomp(base, true);
}

/* Mode registers share the timing calculation and common JEDEC encoders. */
bool hswep_plan_mrs(const struct ddr4_cycle_minima *t, unsigned int mts,
	const struct hswep_ddr4_policy *policy, uint32_t mr[7])
{
	uint32_t primary, secondary, bg, refresh;
	if (!policy || !mr ||
	    (unsigned int)policy->rtt_nom > DDR4_MR1_RTT_NOM_RZQ_7 ||
	    (unsigned int)policy->drive > DDR4_MR1_ODIMP_RZQ_5 ||
	    (unsigned int)policy->rtt_wr > DDR4_MR2_RTT_WR_RZQ_3 ||
	    (unsigned int)policy->rtt_park > DDR4_MR5_RTT_PARK_RZQ_7 ||
	    policy->vref > 50 ||
	    !hswep_primary_timing_value(t, mts, &primary) ||
	    !hswep_extended_timing_values(t, mts, &secondary, &bg, &refresh))
		return false;
	mr[0] = ddr4_get_mr0((secondary >> 24) & 31, DDR4_MR0_DLL_RESET_YES,
		t->cas, DDR4_MR0_BURST_TYPE_SEQUENTIAL, DDR4_MR0_BURST_LENGTH_FIXED_8);
	mr[1] = ddr4_get_mr1(DDR4_MR1_QOFF_ENABLE, DDR4_MR1_TDQS_DISABLE,
		policy->rtt_nom, DDR4_MR1_WRLVL_DISABLE, policy->drive,
		DDR4_MR1_AL_DISABLE, DDR4_MR1_DLL_ENABLE);
	mr[2] = ddr4_get_mr2(DDR4_MR2_WR_CRC_DISABLE, policy->rtt_wr,
		DDR4_MR2_ASR_AUTO, (primary >> 14) & 31);
	mr[3] = ddr4_get_mr3(DDR4_MR3_MPR_SERIAL, DDR4_MR3_CRC_DM_4,
		DDR4_MR3_FINE_GRAN_REF_NORMAL, DDR4_MR3_TEMP_SENSOR_DISABLE,
		DDR4_MR3_PDA_DISABLE, DDR4_MR3_GEARDOWN_1_2_RATE, DDR4_MR3_MPR_NORMAL, 0);
	mr[4] = ddr4_get_mr4(DDR4_MR4_HPPR_DISABLE, DDR4_MR4_WR_PREAMBLE_1,
		DDR4_MR4_RD_PREAMBLE_1, DDR4_MR4_RD_PREAMBLE_TRAINING_DISABLE,
		DDR4_MR4_SELF_REFRESH_ABORT_DISABLE, DDR4_MR4_CS_TO_CMD_LAT_DISABLE,
		DDR4_MR4_SPPR_DISABLE, DDR4_MR4_INTERNAL_VREF_MON_DISABLE,
		DDR4_MR4_TEMP_CONTROLLED_REFR_DISABLE, DDR4_MR4_MAX_PD_MODE_DISABLE);
	mr[5] = ddr4_get_mr5(DDR4_MR5_RD_DBI_DISABLE, DDR4_MR5_WR_DBI_DISABLE,
		policy->x4 ? DDR4_MR5_DATA_MASK_DISABLE : DDR4_MR5_DATA_MASK_ENABLE,
		policy->rtt_park, DDR4_MR5_ODT_PD_ACTIVADED,
		DDR4_MR5_CA_PARITY_LAT_DISABLE);
	mr[6] = ddr4_get_mr6(4 + ((bg >> 16) & 7), DDR4_MR6_VREFDQ_TRAINING_DISABLE,
		DDR4_MR6_VREFDQ_TRAINING_RANGE_1, policy->vref);
	return true;
}

/* EP command FIFO encoding, reconstructed from the single-HA MRS and ZQCL
 * paths. Address, bank and command type contribute to CA parity. The CS
 * field is active low. Do not interpret common JEDEC commands as addresses.
 */
#define IOSAV_FIFO_CKE (0x3fu << 24)

static bool pack_ddr4_command(unsigned int rank, unsigned int bank, unsigned int addr,
			     unsigned int op, uint32_t words[2])
{
	if (!words || rank >= 8 || bank > 15 || addr > 0x3fff || op > 15)
		return false;
	unsigned int parity = 0;
	for (unsigned int bits = addr; bits; bits >>= 1)
		parity ^= bits & 1;
	for (unsigned int bits = bank; bits; bits >>= 1)
		parity ^= bits & 1;
	for (unsigned int bits = op; bits; bits >>= 1)
		parity ^= bits & 1;
	words[0] = addr | (bank << 24);
	/* Encode the normal active-rank state. iosav_issue resolves CKE
	 * against the live channel masks for the first group of RDIMM RCWs.
	 */
	words[1] = (0x3ffu & ~(1u << rank)) | (op << 12) | IOSAV_FIFO_CKE | (parity << 31);
	return true;
}

bool hswep_encode_ddr4_command(unsigned int rank, uint32_t command, uint32_t words[2])
{
	if (command == ddr4_get_zqcal_cmd(DDR4_ZQCAL_LONG))
		return pack_ddr4_command(rank, 0, 1u << 10, 14, words);
	unsigned int bank = (command >> 20) & 15;
	if (bank > 6 || (command & ~0x00703fffu))
		return false;
	return pack_ddr4_command(rank, bank, command & 0x3fff, 8, words);
}

bool hswep_encode_mpr_read(unsigned int rank, unsigned int location, uint32_t words[2])
{
	/* JEDEC MPR location is selected by BA[1:0]; BG and address zero. */
	if (location > 3)
		return false;
	return pack_ddr4_command(rank, location, 0, 13, words);
}

#define IMC_RAS_ID 0x2f718086u
#define IOSAV_GLOBAL_STATUS 0x200
#define IOSAV_CHANNEL_STATUS 0x204
#define IOSAV_CONTROL(ch) (0x208 + 4 * (ch))
#define IOSAV_CH_MODE 0x500
#define IOSAV_CH_COUNT 0x504
#define IOSAV_CH_INDEX 0x52c
#define IOSAV_CH_WORD0 0x530
#define IOSAV_CH_WORD1 0x534
#define IMC_CH_ODT_OTHER 0x260
#define IMC_CH_ODT_TARGET 0x270

static bool iosav_idle(volatile uint8_t *ras)
{
	uint32_t status = read32(ras + IOSAV_GLOBAL_STATUS);
	return status != UINT32_MAX && !(status & 5);
}

static bool iosav_issue(volatile uint8_t *ras, volatile uint8_t *csr,
			unsigned int ch, const uint32_t words[2],
			uint32_t command, unsigned int delay_cycles)
{
	uint32_t saved, mode, status;
	uint32_t rank_ctl = read32(csr + IOSAV_CH_RANK);
	const uint32_t masks = rank_ctl & IOSAV_CKE_MASK;
	const bool initial_rcw = (masks == 1 || masks == 3) && (command >> 20) == 7;
	if (rank_ctl == UINT32_MAX || !iosav_idle(ras) ||
	    (!initial_rcw && masks != iosav_rank_bits(1) && masks != iosav_rank_bits(3)))
		return false;

	/* FFE32E59: populated ranks with no enabled CKE have a zero FIFO
	 * field. Preserve CA parity, opcode and the active-low CS mask.
	 */
	const uint32_t word1 = initial_rcw ? words[1] & ~IOSAV_FIFO_CKE : words[1];
	saved = read32(ras + IOSAV_CONTROL(ch));
	mode = read32(csr + IOSAV_CH_MODE);
	if (saved == UINT32_MAX || mode == UINT32_MAX || (saved & 1))
		return false;

	/* One command in the channel FIFO, using the reference single-command
	 * sequencer mode. Keep unrelated mode bits intact.
	 */
	write32(csr + IOSAV_CH_MODE, mode & ~0xbu);
	write32(csr + IOSAV_CH_INDEX, 0);
	write32(csr + IOSAV_CH_WORD0, words[0]);
	write32(csr + IOSAV_CH_WORD1, word1);
	write32(csr + IOSAV_CH_COUNT, delay_cycles);
	write32(ras + IOSAV_CONTROL(ch), 0x200);
	uint32_t armed = read32(ras + IOSAV_CONTROL(ch));
	status = read32(ras + IOSAV_CHANNEL_STATUS);
	if (armed == UINT32_MAX || !(armed & 0x200) || status == UINT32_MAX) {
		printk(BIOS_ERR, "IMC CH%u IOSAV arm failed: ctl=%08x status=%08x\n", ch, armed, status);
		write32(ras + IOSAV_CONTROL(ch), saved);
		return false;
	}
	const uint32_t done = 1u << (16 + ch);
	const uint32_t before = status;
	bool fresh = !(before & done);
	write32(ras + IOSAV_CONTROL(ch), 0x205);
	uint32_t launched = read32(ras + IOSAV_CONTROL(ch));
	if (launched == UINT32_MAX)
		return false;
	for (unsigned int i = 0; i < 1000; i++) {
		udelay(1);
		status = read32(ras + IOSAV_CHANNEL_STATUS);
		if (status == UINT32_MAX)
			break;
		uint32_t global_status = read32(ras + IOSAV_GLOBAL_STATUS);
		if (global_status == UINT32_MAX)
			break;
		if (!(status & done) || (global_status & 5))
			fresh = true;
		/* The reference waits for idle and the channel's ready bit.
		 * A short command can finish before the first PCI read. Log
		 * whether a fresh transition was observed; do not mistake an
		 * immediate idle acknowledgement for proof of DIMM response.
		 */
		if (!(global_status & 5) && (status & done)) {
			uint32_t ctl = read32(ras + IOSAV_CONTROL(ch));
			if (ctl == UINT32_MAX)
				break;
			write32(ras + IOSAV_CONTROL(ch), (ctl & ~1u) | 4u);
			write32(ras + IOSAV_CONTROL(ch), saved);
			printk((command == 0x700000 || command == 0x70009c) ? BIOS_INFO : BIOS_SPEW,
			       "IMC CH%u JEDEC %08x masks=%08x FIFO=%08x/%08x ready=%08x->%08x edge=%u\n",
			       ch, command, masks, words[0], word1, before, status, fresh);
			return true;
		}
	}
	printk(BIOS_ERR, "IMC CH%u JEDEC timeout: command=%08x ctl=%08x/%08x status=%08x->%08x\n",
	       ch, command, armed, launched, before, status);
	return false;
}

/* AAX99018, FFE2BC5F and FFE2AEEF. The B side of a registered DIMM
 * inverts CA after rank mirroring. MPR writes invert BG, not BA.
 * Recompute parity only after both transformations.
 */
static bool iosav_side(volatile void *ras, volatile void *csr, unsigned int ch,
		       const struct hswep_ddrio_feedback_config *target,
		       uint32_t command, bool side_b, bool pattern)
{
	uint32_t words[2];
	if ((target->rank & 1) && target->rank1_mirrored)
		command = ddr4_mrs_mirror_pins(command);
	if (side_b)
		command ^= ((pattern ? 0xcu : 0xfu) << 20) | 0x2bf8;
	if (!pack_ddr4_command(target->rank, command >> 20, command & 0x3fff,
			       pattern ? 12 : 8, words))
		return false;
	return iosav_issue(ras, csr, ch, words, pattern ? 0x110000a5 : command, 6);
}

bool iosav_mrs(volatile void *ras, volatile void *csr, unsigned int ch,
		      const struct hswep_ddrio_feedback_config *target, uint32_t command)
{
	if (!iosav_side(ras, csr, ch, target, command, false, false))
		return false;
	if (target->rcd) {
		udelay(1);
		if (!iosav_side(ras, csr, ch, target, command, true, false))
			return false;
	}
	return true;
}

/* RCWs use MR7 on CS0 only, never the SPD bus. For a conventional
 * RDIMM the controller enables CKE for the populated ranks between the
 * clock configuration and the final RC09/RC0D writes (FFE2F4BB).
 */
static bool iosav_rcw(volatile void *ras, volatile void *csr, unsigned int ch, uint16_t rcw)
{
	uint32_t words[2];
	if (!pack_ddr4_command(0, 7, rcw, 8, words) ||
	    !iosav_issue(ras, csr, ch, words, 0x700000 | rcw, 6))
		return false;
	udelay(1);
	return true;
}

static uint8_t swap_drive_pairs(uint8_t drive)
{
	return ((drive & 3) << 2) | ((drive >> 2) & 3);
}

static bool init_rcd(volatile void *ras, volatile void *csr, unsigned int ch,
		     const struct ddr4_rcd *rcd, unsigned int mts)
{
	/* RC03..05 are the SPD drive strengths. RC0A is the speed bin,
	 * RC3x is the fine speed code in 20 MT/s steps above 1241 MT/s.
	 * RC08 selects dual CS and at most 17 address pins.
	 */
	const uint16_t words[] = {
		0x00, 0x10, 0x20, 0x30 | (rcd->ca_drive >> 4),
		0x40 | swap_drive_pairs(rcd->ca_drive),
		0x50 | swap_drive_pairs(rcd->clock_drive),
		0x40f, 0x8b, 0xa0 | (mts > 1866 ? 2 : mts > 1600),
		0xb0, 0xc0, 0xe0, 0xf0, 0x300 | ((mts - 1241) / 20),
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
		if (!iosav_rcw(ras, csr, ch, words[i]))
			return false;
	return true;
}

bool hswep_jedec_init(const struct hswep_imc_config *config, volatile void *ras,
	volatile void *const csr[HSWEP_CHANNELS], const struct hswep_imc_geometry *plan,
	unsigned int mts, const uint32_t mrs[HSWEP_CHANNELS][7])
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	static const uint8_t order[] = { 3, 6, 5, 4, 2, 1, 0 };
	uint32_t rank_ctl[HSWEP_CHANNELS], mr2_shadow[HSWEP_CHANNELS], words[2];
	if (!config || !config->global || !ras || !csr || !plan || !mrs ||
	    ((uintptr_t)config->global & 0xfff) || ((uintptr_t)ras & 0xfff) ||
	    !plan->channel_mask || (plan->channel_mask & ~0xfu) ||
	    !hswep_ddr4_bin_for_rate(mts) || (plan->ecc && mts > 2133) ||
	    read32(config->global) != HSWEP_IMC0_ID || read32(ras) != IMC_RAS_ID)
		return false;
	volatile uint8_t *global = config->global;
	if (read32(global + IMC_MCMTR) != training_mode(plan->ecc) ||
	    read32(global + IMC_INIT_STATE) != IMC_PHY_ACTIVE ||
	    (read32(global + IMC_RCOMP_TIMER) & (RCOMP_BUSY | RCOMP_START | RCOMP_FIRST_DONE))
		!= RCOMP_FIRST_DONE || !iosav_idle(ras))
		return false;

	/* Preflight both channels before changing RESET# or the rank masks. */
	const struct hswep_dimm_geometry *first =
		&plan->slot[__builtin_ctz(plan->channel_mask)][0];
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		const struct hswep_dimm_geometry *g = &plan->slot[ch][0];
		const uint32_t *mr = mrs[ch];
		for (unsigned int i = 0; i < 7; i++)
			if ((mr[i] >> 20) != i || !hswep_encode_ddr4_command(0, mr[i], words))
				return false;
		if (g->rcd.valid != first->rcd.valid ||
		    (!g->rcd.valid && g->rank_mask != first->rank_mask) ||
		    (g->rank_mask != 1 && g->rank_mask != 3) ||
		    (g->rcd.valid && (!plan->ecc ||
				      (g->mtr & DIMMMTR_WIDTH))) ||
		    plan->slot[ch][1].rank_mask || plan->slot[ch][2].rank_mask ||
		    !csr[ch] || ((uintptr_t)csr[ch] & 0xfff) || read32(csr[ch]) != ids[ch])
			return false;
		volatile uint8_t *base = csr[ch];
		rank_ctl[ch] = read32(base + IOSAV_CH_RANK);
		mr2_shadow[ch] = read32(base + 0x21c);
		if (rank_ctl[ch] == UINT32_MAX || mr2_shadow[ch] == UINT32_MAX ||
		    read32(base + 0x22c) == UINT32_MAX || read32(base + 0x230) == UINT32_MAX ||
		    read32(base + IMC_CH_ODT_OTHER) == UINT32_MAX ||
		    read32(base + IMC_CH_ODT_TARGET) == UINT32_MAX)
			return false;
	}
	/* FFE1284A: install the populated rank mask while keeping CKE low.
	 * The second mask is enabled only after the initial RDIMM RCWs.
	 * The reference sets CS output enables and then both copies of the rank mask.
	 */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		/* AAX99018 FFDE87B8, slot 0 only. Each byte selects the
		 * ODT pins for one target rank. Omit unpopulated ranks.
		 */
		const bool dual = plan->slot[ch][0].rank_mask == 3;
		if (!imc_write_checked(base + IMC_CH_ODT_OTHER, dual ? 0x0102 : 0) ||
		    !imc_write_checked(base + IMC_CH_ODT_TARGET, dual ? 0x0201 : 1))
			return false;
		uint32_t present = (rank_ctl[ch] & ~IOSAV_CKE_MASK) | plan->slot[ch][0].rank_mask;
		if (!imc_write_checked(base + IOSAV_CH_RANK, present))
			return false;
	}
	const uint32_t reset = IMC_PHY_ACTIVE;
	udelay(200);
	write32(global + IMC_INIT_STATE, reset | IMC_DIMM_RESET_N);
	if (read32(global + IMC_INIT_STATE) != (reset | IMC_DIMM_RESET_N))
		return false;
	/* FFE126F9: DDR4 RDIMM configures the RCD before the 500 us wait. */
	udelay(first->rcd.valid ? 5 : 500);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		const struct hswep_dimm_geometry *g = &plan->slot[ch][0];
		if (g->rcd.valid) {
			if (!init_rcd(ras, base, ch, &g->rcd, mts))
				return false;
			udelay(500);
		}
		uint32_t target = (rank_ctl[ch] & ~IOSAV_CKE_MASK) |
			iosav_rank_bits(g->rank_mask);
		write32(base + IOSAV_CH_RANK, target);
		uint32_t actual = read32(base + IOSAV_CH_RANK);
		printk(BIOS_INFO, "IMC CH%u rank/CKE %08x->%08x\n", ch, target, actual);
		if (actual == UINT32_MAX || ((actual ^ target) & IOSAV_CKE_MASK))
			return false;
	}
	udelay(3); /* tXPR, including the supported tRFC range */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		const struct hswep_dimm_geometry *g = &plan->slot[ch][0];
		const uint32_t *mr = mrs[ch];
		struct hswep_ddrio_feedback_config target = {
			.rcd = g->rcd.valid ? &g->rcd : NULL,
			.rank1_mirrored = g->rank1_mirrored,
		};
		if (target.rcd && (!iosav_rcw(ras, base, ch, 0x9c) ||
				   !iosav_rcw(ras, base, ch, 0xd4 | (g->rank1_mirrored << 3))))
			return false;
		/* The controller retains MR0/MR2/MR5 separately from the IOSAV
		 * command FIFO. Initialize the documented mode payload here.
		 * DDR4 bit 31 selects registered modules, bit 24 mirrors slot 0.
		 * MR0's self-clearing DLL reset bit is not kept in the shadow.
		 */
		const uint32_t mr2_mask = 0x81ff003f;
		const uint32_t shadow2 = (mr2_shadow[ch] & ~mr2_mask) |
			(g->rcd.valid ? 1u << 31 : 0) |
			(g->rank1_mirrored ? 1u << 24 : 0) |
			((mr[2] & 0xff00) << 8) | (mr[2] & 0x3f);
		const uint32_t shadow0 = mr[0] & 0x3eff;
		const uint32_t shadow5 = mr[5] & 0x3fff;
		for (unsigned int i = 0; i < ARRAY_SIZE(order); i++) {
			unsigned int reg = 0;
			uint32_t expected = 0, mask = UINT32_MAX;
			switch (order[i]) {
			case 0: reg = 0x22c; expected = shadow0; break;
			case 2: reg = 0x21c; expected = shadow2; mask = mr2_mask; break;
			case 5: reg = 0x230; expected = shadow5; break;
			default: break;
			}
			if (reg) {
				write32(base + reg, expected);
				uint32_t actual = read32(base + reg);
				if (actual == UINT32_MAX || ((actual ^ expected) & mask)) {
					printk(BIOS_ERR, "IMC CH%u MR%u shadow %03x: %08x -> %08x\n",
					       ch, order[i], reg, expected, actual);
					return false;
				}
			}
		}
		for (unsigned int r = 0; g->rank_mask & (1u << r); r++) {
			target.rank = r;
			for (unsigned int i = 0; i < ARRAY_SIZE(order); i++) {
				uint32_t cmd = mr[order[i]];
				if (!iosav_mrs(ras, base, ch, &target, cmd))
					return false;
				udelay(1);
				/* MR6 with A7 clear alone does not calibrate VrefDQ.
				 * Enter training, latch the code, then exit with the same
				 * range and code on each rank, including UDIMMs. */
				if (order[i] != 6)
					continue;
				for (unsigned int j = 0; j < 3; j++) {
					uint32_t vref = cmd | (j < 2 ? 0x80 : 0);
					if (!iosav_mrs(ras, base, ch, &target, vref))
						return false;
					udelay(1);
				}
			}
		}
		/* Finish mode register programming on all ranks before ZQCL. */
		const uint32_t zq = ddr4_get_zqcal_cmd(DDR4_ZQCAL_LONG);
		for (unsigned int r = 0; g->rank_mask & (1u << r); r++) {
			if (!hswep_encode_ddr4_command(r, zq, words) ||
			    !iosav_issue(ras, base, ch, words, zq, 6))
				return false;
			udelay(2);
#if CONFIG(HASWELL_EP_DIAGNOSTICS)
			if (!hswep_raw_diag_pending(global, ras, base, ch, r))
				return false;
#endif
		}
		printk(BIOS_INFO, "IMC CH%u MR shadows: MR0=%08x MR2=%08x MR5=%08x\n",
		       ch, read32(base + 0x22c), read32(base + 0x21c), read32(base + 0x230));
	}
	/* Cold B6 keeps refresh off through the receiver offset scan.
	 * FFE12AC3 releases RESET# and FFE15C4B pulses only RESET_IO.
	 */
	return read32(global + IMC_INIT_STATE) == (reset | IMC_DIMM_RESET_N);
}

/* The single-HA lane selector places bytes 0..6 at a 0x200 stride in
 * the first DDRIO function, and bytes 7..8 in the next function.
 * The two feedback words correspond to the reference's low/high-nibble
 * selector groups. Include the check byte on the ECC profile.
 * These are raw training observations, not decoded MPR data.
 */
static bool ddrio_windows_valid(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch)
{
	static const uint32_t ids[HSWEP_CHANNELS][2] = {
		{ 0x2fbc8086, 0x2fbd8086 }, { 0x2fbe8086, 0x2fbf8086 },
		{ 0x2fb88086, 0x2fb98086 }, { 0x2fba8086, 0x2fbb8086 },
	};
	if (!ddrio || ch >= HSWEP_CHANNELS || (ddrio->rcd && !ddrio->rcd->valid))
		return false;
	for (unsigned int i = 0; i < 2; i++)
		if (!ddrio->group[i] || ((uintptr_t)ddrio->group[i] & 0xfff) ||
		    read32(ddrio->group[i]) != ids[ch][i])
			return false;
	return true;
}

static bool ddrio_rank_valid(const struct hswep_ddrio_feedback_config *d)
{
	return d->ranks <= HSWEP_TX_RANKS && d->rank < d->ranks;
}

static bool ddrio_feedback_qualified(const struct hswep_ddrio_feedback_config *d,
				     unsigned int ch)
{
	return ddrio_windows_valid(d, ch) && ddrio_rank_valid(d);
}

enum seed_action { SEED_PREFLIGHT, SEED_WRITE, SEED_VERIFY };

/* Each nibble has five per-rank words at a four-byte rank stride and
 * two shared words. The adjacent 0x2a8 counter must never be seeded.
 */
static bool ddrio_seed_lane(volatile uint8_t *base,
			    const struct hswep_ddrio_feedback_config *d,
			    bool extended, enum seed_action action)
{
	static const struct { uint16_t offset; uint32_t value; } seeds[] = {
		{ 0x200, 0 }, { 0x220, 0 }, { 0x240, 0 },
		{ 0x260, 0x00208208 }, { 0x280, 0x0007bdef },
		{ 0x2a0, 0 }, { 0x2a4, 0 },
	};

	for (unsigned int n = 0; n < 2; n++) {
		for (unsigned int i = 0; i < ARRAY_SIZE(seeds); i++) {
			unsigned int offset = seeds[i].offset;
			const unsigned int count = offset < 0x2a0 ? d->ranks : 1;
			uint32_t value = seeds[i].value;
			/* FFE1B351..1B3F3, topology rows FFDEB090. The zero
			 * write is followed by parameter 5 for every DQ bit.
			 */
			if (offset == 0x2a4) {
				const unsigned int percent = d->ranks == 2 ? 77 : 75;
				value = ((percent - 50) * 127 / 50) * 0x01010101u;
			}
			/* FFE1BDA3..1BF20 calls parameter 0x19 after writing
			 * the raw rank seeds. With a cold (zero) phase shadow
			 * FFE17818 adds 35 PI ticks in extended mode. Only
			 * DQ0 of each nibble is selected here. The other three
			 * fields stay at 8. The upper half of x8 starts one
			 * tick later. Neither seed crosses a coarse boundary.
			 */
			if (offset == 0x260) {
				unsigned int dq0 = 1 + (d->device_width != 4 && n);
				value = (value & ~63u) | (dq0 + (extended ? 35 : 0));
			}
			if (d->device_width != 4 && n && offset == 0x280)
				value |= 1u << 20;
			for (unsigned int rank = 0; rank < count; rank++) {
				volatile uint8_t *reg = base + n * 0x100 + offset + rank * 4;
				if (action == SEED_WRITE) {
					if (offset == 0x2a4)
						write32(reg, 0);
					if (offset == 0x260)
						write32(reg, seeds[i].value);
					write32(reg, value);
					if (offset == 0x2a4)
						udelay(1);
					continue;
				}
				uint32_t actual = read32(reg);
				if (actual == UINT32_MAX ||
				    (action == SEED_VERIFY && actual != value)) {
					printk(BIOS_ERR, "DDRIO seed %p expected=%08x actual=%08x\n",
					       reg, value, actual);
					return false;
				}
			}
		}
	}
	return true;
}

/* The family-0, stepping-2 DDR4 initialization writes byte-local controls
 * before the first resistance compensation. The common controls at 0x1xx
 * do not replace these settings. The receiver termination choice is
 * supplied explicitly (reference termination modes 1 and 3).
 *
 * The initial fields are derived from the stepping/voltage-specific
 * register contract. The phase sweep updates 0x2ac after first RCOMP.
 */
bool hswep_ddrio_lane_init(volatile void *imc,
	const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
	unsigned int channel_mask, unsigned int mts, unsigned int receiver_ohms)
{
	const uint32_t termination = receiver_ohms == 50 ? 3 :
		receiver_ohms == 100 ? 1 : 0;
	const struct { uint16_t reg; uint32_t value; uint32_t mask; } fields[] = {
		{ 0x2e8, 0x00001000, UINT32_MAX },
		{ 0x2ec, 0x07efd000, UINT32_MAX },
		{ 0x2f0, 0x08000400, UINT32_MAX },
		{ 0x2f4, 0x42009e0f | (termination << 6), UINT32_MAX },
		/* FFE12447 selects extended delay at ratio index 10. */
		{ 0x2ac, mts >= 2133 ? 0x00067f84 : 4, UINT32_MAX },
		{ 0x2d4, 0x4802a613, UINT32_MAX },
		{ 0x2d8, 0x10412010, UINT32_MAX },
	};
	/* The command/address groups are in the second DDRIO function,
	 * above the data-byte windows. Companion groups use the primary
	 * group's initial register value for fields that must be retained.
	 */
	static const struct { uint16_t reg, source; uint32_t keep, value; } ca[] = {
		{ 0x600, 0x600, 0, 0x00618000 },
		{ 0xc00, 0x600, 0, 0x00618000 },
		{ 0x60c, 0x60c, 0x100e627c, 0x21e00008 },
		{ 0xc0c, 0x60c, 0x100e627c, 0x21e00008 },
		{ 0x630, 0x630, ~8u, 0x03c00000 },
		{ 0xc30, 0x630, ~8u, 0x03c00000 },
		{ 0x810, 0x810, 0, 0x014d3000 },
		{ 0xe10, 0x810, 0, 0x014d3000 },
		{ 0x81c, 0x81c, 0xf1ffffff, 0x21e00108 },
		{ 0xe1c, 0x81c, 0xf1ffffff, 0x21e00108 },
		{ 0x820, 0x820, ~0x40000000u, 0 },
		{ 0xe20, 0x820, ~0x40000000u, 0 },
		{ 0x830, 0x830, 0xfffff81f, 0x03c00000 },
		{ 0xe30, 0x830, 0xfffff81f, 0x03c00000 },
		{ 0xa04, 0xa04, 0, 0x014d3009 },
		{ 0xa10, 0xa10, 0, 0x01e60808 },
	};
	uint32_t before[HSWEP_CHANNELS][HSWEP_MAX_LANES][ARRAY_SIZE(fields)];
	uint32_t ca_target[HSWEP_CHANNELS][ARRAY_SIZE(ca)];

	if (!imc || !ddrio || ((uintptr_t)imc & 0xfff) ||
	    !hswep_ddr4_bin_for_rate(mts) || !termination || !channel_mask || (channel_mask & ~0xfu) ||
	    read32(imc) != HSWEP_IMC0_ID ||
	    !training_mode_valid(imc) ||
	    read32((volatile uint8_t *)imc + IMC_INIT_STATE) != IMC_PHY_ACTIVE)
		return false;

	/* RCOMP spans both physical channels of each pair. The upper byte
	 * of PAIR_COMP is live status and must not enter the byte profile.
	 */
	uint32_t profile[HSWEP_CHANNELS / 2];
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!ddrio_windows_valid(&ddrio[ch], ch))
			return false;
		if (ch & 1) {
			volatile uint8_t *pair = ddrio[ch].group[1];
			uint32_t word = read32(pair + DDRIO_PAIR_COMP) & DDRIO_COMP_PROFILE_MASK;
			if (word != DDRIO_COMP_DDR4_1200)
				return false;
			profile[ch / 2] = word;
		}
		for (unsigned int lane = 0; lane < HSWEP_MAX_LANES; lane++)
			if (read32(ddrio_byte(&ddrio[ch], lane) + DDRIO_BYTE_COMP) == UINT32_MAX)
				return false;
		if (!(channel_mask & (1u << ch)))
			continue;
		if (!ddrio_rank_valid(&ddrio[ch]) ||
		    read32((volatile uint8_t *)imc + IMC_MCMTR) != training_mode(ddrio[ch].ecc))
			return false;
		volatile uint8_t *command = ddrio[ch].group[1];
		for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
			uint32_t old = read32(command + ca[i].source);
			if (old == UINT32_MAX || read32(command + ca[i].reg) == UINT32_MAX)
				return false;
			ca_target[ch][i] = (old & ca[i].keep) | ca[i].value;
			if (ca[i].reg == 0xa10) {
				if (ddrio[ch].rcd)
					ca_target[ch][i] |= 1u << 16;
				if (mts < 2133)
					ca_target[ch][i] &= ~0x800u;
			}
		}
		for (unsigned int lane = 0; lane < ddrio_lanes(&ddrio[ch]); lane++) {
			volatile uint8_t *base = ddrio_byte(&ddrio[ch], lane);
			for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
				before[ch][lane][i] = read32(base + fields[i].reg);
				if (before[ch][lane][i] == UINT32_MAX)
					return false;
			}
			if (!ddrio_seed_lane(base, &ddrio[ch], mts >= 2133, SEED_PREFLIGHT))
				return false;
		}
	}

	/* FFE1B2C6..1B304 precedes the channel-enable test at FFE1B325.
	 * Populate all nine physical slices even for a non-ECC DIMM. Only
	 * the subsequent controls and rank seeds depend on population.
	 */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int lane = 0; lane < HSWEP_MAX_LANES; lane++) {
			volatile uint8_t *reg = ddrio_byte(&ddrio[ch], lane) + DDRIO_BYTE_COMP;
			/* Like PAIR_COMP, individual slices can expose a changing
			 * upper byte even before the first RCOMP request. */
			uint32_t old = read32(reg);
			if (old == UINT32_MAX)
				return false;
			write32(reg, (old & ~DDRIO_COMP_PROFILE_MASK) | profile[ch / 2]);
			uint32_t actual = read32(reg);
			if ((actual & DDRIO_COMP_PROFILE_MASK) != profile[ch / 2]) {
				printk(BIOS_ERR, "DDRIO CH%u byte%u compensation %08x -> %08x\n",
				       ch, lane, profile[ch / 2], actual);
				return false;
			}
		}
	}

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		for (unsigned int lane = 0; lane < ddrio_lanes(&ddrio[ch]); lane++) {
			volatile uint8_t *base = ddrio_byte(&ddrio[ch], lane);
			for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
				uint32_t target = (before[ch][lane][i] & ~fields[i].mask) |
					fields[i].value;
				write32(base + fields[i].reg, target);
			}
			ddrio_seed_lane(base, &ddrio[ch], mts >= 2133, SEED_WRITE);
		}
		volatile uint8_t *command = ddrio[ch].group[1];
		for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++)
			write32(command + ca[i].reg, ca_target[ch][i]);
	}
	bool ok = true;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		printk(BIOS_INFO, "IMC CH%u lane0 initial", ch);
		for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++)
			printk(BIOS_INFO, " %03x=%08x", fields[i].reg, before[ch][0][i]);
		printk(BIOS_INFO, "\n");
		for (unsigned int lane = 0; lane < ddrio_lanes(&ddrio[ch]); lane++) {
			volatile uint8_t *base = ddrio_byte(&ddrio[ch], lane);
			for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
				uint32_t actual = read32(base + fields[i].reg);
				if (actual == UINT32_MAX ||
				    ((actual ^ fields[i].value) & fields[i].mask)) {
					printk(BIOS_ERR, "IMC CH%u lane%u %03x expected=%08x actual=%08x\n",
					       ch, lane, fields[i].reg, fields[i].value, actual);
					ok = false;
				}
			}
			if (!ddrio_seed_lane(base, &ddrio[ch], mts >= 2133, SEED_VERIFY))
				ok = false;
		}
		volatile uint8_t *command = ddrio[ch].group[1];
		for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
			uint32_t actual = read32(command + ca[i].reg);
			if (actual != ca_target[ch][i]) {
				printk(BIOS_ERR, "IMC CH%u CA %03x expected=%08x actual=%08x\n",
				       ch, ca[i].reg, ca_target[ch][i], actual);
				ok = false;
			}
		}
	}
	if (ok)
		printk(BIOS_INFO, "DDRIO CA, byte and rank profile verified: mask=%x termination=%u ohm\n",
		       channel_mask, receiver_ohms);
	return ok;
}

/* Family 0 stepping 2, single HA, one DIMM per populated odd channel.
 * AAX99018 FFE5A568: route, group, signal and unscaled skew for the
 * three CAPID4 columns. Preserve the order of the per-pin strobes.
 */
struct phase_entry {
	uint8_t channel, group, signal, skew[3];
};

static const struct phase_entry control_phases[] = {
	{ 1, 1,  6, {  29,  81,  81 } },
	{ 1, 1,  0, {  29,  81,  81 } },
	{ 1, 0,  0, {  22,  81,  81 } },
	{ 1, 1,  8, {  81, 103, 103 } },
	{ 1, 1,  7, {  51,  81,  81 } },
	{ 1, 1,  1, {  51,  81,  81 } },
	{ 1, 0,  1, {  44,  81,  81 } },
	{ 1, 1,  9, {  51,  73,  73 } },
	{ 1, 1,  2, {  44,  73,  73 } },
	{ 1, 0,  2, {  37,  73,  81 } },
	{ 1, 0,  6, {   0,   0,   0 } },
	{ 1, 0,  7, {   7,   0,   0 } },
	{ 1, 1, 10, {  59,  73,  73 } },
	{ 1, 1,  3, {  51,  73,  73 } },
	{ 1, 0,  3, {  44,  73,  73 } },
	{ 1, 0,  4, {  59,  88,  88 } },
	{ 1, 0,  5, {  66,  73,  73 } },
	{ 1, 0,  8, {  15,  44,  44 } },
	{ 1, 0,  9, {   7,  37,  37 } },
	{ 1, 1,  4, {  81,  95,  95 } },
	{ 1, 1,  5, {  73,  95, 103 } },
	{ 3, 1,  6, {  22,  29,  29 } },
	{ 3, 1,  0, {  22,  29,  29 } },
	{ 3, 0,  0, {  22,  29,  29 } },
	{ 3, 1,  8, {  66,  59,  59 } },
	{ 3, 1,  7, {  22,  29,  29 } },
	{ 3, 1,  1, {  22,  29,  29 } },
	{ 3, 0,  1, {  22,  29,  29 } },
	{ 3, 1,  9, {  15,   0,   0 } },
	{ 3, 1,  2, {  22,   0,   0 } },
	{ 3, 0,  2, {  22,   0,   0 } },
	{ 3, 0,  6, { 110,  81,  81 } },
	{ 3, 0,  7, {  81,  81,  81 } },
	{ 3, 1, 10, {  37,  37,  37 } },
	{ 3, 1,  3, {  37,  37,  37 } },
	{ 3, 0,  3, {  37,  37,  37 } },
	{ 3, 0,  4, {   7,  66,  66 } },
	{ 3, 0,  5, {   7,  73,  73 } },
	{ 3, 0,  8, {   7,  73,  73 } },
	{ 3, 0,  9, {   7,  73,  73 } },
	{ 3, 1,  4, {   0,  29,  29 } },
	{ 3, 1,  5, {   7,  44,  44 } },
};

static const struct phase_entry command_phases[] = {
	{ 1, 1,  0, {  22, 103, 103 } },
	{ 1, 1,  3, {  81,  95,  95 } },
	{ 1, 1,  4, {  44, 110, 110 } },
	{ 1, 1,  1, {  59, 103, 103 } },
	{ 1, 0,  1, {  59,  88,  88 } },
	{ 1, 0,  0, {  51,  88,  88 } },
	{ 1, 0,  3, {  51,  81,  81 } },
	{ 1, 0,  4, {  66,  66,  66 } },
	{ 1, 1,  2, {  73,  95,  95 } },
	{ 1, 0,  2, {  44,  73,  73 } },
	{ 1, 1,  5, {  44, 103, 103 } },
	{ 1, 0,  5, {  22,  95,  95 } },
	{ 3, 1,  0, {  51,  59,  59 } },
	{ 3, 1,  3, {  59,  59,  66 } },
	{ 3, 1,  4, {  44,  51,  51 } },
	{ 3, 1,  1, {  59,  44,  44 } },
	{ 3, 0,  1, {  73,  66,  66 } },
	{ 3, 0,  0, {  66,  59,  59 } },
	{ 3, 0,  3, {  59,  66,  66 } },
	{ 3, 0,  4, {  73,  81,  81 } },
	{ 3, 1,  2, {   7,  37,  37 } },
	{ 3, 0,  2, {  66,  81,  81 } },
	{ 3, 1,  5, {  66,  66,  66 } },
	{ 3, 0,  5, {  51,  66,  66 } },
};

static const struct phase_entry clock_phases[] = {
	{ 1, 0,  0, {  44,  73,  73 } },
	{ 3, 0,  0, {  44,  44,  44 } },
	{ 1, 0,  2, {  73, 103, 103 } },
	{ 3, 0,  2, {  22,  15,  15 } },
	{ 1, 0,  1, {  73, 110, 110 } },
	{ 3, 0,  1, {  22,  15,  15 } },
	{ 1, 0,  3, {  66, 103, 103 } },
	{ 3, 0,  3, {  15,  22,  22 } },
};

enum phase_group { PHASE_CONTROL, PHASE_COMMAND, PHASE_CLOCK };

static bool program_pin(volatile uint8_t *global, volatile uint8_t *base,
			enum phase_group kind, const struct phase_entry *pin,
			unsigned int column, const struct hswep_ddr4_bin *bin)
{
	static const uint16_t control_offsets[] = { 0x818, 0x834, 0x838 };
	static const uint16_t control_wrap[2][11] = {
		{ 2, 0x88, 0x40, 1, 4, 0x10, 0x20, 0x100, 0x800, 0x200, 0x400 },
		{ 4, 0x40, 2, 0x20, 0x200, 0x400, 0x10, 1, 0x88, 0x100, 0x800 },
	};
	static const uint16_t command_wrap[2][6] = {
		{ 0x82, 0x900, 0x41, 0x28, 0x600, 0x14 },
		{ 0x108, 0x14, 3, 0xc00, 0xc0, 0x220 },
	};
	const unsigned int id = pin->signal, g = pin->group;
	const unsigned int group_offset = 0x600 * g;
	const bool clock = kind == PHASE_CLOCK;
	const bool extended = bin->mts >= 2133;
	unsigned int reg, shift, companion, reference, ref_shift = 0, bias, toggle;
	if (clock) {
		reg = 0xa0c;
		shift = id * 8;
		companion = 0xa00;
		reference = 0xa1c;
		bias = 32;
		toggle = 0x10u << id;
	} else if (kind == PHASE_CONTROL) {
		reg = control_offsets[id / 4] + group_offset;
		shift = (id % 4) * 8;
		companion = 0x820 + group_offset;
		reference = 0x82c + group_offset;
		bias = g ? 32 : 0;
		toggle = (uint32_t)control_wrap[g][id] << 18;
	} else {
		reg = (id < 3 ? 0x608 : 0x618) + group_offset;
		shift = (id % 3) * 9;
		companion = 0x610 + group_offset;
		reference = 0x62c + group_offset;
		ref_shift = id < 3 ? 0 : 22;
		bias = g || id >= 3 ? 32 : 0;
		toggle = command_wrap[g][id];
	}

	const uint32_t old = read32(base + reg);
	const uint32_t ref = read32(base + reference);
	const uint32_t wrap = read32(base + companion);
	const uint32_t ctl = read32(base + 0xa10);
	if (old == UINT32_MAX || ref == UINT32_MAX || wrap == UINT32_MAX ||
	    ctl == UINT32_MAX || (ctl & (1u << 31)))
		return false;

	const uint32_t phase = (clock ? 0 : 128) + pin->skew[column] / bin->pi_step;
	const uint32_t field = clock ? 0x7f : 0xff;
	const uint32_t target = (old & ~(field << shift)) | (phase << shift);
	/* Extended PI mode toggles the matching pin only when its combined
	 * delay crosses a 64-step boundary. Odd channels use a half-cycle bias.
	 */
	const uint32_t origin = ((ref >> ref_shift) & 63) + bias;
	const bool crossed = (origin + ((old >> shift) & 63)) / 64 !=
			     (origin + (phase & 63)) / 64;
	if (clock && extended)
		write32(base + 0xa10, ctl | (1u << 31));
	write32(base + reg, target);
	if (extended)
		write32(base + companion, crossed ? wrap ^ toggle : wrap);
	bool ok = true;
	if (!clock || extended)
		ok = reset_sampling(global, IMC_PHY_ACTIVE);
	if (clock && extended) {
		write32(base + 0xa10, ctl);
		udelay(2000);
		ok &= read32(base + 0xa10) == ctl;
	}
	const uint32_t actual = read32(base + reg);
	if (!ok || actual == UINT32_MAX || ((actual ^ target) & (field << shift)) ||
	    (extended && ((read32(base + companion) ^ wrap) & toggle) !=
	     (crossed ? toggle : 0))) {
		printk(BIOS_ERR, "DDRIO CH%u PI %03x expected=%08x actual=%08x\n",
		       pin->channel, reg, target, actual);
		return false;
	}
	return true;
}

static bool routed_channels(unsigned int mask)
{
	const unsigned int routed = (1u << 1) | (1u << 3);
	return mask && !(mask & ~routed);
}

bool hswep_ddrio_set_phases(volatile void *imc,
	const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
	unsigned int mask, unsigned int mts, uint32_t capid4)
{
	const struct hswep_ddr4_bin *bin = hswep_ddr4_bin_for_rate(mts);
	volatile uint8_t *global = imc;
	if (!global || ((uintptr_t)global & 0xfff) || !ddrio || !bin || capid4 == UINT32_MAX ||
	    !routed_channels(mask))
		return false;
	const bool rdimm = ddrio[__builtin_ctz(mask)].rcd != NULL;
	if (read32(global) != HSWEP_IMC0_ID ||
	    read32(global + IMC_MCMTR) != training_mode(ddrio[__builtin_ctz(mask)].ecc) ||
	    read32(global + IMC_INIT_STATE) != IMC_PHY_ACTIVE ||
	    (read32(global + IMC_RCOMP_TIMER) & (RCOMP_BUSY | RCOMP_START | RCOMP_FIRST_DONE))
		!= RCOMP_FIRST_DONE)
		return false;

	/* AAX99018 FFE050AD saves D30:F3 94h at context +226a4h.
	 * FFE5A568 ignores bit 8 on family 0. */
	const unsigned int sku = (capid4 >> 6) & 3;
	const unsigned int column = sku < 2 ? 2 - sku : 0;
	const uint32_t mode = rdimm ? 0x11800 : 0x11b00;
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		if (!(mask & (1u << ch)))
			continue;
		if (!!ddrio[ch].rcd != rdimm || !ddrio_feedback_qualified(&ddrio[ch], ch))
			return false;
		volatile uint8_t *base = ddrio[ch].group[1];
		if (read32(base + 0x128) != mode)
			return false;
	}
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		if (!(mask & (1u << ch)))
			continue;
		volatile uint8_t *base = ddrio[ch].group[1];
		if (!imc_write_checked(base + 0x128, mode | 0x30))
			return false;
	}

	bool calibrated = true;
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2)
		if (mask & (1u << ch))
			calibrated &= ddrio_calibrate_phase(global, &ddrio[ch], ch, mts >= 2133);
	if (!calibrated)
		return false;

	static const struct {
		const struct phase_entry *pins;
		unsigned int count;
	} groups[] = {
		[PHASE_CONTROL] = { control_phases, ARRAY_SIZE(control_phases) },
		[PHASE_COMMAND] = { command_phases, ARRAY_SIZE(command_phases) },
		[PHASE_CLOCK] = { clock_phases, ARRAY_SIZE(clock_phases) },
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(groups); i++)
		for (unsigned int j = 0; j < groups[i].count; j++) {
			const struct phase_entry *p = &groups[i].pins[j];
			if (!(mask & (1u << p->channel)))
				continue;
			if (!program_pin(global, ddrio[p->channel].group[1], i, p, column, bin))
				return false;
		}
	printk(BIOS_INFO, "DDRIO PI CAPID4=%08x column=%u step=%u\n",
	       capid4, column, bin->pi_step);
	return true;
}

/* MR5 RTT_PARK is disabled for the offset scan, then restored on
 * each rank. iosav_mrs applies rank mirroring and RDIMM side B.
 */
static bool rx_set_mr5(const struct hswep_rcven_config *cfg, uint32_t mr5)
{
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		if (!(cfg->channel_mask & (1u << ch)))
			continue;
		struct hswep_ddrio_feedback_config d = cfg->channel[ch].ddrio;
		for (unsigned int r = 0; r < d.ranks; r++) {
			d.rank = r;
			volatile uint8_t *csr = cfg->channel[ch].csr;
			/* FFE2D7C3 updates the unmirrored shadow (FFE5D734)
			 * before issuing the corresponding rank command.
			 */
			if (!imc_write_checked(csr + 0x230, mr5 & 0x3fff) ||
			    !iosav_mrs(cfg->ras, csr, ch, &d, mr5))
				return false;
			udelay(1);
		}
	}
	return true;
}

bool hswep_ddrio_calibrate_rx(const struct hswep_rcven_config *cfg, uint32_t mr5,
			       unsigned int *channels)
{
	const uint32_t init = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N;
	unsigned int passed = 0;
	uint32_t mode[2], comp[2], iosav[2];
	volatile uint8_t *pair[2];
	if (!cfg || !channels || !routed_channels(cfg->channel_mask) || !cfg->global || !cfg->ras ||
	    ((uintptr_t)cfg->global & 0xfff) || ((uintptr_t)cfg->ras & 0xfff) ||
	    (mr5 & ~0x3fffu) != 0x500000 || !hswep_ddr4_bin_for_rate(cfg->mts) ||
	    read32(cfg->global) != HSWEP_IMC0_ID || read32(cfg->ras) != IMC_RAS_ID ||
	    !iosav_idle(cfg->ras))
		return false;
	volatile uint8_t *global = cfg->global;
	const struct hswep_ddrio_feedback_config *first =
		&cfg->channel[__builtin_ctz(cfg->channel_mask)].ddrio;
	if (read32(global + IMC_INIT_STATE) != init ||
	    read32(global + IMC_MCMTR) != training_mode(first->ecc) ||
	    (read32(global + IMC_RCOMP_TIMER) & (RCOMP_BUSY | RCOMP_START |
	     RCOMP_MDLL_BYPASS | RCOMP_FIRST_DONE)) != RCOMP_FIRST_DONE)
		return false;

	for (unsigned int i = 0; i < 2; i++) {
		if (!(cfg->channel_mask & (1u << (2 * i + 1))))
			continue;
		const unsigned int ch = 2 * i + 1;
		const struct hswep_ddrio_feedback_config *d = &cfg->channel[ch].ddrio;
		volatile uint8_t *csr = cfg->channel[ch].csr;
		if (!ddrio_feedback_qualified(d, ch) || (!d->rcd && d->ranks != first->ranks) ||
		    d->ecc != first->ecc || !!d->rcd != !!first->rcd ||
		    !csr || ((uintptr_t)csr & 0xfff) ||
		    read32(csr) != (i ? 0x2fb58086 : 0x2fb18086) ||
		    (read32(csr + IOSAV_CH_RANK) & IOSAV_CKE_MASK) !=
		    iosav_rank_bits((1u << d->ranks) - 1) || read32(csr + 0x230) != (mr5 & 0x3fff))
			return false;
		pair[i] = d->group[1];
		mode[i] = read32(pair[i] + 0x128);
		comp[i] = read32(pair[i] + 0x108);
		iosav[i] = read32(csr + IOSAV_CH_MODE);
		if (mode[i] != (d->rcd ? 0x11830 : 0x11b30) ||
		    comp[i] == UINT32_MAX || iosav[i] == UINT32_MAX)
			return false;
	}

	bool ok = true;
	for (unsigned int i = 0; i < 2; i++) {
		if (!(cfg->channel_mask & (1u << (2 * i + 1))))
			continue;
		ok &= imc_write_checked(pair[i] + 0x128, mode[i] | 4);
		ok &= imc_write_checked(pair[i] + 0x108, comp[i] & ~63u);
	}
	const bool entered = ok && run_rcomp(global, false);
	bool measured = entered && rx_set_mr5(cfg, mr5 & ~0x1c0u) &&
			ddrio_calibrate_offsets(cfg, &passed);

	/* Never enqueue another command while a failed IOSAV is busy. */
	bool restored = iosav_idle(cfg->ras);
	if (entered && restored)
		restored = rx_set_mr5(cfg, mr5);
	for (unsigned int i = 0; i < 2; i++) {
		if (!(cfg->channel_mask & (1u << (2 * i + 1))))
			continue;
		volatile uint8_t *csr = cfg->channel[2 * i + 1].csr;
		if (iosav_idle(cfg->ras))
			restored &= imc_write_checked(csr + IOSAV_CH_MODE, iosav[i]);
		restored &= imc_write_checked(pair[i] + 0x108, comp[i]);
		restored &= imc_write_checked(pair[i] + 0x128, mode[i]);
	}
	if (!entered || !restored || !run_rcomp(global, false))
		return false;
	const bool sampled = reset_sampling(global, init);
	const bool refresh = sampled &&
		imc_write_checked(global + IMC_INIT_STATE, init | IMC_REFRESH_ENABLE);
	if (!measured || !refresh) {
		printk(BIOS_ERR, "DDRIO RX scan=%u reset=%u refresh=%u INIT_STATE=%08x\n",
		       measured, sampled, refresh, read32(global + IMC_INIT_STATE));
		return false;
	}
	*channels = passed;
	return true;
}

/* Once JEDEC has completed, one populated slot per channel uses output 0. */
bool hswep_ddrio_select_clocks(const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
			       unsigned int mask)
{
	if (!ddrio || !routed_channels(mask))
		return false;
	for (unsigned int ch = 1; ch < HSWEP_CHANNELS; ch += 2) {
		if (!(mask & (1u << ch)))
			continue;
		if (!ddrio_feedback_qualified(&ddrio[ch], ch))
			return false;
		volatile uint8_t *base = ddrio[ch].group[1];
		uint32_t value = read32(base + 0xa00);
		if (value == UINT32_MAX || !imc_write_checked(base + 0xa00, (value & ~15u) | 1))
			return false;
	}
	return true;
}

bool hswep_ddrio_feedback(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, uint16_t feedback[HSWEP_MAX_LANES][2])
{
	uint16_t observed[HSWEP_MAX_LANES][2] = { 0 };
	if (!feedback || !ddrio_feedback_qualified(ddrio, ch))
		return false;
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		volatile uint8_t *base = ddrio_byte(ddrio, lane);
		for (unsigned int nibble = 0; nibble < 2; nibble++) {
			uint32_t raw = read32(base + 0x2a8 + nibble * 0x100);
			if (raw == UINT32_MAX)
				return false;
			observed[lane][nibble] = raw & 0x1ff;
		}
	}
	memcpy(feedback, observed, sizeof(observed));
	return true;
}

/* AAX99018 FFE15CEC mode 0 sets 0x2F0[6] and 0x2E8[25,2].
 * Mode 11 sets 0x2E8[25,3], then 0x2F0[6:5]; mode 25 clears
 * bit 3 again before the reference reads feedback (FFE52563..FFE525CB).
 * Apply those transitions with the receiver active during READ. The
 * precise interpretation of the resulting sample remains experimental.
 */
struct ddrio_capture_state {
	uint32_t saved[HSWEP_MAX_LANES][2];
};

#define DDRIO_CAPTURE_CTL0 0x2e8
#define DDRIO_CAPTURE_CTL1 0x2f0
#define DDRIO_CAPTURE_MASK0 0x0200000cu
#define DDRIO_CAPTURE_MASK1 0x60u

static bool ddrio_capture_save(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, struct ddrio_capture_state *state)
{
	if (!ddrio_feedback_qualified(ddrio, ch))
		return false;
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		volatile uint8_t *base = ddrio_byte(ddrio, lane);
		state->saved[lane][0] = read32(base + DDRIO_CAPTURE_CTL0);
		state->saved[lane][1] = read32(base + DDRIO_CAPTURE_CTL1);
		if (state->saved[lane][0] == UINT32_MAX || state->saved[lane][1] == UINT32_MAX)
			return false;
	}
	return true;
}

static bool ddrio_capture_mode(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, const struct ddrio_capture_state *state,
	uint32_t ctl0, uint32_t ctl1)
{
	bool ok = true;

	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		volatile uint8_t *base = ddrio_byte(ddrio, lane);
		uint32_t a = (state->saved[lane][0] & ~DDRIO_CAPTURE_MASK0) | ctl0;
		uint32_t b = (state->saved[lane][1] & ~DDRIO_CAPTURE_MASK1) | ctl1;
		/* The reference sets CTL0 first for mode 11, CTL1 first
		 * for modes 0 and 25.
		 */
		if (ctl0 & 8) {
			write32(base + DDRIO_CAPTURE_CTL0, a);
			write32(base + DDRIO_CAPTURE_CTL1, b);
		} else {
			write32(base + DDRIO_CAPTURE_CTL1, b);
			write32(base + DDRIO_CAPTURE_CTL0, a);
		}
	}
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		volatile uint8_t *base = ddrio_byte(ddrio, lane);
		uint32_t a = read32(base + DDRIO_CAPTURE_CTL0);
		uint32_t b = read32(base + DDRIO_CAPTURE_CTL1);
		if (a == UINT32_MAX || b == UINT32_MAX ||
		    (a & DDRIO_CAPTURE_MASK0) != ctl0 ||
		    (b & DDRIO_CAPTURE_MASK1) != ctl1) {
			printk(BIOS_ERR, "IMC CH%u lane%u capture ctl=%08x/%08x\n", ch, lane, a, b);
			ok = false;
		}
	}
	return ok;
}

static bool ddrio_capture_restore(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, const struct ddrio_capture_state *state)
{
	bool ok = true;

	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		volatile uint8_t *base = ddrio_byte(ddrio, lane);
		write32(base + DDRIO_CAPTURE_CTL0, state->saved[lane][0]);
		write32(base + DDRIO_CAPTURE_CTL1, state->saved[lane][1]);
	}
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		volatile uint8_t *base = ddrio_byte(ddrio, lane);
		if (read32(base + DDRIO_CAPTURE_CTL0) != state->saved[lane][0] ||
		    read32(base + DDRIO_CAPTURE_CTL1) != state->saved[lane][1])
			ok = false;
	}
	if (!ok)
		printk(BIOS_ERR, "IMC CH%u DDRIO capture restore failed\n", ch);
	return ok;
}

static bool ddrio_capture_sample(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, const struct ddrio_capture_state *state,
	uint16_t feedback[HSWEP_MAX_LANES][2])
{
	if (!ddrio_capture_mode(ddrio, ch, state, 0x02000008, 0x60))
		return false;
	udelay(1);
	return ddrio_capture_mode(ddrio, ch, state, 0x02000000, 0x60) &&
		hswep_ddrio_feedback(ddrio, ch, feedback);
}

static void report_feedback(unsigned int ch, unsigned int lanes, const char *phase,
	const uint16_t feedback[HSWEP_MAX_LANES][2])
{
	printk(BIOS_INFO, "IMC CH%u DDRIO %s:", ch, phase);
	for (unsigned int lane = 0; lane < lanes; lane++)
		printk(BIOS_INFO, " %03x/%03x", feedback[lane][0], feedback[lane][1]);
	printk(BIOS_INFO, "\n");
}

bool hswep_probe_mpr(const struct hswep_imc_config *config, volatile void *ras,
	volatile void *csr, const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, uint32_t normal_mr3)
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	uint16_t baseline[HSWEP_MAX_LANES][2], observed[2][HSWEP_MAX_LANES][2];
	uint16_t direct[2][HSWEP_MAX_LANES][2];
	struct ddrio_capture_state state;
	uint32_t words[2];
	if (!config || !config->global || !ras || !csr ||
	    ch >= HSWEP_CHANNELS || ((uintptr_t)config->global & 0xfff) ||
	    ((uintptr_t)ras & 0xfff) || ((uintptr_t)csr & 0xfff) ||
	    read32(config->global) != HSWEP_IMC0_ID || read32(ras) != IMC_RAS_ID ||
	    read32(csr) != ids[ch] || normal_mr3 != ddr4_get_mr3(
		DDR4_MR3_MPR_SERIAL, DDR4_MR3_CRC_DM_4, DDR4_MR3_FINE_GRAN_REF_NORMAL,
		DDR4_MR3_TEMP_SENSOR_DISABLE, DDR4_MR3_PDA_DISABLE, DDR4_MR3_GEARDOWN_1_2_RATE,
		DDR4_MR3_MPR_NORMAL, 0))
		return false;
	volatile uint8_t *global = config->global;
	volatile uint8_t *channel = csr;
	if (!ddrio || !ddrio_rank_valid(ddrio) ||
	    read32(global + IMC_MCMTR) != training_mode(ddrio->ecc) ||
	    read32(global + IMC_INIT_STATE) !=
		(IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE) ||
	    (read32(channel + IOSAV_CH_RANK) & IOSAV_CKE_MASK) !=
		iosav_rank_bits((1u << ddrio->ranks) - 1) ||
	    !iosav_idle(ras) || !ddrio_capture_save(ddrio, ch, &state))
		return false;

	bool baseline_ok = ddrio_capture_sample(ddrio, ch, &state, baseline);
	bool baseline_restored = ddrio_capture_restore(ddrio, ch, &state);
	if (!baseline_ok || !baseline_restored)
		return false;

	/* Reuse the JEDEC encoders and single-command transport. MPR mode
	 * selects page zero, whose predefined locations 0 and 3 differ.
	 * Use the reference-derived capture sequence for raw observations.
	 */
	const uint32_t mpr_mr3 = ddr4_get_mr3(DDR4_MR3_MPR_SERIAL,
		DDR4_MR3_CRC_DM_4, DDR4_MR3_FINE_GRAN_REF_NORMAL,
		DDR4_MR3_TEMP_SENSOR_DISABLE, DDR4_MR3_PDA_DISABLE,
		DDR4_MR3_GEARDOWN_1_2_RATE, DDR4_MR3_MPR_MPR, 0);
	const uint32_t mode = read32(channel + IOSAV_CH_MODE);
	if (mode == UINT32_MAX)
		return false;
	bool ok = iosav_mrs(ras, csr, ch, ddrio, mpr_mr3);
	if (ok) {
		udelay(1);
		for (unsigned int i = 0; i < 2; i++) {
			unsigned int location = i ? 3 : 0;
			/* Enable the reference's mode 0 before issuing READ, not
			 * after. Read feedback with that mode still active, then
			 * compare with the reference's 11 -> 25 sample sequence.
			 */
			bool measured = ddrio_capture_mode(ddrio, ch, &state, 0x02000004, 0x40);
			if (measured) {
				udelay(1);
				measured = hswep_encode_mpr_read(ddrio->rank, location, words) &&
					iosav_issue(ras, csr, ch, words, 0x10000000u | location, 15) &&
					hswep_ddrio_feedback(ddrio, ch, direct[i]) &&
					ddrio_capture_sample(ddrio, ch, &state, observed[i]);
			}
			bool phy_restored = ddrio_capture_restore(ddrio, ch, &state);
			if (!measured || !phy_restored) {
				ok = false;
				break;
			}
		}
	}
	/* Always attempt to leave MPR mode, but do not issue commands while
	 * the sequencer is still busy. No training success can be inferred.
	 */
	bool restored = iosav_idle(ras) && iosav_mrs(ras, csr, ch, ddrio, normal_mr3);
	if (restored) {
		udelay(1);
		write32(channel + IOSAV_CH_MODE, mode);
		restored = read32(channel + IOSAV_CH_MODE) == mode;
	}
	if (!ok || !restored)
		return false;
	const unsigned int lanes = ddrio_lanes(ddrio);
	const size_t size = lanes * sizeof(baseline[0]);
	report_feedback(ch, lanes, "before", baseline);
	report_feedback(ch, lanes, "MPR0 direct", direct[0]);
	report_feedback(ch, lanes, "MPR3 direct", direct[1]);
	report_feedback(ch, lanes, "MPR0 sampled", observed[0]);
	report_feedback(ch, lanes, "MPR3 sampled", observed[1]);
	bool direct_diff = memcmp(direct[0], direct[1], size) != 0;
	bool sample_diff = memcmp(observed[0], observed[1], size) != 0;
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		training_debug_mpr(ch, ddrio->rank, direct_diff, sample_diff);
	printk(BIOS_INFO, "IMC CH%u rank%u MPR0/3 differences direct=%u sampled=%u "
	       "(data unverified)\n", ch, ddrio->rank, direct_diff, sample_diff);
	return true;
}

/* Receive-enable measurement uses the two packed DQS counters in DATA_TRAIN_FB,
 * not the nibble-specific MPR feedback registers used by hswep_probe_mpr().
 * The phase sweep and counter threshold are independent of the MPR payload.
 */
#define RCVEN_COUNTER_MASK	0x1ffu
#define RCVEN_DELAY_MASK	0x1ffu
#define RCVEN_THRESHOLD		64u
#define RCVEN_PHASES		128u

/* Reuse the client's common range finder. Start just after a failing sample
 * so that a passing interval crossing phase zero is contiguous. A constant
 * high counter is not a phase-dependent observation.
 */
static bool circular_window(const uint32_t *pass, unsigned int phases,
			    uint16_t *start_phase, uint16_t *width)
{
	unsigned int first;
	for (first = 0; first < phases; first++)
		if (!(pass[first / 32] & (1u << (first % 32))))
			break;
	if (first == phases)
		return false;

	struct linear_train_data range;
	const unsigned int start = first + 1;
	for (unsigned int p = start; p < start + phases; p++) {
		unsigned int phase = p % phases;
		linear_record_pass(&range, pass[phase / 32] & (1u << (phase % 32)),
				   p, start, 1);
	}
	/* The common range has inclusive endpoints. The IMC counts samples. */
	unsigned int samples = range_width(range.largest) + 1;
	if (samples < 2)
		return false;
	*start_phase = range.largest.start % phases;
	*width = samples;
	return true;
}

bool hswep_rcven_window(const uint32_t pass[4], uint16_t *center, uint16_t *width)
{
	uint16_t start, samples;
	if (!pass || !center || !width ||
	    !circular_window(pass, RCVEN_PHASES, &start, &samples) || samples < 4)
		return false;
	*center = (start + samples / 2) % RCVEN_PHASES;
	*width = samples;
	return true;
}

static bool rcven_read_counters(const struct hswep_ddrio_feedback_config *ddrio,
			       uint16_t count[HSWEP_MAX_LANES][2])
{
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		uint32_t raw = read32(ddrio_byte(ddrio, lane) + 0x2a8);
		if (raw == UINT32_MAX)
			return false;
		count[lane][0] = raw & RCVEN_COUNTER_MASK;
		count[lane][1] = (raw >> 9) & RCVEN_COUNTER_MASK;
	}
	return true;
}

static volatile uint8_t *rcven_delay_reg(const struct hswep_ddrio_feedback_config *ddrio,
					 unsigned int lane, unsigned int nibble)
{
	return ddrio_byte(ddrio, lane) + 0x200 + 4 * ddrio->rank + nibble * 0x100;
}

static bool rcven_program_delays(const struct hswep_ddrio_feedback_config *ddrio,
				const uint32_t saved[HSWEP_MAX_LANES][2],
				const uint16_t delay[HSWEP_MAX_LANES][2])
{
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
		for (unsigned int n = 0; n < 2; n++)
			if (delay[lane][n] > RCVEN_DELAY_MASK)
				return false;

	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		for (unsigned int n = 0; n < 2; n++) {
			volatile uint8_t *reg = rcven_delay_reg(ddrio, lane, n);
			/* Extended phase mode: bit9 follows bit5 of the PI delay,
			 * including on wraparound and preamble adjustment.
			 */
			const uint32_t mask = RCVEN_DELAY_MASK | (1u << 9);
			uint32_t phase = delay[lane][n];
			uint32_t value = (saved[lane][n] & ~mask) | phase |
				((phase & 0x20) << 4);
			write32(reg, value);
			uint32_t actual = read32(reg);
			if (actual == UINT32_MAX || ((actual ^ value) & mask))
				return false;
		}
	}
	return true;
}

/* The workload is the receive-enable read sequence, rather than a stream
 * of software-issued single READ commands. Its raw register layout is
 * distinct from the IOSAV command FIFO. RAS offsets have per-channel strides.
 * Retain the rank and receiver settings only after successful alignment.
 */
bool iosav_save_registers(struct iosav_register *regs, size_t count)
{
	for (size_t i = 0; i < count; i++) {
		regs[i].saved = read32(regs[i].base + regs[i].offset);
		if (regs[i].saved == UINT32_MAX) {
			printk(BIOS_ERR, "IOSAV CSR inaccessible: %p+%03x\n",
			       regs[i].base, regs[i].offset);
			return false;
		}
	}
	return true;
}

bool iosav_apply_registers(struct iosav_register *regs, size_t count,
				  unsigned int ch)
{
	bool ok = true;
	for (size_t i = 0; i < count; i++) {
		uint32_t target = (regs[i].saved & ~regs[i].mask) | regs[i].value;
		write32(regs[i].base + regs[i].offset, target);
		uint32_t actual = read32(regs[i].base + regs[i].offset);
		if (actual == UINT32_MAX || ((actual ^ target) & regs[i].mask)) {
			printk(BIOS_ERR, "IMC CH%u IOSAV CSR %p+%03x %08x -> %08x\n",
			       ch, regs[i].base, regs[i].offset, target, actual);
			ok = false;
		}
	}
	return ok;
}

bool iosav_restore_registers(const struct iosav_register *regs, size_t count)
{
	bool ok = true;

	while (count) {
		const struct iosav_register *r = &regs[--count];
		write32(r->base + r->offset, r->saved);
		uint32_t actual = read32(r->base + r->offset);
		if (actual == UINT32_MAX || ((actual ^ r->saved) & r->mask))
			ok = false;
	}
	return ok;
}

struct rcven_activity {
	unsigned int global;
	unsigned int channel[HSWEP_CHANNELS];
};

static bool iosav_launch(volatile uint8_t *ras, unsigned int mask, struct rcven_activity *activity,
			 unsigned int polls)
{
	const uint32_t ready = mask << 16;
	uint32_t start = read32(ras + IOSAV_GLOBAL_STATUS);
	uint32_t before = read32(ras + IOSAV_CHANNEL_STATUS);
	if (start == UINT32_MAX || before == UINT32_MAX || (start & 5))
		return false;
	write32(ras + IOSAV_GLOBAL_STATUS, start | 5);
	uint32_t status = read32(ras + IOSAV_GLOBAL_STATUS);
	uint32_t done = read32(ras + IOSAV_CHANNEL_STATUS);
	if (status == UINT32_MAX || done == UINT32_MAX)
		return false;
	bool busy = status & 5;
	uint32_t pending = ready & ~done;
	/* A short hardware sequence may complete before the first read.
	 * Track observed activity separately from an idle acknowledgement.
	 */
	for (unsigned int i = 0; i < polls; i++) {
		udelay(1);
		status = read32(ras + IOSAV_GLOBAL_STATUS);
		done = read32(ras + IOSAV_CHANNEL_STATUS);
		if (status == UINT32_MAX || done == UINT32_MAX)
			break;
		busy |= (status & 5) != 0;
		pending |= ready & ~done;
		if (!(status & 5) && (done & ready) == ready) {
			if (activity) {
				activity->global += busy;
				for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
					activity->channel[ch] += (pending >> (16 + ch)) & 1;
			}
			return true;
		}
	}
	printk(BIOS_ERR, "IOSAV timeout: channels=%x global=%08x ready=%08x\n",
	       mask, status, done);
	return false;
}

bool hswep_iosav_launch(volatile uint8_t *ras, unsigned int ch)
{
	return ch < HSWEP_CHANNELS && iosav_launch(ras, 1u << ch, NULL, 1000);
}

static bool iosav_sample(volatile uint8_t *global, volatile uint8_t *ras, unsigned int mask,
			  uint32_t init, struct rcven_activity *activity)
{
	if (!iosav_idle(ras) || read32(global + IMC_INIT_STATE) != init ||
	    !reset_sampling(global, init))
		return false;

	return iosav_launch(ras, mask, activity, 1000);
}

static bool rcven_run(volatile uint8_t *global, volatile uint8_t *ras, unsigned int mask,
		       struct rcven_activity *activity)
{
	return iosav_sample(global, ras, mask, IMC_PHY_ACTIVE | IMC_DIMM_RESET_N, activity);
}

/* Cancel only an active workload. Never issue MRS, restore PHY or enable
 * refresh while IOSAV may still own the channels.
 */
bool rcven_quiesce(volatile uint8_t *ras)
{
	uint32_t status = read32(ras + IOSAV_GLOBAL_STATUS);
	if (status == UINT32_MAX)
		return false;
	if (!(status & 5))
		return true;
	write32(ras + IOSAV_GLOBAL_STATUS, status | 2);
	for (unsigned int i = 0; i < 1000; i++) {
		udelay(1);
		if (iosav_idle(ras))
			return true;
	}
	return false;
}

#define RCVEN_MAX_RANKS 2

#if CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT)
#define RCVEN_REPORT(owner, field, value) ((owner)->diag.field = (value))
#else
#define RCVEN_REPORT(owner, field, value) do { } while (0)
#endif

struct rcven_report {
#if CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT)
	struct {
		const char *reason;
		uint32_t windows;
		uint8_t attempts;
		bool first_valid;
		unsigned int first_zero, first_below;
		uint8_t rt, io, rt_attempt, io_attempt;
	} diag;
#endif
	uint16_t center[HSWEP_MAX_LANES][2];
	uint16_t peak[HSWEP_MAX_LANES][2];
	uint16_t width[HSWEP_MAX_LANES][2];
	unsigned int low, below_threshold;
};

struct rcven_channel {
	volatile uint8_t *csr;
	volatile uint8_t *aux;
	struct hswep_ddrio_feedback_config ddrio;
	struct ddrio_capture_state capture;
	struct iosav_register setup[26];
	uint32_t mode;
	uint32_t saved[RCVEN_MAX_RANKS][HSWEP_MAX_LANES][2];
	uint32_t rt, io, comp;
	uint8_t mpr_mask;
	uint8_t aligned;
	bool mr4;
	uint32_t pass[HSWEP_MAX_LANES][2][4];
	uint16_t delay[HSWEP_MAX_LANES][2];
	struct rcven_report report[RCVEN_MAX_RANKS];
};

struct rcven_training {
	const struct hswep_ddr4_bin *bin;
#if CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT)
	struct {
		const char *stage;
		int8_t ch, rank;
	} diag;
#endif
	volatile uint8_t *global;
	volatile uint8_t *ras;
	unsigned int mask;
	unsigned int ranks;
	uint32_t controls[HSWEP_CHANNELS];
	struct rcven_activity activity[RCVEN_MAX_RANKS];
	struct rcven_channel channel[HSWEP_CHANNELS];
};

enum iosav_workload {
	IOSAV_PREAMBLE, IOSAV_MPR, IOSAV_WR_READ, IOSAV_WR_READ_EXT, IOSAV_TX_EYE,
};
enum {
	IOSAV_FIRST_SEQUENCE = 4, IOSAV_SECOND_SEQUENCE,
	IOSAV_START_ADDRESS, IOSAV_START_ROW, IOSAV_END_ADDRESS, IOSAV_END_ROW,
	IOSAV_COMPARE_MASK = 14,
};

/* B7:02 (FFE30019). Mode 7 adds a third subsequence, saved separately
 * by tx_run(). Keep the mode 0 pair for the final inverted comparison. */
static void iosav_write_read_setup(struct rcven_channel *c, bool extended)
{
	c->setup[IOSAV_FIRST_SEQUENCE].value = extended ? 0x84 : 0x04100084;
	c->setup[IOSAV_SECOND_SEQUENCE].value = extended ? 0x02100084 : 0x04000084;
	c->setup[IOSAV_END_ADDRESS].value = extended ? 0x040000f8 : 0x070000f8;
	c->setup[IOSAV_COMPARE_MASK].value = extended ? 0xf0ff0001 : 0xffff0001;
}

static bool rcven_snapshot(struct rcven_training *t, unsigned int ch,
			   const struct hswep_rcven_config *config, enum iosav_workload workload)
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	struct rcven_channel *c = &t->channel[ch];
	volatile uint8_t *ras = t->ras, *channel = config->channel[ch].csr;
	volatile uint8_t *rank = config->channel[ch].aux;
	struct hswep_ddrio_feedback_config *ddrio = &c->ddrio;

	c->csr = channel;
	c->aux = rank;
	*ddrio = config->channel[ch].ddrio;
	ddrio->rank = 0;
	if (!channel || !rank || ((uintptr_t)channel & 0xfff) || ((uintptr_t)rank & 0xfff) ||
	    read32(channel) != ids[ch] || read32(rank) != ids[ch] + 0x20000 ||
	    !ddrio_capture_save(ddrio, ch, &c->capture))
		return false;
	/* FFE15CEC uses the original lane control, not the offset
	 * calibration load strobe left in bit 20 of the live register.
	 */
	for (unsigned int l = 0; l < ddrio_lanes(ddrio); l++)
		c->capture.saved[l][0] &= ~(1u << 20);
	const unsigned int ranks = ddrio->ranks;
	if (read32(t->global + IMC_MCMTR) != training_mode(ddrio->ecc) ||
	    (read32(channel + IOSAV_CH_RANK) & IOSAV_CKE_MASK) !=
	    iosav_rank_bits((1u << ranks) - 1))
		return false;
	if (ranks > t->ranks)
		t->ranks = ranks;
	c->mode = read32(channel + IOSAV_CH_MODE);
	c->rt = read32(rank + RCVEN_RANK_RT);
	c->io = read32(rank + RCVEN_RANK_IO);
	c->comp = read32(rank + RCVEN_IO_COMP);
	if (c->mode == UINT32_MAX || c->rt == UINT32_MAX || c->io == UINT32_MAX ||
	    c->comp == UINT32_MAX)
		return false;

	/* FFE30019. Preamble uses eight reads, MPR two reads. B7:02
	 * writes and compares four lines in mode 0 or mode 7. */
	bool extended = workload == IOSAV_WR_READ_EXT;
	bool eye = workload == IOSAV_TX_EYE;
	bool tx = extended || workload == IOSAV_WR_READ;
	/* B7:04 (FFE50003) programs a 100-command sequence with one
	 * alternating pattern line and a wider bank range than B7:02. */
	bool read_mpr = workload != IOSAV_PREAMBLE;
	const uint32_t sequence = eye ? 0x040000e4 : read_mpr ? 0x04000082 : 0x04000488;
	uint32_t end = eye ? 0x0f0000f8 : read_mpr ? 0x1ff8 : 0x04001ff8;
	const uint32_t seeds[] = {
		read_mpr ? 0xaaaaaa : 0xa10ca1,
		read_mpr ? 0xcccccc : 0xad0a1e,
		read_mpr ? 0xf0f0f0 : 0xef0d08,
	};
	struct iosav_register setup[] = {
		/* One rank per sweep, monolithic DDR4 (no stacked die select). */
		{ ras, 0x2ac + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x450 + 4 * ch, 0, UINT32_MAX },
		{ channel, 0x204, tx || eye ? 0 : 4, tx || eye ? 0 : 7 },
		{ channel, 0x540, tx || eye ? 0 : 0x80000000, tx || eye ? 0 : 0x80000000 },
		[IOSAV_FIRST_SEQUENCE] = { ras, 0x310 + 0x50 * ch,
			sequence | (1u << 20), UINT32_MAX },
		[IOSAV_SECOND_SEQUENCE] = { ras, 0x318 + 0x50 * ch,
			sequence, UINT32_MAX },
		[IOSAV_START_ADDRESS] = { ras, 0x23c + 4 * ch, 0, UINT32_MAX },
		[IOSAV_START_ROW] = { ras, 0x468 + 4 * ch, tx ? 0xffff : 0, UINT32_MAX },
		[IOSAV_END_ADDRESS] = { ras, 0x24c + 4 * ch, end, UINT32_MAX },
		{ ras, 0x478 + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x26c + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x27c + 8 * ch, workload == IOSAV_MPR ? 0x2000 : 0x2001, UINT32_MAX },
		{ ras, 0x280 + 8 * ch, workload == IOSAV_MPR ? 0 : 4, UINT32_MAX },
		{ channel, 0x4a0, tx ? 0x30000 : read_mpr ? 0 : 0x00090004, UINT32_MAX },
		[IOSAV_COMPARE_MASK] = { channel, 0x548, 0xffff0001, UINT32_MAX },
		{ channel, 0x54c, 0, UINT32_MAX },
		{ channel, 0x550, 0, UINT32_MAX },
		/* Mask the check byte only when the channel has no ECC lane. */
		{ channel, 0x554, ddrio_lanes(ddrio) == HSWEP_DATA_BYTES ? 0xff : 0, UINT32_MAX },
		{ rank, 0x534, read_mpr ? 0x8049 : 0x8092, UINT32_MAX },
		{ rank, 0x524, 0, UINT32_MAX },
		/* The seed words are 24-bit values on this stepping. */
		{ rank, 0x50c, seeds[0], 0x00ffffff },
		{ rank, 0x510, seeds[1], 0x00ffffff },
		{ rank, 0x514, seeds[2], 0x00ffffff },
		{ rank, 0x518, seeds[0], 0x00ffffff },
		{ rank, 0x51c, seeds[1], 0x00ffffff },
		{ rank, 0x520, seeds[2], 0x00ffffff },
	};
	_Static_assert(sizeof(setup) == sizeof(c->setup), "RCVEN register count");
	memcpy(c->setup, setup, sizeof(setup));
	if (tx)
		iosav_write_read_setup(c, extended);
	if (!iosav_save_registers(c->setup, ARRAY_SIZE(c->setup)))
		return false;
	for (unsigned int r = 0; r < ranks; r++) {
		ddrio->rank = r;
		for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
			for (unsigned int n = 0; n < 2; n++) {
				uint32_t value = read32(rcven_delay_reg(ddrio, lane, n));
				if (value == UINT32_MAX)
					return false;
				c->saved[r][lane][n] = value;
			}
	}
	return true;
}

static bool rcven_enter_mpr(struct rcven_training *t, unsigned int ch, unsigned int r,
			    uint32_t mr3, uint8_t side_b_pattern)
{
	struct rcven_channel *c = &t->channel[ch];
	struct hswep_ddrio_feedback_config *d = &c->ddrio;

	d->rank = r;
	/* An uncertain command may have reached the DIMM. */
	c->mpr_mask |= 1u << r;
	if (!iosav_side(t->ras, c->csr, ch, d, mr3 | 4, false, false))
		return false;
	udelay(1);
	if (!iosav_side(t->ras, c->csr, ch, d, 0xa5, false, true))
		return false;
	udelay(1);
	if (!d->rcd)
		return true;

	/* Program each registered side in isolation, then read both together. */
	if (!iosav_side(t->ras, c->csr, ch, d, mr3, false, false))
		return false;
	udelay(1);
	if (!iosav_side(t->ras, c->csr, ch, d, mr3 | 4, true, false))
		return false;
	udelay(1);
	if (!iosav_side(t->ras, c->csr, ch, d, side_b_pattern, true, true))
		return false;
	udelay(1);
	if (!iosav_side(t->ras, c->csr, ch, d, mr3 | 4, false, false))
		return false;
	udelay(1);
	return true;
}

static bool rcven_seed(struct rcven_channel *c, unsigned int ch, unsigned int ranks,
		       const struct hswep_ddr4_bin *bin)
{
	/* Single HA adds a tick on the far pair and extended PI adds two. */
	uint32_t rt = c->rt, io = c->io;
	for (unsigned int r = 0; r < ranks; r++) {
		rt = (rt & ~(0xffu << (8 * r))) | ((uint32_t)bin->rcven_rt << (8 * r));
		io = (io & ~(0xfu << (4 * r))) | ((uint32_t)bin->rcven_io << (4 * r));
	}
	uint32_t comp = (c->comp & ~0xffu) | (0xe + 2 + (ch >= 2));
	return imc_write_checked(c->aux + RCVEN_RANK_RT, rt) &&
	       imc_write_checked(c->aux + RCVEN_RANK_IO, io) &&
	       imc_write_checked(c->aux + RCVEN_IO_COMP, comp);
}

static bool rcven_prepare_rank(struct rcven_training *t, unsigned int r,
			       uint32_t mr4, uint32_t ubox_b0)
{
	const unsigned int entry_regs = 4;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(t->mask & (1u << ch)))
			continue;
		struct rcven_channel *c = &t->channel[ch];
		c->ddrio.rank = r;
		c->setup[0].value = r;
		if (!iosav_apply_registers(c->setup, entry_regs, ch))
			return false;
		c->mr4 = true;
		if (!iosav_mrs(t->ras, c->csr, ch, &c->ddrio, mr4 | (1u << 10)))
			return false;
		udelay(1);
		/* Family 0 samples D16:F5 +0xb0[2:0] before entering mode 0.
		 * The mode write below uses the original lane value.
		 */
		if (ubox_b0 == UINT32_MAX || !(ubox_b0 & 7))
			for (unsigned int lane = 0; lane < ddrio_lanes(&c->ddrio); lane++)
				write32(ddrio_byte(&c->ddrio, lane) + DDRIO_CAPTURE_CTL0,
					c->capture.saved[lane][0] | (1u << 31));
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		volatile uint8_t *ctl = t->ras + IOSAV_CONTROL(ch);
		if (!(t->mask & (1u << ch))) {
			if (!imc_write_checked(ctl, 0))
				return false;
			continue;
		}
		struct rcven_channel *c = &t->channel[ch];
		memset(c->pass, 0, sizeof(c->pass));
		if (!ddrio_capture_mode(&c->ddrio, ch, &c->capture, 0x02000004, 0x40))
			return false;
		/* Stepping 2, read mode 2, repeat 7. Bit 2 is a strobe. */
		write32(ctl, 0x01089d80);
		write32(ctl, 0x01089d84);
		if ((read32(ctl) & ~4u) != 0x01089d80 ||
		    !iosav_apply_registers(c->setup + entry_regs,
					   ARRAY_SIZE(c->setup) - entry_regs, ch))
			return false;
	}
	return true;
}

static void rcven_capture(const struct rcven_training *t, struct hswep_trace_plan *trace,
			  enum hswep_trace_stage stage)
{
	if (!CONFIG(HASWELL_EP_DIAGNOSTICS) || !trace || !trace->count)
		return;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(t->mask & (1u << ch)))
			continue;
		const struct rcven_channel *c = &t->channel[ch];
		const struct hswep_training_windows w = {
			.global = t->global, .ras = t->ras, .channel = c->csr, .aux = c->aux,
			.group = { c->ddrio.group[0], c->ddrio.group[1] },
		};
		hswep_trace_capture(trace, stage, &w, ch);
	}
}

static bool rcven_sweep(struct rcven_training *t, unsigned int r,
			struct hswep_trace_plan *trace)
{
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		struct rcven_channel *c = &t->channel[ch];
		if (CONFIG(HASWELL_EP_DIAGNOSTICS) && (t->mask & (1u << ch)))
			training_debug_apply(DBG_RCVEN, ch, &c->ddrio, c->csr, c->aux);
	}
	rcven_capture(t, trace, HSWEP_TRACE_RCVEN_BEFORE);
	for (unsigned int p = 0; p < RCVEN_PHASES; p++) {
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(t->mask & (1u << ch)))
				continue;
			struct rcven_channel *c = &t->channel[ch];
			for (unsigned int lane = 0; lane < ddrio_lanes(&c->ddrio); lane++)
				for (unsigned int n = 0; n < 2; n++)
					c->delay[lane][n] = p;
			if (!rcven_program_delays(&c->ddrio, c->saved[r], c->delay))
				return false;
		}
		if (!rcven_run(t->global, t->ras, t->mask, &t->activity[r]))
			return false;
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(t->mask & (1u << ch)))
				continue;
			struct rcven_channel *c = &t->channel[ch];
			uint16_t count[HSWEP_MAX_LANES][2];
			if (!rcven_read_counters(&c->ddrio, count))
				return false;
			if (CONFIG(HASWELL_EP_DIAGNOSTICS))
				training_debug_read(ch, r, c->csr, count, ddrio_lanes(&c->ddrio), p);
			for (unsigned int lane = 0; lane < ddrio_lanes(&c->ddrio); lane++)
				for (unsigned int n = 0; n < 2; n++) {
					uint16_t *peak = &c->report[r].peak[lane][n];
					*peak = MAX(*peak, count[lane][n]);
					if (count[lane][n] >= RCVEN_THRESHOLD)
						c->pass[lane][n][p / 32] |= 1u << (p % 32);
				}
		}
		if (!p)
			rcven_capture(t, trace, HSWEP_TRACE_RCVEN_FIRST);
	}
	rcven_capture(t, trace, HSWEP_TRACE_RCVEN_AFTER);
	return true;
}

static bool rcven_centers(struct rcven_channel *c, unsigned int r)
{
	struct rcven_report *report = &c->report[r];
	bool valid = true;

	for (unsigned int lane = 0; lane < ddrio_lanes(&c->ddrio); lane++)
		for (unsigned int n = 0; n < 2; n++)
			if (!hswep_rcven_window(c->pass[lane][n], &report->center[lane][n],
						&report->width[lane][n])) {
				valid = false;
			} else {
				RCVEN_REPORT(report, windows, report->diag.windows |
					(1u << (2 * lane + n)));
			}
	memcpy(c->delay, report->center, sizeof(c->delay));
	return valid;
}

enum preamble_status { STEP_ERROR, STEP_MISSED, STEP_ALIGNED, STEP_PENDING };

static inline enum preamble_status rcven_step_done(struct rcven_report *p,
	enum preamble_status status, const char *reason)
{
	RCVEN_REPORT(p, reason, reason);
	return status;
}

static enum preamble_status rcven_step(struct rcven_channel *c, unsigned int r, bool first)
{
	struct rcven_report *p = &c->report[r];
	uint16_t count[HSWEP_MAX_LANES][2];
	const unsigned int lanes = ddrio_lanes(&c->ddrio);
	unsigned int low = 0, below_threshold = 0;

	if (!rcven_read_counters(&c->ddrio, count))
		return rcven_step_done(p, STEP_ERROR, "preamble-counter-error");
	for (unsigned int lane = 0; lane < lanes; lane++)
		for (unsigned int n = 0; n < 2; n++) {
			if (count[lane][n] < RCVEN_THRESHOLD)
				below_threshold |= 1u << (2 * lane + n);
			if (!count[lane][n])
				low |= 1u << (2 * lane + n);
		}

	p->low = low;
	p->below_threshold = below_threshold;
	if (first) {
		RCVEN_REPORT(p, first_valid, true);
		RCVEN_REPORT(p, first_zero, low);
		RCVEN_REPORT(p, first_below, below_threshold);
		if (below_threshold)
			return rcven_step_done(p, STEP_MISSED, "first-sample-below");
	}

	if (low == (1u << (2 * lanes)) - 1) {
		/* The rank limit applies to the earliest coarse delay after the
		 * quarter-period offset. Later lanes may cross the next period.
		 */
		unsigned int earliest = RCVEN_DELAY_MASK;
		for (unsigned int lane = 0; lane < lanes; lane++)
			for (unsigned int n = 0; n < 2; n++) {
				c->delay[lane][n] += 32;
				if (c->delay[lane][n] > RCVEN_DELAY_MASK)
					return rcven_step_done(p, STEP_MISSED,
							       "quarter-period-delay-limit");
				earliest = MIN(earliest, c->delay[lane][n]);
			}
		if ((earliest >> 6) > 2)
			return rcven_step_done(p, STEP_MISSED, "earliest-coarse-limit");
		if (!rcven_program_delays(&c->ddrio, c->saved[r], c->delay))
			return rcven_step_done(p, STEP_ERROR, "final-delay-write-error");
		return rcven_step_done(p, STEP_ALIGNED, "aligned");
	}

	/* No zero counters: move RT earlier. With a partial preamble, move
	 * IO and compensate the lanes that have already reached zero.
	 */
	volatile uint8_t *reg = c->aux + (low ? RCVEN_RANK_IO : RCVEN_RANK_RT);
	uint32_t value = read32(reg);
	if (value == UINT32_MAX)
		return rcven_step_done(p, STEP_ERROR, low ? "io-read-error" : "rt-read-error");
	if (!low) {
		unsigned int rt = (value >> (8 * r)) & 0xff;
		RCVEN_REPORT(p, rt, rt);
		RCVEN_REPORT(p, rt_attempt, p->diag.attempts);
		if (rt < 2)
			return rcven_step_done(p, STEP_MISSED, "rt-minimum");
		value -= 2u << (8 * r);
	} else {
		unsigned int io = (value >> (4 * r)) & 0xf;
		RCVEN_REPORT(p, io, io);
		RCVEN_REPORT(p, io_attempt, p->diag.attempts);
		if (io > 13)
			return rcven_step_done(p, STEP_MISSED, "io-maximum");
		value += 2u << (4 * r);
		for (unsigned int lane = 0; lane < lanes; lane++)
			for (unsigned int n = 0; n < 2; n++)
				if (low & (1u << (2 * lane + n))) {
					c->delay[lane][n] += RCVEN_PHASES;
					if (c->delay[lane][n] > RCVEN_DELAY_MASK)
						return rcven_step_done(p, STEP_MISSED,
								       "partial-delay-limit");
				}
	}
	if (!imc_write_checked(reg, value) ||
	    (low && !rcven_program_delays(&c->ddrio, c->saved[r], c->delay)))
		return rcven_step_done(p, STEP_ERROR, "adjust-write-error");
	return STEP_PENDING;
}

static bool rcven_align(struct rcven_training *t, unsigned int r)
{
	unsigned int active = t->mask;

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(active & (1u << ch)))
			continue;
		struct rcven_channel *c = &t->channel[ch];
		if (!rcven_centers(c, r)) {
			RCVEN_REPORT(&c->report[r], reason, "no-window");
			active &= ~(1u << ch);
			if (!imc_write_checked(t->ras + IOSAV_CONTROL(ch), 0)) {
				RCVEN_REPORT(&c->report[r], reason, "no-window-retire-error");
				return false;
			}
		} else {
			RCVEN_REPORT(&c->report[r], reason, "windows-selected");
			if (!rcven_program_delays(&c->ddrio, c->saved[r], c->delay)) {
				RCVEN_REPORT(&c->report[r], reason, "center-write-error");
				return false;
			}
		}
	}

	/* Retire each channel independently. No later global start may run a
	 * completed channel or wait on a route with no measured window.
	 */
	for (unsigned int attempt = 0; active && attempt < 48; attempt++) {
		if (!rcven_run(t->global, t->ras, active, NULL)) {
#if CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT)
			for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
				if (active & (1u << ch))
					RCVEN_REPORT(&t->channel[ch].report[r], reason,
						     "preamble-run-error");
#endif
			return false;
		}
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(active & (1u << ch)))
				continue;
			struct rcven_channel *c = &t->channel[ch];
			RCVEN_REPORT(&c->report[r], attempts, attempt + 1);
			enum preamble_status step = rcven_step(c, r, attempt == 0);
			if (step == STEP_ERROR)
				return false;
			if (CONFIG(HASWELL_EP_DIAGNOSTICS))
				training_debug_preamble(ch, r, attempt, c->report[r].low,
					c->report[r].below_threshold, step == STEP_ALIGNED);
			if (step == STEP_PENDING)
				continue;
			if (step == STEP_ALIGNED)
				c->aligned |= 1u << r;
			active &= ~(1u << ch);
			if (!imc_write_checked(t->ras + IOSAV_CONTROL(ch), 0))
				return false;
		}
	}
#if CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT)
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		if (active & (1u << ch))
			RCVEN_REPORT(&t->channel[ch].report[r], reason, "preamble-exhausted");
#endif
	return true;
}

static bool rcven_restore_rank(struct rcven_channel *c, unsigned int r)
{
	bool ok = true;

	c->ddrio.rank = r;
	for (unsigned int lane = 0; lane < ddrio_lanes(&c->ddrio); lane++)
		for (unsigned int n = 0; n < 2; n++)
			if (!imc_write_checked(rcven_delay_reg(&c->ddrio, lane, n),
					 c->saved[r][lane][n]))
				ok = false;

	uint32_t rt_mask = 0xffu << (8 * r), io_mask = 0xfu << (4 * r);
	uint32_t rt = read32(c->aux + RCVEN_RANK_RT);
	uint32_t io = read32(c->aux + RCVEN_RANK_IO);
	if (rt == UINT32_MAX || io == UINT32_MAX)
		return false;
	rt = (rt & ~rt_mask) | (c->rt & rt_mask);
	io = (io & ~io_mask) | (c->io & io_mask);
	if (!imc_write_checked(c->aux + RCVEN_RANK_RT, rt))
		ok = false;
	if (!imc_write_checked(c->aux + RCVEN_RANK_IO, io))
		ok = false;
	return ok;
}

static bool rcven_leave_rank(struct rcven_training *t, uint32_t mr4)
{
	bool ok = true;

	if (!rcven_quiesce(t->ras))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!imc_write_checked(t->ras + IOSAV_CONTROL(ch), t->controls[ch]))
			ok = false;
		if (!(t->mask & (1u << ch)))
			continue;
		struct rcven_channel *c = &t->channel[ch];
		if (!iosav_restore_registers(c->setup, ARRAY_SIZE(c->setup)))
			ok = false;
		if (!ddrio_capture_restore(&c->ddrio, ch, &c->capture))
			ok = false;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		struct rcven_channel *c = &t->channel[ch];
		if (!c->mr4)
			continue;
		if (!iosav_mrs(t->ras, c->csr, ch, &c->ddrio, mr4)) {
			ok = false;
			if (!rcven_quiesce(t->ras))
				return false;
		}
		udelay(1);
		c->mr4 = false;
	}
	return ok;
}

static bool rcven_leave_mpr(struct rcven_training *t, uint32_t mr3)
{
	bool ok = true;

	if (!rcven_quiesce(t->ras))
		return false;
	for (unsigned int r = 0; r < t->ranks; r++)
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			struct rcven_channel *c = &t->channel[ch];
			if (!(c->mpr_mask & (1u << r)))
				continue;
			c->ddrio.rank = r;
			if (!iosav_mrs(t->ras, c->csr, ch, &c->ddrio, mr3)) {
				ok = false;
				if (!rcven_quiesce(t->ras))
					return false;
			}
			udelay(1);
		}
	return ok;
}

/* One bit per beat of IOSAV compare data. FFE3EE20 expands the least
 * significant bit first to eight bytes, FFE6A262 writes one beat per
 * selector. This is the IOSAV pattern port, independent of the MRS FIFO.
 */
static bool load_iosav_words(volatile uint8_t *aux, uint32_t expected, unsigned int lines,
			     uint32_t high, uint32_t low)
{
	uint32_t selector = read32(aux + 0x530);
	if (selector == UINT32_MAX)
		return false;
	for (unsigned int i = 0; i < 8 * lines; i++) {
		uint32_t word = (expected & (1u << (i % 32))) ? high : low;
		write32(aux + 0x530, (selector & ~0x1ffu) | ((i % 8) << 6) | (i / 8));
		write32(aux + 0x550, word);
		write32(aux + 0x554, word);
	}
	return imc_write_checked(aux + 0x530, selector);
}

/* Full-rank sweeps need a much longer deadline than training bursts.
 * A stale ready bit is insufficient for a rank-sized workload. */
bool hswep_iosav_run_rank(volatile uint8_t *ras, unsigned int ch)
{
	struct rcven_activity activity = { 0 };

	return ch < HSWEP_CHANNELS && iosav_launch(ras, 1u << ch, &activity, 5000000) &&
	       activity.global && activity.channel[ch];
}

bool hswep_iosav_constant(volatile uint8_t *aux, uint32_t value)
{
	return load_iosav_words(aux, 0, 8, value, value);
}

static bool load_iosav_pattern(volatile uint8_t *aux, uint32_t expected, unsigned int lines)
{
	return load_iosav_words(aux, expected, lines, UINT32_MAX, 0);
}

/* Parameter 1 in FFE17F84 moves both DQS edges together. Preserve
 * the independently trained receive-enable delay and coarse fields.
 */
static bool mpr_delay(struct rcven_channel *c, unsigned int r, const uint8_t *phases)
{
	bool ok = true;
	for (unsigned int lane = 0; lane < ddrio_lanes(&c->ddrio); lane++)
		for (unsigned int n = 0; n < 2; n++) {
			uint32_t word = c->saved[r][lane][n];
			if (phases) {
				uint32_t step = phases[2 * lane + n];
				word = (word & 0xff0003ff) | (step << 10) | (step << 17);
			}
			ok &= imc_write_checked(rcven_delay_reg(&c->ddrio, lane, n), word);
		}
	return ok;
}

static bool mpr_compare(struct rcven_training *t, struct rcven_channel *c,
			unsigned int rank, const uint8_t *phases, uint32_t *errors)
{
	if (!mpr_delay(c, rank, phases))
		return false;
	(void)read32(c->csr + 0x548);
	if (!rcven_run(t->global, t->ras, t->mask, NULL))
		return false;
	uint32_t status = read32(c->csr + 0x56c);
	if (status == UINT32_MAX ||
	    !reset_sampling(t->global, IMC_PHY_ACTIVE | IMC_DIMM_RESET_N))
		return false;
	*errors = status & ((1u << (2 * ddrio_lanes(&c->ddrio))) - 1);
	return true;
}

/* FFE56849 uses the lower midpoint of the inclusive circular interval.
 * CSR 56c interleaves the two nibbles of each physical byte. */
static bool mpr_centers(const struct mpr_measurement *scan, unsigned int bits,
			int offset, struct hswep_mpr_result *result)
{
	for (unsigned int bit = 0; bit < bits; bit++) {
		uint32_t pass[(HSWEP_MPR_STEPS + 31) / 32] = { 0 };
		for (unsigned int p = 0; p < HSWEP_MPR_STEPS; p++)
			if (!(scan->errors[p] & (1u << bit)))
				pass[p / 32] |= 1u << (p % 32);
		uint16_t start, width;
		if (!circular_window(pass, HSWEP_MPR_STEPS, &start, &width))
			continue;
		/* Keep the board correction inside this nibble's measured eye,
		 * even when the passing interval straddles the phase wrap. */
		const int sample = (width - 1) / 2 + offset;
		if (sample < 0 || sample >= width)
			continue;
		/* No qualified window leaves min_width at zero. */
		if (!result->valid || width < result->min_width)
			result->min_width = width;
		result->valid |= 1u << bit;
		result->center[bit] = (start + sample) % HSWEP_MPR_STEPS;
	}
	return result->valid == (1u << bits) - 1;
}

static bool iosav_arm_rank(struct rcven_training *t, unsigned int ch, unsigned int rank,
			   uint32_t control)
{
	struct rcven_channel *c = &t->channel[ch];
	/* AAX99018 FFE30AFF selects the rank before FFE30019 strobes
	 * channel control. Do not arm with the previous rank's map.
	 * A one-entry map ends at index zero in RAS 478[26:24].
	 */
	const unsigned int rank_regs = 2;
	c->setup[0].value = rank;
	if (!iosav_apply_registers(c->setup, rank_regs, ch))
		return false;
	struct iosav_register *end = &c->setup[IOSAV_END_ROW];
	if (!imc_write_checked(end->base + end->offset, end->saved & ~(7u << 24)))
		return false;
	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++) {
		volatile uint8_t *ctl = t->ras + IOSAV_CONTROL(i);
		if (i != ch) {
			if (!imc_write_checked(ctl, 0))
				return false;
			continue;
		}
		/* The launch strobe in bit 2 self-clears. */
		write32(ctl, control);
		write32(ctl, control | 4);
		if ((read32(ctl) & ~4u) != control)
			return false;
	}
	return iosav_apply_registers(c->setup + rank_regs, ARRAY_SIZE(c->setup) - rank_regs, ch);
}

static bool mpr_scan(struct rcven_training *t, unsigned int ch, unsigned int rank,
	uint8_t expected, struct mpr_measurement *out)
{
	struct rcven_channel *c = &t->channel[ch];
	if (!load_iosav_pattern(c->aux, expected, 1) ||
	    !iosav_arm_rank(t, ch, rank, 0x01088580))
		return false;
	for (unsigned int phase = 0; phase < HSWEP_MPR_STEPS; phase++) {
		uint8_t delays[2 * HSWEP_MAX_LANES];
		memset(delays, phase, sizeof(delays));
		if (!mpr_compare(t, c, rank, delays, &out->errors[phase]))
			return false;
		out->samples++;
	}
	return true;
}

/* Discover the RCD routing on this rank using the writable training page.
 * BA=0 reaches MPR0 on side A and MPR3 on side B. Select each
 * side with its own MRS sequence. Never infer the split from DQ numbers.
 */
static bool mpr_identify_sides(struct rcven_training *t, unsigned int ch, unsigned int rank,
			       uint32_t mr3, uint32_t miss[2])
{
	struct rcven_channel *c = &t->channel[ch];

	if (!rcven_enter_mpr(t, ch, rank, mr3, 0x5a) ||
	    !iosav_arm_rank(t, ch, rank, 0x01088580))
		return false;
	for (unsigned int side = 0; side < 2; side++) {
		if (!load_iosav_pattern(c->aux, side ? 0x5a : 0xa5, 1) ||
		    !mpr_compare(t, c, rank, NULL, &miss[side]))
			return false;
	}
	return rcven_leave_rank(t, 0) && rcven_leave_mpr(t, mr3);
}

/* DDR4 MPR page 2, location 0 is read-only. Unlike training page 0,
 * never issue an MPR write here. Serial readout returns A7 first on all
 * DQs. IOSAV consumes bit 0 first. MR2 fixes RTT_WR and write CRC, leaving
 * four unknown bits (temperature, sPPR and hPPR). Compare all 16 possible
 * bursts at the trained delay and require a unique match per device.
 */
static bool mpr_capabilities(struct rcven_training *t, unsigned int ch, unsigned int rank,
			    uint32_t mr3, uint32_t mr2, struct hswep_ppr_caps *caps)
{
	struct rcven_channel *c = &t->channel[ch];
	uint32_t errors[16], miss[2] = { 0 };

	if (c->ddrio.rcd && !mpr_identify_sides(t, ch, rank, mr3, miss))
		return false;
	c->ddrio.rank = rank;
	c->mpr_mask |= 1u << rank;
	if (!iosav_mrs(t->ras, c->csr, ch, &c->ddrio, mr3 | 6u))
		return false;
	udelay(1);
	for (unsigned int side = 0; side < (c->ddrio.rcd ? 2 : 1); side++) {
		/* Both BA bits invert on side B. Swapping them for mirrored
		 * ranks leaves 00 and 11 unchanged. Keep the bank constant.
		 */
		if (side) {
			c->setup[IOSAV_START_ADDRESS].value = 3u << 24;
			c->setup[IOSAV_END_ADDRESS].value |= 3u << 24;
		}
		if (!iosav_arm_rank(t, ch, rank, 0x01088580))
			return false;
		for (unsigned int i = 0; i < ARRAY_SIZE(errors); i++) {
			uint8_t pattern = hswep_mpr0_pattern(mr2, i);
			uint32_t sample;

			if (!load_iosav_pattern(c->aux, pattern, 1) ||
			    !mpr_compare(t, c, rank, NULL, &sample))
				return false;
			errors[i] = side ? hswep_mpr_side_errors(miss[0], miss[1],
								  errors[i], sample) : sample;
		}
	}
	hswep_decode_mpr0(errors, ddrio_nibbles(&c->ddrio), c->ddrio.device_width, caps);
	return true;
}

struct ppr_read {
	uint32_t mr2;
	struct hswep_ppr_caps *caps;
};

static enum mpr_status run_read_mpr(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, uint32_t mr3, uint8_t expected, struct mpr_measurement *out,
	struct hswep_mpr_result *result, const struct ppr_read *ppr)
{
	const uint32_t normal = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE;
	if (!cfg || (!out && !ppr) || ch >= HSWEP_CHANNELS || !(cfg->channel_mask & (1u << ch)) ||
	    !cfg->global || !cfg->ras || (mr3 >> 20) != 3 || (mr3 & 4))
		return MPR_INCOMPLETE;
	struct rcven_training t = { .global = cfg->global, .ras = cfg->ras, .mask = 1u << ch };
	if (read32(t.global) != HSWEP_IMC0_ID || read32(t.ras) != IMC_RAS_ID ||
	    read32(t.global + IMC_INIT_STATE) != normal || !iosav_idle(t.ras) ||
	    !rcven_snapshot(&t, ch, cfg, IOSAV_MPR) || rank >= t.ranks)
		return MPR_INCOMPLETE;
	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++) {
		t.controls[i] = read32(t.ras + IOSAV_CONTROL(i));
		if (t.controls[i] & 1)
			return MPR_INCOMPLETE;
	}
	struct rcven_channel *c = &t.channel[ch];
	if (out)
		out->samples = 0;
	if (!imc_write_checked(t.global + IMC_INIT_STATE, normal & ~IMC_REFRESH_ENABLE))
		return imc_write_checked(t.global + IMC_INIT_STATE, normal) ?
			MPR_INCOMPLETE : MPR_UNSAFE;
	bool ok;

	if (CONFIG(HASWELL_EP_SPPR_NATIVE) && ppr)
		ok = mpr_capabilities(&t, ch, rank, mr3, ppr->mr2, ppr->caps);
	else
		ok = rcven_enter_mpr(&t, ch, rank, mr3, 0xa5) &&
		     mpr_scan(&t, ch, rank, expected, out);
	enum mpr_status status = ok ? MPR_COMPLETE : MPR_INCOMPLETE;
	if (ok && result) {
		if (!mpr_centers(out, 2 * ddrio_lanes(&c->ddrio), cfg->read_dqs_offset, result))
			status = MPR_MISSED;
		else if (!mpr_compare(&t, c, rank, result->center, &result->errors))
			status = MPR_INCOMPLETE;
		else if (result->errors)
			status = MPR_MISSED;
	}
	if (!rcven_quiesce(t.ras))
		return MPR_UNSAFE;
	bool restored = (result && status == MPR_COMPLETE) || mpr_delay(c, rank, NULL);
	restored &= rcven_leave_rank(&t, 0);
	restored &= rcven_leave_mpr(&t, mr3);
	if (!iosav_idle(t.ras))
		return MPR_UNSAFE;
	restored &= imc_write_checked(c->csr + IOSAV_CH_MODE, c->mode);
	restored &= imc_write_checked(t.global + IMC_INIT_STATE, normal);
	if (!restored)
		return MPR_UNSAFE;
	return status;
}

enum mpr_status hswep_mpr_measure(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, uint32_t mr3, uint8_t expected, struct mpr_measurement *out)
{
	return run_read_mpr(cfg, ch, rank, mr3, expected, out, NULL, NULL);
}

enum mpr_status hswep_train_read_mpr(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, uint32_t mr3, struct hswep_mpr_result *result)
{
	struct mpr_measurement scan;
	if (!result)
		return MPR_INCOMPLETE;
	*result = (struct hswep_mpr_result){ 0 };
	return run_read_mpr(cfg, ch, rank, mr3, 0xa5, &scan, result, NULL);
}

#if CONFIG(HASWELL_EP_SPPR_NATIVE)
enum mpr_status hswep_read_ppr_caps(const struct hswep_rcven_config *cfg, unsigned int ch,
	unsigned int rank, const uint32_t mr[7], struct hswep_ppr_caps *caps)
{
	if (!caps || !mr || (mr[2] >> 20) != 2 || (mr[3] & 0x1807))
		return MPR_INCOMPLETE;
	*caps = (struct hswep_ppr_caps){ 0 };
	const struct ppr_read ppr = { .mr2 = mr[2], .caps = caps };
	enum mpr_status status = run_read_mpr(cfg, ch, rank, mr[3], 0, NULL, NULL, &ppr);

	if (status != MPR_COMPLETE)
		*caps = (struct hswep_ppr_caps){ 0 };
	return status;
}
#endif

/* B7:01. Each byte has two TxDQS registers at +240/+340. An x8
 * device shares one strobe, while two x4 devices train independently.
 */
struct write_level {
	struct hswep_wl_scan *scan;
	struct hswep_ddrio_feedback_config d;
	struct ddrio_capture_state capture;
	uint32_t saved[2 * HSWEP_MAX_LANES];
	volatile uint8_t *global, *ras, *csr;
	unsigned int ch;
};

static volatile uint8_t *wl_reg(struct write_level *w, unsigned int bit)
{
	return ddrio_byte(&w->d, bit / 2) + 0x240 + 4 * w->d.rank + (bit % 2) * 0x100;
}

/* During a replay record self-clearing fields separately from bus
 * failures. All settings are restored and verified after the replay. */
enum wl_field { WL_ROUTE, WL_CTL1, WL_CTL0, WL_DELAY };

static bool wl_write(struct write_level *w, enum wl_field field, volatile uint8_t *reg,
		     uint32_t word)
{
	write32(reg, word);
	uint32_t actual = read32(reg);
	if (actual == UINT32_MAX)
		return false;
	uint32_t changed = actual ^ word;
	w->scan->changed[field] |= changed;
	/* CTL0[21] launches the pulse and clears on completion. */
	if (field == WL_CTL0)
		changed &= ~(word & (1u << 21));
	return !changed;
}

static bool wl_pulse(struct write_level *w, bool enable)
{
	/* FFE21A90/FFE21AA2. Rank selects the physical CS on 1DPC. */
	uint32_t mode = enable ? 0x200082 | (w->d.rank << 22) : 0;
	for (unsigned int l = 0; l < ddrio_lanes(&w->d); l++)
		if (!wl_write(w, WL_CTL0, ddrio_byte(&w->d, l) + DDRIO_CAPTURE_CTL0,
				       w->capture.saved[l][0] | mode))
			return false;
	return true;
}

static bool wl_mrs(struct write_level *w, uint32_t word)
{
	bool ok = iosav_mrs(w->ras, w->csr, w->ch, &w->d, word);
	udelay(1);
	return ok;
}

static uint32_t wl_delay_word(uint32_t saved, uint32_t delay)
{
	return (saved & ~0x43fe00u) | (delay << 9) | ((delay & 32) << 17);
}

static bool wl_sweep(struct write_level *w)
{
	struct hswep_wl_scan *scan = w->scan;
	const uint32_t init = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N;
	const unsigned int lanes = ddrio_lanes(&w->d);
	for (unsigned int l = 0; l < lanes; l++)
		if (!wl_write(w, WL_CTL1, ddrio_byte(&w->d, l) + DDRIO_CAPTURE_CTL1,
				       w->capture.saved[l][1] | 0x20))
			return false;
	if (!wl_pulse(w, true))
		return false;
	/* FFE505EE, FFE21B83. One complete clock starting at 128 PI. */
	for (unsigned int i = 0; i < RCVEN_PHASES; i++) {
		if (!wl_pulse(w, false))
			return false;
		uint32_t delay = 128 + i;
		for (unsigned int b = 0; b < 2 * lanes; b++) {
			uint32_t word = wl_delay_word(w->saved[b], delay);
			if (!wl_write(w, WL_DELAY, wl_reg(w, b), word))
				return false;
		}
		udelay(1);
		if (!reset_sampling(w->global, init))
			return false;
		udelay(1);
		if (!wl_pulse(w, true))
			return false;
		udelay(1);
		if (!reset_sampling(w->global, init))
			return false;
		udelay(1);
		uint16_t counts[HSWEP_MAX_LANES][2];
		if (!rcven_read_counters(&w->d, counts))
			return false;
		/* FFE220B5: six feedback hits qualify a nibble. */
		for (unsigned int b = 0; b < 2 * lanes; b++) {
			uint16_t count = counts[b / 2][b % 2];
			/* FFE220B5 combines both counters for x8. FFE521D3
			 * applies that same window to both TxDQS registers. */
			if (w->d.device_width != 4)
				count = MAX(counts[b / 2][0], counts[b / 2][1]);
			scan->peak[b] = MAX(scan->peak[b], count);
			if (count >= 6)
				scan->pass[b][i / 32] |= 1u << (i % 32);
		}
		scan->samples++;
	}
	return true;
}

static enum hswep_wl_status run_write_level(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, const uint32_t mr[7], bool enable,
	struct hswep_wl_scan *scan, struct hswep_wl_result *result)
{
	const uint32_t normal = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE;
	if (!cfg || !mr || !scan || ch >= HSWEP_CHANNELS || !(cfg->channel_mask & (1u << ch)) ||
	    rank >= RCVEN_MAX_RANKS || !cfg->global || !cfg->ras || !cfg->channel[ch].csr ||
	    mr[1] >> 20 != 1 || mr[2] >> 20 != 2 || mr[5] >> 20 != 5 || (mr[1] & 0x80))
		return WL_ERROR;
	*scan = (struct hswep_wl_scan){ 0 };
	struct write_level w = { .scan = scan, .global = cfg->global, .ras = cfg->ras,
		.ch = ch,
		.csr = cfg->channel[ch].csr, .d = cfg->channel[ch].ddrio };
	w.d.rank = rank;
	if (read32(w.global + IMC_INIT_STATE) != normal || !iosav_idle(w.ras) ||
	    !ddrio_capture_save(&w.d, ch, &w.capture) ||
	    read32(w.global + IMC_MCMTR) != training_mode(w.d.ecc) ||
	    (read32(w.csr + IOSAV_CH_RANK) & IOSAV_CKE_MASK) != iosav_rank_bits((1u << w.d.ranks) - 1))
		return WL_ERROR;
	uint32_t odt = read32(w.csr + 0x540);
	if (odt == UINT32_MAX)
		return WL_ERROR;
	for (unsigned int b = 0; b < 2 * ddrio_lanes(&w.d); b++) {
		w.saved[b] = read32(wl_reg(&w, b));
		if (w.saved[b] == UINT32_MAX)
			return WL_ERROR;
	}
	/* FFDE87B8, rows 2580/2584: route ODT to the selected rank.
	 * FFE21EA7 selects park termination from RTT_WR for this rank. */
	unsigned int wr = (mr[2] >> 9) & 7;
	uint32_t park = (mr[5] & ~0x1c0u) | (wr == 1 ? 0x80 : wr == 2 ? 0x100 : 0);
	uint32_t route = (odt & ~0x1f803fu) | iosav_rank_bits(1u << rank);
	if (!imc_write_checked(w.global + IMC_INIT_STATE, normal & ~IMC_REFRESH_ENABLE))
		return imc_write_checked(w.global + IMC_INIT_STATE, normal) ? WL_ERROR : WL_UNSAFE;
	bool ok = (!wr || wl_mrs(&w, park)) &&
		wl_mrs(&w, (mr[1] & ~6u) | (enable ? 0x81 : 1)) &&
		wl_write(&w, WL_ROUTE, w.csr + 0x540, route) && wl_sweep(&w);

	if (!rcven_quiesce(w.ras))
		return WL_UNSAFE;
	bool restored = ddrio_capture_restore(&w.d, ch, &w.capture);
	enum hswep_wl_status status = ok ? WL_COMPLETE : WL_ERROR;
	const unsigned int bits = 2 * ddrio_lanes(&w.d);
	if (result && ok && restored) {
		/* FFE5217B uses the start array, not the midpoint returned
		 * alongside it. The scan starts one clock above zero and the
		 * write strobe precedes the rising edge by half a clock. */
		for (unsigned int b = 0; b < bits; b++) {
			uint16_t start, width;
			if (!circular_window(scan->pass[b], RCVEN_PHASES, &start, &width) ||
			    width < 4)
				continue;
			result->delay[b] = RCVEN_PHASES + start - RCVEN_PHASES / 2;
			/* Width stays zero if no phase-dependent window qualified. */
			if (!result->valid || width < result->min_width)
				result->min_width = width;
			result->valid |= 1u << b;
		}
		if (result->valid != (1u << bits) - 1)
			status = WL_MISSED;
		else
			for (unsigned int b = 0; b < bits; b++) {
				uint32_t word = wl_delay_word(w.saved[b], result->delay[b]);
				if (!imc_write_checked(wl_reg(&w, b), word)) {
					status = WL_ERROR;
					break;
				}
			}
	}
	if (!result || status != WL_COMPLETE || !restored)
		for (unsigned int b = 0; b < bits; b++)
			restored &= imc_write_checked(wl_reg(&w, b), w.saved[b]);
	restored &= imc_write_checked(w.csr + 0x540, odt);
	udelay(1);
	if (enable)
		restored &= wl_mrs(&w, mr[1] | 0x80);
	restored &= wl_mrs(&w, mr[1]);
	restored &= wl_mrs(&w, mr[5]);
	if (!iosav_idle(w.ras))
		return WL_UNSAFE;
	restored &= reset_sampling(w.global, normal & ~IMC_REFRESH_ENABLE);
	restored &= imc_write_checked(w.global + IMC_INIT_STATE, normal);
	if (!restored)
		return WL_UNSAFE;
	return status;
}

enum hswep_wl_status hswep_measure_write_level(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, const uint32_t mr[7], bool enable,
	struct hswep_wl_scan *scan)
{
	return run_write_level(cfg, ch, rank, mr, enable, scan, NULL);
}

enum hswep_wl_status hswep_train_write_level(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, const uint32_t mr[7], struct hswep_wl_result *result)
{
	struct hswep_wl_scan scan;
	if (!result)
		return WL_ERROR;
	*result = (struct hswep_wl_result){ 0 };
	return run_write_level(cfg, ch, rank, mr, true, &scan, result);
}

/* B7:02 selects a clock from DQ0 per device. The final inverted
 * comparison covers all active data bits at that clock. */
#define TX_NIBBLES (2 * HSWEP_MAX_LANES)
#define TX_PATTERN 0x3cc300ffu
#define TX_CONTROL 0x01080580
#define TX_DQ_OFFSET (-32)
_Static_assert(HSWEP_TX_RANKS == RCVEN_MAX_RANKS, "TX rank capacity");

struct tx_hits {
	int8_t cycle[TX_NIBBLES];
	uint32_t valid;
};

struct tx_nibble {
	volatile uint8_t *base;
	uint32_t strobe, data, trim, reference;
};

static bool tx_snapshot(struct rcven_channel *c, struct tx_nibble *tx)
{
	for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++) {
		volatile uint8_t *lane = ddrio_byte(&c->ddrio, b / 2);
		volatile uint8_t *base = lane + (b % 2) * 0x100;
		tx[b].base = base;
		tx[b].reference = read32(lane + 0x2dc);
		tx[b].strobe = read32(base + 0x240 + 4 * c->ddrio.rank);
		tx[b].data = read32(base + 0x260 + 4 * c->ddrio.rank);
		tx[b].trim = read32(base + 0x2a0);
		if (tx[b].reference == UINT32_MAX || tx[b].strobe == UINT32_MAX ||
		    tx[b].trim == UINT32_MAX || tx[b].data == UINT32_MAX)
			return false;
	}
	return true;
}

/* Parameter 16h, extended PI. All four DQ bits get the same trial
 * delay, hence no per-bit carry over the common coarse delay. */
static bool tx_set(const struct tx_nibble *tx, unsigned int rank, int shift, int offset)
{
	uint32_t strobe = ((tx->strobe >> 9) & 511) + shift;
	int delay = (int)strobe + offset;
	if (strobe > 511)
		return false;
	delay = MAX(0, MIN(511, delay));
	uint32_t data = (tx->data & 0xff000000) | tx_phase_word(tx->reference, delay - 29);
	uint32_t word = wl_delay_word(tx->strobe, strobe) & ~0x3c01c0u;
	word |= (delay & 0x1c0) | (delay & 32 ? 0x3c0000 : 0);
	return imc_write_checked(tx->base + 0x2a0, read32(tx->base + 0x2a0) & ~(15u << (4 * rank))) &&
	       imc_write_checked(tx->base + 0x260 + 4 * rank, data) &&
	       imc_write_checked(tx->base + 0x240 + 4 * rank, word);
}

void tx_errors(volatile uint8_t *csr, uint32_t *all, uint32_t *dq0)
{
	/* FFE31639 and FFE073E3. All ones is a valid comparison failure. */
	uint32_t ecc = read32(csr + 0x610);
	uint32_t masks[] = {
		read32(csr + 0x558) | read32(csr + 0x560),
		read32(csr + 0x55c) | read32(csr + 0x564),
		(ecc | (ecc >> 8)) & 0xff,
	};
	*all = *dq0 = 0;
	for (unsigned int b = 0; b < 2 * HSWEP_MAX_LANES; b++) {
		unsigned int nibble = (masks[b / 8] >> (4 * (b % 8))) & 15;
		if (nibble)
			*all |= 1u << b;
		if (nibble & 1)
			*dq0 |= 1u << b;
	}
}

static void tx_compare(const struct rcven_channel *c, uint32_t *errors, uint32_t *dq0)
{
	const uint32_t mask = ddrio_nibble_mask(&c->ddrio);

	tx_errors(c->csr, errors, dq0);
	*errors &= mask;
	*dq0 &= mask;
}

static bool tx_sweep(struct rcven_training *t, unsigned int ch, struct tx_nibble *tx,
		     uint32_t timing, unsigned int flags, struct hswep_tx_scan *scan,
		     struct tx_hits *hits)
{
	static const int8_t delta[] = { 0, -4, 4, -8, 8, -12, 12, -20, 20, -40, 40 };
	static const int8_t cycle[] = { -1, 0, 1, 2, 3, 4 };
	struct rcven_channel *c = &t->channel[ch];
	struct rcven_activity activity = { 0 };
	const uint32_t mask = ddrio_nibble_mask(&c->ddrio);
	const int upper_shift = ((int)((flags >> 4) ^ 8) - 8) * 8;
	const uint32_t control = flags & HSWEP_TX_EXTENDED ? 0x01100580 : TX_CONTROL;
	if (!load_iosav_pattern(c->aux, flags & HSWEP_TX_INVERT ? ~TX_PATTERN : TX_PATTERN, 4) ||
	    !iosav_arm_rank(t, ch, c->ddrio.rank, control))
		return false;
	/* FFE50C4F skips -1 only for registered DIMMs in mode 7.
	 * Diagnostic grids always report all six cycles. */
	const unsigned int first = hits && c->ddrio.rcd && (flags & HSWEP_TX_EXTENDED);
	for (unsigned int i = first; i < ARRAY_SIZE(cycle); i++) {
		/* FFE2223A encodes -1 as 4 and 4 as 3 plus one clock. */
		uint32_t code = cycle[i] < 0 ? 4 : MIN(cycle[i], 3);
		int shift = cycle[i] > 3 ? 128 : 0;
		if (!imc_write_checked(c->csr + 0x20c, (timing & ~0x700u) | (code << 8)))
			return false;
		for (unsigned int j = 0; j < ARRAY_SIZE(delta); j++) {
			int offset = (flags & HSWEP_TX_EARLY ? TX_DQ_OFFSET : -TX_DQ_OFFSET) + delta[j];
			for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++) {
				int adjust = shift + (b & 1 ? upper_shift : 0);
				if (!tx_set(&tx[b], c->ddrio.rank, adjust, offset))
					return false;
			}
			/* FFE16B85..16DAD: parameter 16h with forced writes also
			 * strobes the selected rank after programming the fine PI.
			 * CTL0 is common to both halves of a physical byte. */
			if (flags & HSWEP_TX_LATCH) {
				for (unsigned int l = 0; l < ddrio_lanes(&c->ddrio); l++) {
					uint32_t ctl = c->capture.saved[l][0] & ~(7u << 22);
					write32(tx[2 * l].base + DDRIO_CAPTURE_CTL0,
						ctl | (c->ddrio.rank << 22) | (1u << 21));
				}
				udelay(1);
			}
			(void)read32(c->csr + 0x548);
			if (!rcven_run(t->global, t->ras, t->mask, &activity))
				return false;
			tx_compare(c, &scan->errors[i][j], &scan->dq0[i][j]);
			scan->samples++;
			scan->active = activity.global;
			/* The UART probe returns the entire grid. Normal training
			 * stops as soon as the last device has acquired a clock. */
			if (hits) {
				uint32_t missed = scan->dq0[i][j];
				if (c->ddrio.device_width != 4) {
					/* DQ0 selects one coarse clock for the whole byte. */
					missed &= 0x55555u;
					missed |= missed << 1;
				}
				uint32_t found = mask & ~(missed | hits->valid);
				for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++)
					if (found & (1u << b))
						hits->cycle[b] = cycle[i];
				hits->valid |= found;
				if (hits->valid == mask)
					return true;
			}
		}
	}
	return true;
}

struct tx_rank {
	struct tx_nibble line[TX_NIBBLES];
	struct tx_hits hits;
};

/* FFE516FC..FFE519B9, FFE2223A. Intersect the representable ranges of
 * populated ranks before rounding the mean. Code 4 denotes -1. Cycle +4 is
 * represented by code 3 and one extra 128-PI clock on the data path. */
static bool tx_common_cycle(const struct tx_rank *ranks, unsigned int count,
			    unsigned int nibbles, int *cycle)
{
	int low = -1, high = 3, sum = 0;
	const int samples = count * nibbles;
	for (unsigned int r = 0; r < count; r++) {
		for (unsigned int b = 0; b < nibbles; b++) {
			int hit = ranks[r].hits.cycle[b];
			int delay = (ranks[r].line[b].strobe >> 9) & 511;
			int absolute = delay + 128 * hit;
			sum += hit;
			while (low <= high && absolute - 128 * low + TX_DQ_OFFSET > 447)
				low++;
			while (high >= low && absolute - 128 * high < 64)
				high--;
			if (low > high)
				return false;
		}
	}
	int mean = (sum + samples / 2) / samples;
	*cycle = MAX(low, MIN(high, mean));
	return true;
}

static enum hswep_wl_status tx_align(struct rcven_training *t, unsigned int ch,
	struct tx_rank *ranks, uint32_t timing, unsigned int flags, struct hswep_tx_result *result)
{
	struct rcven_channel *c = &t->channel[ch];
	struct hswep_tx_scan scan;
	for (unsigned int r = 0; r < t->ranks; r++) {
		c->ddrio.rank = r;
		scan.samples = 0;
		if (!tx_sweep(t, ch, ranks[r].line, timing, flags, &scan, &ranks[r].hits))
			return WL_ERROR;
		result->valid[r] = ranks[r].hits.valid;
		result->samples[r] = scan.samples;
	}
	for (unsigned int r = 0; r < t->ranks; r++)
		if (result->valid[r] != ddrio_nibble_mask(&c->ddrio))
			return WL_MISSED;
	if (!tx_common_cycle(ranks, t->ranks, ddrio_nibbles(&c->ddrio), &result->cycle))
		return WL_MISSED;

	result->cycle_selected = true;
	unsigned int code = result->cycle < 0 ? 4 : result->cycle;
	if (!imc_write_checked(c->csr + 0x20c, (timing & ~0x700u) | (code << 8)))
		return WL_ERROR;
	for (unsigned int r = 0; r < t->ranks; r++) {
		for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++) {
			int shift = 128 * (ranks[r].hits.cycle[b] - result->cycle);
			if (!tx_set(&ranks[r].line[b], r, shift, TX_DQ_OFFSET))
				return WL_ERROR;
		}
	}

	/* Invert the search pattern so stale contents cannot pass. */
	if (flags & HSWEP_TX_EXTENDED)
		iosav_write_read_setup(c, false);
	if (!load_iosav_pattern(c->aux, ~TX_PATTERN, 4))
		return WL_ERROR;
	struct rcven_activity activity = { 0 };
	for (unsigned int r = 0; r < t->ranks; r++) {
		if (!iosav_arm_rank(t, ch, r, TX_CONTROL))
			return WL_ERROR;
		(void)read32(c->csr + 0x548);
		if (!rcven_run(t->global, t->ras, t->mask, &activity))
			return WL_ERROR;
		uint32_t dq0;
		tx_compare(c, &result->errors[r], &dq0);
	}
	return (result->errors[0] | result->errors[1]) ? WL_MISSED : WL_COMPLETE;
}

static bool tx_eye_compare(struct rcven_training *t, unsigned int ch,
	const struct tx_nibble *line, const uint8_t *phases, uint32_t *errors)
{
	struct rcven_channel *c = &t->channel[ch];
	for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++)
		if (!tx_set(&line[b], c->ddrio.rank, 0, TX_DQ_OFFSET - 64 + phases[b]))
			return false;
	(void)read32(c->csr + 0x548);
	if (!iosav_sample(t->global, t->ras, t->mask,
			  IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE, NULL)) {
		printk(BIOS_ERR, "TxDQ CH%u rank=%u phase0=%u ctl=%08x map=%08x "
		       "init=%08x rcomp=%08x\n", ch, c->ddrio.rank, phases[0],
		       read32(t->ras + IOSAV_CONTROL(ch)), read32(t->ras + 0x2ac + 4 * ch),
		       read32(t->global + IMC_INIT_STATE), read32(t->global + IMC_RCOMP_TIMER));
		return false;
	}
	uint32_t status = read32(c->csr + 0x56c);
	*errors = status & ddrio_nibble_mask(&c->ddrio);
	return status != UINT32_MAX;
}

/* FFE4FCAE sweeps parameter 16h, starting 64 PI before nominal
 * TxDQ. FFE56849 takes the lower midpoint of an inclusive window. */
static enum hswep_wl_status tx_eye_sweep(struct rcven_training *t, unsigned int ch,
	const struct tx_nibble *line, bool short_pattern, bool debug, struct hswep_tx_eye *eye)
{
	struct rcven_channel *c = &t->channel[ch];
	if (short_pattern) {
		if (!load_iosav_pattern(c->aux, TX_PATTERN, 4))
			return WL_ERROR;
	} else if (!load_iosav_words(c->aux, 0xaa, 1, 0xaaaaaaaa, 0x55555555)) {
		return WL_ERROR;
	}
	if (!iosav_arm_rank(t, ch, c->ddrio.rank, TX_CONTROL))
		return WL_ERROR;
	for (unsigned int p = 0; p < HSWEP_TX_PHASES; p++) {
		uint8_t phases[TX_NIBBLES];
		memset(phases, p, sizeof(phases));
		uint32_t errors;
		if (!tx_eye_compare(t, ch, line, phases, &errors))
			return WL_ERROR;
		if (debug) {
			uint32_t all, dq0;
			tx_compare(c, &all, &dq0);
			eye->disagreement |= errors ^ all;
		}
		eye->samples++;
		for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++)
			if (!(errors & (1u << b)))
				eye->pass[b][p / 32] |= 1u << (p % 32);
	}
	for (unsigned int b = 0; b < ddrio_nibbles(&c->ddrio); b++) {
		uint16_t start, width;
		if (!circular_window(eye->pass[b], HSWEP_TX_PHASES, &start, &width))
			continue;
		eye->valid |= 1u << b;
		eye->center[b] = (start + (width - 1) / 2) % HSWEP_TX_PHASES;
		eye->width[b] = width;
	}
	if (eye->valid != ddrio_nibble_mask(&c->ddrio))
		return WL_MISSED;
	if (!tx_eye_compare(t, ch, line, eye->center, &eye->errors))
		return WL_ERROR;
	return eye->errors ? WL_MISSED : WL_COMPLETE;
}

static bool tx_restore(const struct tx_rank *rank, unsigned int r, unsigned int nibbles)
{
	bool ok = true;
	for (unsigned int b = 0; b < nibbles; b++) {
		const struct tx_nibble *n = &rank->line[b];
		ok &= imc_write_checked(n->base + 0x2a0, n->trim);
		ok &= imc_write_checked(n->base + 0x260 + 4 * r, n->data);
		ok &= imc_write_checked(n->base + 0x240 + 4 * r, n->strobe);
	}
	return ok;
}

/* Write a rank-specific pattern to the same address on each rank, then
 * issue read-only sequences. Inverting only the comparator must fail
 * on every device. This distinguishes stored data from a local echo. */
static enum hswep_wl_status tx_probe_ranks(struct rcven_training *t, unsigned int ch,
	bool invert, struct hswep_rank_probe *probe)
{
	struct rcven_channel *c = &t->channel[ch];
	uint32_t *errors[] = { probe->initial, probe->read, probe->inverse };
	bool ok = true;

	for (unsigned int pass = 0; pass < ARRAY_SIZE(errors); pass++) {
		if (pass == 1) {
			/* Clear the write opcode in the first subsequence. */
			c->setup[IOSAV_FIRST_SEQUENCE].value =
				c->setup[IOSAV_SECOND_SEQUENCE].value;
		}
		for (unsigned int r = 0; r < t->ranks; r++) {
			uint32_t pattern = (r ^ invert ^ (pass == 2)) ? ~TX_PATTERN : TX_PATTERN;
			if (!load_iosav_pattern(c->aux, pattern, 4) ||
			    !iosav_arm_rank(t, ch, r, TX_CONTROL))
				return WL_ERROR;
			(void)read32(c->csr + 0x548);
			if (!rcven_run(t->global, t->ras, t->mask, NULL))
				return WL_ERROR;
			uint32_t dq0;
			tx_compare(c, &errors[pass][r], &dq0);
			ok &= errors[pass][r] == (pass == 2 ? ddrio_nibble_mask(&c->ddrio) : 0);
		}
	}
	return ok ? WL_COMPLETE : WL_MISSED;
}

enum tx_mode { TX_GRID, TX_ALIGN, TX_MEASURE, TX_CENTER, TX_PROBE };
struct tx_job {
	enum tx_mode mode;
	unsigned int flags;
	union {
		struct hswep_tx_scan *scan;
		struct hswep_tx_result *result;
		struct hswep_tx_eye *eye;
		struct hswep_rank_probe *probe;
	};
};

static enum hswep_wl_status tx_run(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, const struct tx_job job)
{
	const uint32_t normal = IMC_PHY_ACTIVE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE;
	const unsigned int flags = job.flags;
	bool extended = (job.mode == TX_GRID || job.mode == TX_ALIGN) &&
			(flags & HSWEP_TX_EXTENDED);
	bool eye = job.mode == TX_MEASURE || job.mode == TX_CENTER;
	if (!cfg || ch >= HSWEP_CHANNELS || !(cfg->channel_mask & (1u << ch)) ||
	    !cfg->global || !cfg->ras || !hswep_tx_rate_supported(cfg->mts) || flags > 0xff ||
	    rank >= cfg->channel[ch].ddrio.ranks ||
	    (cfg->channel[ch].ddrio.device_width != 4 && (flags >> 4)))
		return WL_ERROR;
	struct rcven_training t = { .global = cfg->global, .ras = cfg->ras, .mask = 1u << ch };
	struct rcven_channel *c = &t.channel[ch];
	if (read32(t.global) != HSWEP_IMC0_ID || read32(t.ras) != IMC_RAS_ID ||
	    read32(t.global + IMC_INIT_STATE) != normal || !iosav_idle(t.ras) ||
	    !rcven_snapshot(&t, ch, cfg, eye && !flags ? IOSAV_TX_EYE :
			    extended ? IOSAV_WR_READ_EXT : IOSAV_WR_READ))
		return WL_ERROR;
	struct tx_rank ranks[HSWEP_TX_RANKS] = { 0 };
	unsigned int end = job.mode == TX_ALIGN ? t.ranks : rank + 1;
	if (job.mode == TX_PROBE)
		end = rank;
	for (unsigned int r = rank; r < end; r++) {
		c->ddrio.rank = r;
		if (!tx_snapshot(c, ranks[r].line))
			return WL_ERROR;
	}
	uint32_t timing = read32(c->csr + 0x20c);
	struct iosav_register third = { t.ras, 0x320 + ch * 0x50, 0x04000084, UINT32_MAX };
	if (timing == UINT32_MAX ||
	    (extended && !iosav_save_registers(&third, 1)))
		return WL_ERROR;
	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++) {
		t.controls[i] = read32(t.ras + IOSAV_CONTROL(i));
		if (t.controls[i] & 1)
			return WL_ERROR;
	}
	/* B7:04 uses ordinary array writes and reads at the selected cycle.
	 * Keep all ranks refreshing across eye scans, including the first
	 * launch after switching ranks. B7:02 also changes the write cycle.
	 */
	const uint32_t init = eye ? normal : normal & ~IMC_REFRESH_ENABLE;
	if (!eye && !imc_write_checked(t.global + IMC_INIT_STATE, init))
		return imc_write_checked(t.global + IMC_INIT_STATE, normal) ? WL_ERROR : WL_UNSAFE;
	enum hswep_wl_status status = WL_ERROR;
	if (extended && !iosav_apply_registers(&third, 1, ch))
		goto out;
	switch (job.mode) {
	case TX_PROBE:
		status = tx_probe_ranks(&t, ch, flags != 0, job.probe);
		break;
	case TX_MEASURE:
	case TX_CENTER:
		status = tx_eye_sweep(&t, ch, ranks[rank].line, flags != 0,
				      job.mode == TX_MEASURE, job.eye);
		break;
	case TX_ALIGN:
		status = tx_align(&t, ch, ranks, timing, flags, job.result);
		break;
	case TX_GRID:
		if (tx_sweep(&t, ch, ranks[rank].line, timing, flags, job.scan, NULL))
			status = WL_COMPLETE;
		break;
	}
out:
	if (!rcven_quiesce(t.ras))
		return WL_UNSAFE;
	bool restored = rcven_leave_rank(&t, 0);
	if (extended)
		restored &= iosav_restore_registers(&third, 1);
	if (job.mode == TX_GRID || job.mode == TX_MEASURE || status != WL_COMPLETE) {
		if (job.mode == TX_GRID || job.mode == TX_ALIGN)
			restored &= imc_write_checked(c->csr + 0x20c, timing);
		for (unsigned int r = rank; r < end; r++)
			restored &= tx_restore(&ranks[r], r, ddrio_nibbles(&c->ddrio));
	}
	restored &= reset_sampling(t.global, init);
	if (!eye)
		restored &= imc_write_checked(t.global + IMC_INIT_STATE, normal);
	if (!restored)
		return WL_UNSAFE;
	return status;
}

enum hswep_wl_status hswep_measure_write_read(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, unsigned int flags, struct hswep_tx_scan *scan)
{
	if (!scan)
		return WL_ERROR;
	*scan = (struct hswep_tx_scan){ 0 };
	return tx_run(cfg, ch, rank, (struct tx_job) {
		.mode = TX_GRID, .flags = flags, .scan = scan,
	});
}

enum hswep_wl_status hswep_train_write_read(const struct hswep_rcven_config *cfg,
	unsigned int ch, struct hswep_tx_result *result)
{
	if (!result)
		return WL_ERROR;
	*result = (struct hswep_tx_result){ 0 };
	/* FFE50C4F selects mode 7 at speed index >= 9 for DDR4.
	 * All rates accepted by hswep_tx_rate_supported() meet this threshold. */
	unsigned int flags = HSWEP_TX_EARLY;
	if (CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4))
		flags |= HSWEP_TX_EXTENDED;
	return tx_run(cfg, ch, 0, (struct tx_job) {
		.mode = TX_ALIGN, .flags = flags, .result = result,
	});
}

enum hswep_wl_status hswep_measure_tx_eye(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, bool short_pattern, struct hswep_tx_eye *eye)
{
	if (!eye)
		return WL_ERROR;
	*eye = (struct hswep_tx_eye){ 0 };
	return tx_run(cfg, ch, rank, (struct tx_job) {
		.mode = TX_MEASURE, .flags = short_pattern, .eye = eye,
	});
}

enum hswep_wl_status hswep_train_tx_eye(const struct hswep_rcven_config *cfg,
	unsigned int ch, unsigned int rank, struct hswep_tx_eye *eye)
{
	if (!eye)
		return WL_ERROR;
	*eye = (struct hswep_tx_eye){ 0 };
	return tx_run(cfg, ch, rank, (struct tx_job) { .mode = TX_CENTER, .eye = eye });
}

enum hswep_wl_status hswep_probe_ranks(const struct hswep_rcven_config *cfg,
	unsigned int ch, bool invert, struct hswep_rank_probe *probe)
{
	if (!probe)
		return WL_ERROR;
	*probe = (struct hswep_rank_probe){ 0 };
	return tx_run(cfg, ch, 0, (struct tx_job) {
		.mode = TX_PROBE, .flags = invert, .probe = probe,
	});
}

static void rcven_report_stage(struct rcven_training *t, const char *stage, int ch, int rank)
{
	RCVEN_REPORT(t, stage, stage);
	RCVEN_REPORT(t, ch, ch);
	RCVEN_REPORT(t, rank, rank);
}

static bool rcven_train_ranks(struct rcven_training *t, const uint32_t mr[7],
			      uint32_t ubox_b0, struct hswep_trace_plan *trace,
			      bool *restored)
{
	for (unsigned int r = 0; r < t->ranks; r++)
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if ((t->mask & (1u << ch)) && r < t->channel[ch].ddrio.ranks &&
			    !rcven_enter_mpr(t, ch, r, mr[3], 0xa5)) {
				rcven_report_stage(t, "mpr-entry", ch, r);
				return false;
			}

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		if ((t->mask & (1u << ch)) &&
		    !rcven_seed(&t->channel[ch], ch, t->channel[ch].ddrio.ranks, t->bin)) {
			rcven_report_stage(t, "seed", ch, -1);
			return false;
		}

	/* IOSAV starts only those channels which own this chip select.
	 * rcven_finish needs the original mask even after a failed sweep. */
	const unsigned int populated = t->mask;
	for (unsigned int r = 0; r < t->ranks; r++) {
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (r >= t->channel[ch].ddrio.ranks)
				t->mask &= ~(1u << ch);
		rcven_report_stage(t, "rank-prepare", -1, r);
		bool complete = rcven_prepare_rank(t, r, mr[4], ubox_b0);
		if (complete) {
			rcven_report_stage(t, "rank-sweep", -1, r);
			complete = rcven_sweep(t, r, trace);
		}
		if (complete) {
			rcven_report_stage(t, "rank-align", -1, r);
			complete = rcven_align(t, r);
		}
		*restored = rcven_leave_rank(t, mr[4]);
		t->mask = populated;
		if (!complete || !*restored) {
			if (complete)
				rcven_report_stage(t, "rank-cleanup", -1, r);
			return false;
		}

		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(t->mask & (1u << ch)))
				continue;
			struct rcven_channel *c = &t->channel[ch];
			if (r < c->ddrio.ranks && !(c->aligned & (1u << r)) &&
			    !rcven_restore_rank(c, r)) {
				rcven_report_stage(t, "rank-rollback", ch, r);
				return false;
			}
		}
	}
	rcven_report_stage(t, "common-cleanup", -1, -1);
	return true;
}

static enum hswep_rcven_result rcven_finish(struct rcven_training *t, uint32_t mr3,
					    uint32_t normal, bool complete, bool restored)
{
	/* A failed stop is terminal. Do not retry the queue or turn refresh
	 * on while IOSAV may still own the channel.
	 */
	if (!restored && !iosav_idle(t->ras))
		goto unsafe;
	if (!rcven_leave_mpr(t, mr3))
		restored = false;
	if (!iosav_idle(t->ras))
		goto unsafe;

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!imc_write_checked(t->ras + IOSAV_CONTROL(ch), t->controls[ch]))
			restored = false;
		if (!(t->mask & (1u << ch)))
			continue;
		struct rcven_channel *c = &t->channel[ch];
		if (!imc_write_checked(c->csr + IOSAV_CH_MODE, c->mode))
			restored = false;
	}
	if (!imc_write_checked(t->global + IMC_INIT_STATE, normal))
		restored = false;

	bool all = true;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(t->mask & (1u << ch)))
			continue;
		struct rcven_channel *c = &t->channel[ch];
		if (c->aligned != (1u << c->ddrio.ranks) - 1)
			all = false;
		if (!c->aligned && !imc_write_checked(c->aux + RCVEN_IO_COMP, c->comp))
			restored = false;
	}
	if (complete && restored)
		return all ? HSWEP_RCVEN_ALIGNED : HSWEP_RCVEN_MISSED;

	/* Controller failure invalidates the entire attempt, including any
	 * completed rank. A simple window miss rolls back only that rank.
	 */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(t->mask & (1u << ch)))
			continue;
		struct rcven_channel *c = &t->channel[ch];
		for (unsigned int r = 0; r < c->ddrio.ranks; r++)
			if (!rcven_restore_rank(c, r))
				restored = false;
		if (!imc_write_checked(c->aux + RCVEN_IO_COMP, c->comp))
			restored = false;
	}
	if (restored)
		return HSWEP_RCVEN_ERROR;
unsafe:
	printk(BIOS_ERR, "RCVEN unsafe exit: IOSAV=%08x INIT=%08x; reinitialize IMC\n",
	       read32(t->ras + IOSAV_GLOBAL_STATUS), read32(t->global + IMC_INIT_STATE));
	return HSWEP_RCVEN_UNSAFE;
}

static void rcven_report_finished(const struct rcven_training *t, unsigned int mts,
	enum hswep_rcven_result result)
{
#if CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT)
	printk(BIOS_INFO, "RCVEN-END result=%u stage=%s at_ch=%d at_rank=%d "
	       "channels=%x ranks=%u request_mts=%u\n", result, t->diag.stage,
	       t->diag.ch, t->diag.rank, t->mask, t->ranks, mts);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		const struct rcven_channel *c = &t->channel[ch];

		if (!(t->mask & (1u << ch)))
			continue;
		const unsigned int required = ddrio_nibble_mask(&c->ddrio);
		for (unsigned int r = 0; r < c->ddrio.ranks; r++) {
			const struct rcven_report *p = &c->report[r];

			printk(BIOS_INFO, "RCVEN-END CH%u rank%u rdimm=%u reason=%s "
			       "windows=%05x/%05x attempts=%u low=%05x below=%05x "
			       "first_valid=%u first_zero=%05x first_weak=%05x "
			       "rt=%u@%u io=%u@%u accepted=%u\n", ch, r, c->ddrio.rcd != NULL,
			       p->diag.reason ? p->diag.reason : "not-run",
			       p->diag.windows, required, p->diag.attempts, p->low,
			       p->below_threshold, p->diag.first_valid, p->diag.first_zero,
			       p->diag.first_below & ~p->diag.first_zero,
			       p->diag.rt, p->diag.rt_attempt,
			       p->diag.io, p->diag.io_attempt,
			       result != HSWEP_RCVEN_ERROR && (c->aligned & (1u << r)));
		}
	}
#endif
}

static enum hswep_rcven_result rcven_report_rejected(const char *stage, int ch)
{
	if (CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_RCVEN_REPORT))
		printk(BIOS_INFO, "RCVEN-END rejected=%s at_ch=%d\n", stage, ch);
	return HSWEP_RCVEN_ERROR;
}

#define RCVEN_REFRESH_STATE (IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE)

static bool rcven_setup(struct rcven_training *t, const struct hswep_rcven_config *config,
			 const uint32_t mr[7])
{
	t->bin = config ? hswep_ddr4_bin_for_rate(config->mts) : NULL;
	if (!config || !config->global || !config->ras || !mr ||
	    !config->channel_mask || (config->channel_mask & ~0xfu) ||
	    ((uintptr_t)config->global & 0xfff) || ((uintptr_t)config->ras & 0xfff) ||
	    !t->bin || (mr[3] >> 20) != 3 || (mr[3] & 4) || (mr[4] >> 20) != 4 ||
	    (mr[4] & (1u << 10))) {
		rcven_report_rejected("inputs", -1);
		return false;
	}
	t->global = config->global;
	t->ras = config->ras;
	t->mask = config->channel_mask;
	if (read32(t->global) != HSWEP_IMC0_ID || read32(t->ras) != IMC_RAS_ID ||
	    !training_mode_valid(t->global) ||
	    read32(t->global + IMC_INIT_STATE) != RCVEN_REFRESH_STATE || !iosav_idle(t->ras)) {
		rcven_report_rejected("controller-state", -1);
		return false;
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		t->controls[ch] = read32(t->ras + IOSAV_CONTROL(ch));
		if (t->controls[ch] & 1) {
			rcven_report_rejected("channel-busy", ch);
			return false;
		}
		if ((t->mask & (1u << ch)) && !rcven_snapshot(t, ch, config, IOSAV_PREAMBLE)) {
			rcven_report_rejected("snapshot", ch);
			return false;
		}
	}
	return true;
}

/* Run the same preamble sweep on one rank without committing any trained
 * values. Missing strobes are measurements, even if no rank can align. */
static enum mpr_status measure_dqs(struct rcven_training *t, unsigned int ch, unsigned int r,
				  const uint32_t mr[7], uint32_t normal, uint32_t ubox_b0,
				  struct hswep_dqs_sweep *out)
{
	struct rcven_channel *c = &t->channel[ch];
	bool complete = rcven_enter_mpr(t, ch, r, mr[3], 0xa5) &&
		rcven_seed(c, ch, c->ddrio.ranks, t->bin) &&
		rcven_prepare_rank(t, r, mr[4], ubox_b0) && rcven_sweep(t, r, NULL);
	bool restored = rcven_leave_rank(t, mr[4]);

	/* The seed covers all ranks on this channel. Undo it before refresh.
	 * rcven_finish restores the compensation register and both MR sides. */
	if (restored)
		for (unsigned int i = 0; i < c->ddrio.ranks; i++)
			restored &= rcven_restore_rank(c, i);
	enum hswep_rcven_result result = rcven_finish(t, mr[3], normal, complete, restored);
	if (result == HSWEP_RCVEN_UNSAFE)
		return MPR_UNSAFE;
	if (result == HSWEP_RCVEN_ERROR)
		return MPR_INCOMPLETE;
	bool windows = rcven_centers(c, r);
	memcpy(out->peak, c->report[r].peak, sizeof(out->peak));
	memcpy(out->width, c->report[r].width, sizeof(out->width));
	return windows ? MPR_COMPLETE : MPR_MISSED;
}

enum mpr_status hswep_measure_dqs(const struct hswep_rcven_config *config, unsigned int ch,
				unsigned int rank, const uint32_t mr[7], struct hswep_dqs_sweep *out)
{
	if (!out || !config || ch >= HSWEP_CHANNELS || !(config->channel_mask & (1u << ch)) ||
	    rank >= RCVEN_MAX_RANKS || rank >= config->channel[ch].ddrio.ranks)
		return MPR_INCOMPLETE;
	struct hswep_rcven_config one = *config;
	struct rcven_training t = { 0 };
	const uint32_t normal = RCVEN_REFRESH_STATE;

	one.channel_mask = 1u << ch;
	if (!rcven_setup(&t, &one, mr))
		return MPR_INCOMPLETE;
	if (!imc_write_checked(t.global + IMC_INIT_STATE, normal & ~IMC_REFRESH_ENABLE))
		return imc_write_checked(t.global + IMC_INIT_STATE, normal) ?
			MPR_INCOMPLETE : MPR_UNSAFE;
	return measure_dqs(&t, ch, rank, mr, normal, config->ubox_b0, out);
}

enum hswep_rcven_result hswep_train_receive_enable(
	const struct hswep_rcven_config *config, const uint32_t mr[7],
	struct hswep_trace_plan *trace, uint8_t aligned[HSWEP_CHANNELS])
{
	struct rcven_training t = { 0 };
	const uint32_t normal = RCVEN_REFRESH_STATE;
	if (!aligned || !rcven_setup(&t, config, mr))
		return HSWEP_RCVEN_ERROR;

	printk(BIOS_INFO, "IMC RCVEN start: channels=%x ranks=%u UBOX_B0=%08x\n",
	       t.mask, t.ranks, config->ubox_b0);
	if (!imc_write_checked(t.global + IMC_INIT_STATE, normal & ~IMC_REFRESH_ENABLE)) {
		if (!imc_write_checked(t.global + IMC_INIT_STATE, normal))
			return HSWEP_RCVEN_UNSAFE;
		return rcven_report_rejected("refresh-suspend", -1);
	}

	bool restored = true;
	bool complete = rcven_train_ranks(&t, mr, config->ubox_b0, trace, &restored);
	enum hswep_rcven_result result = rcven_finish(&t, mr[3], normal, complete, restored);
	if (result == HSWEP_RCVEN_UNSAFE)
		return result;
	/* On error, rcven_finish has rolled back every rank; no local result is accepted. */
	rcven_report_finished(&t, config->mts, result);
	if (result == HSWEP_RCVEN_ERROR)
		return result;

	/* Keep verbose reporting outside the refresh-off interval. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		const struct rcven_channel *c = &t.channel[ch];
		aligned[ch] = c->aligned;
		if (!(t.mask & (1u << ch)))
			continue;
		for (unsigned int r = 0; r < c->ddrio.ranks; r++) {
			const struct rcven_report *p = &c->report[r];
			if (CONFIG(HASWELL_EP_DIAGNOSTICS))
				training_debug_rcven(ch, r, c->aligned & (1u << r),
						     p->width, p->peak, ddrio_lanes(&c->ddrio));
			printk(BIOS_INFO, "IMC CH%u rank%u RCVEN samples=%u global_busy=%u "
			       "channel_pending=%u aligned=%u\n", ch, r, RCVEN_PHASES,
			       t.activity[r].global, t.activity[r].channel[ch], (c->aligned >> r) & 1);
			for (unsigned int i = 0; i < ddrio_lanes(&c->ddrio); i++)
				printk(BIOS_INFO, "CH%u rank%u byte%u peak=%u/%u center=%u/%u width=%u/%u\n",
				       ch, r, i, p->peak[i][0], p->peak[i][1],
				       p->center[i][0], p->center[i][1],
				       p->width[i][0], p->width[i][1]);
		}
	}
	return result;
}
