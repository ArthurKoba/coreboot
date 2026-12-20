/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <console/console.h>
#include <delay.h>
#include <northbridge/intel/haswell/native_raminit/ranges.h>
#include <string.h>
#include "early_fabric.h"
#include "imc_snapshot.h"
#include "raminit.h"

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

/* Intel 330784-003, sections 2.1.2, 2.1.4 and 2.3.2. */
#define IMC_MCMTR 0x7c
#define IMC_INIT_STATE 0xb4
#define IMC_DDR4_MODE (1u << 14)
/* The pre-PHY controller configuration also sets bit 10. Its full
 * semantics are not documented by the available register description.
 */
#define IMC_DDR4_TRAINING_MODE (IMC_DDR4_MODE | (1u << 10))
#define IMC_RESET_IO (1u << 5)
#define IMC_DCLK_ENABLE (1u << 2)
#define DIMMMTR_DDR4_MODE (1u << 20)
#define DIMMMTR_POP (1u << 14)
#define DIMMMTR(slot) (0x80 + 4 * (slot))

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
#define PCU_CLOCK_RAW 0x98
#define PCU_CLOCK_RATIO_MASK 0x3fu
#define PCU_CLOCK_REFERENCE_MASK 0xf00u
#define HSWEP_PCU1_ID 0x2f998086u

/* Two transfers per clock at the 133 1/3 MHz reference. */
#define HSWEP_DDR_PERIOD_PS 15000u

static unsigned int mem_clock_ratio(unsigned int mts)
{
	switch (mts) {
	case 1333: return 10;
	case 1600: return 12;
	case 1866: return 14;
	case 2133: return 16;
	default: return 0;
	}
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
	/* Accept the reference's even 133 MHz ratios through DDR4-2400,
	 * including the earlier laboratory request of 8. Only the new
	 * request is limited by the selected SPD/DMFC profile.
	 */
	if (previous && (previous < 6 || previous > 18 || (previous & 1)))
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
	    read32(global + IMC_INIT_STATE) != IMC_RESET_IO ||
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
	const unsigned int required = DIV_ROUND_UP(mts, 200);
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

/* Per-channel timing CSR at 0x200. Field layout independently verified
 * against the reference MRC's SPD conversion and MR2 encoding. Preserve
 * fields outside the five primary timings.
 */
bool hswep_timing_candidate(const struct ddr4_spd_timings *spd, unsigned int mts,
			    uint64_t allowed_cas, struct ddr4_cycle_minima *out)
{
	return ddr4_timing_minima_ratio(spd, HSWEP_DDR_PERIOD_PS, mem_clock_ratio(mts),
					allowed_cas, 18000, out);
}

#define HSWEP_TC_PRIMARY 0x200
#define HSWEP_TC_PRIMARY_MASK 0xf9fffe1fu

bool hswep_primary_timing_value(const struct ddr4_cycle_minima *timings,
				unsigned int mts, uint32_t *value)
{
	unsigned int cwl;
	const unsigned int ratio = mem_clock_ratio(mts);

	switch (mts) {
	case 1333:
	case 1600:
		cwl = 9;
		break;
	case 1866:
		cwl = 10;
		break;
	case 2133:
		cwl = 11;
		break;
	default:
		return false;
	}
	if (!timings || !value || timings->tck_ps != DIV_ROUND_CLOSEST(HSWEP_DDR_PERIOD_PS, ratio) ||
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
	*value = rcd | ((uint32_t)timings->cas << 9) | (cwl << 14) |
		(ras << 19) | (rp << 27);
	return true;
}

/* Additional DDR4 timing fields recovered from the same controller
 * configuration path. Keep unrelated scheduler/power-policy fields intact.
 * Refresh remains disabled until JEDEC initialization has completed.
 */
#define HSWEP_TC_SECONDARY 0x204
#define HSWEP_TC_SECONDARY_MASK 0x1f3ff0f7u
#define HSWEP_TC_BANK_GROUP 0x2a0
#define HSWEP_TC_BANK_GROUP_MASK 0x07070f07u
#define HSWEP_TC_REFRESH 0x214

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

bool hswep_program_timings(const struct hswep_imc_config *config,
	volatile void *const csr[HSWEP_CHANNELS], unsigned int channel_mask,
	const struct ddr4_cycle_minima *timings, unsigned int mts)
{
	static const uint32_t ids[HSWEP_CHANNELS] = {
		0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086,
	};
	static const struct { unsigned int reg; uint32_t mask; } fields[] = {
		{ HSWEP_TC_PRIMARY, HSWEP_TC_PRIMARY_MASK },
		{ HSWEP_TC_SECONDARY, HSWEP_TC_SECONDARY_MASK },
		{ HSWEP_TC_BANK_GROUP, HSWEP_TC_BANK_GROUP_MASK },
		{ HSWEP_TC_REFRESH, UINT32_MAX },
	};
	uint32_t value[ARRAY_SIZE(fields)], target[HSWEP_CHANNELS][ARRAY_SIZE(fields)];

	if (!config || !config->global || ((uintptr_t)config->global & 0xfff) ||
	    !csr || !channel_mask || (channel_mask & ~0xfu) ||
	    !hswep_primary_timing_value(timings, mts, &value[0]) ||
	    !hswep_extended_timing_values(timings, mts, &value[1], &value[2], &value[3]) ||
	    read32(config->global) != HSWEP_IMC0_ID ||
	    read32((volatile uint8_t *)config->global + IMC_INIT_STATE) != 0x20 ||
	    read32((volatile uint8_t *)config->global + IMC_MCMTR) != IMC_DDR4_MODE)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		if (!base || ((uintptr_t)base & 0xfff) || read32(base) != ids[ch])
			return false;
		for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
			uint32_t old = read32(base + fields[i].reg);
			if (old == UINT32_MAX)
				return false;
			target[ch][i] = (old & ~fields[i].mask) | value[i];
		}
	}
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
			write32(base + fields[i].reg, target[ch][i]);
			uint32_t actual = read32(base + fields[i].reg);
			printk(BIOS_INFO, "IMC CH%u timing %03x %08x -> %08x\n", ch, fields[i].reg, target[ch][i], actual);
			if (actual == UINT32_MAX || ((actual ^ target[ch][i]) & fields[i].mask))
				return false;
		}
	}
	return true;
}

/* Initial common DDRIO profile of the observed Haswell-EP stepping.
 * 0x118: observed 1.2 V DDR4 setting (AAX99018 FFE1A7FD..FFE1A93A).
 * 0x11C: frequency-dependent fields (FFE1A942..FFE1AA36), calculated
 * from the CK frequency index, not from the reference ROM's 2400 MT/s.
 * 0x120: later family-0 DDR4 branch at FFE1AABD..FFE1AAF1.
 * 0x124/130/134: fixed DDR4 settings. These do not comprise a complete
 * electrical profile or establish PLL lock. Other fields remain intact.
 */
bool hswep_ddrio_common_init(volatile void *imc,
	volatile void *const pair[2], unsigned int mts)
{
	static const uint32_t ids[] = { HSWEP_DDRIO_PAIR0_ID, HSWEP_DDRIO_PAIR1_ID };
	static const uint16_t regs[] = { 0x114, 0x118, 0x11c, 0x120, 0x124, 0x128,
					0x130, 0x134, 0x138, 0x13c, 0x140, 0x12c };
	uint32_t before[2][ARRAY_SIZE(regs)], freq_ctl;
	switch (mts) {
	case 1333: freq_ctl = 0x08006ada; break;
	case 1600: freq_ctl = 0x080062b8; break;
	case 1866: freq_ctl = 0x08005e97; break;
	case 2133: freq_ctl = 0x08005a96; break;
	default: return false;
	}

	if (!imc || !pair || ((uintptr_t)imc & 0xfff) ||
	    read32(imc) != HSWEP_IMC0_ID ||
	    read32((volatile uint8_t *)imc + IMC_INIT_STATE) != IMC_DCLK_ENABLE ||
	    read32((volatile uint8_t *)imc + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE)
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
		if (before[p][1] || before[p][2] || before[p][3] ||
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
		{ 0x12c, 0x0057001e, 0x00ffffffu },
		{ 0x138, 0x064083f8, UINT32_MAX },
	};
	for (unsigned int p = 0; p < 2; p++)
		write32((volatile uint8_t *)pair[p] + 0x11c, freq_ctl);
	for (unsigned int i = 0; i < ARRAY_SIZE(fixed); i++)
		for (unsigned int p = 0; p < 2; p++)
			write32((volatile uint8_t *)pair[p] + fixed[i].reg, fixed[i].value);
	for (unsigned int p = 0; p < 2; p++)
		write32((volatile uint8_t *)pair[p] + 0x134, before[p][7] | 0x200);

	/* Initial 1DPC profile, family 0 stepping 2. The pair settings come
	 * from the x8 UDIMM profile and remain experimental for x4 RDIMMs.
	 * Preserve the pair-specific bit 14.
	 */
	static const struct { unsigned int reg, index; uint32_t mask, value; } common[] = {
		/* Qualified DDR4 command-mode branch (both bits set). */
		{ 0x128, 5, UINT32_MAX, 0x00011b00 },
		{ 0x13c, 9, ~0x4000u, 0x3fff84f0 },
		{ 0x140, 10, ~0xe40b3fffu | 0x240b0000u, 0x240b0000 },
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
bool hswep_start_ddrio_clock(volatile void *imc)
{
	volatile uint8_t *base = imc;
	if (!imc || ((uintptr_t)imc & 0xfff) || read32(base) != HSWEP_IMC0_ID ||
	    read32(base + IMC_MCMTR) != IMC_DDR4_MODE ||
	    read32(base + IMC_INIT_STATE) != IMC_RESET_IO)
		return false;
	uint32_t rcomp = read32(base + IMC_RCOMP_TIMER);
	if (rcomp == UINT32_MAX ||
	    (rcomp & (RCOMP_BUSY | RCOMP_START | RCOMP_MDLL_BYPASS)))
		return false;
	write32(base + IMC_MCMTR, IMC_DDR4_TRAINING_MODE);
	if (read32(base + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE)
		return false;
	write32(base + IMC_INIT_STATE, IMC_DCLK_ENABLE);
	udelay(20);
	uint32_t init = read32(base + IMC_INIT_STATE);
	printk(BIOS_INFO, "DDRIO reset/clock state: %08x\n", init);
	return init == IMC_DCLK_ENABLE;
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
	const unsigned int reg = calibrated ? 0x4a4 : 0x704;
	const uint32_t bits = calibrated ? 0x80000000u : 0x8821u;
	uint32_t old[HSWEP_CHANNELS];
	volatile uint8_t *global = imc;
	if (!imc || !csr || !mask || (mask & ~0xfu) ||
	    ((uintptr_t)imc & 0xfff) || read32(imc) != HSWEP_IMC0_ID ||
	    read32(global + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32(global + IMC_INIT_STATE) != IMC_DCLK_ENABLE)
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

bool hswep_prepare_ddrio(volatile void *imc)
{
	volatile uint8_t *base = imc;
	uint32_t rcomp, target;
	if (!imc || ((uintptr_t)imc & 0xfff) || read32(base) != HSWEP_IMC0_ID ||
	    read32(base + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32(base + IMC_INIT_STATE) != IMC_DCLK_ENABLE)
		return false;

	/* Start on the rising edge, then wait for the real completion flag.
	 * The single-HA reference sequence uses count 0xed0. Do not bypass
	 * the MDLL lock check or set the completion bit in software.
	 */
	rcomp = read32(base + IMC_RCOMP_TIMER);
	if (rcomp == UINT32_MAX || (rcomp & (RCOMP_BUSY | RCOMP_START |
	    RCOMP_MDLL_BYPASS | RCOMP_FIRST_DONE)))
		return false;
	target = (rcomp & ~(RCOMP_COUNT_MASK | RCOMP_FIRST_DONE)) | 0xed0;
	write32(base + IMC_RCOMP_TIMER, target);
	write32(base + IMC_RCOMP_TIMER, target | RCOMP_START);
	for (unsigned int i = 0; i < 200000; i++) {
		udelay(10);
		rcomp = read32(base + IMC_RCOMP_TIMER);
		if (rcomp == UINT32_MAX)
			return false;
		if ((rcomp & (RCOMP_BUSY | RCOMP_FIRST_DONE)) == RCOMP_FIRST_DONE) {
			write32(base + IMC_RCOMP_TIMER, rcomp & ~RCOMP_START);
			rcomp = read32(base + IMC_RCOMP_TIMER);
			printk(BIOS_INFO, "DDRIO first RCOMP completed: %08x\n", rcomp);
			return rcomp != UINT32_MAX &&
				(rcomp & (RCOMP_BUSY | RCOMP_START | RCOMP_FIRST_DONE)) == RCOMP_FIRST_DONE;
		}
	}
	printk(BIOS_ERR, "DDRIO RCOMP timeout: %08x\n", rcomp);
	return false;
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
	/* The command FIFO includes a six-bit field selected by the
	 * controller's two rank/CKE masks. Both supported cases use all ones:
	 * zero masks during RCW setup, or matching active rank masks.
	 */
	words[1] = (0x3ffu & ~(1u << rank)) | (op << 12) |
		(0x3fu << 24) | (parity << 31);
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

#define IMC_CS_OE_ENABLE 0x1e00u
#define IMC_DIMM_RESET_N (1u << 1)
#define IMC_REFRESH_ENABLE (1u << 3)
#define IMC_RAS_ID 0x2f718086u
#define IOSAV_GLOBAL_STATUS 0x200
#define IOSAV_CHANNEL_STATUS 0x204
#define IOSAV_CONTROL(ch) (0x208 + 4 * (ch))
#define IOSAV_CH_MODE 0x500
#define IOSAV_CH_COUNT 0x504
#define IOSAV_CH_INDEX 0x52c
#define IOSAV_CH_WORD0 0x530
#define IOSAV_CH_WORD1 0x534
#define IOSAV_CH_RANK 0x544
#define IOSAV_CKE_MASK 0x007f80ffu

static uint32_t iosav_rank_bits(unsigned int ranks)
{
	return ranks | (ranks << 15);
}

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
	const uint32_t cke = rank_ctl & IOSAV_CKE_MASK;
	/* RCWs are sent with CKE low, before enabling both rank masks. */
	if (rank_ctl == UINT32_MAX || !iosav_idle(ras) ||
	    (cke != iosav_rank_bits(1) && cke != iosav_rank_bits(3) &&
	     !(cke == 0 && (command >> 20) == 7)))
		return false;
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
	write32(csr + IOSAV_CH_WORD1, words[1]);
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
			printk(BIOS_DEBUG, "IMC CH%u JEDEC %08x ctl=%08x/%08x FIFO=%08x/%08x ready=%08x->%08x edge=%u\n",
			       ch, command, armed, launched, words[0], words[1], before, status, fresh);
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
	if (target->rank && target->rcd && target->rcd->mirrored)
		command = ddr4_mrs_mirror_pins(command);
	if (side_b)
		command ^= ((pattern ? 0xcu : 0xfu) << 20) | 0x2bf8;
	if (!pack_ddr4_command(target->rank, command >> 20, command & 0x3fff,
			       pattern ? 12 : 8, words))
		return false;
	return iosav_issue(ras, csr, ch, words, pattern ? 0x110000a5 : command, 6);
}

static bool iosav_mrs(volatile void *ras, volatile void *csr, unsigned int ch,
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
 * dual-rank RDIMM the controller enables both CKE bits between the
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
	unsigned int mts, const uint32_t mr[7])
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	static const uint8_t order[] = { 3, 6, 5, 4, 2, 1, 0 };
	uint32_t rank_ctl[HSWEP_CHANNELS], mr2_shadow[HSWEP_CHANNELS], words[2];
	if (!config || !config->global || !ras || !csr || !plan || !mr ||
	    ((uintptr_t)config->global & 0xfff) || ((uintptr_t)ras & 0xfff) ||
	    !plan->channel_mask || (plan->channel_mask & ~0xfu) ||
	    (mts != 1333 && mts != 1600 && mts != 1866 && mts != 2133) ||
	    read32(config->global) != HSWEP_IMC0_ID || read32(ras) != IMC_RAS_ID)
		return false;
	volatile uint8_t *global = config->global;
	if (read32(global + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32(global + IMC_INIT_STATE) != IMC_DCLK_ENABLE ||
	    (read32(global + IMC_RCOMP_TIMER) & (RCOMP_BUSY | RCOMP_START | RCOMP_FIRST_DONE))
		!= RCOMP_FIRST_DONE || !iosav_idle(ras))
		return false;

	for (unsigned int i = 0; i < 7; i++)
		if ((mr[i] >> 20) != i || !hswep_encode_ddr4_command(0, mr[i], words))
			return false;
	/* Preflight both channels before changing RESET# or the rank masks. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		const struct hswep_dimm_geometry *g = &plan->slot[ch][0];
		if (g->rcd.valid != plan->ecc || g->rank_mask != (g->rcd.valid ? 3 : 1) ||
		    (g->rcd.valid && (g->mtr & (3u << 7))) ||
		    plan->slot[ch][1].rank_mask || plan->slot[ch][2].rank_mask ||
		    !csr[ch] || ((uintptr_t)csr[ch] & 0xfff) || read32(csr[ch]) != ids[ch])
			return false;
		volatile uint8_t *base = csr[ch];
		rank_ctl[ch] = read32(base + IOSAV_CH_RANK);
		mr2_shadow[ch] = read32(base + 0x21c);
		if (rank_ctl[ch] == UINT32_MAX || mr2_shadow[ch] == UINT32_MAX ||
		    read32(base + 0x22c) == UINT32_MAX || read32(base + 0x230) == UINT32_MAX)
			return false;
	}

	/* RESET# low with CKE low, then release RESET# and wait tINIT3.
	 * The reference sets CS output enables and then both copies of the rank mask.
	 */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		volatile uint8_t *base = csr[ch];
		write32(base + IOSAV_CH_RANK, rank_ctl[ch] & ~IOSAV_CKE_MASK);
		if (read32(base + IOSAV_CH_RANK) & IOSAV_CKE_MASK)
			return false;
	}
	const uint32_t reset = IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE;
	write32(global + IMC_INIT_STATE, reset);
	if (read32(global + IMC_INIT_STATE) != reset)
		return false;
	udelay(200);
	write32(global + IMC_INIT_STATE, reset | IMC_DIMM_RESET_N);
	if (read32(global + IMC_INIT_STATE) != (reset | IMC_DIMM_RESET_N))
		return false;
	udelay(500);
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
		struct hswep_ddrio_feedback_config target = {
			.rcd = g->rcd.valid ? &g->rcd : NULL,
		};
		if (target.rcd && (!iosav_rcw(ras, base, ch, 0x9c) ||
				   !iosav_rcw(ras, base, ch, 0xd4 | (g->rcd.mirrored << 3))))
			return false;
		/* The controller retains MR0/MR2/MR5 separately from the IOSAV
		 * command FIFO. Initialize the documented mode payload here.
		 * Leave the MR2 shadow's module-policy fields unchanged.
		 * MR0's self-clearing DLL reset bit is not kept in the shadow.
		 */
		const uint32_t mr2_mask = 0x00ff003f;
		const uint32_t shadow2 = (mr2_shadow[ch] & ~mr2_mask) |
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
				/* Registered DDR4 Vref entry, latch, then exit. */
				if (order[i] != 6 || !target.rcd)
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
		}
		printk(BIOS_INFO, "IMC CH%u MR shadows: MR0=%08x MR2=%08x MR5=%08x\n",
		       ch, read32(base + 0x22c), read32(base + 0x21c), read32(base + 0x230));
	}
	write32(global + IMC_INIT_STATE, reset | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE);
	return read32(global + IMC_INIT_STATE) ==
		(reset | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE);
}

/* The single-HA lane selector places bytes 0..6 at a 0x200 stride in
 * the first DDRIO function, and bytes 7..8 in the next function.
 * The two feedback words correspond to the reference's low/high-nibble
 * selector groups. Include the check byte on the ECC profile.
 * These are raw training observations, not decoded MPR data.
 */
static bool ddrio_feedback_qualified(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch)
{
	static const uint32_t ids[HSWEP_CHANNELS][2] = {
		{ 0x2fbc8086, 0x2fbd8086 }, { 0x2fbe8086, 0x2fbf8086 },
		{ 0x2fb88086, 0x2fb98086 }, { 0x2fba8086, 0x2fbb8086 },
	};
	if (!ddrio || ch >= HSWEP_CHANNELS || ddrio->rank > (ddrio->rcd ? 1 : 0) ||
	    (ddrio->rcd && !ddrio->rcd->valid))
		return false;
	for (unsigned int i = 0; i < 2; i++)
		if (!ddrio->group[i] || ((uintptr_t)ddrio->group[i] & 0xfff) ||
		    read32(ddrio->group[i]) != ids[ch][i])
			return false;
	return true;
}

static unsigned int ddrio_lanes(const struct hswep_ddrio_feedback_config *ddrio)
{
	return ddrio->rcd ? HSWEP_MAX_LANES : HSWEP_DATA_BYTES;
}

static volatile uint8_t *ddrio_byte(const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int lane)
{
	return (volatile uint8_t *)ddrio->group[lane >= 7] + (lane % 7) * 0x200;
}

enum seed_action { SEED_PREFLIGHT, SEED_WRITE, SEED_VERIFY };

/* Each nibble has five per-rank words at a four-byte rank stride and
 * two shared words. The adjacent 0x2a8 counter must never be seeded.
 */
static bool ddrio_seed_lane(volatile uint8_t *base, bool dual_rank_x4,
			    enum seed_action action)
{
	static const struct { uint16_t offset; uint32_t value; } seeds[] = {
		{ 0x200, 0 }, { 0x220, 0 }, { 0x240, 0 },
		{ 0x260, 0x00208208 }, { 0x280, 0x0007bdef },
		{ 0x2a0, 0 }, { 0x2a4, 0 },
	};

	for (unsigned int n = 0; n < 2; n++) {
		for (unsigned int i = 0; i < ARRAY_SIZE(seeds); i++) {
			unsigned int offset = seeds[i].offset;
			unsigned int count = dual_rank_x4 && offset < 0x2a0 ? 2 : 1;
			uint32_t value = seeds[i].value;
			if (!dual_rank_x4 && n && offset == 0x280)
				value |= 1u << 20;
			for (unsigned int rank = 0; rank < count; rank++) {
				volatile uint8_t *reg = base + n * 0x100 + offset + rank * 4;
				if (action == SEED_WRITE) {
					write32(reg, value);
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
 * register contract, not captured trained lane values. Keep the optional
 * training-mode bits in 0x2ac unchanged until that mode is qualified.
 */
bool hswep_ddrio_lane_init(volatile void *imc,
	const struct hswep_ddrio_feedback_config ddrio[HSWEP_CHANNELS],
	unsigned int channel_mask, unsigned int receiver_ohms)
{
	const uint32_t termination = receiver_ohms == 50 ? 3 :
		receiver_ohms == 100 ? 1 : 0;
	const struct { uint16_t reg; uint32_t value; uint32_t mask; } fields[] = {
		{ 0x2f8, 0x0057001e, UINT32_MAX },
		{ 0x2e8, 0x00001000, UINT32_MAX },
		{ 0x2ec, 0x07efd000, UINT32_MAX },
		{ 0x2f0, 0x08000400, UINT32_MAX },
		{ 0x2f4, 0x42009e0f | (termination << 6), UINT32_MAX },
		/* Extended delay branch on this qualified DDR4 profile. */
		{ 0x2ac, 0x00067f84, UINT32_MAX },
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
	    !termination || !channel_mask || (channel_mask & ~0xfu) ||
	    read32(imc) != HSWEP_IMC0_ID ||
	    read32((volatile uint8_t *)imc + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32((volatile uint8_t *)imc + IMC_INIT_STATE) != IMC_DCLK_ENABLE)
		return false;

	/* Qualify every populated lane window before making any writes. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch)))
			continue;
		if (!ddrio_feedback_qualified(&ddrio[ch], ch))
			return false;
		volatile uint8_t *command = ddrio[ch].group[1];
		for (unsigned int i = 0; i < ARRAY_SIZE(ca); i++) {
			uint32_t old = read32(command + ca[i].source);
			if (old == UINT32_MAX || read32(command + ca[i].reg) == UINT32_MAX)
				return false;
			ca_target[ch][i] = (old & ca[i].keep) | ca[i].value;
		}
		for (unsigned int lane = 0; lane < ddrio_lanes(&ddrio[ch]); lane++) {
			volatile uint8_t *base = ddrio_byte(&ddrio[ch], lane);
			for (unsigned int i = 0; i < ARRAY_SIZE(fields); i++) {
				before[ch][lane][i] = read32(base + fields[i].reg);
				if (before[ch][lane][i] == UINT32_MAX)
					return false;
			}
			if (!ddrio_seed_lane(base, ddrio[ch].rcd != NULL, SEED_PREFLIGHT))
				return false;
		}
	}

	/* Establish the common byte-local profile and cold rank seeds. */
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
			ddrio_seed_lane(base, ddrio[ch].rcd != NULL, SEED_WRITE);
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
			if (!ddrio_seed_lane(base, ddrio[ch].rcd != NULL, SEED_VERIFY))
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
	if (read32(global + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32(global + IMC_INIT_STATE) !=
		(IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE) ||
	    !ddrio || (read32(channel + IOSAV_CH_RANK) & IOSAV_CKE_MASK) !=
		iosav_rank_bits(ddrio->rcd ? 3 : 1) ||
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
	printk(BIOS_INFO, "IMC CH%u MPR direct feedback differs=%u (not a data pass)\n",
	       ch, !!memcmp(direct[0], direct[1], size));
	printk(BIOS_INFO, "IMC CH%u MPR raw feedback differs=%u (not a data pass)\n",
	       ch, !!memcmp(observed[0], observed[1], size));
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
#define RCVEN_RANK_RT		0x80
#define RCVEN_RANK_IO		0x8c
#define RCVEN_IO_COMP		0x90

/* Reuse the client's common range finder. Start just after a failing sample
 * so that a passing interval crossing phase zero is contiguous. A constant
 * high counter is not a phase-dependent observation.
 */
bool hswep_rcven_window(const uint32_t pass[4], uint16_t *center, uint16_t *width)
{
	if (!pass || !center || !width)
		return false;

	unsigned int first;
	for (first = 0; first < RCVEN_PHASES; first++)
		if (!(pass[first / 32] & (1u << (first % 32))))
			break;
	if (first == RCVEN_PHASES)
		return false;

	struct linear_train_data range;
	const unsigned int start = first + 1;
	for (unsigned int p = start; p < start + RCVEN_PHASES; p++) {
		unsigned int phase = p % RCVEN_PHASES;
		linear_record_pass(&range, pass[phase / 32] & (1u << (phase % 32)),
				   p, start, 1);
	}
	if (range_width(range.largest) < 4)
		return false;
	*center = range_center(range.largest) % RCVEN_PHASES;
	*width = range_width(range.largest);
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

struct rcven_register {
	volatile uint8_t *base;
	unsigned int offset;
	uint32_t value;
	uint32_t mask;
	uint32_t saved;
};

/* The workload is the receive-enable read sequence, rather than a stream
 * of software-issued single READ commands. Its raw register layout is
 * distinct from the IOSAV command FIFO. RAS offsets have per-channel strides.
 * Retain the rank and receiver settings only after successful alignment.
 */
static bool rcven_save_registers(struct rcven_register *regs, size_t count)
{
	for (size_t i = 0; i < count; i++) {
		regs[i].saved = read32(regs[i].base + regs[i].offset);
		if (regs[i].saved == UINT32_MAX) {
			printk(BIOS_ERR, "RCVEN CSR inaccessible: %p+%03x\n",
			       regs[i].base, regs[i].offset);
			return false;
		}
	}
	return true;
}

static bool rcven_apply_registers(struct rcven_register *regs, size_t count,
				  unsigned int ch)
{
	bool ok = true;
	for (size_t i = 0; i < count; i++) {
		uint32_t target = (regs[i].saved & ~regs[i].mask) | regs[i].value;
		write32(regs[i].base + regs[i].offset, target);
		uint32_t actual = read32(regs[i].base + regs[i].offset);
		if (actual == UINT32_MAX || ((actual ^ target) & regs[i].mask)) {
			printk(BIOS_ERR, "IMC CH%u RCVEN CSR %p+%03x %08x -> %08x\n",
			       ch, regs[i].base, regs[i].offset, target, actual);
			ok = false;
		}
	}
	return ok;
}

static bool rcven_restore_registers(const struct rcven_register *regs, size_t count)
{
	bool ok = true;

	while (count) {
		const struct rcven_register *r = &regs[--count];
		write32(r->base + r->offset, r->saved);
		uint32_t actual = read32(r->base + r->offset);
		if (actual == UINT32_MAX || ((actual ^ r->saved) & r->mask))
			ok = false;
	}
	return ok;
}


static bool rcven_run(volatile uint8_t *global, volatile uint8_t *ras, unsigned int ch,
		       unsigned int *observed_edges)
{
	if (!iosav_idle(ras))
		return false;
	const uint32_t init = read32(global + IMC_INIT_STATE);
	if (init != (IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE | IMC_DIMM_RESET_N))
		return false;

	/* Reset the DDRIO measurement state before each read sequence, keeping
	 * DIMM reset and clock state unchanged; refresh is suspended.
	 */
	write32(global + IMC_INIT_STATE, init | IMC_RESET_IO);
	udelay(20);
	write32(global + IMC_INIT_STATE, init);
	udelay(20);
	if (read32(global + IMC_INIT_STATE) != init)
		return false;

	const uint32_t ready_bit = 1u << (16 + ch);
	uint32_t start = read32(ras + IOSAV_GLOBAL_STATUS);
	uint32_t before = read32(ras + IOSAV_CHANNEL_STATUS);
	if (start == UINT32_MAX || before == UINT32_MAX || (start & 5))
		return false;
	write32(ras + IOSAV_GLOBAL_STATUS, start | 5);
	uint32_t status = read32(ras + IOSAV_GLOBAL_STATUS);
	uint32_t done = read32(ras + IOSAV_CHANNEL_STATUS);
	if (status == UINT32_MAX || done == UINT32_MAX)
		return false;
	bool edge = (status & 5) || !(done & ready_bit);
	/* A short hardware sequence may complete before the first read.
	 * Track observed activity separately from an idle acknowledgement.
	 */
	for (unsigned int i = 0; i < 1000; i++) {
		udelay(1);
		status = read32(ras + IOSAV_GLOBAL_STATUS);
		done = read32(ras + IOSAV_CHANNEL_STATUS);
		if (status == UINT32_MAX || done == UINT32_MAX)
			break;
		edge = edge || (status & 5) || !(done & ready_bit);
		if (!(status & 5) && (done & ready_bit)) {
			if (edge)
				(*observed_edges)++;
			return true;
		}
	}
	printk(BIOS_ERR, "IMC CH%u RCVEN timeout: global=%08x ready=%08x ctl=%08x seq=%08x/%08x init=%08x\n",
	       ch, status, done, read32(ras + IOSAV_CONTROL(ch)),
	       read32(ras + 0x310 + 0x50 * ch),
	       read32(ras + 0x318 + 0x50 * ch),
	       read32(global + IMC_INIT_STATE));

	/* The controller supports stopping the repeated workload via bit 1
	 * of the global control. Do not treat cancellation as measurement
	 * completion. Only restore the PHY/MRs after the engine is idle.
	 */
	if (status != UINT32_MAX && (status & 5)) {
		write32(ras + IOSAV_GLOBAL_STATUS, status | 2);
		for (unsigned int i = 0; i < 1000; i++) {
			udelay(1);
			if (iosav_idle(ras)) {
				printk(BIOS_INFO, "IMC CH%u RCVEN workload stopped\n", ch);
				break;
			}
		}
	}
	return false;
}

enum hswep_rcven_result hswep_train_receive_enable(
	const struct hswep_imc_config *config, volatile void *ras,
	volatile void *csr, volatile void *aux, const struct hswep_ddrio_feedback_config *ddrio,
	unsigned int ch, unsigned int mts, const uint32_t mr[7], struct hswep_trace_plan *trace)
{
	static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
	volatile uint8_t *channel = csr;
	volatile uint8_t *rank = aux;
	uint32_t delay_saved[HSWEP_MAX_LANES][2], pass[HSWEP_MAX_LANES][2][4] = { 0 };
	uint16_t delay[HSWEP_MAX_LANES][2], peaks[HSWEP_MAX_LANES][2] = { 0 };
	uint16_t counter[HSWEP_MAX_LANES][2];
	struct ddrio_capture_state saved;
	enum hswep_rcven_result result = HSWEP_RCVEN_ERROR;
	bool modified = false;

	if (!config || !config->global || !ras || !csr || !aux || !mr ||
	    ch >= HSWEP_CHANNELS || ((uintptr_t)config->global & 0xfff) ||
	    ((uintptr_t)ras & 0xfff) || ((uintptr_t)csr & 0xfff) || ((uintptr_t)aux & 0xfff) ||
	    read32(config->global) != HSWEP_IMC0_ID || read32(ras) != IMC_RAS_ID ||
	    read32(csr) != ids[ch] || read32(aux) != ids[ch] + 0x20000 ||
	    (mts != 1333 && mts != 1600 && mts != 1866 && mts != 2133) ||
	    (mr[3] >> 20) != 3 || (mr[3] & 4) || (mr[4] >> 20) != 4 ||
	    (mr[4] & (1u << 10)))
		return HSWEP_RCVEN_ERROR;
	volatile uint8_t *global = config->global;
	if (read32(global + IMC_MCMTR) != IMC_DDR4_TRAINING_MODE ||
	    read32(global + IMC_INIT_STATE) !=
		(IMC_CS_OE_ENABLE | IMC_DCLK_ENABLE | IMC_DIMM_RESET_N | IMC_REFRESH_ENABLE) ||
	    !ddrio || (read32(channel + IOSAV_CH_RANK) & IOSAV_CKE_MASK) !=
		iosav_rank_bits(ddrio->rcd ? 3 : 1) ||
	    !iosav_idle(ras) || !ddrio_capture_save(ddrio, ch, &saved))
		return HSWEP_RCVEN_ERROR;

	/* Cold rank seed for the supported frequency indices <= DDR4-2133.
	 * The initial RT and IO values are not trained roundtrip latencies.
	 */
	unsigned int rt = 0x49, io = 4;
	const unsigned int rt_shift = 8 * ddrio->rank;
	const unsigned int io_shift = 4 * ddrio->rank;
	struct rcven_register latency[] = {
		{ rank, RCVEN_RANK_RT, rt << rt_shift, 0xffu << rt_shift },
		{ rank, RCVEN_RANK_IO, io << io_shift, 0xfu << io_shift },
		/* Extended delay mode adds two ticks to the channel seed. */
		{ rank, RCVEN_IO_COMP, ch < 2 ? 0x10 : 0x11, 0xff },
	};
	struct rcven_register setup[] = {
		/* Entry settings precede the workload configuration. */
		{ ras, 0x2ac + 4 * ch, ddrio->rank, UINT32_MAX },
		{ ras, 0x450 + 4 * ch, 0, UINT32_MAX },
		{ channel, 0x204, 4, 7 },
		{ channel, 0x540, 0x80000000, 0x80000000 },
		{ ras, 0x310 + 0x50 * ch, 0x04100488, UINT32_MAX },
		{ ras, 0x318 + 0x50 * ch, 0x04000488, UINT32_MAX },
		{ ras, 0x23c + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x468 + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x24c + 4 * ch, 0x04001ff8, UINT32_MAX },
		{ ras, 0x478 + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x26c + 4 * ch, 0, UINT32_MAX },
		{ ras, 0x27c + 8 * ch, 0x2001, UINT32_MAX },
		{ ras, 0x280 + 8 * ch, 4, UINT32_MAX },
		{ channel, 0x4a0, 0x00090004, UINT32_MAX },
		{ channel, 0x548, 0xffff0001, UINT32_MAX },
		{ channel, 0x54c, 0, UINT32_MAX },
		{ channel, 0x550, 0, UINT32_MAX },
		/* Mask the check byte only when the channel has no ECC lane. */
		{ channel, 0x554, ddrio_lanes(ddrio) == HSWEP_DATA_BYTES ? 0xff : 0, UINT32_MAX },
		{ rank, 0x534, 0x8092, UINT32_MAX },
		{ rank, 0x524, 0, UINT32_MAX },
		/* The seed words are 24-bit values on this stepping. */
		{ rank, 0x50c, 0x00a10ca1, 0x00ffffff },
		{ rank, 0x510, 0x00ad0a1e, 0x00ffffff },
		{ rank, 0x514, 0x00ef0d08, 0x00ffffff },
		{ rank, 0x518, 0x00a10ca1, 0x00ffffff },
		{ rank, 0x51c, 0x00ad0a1e, 0x00ffffff },
		{ rank, 0x520, 0x00ef0d08, 0x00ffffff },
	};
	uint32_t controls[HSWEP_CHANNELS], mode = read32(channel + IOSAV_CH_MODE);
	if (mode == UINT32_MAX || !rcven_save_registers(latency, ARRAY_SIZE(latency)) ||
	    !rcven_save_registers(setup, ARRAY_SIZE(setup)))
		return HSWEP_RCVEN_ERROR;
	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++) {
		controls[i] = read32((volatile uint8_t *)ras + IOSAV_CONTROL(i));
		if (controls[i] == UINT32_MAX || (controls[i] & 1))
			return HSWEP_RCVEN_ERROR;
	}
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
		for (unsigned int n = 0; n < 2; n++) {
			delay_saved[lane][n] = read32(rcven_delay_reg(ddrio, lane, n));
			if (delay_saved[lane][n] == UINT32_MAX)
				return HSWEP_RCVEN_ERROR;
		}

	/* RCVEN executes before periodic refresh is enabled in the reference
	 * sequence. Suspend refresh for the bounded measurement, and resume
	 * it after leaving the training modes and stopping IOSAV.
	 */
	const uint32_t normal_init = read32(global + IMC_INIT_STATE);
	const uint32_t training_init = normal_init & ~IMC_REFRESH_ENABLE;
	write32(global + IMC_INIT_STATE, training_init);
	if (read32(global + IMC_INIT_STATE) != training_init) {
		write32(global + IMC_INIT_STATE, normal_init);
		return HSWEP_RCVEN_ERROR;
	}
	/* Use the DDR4 MPR test pattern and the read-preamble training mode.
	 * The existing JEDEC command encoder and transport handle entry and exit.
	 */
	/* Write the test pattern on each side separately. Exit MPR on A
	 * while loading B, then re-enable A for simultaneous reads.
	 */
	if (!iosav_side(ras, csr, ch, ddrio, mr[3] | 4, false, false))
		goto cleanup;
	udelay(1);
	if (!iosav_side(ras, csr, ch, ddrio, 0xa5, false, true))
		goto cleanup;
	udelay(1);
	if (ddrio->rcd) {
		if (!iosav_side(ras, csr, ch, ddrio, mr[3], false, false) ||
		    !iosav_side(ras, csr, ch, ddrio, mr[3] | 4, true, false) ||
		    !iosav_side(ras, csr, ch, ddrio, 0xa5, true, true) ||
		    !iosav_side(ras, csr, ch, ddrio, mr[3] | 4, false, false))
			goto cleanup;
		udelay(1);
	}
	if (!iosav_mrs(ras, csr, ch, ddrio, mr[4] | (1u << 10)))
		goto cleanup;
	udelay(1);

	modified = true;
	const unsigned int entry_regs = 4;
	if (!rcven_apply_registers(latency, ARRAY_SIZE(latency), ch) ||
	    !rcven_apply_registers(setup, entry_regs, ch))
		goto cleanup;
	if (!ddrio_capture_mode(ddrio, ch, &saved, 0x02000004, 0x40))
		goto cleanup;

	/* The stepping-2 receive-enable workload uses repeat field 7 and
	 * read sequence mode. Select a single physical rank in the IOSAV rank map.
	 */
	volatile uint8_t *ras_base = ras;
	for (unsigned int i = 0; i < HSWEP_CHANNELS; i++)
		write32(ras_base + IOSAV_CONTROL(i), i == ch ? 0x01089d80 : 0);
	write32(ras_base + IOSAV_CONTROL(ch), 0x01089d84);
	if ((read32(ras_base + IOSAV_CONTROL(ch)) & ~4u) != 0x01089d80 ||
	    !rcven_apply_registers(setup + entry_regs, ARRAY_SIZE(setup) - entry_regs, ch))
		goto cleanup;
	printk(BIOS_INFO, "IMC CH%u RCVEN workload configured: MCMTR=%08x INIT=%08x RT=%u IO=%u\n",
	       ch, read32(global + IMC_MCMTR), read32(global + IMC_INIT_STATE), rt, io);

	/* Only requested observations are retained in CAR. No UART wait
	 * or printing is needed for the capture while refresh is suspended.
	 */
	const struct hswep_training_windows snapshot = {
		.global = global, .ras = ras, .channel = csr, .aux = aux,
		.group = { ddrio->group[0], ddrio->group[1] },
	};
	hswep_trace_capture(trace, HSWEP_TRACE_RCVEN_BEFORE, &snapshot, ch);
	unsigned int observed_edges = 0;
	for (unsigned int p = 0; p < RCVEN_PHASES; p++) {
		for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
			for (unsigned int n = 0; n < 2; n++)
				delay[lane][n] = p;
		if (!rcven_program_delays(ddrio, delay_saved, delay) ||
		    !rcven_run(global, ras, ch, &observed_edges) || !rcven_read_counters(ddrio, counter))
			goto cleanup;
		if (p == 0)
			hswep_trace_capture(trace, HSWEP_TRACE_RCVEN_FIRST, &snapshot, ch);
		for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
			for (unsigned int n = 0; n < 2; n++) {
				peaks[lane][n] = MAX(peaks[lane][n], counter[lane][n]);
				if (counter[lane][n] >= RCVEN_THRESHOLD)
					pass[lane][n][p / 32] |= 1u << (p % 32);
			}
	}
	hswep_trace_capture(trace, HSWEP_TRACE_RCVEN_AFTER, &snapshot, ch);
	printk(BIOS_INFO, "IMC CH%u RCVEN phase sweep complete: samples=%u observed_edges=%u\n",
	       ch, RCVEN_PHASES, observed_edges);
	bool windows_ok = true;
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
		uint16_t width[2] = { 0 };
		for (unsigned int n = 0; n < 2; n++) {
			delay[lane][n] = 0;
			if (!hswep_rcven_window(pass[lane][n], &delay[lane][n], &width[n]))
				windows_ok = false;
		}
		printk(BIOS_INFO, "IMC CH%u RCVEN byte%u peak=%u/%u center=%u/%u width=%u/%u\n",
		       ch, lane, peaks[lane][0], peaks[lane][1], delay[lane][0], delay[lane][1],
		       width[0], width[1]);
	}
	if (!windows_ok)
		goto missed;
	if (!rcven_program_delays(ddrio, delay_saved, delay))
		goto cleanup;

	/* Walk from the detected DQS high windows toward the preamble.
	 * Shift the rank RT latency when all lanes are high, or compensate
	 * individual early lanes using the rank IO latency and full periods.
	 */
	bool preamble = false;
	for (unsigned int attempt = 0; attempt < 48; attempt++) {
		if (!rcven_run(global, ras, ch, &observed_edges) || !rcven_read_counters(ddrio, counter))
			goto cleanup;
		unsigned int low = 0;
		for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
			for (unsigned int n = 0; n < 2; n++) {
				/* Recheck the selected center before moving the rank
				 * latency. A disappearing measurement is not a preamble.
				 */
				if (!attempt && counter[lane][n] < RCVEN_THRESHOLD) {
					printk(BIOS_ERR, "IMC CH%u RCVEN center not repeatable: byte%u/%u=%u\n",
					       ch, lane, n, counter[lane][n]);
					goto missed;
				}
				if (!counter[lane][n])
					low |= 1u << (2 * lane + n);
			}
		if (low == (1u << (2 * ddrio_lanes(ddrio))) - 1) {
			preamble = true;
			break;
		}
		if (!low) {
			if (rt < 2)
				goto missed;
			rt -= 2;
			latency[0].value = rt << rt_shift;
			if (!rcven_apply_registers(&latency[0], 1, ch))
				goto cleanup;
		} else {
			if (io > 13)
				goto missed;
			io += 2;
			latency[1].value = io << io_shift;
			if (!rcven_apply_registers(&latency[1], 1, ch))
				goto cleanup;
			for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
				for (unsigned int n = 0; n < 2; n++)
					if (low & (1u << (2 * lane + n)))
						delay[lane][n] += RCVEN_PHASES;
			if (!rcven_program_delays(ddrio, delay_saved, delay))
				goto cleanup;
		}
	}
	if (!preamble)
		goto missed;
	for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++)
		for (unsigned int n = 0; n < 2; n++) {
			delay[lane][n] += 32;
			if (delay[lane][n] / 64 > 2)
				goto missed;
		}
	if (rcven_program_delays(ddrio, delay_saved, delay))
		result = HSWEP_RCVEN_ALIGNED;
	goto cleanup;

missed:
	result = HSWEP_RCVEN_MISSED;
cleanup:
	if (!iosav_idle(ras)) {
		printk(BIOS_ERR, "IMC CH%u RCVEN stopped with IOSAV still busy\n", ch);
		return HSWEP_RCVEN_ERROR;
	}
	bool restored = true;
	if (modified) {
		for (unsigned int i = 0; i < HSWEP_CHANNELS; i++) {
			volatile uint8_t *reg = (volatile uint8_t *)ras + IOSAV_CONTROL(i);
			write32(reg, controls[i]);
			if (read32(reg) != controls[i])
				restored = false;
		}
		restored = rcven_restore_registers(setup, ARRAY_SIZE(setup)) && restored;
		restored = ddrio_capture_restore(ddrio, ch, &saved) && restored;
	}
	bool mr4_restored = iosav_mrs(ras, csr, ch, ddrio, mr[4]);
	udelay(1);
	bool mr3_restored = iosav_idle(ras) && iosav_mrs(ras, csr, ch, ddrio, mr[3]);
	udelay(1);
	if (!iosav_idle(ras)) {
		printk(BIOS_ERR, "IMC CH%u rank%u IOSAV busy on exit\n", ch, ddrio->rank);
		return HSWEP_RCVEN_ERROR;
	}
	write32(channel + IOSAV_CH_MODE, mode);
	if (read32(channel + IOSAV_CH_MODE) != mode || !mr4_restored || !mr3_restored)
		restored = false;
	write32(global + IMC_INIT_STATE, normal_init);
	if (read32(global + IMC_INIT_STATE) != normal_init)
		restored = false;
	if (modified && (result != HSWEP_RCVEN_ALIGNED || !restored)) {
		restored = rcven_restore_registers(latency, ARRAY_SIZE(latency)) && restored;
		for (unsigned int lane = 0; lane < ddrio_lanes(ddrio); lane++) {
			for (unsigned int n = 0; n < 2; n++) {
				volatile uint8_t *reg = rcven_delay_reg(ddrio, lane, n);
				write32(reg, delay_saved[lane][n]);
				if (read32(reg) != delay_saved[lane][n])
					restored = false;
			}
		}
	}
	if (!restored) {
		printk(BIOS_ERR, "IMC CH%u rank%u RCVEN cleanup failed\n", ch, ddrio->rank);
		return HSWEP_RCVEN_ERROR;
	}
	if (result == HSWEP_RCVEN_ALIGNED)
		printk(BIOS_INFO, "IMC CH%u rank%u receive-enable aligned: RT=%u IO=%u\n",
		       ch, ddrio->rank, rt, io);
	else
		printk(BIOS_ERR, "IMC CH%u rank%u RCVEN %s, restored\n", ch, ddrio->rank,
		       result == HSWEP_RCVEN_MISSED ? "alignment missed" : "controller error");
	return result;
}
