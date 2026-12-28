/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/cpu.h>
#include <arch/mmio.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <cpu/x86/msr.h>
#include <delay.h>
#include <timer.h>
#include "../ddr4_profile.h"
#include "../ddr_diag_menu.h"
#include "../raminit_internal.h"
#include "hooks.h"

#if CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)
static struct {
	volatile uint8_t *pcu;
	struct hswep_memory_caps caps;
	uint32_t capid4, capid5, uncore;
	uint8_t channels;
	bool rdimm, detail;
} ddr_menu_boot;
#endif

static void report_ddr4_rate_draft(const struct hswep_memory_caps *caps,
				   uint8_t channels, uint32_t uncore)
{
	struct hswep_ddr4_draft_module modules[HSWEP_CHANNELS];
	unsigned int n = 0;

	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		unsigned int seg, addr;
		if (!(channels & (1u << ch)))
			continue;
		const struct hswep_spd_endpoint *ep = hswep_diag_slot(ch, 0, &seg, &addr);
		if (!ep || (caps->capid3 & (1u << ch)))
			goto topology_error;
		modules[n++] = (struct hswep_ddr4_draft_module) { &ep->dimm, ep->raw, &ep->timings };
	}
	if (!n || n != hswep_spd_inventory()->count)
		goto topology_error;

	const bool rdimm = modules[0].dimm->dimm_type == SPD_DDR4_DIMM_TYPE_RDIMM;
	const struct hswep_ddr4_draft_limits limits = {
		.ceiling_mts = (caps->capid3 & (1u << (rdimm ? 13 : 14))) ? 0 :
			hswep_ddr4_oc_ceiling(caps->capid1, uncore),
		.max_cl = (caps->capid3 & (1u << 19)) ? 14 : 24,
		.rank_mask = 1u << (rdimm ? 2 : 1),
		.device_width_mask = 1u << (rdimm ? 0 : 1),
	};
	struct hswep_ddr4_draft draft;
	const enum hswep_ddr4_draft_status status =
		hswep_ddr4_calculate_draft(&limits, modules, n, &draft);

	if (status != HSWEP_DDR4_DRAFT_ONLY) {
		printk(BIOS_INFO, "DDR4 high-rate draft rejected: reason=%u; keeping %u MT/s\n",
		       status, hswep_spd_inventory()->candidate_mts);
		return;
	}

	const uint32_t *t = draft.timings.minimum;
	printk(BIOS_INFO, "DDR4-%u %s draft only: ratio=%u ref=%u tCK=%u ps "
	       "uncore min=%u required=%u; keeping %u MT/s\n",
	       draft.mts, rdimm ? "RDIMM" : "UDIMM", draft.ratio, draft.reference,
	       draft.timings.tck_ps, (uncore >> 8) & 0x7f, draft.uncore_min,
	       hswep_spd_inventory()->candidate_mts);
	printk(BIOS_INFO, "DDR4 draft CL=%u RCD=%u RP=%u RAS=%u RFC1=%u "
	       "CWL=%u MR2.CWL=%02x RCVEN RT=%u IO=%u 20C=%02x 11C=%08x\n",
	       draft.timings.cas, t[DDR4_TRCD], t[DDR4_TRP], t[DDR4_TRAS], t[DDR4_TRFC1],
	       draft.stock_cwl, draft.stock_mr2_cwl, draft.rcven_rt, draft.rcven_io,
	       draft.timing_20c, draft.ddrio_11c);
	if (rdimm)
		printk(BIOS_INFO, "DDR4 draft RCD-pending=%x\n", draft.rcd_policy_required);
	return;

topology_error:
	printk(BIOS_INFO, "DDR4 high-rate draft unavailable for this population\n");
}

#if CONFIG(HASWELL_EP_DDR4_2400_DRAFT)
static void report_ddr4_2400_draft(const struct hswep_memory_caps *caps,
				  uint8_t channels, uint8_t ch3_ranks,
				  uint32_t cpu_id, uint32_t uncore_lo)
{
	unsigned int seg, addr;
	const struct hswep_spd_endpoint *ep = hswep_diag_slot(3, 0, &seg, &addr);
	if (hswep_spd_inventory()->count != 1 || channels != (1u << 3) ||
	    ch3_ranks != 3 || !ep) {
		printk(BIOS_INFO, "DDR4-2400 draft rejected: topology; keeping %u MT/s\n",
		       hswep_spd_inventory()->candidate_mts);
		return;
	}

	struct hswep_ddr4_2400_draft draft;
	const enum hswep_ddr4_draft_status status = hswep_ddr4_2400_calculate(
		&ep->dimm, ep->raw, &ep->timings, cpu_id, caps->capid1, caps->capid3,
		uncore_lo, &draft);
	if (status != HSWEP_DDR4_DRAFT_ONLY) {
		printk(BIOS_INFO, "DDR4-2400 draft rejected: reason=%u; keeping %u MT/s\n",
		       status, hswep_spd_inventory()->candidate_mts);
		return;
	}

	printk(BIOS_INFO,
	       "DDR4-2400 draft only (not applied): ratio=%u ref=%u CL=%u CWL=%u 20C=%02x 11C=%08x; keeping %u MT/s\n",
	       draft.ratio, draft.reference, draft.timings.cas, draft.stock_cwl, draft.timing_20c,
	       draft.ddrio_11c, hswep_spd_inventory()->candidate_mts);
}

void hswep_diag_draft(const struct hswep_memory_caps *caps, const struct hswep_imc_geometry *plan)
{
	const uint32_t uncore = rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR).lo;
	if (plan->slot[3][0].rcd.valid)
		report_ddr4_2400_draft(caps, plan->channel_mask, plan->slot[3][0].rank_mask,
				       cpuid_eax(1), uncore);
	report_ddr4_rate_draft(caps, plan->channel_mask, uncore);
}
#endif

#if CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)
void hswep_diag_ddr_plan(unsigned int bus, uint32_t capid4, uint32_t capid5,
			 const struct hswep_imc_geometry *plan, const uint32_t mr[7])
{
	const unsigned int rate = hswep_spd_inventory()->candidate_mts;
	const unsigned int mask = plan->channel_mask;

	ddr_menu_boot.capid4 = capid4;
	ddr_menu_boot.capid5 = capid5;
	ddr_menu_boot.channels = mask;
	printk(BIOS_INFO, "Haswell-EP DDR selected before PCU request: %u MT/s MR2=%04x MR4=%04x\n",
	       rate, mr[2] & 0x3fff, mr[4] & 0x3fff);
	printk(BIOS_INFO,
	       "Haswell-EP DDR selector CPUID=%08x BUS=%02x "
	       "CAPID4=%08x CAPID5=%08x RATE=%u CH_MASK=%02x\n",
	       cpuid_eax(1), bus, capid4, capid5, rate, mask);
}

void hswep_diag_ddr_trained(volatile void *pcu, const struct hswep_memory_caps *caps,
			    uint32_t uncore, bool rdimm)
{
	ddr_menu_boot.pcu = pcu;
	ddr_menu_boot.caps = *caps;
	ddr_menu_boot.uncore = uncore;
	ddr_menu_boot.rdimm = rdimm;
}

static bool ddr_menu_show_pcu(bool detail)
{
	const uint32_t raw = read32(ddr_menu_boot.pcu + PCU_CLOCK_RAW);
	struct hswep_ddr_menu_pcu pcu;
	if (!hswep_ddr_menu_decode_pcu(raw, &pcu)) {
		printk(BIOS_INFO, "DDR MENU PCU unavailable; echo=not_sampled ck=unmeasured\n");
		return false;
	}
	printk(BIOS_INFO, "DDR MENU PCU raw=%08x ratio=%u ref=%u selected_mts=%u "
	       "echo=not_sampled ck=unmeasured\n", raw, pcu.ratio, pcu.reference,
	       hswep_spd_inventory()->candidate_mts);
	if (detail)
		printk(BIOS_INFO, "DDR MENU CAPID snapshot: 1=%08x 3=%08x 4=%08x 5=%08x\n",
		       ddr_menu_boot.caps.capid1, ddr_menu_boot.caps.capid3,
		       ddr_menu_boot.capid4, ddr_menu_boot.capid5);
	return true;
}

/* Haswell-EP iMC PMON fixed counter counts DRAM clocks. Sample the low
 * dword over a short interval, without resetting or unfreezing the box.
 */
static void measure_dram_clock(volatile uint8_t *csr, unsigned int ch)
{
	volatile void *ctl = csr + 0xf0;
	const uint32_t saved = read32(ctl);
	const uint32_t enable = 1u << 22;
	if (saved == UINT32_MAX) {
		printk(BIOS_INFO, "DDR MENU CH%u DRAM clock counter unavailable\n", ch);
		return;
	}
	if (!(saved & enable))
		write32(ctl, saved | enable);

	struct stopwatch sw;
	stopwatch_init(&sw);
	const uint32_t start = read32(csr + 0xd0);
	udelay(20000);
	const uint32_t ticks = read32(csr + 0xd0) - start;
	const unsigned int us = stopwatch_duration_usecs(&sw);
	if (!(saved & enable))
		write32(ctl, saved);
	if (us && ticks && ticks / us < 2500)
		printk(BIOS_INFO, "DDR MENU CH%u DRAM ticks=%u us=%u measured=%u MT/s\n",
		       ch, ticks, us, DIV_ROUND_CLOSEST(2u * ticks, us));
	else
		printk(BIOS_INFO, "DDR MENU CH%u DRAM clock counter unavailable\n", ch);
}

static bool ddr_menu_show_channel(unsigned int ch, bool detail)
{
	volatile uint8_t *csr = hswep_current_decoders()->csr[ch];
	if (!csr)
		return false;
	const uint32_t primary = read32(csr + HSWEP_TC_PRIMARY);
	const uint32_t refresh = read32(csr + HSWEP_TC_REFRESH);
	if (primary == UINT32_MAX || refresh == UINT32_MAX)
		return false;
	printk(BIOS_INFO, "DDR MENU IMC CH%u TC_PRIMARY=%08x TC_REFRESH=%08x\n",
	       ch, primary, refresh);
	if (detail) {
		const uint32_t secondary = read32(csr + HSWEP_TC_SECONDARY);
		const uint32_t bank_group = read32(csr + HSWEP_TC_BANK_GROUP);
		if (secondary == UINT32_MAX || bank_group == UINT32_MAX)
			return false;
		printk(BIOS_INFO, "DDR MENU IMC CH%u TC_SECONDARY=%08x TC_BANK_GROUP=%08x\n",
		       ch, secondary, bank_group);
		measure_dram_clock(csr, ch);
	}
	return true;
}

static bool ddr_menu_show_imc(bool detail)
{
	const uint32_t mode = read32(hswep_current_decoders()->imc + IMC_MCMTR);
	const uint32_t init = read32(hswep_current_decoders()->imc + IMC_INIT_STATE);
	if (mode == UINT32_MAX || init == UINT32_MAX)
		return false;
	printk(BIOS_INFO, "DDR MENU IMC selected_mts=%u ch=%02x rdimm=%u "
	       "MCMTR=%08x INIT=%08x\n", hswep_spd_inventory()->candidate_mts,
	       ddr_menu_boot.channels, ddr_menu_boot.rdimm, mode, init);
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if ((ddr_menu_boot.channels & (1u << ch)) && !ddr_menu_show_channel(ch, detail))
			return false;
	}
	return true;
}

static bool ddr_menu_inspect(enum hswep_ddr_menu_action action, bool detail)
{
	switch (action) {
	case HSWEP_DDR_MENU_PCU:
		return ddr_menu_show_pcu(detail);
	case HSWEP_DDR_MENU_IMC:
		return ddr_menu_show_imc(detail);
	case HSWEP_DDR_MENU_PLAN:
		report_ddr4_rate_draft(&ddr_menu_boot.caps, ddr_menu_boot.channels,
				       ddr_menu_boot.uncore);
		return true;
	default:
		return false;
	}
}

bool hswep_ddr_menu_command(enum hswep_ddr_menu_action action)
{
	const bool trained = hswep_map_phase() == MAP_DONE && ddr_menu_boot.pcu && hswep_current_decoders()->imc;
	if (!hswep_ddr_menu_dispatch(action, trained, &ddr_menu_boot.detail, ddr_menu_inspect)) {
		printk(BIOS_INFO, "DDR MENU command unavailable\n");
		return false;
	}
	if (action == HSWEP_DDR_MENU_TRACE_ON || action == HSWEP_DDR_MENU_TRACE_OFF)
		printk(BIOS_INFO, "DDR MENU detail trace=%s\n", ddr_menu_boot.detail ? "on" : "off");
	return true;
}
#endif
