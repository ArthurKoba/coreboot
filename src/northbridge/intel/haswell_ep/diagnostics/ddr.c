/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/cpu.h>
#include <arch/mmio.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <cpu/x86/msr.h>
#include "../ddr4_profile.h"
#include "../ddr_diag_menu.h"
#include "../raminit_internal.h"
#include "hooks.h"

#if CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)
static struct {
	volatile uint8_t *pcu;
	struct hswep_memory_caps caps;
	uint32_t cpu_id, capid4, capid5, uncore;
	uint8_t channels, ch3_ranks;
	bool rdimm, detail;
} ddr_menu_boot;
#endif

#if CONFIG(HASWELL_EP_DDR4_2400_DRAFT)
static unsigned int ddr4_draft_ceiling(const struct hswep_memory_caps *caps)
{
	const uint32_t limit = rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR).lo;
	const unsigned int min = (limit >> 8) & 0x7f;
	const unsigned int max = limit & 0x7f;

	/* Board/IMC research policy, never a request to change the uncore. */
	if (((caps->capid1 >> 26) & 0xf) != 8 || (caps->capid3 & (1u << 13)) ||
	    limit == UINT32_MAX || min > max || min < 12)
		return 0;
	return min >= 14 ? 2666 : 2400;
}

static unsigned int collect_draft_modules(const struct hswep_imc_geometry *plan,
					  struct hswep_ddr4_draft_module *modules,
					  unsigned int capacity)
{
	unsigned int n = 0;
	/* Resolve the electrical endpoint using the board's DIMM mapping. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		unsigned int seg, addr;
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		const struct hswep_spd_endpoint *ep = hswep_diag_slot(ch, 0, &seg, &addr);
		if (!ep || n == capacity || plan->slot[ch][0].rank_mask != 3)
			return 0;
		modules[n++] = (struct hswep_ddr4_draft_module) { &ep->dimm, ep->raw, &ep->timings };
	}
	return n == hswep_spd_inventory()->count ? n : 0;
}

static void report_ddr4_rate_draft(const struct hswep_memory_caps *caps,
				  const struct hswep_imc_geometry *plan)
{
	/* Native board policy currently supports x4, 2R RDIMMs at 1DPC.
	 * The common calculator does not impose that topology on other callers.
	 */
	const struct hswep_ddr4_draft_limits limits = {
		.ceiling_mts = ddr4_draft_ceiling(caps),
		.max_cl = (caps->capid3 & (1u << 19)) ? 14 : 24,
		.rank_mask = 1u << 2,
		.device_width_mask = 1u << 0,
	};
	struct hswep_ddr4_draft_module modules[2];
	const unsigned int n = collect_draft_modules(plan, modules, ARRAY_SIZE(modules));
	struct hswep_ddr4_draft draft;
	const enum hswep_ddr4_draft_status status =
		hswep_ddr4_calculate_draft(&limits, modules, n, &draft);

	if (status != HSWEP_DDR4_DRAFT_ONLY) {
		printk(BIOS_INFO, "DDR4 high-rate draft rejected: reason=%u; keeping %u MT/s\n",
		       status, hswep_spd_inventory()->candidate_mts);
		return;
	}

	printk(BIOS_INFO,
	       "DDR4-%u draft only (not applied): ratio=%u ref=%u CL=%u CWL=%u 20C=%02x "
	       "11C=%08x RCD-pending=%x; keeping %u MT/s\n",
	       draft.mts, draft.ratio, draft.reference, draft.timings.cas, draft.stock_cwl,
	       draft.timing_20c, draft.ddrio_11c, draft.rcd_policy_required, hswep_spd_inventory()->candidate_mts);
}
#endif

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

#if CONFIG(HASWELL_EP_DDR4_2400_DRAFT)
void hswep_diag_draft(const struct hswep_memory_caps *caps, const struct hswep_imc_geometry *plan)
{
	report_ddr4_2400_draft(caps, plan->channel_mask, plan->slot[3][0].rank_mask,
			       cpuid_eax(1), rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR).lo);
	report_ddr4_rate_draft(caps, plan);
}
#endif

#if CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)
static int predict_ddrio_column(uint32_t capid)
{
	if (capid == UINT32_MAX)
		return -1;
	const int code = (capid >> 6) & 3;

	return code < 2 ? 2 - code : 0;
}

void hswep_diag_ddr_plan(unsigned int bus, uint32_t capid4, uint32_t capid5,
			 const struct hswep_imc_geometry *plan, const uint32_t mr[7])
{
	const unsigned int rate = hswep_spd_inventory()->candidate_mts;
	const unsigned int mask = plan->channel_mask;

	ddr_menu_boot.cpu_id = cpuid_eax(1);
	ddr_menu_boot.capid4 = capid4;
	ddr_menu_boot.capid5 = capid5;
	ddr_menu_boot.channels = mask;
	ddr_menu_boot.ch3_ranks = plan->slot[3][0].rank_mask;
	printk(BIOS_INFO, "Haswell-EP DDR research plan only: %u MT/s MR2=%04x MR4=%04x\n",
	       rate, mr[2] & 0x3fff, mr[4] & 0x3fff);
	/* Stock class 0 discards bit 8, so both offline estimates use [7:6].
	 * These predictions are not passed into the DDRIO programming path.
	 */
	printk(BIOS_INFO,
	       "Haswell-EP DDR selector prediction only: CPUID=%08x BUS=%02x "
	       "CAPID4=%08x CAPID5=%08x RATE=%u CH_MASK=%02x PORT_COL=%d STOCK_CLASS0_COL=%d\n",
	       cpuid_eax(1), bus, capid4, capid5, rate, mask,
	       predict_ddrio_column(capid4), predict_ddrio_column(capid5));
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

static bool ddr_menu_show_channel(unsigned int ch, bool detail)
{
	const volatile uint8_t *csr = hswep_current_decoders()->csr[ch];
	if (!csr)
		return false;
	const uint32_t primary = read32(csr + HSWEP_TC_PRIMARY);
	const uint32_t refresh = read32(csr + HSWEP_TC_REFRESH);
	if (primary == UINT32_MAX || refresh == UINT32_MAX)
		return false;
	printk(BIOS_INFO, "DDR MENU IMC CH%u TC_PRIMARY=%08x TC_REFRESH=%08x ck=unmeasured\n",
	       ch, primary, refresh);
	if (detail) {
		const uint32_t secondary = read32(csr + HSWEP_TC_SECONDARY);
		const uint32_t bank_group = read32(csr + HSWEP_TC_BANK_GROUP);
		if (secondary == UINT32_MAX || bank_group == UINT32_MAX)
			return false;
		printk(BIOS_INFO, "DDR MENU IMC CH%u TC_SECONDARY=%08x TC_BANK_GROUP=%08x\n",
		       ch, secondary, bank_group);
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
	       "MCMTR=%08x INIT=%08x ck=unmeasured\n", hswep_spd_inventory()->candidate_mts,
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
		report_ddr4_2400_draft(&ddr_menu_boot.caps, ddr_menu_boot.channels,
				      ddr_menu_boot.ch3_ranks, ddr_menu_boot.cpu_id,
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
