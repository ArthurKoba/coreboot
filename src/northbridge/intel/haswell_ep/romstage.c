/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/cpu.h>
#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <arch/romstage.h>
#include <cbmem.h>
#include <console/console.h>
#include <commonlib/helpers.h>
#include <cpu/x86/msr.h>
#include <halt.h>
#include <romstage_common.h>
#include <romstage_handoff.h>

#include <string.h>
#include "ddr4_profile.h"
#include "ddr_diag_menu.h"
#include "early_fabric.h"
#include "imc_smbus.h"
#include "training_debug.h"
#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
#include "early_diag.h"
#endif
#include "memory_map.h"
#include "raminit_internal.h"

#define IIO_DEV		PCI_DEV(HSWEP_IIO_BUS, 5, 0)
#define IIO_CONFIG	HSWEP_ECAM_FN(HSWEP_IIO_BUS, 5, 0)

static uint32_t read_config(pci_devfn_t dev, uint16_t reg)
{
	uint32_t saved = inl(PCI_IO_CONFIG_INDEX);
	uint32_t value = pci_io_read_config32(dev, reg);

	outl(saved, PCI_IO_CONFIG_INDEX);
	return value;
}

/*
 * Requalify the same single-socket profile established by the stackless
 * bootblock. Never infer ECAM decoding from the address bounds alone.
 */
int hswep_uncore_bus(void)
{
	unsigned int bus = HSWEP_UNCORE_BUS;
	uint32_t id, busno, decode, node;
	pci_devfn_t ubox, node_dev, sad;
	uintptr_t ubox_config;

	id = read_config(PCI_DEV(bus, 16, 7), 0);
	if (id == UINT32_MAX) {
		bus = HSWEP_UNCORE_BUS_ALT;
		id = read_config(PCI_DEV(bus, 16, 7), 0);
	}
	if (id != HSWEP_UBOX_BUS_ID)
		return -1;

	ubox = PCI_DEV(bus, 16, 7);
	node_dev = PCI_DEV(bus, 16, 5);
	sad = PCI_DEV(bus, 15, 5);
	ubox_config = HSWEP_ECAM_FN(bus, 16, 7);
	if (read_config(IIO_DEV, 0) != HSWEP_IIO_ID ||
	    read_config(node_dev, 0) != HSWEP_UBOX_NODE_ID ||
	    read_config(sad, 0) != HSWEP_SAD_ID)
		return -1;

	busno = read_config(ubox, UBOX_CPUBUSNO);
	decode = read_config(ubox, UBOX_ECAM_CTRL_RAW);
	node = read_config(node_dev, UBOX_CPUNODEID);
	if (busno != (0x80000000u | (bus << 8) | HSWEP_IIO_BUS) ||
	    decode == UINT32_MAX || (decode & 7) != 1 ||
	    node == UINT32_MAX || (node & UBOX_CPUNODEID_MASK) ||
	    (read_config(IIO_DEV, IIO_MMCFG_BASE) & IIO_MMCFG_ADDR_MASK) != HSWEP_ECAM_BASE ||
	    (read_config(IIO_DEV, IIO_MMCFG_LIMIT) & IIO_MMCFG_ADDR_MASK) != HSWEP_ECAM_LIMIT ||
	    read_config(sad, SAD_ECAM_CTRL_RAW) != SAD_ECAM_PROFILE)
		return -1;

	if (read32((void *)IIO_CONFIG) != HSWEP_IIO_ID ||
	    read32((void *)ubox_config) != HSWEP_UBOX_BUS_ID ||
	    read32((void *)(ubox_config + UBOX_CPUBUSNO)) != busno ||
	    (read32((void *)(IIO_CONFIG + IIO_CPUBUSNO)) & IIO_CPUBUSNO_MASK) !=
		(IIO_CPUBUSNO_VALID | (bus << 8) | HSWEP_IIO_BUS))
		return -1;

	return bus;
}

void *hswep_imc0_config(void)
{
	int bus = hswep_uncore_bus();
	uintptr_t config;

	if (bus < 0 || read_config(PCI_DEV(bus, 19, 0), 0) != HSWEP_IMC0_ID)
		return NULL;

	config = HSWEP_ECAM_FN(bus, 19, 0);
	if (read32((void *)config) != HSWEP_IMC0_ID)
		return NULL;

	return (void *)config;
}

/* Intel 330784-003, sections 5.4.1, 5.4.3, 5.4.5, 5.4.8.
 * Use the qualified Uncore bus, not a fixed bootstrap BDF.
 */
bool hswep_read_memory_caps(struct hswep_memory_caps *caps)
{
	int bus = hswep_uncore_bus();
	struct hswep_memory_caps c = { 0 };

	if (!caps || bus < 0)
		return false;
	const pci_devfn_t pcu = PCI_DEV(bus, 30, 3);
	uint32_t id = read_config(pcu, 0);
	uint32_t header = read_config(pcu, 0x80) & 0x0fffffff;

	if ((id != 0x2fc08086 && id != 0x2fc38086) ||
	    (header != 0x01180009 && header != 0x01200009))
		return false;
	c.capid1 = read_config(pcu, 0x88);
	c.capid3 = read_config(pcu, 0x90);
	c.capid6 = header == 0x01200009 ? read_config(pcu, 0x9c) : UINT32_MAX;
	if (c.capid1 == UINT32_MAX || c.capid3 == UINT32_MAX)
		return false;

	/* DMFC[3] permits overclocking. For initial bring-up consider only
	   the documented standard rates, even if overclocking is permitted. */
	switch ((c.capid1 >> 26) & 0xf) {
	case 3: c.max_mts = 2133; break;
	case 4: c.max_mts = 1866; break;
	case 5: c.max_mts = 1600; break;
	case 6: c.max_mts = 1333; break;
	default:
		if (c.capid1 & (1u << 29))
			c.max_mts = 2133;
		break;
	}
	*caps = c;
	return true;
}

static struct hswep_spd_inventory inventory;
static bool spd_controller_uncertain;

static uint32_t spd_read_config(void *ctx, unsigned int reg)
{
	return read32((uint8_t *)ctx + reg);
}

static void spd_write_config(void *ctx, unsigned int reg, uint32_t value)
{
	write32((uint8_t *)ctx + reg, value);
}

const struct hswep_spd_inventory *hswep_spd_inventory(void)
{
	return &inventory;
}

/* Derive a candidate from the observed endpoints, never program a clock
 * from this incomplete inventory. DPC, board routing, IMC timing field
 * widths, JEDEC nCK limits and training are not yet qualified.
 */
static void report_timing_candidate(void)
{
	struct hswep_memory_caps caps;
	static const unsigned int rates[] = { 2133, 1866, 1600, 1333 };
	/* Conventional DDR4 MR0 encodings in the shared DDR4 library.
	   CAPID3[19] limits CAS to 14 when extended latency is disabled. */
	uint64_t cas = ((1ull << 27) - 1) & ~((1ull << 9) - 1);

	if (!hswep_read_memory_caps(&caps)) {
		printk(BIOS_ERR, "Haswell-EP memory capabilities unavailable\n");
		return;
	}
	printk(BIOS_INFO, "Haswell-EP CAPID1=%08x CAPID3=%08x CAPID6=%08x standard limit=%u MT/s\n",
	       caps.capid1, caps.capid3, caps.capid6, caps.max_mts);
	if (CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS)) {
		const int bus = hswep_uncore_bus();
		uint32_t capid5 = UINT32_MAX;
		uint32_t clock = UINT32_MAX;

		if (bus >= 0) {
			capid5 = read_config(PCI_DEV(bus, 30, 3), 0x98);
			if (read_config(PCI_DEV(bus, 30, 1), 0) == 0x2f998086)
				clock = read_config(PCI_DEV(bus, 30, 1), 0x98);
		}
		printk(BIOS_INFO,
		       "X99Z DDR research capture: CPUID=%08x CAPID1=%08x CAPID3=%08x CAPID5=%08x PCU1_98=%08x\n",
		       cpuid_eax(1), caps.capid1, caps.capid3, capid5, clock);
	}
	if (!caps.max_mts || !inventory.timing_constraints_valid)
		return;
	if (caps.capid3 & (1u << 19))
		cas &= (1ull << 15) - 1;

	/* Limit this initial candidate to conventional, homogeneous UDIMM or
	   RDIMM populations. No claim about 3DS/LRDIMM or mixed module support. */
	enum spd_dimm_type_ddr4 type = SPD_DDR4_DIMM_TYPE_EXTENDED;
	for (unsigned int seg = 0; seg < 2; seg++) {
		for (unsigned int sa = 0; sa < 8; sa++) {
			const struct hswep_spd_endpoint *ep = &inventory.endpoint[seg][sa];

			if (!ep->valid)
				continue;
			if (!ep->geometry_valid ||
			    (ep->dimm.dimm_type != SPD_DDR4_DIMM_TYPE_UDIMM &&
			     ep->dimm.dimm_type != SPD_DDR4_DIMM_TYPE_RDIMM))
				return;
			if (type != SPD_DDR4_DIMM_TYPE_EXTENDED &&
			    type != ep->dimm.dimm_type)
				return;
			type = ep->dimm.dimm_type;
		}
	}
	if ((type == SPD_DDR4_DIMM_TYPE_UDIMM && (caps.capid3 & (1u << 14))) ||
	    (type == SPD_DDR4_DIMM_TYPE_RDIMM && (caps.capid3 & (1u << 13))))
		return;

	for (unsigned int i = 0; i < ARRAY_SIZE(rates); i++) {
		if (rates[i] > caps.max_mts)
			continue;
		if (!hswep_timing_candidate(&inventory.common_timings, rates[i], cas,
					    &inventory.candidate))
			continue;
		inventory.candidate_mts = rates[i];
		const struct ddr4_cycle_minima *t = &inventory.candidate;
		printk(BIOS_INFO, "DDR4 SPD/DMFC candidate (not applied): %u MT/s CL=%u RCD>=%u RP>=%u RAS>=%u RFC1>=%u\n",
		       rates[i], t->cas, t->minimum[DDR4_TRCD],
		       t->minimum[DDR4_TRP], t->minimum[DDR4_TRAS],
		       t->minimum[DDR4_TRFC1]);
		return;
	}
	printk(BIOS_ERR, "No common SPD/DMFC candidate at standard rates\n");
}

/* First native RAM-init task: obtain the full SPD inventory through the
 * platform transport, then use the common JEDEC DDR4 decoder.
 * An endpoint is not a DIMM/channel mapping until board topology is known.
 */
bool hswep_spd_service_io(struct hswep_smbus_io *io)
{
	*io = (struct hswep_smbus_io) {
		.ctx = hswep_imc0_config(),
		.read32 = spd_read_config,
		.write32 = spd_write_config,
	};
	return !spd_controller_uncertain && io->ctx;
}

static void hswep_report_spd_ppr(unsigned int segment, unsigned int slave,
				const uint8_t *spd, size_t size)
{
	static const char *const names[] = {
		[SPD_DDR4_PPR_UNKNOWN] = "unknown",
		[SPD_DDR4_PPR_NOT_ADVERTISED] = "not-advertised",
		[SPD_DDR4_PPR_ADVERTISED_HARD_ONLY] = "advertised-hard-only",
		[SPD_DDR4_PPR_ADVERTISED_SOFT] = "advertised-soft",
	};

	if (CONFIG(NORTHBRIDGE_INTEL_HASWELL_EP_SPD_PPR_REPORT))
		printk(BIOS_INFO, "DDR4 SPD %u:%02x PPR=%s; spare rows unknown\n",
		       segment, 0x50 + slave, names[spd_ddr4_ppr_capability(spd, size)]);
}

bool hswep_collect_spd(void)
{
	struct hswep_smbus_io io;
	bool timing_error = false;

	if (!hswep_spd_service_io(&io))
		return false;
	memset(&inventory, 0, sizeof(inventory));
	uint32_t init = spd_read_config(io.ctx, 0xb4);
	if (!hswep_imc_prepare_spd(&io)) {
		printk(BIOS_ERR, "Haswell-EP pre-SPD reset state not qualified\n");
		spd_controller_uncertain = true;
		return false;
	}
	printk(BIOS_INFO, "Haswell-EP pre-SPD INIT=%08x -> %08x\n",
	       init, spd_read_config(io.ctx, 0xb4));
	if (!mainboard_pre_spd()) {
		printk(BIOS_ERR, "Mainboard pre-SPD preparation failed\n");
		spd_controller_uncertain = true;
		return false;
	}
	for (unsigned int seg = 0; seg < 2; seg++) {
		for (unsigned int sa = 0; sa < 8; sa++) {
			struct hswep_spd_endpoint *ep = &inventory.endpoint[seg][sa];

			ep->result = hswep_smbus_read_ddr4_spd(&io, seg, sa, ep->raw);
			printk(BIOS_INFO, "SPD segment %u address %02x: result=%u\n",
			       seg, 0x50 + sa, ep->result);
			if (ep->result == HSWEP_SMBUS_NO_RESPONSE)
				continue;
			if (ep->result == HSWEP_SMBUS_BAD_SPD ||
			    ep->result == HSWEP_SMBUS_ERROR) {
				timing_error = true;
				continue;
			}
			if (ep->result != HSWEP_SMBUS_OK) {
				spd_controller_uncertain = true;
				return false;
			}
			hswep_report_spd_ppr(seg, sa, ep->raw, sizeof(ep->raw));
			ep->decode_status = spd_decode_ddr4(&ep->dimm, ep->raw);
			if (ep->decode_status != SPD_STATUS_OK) {
				timing_error = true;
				printk(BIOS_ERR, "DDR4 SPD decode failed: %d\n", ep->decode_status);
				continue;
			}
			ep->valid = true;
			inventory.count++;
			ep->geometry_valid = hswep_plan_dimm_geometry(&ep->dimm, &ep->geometry);
			if (ep->geometry_valid)
				printk(BIOS_INFO, "DDR4 geometry %u:%02x rows=%u columns=%u BA=%u BG=%u DIMMMTR candidate=%08x rankmask=%02x\n",
				       seg, 0x50 + sa, ep->dimm.row_bits, ep->dimm.column_bits,
				       ep->dimm.bank_address_bits, ep->dimm.bank_group_bits,
				       ep->geometry.mtr, ep->geometry.rank_mask);
			else
				printk(BIOS_ERR, "DDR4 geometry %u:%02x not supported by initial IMC profile\n",
				       seg, 0x50 + sa);
			printk(BIOS_INFO,
			       "DDR4 SPD %u:%02x type=%02x size=%u MiB ranks=%u ECC=%u part=%.20s\n",
			       seg, 0x50 + sa, ep->dimm.dimm_type, ep->dimm.size_mb,
			       ep->dimm.ranks, ep->dimm.ecc_extension, ep->dimm.part_number);
			printk(BIOS_INFO, "DDR4 SPD 512-byte CRC16=%04x\n",
			       ddr_crc16(ep->raw, sizeof(ep->raw)));
			ep->timing_status = spd_decode_ddr4_timings(&ep->timings, ep->raw);
			if (ep->timing_status != SPD_STATUS_OK) {
				printk(BIOS_ERR, "DDR4 SPD timings unavailable: %d\n",
				       ep->timing_status);
				timing_error = true;
				continue;
			}
			if (inventory.count == 1)
				inventory.common_timings = ep->timings;
			else if (!ddr4_merge_timings(&inventory.common_timings, &ep->timings))
				timing_error = true;
		}
	}
	inventory.scan_complete = true;
	inventory.timing_constraints_valid = inventory.count && !timing_error;
	printk(BIOS_INFO, "SPD endpoints found: %u\n", inventory.count);
	if (inventory.timing_constraints_valid) {
		const struct ddr4_spd_timings *t = &inventory.common_timings;

		printk(BIOS_INFO, "DDR4 observed SPD limits: tCK=%u..%u ps CAS=%08x:%08x\n",
		       t->tck_min_ps, t->tck_max_ps,
		       (uint32_t)(t->cas_supported >> 32), (uint32_t)t->cas_supported);
		printk(BIOS_INFO, "DDR4 observed SPD minima ps: AA=%u RCD=%u RP=%u RAS=%u RC=%u RFC1=%u\n",
		       t->minimum_ps[DDR4_TAA], t->minimum_ps[DDR4_TRCD],
		       t->minimum_ps[DDR4_TRP], t->minimum_ps[DDR4_TRAS],
		       t->minimum_ps[DDR4_TRC], t->minimum_ps[DDR4_TRFC1]);
	} else {
		printk(BIOS_ERR, "DDR4 common SPD timing constraints unavailable\n");
	}
	report_timing_candidate();
	return true;
}

static void capture_phy(struct hswep_trace_plan *trace, enum hswep_trace_stage stage,
	const struct hswep_imc_config *cfg, int bus, volatile void *const csr[HSWEP_CHANNELS],
	const struct hswep_ddrio_feedback_config feedback[HSWEP_CHANNELS])
{
	if (!trace || !trace->count)
		return;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		const struct hswep_training_windows w = {
			.global = cfg->global,
			.ras = (void *)HSWEP_ECAM_FN(bus, 19, 1),
			.channel = csr[ch],
			.aux = (void *)HSWEP_ECAM_FN(bus, 20 + ch / 2, 2 + ch % 2),
			.group = { feedback[ch].group[0], feedback[ch].group[1] },
		};
		hswep_trace_capture(trace, stage, &w, ch);
	}
}

static struct hswep_memory_map memory_map;
static struct hswep_decoders decoders;

static enum { MAP_NONE, MAP_READY, MAP_DONE, MAP_FAILED } map_state;

#if CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS)
static struct {
	volatile uint8_t *pcu;
	struct hswep_memory_caps caps;
	uint32_t cpu_id, capid4, capid5, uncore;
	uint8_t channels, ch3_ranks;
	bool rdimm, detail;
} ddr_menu_boot;
#endif

uintptr_t cbmem_top_chipset(void)
{
	return (uintptr_t)memory_map.low_mib << 20;
}

void fill_postcar_frame(struct postcar_frame *pcf)
{
	/* Cache the CBMEM allocation, stack, postcar and ramstage. */
	postcar_frame_add_mtrr(pcf, cbmem_top() - 16 * MiB, 16 * MiB, MTRR_TYPE_WRBACK);
}

static bool boot_ecc(bool checked)
{
	printk(BIOS_INFO, "IMC initializing DRAM ECC\n");
	if (!hswep_walk_dram(&memory_map, checked ? DRAM_TEST : DRAM_CLEAR)) {
		printk(BIOS_ERR, "IMC ECC initialization failed\n");
		return false;
	}
	printk(BIOS_INFO, "IMC ECC initialized, CBMEM top=%08lx\n", (unsigned long)cbmem_top());
	return true;
}

static void boot_from_dram(bool checked)
{
	if (!boot_ecc(checked))
		return;
	cbmem_initialize_empty();
	if (romstage_handoff_init(false) < 0)
		die("Unable to initialize romstage handoff\n");
	printk(BIOS_INFO, "IMC leaving CAR for postcar\n");
	prepare_and_run_postcar();
}

static bool finish_memory(void)
{
	training_debug_release();
	map_state = MAP_FAILED;
	if (!hswep_enter_normal(&decoders, &memory_map) ||
	    !hswep_complete_handoff(&decoders)) {
		printk(BIOS_ERR, "IMC NORMAL handoff failed\n");
		return false;
	}
	printk(BIOS_INFO, "IMC NORMAL MRC_DONE MCMTR=%08x INIT=%08x\n",
	       read32(decoders.imc + IMC_MCMTR), read32(decoders.imc + IMC_INIT_STATE));
	bool ok = hswep_probe_dram('T', memory_map.low_mib);
	if (ok)
		map_state = MAP_DONE;
	printk(BIOS_INFO, "MAP CPU test %s\n", ok ? "passed" : "failed");
	return ok;
}

void hswep_debug_map(char command)
{
	if (command == 'a' && map_state != MAP_NONE)
		hswep_report_decoders(&decoders, &memory_map);
	else if (command == 'N' && map_state == MAP_READY)
		finish_memory();
	else if (map_state == MAP_DONE && (command == 'G' || command == 'K'))
		boot_from_dram(command == 'K');
	else if (map_state == MAP_DONE && (command == 'H' || command == 'A'))
		printk(BIOS_INFO, "MAP CPU %c %s\n", command,
		       hswep_walk_dram(&memory_map, command == 'A' ? DRAM_TEST : DRAM_SAMPLE) ?
		       "passed" : "failed");
	else if (map_state == MAP_DONE && command != 'N')
		printk(BIOS_INFO, "MAP CPU %c %s\n", command,
		       hswep_probe_dram(command, memory_map.low_mib) ? "passed" : "failed");
	else
		printk(BIOS_INFO, "MAP command unavailable\n");
	printk(BIOS_INFO, "MAP END %c stage=%u\n", command, map_state);
}

#if CONFIG(X99Z_V500_DDR4_2400_DRAFT)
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
					  struct hswep_ddr4_draft_module modules[2])
{
	unsigned int n = 0;
	/* The board maps endpoint 0:54 and 1:54 to CH1 and CH3 slot 0.
	 * Reuse the validated inventory; this draft performs no SPD access.
	 */
	if (plan->channel_mask & ~((1u << 1) | (1u << 3)))
		return 0;
	for (unsigned int seg = 0; seg < 2; seg++) {
		const unsigned int ch = 2 * seg + 1;
		const struct hswep_spd_endpoint *ep = &inventory.endpoint[seg][4];
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		if (plan->slot[ch][0].rank_mask != 3 || !ep->valid || !ep->geometry_valid)
			return 0;
		modules[n++] = (struct hswep_ddr4_draft_module) { &ep->dimm, ep->raw, &ep->timings };
	}
	return n == inventory.count ? n : 0;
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
	const unsigned int n = collect_draft_modules(plan, modules);
	struct hswep_ddr4_draft draft;
	const enum hswep_ddr4_draft_status status =
		hswep_ddr4_calculate_draft(&limits, modules, n, &draft);

	if (status != HSWEP_DDR4_DRAFT_ONLY) {
		printk(BIOS_INFO, "DDR4 high-rate draft rejected: reason=%u; keeping %u MT/s\n",
		       status, inventory.candidate_mts);
		return;
	}

	printk(BIOS_INFO,
	       "DDR4-%u draft only (not applied): ratio=%u ref=%u CL=%u CWL=%u 20C=%02x "
	       "11C=%08x RCD-pending=%x; keeping %u MT/s\n",
	       draft.mts, draft.ratio, draft.reference, draft.timings.cas, draft.stock_cwl,
	       draft.timing_20c, draft.ddrio_11c, draft.rcd_policy_required, inventory.candidate_mts);
}
#endif

static int predict_ddrio_column(uint32_t capid)
{
	if (capid == UINT32_MAX)
		return -1;
	const int code = (capid >> 6) & 3;

	return code < 2 ? 2 - code : 0;
}

static uint32_t report_ddrio_selector_prediction(unsigned int bus, uint32_t capid4,
					     unsigned int rate, unsigned int mask)
{
	const uint32_t capid5 = read_config(PCI_DEV(bus, 30, 3), 0x98);

	/* Stock class 0 discards bit 8, so both offline estimates use [7:6].
	 * These predictions are not passed into the DDRIO programming path.
	 */
	printk(BIOS_INFO,
	       "X99Z DDR selector prediction only: CPUID=%08x BUS=%02x "
	       "CAPID4=%08x CAPID5=%08x RATE=%u CH_MASK=%02x PORT_COL=%d STOCK_CLASS0_COL=%d\n",
	       cpuid_eax(1), bus, capid4, capid5, rate, mask,
	       predict_ddrio_column(capid4), predict_ddrio_column(capid5));
	return capid5;
}

#if CONFIG(X99Z_V500_DDR4_2400_DRAFT) || CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS)
static void report_ddr4_2400_draft(const struct hswep_memory_caps *caps,
				  uint8_t channels, uint8_t ch3_ranks,
				  uint32_t cpu_id, uint32_t uncore_lo)
{
	/* The board maps endpoint 1:54 to CH3 slot 0. No new SPD access. */
	const struct hswep_spd_endpoint *ep = &inventory.endpoint[1][4];
	if (inventory.count != 1 || channels != (1u << 3) ||
	    ch3_ranks != 3 || !ep->valid || !ep->geometry_valid) {
		printk(BIOS_INFO, "DDR4-2400 draft rejected: topology; keeping %u MT/s\n",
		       inventory.candidate_mts);
		return;
	}

	struct hswep_ddr4_2400_draft draft;
	const enum hswep_ddr4_draft_status status = hswep_ddr4_2400_calculate(
		&ep->dimm, ep->raw, &ep->timings, cpu_id, caps->capid1, caps->capid3,
		uncore_lo, &draft);
	if (status != HSWEP_DDR4_DRAFT_ONLY) {
		printk(BIOS_INFO, "DDR4-2400 draft rejected: reason=%u; keeping %u MT/s\n",
		       status, inventory.candidate_mts);
		return;
	}

	printk(BIOS_INFO,
	       "DDR4-2400 draft only (not applied): ratio=%u ref=%u CL=%u CWL=%u 20C=%02x 11C=%08x; keeping %u MT/s\n",
	       draft.ratio, draft.reference, draft.timings.cas, draft.stock_cwl, draft.timing_20c,
	       draft.ddrio_11c, inventory.candidate_mts);
}
#endif

#if CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS)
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
	       inventory.candidate_mts);
	if (detail)
		printk(BIOS_INFO, "DDR MENU CAPID snapshot: 1=%08x 3=%08x 4=%08x 5=%08x\n",
		       ddr_menu_boot.caps.capid1, ddr_menu_boot.caps.capid3,
		       ddr_menu_boot.capid4, ddr_menu_boot.capid5);
	return true;
}

static bool ddr_menu_show_channel(unsigned int ch, bool detail)
{
	const volatile uint8_t *csr = decoders.csr[ch];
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
	const uint32_t mode = read32(decoders.imc + IMC_MCMTR);
	const uint32_t init = read32(decoders.imc + IMC_INIT_STATE);
	if (mode == UINT32_MAX || init == UINT32_MAX)
		return false;
	printk(BIOS_INFO, "DDR MENU IMC selected_mts=%u ch=%02x rdimm=%u "
	       "MCMTR=%08x INIT=%08x ck=unmeasured\n", inventory.candidate_mts,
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
	const bool trained = map_state == MAP_DONE && ddr_menu_boot.pcu && decoders.imc;
	if (!hswep_ddr_menu_dispatch(action, trained, &ddr_menu_boot.detail, ddr_menu_inspect)) {
		printk(BIOS_INFO, "DDR MENU command unavailable\n");
		return false;
	}
	if (action == HSWEP_DDR_MENU_TRACE_ON || action == HSWEP_DDR_MENU_TRACE_OFF)
		printk(BIOS_INFO, "DDR MENU detail trace=%s\n", ddr_menu_boot.detail ? "on" : "off");
	return true;
}
#endif

static bool initialize_memory(struct hswep_trace_plan *trace)
{
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
	struct hswep_imc_geometry plan;
	struct hswep_imc_config cfg = { .global = hswep_imc0_config() };
	struct hswep_memory_caps caps;
	int bus = hswep_uncore_bus();

	if (!cfg.global || bus < 0 || !inventory.candidate_mts ||
	    !mainboard_get_dimm_slots(&inventory, slots) ||
	    !hswep_plan_imc_geometry(slots, &plan) ||
	    !hswep_read_memory_caps(&caps) || (caps.capid3 & plan.channel_mask))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (read_config(PCI_DEV(bus, 19, ch + 2), 0) != 0x2faa8086u + (ch << 16))
			return false;
		cfg.channel[ch] = (void *)HSWEP_ECAM_FN(bus, 19, ch + 2);
	}
	/* Reject unsupported populations before changing any controller state. */
	struct hswep_ddr4_policy policy;
	const uint32_t cpu_id = cpuid_eax(1);
	if (cpu_id != 0x306f2 ||
	    !mainboard_ddr4_policy(slots, &policy)) {
		printk(BIOS_ERR, "Haswell-EP common DDRIO profile unavailable\n");
		return false;
	}
#if CONFIG(X99Z_V500_DDR4_2400_DRAFT)
	report_ddr4_2400_draft(&caps, plan.channel_mask, plan.slot[3][0].rank_mask,
			      cpu_id, rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR).lo);
	report_ddr4_rate_draft(&caps, &plan);
#endif
	const bool rdimm = plan.slot[__builtin_ctz(plan.channel_mask)][0].rcd.valid;
	uint32_t mr[7];
	if (!hswep_plan_mrs(&inventory.candidate, inventory.candidate_mts, &policy, mr)) {
		printk(BIOS_ERR, "Haswell-EP JEDEC MR plan invalid\n");
		return false;
	}
	if (CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS))
		printk(BIOS_INFO, "X99Z DDR research plan only: %u MT/s MR2=%04x MR4=%04x\n",
		       inventory.candidate_mts, mr[2] & 0x3fff, mr[4] & 0x3fff);
	const uint32_t capid4 = read_config(PCI_DEV(bus, 30, 3), 0x94);
	uint32_t capid5 = UINT32_MAX;
	if (CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS))
		capid5 = report_ddrio_selector_prediction(bus, capid4, inventory.candidate_mts,
							 plan.channel_mask);
	if (capid4 == UINT32_MAX || !hswep_configure_imc_geometry(&cfg, &plan))
		return false;
	printk(BIOS_INFO, "Haswell-EP IMC geometry programmed: %u MiB channels=%02x ECC-capable=%u\n",
	       plan.total_mib, plan.channel_mask, plan.ecc);
	/* Legacy PCI and ECAM must identify the same PCU function. */
	if (read_config(PCI_DEV(bus, 30, 1), 0) != 0x2f998086u) {
		printk(BIOS_ERR, "PCU clock function unavailable\n");
		return false;
	}
	const enum hswep_clock_request_result clock = hswep_request_mem_clock(
		(void *)HSWEP_ECAM_FN(bus, 30, 1), cfg.global,
		inventory.candidate_mts, caps.max_mts);
	if (clock == HSWEP_CLOCK_RESET_REQUIRED)
		printk(BIOS_INFO, "PCU clock request accepted; reset validation required\n");
	else if (clock == HSWEP_CLOCK_MATCH) {
		printk(BIOS_INFO, "PCU clock ratio matches selected request (PLL unverified)\n");
		static const uint32_t ids[] = { 0x2fb08086, 0x2fb18086, 0x2fb48086, 0x2fb58086 };
		volatile void *csr[HSWEP_CHANNELS] = { 0 };
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(plan.channel_mask & (1u << ch)))
				continue;
			unsigned int dev = 20 + ch / 2, fn = ch % 2;
			uint32_t id = read_config(PCI_DEV(bus, dev, fn), 0);
			if (id != ids[ch]) {
				printk(BIOS_ERR, "IMC CH%u timing D%u:F%u ID=%08x expected=%08x\n",
				       ch, dev, fn, id, ids[ch]);
				return false;
			}
			csr[ch] = (void *)HSWEP_ECAM_FN(bus, dev, fn);
		}
		if (!hswep_program_timings(&cfg, csr, plan.channel_mask, &inventory.candidate,
					   inventory.candidate_mts, rdimm))
			return false;
		msr_t uncore = rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR);
		uint32_t limit;
		if (!hswep_prepare_uncore_ratio((void *)HSWEP_ECAM_FN(bus, 30, 1),
					cfg.global, inventory.candidate_mts, uncore.lo, &limit)) {
			printk(BIOS_ERR, "Haswell-EP uncore ratio preparation failed\n");
			return false;
		}
		printk(BIOS_INFO, "Haswell-EP uncore ratio limit %08x -> %08x\n", uncore.lo, limit);
		if (limit != uncore.lo) {
			uncore.lo = limit;
			wrmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR, uncore);
		}
		if (rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR).raw != uncore.raw) {
			printk(BIOS_ERR, "Haswell-EP uncore ratio readback mismatch\n");
			return false;
		}
		volatile void *pair[2];
		static const unsigned int pair_dev[] = { 20, 23 };
		static const uint32_t pair_id[] = { HSWEP_DDRIO_PAIR0_ID, HSWEP_DDRIO_PAIR1_ID };
		for (unsigned int p = 0; p < 2; p++) {
			if (read_config(PCI_DEV(bus, pair_dev[p], 7), 0) != pair_id[p])
				return false;
			pair[p] = (void *)HSWEP_ECAM_FN(bus, pair_dev[p], 7);
		}
		if (!hswep_start_ddrio_clock(cfg.global, plan.ecc) ||
		    !hswep_ddrio_channel_stage(cfg.global, csr, plan.channel_mask, false)) {
			printk(BIOS_ERR, "Haswell-EP pre-PHY channel stage failed\n");
			return false;
		}
		if (!hswep_ddrio_common_init(cfg.global, pair, inventory.candidate_mts,
					     rdimm)) {
			printk(BIOS_ERR, "Haswell-EP common DDRIO initialization failed\n");
			return false;
		}
		/* Qualify lane-group windows once, before PHY configuration. */
		static const uint32_t feedback_ids[HSWEP_CHANNELS][2] = {
			{ 0x2fbc8086, 0x2fbd8086 }, { 0x2fbe8086, 0x2fbf8086 },
			{ 0x2fb88086, 0x2fb98086 }, { 0x2fba8086, 0x2fbb8086 },
		};
		struct hswep_ddrio_feedback_config feedback[HSWEP_CHANNELS] = { 0 };
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (plan.slot[ch][0].rcd.valid)
				feedback[ch].rcd = &plan.slot[ch][0].rcd;
			unsigned int dev = ch < 2 ? 20 : 23;
			for (unsigned int i = 0; i < 2; i++) {
				unsigned int fn = 4 + 2 * (ch & 1) + i;
				uint32_t id = read_config(PCI_DEV(bus, dev, fn), 0);
				if (id != feedback_ids[ch][i]) {
					printk(BIOS_ERR, "DDRIO CH%u D%u:F%u ID=%08x expected=%08x\n",
					       ch, dev, fn, id, feedback_ids[ch][i]);
					return false;
				}
				feedback[ch].group[i] = (void *)HSWEP_ECAM_FN(bus, dev, fn);
			}
		}
		capture_phy(trace, HSWEP_TRACE_PHY_BEFORE, &cfg, bus, csr, feedback);
		/* Initial 50-ohm receiver policy is one supported reference
		 * termination mode; the board has not yet been trained.
		 */
		if (!hswep_ddrio_lane_init(cfg.global, feedback, plan.channel_mask,
					    inventory.candidate_mts, 50)) {
			printk(BIOS_ERR, "Haswell-EP byte-local PHY configuration failed\n");
			return false;
		}
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			training_debug_apply(DBG_LANES, ch, &feedback[ch], csr[ch], NULL);
		if (!hswep_prepare_ddrio(cfg.global)) {
			printk(BIOS_ERR, "Haswell-EP initial DDRIO calibration failed\n");
			return false;
		}
		if (!hswep_ddrio_set_phases(cfg.global, feedback, plan.channel_mask,
					    inventory.candidate_mts, capid4)) {
			printk(BIOS_ERR, "Haswell-EP command phases failed CAPID4=%08x\n", capid4);
			return false;
		}
		uint32_t ras_id = read_config(PCI_DEV(bus, 19, 1), 0);
		if (ras_id != 0x2f718086) {
			printk(BIOS_ERR, "Haswell-EP RAS ID=%08x expected=2f718086\n", ras_id);
			return false;
		}
		volatile void *ras = (void *)HSWEP_ECAM_FN(bus, 19, 1);
		struct hswep_rcven_config training = {
			.global = cfg.global, .ras = ras, .channel_mask = plan.channel_mask,
			.mts = inventory.candidate_mts,
			.ubox_b0 = read_config(PCI_DEV(bus, 16, 5), 0xb0),
		};
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(plan.channel_mask & (1u << ch)))
				continue;
			unsigned int dev = 20 + ch / 2, fn = 2 + ch % 2;
			if (read_config(PCI_DEV(bus, dev, fn), 0) != ids[ch] + 0x20000) {
				printk(BIOS_ERR, "IMC CH%u rank/IOSAV unavailable\n", ch);
				return false;
			}
			training.channel[ch].csr = csr[ch];
			training.channel[ch].aux = (void *)HSWEP_ECAM_FN(bus, dev, fn);
			training.channel[ch].ddrio = feedback[ch];
		}
		if (!hswep_configure_x4_slots(&training, &plan)) {
			printk(BIOS_ERR, "IMC x4 slot configuration failed\n");
			return false;
		}
		training_debug_mrs(mr);
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (plan.channel_mask & (1u << ch))
				training_debug_apply(DBG_JEDEC, ch, &feedback[ch], csr[ch],
						     training.channel[ch].aux);
		if (!hswep_jedec_init(&cfg, ras, csr, &plan,
				       inventory.candidate_mts, mr)) {
			printk(BIOS_ERR, "Haswell-EP JEDEC initialization incomplete\n");
			return false;
		}
		uint8_t trained[HSWEP_CHANNELS];
		unsigned int aligned = 0, centered = 0, leveled = 0;
		uint8_t read_ranks[HSWEP_CHANNELS] = { 0 };
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (plan.channel_mask & (1u << ch))
				training_debug_apply(DBG_RX, ch, &feedback[ch], csr[ch], NULL);
		unsigned int rx_channels;
		if (!hswep_ddrio_calibrate_rx(&training, mr[5], &rx_channels))
			die("Haswell-EP RX transaction failed; reinitialize IMC\n");
		if (!hswep_ddrio_select_clocks(feedback, plan.channel_mask)) {
			printk(BIOS_ERR, "Haswell-EP clock selection failed\n");
			return false;
		}
		/* FFE10885 follows the entire B6 stage, including clock selection. */
		if (!hswep_ddrio_channel_stage(cfg.global, csr, plan.channel_mask, true)) {
			printk(BIOS_ERR, "Haswell-EP post-PHY channel stage failed\n");
			return false;
		}
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (plan.channel_mask & (1u << ch))
				training_debug_apply(DBG_POST_RX, ch, &feedback[ch], csr[ch], NULL);
		capture_phy(trace, HSWEP_TRACE_PHY_AFTER, &cfg, bus, csr, feedback);
		printk(BIOS_INFO, "Haswell-EP RX channels present=%x calibrated=%x\n",
		       plan.channel_mask, rx_channels);
		/* Even a saturated offset has a defined endpoint. Exercise every
		 * populated channel and report its measured DQS window separately.
		 */
		enum hswep_rcven_result result = hswep_train_receive_enable(
			&training, mr, trace, trained);
		if (result == HSWEP_RCVEN_UNSAFE)
			die("IMC recovery incomplete; controller reset required\n");
		if (result == HSWEP_RCVEN_ERROR)
			return false;
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(plan.channel_mask & (1u << ch)))
				continue;
			unsigned int ranks = plan.slot[ch][0].rank_mask;
			unsigned int rcven = trained[ch];
			unsigned int mpr = 0;
			for (unsigned int rank = 0; (ranks >> rank) != 0; rank++) {
				if (!(rcven & (1u << rank)))
					continue;
				struct hswep_mpr_result read;
				enum mpr_status status = hswep_train_read_mpr(
					&training, ch, rank, mr[3], &read);
				if (status == MPR_UNSAFE)
					die("IMC MPR cleanup failed; reinitialize IMC\n");
				training_debug_center(ch, rank, &read);
				printk(BIOS_INFO, "IMC CH%u rank%u MPR valid=%05x errors=%05x "
				       "min=%u status=%u\n", ch, rank, read.valid,
				       read.errors, read.min_width, status);
				if (status == MPR_INCOMPLETE)
					return false;
				if (status == MPR_COMPLETE)
					mpr |= 1u << rank;
			}
			read_ranks[ch] = mpr;
			if (rcven == ranks)
				aligned |= 1u << ch;
			if (mpr == ranks)
				centered |= 1u << ch;
			printk(BIOS_INFO, "IMC CH%u rank masks present=%x aligned=%x MPR centered=%x\n",
			       ch, ranks, rcven, mpr);
		}
		/* The supported dual-rank RDIMM uses separate x4 feedback.
		 * Leave x8 on the read path until its shared strobe is trained. */
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!read_ranks[ch] || !training.channel[ch].ddrio.rcd)
				continue;
			unsigned int passed = 0;
			for (unsigned int rank = 0; read_ranks[ch] >> rank; rank++) {
				if (!(read_ranks[ch] & (1u << rank)))
					continue;
				struct hswep_wl_result wl;
				enum hswep_wl_status status = hswep_train_write_level(
					&training, ch, rank, mr, &wl);
				if (status == WL_UNSAFE)
					die("IMC write leveling cleanup failed; reinitialize IMC\n");
				training_debug_wl(ch, rank, &wl);
				printk(BIOS_INFO, "IMC CH%u rank%u WL valid=%05x min=%u "
				       "TxDQS0=%u/%u status=%u\n", ch, rank, wl.valid,
				       wl.min_width, wl.delay[0], wl.delay[1], status);
				if (status == WL_ERROR)
					return false;
				if (status == WL_COMPLETE)
					passed |= 1u << rank;
			}
			if (passed == plan.slot[ch][0].rank_mask)
				leveled |= 1u << ch;
		}
		training_debug_bind(&training, mr, trained);
		printk(BIOS_INFO, "IMC channels present=%x aligned=%x MPR centered=%x WL=%x\n",
		       plan.channel_mask, aligned, centered, leveled);
		if (rx_channels != plan.channel_mask || aligned != plan.channel_mask ||
		    centered != plan.channel_mask || leveled != plan.channel_mask)
			return false;
		unsigned int written = 0;
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(leveled & (1u << ch)))
				continue;
			struct hswep_tx_result tx;
			enum hswep_wl_status status = hswep_train_write_read(&training, ch, &tx);
			if (status == WL_UNSAFE)
				die("IMC write/read cleanup failed; reinitialize IMC\n");
			/* A selected candidate is not necessarily verified or retained. */
			static const char *const cycles[] = { "-1", "0", "1", "2", "3" };
			const char *cycle = tx.cycle_selected ? cycles[tx.cycle + 1] : "unselected";
			printk(BIOS_INFO, "IMC CH%u TX cycle=%s valid=%05x/%05x "
			       "errors=%05x/%05x samples=%u/%u status=%u\n", ch, cycle,
			       tx.valid[0], tx.valid[1], tx.errors[0], tx.errors[1],
			       tx.samples[0], tx.samples[1], status);
			if (status == WL_ERROR)
				return false;
			if (status == WL_COMPLETE)
				written |= 1u << ch;
		}
		if (written != plan.channel_mask)
			return false;
		unsigned int tx_centered = 0;
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(written & (1u << ch)))
				continue;
			unsigned int passed = 0;
			for (unsigned int rank = 0; rank < HSWEP_TX_RANKS; rank++) {
				struct hswep_tx_eye eye;
				enum hswep_wl_status status = hswep_train_tx_eye(
					&training, ch, rank, &eye);
				if (status == WL_UNSAFE)
					die("IMC TxDQ cleanup failed; reinitialize IMC\n");
				unsigned int min_width = HSWEP_TX_PHASES;
				for (unsigned int b = 0; b < ARRAY_SIZE(eye.width); b++)
					min_width = MIN(min_width, eye.width[b]);
				printk(BIOS_INFO, "IMC CH%u rank%u TxDQ valid=%05x errors=%05x "
				       "min=%u status=%u\n", ch, rank, eye.valid, eye.errors,
				       min_width, status);
				if (status == WL_ERROR)
					return false;
				if (status == WL_COMPLETE)
					passed |= 1u << rank;
			}
			if (passed == plan.slot[ch][0].rank_mask)
				tx_centered |= 1u << ch;
		}
		if (tx_centered != plan.channel_mask)
			return false;
		decoders = (struct hswep_decoders) {
			.imc = cfg.global,
			.ha = (void *)HSWEP_ECAM_FN(bus, 18, 0),
			.ubox = (void *)HSWEP_ECAM_FN(bus, 16, 7),
			.sad = (void *)HSWEP_ECAM_FN(bus, 15, 4),
			.iio = (void *)IIO_CONFIG,
		};
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			decoders.channel[ch] = cfg.channel[ch];
			decoders.csr[ch] = csr[ch];
			for (unsigned int i = 0; i < 2; i++)
				decoders.phy[ch][i] = feedback[ch].group[i];
		}
		if (!hswep_plan_memory_map(&plan, HSWEP_ECAM_BASE >> 20, &memory_map) ||
		    !hswep_program_memory_map(&decoders, &memory_map)) {
			printk(BIOS_ERR, "IMC address decode failed\n");
			return false;
		}
#if CONFIG(X99Z_V500_DDR4_2400_RESEARCH_DIAGNOSTICS)
		ddr_menu_boot.pcu = (void *)HSWEP_ECAM_FN(bus, 30, 1);
		ddr_menu_boot.caps = caps;
		ddr_menu_boot.cpu_id = cpu_id;
		ddr_menu_boot.capid4 = capid4;
		ddr_menu_boot.capid5 = capid5;
		ddr_menu_boot.uncore = uncore.lo;
		ddr_menu_boot.channels = plan.channel_mask;
		ddr_menu_boot.ch3_ranks = plan.slot[3][0].rank_mask;
		ddr_menu_boot.rdimm = rdimm;
#else
		(void)capid5;
#endif
		map_state = MAP_READY;
		printk(BIOS_INFO, "IMC DRAM map ready low=%u top=%u MiB\n",
		       memory_map.low_mib, memory_map.top_mib);
		if (!training_debug_armed())
			return finish_memory();
		printk(BIOS_INFO, "IMC debug hold before NORMAL\n");
	} else {
		printk(BIOS_ERR, "PCU clock request unavailable\n");
		return false;
	}
	return true;
}

#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
static enum hswep_early_diag_stage early_stage;

enum hswep_early_diag_stage hswep_early_diag_current(void)
{
	return early_stage;
}

#if CONFIG(X99Z_V500_SPPR_DRY_RUN)
static const struct hswep_spd_endpoint *cached_spd_slot(unsigned int ch, unsigned int slot,
	unsigned int *segment, unsigned int *address)
{
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];

	if (ch >= HSWEP_CHANNELS || slot >= HSWEP_SLOTS_PER_CHANNEL ||
	    !mainboard_get_dimm_slots(&inventory, slots) || slots[ch][slot].state != HSWEP_SLOT_POPULATED ||
	    !slots[ch][slot].dimm)
		return NULL;
	for (unsigned int seg = 0; seg < ARRAY_SIZE(inventory.endpoint); seg++)
		for (unsigned int sa = 0; sa < ARRAY_SIZE(inventory.endpoint[seg]); sa++) {
			const struct hswep_spd_endpoint *ep = &inventory.endpoint[seg][sa];
			if (&ep->dimm == slots[ch][slot].dimm && ep->result == HSWEP_SMBUS_OK &&
			    ep->valid && ep->geometry_valid && ep->timing_status == SPD_STATUS_OK) {
				*segment = seg;
				*address = 0x50 + sa;
				return ep;
			}
		}
	return NULL;
}

static void report_cached_geometry(const struct hswep_spd_endpoint *ep,
	unsigned int seg, unsigned int addr, uint16_t crc)
{
	printk(BIOS_INFO,
	       "DDR4 geometry %u:%02x rows=%u columns=%u BA=%u BG=%u DIMMMTR candidate=%08x rankmask=%02x\n",
	       seg, addr, ep->dimm.row_bits, ep->dimm.column_bits, ep->dimm.bank_address_bits,
	       ep->dimm.bank_group_bits, ep->geometry.mtr, ep->geometry.rank_mask);
	printk(BIOS_INFO, "DDR4 SPD %u:%02x type=%02x size=%u MiB ranks=%u ECC=%u part=%.20s\n",
	       seg, addr, ep->dimm.dimm_type, ep->dimm.size_mb, ep->dimm.ranks,
	       ep->dimm.ecc_extension, ep->dimm.part_number);
	printk(BIOS_INFO, "DDR4 SPD 512-byte CRC16=%04x\n", crc);
}

static void report_cached_spd(const struct hswep_spd_endpoint *ep, uint16_t crc)
{
	static const char hex[] = "0123456789abcdef";
	enum { CHUNK = 32 };
	char line[2 * CHUNK + 1] = { 0 };

	_Static_assert(sizeof(ep->raw) == 512, "cached DDR4 SPD reports exactly 512 bytes");
	for (unsigned int off = 0; off < sizeof(ep->raw); off += CHUNK) {
		for (unsigned int i = 0; i < CHUNK; i++) {
			const uint8_t byte = ep->raw[off + i];
			line[2 * i] = hex[byte >> 4];
			line[2 * i + 1] = hex[byte & 0xf];
		}
		printk(BIOS_INFO, "SPD-CACHED off=%03x data=%s\n", off, line);
	}
	printk(BIOS_INFO, "SPD-CACHED END crc16=%04x\n", crc);
}

bool hswep_early_diag_spd_cached(unsigned int ch, unsigned int slot)
{
	unsigned int seg, addr;

	/* MAP_DONE requires the verified, complete current boot SPD scan and training. */
	if (map_state != MAP_DONE || early_stage < HSWEP_DIAG_ECC || early_stage >= HSWEP_DIAG_FAILED)
		return false;
	const struct hswep_spd_endpoint *ep = cached_spd_slot(ch, slot, &seg, &addr);
	if (!ep)
		return false;
	const uint16_t crc = ddr_crc16(ep->raw, sizeof(ep->raw));
	report_cached_geometry(ep, seg, addr, crc);
	printk(BIOS_INFO, "SPD-CACHED CH%u slot=%u endpoint=%u:%02x bytes=%zu crc16=%04x\n",
	       ch, slot, seg, addr, sizeof(ep->raw), crc);
	report_cached_spd(ep, crc);
	return true;
}
#endif

bool hswep_early_diag_sppr_window_open(void)
{
	return hswep_early_diag_sppr_in_window(early_stage, map_state == MAP_DONE, cbmem_online());
}

void hswep_early_diag_step(struct hswep_trace_plan *trace)
{
	bool ok;

	switch (early_stage) {
	case HSWEP_DIAG_MEMORY:
		ok = hswep_collect_spd() && initialize_memory(trace) && map_state == MAP_DONE;
		break;
	case HSWEP_DIAG_ECC:
		ok = map_state == MAP_DONE && boot_ecc(false);
		break;
	case HSWEP_DIAG_CBMEM:
		if (map_state != MAP_DONE) {
			ok = false;
			break;
		}
		cbmem_initialize_empty();
		ok = cbmem_online();
		break;
	default:
		return;
	}
	early_stage = hswep_early_diag_next(early_stage, ok);
}

bool hswep_early_diag_boot(void)
{
	if (!hswep_early_diag_can_handoff(early_stage, map_state == MAP_DONE, cbmem_online()) ||
	    romstage_handoff_init(false) < 0) {
		early_stage = HSWEP_DIAG_FAILED;
		printk(BIOS_ERR, "EARLY DIAG PostCAR handoff blocked\n");
		return false;
	}
	if (mainboard_early_diag_extended_window())
		printk(BIOS_INFO, "EARLY DIAG NORMAL: source=operator next=PostCAR\n");
	printk(BIOS_INFO, "IMC leaving CAR for postcar\n");
	prepare_and_run_postcar();
}
#endif

void __noreturn romstage_main(void)
{
	uint32_t id;

	printk(BIOS_INFO, "Haswell-EP romstage: IIO identity\n");
	id = pci_io_read_config32(IIO_DEV, 0);
	printk(BIOS_INFO, "IIO 00:05.0 ID: %08x\n", id);
	if (id != HSWEP_IIO_ID)
		die("Haswell-EP IIO unavailable\n");

	printk(BIOS_INFO, "IIO MMCFG base: %08x\n",
	       pci_io_read_config32(IIO_DEV, IIO_MMCFG_BASE));
	printk(BIOS_INFO, "IIO MMCFG limit: %08x\n",
	       pci_io_read_config32(IIO_DEV, IIO_MMCFG_LIMIT));

	struct hswep_trace_plan *trace = mainboard_trace_prepare();
#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
	if (mainboard_early_diag_requested()) {
		mainboard_early_diag(trace);
		die("EARLY DIAG unexpected return");
	}
#endif
	const bool diagnostic_hold = training_debug_armed() || (trace && trace->count);
#if CONFIG(X99Z_V500_EARLY_DIAG_MENU)
	if (mainboard_early_diag_extended_window() && !diagnostic_hold)
		printk(BIOS_INFO, "EARLY DIAG NORMAL: source=no-accepted-request next=SPD\n");
#endif
	if (!hswep_collect_spd())
		printk(BIOS_ERR, "Haswell-EP SPD inventory incomplete\n");
	else if (!initialize_memory(trace))
		printk(BIOS_ERR, "Haswell-EP RAM initialization incomplete\n");
	else if (!diagnostic_hold && map_state == MAP_DONE)
		boot_from_dram(false);
	/* A requested diagnostic hold or a failed boot returns to the monitor. */
	mainboard_romstage_entry();
	die("End of CAR monitor\n");
}
