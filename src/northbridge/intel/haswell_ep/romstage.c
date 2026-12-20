/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/cpu.h>
#include <arch/mmio.h>
#include <arch/pci_io_cfg.h>
#include <arch/romstage.h>
#include <console/console.h>
#include <cpu/x86/msr.h>
#include <halt.h>
#include <romstage_common.h>

#include <string.h>
#include "early_fabric.h"
#include "imc_smbus.h"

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
	const struct hswep_ddrio_feedback_config feedback[HSWEP_CHANNELS], unsigned int mask)
{
	if (!trace || !trace->count)
		return;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(mask & (1u << ch)))
			continue;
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
	if (cpuid_eax(1) != 0x306f2 || plan.channel_mask != 0xa ||
	    !mainboard_ddr4_policy(slots, &policy)) {
		printk(BIOS_ERR, "Haswell-EP common DDRIO profile unavailable\n");
		return false;
	}
	uint32_t mr[7];
	if (!hswep_plan_mrs(&inventory.candidate, inventory.candidate_mts, &policy, mr)) {
		printk(BIOS_ERR, "Haswell-EP JEDEC MR plan invalid\n");
		return false;
	}
	if (!hswep_configure_imc_geometry(&cfg, &plan))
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
		if (!hswep_program_timings(&cfg, csr, plan.channel_mask,
						  &inventory.candidate, inventory.candidate_mts))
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
		if (!hswep_start_ddrio_clock(cfg.global) ||
		    !hswep_ddrio_channel_stage(cfg.global, csr, plan.channel_mask, false)) {
			printk(BIOS_ERR, "Haswell-EP pre-PHY channel stage failed\n");
			return false;
		}
		if (!hswep_ddrio_common_init(cfg.global, pair, inventory.candidate_mts)) {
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
			if (!(plan.channel_mask & (1u << ch)))
				continue;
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
		capture_phy(trace, HSWEP_TRACE_PHY_BEFORE, &cfg, bus, csr, feedback, plan.channel_mask);
		/* Initial 50-ohm receiver policy is one supported reference
		 * termination mode; the board has not yet been trained.
		 */
		if (!hswep_ddrio_lane_init(cfg.global, feedback, plan.channel_mask, 50)) {
			printk(BIOS_ERR, "Haswell-EP byte-local PHY configuration failed\n");
			return false;
		}
		if (!hswep_prepare_ddrio(cfg.global)) {
			printk(BIOS_ERR, "Haswell-EP initial DDRIO calibration failed\n");
			return false;
		}
		if (!hswep_ddrio_channel_stage(cfg.global, csr, plan.channel_mask, true)) {
			printk(BIOS_ERR, "Haswell-EP post-PHY channel stage failed\n");
			return false;
		}
		capture_phy(trace, HSWEP_TRACE_PHY_AFTER, &cfg, bus, csr, feedback, plan.channel_mask);
		uint32_t ras_id = read_config(PCI_DEV(bus, 19, 1), 0);
		if (ras_id != 0x2f718086) {
			printk(BIOS_ERR, "Haswell-EP RAS ID=%08x expected=2f718086\n", ras_id);
			return false;
		}
		if (!hswep_jedec_init(&cfg, (void *)HSWEP_ECAM_FN(bus, 19, 1), csr, &plan,
				       inventory.candidate_mts, mr)) {
			printk(BIOS_ERR, "Haswell-EP JEDEC initialization incomplete\n");
			return false;
		}
		printk(BIOS_INFO, "Haswell-EP JEDEC sequencer ready; starting receive-enable\n");
		unsigned int aligned = 0, observed = 0;
		volatile void *ras = (void *)HSWEP_ECAM_FN(bus, 19, 1);
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
			if (!(plan.channel_mask & (1u << ch)))
				continue;
			unsigned int dev = 20 + ch / 2, fn = 2 + ch % 2;
			if (read_config(PCI_DEV(bus, dev, fn), 0) != ids[ch] + 0x20000) {
				printk(BIOS_ERR, "IMC CH%u rank/IOSAV unavailable\n", ch);
				continue;
			}
			volatile void *aux = (void *)HSWEP_ECAM_FN(bus, dev, fn);
			unsigned int ranks = plan.slot[ch][0].rank_mask;
			unsigned int rcven = 0, mpr = 0;
			for (unsigned int rank = 0; (ranks >> rank) != 0; rank++) {
				if (!(ranks & (1u << rank)))
					continue;
				feedback[ch].rank = rank;
				printk(BIOS_INFO, "IMC CH%u rank%u RCVEN start\n", ch, rank);
				enum hswep_rcven_result result = hswep_train_receive_enable(
					&cfg, ras, csr[ch], aux, &feedback[ch], ch,
					inventory.candidate_mts, mr, trace);
				if (result == HSWEP_RCVEN_ERROR)
					return false;
				if (result == HSWEP_RCVEN_MISSED)
					continue;
				rcven |= 1u << rank;
				if (!hswep_probe_mpr(&cfg, ras, csr[ch], &feedback[ch], ch, mr[3])) {
					printk(BIOS_ERR, "IMC CH%u rank%u MPR probe failed\n", ch, rank);
					return false;
				}
				mpr |= 1u << rank;
			}
			if (rcven == ranks)
				aligned |= 1u << ch;
			if (mpr == ranks)
				observed |= 1u << ch;
			printk(BIOS_INFO, "IMC CH%u rank masks present=%x aligned=%x MPR observed=%x\n",
			       ch, ranks, rcven, mpr);
		}
		printk(BIOS_INFO, "IMC channels present=%x aligned=%x MPR observed=%x\n",
		       plan.channel_mask, aligned, observed);
		if (aligned != plan.channel_mask || observed != plan.channel_mask)
			return false;
		printk(BIOS_INFO, "Haswell-EP receive-enable complete; further DRAM training pending\n");
	} else {
		printk(BIOS_ERR, "PCU clock request unavailable\n");
		return false;
	}
	return true;
}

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
	if (!hswep_collect_spd())
		printk(BIOS_ERR, "Haswell-EP SPD inventory incomplete\n");
	else if (!initialize_memory(trace))
		printk(BIOS_ERR, "Haswell-EP RAM initialization incomplete\n");
	mainboard_romstage_entry();
	/* Do not enter postcar or access CBMEM before DRAM is initialized. */
	die("DRAM initialization is not implemented\n");
}
