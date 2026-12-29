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
#include <memory_info.h>
#include <reset.h>
#include <smbios.h>
#include <timer.h>
#include <romstage_common.h>
#include <romstage_handoff.h>
#include <southbridge/intel/wellsburg/pm.h>

#include <string.h>
#include "ddr4_profile.h"
#include "ecc.h"
#include "early_diag.h"
#include "early_fabric.h"
#include "pcu.h"
#include "romstage.h"
#include "training_debug.h"
#include "training_cache.h"
#include "diagnostics/hooks.h"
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

	/* Standard limit. OC requires a separate population and uncore check. */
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
static struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];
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

/* Keep the standard candidate until the board has qualified every DIMM. */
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
	if (CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)) {
		const int bus = hswep_uncore_bus();
		uint32_t capid5 = UINT32_MAX;
		uint32_t clock = UINT32_MAX;

		if (bus >= 0) {
			capid5 = read_config(PCI_DEV(bus, 30, 3), 0x98);
			if (read_config(PCI_DEV(bus, 30, 1), 0) == HSWEP_PCU1_ID)
				clock = read_config(PCI_DEV(bus, 30, 1), 0x98);
		}
		printk(BIOS_INFO,
		       "Haswell-EP DDR research capture: CPUID=%08x CAPID1=%08x CAPID3=%08x CAPID5=%08x PCU1_98=%08x\n",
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

			if (ep->excluded || !ep->valid)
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
bool hswep_spd_io(struct hswep_smbus_io *io)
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

bool hswep_prepare_spd_bus(struct hswep_smbus_io *io)
{
	if (!hswep_spd_io(io))
		return false;
	uint32_t init = spd_read_config(io->ctx, 0xb4);
	if (!hswep_imc_prepare_spd(io)) {
		printk(BIOS_ERR, "Haswell-EP pre-SPD reset state not qualified\n");
		spd_controller_uncertain = true;
		return false;
	}
	printk(BIOS_INFO, "Haswell-EP pre-SPD INIT=%08x -> %08x\n",
	       init, spd_read_config(io->ctx, 0xb4));
	if (!mainboard_pre_spd()) {
		printk(BIOS_ERR, "Mainboard pre-SPD preparation failed\n");
		spd_controller_uncertain = true;
		return false;
	}
	return true;
}

bool hswep_collect_spd(void)
{
	struct hswep_smbus_io io;
	bool timing_error = false;
	const unsigned int mask = CONFIG(HASWELL_EP_MEMORY_SERVICE) ?
		hswep_diag_channel_mask() : 0;

	memset(&inventory, 0, sizeof(inventory));
	if (!hswep_prepare_spd_bus(&io))
		return false;
	for (unsigned int seg = 0; seg < 2; seg++) {
		for (unsigned int sa = 0; sa < 8; sa++) {
			struct hswep_spd_endpoint *ep = &inventory.endpoint[seg][sa];

			/* Keep the electrical inventory intact. Only selected DIMMs
			 * constrain training, but a bus timeout is always fatal. */
			ep->excluded = mask && !mainboard_spd_selected(mask, seg, sa);
			ep->result = hswep_smbus_read_ddr4_spd(&io, seg, sa, ep->raw);
			printk(BIOS_INFO, "SPD segment %u address %02x: result=%u\n",
			       seg, 0x50 + sa, ep->result);
			if (ep->result == HSWEP_SMBUS_NO_RESPONSE)
				continue;
			if (ep->result == HSWEP_SMBUS_BAD_SPD ||
			    ep->result == HSWEP_SMBUS_ERROR) {
				timing_error |= !ep->excluded;
				continue;
			}
			if (ep->result != HSWEP_SMBUS_OK) {
				spd_controller_uncertain = true;
				return false;
			}
			hswep_report_spd_ppr(seg, sa, ep->raw, sizeof(ep->raw));
			ep->decode_status = spd_decode_ddr4(&ep->dimm, ep->raw);
			if (ep->decode_status != SPD_STATUS_OK) {
				timing_error |= !ep->excluded;
				printk(BIOS_ERR, "DDR4 SPD decode failed: %d\n", ep->decode_status);
				continue;
			}
			ep->valid = true;
			if (!ep->excluded)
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
				timing_error |= !ep->excluded;
				continue;
			}
			if (ep->excluded)
				continue;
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
	if (!CONFIG(HASWELL_EP_DIAGNOSTICS) || !trace || !trace->count)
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

static enum hswep_map_phase map_state;

enum hswep_map_phase hswep_map_phase(void)
{
	return map_state;
}

const struct hswep_memory_map *hswep_current_map(void)
{
	return &memory_map;
}

const struct hswep_decoders *hswep_current_decoders(void)
{
	return &decoders;
}

void hswep_abort_memory(void)
{
	map_state = MAP_FAILED;
}

uintptr_t cbmem_top_chipset(void)
{
	return ((uintptr_t)memory_map.low_mib << 20) - CONFIG_SMM_TSEG_SIZE;
}

void fill_postcar_frame(struct postcar_frame *pcf)
{
	/* Cover CBMEM and TSEG with a single naturally aligned MTRR. */
	const uintptr_t top = cbmem_top() + CONFIG_SMM_TSEG_SIZE;

	postcar_frame_add_mtrr(pcf, top - 32 * MiB, 32 * MiB, MTRR_TYPE_WRBACK);
}

bool hswep_init_cbmem(void)
{
	cbmem_initialize_empty();
	return cbmem_online();
}

/* Use the exact slot mapping and data rate accepted by RAM init. */
static void save_dimm_info(void)
{
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		for (unsigned int slot = 0; slot < HSWEP_SLOTS_PER_CHANNEL; slot++) {
			const struct hswep_dimm_slot *s = &slots[ch][slot];

			if (s->state != HSWEP_SLOT_POPULATED)
				continue;
			if (spd_add_smbios17_ddr4(ch, slot, inventory.candidate_mts,
						  s->dimm) != CB_SUCCESS)
				printk(BIOS_WARNING, "Cannot save DIMM info CH%u slot%u\n",
				       ch, slot);
		}
	}

	struct memory_info *info = cbmem_find(CBMEM_ID_MEMINFO);
	if (info)
		info->ecc_type = memory_map.ecc ? MEMORY_ARRAY_ECC_SINGLE_BIT :
			MEMORY_ARRAY_ECC_NONE;
}

bool hswep_prepare_handoff(void)
{
	if (!cbmem_online() || romstage_handoff_init(false) < 0)
		return false;
	if (CONFIG(GENERATE_SMBIOS_TABLES))
		save_dimm_info();
	hswep_stash_training();
	return true;
}

void __noreturn hswep_run_postcar(void)
{
	printk(BIOS_INFO, "IMC leaving CAR for postcar\n");
	prepare_and_run_postcar();
}

void __noreturn hswep_boot_from_dram(void)
{
	if (!hswep_init_cbmem() || !hswep_prepare_handoff())
		die("Unable to initialize romstage handoff\n");
	hswep_run_postcar();
}

bool hswep_begin_normal(void)
{
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		training_debug_release();
	map_state = MAP_FAILED;
	return hswep_enter_normal(&decoders, &memory_map) &&
	       hswep_pcu_notify(PCU_PHASE_MEMORY);
}

bool hswep_resume_training(void)
{
	if (!CONFIG(HASWELL_EP_MEMORY_SERVICE) || map_state != MAP_DONE || cbmem_online())
		return false;
	map_state = MAP_FAILED;
	if (!hswep_leave_normal(&decoders, &memory_map))
		return false;
	map_state = MAP_READY;
	return true;
}

bool hswep_finish_memory(void)
{
	return hswep_begin_normal() && hswep_complete_handoff(&decoders, &memory_map) &&
	       hswep_finish_normal();
}

bool hswep_finish_normal(void)
{
	printk(BIOS_INFO, "IMC NORMAL MRC_DONE MCMTR=%08x INIT=%08x\n",
	       read32(decoders.imc + IMC_MCMTR), read32(decoders.imc + IMC_INIT_STATE));
	bool ok = hswep_test_dram(memory_map.low_mib);
	if (ok)
		map_state = MAP_DONE;
	printk(BIOS_INFO, "MAP CPU test %s\n", ok ? "passed" : "failed");
	return ok;
}

static bool full_training(struct hswep_rcven_config *training,
			  const struct hswep_imc_geometry *plan, const uint32_t mrs[HSWEP_CHANNELS][7],
			  unsigned int rx_channels, struct hswep_trace_plan *trace)
{
	uint8_t trained[HSWEP_CHANNELS];
	unsigned int aligned = 0, centered = 0, leveled = 0;
	uint8_t read_ranks[HSWEP_CHANNELS] = { 0 };

	/* Even a saturated offset has a defined endpoint. Exercise every
	 * populated channel and report its measured DQS window separately.
	 */
	enum hswep_rcven_result result = hswep_train_receive_enable(
		training, mrs[__builtin_ctz(plan->channel_mask)], trace, trained);
	if (result == HSWEP_RCVEN_UNSAFE)
		die("IMC recovery incomplete; controller reset required\n");
	if (result == HSWEP_RCVEN_ERROR)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan->channel_mask & (1u << ch)))
			continue;
		unsigned int ranks = plan->slot[ch][0].rank_mask;
		unsigned int rcven = trained[ch];
		unsigned int mpr = 0;
		for (unsigned int rank = 0; (ranks >> rank) != 0; rank++) {
			if (!(rcven & (1u << rank)))
				continue;
			struct hswep_mpr_result read;
			enum mpr_status status = hswep_train_read_mpr(
				training, ch, rank, mrs[ch][3], &read);
			if (status == MPR_UNSAFE)
				die("IMC MPR cleanup failed; reinitialize IMC\n");
			if (CONFIG(HASWELL_EP_DIAGNOSTICS))
				training_debug_center(ch, rank, &read, status);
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
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!read_ranks[ch])
			continue;
		unsigned int passed = 0;
		for (unsigned int rank = 0; read_ranks[ch] >> rank; rank++) {
			if (!(read_ranks[ch] & (1u << rank)))
				continue;
			struct hswep_wl_result wl;
			enum hswep_wl_status status = hswep_train_write_level(
				training, ch, rank, mrs[ch], &wl);
			if (status == WL_UNSAFE)
				die("IMC write leveling cleanup failed; reinitialize IMC\n");
			if (CONFIG(HASWELL_EP_DIAGNOSTICS))
				training_debug_wl(ch, rank, &wl, status);
			printk(BIOS_INFO, "IMC CH%u rank%u WL valid=%05x min=%u "
			       "TxDQS0=%u/%u status=%u\n", ch, rank, wl.valid,
			       wl.min_width, wl.delay[0], wl.delay[1], status);
			if (status == WL_ERROR)
				return false;
			if (status == WL_COMPLETE)
				passed |= 1u << rank;
		}
		if (passed == plan->slot[ch][0].rank_mask)
			leveled |= 1u << ch;
	}
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		training_debug_bind(training, mrs, trained);
	printk(BIOS_INFO, "IMC channels present=%x aligned=%x MPR centered=%x WL=%x\n",
	       plan->channel_mask, aligned, centered, leveled);
	if (rx_channels != plan->channel_mask || aligned != plan->channel_mask ||
	    centered != plan->channel_mask || leveled != plan->channel_mask)
		return false;
	/* Explicit diagnostics may capture RX and WL even without a TX profile. */
	if (!hswep_tx_rate_supported(training->mts)) {
		printk(BIOS_INFO, "IMC diagnostics stop before TX at %u MT/s\n", training->mts);
		return false;
	}
	unsigned int written = 0;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(leveled & (1u << ch)))
			continue;
		struct hswep_tx_result tx;
		enum hswep_wl_status status = hswep_train_write_read(training, ch, &tx);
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
	if (written != plan->channel_mask)
		return false;
	unsigned int tx_centered = 0;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(written & (1u << ch)))
			continue;
		unsigned int passed = 0;
		for (unsigned int rank = 0; plan->slot[ch][0].rank_mask >> rank; rank++) {
			struct hswep_tx_eye eye;
			enum hswep_wl_status status = hswep_train_tx_eye(
				training, ch, rank, &eye);
			if (status == WL_UNSAFE)
				die("IMC TxDQ cleanup failed; reinitialize IMC\n");
			unsigned int min_width = HSWEP_TX_PHASES;
			const unsigned int bits = ddrio_nibbles(&training->channel[ch].ddrio);
			for (unsigned int b = 0; b < bits; b++)
				min_width = MIN(min_width, eye.width[b]);
			printk(BIOS_INFO, "IMC CH%u rank%u TxDQ valid=%05x errors=%05x "
			       "min=%u status=%u\n", ch, rank, eye.valid, eye.errors,
			       min_width, status);
			if (status == WL_ERROR)
				return false;
			if (status == WL_COMPLETE)
				passed |= 1u << rank;
		}
		if (passed == plan->slot[ch][0].rank_mask)
			tx_centered |= 1u << ch;
	}
	return tx_centered == plan->channel_mask;
}

/* In the diagnostic console, only an explicit ddr-max requests an OC bin.
 * A zero ceiling leaves the standard SPD/DMFC candidate unchanged.
 */
static struct hswep_ddr_limit ddr_limit = {
	.mts = CONFIG(HASWELL_EP_DIAGNOSTICS) ? 0 : 2666,
};

void hswep_set_ddr_limit(const char *text)
{
	if (CONFIG(HASWELL_EP_DIAGNOSTICS) && hswep_parse_ddr_limit(text, &ddr_limit))
		printk(BIOS_INFO, "DDR limit %u MT/s WTR floors %u/%u until reset\n",
		       ddr_limit.mts, ddr_limit.wtr_s, ddr_limit.wtr_l);
}

static bool replayed;
static bool force_training;
static bool diagnostic_training;

void hswep_force_training(bool diagnostic)
{
	force_training = true;
	diagnostic_training |= diagnostic;
}

bool hswep_initialize_memory(struct hswep_trace_plan *trace, enum hswep_memory_target target)
{
	struct hswep_imc_geometry plan;
	struct hswep_imc_config cfg = { .global = hswep_imc0_config() };
	struct hswep_memory_caps caps;
	int bus = hswep_uncore_bus();

	if (!cfg.global || bus < 0 || !inventory.candidate_mts ||
	    !mainboard_get_dimm_slots(&inventory, slots))
		return false;

	if (!hswep_plan_imc_geometry(slots, &plan) ||
	    !hswep_read_memory_caps(&caps) || (caps.capid3 & plan.channel_mask))
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (read_config(PCI_DEV(bus, 19, ch + 2), 0) != 0x2faa8086u + (ch << 16))
			return false;
		cfg.channel[ch] = (void *)HSWEP_ECAM_FN(bus, 19, ch + 2);
	}
	if (CONFIG(HASWELL_EP_DDR4_UDIMM_OC)) {
		const unsigned int rate = hswep_select_udimm_oc(&plan, &inventory.common_timings,
			caps.capid1, caps.capid3, rdmsr(HSWEP_UNCORE_RATIO_LIMIT_MSR).lo,
			ddr_limit.mts, &inventory.candidate);
		if (rate) {
			inventory.candidate_mts = rate;
			caps.max_mts = rate;
			printk(BIOS_INFO, "IMC UDIMM OC: DDR4-%u CL=%u CWL=%u tCK=%u ps\n",
			       rate, inventory.candidate.cas, hswep_ddr4_bin_for_rate(rate)->cwl,
			       inventory.candidate.tck_ps);
		}
	}
	const bool custom_wtr = CONFIG(HASWELL_EP_DIAGNOSTICS) &&
		hswep_apply_wtr_floors(&ddr_limit, &inventory.candidate);
	/* Reject unsupported populations before changing any controller state. */
	struct hswep_ddr4_policy policy[HSWEP_CHANNELS] = { 0 };
	const uint32_t cpu_id = cpuid_eax(1);
	if (cpu_id != 0x306f2 || !mainboard_ddr4_policy(slots, inventory.candidate_mts, policy)) {
		printk(BIOS_ERR, "Haswell-EP common DDRIO profile unavailable\n");
		return false;
	}
	if (CONFIG(HASWELL_EP_EXPERIMENTAL_DDR4))
		printk(BIOS_WARNING, "IMC experimental DDR4 profiles and timings enabled\n");
	if (CONFIG(HASWELL_EP_DDR4_2400_DRAFT))
		hswep_diag_draft(&caps, &plan);
	const bool diagnostics = CONFIG(HASWELL_EP_DIAGNOSTICS) &&
		(diagnostic_training || (trace && trace->count) || training_debug_armed());
	if (!diagnostics && !hswep_tx_rate_supported(inventory.candidate_mts)) {
		printk(BIOS_ERR, "Haswell-EP TX training unavailable at %u MT/s\n",
		       inventory.candidate_mts);
		return false;
	}
	const bool rdimm = plan.slot[__builtin_ctz(plan.channel_mask)][0].rcd.valid;
	const unsigned int first = __builtin_ctz(plan.channel_mask);
	uint32_t mrs[HSWEP_CHANNELS][7] = { 0 };
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(plan.channel_mask & (1u << ch)))
			continue;
		if (!hswep_plan_mrs(&inventory.candidate, inventory.candidate_mts,
				    &policy[ch], mrs[ch])) {
			printk(BIOS_ERR, "IMC CH%u JEDEC MR plan invalid\n", ch);
			return false;
		}
	}
	const uint32_t capid4 = read_config(PCI_DEV(bus, 30, 3), 0x94);
	if (CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS))
		hswep_diag_ddr_plan(bus, capid4, read_config(PCI_DEV(bus, 30, 3), 0x98),
				    &plan, mrs[first]);
	if (capid4 == UINT32_MAX || !hswep_configure_imc_geometry(&cfg, &plan))
		return false;
	printk(BIOS_INFO, "Haswell-EP IMC geometry programmed: %u MiB channels=%02x ECC-capable=%u\n",
	       plan.total_mib, plan.channel_mask, plan.ecc);
	/* Legacy PCI and ECAM must identify the same PCU function. */
	if (read_config(PCI_DEV(bus, 30, 1), 0) != HSWEP_PCU1_ID) {
		printk(BIOS_ERR, "PCU clock function unavailable\n");
		return false;
	}
	if (!hswep_pcu_notify(PCU_PHASE_UNCORE))
		return false;
	const enum hswep_clock_request_result clock = hswep_request_mem_clock(
		(void *)HSWEP_ECAM_FN(bus, 30, 1), cfg.global,
		inventory.candidate_mts, caps.max_mts);
	if (clock == HSWEP_CLOCK_RESET_REQUIRED) {
		map_state = MAP_RESET_REQUIRED;
		return true;
	} else if (clock == HSWEP_CLOCK_MATCH) {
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
		if (!hswep_program_timings(&cfg, csr, &plan, &inventory.candidate,
					   inventory.candidate_mts))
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
			const struct dimm_attr_ddr4_st *dimm = slots[ch][0].dimm;
			if (dimm) {
				feedback[ch].ranks = dimm->ranks;
				feedback[ch].rank1_mirrored = plan.slot[ch][0].rank1_mirrored;
				feedback[ch].ecc = dimm->ecc_extension;
				feedback[ch].device_width = 4u << dimm->sdram_width;
				if (dimm->rcd.valid)
					feedback[ch].rcd = &dimm->rcd;
			}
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
			if (CONFIG(HASWELL_EP_DIAGNOSTICS))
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
			.read_dqs_offset = policy[first].read_dqs_offset,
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
		if (CONFIG(HASWELL_EP_DIAGNOSTICS))
			for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
				if (plan.channel_mask & (1u << ch))
					training_debug_mrs(mrs[ch]);
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (CONFIG(HASWELL_EP_DIAGNOSTICS) && (plan.channel_mask & (1u << ch)))
				training_debug_apply(DBG_JEDEC, ch, &feedback[ch], csr[ch],
						     training.channel[ch].aux);
		if (!hswep_jedec_init(&cfg, ras, csr, &plan,
				       inventory.candidate_mts, mrs)) {
			printk(BIOS_ERR, "Haswell-EP JEDEC initialization incomplete\n");
			return false;
		}
		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (CONFIG(HASWELL_EP_DIAGNOSTICS) && (plan.channel_mask & (1u << ch)))
				training_debug_apply(DBG_RX, ch, &feedback[ch], csr[ch], NULL);
		unsigned int rx_channels;
		if (!hswep_ddrio_calibrate_rx(&training, mrs[first][5], &rx_channels))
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
			if (CONFIG(HASWELL_EP_DIAGNOSTICS) && (plan.channel_mask & (1u << ch)))
				training_debug_apply(DBG_POST_RX, ch, &feedback[ch], csr[ch], NULL);
		capture_phy(trace, HSWEP_TRACE_PHY_AFTER, &cfg, bus, csr, feedback);
		printk(BIOS_INFO, "Haswell-EP RX channels present=%x calibrated=%x\n",
		       plan.channel_mask, rx_channels);
		struct stopwatch sw;
		stopwatch_init(&sw);
		const bool cacheable = !diagnostics && !custom_wtr &&
			target != HSWEP_ROWS &&
			rx_channels == plan.channel_mask &&
			hswep_prepare_training_cache(slots, &inventory, &caps, cpu_id, capid4,
						     plan.channel_mask, mrs);
		enum hswep_cache_status cache = cacheable && !force_training ?
			hswep_restore_training(&training) : CACHE_MISS;
		replayed = cache != CACHE_MISS;
		if (cache == CACHE_FAILED)
			return false;
		if (!replayed) {
			if (!full_training(&training, &plan, mrs, rx_channels, trace))
				return false;
			if (cacheable)
				hswep_capture_training(&training);
		}
		printk(BIOS_INFO, "IMC %s CH=%x in %u ms\n",
		       replayed ? "fast boot: verified cached training" : "full training",
		       plan.channel_mask, (unsigned int)stopwatch_duration_msecs(&sw));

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
		if (CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS))
			hswep_diag_ddr_trained((void *)HSWEP_ECAM_FN(bus, 30, 1),
						&caps, uncore.lo, rdimm);
		if (target == HSWEP_ROWS && (!CONFIG(HASWELL_EP_SPPR_NATIVE) ||
		    (caps.capid6 & BIT(29)) || !hswep_diag_save_rows(&training, mrs))) {
			hswep_abort_memory();
			return false;
		}
		map_state = MAP_READY;
		printk(BIOS_INFO, "IMC DRAM map ready low=%u top=%u MiB\n",
		       memory_map.low_mib, memory_map.top_mib);
		if (target == HSWEP_IOSAV || target == HSWEP_ROWS)
			return true;
		if (!CONFIG(HASWELL_EP_DIAGNOSTICS) || !training_debug_armed())
			return hswep_finish_memory();
		printk(BIOS_INFO, "IMC debug hold before NORMAL\n");
	} else {
		printk(BIOS_ERR, "PCU clock request unavailable\n");
		return false;
	}
	return true;
}

/* PCU changes and rejected cache restores both need a clean controller.
 * Do not replay a diagnostic command across a reset.
 */
bool hswep_start_memory(struct hswep_trace_plan *trace, enum hswep_memory_target target)
{
	const bool inventory_ok = hswep_collect_spd();
	bool initialized = inventory_ok && hswep_initialize_memory(trace, target);
	const bool retry = initialized && map_state == MAP_RESET_REQUIRED;

	/* The replay marker covers NORMAL, the CPU probe and the final MCA
	 * check as well as the IOSAV probe. A PCU reset precedes all of them.
	 */
	if (initialized && !retry && target == HSWEP_IOSAV)
		initialized = map_state == MAP_READY && hswep_finish_boot_memory() &&
			      map_state == MAP_DONE;
	if (!initialized && replayed) {
		/* Preserve the reset marker so the next attempt cannot replay. */
		printk(BIOS_WARNING, "IMC cache rejected, resetting for full training\n");
		board_reset();
	}
	if (wellsburg_arm_dram_reset(retry)) {
		if (CONFIG(HASWELL_EP_DIAGNOSTICS) && ddr_limit.mts)
			printk(BIOS_INFO, "Repeat ddr-max %u %02u %02u before step after reset\n",
			       ddr_limit.mts, ddr_limit.wtr_s, ddr_limit.wtr_l);
		printk(BIOS_INFO, "PCU clock ratio changed, resetting to apply it\n");
		board_reset();
	}
	if (retry) {
		printk(BIOS_ERR, "PCU ratio still requires reset or reset marker unavailable\n");
		map_state = MAP_FAILED;
		return false;
	}
	if (!inventory_ok)
		printk(BIOS_ERR, "Haswell-EP SPD inventory incomplete\n");
	else if (!initialized)
		printk(BIOS_ERR, "Haswell-EP RAM initialization incomplete\n");
	return initialized;
}

bool hswep_start_boot_memory(struct hswep_trace_plan *trace)
{
	hswep_check_mca(HSWEP_MCA_SNAPSHOT);
	return hswep_start_memory(trace, HSWEP_IOSAV);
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

	struct hswep_trace_plan *trace = NULL;
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		trace = mainboard_trace_prepare();
	if (trace)
		hswep_start_memory(trace, HSWEP_NORMAL);
	else if (hswep_start_boot_memory(trace))
		hswep_boot_from_dram();
	if (CONFIG(HASWELL_EP_DIAGNOSTICS))
		mainboard_romstage_entry();
	die("Haswell-EP memory initialization or handoff failed\n");
}
