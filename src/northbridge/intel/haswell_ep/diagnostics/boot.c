/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/romstage.h>
#include <cbmem.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <halt.h>
#include <string.h>
#include <timer.h>
#include "../early_diag.h"
#include "../training_debug.h"
#include "hooks.h"

#if CONFIG(HASWELL_EP_SPPR_NATIVE)
#include "../sppr_native.h"
static struct hswep_row_session row_session;

void hswep_early_diag_row_status(void)
{
	if (!hswep_early_diag_sppr_window_open())
		return;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		const struct hswep_ddrio_feedback_config *d =
			&row_session.training.channel[ch].ddrio;

		if (!(row_session.training.channel_mask & BIT(ch)))
			continue;
		for (unsigned int rank = 0; rank < d->ranks; rank++) {
			const struct hswep_ppr_caps *p = &row_session.caps[ch][rank];

			printk(BIOS_INFO, "PPR CH%u rank=%u width=%u ecc=%u valid=%05x "
			       "soft=%05x hard=%05x mpr=%u\n", ch, rank, d->x4 ? 4 : 8,
			       d->ecc, p->valid, p->soft, p->hard, p->status);
		}
	}
}

bool hswep_diag_save_rows(const struct hswep_rcven_config *training, const uint32_t mr[7])
{
	row_session = (struct hswep_row_session){ .training = *training };
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(training->channel_mask & (1u << ch)))
			continue;
		const struct hswep_ddrio_feedback_config *d = &training->channel[ch].ddrio;

		if (d->ranks > ARRAY_SIZE(row_session.caps[ch]))
			return false;
		for (unsigned int rank = 0; rank < d->ranks; rank++) {
			struct hswep_ppr_caps *p = &row_session.caps[ch][rank];
			p->status = hswep_read_ppr_caps(training, ch, rank, mr, p);
			if (p->status == MPR_UNSAFE)
				return false;
		}
	}
	/* Geometry expires on return. Row commands rebind each cached RCD. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		row_session.training.channel[ch].ddrio.rcd = NULL;
	row_session.mr0 = mr[0];
	row_session.mr4 = mr[4];
	return true;
}
#endif

bool hswep_diag_prepare(struct hswep_trace_plan **trace)
{
	*trace = mainboard_trace_prepare();
	if (mainboard_early_diag_requested()) {
		mainboard_early_diag(*trace);
		die("EARLY DIAG unexpected return");
	}
	const bool hold = training_debug_armed() || (*trace && (*trace)->count);
	if (mainboard_early_diag_extended_window() && !hold)
		printk(BIOS_INFO, "EARLY DIAG NORMAL: source=no-accepted-request next=SPD\n");
	return hold;
}

static bool cpu_fill_ecc(bool checked)
{
	struct stopwatch sw;
	if (!checked && !hswep_current_map()->ecc)
		return true;
	printk(BIOS_INFO, "IMC initializing DRAM%s\n", checked ? " test" : " ECC");
	stopwatch_init(&sw);
	if (!hswep_walk_dram(hswep_current_map(), checked ? DRAM_TEST : DRAM_CLEAR)) {
		printk(BIOS_ERR, "IMC DRAM walk failed\n");
		return false;
	}
	printk(BIOS_INFO, "IMC DRAM walk completed in %u ms, CBMEM top=%08lx\n",
	       (unsigned int)stopwatch_duration_msecs(&sw), (unsigned long)cbmem_top());
	return true;
}

void hswep_debug_map(char command)
{
	const enum hswep_map_phase phase = hswep_map_phase();

	if (command == 'a' && (phase == MAP_READY || phase == MAP_DONE))
		hswep_report_decoders(hswep_current_decoders(), hswep_current_map());
	else if (command == 'N' && hswep_map_phase() == MAP_READY)
		hswep_finish_memory();
	else if (phase == MAP_DONE && (command == 'G' || command == 'K')) {
		if (cpu_fill_ecc(command == 'K'))
			hswep_boot_from_dram();
	} else if (phase == MAP_DONE && (command == 'H' || command == 'A'))
		printk(BIOS_INFO, "MAP CPU %c %s\n", command,
		       hswep_walk_dram(hswep_current_map(), command == 'A' ? DRAM_TEST : DRAM_SAMPLE) ?
		       "passed" : "failed");
	else if (phase == MAP_DONE && command != 'N')
		printk(BIOS_INFO, "MAP CPU %c %s\n", command,
		       hswep_probe_dram(command, hswep_current_map()->low_mib) ? "passed" : "failed");
	else
		printk(BIOS_INFO, "MAP command unavailable\n");
	printk(BIOS_INFO, "MAP END %c stage=%u\n", command, hswep_map_phase());
}

static enum hswep_early_diag_stage early_stage;

enum hswep_early_diag_stage hswep_early_diag_current(void)
{
	return early_stage;
}

const struct hswep_spd_endpoint *hswep_diag_slot(unsigned int ch, unsigned int slot,
	unsigned int *segment, unsigned int *address)
{
	struct hswep_dimm_slot slots[HSWEP_CHANNELS][HSWEP_SLOTS_PER_CHANNEL];

	const struct hswep_spd_inventory *inv = hswep_spd_inventory();
	if (ch >= HSWEP_CHANNELS || slot >= HSWEP_SLOTS_PER_CHANNEL ||
	    !mainboard_get_dimm_slots(inv, slots) ||
	    slots[ch][slot].state != HSWEP_SLOT_POPULATED ||
	    !slots[ch][slot].dimm)
		return NULL;
	for (unsigned int seg = 0; seg < ARRAY_SIZE(inv->endpoint); seg++)
		for (unsigned int sa = 0; sa < ARRAY_SIZE(inv->endpoint[seg]); sa++) {
			const struct hswep_spd_endpoint *ep = &inv->endpoint[seg][sa];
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

	/* A failed training pass can still have a complete SPD inventory in CAR.
	 * hswep_diag_slot checks the board route, scan and per-DIMM validity. */
	if (early_stage == HSWEP_DIAG_MEMORY ||
	    (hswep_map_phase() != MAP_DONE && early_stage != HSWEP_DIAG_ROWS && early_stage != HSWEP_DIAG_FAILED))
		return false;
	const struct hswep_spd_endpoint *ep = hswep_diag_slot(ch, slot, &seg, &addr);
	if (!ep)
		return false;
	const uint16_t crc = ddr_crc16(ep->raw, sizeof(ep->raw));
	report_cached_geometry(ep, seg, addr, crc);
	printk(BIOS_INFO, "SPD-CACHED CH%u slot=%u endpoint=%u:%02x bytes=%zu crc16=%04x\n",
	       ch, slot, seg, addr, sizeof(ep->raw), crc);
	report_cached_spd(ep, crc);
	return true;
}

bool hswep_early_diag_sppr_window_open(void)
{
	return hswep_early_diag_sppr_in_window(early_stage, hswep_map_phase() == MAP_READY, cbmem_online());
}

#if CONFIG(HASWELL_EP_SPPR_NATIVE)
void hswep_early_diag_rows(struct hswep_trace_plan *trace)
{
	if (early_stage != HSWEP_DIAG_MEMORY || hswep_map_phase() != MAP_NONE || cbmem_online()) {
		printk(BIOS_INFO, "EARLY DIAG invalid phase for row-mode\n");
		return;
	}
	bool ok = hswep_start_memory(trace, HSWEP_ROWS) && hswep_map_phase() == MAP_READY;
	early_stage = ok ? HSWEP_DIAG_ROWS : HSWEP_DIAG_FAILED;
}

void hswep_early_diag_row(const char *args, enum hswep_early_diag_command command)
{
	const bool repair = command == HSWEP_DIAG_SOFT_PPR;
	const bool scan = command == HSWEP_DIAG_ROW_SCAN;
	static const char *const names[] = {
		[ROW_CLEAN] = "clean", [ROW_CANDIDATE] = "candidate", [ROW_UNSTABLE] = "unstable",
		[ROW_MULTIPLE] = "multiple", [ROW_SHARED] = "adjacent", [ROW_UNSUPPORTED] = "unsupported",
		[ROW_INVALID] = "invalid", [ROW_MISMATCH] = "mismatch", [ROW_VERIFIED] = "verified",
		[ROW_FAILED] = "failed", [ROW_IO_ERROR] = "io-error",
		[ROW_UNSAFE] = "reset-required", [ROW_OCCUPIED] = "occupied",
	};
	struct hswep_sppr_request request;
	struct hswep_row_result result;
	char target[HSWEP_SPPR_LAB_ARG_LEN + 1] = "00000000000";

	memcpy(target, args, repair ? 11 : 9);
	if (!hswep_early_diag_sppr_window_open() ||
	    !hswep_sppr_lab_parse(target, 11, &request)) {
		printk(BIOS_INFO, "EARLY DIAG invalid row target or phase\n");
		return;
	}
	enum hswep_row_status status;
	unsigned int checked;

	if (scan) {
		status = hswep_row_scan(&row_session, hswep_spd_inventory(), &request,
					&result, &checked);
	} else {
		status = hswep_row_run(&row_session, hswep_spd_inventory(), &request,
				       repair, &result);
		checked = result.checked;
	}
	if (status == ROW_UNSAFE) {
		hswep_abort_memory();
		early_stage = HSWEP_DIAG_FAILED;
	}
	if (scan) {
		for (unsigned int i = 0; i < 4; i++)
			target[8 - i] = "0123456789abcdef"[(request.address.row >> (4 * i)) & 15];
	}
	target[9] = '\0';
	printk(BIOS_INFO, "ROW target=%s status=%s first=%05x repeat=%05x adjacent=%05x "
	       "after=%05x soft=%u issued=%s checked=%u\n", target, names[status],
	       result.before, result.repeat, result.adjacent, result.after, result.supported,
	       result.issued == ROW_ISSUE_UNKNOWN ? "unknown" : result.issued ? "1" : "0",
	       checked);
}
#endif

void hswep_early_diag_memtest(bool full)
{
	/* The destructive probe owns scratch memory only before ECC and CBMEM. */
	if (early_stage != HSWEP_DIAG_ECC || hswep_map_phase() != MAP_DONE || cbmem_online()) {
		printk(BIOS_INFO, "MEMTEST unavailable: requires map-done before ECC\n");
		return;
	}
	if (full) {
		const bool ok = hswep_walk_dram(hswep_current_map(), DRAM_TEST);
		printk(BIOS_INFO, "MEMTEST full %s\n", ok ? "passed" : "failed");
		return;
	}
	printk(BIOS_INFO, "MEMTEST begin windows=3 bytes=3145728\n");
	const bool ok = hswep_probe_dram('V', hswep_current_map()->low_mib);
	printk(BIOS_INFO, "MEMTEST end %s\n", ok ? "passed" : "failed");
}

void hswep_early_diag_ecc_test(enum hswep_ecc_mode mode)
{
	if (early_stage != HSWEP_DIAG_ROWS || hswep_map_phase() != MAP_READY || cbmem_online()) {
		printk(BIOS_INFO, "ECC test requires rows-ready before NORMAL\n");
		return;
	}
	bool ok = hswep_test_ecc_scrub(mode);
	printk(BIOS_INFO, "ECC test %s\n", ok ? "passed" : "failed");
	early_stage = hswep_early_diag_next(HSWEP_DIAG_ECC, ok);
}

void hswep_early_diag_step(struct hswep_trace_plan *trace, bool single_step)
{
	bool ok;

	switch (early_stage) {
	case HSWEP_DIAG_ROWS:
		ok = hswep_map_phase() == MAP_READY && hswep_finish_memory();
		break;
	case HSWEP_DIAG_MEMORY:
		if (!single_step) {
			/* IOSAV completes the fill and NORMAL together, before CBMEM. */
			ok = hswep_start_boot_memory(trace);
			early_stage = hswep_early_diag_next(HSWEP_DIAG_ECC, ok);
			return;
		}
		ok = hswep_start_memory(trace, HSWEP_NORMAL) && hswep_map_phase() == MAP_DONE;
		break;
	case HSWEP_DIAG_ECC:
		ok = hswep_map_phase() == MAP_DONE && cpu_fill_ecc(false);
		break;
	case HSWEP_DIAG_CBMEM:
		ok = hswep_map_phase() == MAP_DONE && hswep_init_cbmem();
		break;
	default:
		return;
	}
	early_stage = hswep_early_diag_next(early_stage, ok);
}

bool hswep_early_diag_boot(void)
{
	if (!hswep_early_diag_can_handoff(early_stage, hswep_map_phase() == MAP_DONE, cbmem_online()) ||
	    !hswep_prepare_handoff()) {
		early_stage = HSWEP_DIAG_FAILED;
		printk(BIOS_ERR, "EARLY DIAG PostCAR handoff blocked\n");
		return false;
	}
	if (mainboard_early_diag_extended_window())
		printk(BIOS_INFO, "EARLY DIAG NORMAL: source=operator next=PostCAR\n");
	hswep_run_postcar();
}
