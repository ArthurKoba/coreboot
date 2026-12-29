/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/romstage.h>
#include <cbmem.h>
#include <commonlib/helpers.h>
#include <console/console.h>
#include <string.h>
#include <timer.h>
#include "../early_diag.h"
#include "hooks.h"

#if CONFIG(HASWELL_EP_SPPR_NATIVE)
#include "../sppr_native.h"
#include "../sppr_fields.h"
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
		unsigned int seg, addr;
		const struct hswep_spd_endpoint *ep = hswep_diag_slot(ch, 0, &seg, &addr);
		const bool rows = ep && hswep_sppr_supported_geometry(&ep->dimm);
		for (unsigned int rank = 0; rank < d->ranks; rank++) {
			const struct hswep_ppr_caps *p = &row_session.caps[ch][rank];

			printk(BIOS_INFO, "PPR CH%u rank=%u width=%u ecc=%u valid=%05x "
			       "soft=%05x hard=%05x mpr=%u rows=%u\n", ch, rank,
			       d->device_width, d->ecc, p->valid, p->soft, p->hard, p->status, rows);
		}
	}
}

bool hswep_diag_save_rows(const struct hswep_rcven_config *training, const uint32_t mrs[HSWEP_CHANNELS][7])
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
			p->status = hswep_read_ppr_caps(training, ch, rank, mrs[ch], p);
			if (p->status == MPR_UNSAFE)
				return false;
		}
	}
	/* Geometry expires on return. Row commands rebind each cached RCD. */
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		row_session.training.channel[ch].ddrio.rcd = NULL;
	const uint32_t *mr = mrs[__builtin_ctz(training->channel_mask)];
	row_session.mr0 = mr[0];
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
		row_session.mr2[ch] = mrs[ch][2];
	row_session.mr3 = mr[3];
	row_session.mr4 = mr[4];
	return true;
}
#endif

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
static bool dq_leased;
static struct stopwatch dq_deadline;
static struct {
	struct mono_time last;
	unsigned int hz, duty, period, on, phase, bursts;
	bool driven;
} pulse;

/* Gate complete IOSAV transfers, never change the memory PLL. Account
 * for time spent handling UART without issuing missed bursts in a row. */
static bool dq_in_window(void)
{
	if (!pulse.period)
		return true;
	struct mono_time now;

	timer_monotonic_get(&now);
	pulse.phase += mono_time_diff_microseconds(&pulse.last, &now);
	pulse.last = now;
	if (pulse.phase >= pulse.period) {
		pulse.phase %= pulse.period;
		pulse.driven = false;
	}
	if (pulse.phase >= pulse.on)
		return false;
	if (!pulse.driven)
		pulse.bursts++;
	pulse.driven = true;
	return true;
}

void hswep_early_diag_dq_keep(void)
{
	if (dq_leased)
		stopwatch_init_msecs_expire(&dq_deadline, 5000);
}

void hswep_early_diag_dq_status(void)
{
	const struct hswep_dq_status state = hswep_dq_state();

	printk(BIOS_INFO, "DQ-LOOP state=%s ch=%u rank=%u mask=%05x cycles=%u "
	       "r0=%05x r1=%05x n0=%u n1=%u leased=%u hz=%u duty=%u bursts=%u\n",
	       state.mask ? "active" : "off", state.channel, state.rank, state.mask,
	       state.cycles, state.masks[0], state.masks[1], state.transfers[0],
	       state.transfers[1], dq_leased, pulse.hz, pulse.duty, pulse.bursts);
}

static void dq_error(enum hswep_row_status status)
{
	if (status == ROW_UNSAFE) {
		hswep_abort_memory();
		early_stage = HSWEP_DIAG_FAILED;
	}
	printk(BIOS_ERR, "DQ-ERROR %s\n", status == ROW_CONTROL_FAILED ? "mask" :
	       status == ROW_INVALID ? "target" : status == ROW_UNSAFE ? "reset" : "io");
}

bool hswep_early_diag_dq_poll(void)
{
	if (dq_leased && stopwatch_expired(&dq_deadline)) {
		dq_leased = false;
		enum hswep_row_status stopped = hswep_dq_stop();

		if (stopped != ROW_CLEAN)
			dq_error(stopped);
		hswep_early_diag_dq_status();
		printk(BIOS_INFO, "EARLY DIAG stage=%s\n", hswep_early_diag_stage_name(early_stage));
		return false;
	}
	if (dq_leased && !dq_in_window())
		return true;
	enum hswep_row_status status = hswep_dq_poll();

	if (status == ROW_TRACED)
		return true;
	dq_leased = false;
	if (status != ROW_CLEAN) {
		dq_error(status);
		hswep_early_diag_dq_status();
		printk(BIOS_INFO, "EARLY DIAG stage=%s\n", hswep_early_diag_stage_name(early_stage));
	}
	return false;
}

/* Return ownership to the menu before any other hardware operation. */
bool hswep_early_diag_dq_command(enum hswep_early_diag_command command, const char *text)
{
	if (command == HSWEP_DIAG_STATUS || command == HSWEP_DIAG_HELP ||
	    command == HSWEP_DIAG_PING || command == HSWEP_DIAG_INVALID)
		return false;
	dq_leased = false;
	memset(&pulse, 0, sizeof(pulse));
	bool active = hswep_dq_state().mask != 0;
	enum hswep_row_status status = hswep_dq_stop();

	if (status != ROW_CLEAN) {
		dq_error(status);
		return true;
	}
	if (command == HSWEP_DIAG_DQ_SET) {
		struct hswep_dq_request req;

		if (!hswep_early_diag_sppr_window_open() || !hswep_dq_parse_set(text, &req)) {
			dq_error(ROW_INVALID);
			return true;
		}
		status = hswep_dq_select(&row_session, hswep_spd_inventory(),
					 req.channel, req.masks);
		if (status == ROW_TRACED) {
			pulse.hz = req.hz;
			pulse.duty = req.duty;
			if (req.hz) {
				pulse.period = (1000000 + req.hz / 2) / req.hz;
				pulse.on = pulse.period * req.duty / 100;
			}
			timer_monotonic_get(&pulse.last);
			dq_leased = true;
			hswep_early_diag_dq_keep();
		} else {
			dq_error(status);
		}
		return true;
	}
	if (command == HSWEP_DIAG_DQ_LOOP) {
		uint32_t target;

		if (!hswep_early_diag_sppr_window_open() || !hswep_dq_parse(text, &target)) {
			dq_error(ROW_INVALID);
			return true;
		}
		status = hswep_dq_start(&row_session, hswep_spd_inventory(), target >> 28,
					(target >> 20) & 1, target & 0x3ffff);
		if (status != ROW_TRACED)
			dq_error(status);
		return true;
	}
	if (command == HSWEP_DIAG_DQ_STOP)
		return true;
	if (active)
		hswep_early_diag_dq_status();
	return false;
}

/* MPR reads verify IOSAV and rank selection after CPU ownership. Do not
 * carry a previous row failure over a CPU test or lose occupied spares. */
static bool verify_row_session(void)
{
	struct hswep_rcven_config cfg = row_session.training;

	row_session.candidate = 0;
	if (!cfg.channel_mask)
		return false;
	for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++) {
		if (!(cfg.channel_mask & BIT(ch)))
			continue;
		unsigned int seg, addr;
		const struct hswep_spd_endpoint *ep = hswep_diag_slot(ch, 0, &seg, &addr);
		const uint32_t mr[7] = { [2] = row_session.mr2[ch], [3] = row_session.mr3 };
		struct hswep_ddrio_feedback_config *d = &cfg.channel[ch].ddrio;

		if (!ep || !d->ranks || d->ranks > ARRAY_SIZE(row_session.caps[ch]))
			return false;
		d->rcd = ep->dimm.rcd.valid ? &ep->dimm.rcd : NULL;
		for (unsigned int rank = 0; rank < d->ranks; rank++) {
			struct hswep_ppr_caps caps = { 0 };
			const struct hswep_ppr_caps *old = &row_session.caps[ch][rank];
			enum mpr_status status = hswep_read_ppr_caps(&cfg, ch, rank, mr, &caps);

			printk(BIOS_INFO, "IMC return CH%u rank%u MPR=%u valid=%05x\n",
			       ch, rank, status, caps.valid);
			if (status != MPR_COMPLETE || !caps.valid || caps.valid != old->valid ||
			    caps.soft != old->soft || caps.hard != old->hard)
				return false;
		}
	}
	return true;
}

/* One training plan per CAR session. A reset always restores the full inventory. */
static unsigned int selected_channels;

unsigned int hswep_diag_channel_mask(void)
{
	return selected_channels;
}

void hswep_early_diag_isolate(struct hswep_trace_plan *trace, unsigned int ch)
{
	if (!CONFIG(HASWELL_EP_MEMORY_SERVICE) || early_stage != HSWEP_DIAG_MEMORY ||
	    hswep_map_phase() != MAP_NONE || cbmem_online() || ch >= HSWEP_CHANNELS)
		return;
	selected_channels = 1u << ch;
	hswep_early_diag_rows(trace);
}

void hswep_early_diag_rows(struct hswep_trace_plan *trace)
{
	if (CONFIG(HASWELL_EP_MEMORY_SERVICE) && early_stage == HSWEP_DIAG_ECC) {
		if (hswep_resume_training() && verify_row_session()) {
			early_stage = HSWEP_DIAG_ROWS;
		} else {
			hswep_abort_memory();
			early_stage = HSWEP_DIAG_FAILED;
			printk(BIOS_ERR, "IMC return to IOSAV failed\n");
		}
		return;
	}
	if (early_stage != HSWEP_DIAG_MEMORY || hswep_map_phase() != MAP_NONE || cbmem_online()) {
		printk(BIOS_INFO, "EARLY DIAG invalid phase for row-mode\n");
		return;
	}
	bool ok = hswep_start_memory(trace, HSWEP_ROWS) && hswep_map_phase() == MAP_READY;
	early_stage = ok ? HSWEP_DIAG_ROWS : HSWEP_DIAG_FAILED;
}

void hswep_early_diag_row(const char *args, enum hswep_early_diag_command command)
{
	enum hswep_row_op op = ROW_TEST;
	if (command == HSWEP_DIAG_SOFT_PPR)
		op = ROW_REPAIR;
	else if (command == HSWEP_DIAG_SPPR_A5)
		op = ROW_SPPR_A5;
	else if (command == HSWEP_DIAG_DQ_TRACE)
		op = ROW_DQ_TRACE;
	const bool scan = command == HSWEP_DIAG_ROW_SCAN;
	static const char *const names[] = {
		[ROW_CLEAN] = "clean", [ROW_CANDIDATE] = "candidate", [ROW_UNSTABLE] = "unstable",
		[ROW_MULTIPLE] = "multiple", [ROW_SHARED] = "adjacent", [ROW_UNSUPPORTED] = "unsupported",
		[ROW_INVALID] = "invalid", [ROW_MISMATCH] = "mismatch", [ROW_VERIFIED] = "verified",
		[ROW_FAILED] = "failed", [ROW_IO_ERROR] = "io-error",
		[ROW_UNSAFE] = "reset-required", [ROW_OCCUPIED] = "occupied",
		[ROW_TRACED] = "traced", [ROW_NORMAL_WRITE] = "ordinary-write",
		[ROW_INCONCLUSIVE] = "inconclusive", [ROW_CONTROL_FAILED] = "control-failed",
	};
	struct hswep_sppr_request request;
	struct hswep_row_result result;
	char target[HSWEP_SPPR_LAB_ARG_LEN + 1] = "00000000000";

	memcpy(target, args, op == ROW_TEST ? 9 : 11);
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
				       op, &result);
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
	if (op == ROW_SPPR_A5)
		printk(BIOS_INFO, "MRS target=%s mr2-changed=%05x mr2-restored=%05x\n",
		       target, result.mr2_changed, result.mr2_restored);
	if (op == ROW_SPPR_A5 || op == ROW_DQ_TRACE)
		printk(BIOS_INFO, "DQ target=%s control=%05x changed=%05x select-errors=%05x\n",
		       target, result.control, result.changed, result.select_errors);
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
	struct hswep_ecc_snapshot before;
	bool ok;

	hswep_diag_ecc_snapshot(&before);
	if (full) {
		ok = hswep_walk_dram(hswep_current_map(), DRAM_TEST);
	} else {
		printk(BIOS_INFO, "MEMTEST begin windows=3 bytes=3145728\n");
		ok = hswep_probe_dram('V', hswep_current_map()->low_mib);
	}
	ok &= hswep_diag_ecc_result(&before);
	ok &= hswep_check_mca(HSWEP_MCA_DELTA);
	printk(BIOS_INFO, "MEMTEST %s %s\n", full ? "full" : "end", ok ? "passed" : "failed");
}

void hswep_early_diag_ecc_test(enum hswep_ecc_mode mode)
{
	if (early_stage != HSWEP_DIAG_ROWS || hswep_map_phase() != MAP_READY || cbmem_online()) {
		printk(BIOS_INFO, "ECC test requires rows-ready before NORMAL\n");
		return;
	}
	if (!hswep_ecc_test_supported(hswep_current_map(), mode)) {
		printk(BIOS_INFO, "ECC test unavailable for this memory configuration\n");
		return;
	}
	struct hswep_ecc_snapshot before;

	hswep_diag_ecc_snapshot(&before);
	bool ok = hswep_test_ecc_scrub(mode);

	ok &= hswep_diag_ecc_result(&before);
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
	hswep_run_postcar();
}
