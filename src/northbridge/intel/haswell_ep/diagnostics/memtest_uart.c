/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/mmio.h>
#include <cbmem.h>
#include <console/console.h>
#include <cpu/x86/msr.h>
#include <string.h>
#include <timer.h>
#include "../early_diag.h"
#include "../raminit_internal.h"
#include "hooks.h"
#include "memtest.h"

static struct mt_run run;
static struct stopwatch timer;
static struct hswep_ecc_snapshot before, after;
static unsigned int last_ms, reported;
/* A previous run may have left valid MCA records. Never clear the banks or
 * replace the platform's pre-SPD baseline when starting a new test. */
static struct hswep_mca_record baseline[MCA_BANKS_MASK], fault;
static unsigned int fault_bank;
static struct hswep_ecc_delta ecc;

static const char *ecc_status(void)
{
	if (!hswep_current_map()->ecc)
		return "off";
	if (ecc.unavailable)
		return "unavailable";
	if (ecc.overflow)
		return "overflow";
	if (ecc.prior_overflow)
		return "prior";
	return "ok";
}

bool mt_active(void)
{
	return run.state == MT_RUNNING || run.state == MT_PAUSED;
}

void mt_report(void)
{
	static const char *const states[] = {
		"idle", "running", "paused", "passed", "stopped", "failed", "limit",
	};

	printk(BIOS_INFO, "MT state=%s mask=%u pass=%u passes=%u test=%u phase=%u phases=%u "
	       "done=%u total=%u seconds=%u minutes=%u first=%u end=%u scope=%s "
	       "errors=%llu ecc=%s corrections=%u base=%llx lane=%u pair=%u\n",
	       states[run.state], run.mask,
	       run.pass, run.passes, run.test, run.phase + 1, mt_phases(run.test),
	       run.done, run.chunks, run.elapsed / 1000, run.minutes, run.first_mib, run.end_mib,
	       run.scope[0] ? run.scope : "***", (unsigned long long)run.errors,
	       ecc_status(), ecc.count, (unsigned long long)run.line_addr, run.lane, run.pair_bit);
	if (run.errors || run.test == MT_LINE)
		printk(BIOS_INFO, "MT dq01=%016llx dq10=%016llx stimulus=%u\n",
		       (unsigned long long)run.dq_high, (unsigned long long)run.dq_low,
		       run.stimulus);
	if (run.errors)
		printk(BIOS_ERR, "MT fault=%llx expected=%08x actual=%08x xor=%08x\n",
		       (unsigned long long)run.fault, run.expected, run.actual,
		       run.expected ^ run.actual);
	if (run.window_failed)
		printk(BIOS_ERR, "MT error=window\n");
	if (fault.status)
		printk(BIOS_ERR, "MT bank=%u status=%016llx addr=%llx misc=%llx\n", fault_bank,
		       (unsigned long long)fault.status, (unsigned long long)fault.addr,
		       (unsigned long long)fault.misc);
	if (ecc.changed)
		hswep_diag_ecc_delta(&before, &after, true);
}

static void check_health(void)
{
	hswep_diag_ecc_snapshot(&after);
	ecc = hswep_diag_ecc_delta(&before, &after, false);
	const unsigned int banks = mca_get_bank_count();

	for (unsigned int bank = 0; bank < banks; bank++) {
		struct hswep_mca_record record = hswep_read_mca(bank);

		if (!record.status || !memcmp(&record, &baseline[bank], sizeof(record)))
			continue;
		fault = record;
		fault_bank = bank;
		break;
	}
	if (ecc.changed || fault.status)
		run.state = MT_FAILED;
}

bool mt_command(const char *line)
{
	if (hswep_early_diag_current() != HSWEP_DIAG_ECC ||
	    hswep_map_phase() != MAP_DONE || cbmem_online())
		return false;
	if (!strncmp(line, "mt-run ", 7) && !mt_active()) {
		struct hswep_dram_range ranges[HSWEP_DRAM_RANGES];
		unsigned int n = hswep_dram_ranges(hswep_current_map(), ranges);

		const struct hswep_decoders *dev = hswep_current_decoders();
		struct mt_topology topology = {
			.map = hswep_current_map(),
			.ha_features = read32(dev->ha + 0x84),
			.close_page = read32(dev->imc + IMC_MCMTR) & 1,
		};

		for (unsigned int ch = 0; ch < HSWEP_CHANNELS; ch++)
			if (topology.map->rank_mask[ch])
				topology.width[ch] = 4U << ((read32(dev->channel[ch] + 0x80) >> 7) & 3);

		if (!mt_start(&run, line + 7, ranges, n, &topology))
			return false;
		reported = 0;
		fault.status = 0;
		const unsigned int banks = mca_get_bank_count();

		for (unsigned int bank = 0; bank < banks; bank++)
			baseline[bank] = hswep_read_mca(bank);
		hswep_diag_ecc_snapshot(&before);
		after = before;
		ecc = hswep_diag_ecc_delta(&before, &after, false);
		if (ecc.changed)
			run.state = MT_FAILED;
	} else if (!strcmp(line, "mt-pause") && run.state == MT_RUNNING) {
		run.state = MT_PAUSED;
		check_health();
	} else if (!strcmp(line, "mt-resume") && run.state == MT_PAUSED) {
		run.state = MT_RUNNING;
	} else if (!strcmp(line, "mt-stop") && mt_active()) {
		run.state = MT_STOPPED;
		check_health();
	} else {
		return false;
	}
	stopwatch_init(&timer);
	last_ms = 0;
	return true;
}

bool mt_poll(void)
{
	if (run.state != MT_RUNNING)
		return false;
	stopwatch_tick(&timer);
	unsigned int now = stopwatch_duration_msecs(&timer);
	bool busy = mt_tick(&run, now - last_ms);

	last_ms = now;
	bool due = run.state != MT_RUNNING || run.elapsed - reported >= 1000;
	/* Poll hardware after each line pattern, but keep UART rate bounded. */
	if (due || run.test == MT_LINE)
		check_health();
	if (due || run.state == MT_FAILED) {
		mt_report();
		reported = run.elapsed;
	}
	return busy;
}
