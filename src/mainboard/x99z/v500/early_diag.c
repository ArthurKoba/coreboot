/* SPDX-License-Identifier: GPL-2.0-only */

#include <arch/io.h>
#include <cbmem.h>
#include <cpu/intel/haswell_ep/ratio.h>
#include <console/console.h>
#include <console/uart.h>
#include <delay.h>
#include <drivers/uart/uart8250reg.h>
#include <halt.h>
#include <reset.h>
#include <string.h>
#include <southbridge/intel/common/pmutil.h>
#include <southbridge/intel/wellsburg/pm.h>
#include <northbridge/intel/haswell_ep/early_diag.h>
#include <northbridge/intel/haswell_ep/diagnostics/memtest.h>
#include <northbridge/intel/haswell_ep/raw_diag.h>
#include <northbridge/intel/haswell_ep/romstage.h>
#include <northbridge/intel/haswell_ep/training_debug.h>
#if CONFIG(HASWELL_EP_SPPR_DRY_RUN)
#include <northbridge/intel/haswell_ep/sppr_lab.h>
#endif
#if CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)
#include <northbridge/intel/haswell_ep/ddr_diag_menu.h>
#endif

#include <northbridge/intel/haswell_ep/imc_smbus.h>
#if CONFIG(HASWELL_EP_SPPR_NATIVE)
#include <northbridge/intel/haswell_ep/sppr_native.h>
#endif
#include "hwm.h"
#include "spd_service.h"

_Static_assert(sizeof(HSWEP_DIAG_SPD_PREFIX) + SPD_FRAME_MAX <= HSWEP_DIAG_LINE_SIZE,
	       "The menu must accept a complete SPD service frame");

#define COMA_BASE 0x3f8
#define UART_RX_ERRORS (UART8250_LSR_OE | UART8250_LSR_PE | UART8250_LSR_FE | UART8250_LSR_BI)

struct early_menu {
	struct hswep_trace_plan *trace;
	struct hswep_early_diag_line input;
	uintptr_t base;
	enum hswep_early_diag_stage attempted;
	enum hswep_ratio_mode ratio;
	bool spd_prepared;
	bool spd_fault;
	bool trace_enabled;
	bool udr_saved;
	bool original_mark;
};

static void help(void)
{
	if (CONFIG(X99Z_V500_MEMORY_SERVICE)) {
		printk(BIOS_INFO, "EARLY DIAG commands: status reset spd spd-cached row-mode [1|3] dqs cr "
		       "row-test row-scan sppr dq-loop dq-set dq-keep dq-stop mt-run mt-pause mt-resume mt-stop\n");
		return;
	}
	printk(BIOS_INFO, "EARLY DIAG commands: help ping reset identity status next step continue exit trace "
	       "trace-on trace-off udr mark-on mark-off\n");
	if (!CONFIG(X99Z_V500_PAUSE_BEFORE_POSTCAR))
		printk(BIOS_INFO, "Before step: !DRS:a<trace> or !DRS:x<training> starts monitor boot\n");
	if (CONFIG(HASWELL_EP_CPU_RATIO))
		printk(BIOS_INFO, "CPU: cpu | cpu stock | cpu turbo | cpu +1 (one boot)\n");
	printk(BIOS_INFO, "CPU fan: fan | fan auto | fan full\n");
	if (CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS))
		printk(BIOS_INFO, "EARLY DIAG DDR commands: pcu imc ddr-plan "
		       "ddr-trace-on ddr-trace-off\n");
	if (CONFIG(HASWELL_EP_DDR4_UDIMM_OC))
		printk(BIOS_INFO, "DDR: ddr-max 2133|2400|2666 [SS LL] before step; "
		       "optional tWTR floors in cycles; repeat after PCU reset\n");
	if (CONFIG(HASWELL_EP_SPPR_LAB))
		printk(BIOS_INFO, "EARLY DIAG Pcsrbbrrrrdd: read-only plan, no repair\n");
	if (CONFIG(HASWELL_EP_SPPR_NATIVE))
		printk(BIOS_INFO, "EARLY DIAG row-mode | row-test csrbbrrrr | row-scan "
		       "csrbbrrrr | dq-trace csrbbrrrrdd (overwrites row)\n"
		       "EARLY DIAG dq-loop csrmmmmm | dq-stop (overwrites row 0)\n"
	       "EARLY DIAG dq-set C MMMMM MMMMM HHHH DDD | dq-keep (5s)\n"
		       "EARLY DIAG sppr csrbbrrrrdd | sppr-a5 csrbbrrrrdd "
		       "(destructive A5 trial, ignores soft flag)\n");
	if (CONFIG(HASWELL_EP_SPPR_DRY_RUN))
		printk(BIOS_INFO, "EARLY DIAG sppr-dry csrbbrrrrdd [0-2]: simulation only\n");
	printk(BIOS_INFO, "EARLY DIAG spd <hex>: SPD1 EEPROM service while idle\n");
	printk(BIOS_INFO, "EARLY DIAG spd-cached CS: read-only cached SPD, channel and slot\n");
	printk(BIOS_INFO, "EARLY DIAG memtest: 3 x 1 MiB, memtest-full: all DRAM at map-done\n");
	printk(BIOS_INFO, "memory-pending: continue (boot) | step (manual training)\n");
	printk(BIOS_INFO, "rows-ready: ecc-test (zero) | ecc-pattern | ecc-cpu | ecc-reverse | ecc-hold | ecc-ranks\n");
	printk(BIOS_INFO, "RAW commands: raw <Z|A|P|R|W> CRGBrrrr; raw-status\n");
	printk(BIOS_INFO, "RAW capability mask=%x; Z is ZQCL, no row/bank address; queue before memory\n", HSWEP_RAW_DIAG_CAPS);
	printk(BIOS_INFO, "mt-run 128 passes minutes @physicalHex[^bit] dq|* scope (31* or 318)\n");
	printk(BIOS_INFO, "mt-run mask passes minutes firstMiB endMiB [ch/rank/device: 3** 31* 31a]; mt-pause mt-resume mt-stop\n");
	printk(BIOS_INFO, "step: memory, optional ECC, then CBMEM; continue/exit: finish and boot\n");
}

static bool spd_available(const struct early_menu *menu, struct hswep_smbus_io *io)
{
	if (menu->spd_fault || !hswep_spd_io(io))
		return false;
	if (hswep_early_diag_current() == HSWEP_DIAG_MEMORY)
		return true;
	return hswep_spd_inventory()->scan_complete && hswep_spd_accessible(io);
}

static bool spd_busy(void)
{
#if CONFIG(HASWELL_EP_SPPR_NATIVE)
	if (hswep_dq_state().mask)
		return true;
#endif
	return mt_active();
}

/* The service owns one transaction at a time. Never stop a running probe
 * or repeat pre-training DDRIO setup on a trained controller. */
static void spd_frame(struct early_menu *menu)
{
	struct hswep_smbus_io io;
	char reply[SPD_REPLY_SIZE];
	const char *hex = menu->input.data + sizeof(HSWEP_DIAG_SPD_PREFIX) - 1;
	bool ready = !spd_busy() && spd_available(menu, &io);

	if (ready && !menu->spd_prepared && hswep_early_diag_current() == HSWEP_DIAG_MEMORY) {
		ready = hswep_prepare_spd_bus(&io);
		menu->spd_prepared = ready;
		menu->spd_fault = !ready;
	}

	bool usable = spd_service(ready ? &io : NULL, hex, strlen(hex), reply, udelay);
	if (ready && !usable)
		menu->spd_fault = true;
	if (reply[0])
		printk(BIOS_INFO, "SPD1 %s\n", reply);
	if (menu->spd_fault)
		printk(BIOS_INFO, "EARLY DIAG spd1=unavailable\n");
}

static void status(const struct early_menu *menu)
{
	enum hswep_early_diag_stage stage = hswep_early_diag_current();

	struct hswep_smbus_io io;

	if (CONFIG(X99Z_V500_MEMORY_SERVICE))
		printk(BIOS_INFO, "EARLY DIAG service=memory\n");
	printk(BIOS_INFO, "EARLY DIAG mt-scope=1 mt-line=1 mt-pair=1 dq-max=9999\n");
	printk(BIOS_INFO, "EARLY DIAG spd1=%s\n",
	       spd_available(menu, &io) ? "ready" : "unavailable");
	if (CONFIG(X99Z_V500_MEMORY_SERVICE))
		printk(BIOS_INFO, "EARLY DIAG dqs=%x isolated=%x\n",
		       stage == HSWEP_DIAG_FAILED && hswep_map_phase() == MAP_NONE ?
		       training_debug_probe_mask() : 0, hswep_diag_channel_mask());
	printk(BIOS_INFO, "EARLY DIAG stage=%s", hswep_early_diag_stage_name(stage));
	if (stage == HSWEP_DIAG_FAILED)
		printk(BIOS_INFO, " last-attempt=%s reset-required",
		       hswep_early_diag_stage_name(menu->attempted));
	printk(BIOS_INFO, "\n");
	if (stage == HSWEP_DIAG_FAILED)
		training_debug_summary();
	if (stage == HSWEP_DIAG_ECC)
		mt_report();
	if (CONFIG(HASWELL_EP_SPPR_NATIVE)) {
		hswep_early_diag_dq_status();
		printk(BIOS_INFO, "EARLY DIAG sPPR=soft phase-window=%s scan=64\n",
		       hswep_early_diag_sppr_window_open() ? "trained/pre-normal" : "closed");
	} else if (CONFIG(HASWELL_EP_SPPR_LAB))
		printk(BIOS_INFO, "EARLY DIAG sPPR=preview-only\n");
}

static void trace_status(const struct early_menu *menu)
{
	printk(BIOS_INFO, "EARLY DIAG trace=%s\n", menu->trace_enabled ? "on" : "off");
}

static bool udr_available(const struct early_menu *menu)
{
	return menu->base == COMA_BASE && CONFIG_TTYS0_BASE == COMA_BASE;
}

static bool set_mark(struct early_menu *menu, bool enabled, bool save)
{
	if (!udr_available(menu)) {
		printk(BIOS_INFO, "EARLY DIAG COMA UDR unavailable\n");
		return false;
	}
	const uint16_t port = menu->base + UART8250_SCR;
	const uint8_t before = inb(port);
	if (save && !menu->udr_saved) {
		menu->original_mark = (before & HSWEP_DIAG_UDR_MASK) != 0;
		menu->udr_saved = true;
	}
	const uint8_t wanted = hswep_early_diag_udr(before, enabled);
	if (wanted != before)
		outb(wanted, port);
	const uint8_t actual = inb(port);
	printk(BIOS_INFO, "EARLY DIAG COMA UDR mask=01 %02x -> %02x (%s)\n",
	       before, actual, actual == wanted ? "ok" : "readback mismatch");
	return actual == wanted;
}

static void read_udr(const struct early_menu *menu)
{
	if (!udr_available(menu)) {
		printk(BIOS_INFO, "EARLY DIAG COMA UDR unavailable\n");
		return;
	}
	printk(BIOS_INFO, "EARLY DIAG COMA UDR=%02x diagnostic-mask=01\n",
	       inb(menu->base + UART8250_SCR));
}

static bool step(struct early_menu *menu, bool single_step)
{
	enum hswep_early_diag_stage stage = hswep_early_diag_current();

	if (stage == HSWEP_DIAG_FAILED || stage == HSWEP_DIAG_HANDOFF)
		return false;
	menu->attempted = stage;
	if (menu->trace_enabled && stage == HSWEP_DIAG_MEMORY)
		hswep_force_training(true);
	if (menu->trace_enabled)
		printk(BIOS_INFO, "EARLY DIAG TRACE begin %s\n",
		       hswep_early_diag_stage_name(stage));
	hswep_early_diag_step(menu->trace, single_step);
	if (menu->trace_enabled)
		printk(BIOS_INFO, "EARLY DIAG TRACE end %s -> %s\n",
		       hswep_early_diag_stage_name(stage),
		       hswep_early_diag_stage_name(hswep_early_diag_current()));
	return true;
}

static bool restore_mark(struct early_menu *menu)
{
	if (menu->udr_saved && !set_mark(menu, menu->original_mark, false)) {
		printk(BIOS_ERR, "EARLY DIAG cannot restore diagnostic mark\n");
		return false;
	}
	menu->udr_saved = false;
	return true;
}

static bool start_monitor(struct early_menu *menu)
{
	const char *plan = menu->input.data + sizeof(HSWEP_DIAG_PLAN_PREFIX) - 1;
	const char *args = plan + 1;

	if (hswep_early_diag_current() != HSWEP_DIAG_MEMORY) {
		printk(BIOS_INFO, "EARLY DIAG plan requires memory-pending\n");
		return false;
	}
	if (!restore_mark(menu))
		return false;
	if (*plan == 'x') {
		if (training_debug_parse(args, strlen(args))) {
			printk(BIOS_INFO, "DBG ARMED\n");
			return true;
		}
	} else if (hswep_trace_plan_parse(args, strlen(args), menu->trace)) {
		printk(BIOS_INFO, "TRACE ARMED %u\n", menu->trace->count);
		return true;
	}
	printk(BIOS_INFO, "EARLY DIAG invalid plan\n");
	return false;
}

static void continue_boot(struct early_menu *menu)
{
	while (step(menu, false))
		;
	if (hswep_early_diag_current() != HSWEP_DIAG_HANDOFF) {
		status(menu);
		return;
	}
	if (!restore_mark(menu))
		return;
	if (CONFIG(HASWELL_EP_CPU_RATIO) && menu->ratio != HSWEP_RATIO_DEFAULT) {
		enum hswep_ratio_mode *request = cbmem_add(CBMEM_ID_HSWEP_RATIO,
							     sizeof(*request));
		if (!request) {
			printk(BIOS_ERR, "CPU ratio handoff unavailable\n");
			return;
		}
		*request = menu->ratio;
	}
	menu->attempted = HSWEP_DIAG_HANDOFF;
	if (!hswep_early_diag_boot())
		status(menu);
}

static bool ddr_diagnostic(enum hswep_early_diag_command command)
{
#if CONFIG(HASWELL_EP_DDR4_2400_RESEARCH_DIAGNOSTICS)
	switch (command) {
	case HSWEP_DIAG_PCU: return hswep_ddr_menu_command(HSWEP_DDR_MENU_PCU);
	case HSWEP_DIAG_IMC: return hswep_ddr_menu_command(HSWEP_DDR_MENU_IMC);
	case HSWEP_DIAG_DDR_PLAN: return hswep_ddr_menu_command(HSWEP_DDR_MENU_PLAN);
	case HSWEP_DIAG_DDR_TRACE_ON: return hswep_ddr_menu_command(HSWEP_DDR_MENU_TRACE_ON);
	case HSWEP_DIAG_DDR_TRACE_OFF: return hswep_ddr_menu_command(HSWEP_DDR_MENU_TRACE_OFF);
	default:
		break;
	}
#else
	(void)command;
#endif
	return false;
}

static void sppr_plan(const struct early_menu *menu)
{
#if CONFIG(HASWELL_EP_SPPR_LAB)
	const char *args = menu->input.data + 1;
	if (!args[0]) {
		printk(BIOS_INFO, "EARLY DIAG use Pcsrbbrrrrdd for a read-only plan\n");
		return;
	}
	const enum hswep_early_diag_stage stage = hswep_early_diag_current();
	if (stage == HSWEP_DIAG_MEMORY || stage == HSWEP_DIAG_FAILED) {
		printk(BIOS_INFO, "EARLY DIAG sPPR plan requires confirmed memory\n");
		return;
	}
	mainboard_early_diag_sppr_preview(args, 11);
#else
	(void)menu;
	printk(BIOS_INFO, "EARLY DIAG sPPR plan not built\n");
#endif
}

static void sppr_dry(const struct early_menu *menu)
{
#if CONFIG(HASWELL_EP_SPPR_DRY_RUN)
	const char *const text = menu->input.data;
	const char *const target = text + sizeof(HSWEP_DIAG_SPPR_DRY_PREFIX) - 1;
	struct hswep_sppr_lab_report report;
	unsigned int scenario;

	printk(BIOS_INFO, "SPPR-DRY simulation-only: no commands sent to DRAM\n");
	if (!hswep_early_diag_dry_request(text, &scenario) ||
	    !hswep_sppr_lab_simulate(target, HSWEP_SPPR_LAB_ARG_LEN, scenario, &report)) {
		printk(BIOS_INFO, "SPPR-DRY invalid synthetic target; use CH3 slot0 rank0/1\n");
		return;
	}
	printk(BIOS_INFO, "SPPR-DRY scenario=%u model=%s planned=%08x attempted=%08x confirmed=%08x\n",
	       scenario, hswep_sppr_lab_outcome_name(report.outcome), report.planned,
	       report.attempted, report.confirmed);
	printk(BIOS_INFO, "SPPR-DRY failed=%s cleanup=%s model-can-boot=%u live-state=unchanged\n",
	       hswep_sppr_step_name(report.failed_step), hswep_sppr_step_name(report.cleanup_failed_step),
	       hswep_sppr_lab_allows_boot(&report));
#else
	(void)menu;
	printk(BIOS_INFO, "EARLY DIAG sPPR dry-run not built\n");
#endif
}

static void spd_cached(const struct early_menu *menu)
{
	unsigned int ch, slot;

	if (hswep_early_diag_cached_spd_request(menu->input.data, &ch, &slot) &&
	    hswep_early_diag_spd_cached(ch, slot))
		return;
	printk(BIOS_INFO, "SPD-CACHED unavailable: requires a complete inventory and a valid cached DIMM\n");
}

static void raw_request(const struct early_menu *menu)
{
	struct hswep_raw_diag_request req;
	struct hswep_sppr_iosav_fifo fifo;
	if (!hswep_early_diag_raw_request(menu->input.data, &req)) {
		printk(BIOS_INFO, "RAW invalid request; use raw <Z|A|P|R|W> CRGBrrrr\n");
		return;
	}
	printk(BIOS_INFO, "RAW op=%u ch=%u rank=%u bg=%u ba=%u row=%04x caps=%x\n",
	       req.op, req.ch, req.rank, req.bg, req.ba, req.row, HSWEP_RAW_DIAG_CAPS);
	if (!(HSWEP_RAW_DIAG_CAPS & (1u << req.op)) ||
	    !hswep_raw_diag_pack(&req, &fifo)) {
		printk(BIOS_INFO, "RAW unsupported command or address; no hardware action\n");
		return;
	}
	if (hswep_early_diag_current() != HSWEP_DIAG_MEMORY ||
	    !hswep_raw_diag_queue(&req)) {
		printk(BIOS_INFO, "RAW not queued; requires unused pre-memory request\n");
		return;
	}
	hswep_force_training(true);
	printk(BIOS_INFO, "RAW queued; step memory, then raw-status; not yet executed\n");
}

static void raw_status(void)
{
	struct hswep_raw_diag_result r;
	if (!hswep_raw_diag_get_result(&r)) {
		printk(BIOS_INFO, "RAW no execution result; not evidence of delivery\n");
		return;
	}
	printk(BIOS_INFO, "RAW admitted=%u arm=%u start-attempt=%u start=%u accepted=%u done=%u restore=%u held=%u\n",
	       r.admitted, r.transport.arm_ack, r.transport.start_attempted,
	       r.transport.start_written, r.transport.engine_accepted,
	       r.transport.engine_completed, r.transport.restored, r.transport.held);
	printk(BIOS_INFO, "RAW global=%08x->%08x channels=%08x->%08x bus-verified=0\n",
	       r.initial_global, r.last_global, r.initial_channels, r.last_channels);
}

static void cpu_ratio_command(struct early_menu *menu, enum hswep_early_diag_command command)
{
	if (!CONFIG(HASWELL_EP_CPU_RATIO)) {
		printk(BIOS_INFO, "CPU ratio control unavailable\n");
		return;
	}
	if (command == HSWEP_DIAG_CPU_STOCK)
		menu->ratio = HSWEP_RATIO_STOCK;
	else if (command == HSWEP_DIAG_CPU_TURBO)
		menu->ratio = HSWEP_RATIO_TURBO;
	else if (command == HSWEP_DIAG_CPU_PLUS_ONE)
		menu->ratio = HSWEP_RATIO_PLUS_ONE;

	static const char *const names[] = {
		[HSWEP_RATIO_STOCK] = "stock",
		[HSWEP_RATIO_TURBO] = "turbo",
		[HSWEP_RATIO_PLUS_ONE] = "+1",
		[HSWEP_RATIO_DEFAULT] = "default",
	};
	const struct hswep_ratio_info info = hswep_ratio_info();
	printk(BIOS_INFO, "CPU base=%u turbo1=%u programmable=%u bins=%u override=%u next=%s\n",
	       info.base, info.turbo, info.programmable, info.bins, info.override_active,
	       names[menu->ratio]);
}

static void memory_test(struct early_menu *menu)
{
	const enum hswep_early_diag_stage stage = hswep_early_diag_current();
	const char *line = menu->input.data;

	if (CONFIG(X99Z_V500_MEMORY_SERVICE) &&
	    (stage == HSWEP_DIAG_MEMORY || stage == HSWEP_DIAG_ROWS)) {
		if (!mt_valid_request(line)) {
			printk(BIOS_INFO, "MT rejected\n");
			return;
		}
		if (stage == HSWEP_DIAG_MEMORY) {
			menu->attempted = stage;
			hswep_early_diag_rows(menu->trace);
		}
		if (hswep_early_diag_current() == HSWEP_DIAG_ROWS)
			step(menu, true);
		status(menu);
		if (hswep_early_diag_current() != HSWEP_DIAG_ECC)
			return;
	}
	if (!mt_command(line))
		printk(BIOS_INFO, "MT rejected\n");
	mt_report();
}

/* The service never hands DRAM to CBMEM or leaves the request loop. */
static bool service_command(enum hswep_early_diag_command command)
{
	switch (command) {
	case HSWEP_DIAG_STEP:
	case HSWEP_DIAG_BOOT_ECC:
	case HSWEP_DIAG_CONTINUE:
	case HSWEP_DIAG_TRAINING_PLAN:
	case HSWEP_DIAG_ECC_TEST:
	case HSWEP_DIAG_ECC_PATTERN:
	case HSWEP_DIAG_ECC_CPU:
	case HSWEP_DIAG_ECC_REVERSE:
	case HSWEP_DIAG_ECC_HOLD:
	case HSWEP_DIAG_ECC_RANKS:
		return false;
	default:
		return true;
	}
}

static void dispatch(struct early_menu *menu, enum hswep_early_diag_command command)
{
	switch (command) {
	case HSWEP_DIAG_MT:
		memory_test(menu);
		break;
	case HSWEP_DIAG_HELP:
		help();
		break;
	case HSWEP_DIAG_PING:
		printk(BIOS_INFO, "EARLY DIAG PONG (CAR, no DRAM required)\n");
		break;
	case HSWEP_DIAG_RESET:
		printk(BIOS_INFO, "EARLY DIAG board reset requested\n");
		uart_tx_flush(CONFIG_UART_FOR_CONSOLE);
		board_reset();
	case HSWEP_DIAG_IDENTITY:
		printk(BIOS_INFO, "EARLY DIAG board=X99Z-V500 stage=pre-memory\n");
		status(menu);
		break;
	case HSWEP_DIAG_CPU:
	case HSWEP_DIAG_CPU_STOCK:
	case HSWEP_DIAG_CPU_TURBO:
	case HSWEP_DIAG_CPU_PLUS_ONE:
		cpu_ratio_command(menu, command);
		break;
	case HSWEP_DIAG_FAN:
	case HSWEP_DIAG_FAN_AUTO:
	case HSWEP_DIAG_FAN_FULL:
		if (command != HSWEP_DIAG_FAN)
			mainboard_hwm_set_full(command == HSWEP_DIAG_FAN_FULL);
		mainboard_hwm_report();
		break;
	case HSWEP_DIAG_STATUS:
		status(menu);
		if (CONFIG(HASWELL_EP_SPPR_NATIVE))
			hswep_early_diag_row_status();
		break;
	case HSWEP_DIAG_DQS:
		if (CONFIG(X99Z_V500_MEMORY_SERVICE) && !spd_busy() &&
		    hswep_early_diag_current() == HSWEP_DIAG_FAILED &&
		    hswep_map_phase() == MAP_NONE)
			training_debug_probe(menu->input.data[4] - '0', menu->input.data[5] - '0');
		else
			printk(BIOS_INFO, "DQS unavailable\n");
		break;
	case HSWEP_DIAG_ISOLATE:
		if (CONFIG(X99Z_V500_MEMORY_SERVICE) && !spd_busy() &&
		    hswep_early_diag_current() == HSWEP_DIAG_MEMORY) {
			menu->attempted = HSWEP_DIAG_MEMORY;
			hswep_early_diag_isolate(menu->trace, menu->input.data[9] - '0');
			hswep_early_diag_row_status();
		}
		status(menu);
		break;
	case HSWEP_DIAG_ROW_MODE:
	case HSWEP_DIAG_ROW_TEST:
	case HSWEP_DIAG_ROW_SCAN:
	case HSWEP_DIAG_DQ_TRACE:
	case HSWEP_DIAG_SPPR_A5:
	case HSWEP_DIAG_SOFT_PPR:
#if CONFIG(HASWELL_EP_SPPR_NATIVE)
		if (command == HSWEP_DIAG_ROW_MODE) {
			menu->attempted = hswep_early_diag_current();
			hswep_early_diag_rows(menu->trace);
			hswep_early_diag_row_status();
		} else {
			const char *args = strchr(menu->input.data, ' ');

			if (args)
				hswep_early_diag_row(args + 1, command);
		}
		status(menu);
#else
		printk(BIOS_INFO, "EARLY DIAG row diagnostics not built\n");
#endif
		break;
	case HSWEP_DIAG_ECC_TEST:
	case HSWEP_DIAG_ECC_PATTERN:
	case HSWEP_DIAG_ECC_CPU:
	case HSWEP_DIAG_ECC_REVERSE:
	case HSWEP_DIAG_ECC_HOLD:
	case HSWEP_DIAG_ECC_RANKS: {
		static const enum hswep_ecc_mode mode[] = {
			[HSWEP_DIAG_ECC_TEST] = HSWEP_ECC_ZERO,
			[HSWEP_DIAG_ECC_PATTERN] = HSWEP_ECC_PATTERN,
			[HSWEP_DIAG_ECC_CPU] = HSWEP_ECC_CPU,
			[HSWEP_DIAG_ECC_REVERSE] = HSWEP_ECC_REVERSE,
			[HSWEP_DIAG_ECC_HOLD] = HSWEP_ECC_HOLD,
			[HSWEP_DIAG_ECC_RANKS] = HSWEP_ECC_RANKS,
		};
		menu->attempted = hswep_early_diag_current();
		hswep_early_diag_ecc_test(mode[command]);
		status(menu);
		break;
	}
	case HSWEP_DIAG_DDR_LIMIT:
		if (CONFIG(HASWELL_EP_DDR4_UDIMM_OC) &&
		    hswep_early_diag_current() == HSWEP_DIAG_MEMORY)
			hswep_set_ddr_limit(menu->input.data);
		else
			printk(BIOS_INFO, "DDR limit unavailable\n");
		break;
	case HSWEP_DIAG_MEMTEST:
	case HSWEP_DIAG_MEMTEST_FULL:
		hswep_early_diag_memtest(command == HSWEP_DIAG_MEMTEST_FULL);
		break;
	case HSWEP_DIAG_STEP:
		if (hswep_early_diag_current() == HSWEP_DIAG_MEMORY)
			hswep_force_training(false);
		step(menu, true);
		status(menu);
		break;
	case HSWEP_DIAG_BOOT_ECC:
		if (hswep_early_diag_current() == HSWEP_DIAG_MEMORY)
			continue_boot(menu);
		else
			status(menu);
		break;
	case HSWEP_DIAG_CONTINUE:
		continue_boot(menu);
		break;
	case HSWEP_DIAG_TRACE:
		trace_status(menu);
		break;
	case HSWEP_DIAG_TRACE_ON:
	case HSWEP_DIAG_TRACE_OFF:
		menu->trace_enabled = command == HSWEP_DIAG_TRACE_ON;
		trace_status(menu);
		break;
	case HSWEP_DIAG_UDR:
		read_udr(menu);
		break;
	case HSWEP_DIAG_MARK_ON:
	case HSWEP_DIAG_MARK_OFF:
		set_mark(menu, command == HSWEP_DIAG_MARK_ON, true);
		break;
	case HSWEP_DIAG_SPPR_PLAN:
		sppr_plan(menu);
		break;
	case HSWEP_DIAG_SPPR_DRY:
		sppr_dry(menu);
		break;
	case HSWEP_DIAG_SPD_CACHED:
		spd_cached(menu);
		break;
	case HSWEP_DIAG_RAW:
		raw_request(menu);
		break;
	case HSWEP_DIAG_RAW_STATUS:
		raw_status();
		break;
	case HSWEP_DIAG_PCU:
	case HSWEP_DIAG_IMC:
	case HSWEP_DIAG_DDR_PLAN:
	case HSWEP_DIAG_DDR_TRACE_ON:
	case HSWEP_DIAG_DDR_TRACE_OFF:
		if (!ddr_diagnostic(command))
			printk(BIOS_INFO, "EARLY DIAG DDR observation unavailable\n");
		break;
	default:
		printk(BIOS_INFO, "EARLY DIAG invalid command; use help\n");
		break;
	}
}

/* No SMI or OS power manager runs while parked in the pre-memory menu.
 * The PCH latches a press even with PM1_EN clear. Wait for release so the
 * same press cannot wake the board, and leave the long hold to hardware.
 */
static void poll_power_button(void)
{
	const uint16_t status = inw(WELLSBURG_PMBASE + PM1_STS);

	if (status == UINT16_MAX || !(status & PWRBTN_STS) ||
	    !wellsburg_power_button_released())
		return;

	printk(BIOS_INFO, "EARLY DIAG power button PM1_STS=%04x, requesting S5\n", status);
	uart_tx_flush(CONFIG_UART_FOR_CONSOLE);
	outw(PWRBTN_STS | WAK_STS, WELLSBURG_PMBASE + PM1_STS);
	poweroff();
}

void mainboard_early_diag(struct hswep_trace_plan *trace, uintptr_t base)
{
	struct early_menu menu = {
		.trace = trace,
		.ratio = HSWEP_RATIO_DEFAULT,
		.base = base,
	};

	const bool pm_ready = wellsburg_pm_timer_ready();

	/* Discard the press that powered on the board, before any training. */
	if (pm_ready)
		outw(PWRBTN_STS, WELLSBURG_PMBASE + PM1_STS);
	if (CONFIG(X99Z_V500_PAUSE_BEFORE_POSTCAR))
		while (step(&menu, false))
			;
	help();
	status(&menu);
	/* Drain reset noise and sticky receive errors before the first prompt. */
	outb(UART8250_FCR_FIFO_EN | UART8250_FCR_CLEAR_RCVR, menu.base + UART8250_FCR);
	(void)inb(menu.base + UART8250_LSR);
	printk(BIOS_INFO, "EARLY-DIAG>\n");

	for (;;) {
		enum hswep_early_diag_command command;
		if (pm_ready)
			poll_power_button();
		const uint8_t us = inb(menu.base + UART8250_LSR);
		if (us == 0xff)
			die("EARLY DIAG lost console");
		if (us & UART_RX_ERRORS) {
			if (us & UART8250_LSR_DR)
				(void)inb(menu.base);
			menu.input.invalid = true;
		} else if (us & UART8250_LSR_DR) {
			if (hswep_early_diag_line_byte(&menu.input, inb(menu.base), &command)) {
				if (CONFIG(HASWELL_EP_SPPR_NATIVE) && command == HSWEP_DIAG_DQ_KEEP) {
					hswep_early_diag_dq_keep();
					continue;
				}
				if (command == HSWEP_DIAG_SPD_FRAME) {
					spd_frame(&menu);
					continue;
				}
				if (mt_active() && command != HSWEP_DIAG_MT &&
				    command != HSWEP_DIAG_STATUS && command != HSWEP_DIAG_RESET &&
				    command != HSWEP_DIAG_IDENTITY && command != HSWEP_DIAG_PING) {
					printk(BIOS_INFO, "MT busy; use mt-stop\n");
				} else if (CONFIG(X99Z_V500_MEMORY_SERVICE) &&
					   !service_command(command)) {
					printk(BIOS_INFO, "EARLY DIAG invalid service command\n");
				} else if (CONFIG(X99Z_V500_MEMORY_SERVICE) &&
					   command == HSWEP_DIAG_MT && spd_busy() && !mt_active()) {
					printk(BIOS_INFO, "MT rejected\n");
				} else if (CONFIG(HASWELL_EP_SPPR_NATIVE) &&
				    hswep_early_diag_dq_command(command, menu.input.data)) {
					status(&menu);
				} else if (command == HSWEP_DIAG_TRAINING_PLAN) {
					if (start_monitor(&menu))
						return;
				} else {
					dispatch(&menu, command);
				}
				printk(BIOS_INFO, "EARLY-DIAG>\n");
			}
		} else if (!mt_poll() && (!CONFIG(HASWELL_EP_SPPR_NATIVE) ||
					 !hswep_early_diag_dq_poll())) {
			udelay(10);
		}
	}
}
